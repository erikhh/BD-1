"""BD-1 only. Explicit device lifetimes, no device access on import.
Adapted from barnaby_feedback_bench.py. No TNKR hardware constructors.
"""

import ctypes as c
import fcntl
import json
import math
import os
import socket
import struct
import subprocess
import termios
import time
from contextlib import contextmanager
from pathlib import Path

import numpy as np
from feedback import read as servo_read
from policy import IDS


def check_host():
    if (
        socket.gethostname() != "BD-1"
        or Path("/sys/bus/i2c/devices/i2c-1/name").read_text().strip() != "1.i2c"
    ):
        raise RuntimeError("Expected BD-1 with software I2C bus 1")


class Msg(c.Structure):
    _fields_ = [
        ("addr", c.c_uint16),
        ("flags", c.c_uint16),
        ("length", c.c_uint16),
        ("buf", c.c_void_p),
    ]


class Batch(c.Structure):
    _fields_ = [("msgs", c.POINTER(Msg)), ("n", c.c_uint32)]


def read(fd, reg, n):
    ptr = c.c_ubyte(reg)
    out = (c.c_ubyte * n)()
    msgs = (Msg * 2)(Msg(0x28, 0, 1, c.addressof(ptr)), Msg(0x28, 1, n, c.addressof(out)))
    if fcntl.ioctl(fd, 0x0707, Batch(msgs, 2)) != 2:
        raise OSError("partial read")
    return bytes(out)


def mode_read(fd):
    # BNO055 datasheet 4.3.61. OPR_MODE resets to 0x10, CONFIG is bits 3:0.
    return read(fd, 0x3D, 1)[0] & 0x0F


def mode_write(fd, mode, reserved):
    if mode not in (0x00, 0x0C):
        raise ValueError(mode)
    payload = (c.c_ubyte * 2)(0x3D, (reserved & 0xF0) | mode)
    msgs = (Msg * 1)(Msg(0x28, 0, 2, c.addressof(payload)))
    if fcntl.ioctl(fd, 0x0707, Batch(msgs, 1)) != 1:
        raise OSError("mode write failed")


def health():
    return json.loads(
        subprocess.check_output(
            ["curl", "-fsS", "--max-time", "3", "http://127.0.0.1:8000/api/health"]
        )
    )


def check_idle():
    state = health()
    if state.get("walking") is not False or state.get("paused") is not False:
        raise RuntimeError("Walk not idle")
    if subprocess.run(["fuser", "/dev/i2c-1"], check=False).returncode != 1:
        raise RuntimeError("IMU bus occupied or unavailable")


def imu_read(fd):
    # Retry a complete sample after a transient I2C error. Do not mix
    # axes from different attempts or reuse a previous policy observation.
    for attempt in range(3):
        try:
            return _imu_sample(fd)
        except OSError as exc:
            if attempt == 2:
                raise
            print(f"Discarding IMU sample, retry {attempt+1}/2: {exc}", flush=True)
            time.sleep(.020)


def _imu_sample(fd):
    result = []
    for reg, count in [(0x14, 6), (0x08, 6), (0x20, 8)]:
        if mode_read(fd) != 12:
            raise RuntimeError("Unexpected mode readback")
        result.append(read(fd, reg, count))
    # pi config imu_upside_down=False, implement axis remap in software only
    x, y, z = struct.unpack("<hhh", result[0])
    gyro = np.array([-y, x, z]) * math.pi / (16 * 180)
    x, y, z = struct.unpack("<hhh", result[1])
    acc = np.array([-y, x, z]) / 100
    w, x, y, z = struct.unpack("<hhhh", result[2])
    norm = math.hypot(w, x, y, z)
    qnorm = norm / 16384
    if not 0.95 <= qnorm <= 1.05:
        raise OSError(f"Invalid IMU quaternion norm {qnorm}")
    return gyro, acc, 1 - 2 * (x * x + y * y) / norm**2


@contextmanager
def imu():
    check_idle()
    fd = os.open("/dev/i2c-1", os.O_RDWR)
    try:
        reserved = read(fd, 0x3D, 1)[0] & 0xF0
        for _ in range(3):
            if (
                read(fd, 0, 8) != bytes.fromhex("a0fb320f11031500")
                or mode_read(fd) != 0
                or read(fd, 0x3B, 1)[0] & 3
                or read(fd, 0x41, 2) != bytes([0x24, 0])
            ):
                raise RuntimeError("Unexpected BNO055 chip, mode, units or mapping")
        try:
            mode_write(fd, 12, reserved)
            time.sleep(1)
            if read(fd, 0x39, 1)[0] != 5:
                raise RuntimeError("IMU fusion not ready")
            yield fd
        finally:
            mode_write(fd, 0, reserved)
            time.sleep(0.1)
            if any(mode_read(fd) for _ in range(5)):
                raise RuntimeError("Check IMU mode")
            print("BNO055 CONFIG restored")
    finally:
        os.close(fd)


@contextmanager
def servo_bus():
    serial_id = Path(__file__).with_name("adapter.local").read_text(encoding="ascii").strip()
    if not serial_id.isalnum():
        raise ValueError("Expected the USB adapter serial number in adapter.local")
    dev = Path(f"/dev/serial/by-id/usb-1a86_USB_Single_Serial_{serial_id}-if00").resolve(strict=True)
    parent = (Path("/sys/class/tty") / dev.name / "device").resolve().parent
    if not dev.name.startswith("ttyACM") or tuple(
        (parent / k).read_text().strip().lower() for k in ("idVendor", "idProduct", "serial")
    ) != ("1a86", "55d3", serial_id.lower()):
        raise RuntimeError("Adapter mismatch")
    if subprocess.run(["fuser", str(dev)], check=False).returncode != 1:
        raise RuntimeError("adapter in use")
    bus = os.open(dev, os.O_NOCTTY | os.O_RDWR | os.O_NONBLOCK)
    try:
        fcntl.ioctl(bus, termios.TIOCEXCL)
        old = termios.tcgetattr(bus)
        params = termios.tcgetattr(bus)
        params[:6] = [
            0,
            0,
            termios.CS8 | termios.CREAD | termios.CLOCAL,
            0,
            termios.B1000000,
            termios.B1000000,
        ]
        params[6][termios.VMIN] = 1
        params[6][termios.VTIME] = 0
        termios.tcsetattr(bus, termios.TCSANOW, params)
        termios.tcflush(bus, termios.TCIFLUSH)
        for mid in IDS:
            if servo_read(bus, mid, 33, 1) != b"\x00":
                raise RuntimeError(f"Servo {mid} outside position mode")
        print("Waveshare", dev, flush=True)
        yield bus
    finally:
        try:
            if "old" in locals():
                termios.tcsetattr(bus, termios.TCSANOW, old)
        finally:
            os.close(bus)


def foot_inputs():
    import gpiod
    from gpiod.line import Bias, Direction

    settings = gpiod.LineSettings(direction=Direction.INPUT, bias=Bias.PULL_UP, active_low=True)
    return gpiod.request_lines("/dev/gpiochip0", consumer="Barnaby", config={(22, 27): settings})


@contextmanager
def xbox():
    os.environ.update(
        SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy", PYGAME_HIDE_SUPPORT_PROMPT="1"
    )
    import pygame as pg
    from pygame._sdl2 import controller

    pg.display.init()
    pg.joystick.init()
    controller.init()
    try:
        if controller.get_count() != 1 or not controller.is_controller(0):
            raise RuntimeError("Connect one Xbox controller")
        pad = controller.Controller(0)
        mapping = pad.get_mapping()
        if "xbox" not in pad.name.lower() or not all(
            mapping.get(k) for k in ("leftshoulder", "a", "b", "leftx", "lefty", "rightx")
        ):
            raise RuntimeError(f"Unexpected controller {pad.name} {mapping}")
        print(pad.name, "LB/A/B", *(mapping[k] for k in ("leftshoulder", "a", "b")))

        def poll():
            events = pg.event.get()
            if (
                any(e.type in (pg.JOYDEVICEREMOVED, pg.CONTROLLERDEVICEREMOVED) for e in events)
                or not pad.attached()
                or controller.get_count() != 1
            ):
                raise RuntimeError("Xbox disconnected")

            def axis(index):
                val = pad.get_axis(index) / 32768
                return math.copysign(max(0, abs(val) - 0.10) / 0.90, val)

            cmd = np.array(
                [
                    -0.15 * axis(pg.CONTROLLER_AXIS_LEFTY),
                    -0.2 * axis(pg.CONTROLLER_AXIS_LEFTX),
                    -axis(pg.CONTROLLER_AXIS_RIGHTX),
                    0,
                    0,
                    0,
                    0,
                ]
            )
            buttons = (
                cmd,
                pad.get_button(pg.CONTROLLER_BUTTON_LEFTSHOULDER),
                pad.get_button(pg.CONTROLLER_BUTTON_A),
                pad.get_button(pg.CONTROLLER_BUTTON_B),
            )
            # A device lost during the reads can report every button up.
            if not pad.attached():
                raise RuntimeError("Xbox disconnected")
            return buttons

        yield poll
    finally:
        controller.quit()
        pg.quit()
