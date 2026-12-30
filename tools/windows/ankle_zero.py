"""One supervised Barnaby right ankle test. This can move ID 14."""
import json
import runpy
import time
import tkinter as tk
from tkinter import ttk
from pathlib import Path
from struct import pack

import serial
from serial.tools.list_ports_windows import comports

config = runpy.run_path(str(Path(__file__).with_name("read_servos.py")))
IDS = tuple(config["JOINTS"])
ADAPTER = config["ADAPTER"]
ZERO, LIMIT, SPEED, ACC = 2048, 150, 100, 20
OFF = bytes([40, 0])


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def local(key):
    # Robot-specific values stay in the untracked zero.local beside this file.
    path = Path(__file__).with_name("zero.local")
    try:
        data = json.loads(path.read_text(encoding="ascii"))
    except (OSError, ValueError) as exc:
        raise RuntimeError(f"{path.name}: expected a JSON object ({exc})") from None
    require(isinstance(data, dict) and key in data, f"{path.name}: missing {key}")
    return data[key]


# Relaxed ankle position accepted as the start: [low, high] ticks, below assembly zero.
START = local("right_ankle_start")
require(isinstance(START, list) and len(START) == 2 and all(type(x) is int for x in START)
        and ZERO - 256 <= START[0] <= START[1] < ZERO and START[1] - START[0] <= 8,
        "zero.local: right_ankle_start must be [low, high] whole ticks, "
        "at most 8 apart and from 1792 to 2047")


def word(d, addr):
    return int.from_bytes(d[addr:addr+2], "little")


def packet(motor, instruction, params):
    body = bytes([motor, len(params) + 2, instruction]) + params
    return b"\xff\xff" + body + bytes([~sum(body) & 255])


class Bus:
    def __init__(self, port):
        self.port = port
        self.last = None
        self.armed = False
        # Set with the first goal write, cleared by the release command.
        self.powered = False
        self.flagged = False

    def read(self, motor=14, voltage_ok=False):
        require(motor in IDS, "Unexpected ID")
        self.port.reset_input_buffer()
        request = packet(motor, 2, bytes([3, 68]))
        require(self.port.write(request) == len(request), "Short read request")
        reply = self.port.read(74)
        require(len(reply) == 74 and reply[:4] == bytes([255, 255, motor, 70])
                and (sum(reply[2:]) & 255) == 255, f"ID {motor}: bad reply")
        d = bytes(3) + reply[5:-1]
        require(d[5] == motor and word(d, 3) == 777, "ID or model mismatch")
        # Bit 0 is the voltage flag. It is diagnostic while torque is on and
        # when confirming torque off. Every other bit faults.
        ignore = 1 if voltage_ok or self.powered else 0
        require(not reply[4] & ~ignore and not d[65] & ~ignore,
                f"ID {motor}: error {reply[4]}, status {d[65]}")
        if (reply[4] | d[65]) & 1:
            self.flagged = True
        return d

    def write14(self, fields):
        # No EEPROM, broadcasts, arbitrary target, speed or torque values.
        if fields == bytes([48, LIMIT, 0]):
            require(self.last is None and not self.armed, "Limit sequence")
        elif len(fields) == 8 and fields[0:2] == bytes([41, ACC]):
            start = word(fields, 2)
            require(self.last is None and START[0] <= start <= START[1]
                    and fields[4:] == pack("<HH", 0, SPEED), "Unsafe first goal")
            self.last = start
        elif fields == bytes([40, 1]):
            require(self.last is not None and not self.armed, "No verified goal")
        elif len(fields) == 3 and fields[0] == 42:
            target = word(fields, 1)
            require(self.armed and self.last < target <= min(ZERO, self.last + 4), "Unsafe step")
            self.last = target
        else:
            require(fields == OFF, "Forbidden write")
            self.armed = self.powered = False
        frame = packet(14, 3, fields)
        require(self.port.write(frame) == len(frame), "Incomplete command")
        # Return level 1 sends write acknowledgements. Verify actual state by READ.
        time.sleep(0.005)

    def release(self):
        for _ in range(3):
            try:
                self.write14(OFF)
                if self.read(voltage_ok=True)[40] == 0:
                    return True
            except Exception:
                pass
        return False


def check(d, powered=False):
    require(d[33] == 0 and d[55] == 1 and not d[64] and word(d, 31) == 0,
            "Mode, lock, pending write or offset changed")
    require(word(d, 9) == 0 and word(d, 11) == 4095 and d[14] == 80, "Limits changed")
    # Once torque is on, a low supply reading is diagnostic and has no lower bound.
    require((powered or 65 <= d[62]) and d[62] < 80 and 5 <= d[63] < 45,
            f"Supply or temperature: {d[62]/10} V, {d[63]} C")
    require(word(d, 69) <= 100, "Current feedback above test limit")


VOLTAGE_FLAG = "Voltage flag seen during the move or the torque-off check. Diagnostic only."


def trial(bus, pump, samples, report):
    for m in IDS:
        d = bus.read(m)
        require(d[40] == 0, f"Torque already on at ID {m}")
    d = bus.read()
    check(d)
    start = word(d, 56)
    require(START[0] <= start <= START[1] and d[40] == 0 and d[66] == 0
            and d[41:50] == bytes(7) + pack("<H", 1000), "Ankle state changed")
    report.append(f"Start {start} ticks, {d[62]/10} V, {d[63]} C")
    pump()
    began = time.monotonic()
    previous = began

    def observe(goal, active=True):
        nonlocal previous
        pump()
        d = bus.read()
        now = time.monotonic()
        pos = word(d, 56)
        samples.append((round(now-began, 3), goal, pos, d[40], d[62], d[63], word(d, 69)))
        require(now-previous < 0.18 and now-began < 8, "Timing watchdog")
        previous = now
        check(d, bus.powered)
        require(word(d, 48) == LIMIT, "Torque limit readback failed")
        require(d[41] == ACC and word(d, 46) == SPEED and word(d, 42) == goal,
                "Goal or motion profile readback failed")
        require(start-8 <= pos <= goal+8 and goal-pos <= 24, "Tracking error")
        require(d[40] == 1 or (not active and d[40] == 0), "Torque state changed")
        return d

    try:
        bus.write14(bytes([48, LIMIT, 0]))
        d = bus.read()
        check(d)
        require(d[40] == 0 and word(d, 48) == LIMIT and word(d, 56) == start
                and not d[66], "Preload check failed")
        pump()
        require(time.monotonic() - began < 0.15, "Stale position")
        bus.write14(bytes([41, ACC]) + pack("<HHH", start, 0, SPEED))
        # A goal write can already energise the servo. From here until the
        # release command, low voltage and the voltage flag are diagnostic.
        bus.powered = True
        if observe(start, False)[40] == 0:
            bus.write14(bytes([40, 1]))
        observe(start)
        bus.armed = True
        for _ in range(10):
            time.sleep(0.02)
            observe(start)
        target = start
        while target < ZERO:
            pump()
            require(time.monotonic()-previous < 0.10, "Stale feedback")
            target = min(target + 4, ZERO)
            bus.write14(bytes([42]) + pack("<H", target))
            observe(target)
            time.sleep(0.018)
            observe(target)
            time.sleep(0.018)
        deadline = time.monotonic() + 0.5
        while abs(word(observe(ZERO), 56) - ZERO) > 8:
            require(time.monotonic() < deadline, "Did not settle")
            time.sleep(0.016)
        hold = time.monotonic()
        while time.monotonic() - hold < 2:
            time.sleep(0.02)
            require(abs(word(observe(ZERO), 56)-ZERO) <= 8, "Drift during hold")
        report.append(f"Held {samples[-1][2]} ticks for {time.monotonic()-hold:.2f} s")
    finally:
        if not bus.release():
            report.append("CUT POWER NOW. Torque off unconfirmed.")
            raise RuntimeError(report[-1])
        report.append("ID 14 torque OFF verified")
        if bus.flagged:
            report.append(VOLTAGE_FLAG)
    for m in IDS:
        require(bus.read(m, voltage_ok=True)[40] == 0, f"Check ID {m}: torque on")
    report.append("Torque OFF verified on all 14")
    if bus.flagged and VOLTAGE_FLAG not in report:
        report.append(VOLTAGE_FLAG)


def window():
    root = tk.Tk()
    root.title("Barnaby  |  Right ankle only")
    panel = ttk.Frame(root, padding=22)
    panel.pack()
    ttk.Label(panel, text="ID 14    Right ankle to assembly zero", font=("Segoe UI", 16, "bold")).pack()
    label = ttk.Label(panel, text="Keep Barnaby on the stand, foot clear, hands away.\n"
                      "Keep the battery switch within reach. Cut power if motion is unexpected.\n"
                      f"Start moves the ankle about {(ZERO - sum(START) / 2) * 360 / 4096:.0f} degrees, "
                      "holds 2 seconds, then releases.\n"
                      "Esc requests a stop. A USB failure can prevent software release.",
                      justify="left", font=("Segoe UI", 11), wraplength=570)
    label.pack(pady=18)
    running = stopped = False
    def stop(event=None):
        nonlocal stopped
        if running:
            stopped = True
        else:
            root.destroy()

    def pump():
        root.update()
        require(not stopped, "Stopped by operator")

    def run():
        nonlocal running
        if running:
            return
        running = True
        start_button.configure(state="disabled")
        stop_button.configure(text="STOP  (Esc)")
        log = Path(__file__).resolve().parents[2] / time.strftime("ankle14_%Y%m%d_%H%M%S.txt")
        report, samples = [], []
        try:
            log.write_text("Test started\n", encoding="utf-8")
            ports = [p.device for p in comports() if (p.vid, p.pid, p.serial_number) == ADAPTER]
            require(len(ports) == 1, "Adapter mismatch")
            label.configure(text="Checking all 14, then moving ID 14. Keep clear.\n"
                            "Use the battery switch if motion is unexpected.")
            pump()
            with serial.Serial(ports[0], 1_000_000, timeout=0.045, write_timeout=0.045) as port:
                trial(Bus(port), pump, samples, report)
            report.insert(0, "Test complete")
        except Exception as exc:
            report.insert(0, f"STOPPED: {exc}")
        finally:
            running = False
            label.configure(text="\n".join(report), foreground="#095840" if report[0]=="Test complete" else "#a72920")
            stop_button.configure(text="Close")
            with log.open("a", encoding="utf-8") as file:
                print(*report, sep="\n", file=file)
                print("s goal ticks torque decivolts tempC raw_current", file=file)
                for row in samples:
                    print(*row, file=file)
    start_button = ttk.Button(panel, text="Start right ankle test", command=run)
    start_button.pack(side="left", ipady=7)
    stop_button = ttk.Button(panel, text="Cancel", command=stop)
    stop_button.pack(side="right", ipady=7)
    root.protocol("WM_DELETE_WINDOW", stop)
    root.bind("<Escape>", stop)
    root.mainloop()


if __name__ == "__main__":
    window()
