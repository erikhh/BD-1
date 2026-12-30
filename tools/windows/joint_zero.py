"""Barnaby supervised assembly-zero tests. Each Start can move one servo."""
import json
import runpy
import sys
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
ORDER = (24, 13, 23, 12, 22, 11, 21, 10, 20, 32, 33, 31, 30)
# Conservative per-joint envelope for this supervised session. Refresh if the
# stand or passive limb motion changes the preview. Never chase a changed pose.
MAX_TRAVEL = {24: 220, 13: 380, 23: 353, 12: 180, 22: 150, 11: 90, 21: 90,
              10: 90, 20: 90, 32: 70, 33: 120, 31: 70, 30: 70}
JOINTS = config["JOINTS"]
ALL_ZERO = sys.argv[1:] == ["--all-zero"]
RECENTRE = ALL_ZERO or sys.argv[1:] == ["--recentre"]
TOLERANCE = 2
if RECENTRE:
    # Begin with the displaced hip, then check every remaining joint.
    ORDER = (12, 14) + tuple(m for m in ORDER if m != 12)
    MAX_TRAVEL = dict.fromkeys(ORDER, 32)
    MAX_TRAVEL.update({12: 90, 24: 90})  # Within previously tested hip and foot travel.


if ALL_ZERO:
    # Each index requires a separate local Start. Leave the previously stopped hip last.
    ORDER = (14, 23, 13, 21, 22, 20, 11, 10, 32, 33, 31, 30, 24, 12)
    MAX_TRAVEL = dict.fromkeys(ORDER, 113)  # Under ten degrees.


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


if ALL_ZERO:
    # A goal that ID 24 may still hold, accepted beside the fresh and centred profiles.
    LEFT_ANKLE_GOAL = local("left_ankle_goal")
    require(type(LEFT_ANKLE_GOAL) is int and 0 <= LEFT_ANKLE_GOAL <= 4095,
            "zero.local: left_ankle_goal must be a whole number of ticks from 0 to 4095")


def word(d, addr):
    return int.from_bytes(d[addr:addr+2], "little")


def packet(motor, instruction, params):
    body = bytes([motor, len(params) + 2, instruction]) + params
    return b"\xff\xff" + body + bytes([~sum(body) & 255])


class Bus:
    def __init__(self, port, motor):
        require(motor in ORDER, 'Unapproved motor')
        self.motor = motor
        self.preload = None
        self.port = port
        self.last = None
        self.armed = False
        # Set with the first goal write, cleared by the release command.
        self.powered = False
        self.flagged = False

    def read(self, motor=None, voltage_ok=False):
        if motor is None:
            motor = self.motor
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

    def command(self, fields):
        # No EEPROM, broadcasts, arbitrary target, speed or torque values.
        if fields == bytes([48, LIMIT, 0]):
            require(self.last is None and not self.armed, "Limit sequence")
        elif len(fields) == 8 and fields[0:2] == bytes([41, ACC]):
            start = word(fields, 2)
            require(self.last is None and start == self.preload and abs(start-ZERO) <= MAX_TRAVEL[self.motor]
                    and fields[4:] == pack("<HH", 0, SPEED), "Unsafe first goal")
            self.last = start
        elif fields == bytes([40, 1]):
            require(self.last is not None and not self.armed, "No verified goal")
        elif len(fields) == 3 and fields[0] == 42:
            target = word(fields, 1)
            require(self.armed and 0 < abs(target-self.last) <= 4
                    and min(self.last, ZERO) <= target <= max(self.last, ZERO), "Unsafe step")
            self.last = target
        else:
            require(fields == OFF, "Forbidden write")
            self.armed = self.powered = False
        require(self.motor in ORDER, "Unexpected target ID")
        frame = packet(self.motor, 3, fields)
        require(self.port.write(frame) == len(frame), "Incomplete command")
        # The next READ verifies actual state.
        time.sleep(0.005)

    def release(self):
        for _ in range(3):
            try:
                self.command(OFF)
                if self.read(voltage_ok=True)[40] == 0:
                    return True
            except Exception:
                pass
        return False


def check(d, confirm=False, powered=False):
    require(d[33] == 0 and d[55] == 1 and not d[64] and word(d, 31) == 0,
            "Mode, lock, pending write or offset changed")
    require(word(d, 9) == 0 and word(d, 11) == 4095 and d[14] == 80, "Limits changed")
    # Re-read a marginal sample once before taking another step. No retry on
    # severe readings, servo faults, stalls, bad packets or high current.
    # Once torque is on, a low supply reading is diagnostic and has no lower bound.
    require((powered or (60 if confirm else 65) <= d[62]) and d[62] < 80
            and 5 <= d[63] < (55 if confirm else 45), f"Supply or temperature: {d[62]/10} V, {d[63]} C")
    require(word(d, 69) <= 100, "Current feedback above test limit")


FRESH = bytes(7) + pack("<H", 1000)
CENTRED = pack("<BHHHH", ACC, ZERO, 0, SPEED, LIMIT)
VOLTAGE_FLAG = "Voltage flag seen during the move or the torque-off check. Diagnostic only."


def starting_profile(d):
    # A power cycle resets the motion profile. A previously completed joint
    # retains the reduced limit and its centred goal until the next power cycle.
    if ALL_ZERO:
        return (d[41:50] in (FRESH, CENTRED) or
                (d[5] == 24 and d[41:50] == pack("<BHHHH", ACC, LEFT_ANKLE_GOAL, 0, SPEED, LIMIT)))
    return d[41:50] == (CENTRED if RECENTRE else FRESH)


def ready(bus):
    for m in IDS:
        d = bus.read(m)
        require(d[40] == 0, f"Torque already on at ID {m}")
    d = bus.read()
    check(d)
    start = word(d, 56)
    require(bus.motor != 23 or start >= ZERO - 240, "Left knee past reverse travel bound")
    require(d[40] == 0 and d[66] == 0, "Joint is moving or torque is on")
    require(starting_profile(d), "Motion settings changed")
    if ALL_ZERO:
        if bus.motor == 12:
            require(d[63] < 35, "Right hip not cool at preflight")
    require(abs(start-ZERO) <= MAX_TRAVEL[bus.motor], f"Outside travel bound at {start} ticks")
    return d


def trial(bus, pump, samples, report, preview):
    d = ready(bus)
    start = word(d, 56)
    require(abs(start - preview) <= (1 if RECENTRE else 4), "Position changed since preview")
    if RECENTRE and not ALL_ZERO:
        require(abs(start-ZERO) > TOLERANCE, "Already within two ticks of zero")
    report.append(f"Start {start} ticks, {d[62]/10} V, {d[63]} C")
    pump()
    began = time.monotonic()
    previous = began

    def observe(goal, active=True, recheck=False):
        nonlocal previous
        pump()
        d = bus.read()
        now = time.monotonic()
        pos = word(d, 56)
        samples.append((round(now-began, 3), goal, pos, d[40], d[62], d[63], word(d, 69)))
        require(now-previous < 0.18 and now-began < 8, "Timing watchdog")
        previous = now
        check(d, confirm=ALL_ZERO and not recheck, powered=bus.powered)
        require(word(d, 48) == LIMIT, "Torque limit readback failed")
        require(d[41] == ACC and word(d, 46) == SPEED and word(d, 42) == goal,
                "Goal or motion profile readback failed")
        require((pos-start)*direction >= -8 and -8 <= (goal-pos)*direction <= 24, "Tracking error")
        require(d[40] == 1 or (not active and d[40] == 0), "Torque state changed")
        # Low voltage triggers a re-read only before torque is on.
        if ALL_ZERO and (not bus.powered and d[62] < 65 or d[63] >= 45):
            time.sleep(0.01)
            return observe(goal, active, recheck=True)
        return d

    try:
        if d[41:50] == FRESH:
            bus.command(bytes([48, LIMIT, 0]))
        d = bus.read()
        check(d)
        require(d[40] == 0 and word(d, 48) == LIMIT and abs(word(d, 56) - start) <= 1
                and not d[66], "Preload check failed")
        pump()
        require(time.monotonic() - began < 0.15, "Stale position")
        start = word(d, 56)
        direction = 1 if start <= ZERO else -1
        bus.preload = start
        bus.command(bytes([41, ACC]) + pack("<HHH", start, 0, SPEED))
        # A goal write can already energise the servo. From here until the
        # release command, low voltage and the voltage flag are diagnostic.
        bus.powered = True
        if observe(start, False)[40] == 0:
            bus.command(bytes([40, 1]))
        observe(start)
        bus.armed = True
        for _ in range(10):
            time.sleep(0.02)
            observe(start)
        target = start
        while target != ZERO:
            pump()
            require(time.monotonic()-previous < 0.10, "Stale feedback")
            target += direction * min(4, abs(ZERO-target))
            bus.command(bytes([42]) + pack("<H", target))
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
        report.append(f"ID {bus.motor} torque OFF verified")
        if bus.flagged:
            report.append(VOLTAGE_FLAG)
    for m in IDS:
        require(bus.read(m, voltage_ok=True)[40] == 0, f"Check ID {m}: torque on")
    report.append("Torque OFF verified on all 14")
    if bus.flagged and VOLTAGE_FLAG not in report:
        report.append(VOLTAGE_FLAG)


def connect():
    ports = [p.device for p in comports() if (p.vid, p.pid, p.serial_number) == ADAPTER]
    require(len(ports) == 1, "Adapter mismatch")
    return serial.Serial(ports[0], 1_000_000, timeout=0.045, write_timeout=0.045)


def relaxed(port, completed=()):
    bus = Bus(port, ORDER[0])
    positions = {}
    for m in IDS:
        d = bus.read(m)
        require(d[40] == 0 and not d[66], f"ID {m} moving or torque on")
        require(starting_profile(d) and (m not in completed or d[41:50] == CENTRED),
                f"ID {m} profile changed")
        positions[m] = word(d, 56)
    return positions


def window():
    root = tk.Tk()
    root.title("Barnaby  |  One joint at a time")
    panel = ttk.Frame(root, padding=22)
    panel.pack()
    heading = ttk.Label(panel, font=("Segoe UI", 16, "bold"))
    heading.pack(anchor="w")
    label = ttk.Label(panel, font=("Segoe UI", 12), wraplength=600)
    label.pack(anchor="w", pady=12)
    ttk.Label(panel, text="Secure the torso. Keep hands away and both feet clear of the floor and stand.\n"
              "One click moves only the displayed joint, holds for 2 s, then releases.\n"
              "Keep the battery switch in reach. Cut power if anything moves unexpectedly.\n"
              "Esc requests a stop. A USB failure can prevent software release.",
              justify="left", font=("Segoe UI", 11)).pack(anchor="w")
    last = ttk.Label(panel, font=("Segoe UI", 10), wraplength=600)
    last.pack(anchor="w", pady=12)
    folder = Path(__file__).resolve().parents[2] / time.strftime("joint_zero_%Y%m%d_%H%M%S")
    folder.mkdir()
    index = preview = 0
    require(RECENTRE or len(sys.argv) == 1, "Unknown option")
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

    def prepare():
        nonlocal preview, index
        if running:
            return
        start_button.configure(state="disabled")
        if RECENTRE:
            try:
                with connect() as port:
                    pos = relaxed(port, ORDER[:index])
                while not ALL_ZERO and index < len(ORDER) and abs(pos[ORDER[index]]-ZERO) <= TOLERANCE:
                    index += 1
                with (folder / "relaxed.log").open("a", encoding="utf-8") as file:
                    print(index, pos, file=file)
            except Exception as exc:
                label.configure(text=f"Read-only check stopped: {exc}", foreground="#a72920")
                refresh.configure(state="normal")
                return
            if index == len(ORDER):
                worst = max(pos, key=lambda m: abs(pos[m]-ZERO))
                heading.configure(text="Assembly zero pass complete")
                label.configure(text=f"All 14 torque OFF. Largest relaxed error: "
                                f"{abs(pos[worst]-ZERO)} ticks (ID {worst}).")
                refresh.configure(state="disabled")
                return
        if index == len(ORDER):
            heading.configure(text="All 13 tests completed")
            label.configure(text="All 14 report torque OFF. You can close this window.")
            return
        refresh.configure(state="normal")
        motor = ORDER[index]
        name = JOINTS[motor].replace("_", " ")
        heading.configure(text=f"{index+1} / {len(ORDER)}     ID {motor}    {name.title()}")
        try:
            with connect() as port:
                d = ready(Bus(port, motor))
            preview = word(d, 56)
            if RECENTRE and not ALL_ZERO:
                require(abs(preview-ZERO) > TOLERANCE, "Already centred. Refresh to check again.")
        except Exception as exc:
            label.configure(text=f"Read-only check stopped: {exc}", foreground="#a72920")
            (folder / "paused.txt").write_text(f"ID {motor}: {exc}", encoding="utf-8")
            return
        with (folder / "preview.log").open("a", encoding="utf-8") as file:
            print(motor, preview, file=file)
        notice = {12: "Check hip clearance and heat before Start.",
                  24: "Check ankle cable and clearance before Start."}.get(
                  motor, "Torque off. Check the path before starting this joint.")
        label.configure(text=f"{preview} to 2048 ticks   ({(ZERO-preview)*360/4096:+.1f} degrees)\n{notice}",
                        foreground="#934600" if motor == 12 else "#095840")
        start_button.configure(text=f"Start ID {motor}  -  {name}", state="normal")

    def run():
        nonlocal running, index
        if running or start_button.instate(["disabled"]):
            return
        running = True
        refresh.configure(state="disabled")
        start_button.configure(state="disabled")
        stop_button.configure(text="STOP  (Esc)")
        motor = ORDER[index]
        log = folder / f"{index+1:02d}_id{motor}.txt"
        report, samples = [], []
        try:
            log.write_text(f"ID {motor}  {JOINTS[motor]}\n", encoding="utf-8")
            label.configure(text=f"Testing ID {motor}. Keep clear until release is confirmed.")
            pump()
            with connect() as port:
                bus = Bus(port, motor)
                if ALL_ZERO:
                    current = word(ready(bus), 56)
                    if abs(current-preview) > 1:
                        raise RuntimeError("Pose changed. Refresh preview before starting")
                trial(bus, pump, samples, report, preview)
            report.insert(0, "Test complete")
        except Exception as exc:
            if not report and "Pose changed" in str(exc):
                refresh.configure(state="normal")
            report.insert(0, f"STOPPED: {exc}")
        finally:
            running = False
            ok = bool(report and report[0] == "Test complete")
            stop_button.configure(text="Close")
            label.configure(text="\n".join(report), foreground="#095840" if ok else "#a72920")
            with log.open("a", encoding="utf-8") as file:
                print(*report, sep="\n", file=file)
                print("s goal ticks torque decivolts tempC raw_current", file=file)
                for row in samples:
                    print(*row, file=file)
        if ok:
            last.configure(text=f"ID {motor} finished at {samples[-1][2]} ticks. All 14 released.")
            index += 1
            root.after(1400, prepare)

    start_button = ttk.Button(panel, text="Checking...", command=run, state="disabled", takefocus=False)
    start_button.pack(side="left", ipady=7)
    refresh = ttk.Button(panel, text="Refresh preview", command=prepare, state="disabled")
    refresh.pack(side="left", padx=8, ipady=7)
    stop_button = ttk.Button(panel, text="Close", command=stop)
    stop_button.pack(side="right", ipady=7)
    root.protocol("WM_DELETE_WINDOW", stop)
    root.bind("<Escape>", stop)
    root.after(250, prepare)
    root.mainloop()


if __name__ == "__main__":
    window()
