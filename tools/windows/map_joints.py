from pathlib import Path
import csv
import runpy
import tkinter as tk
from tkinter import ttk
import time
import serial
from serial.tools.list_ports_windows import comports

config = runpy.run_path(str(Path(__file__).with_name("read_servos.py")))
JOINTS = config["JOINTS"]
ADAPTER = config["ADAPTER"]


def connect():
    ports = [p.device for p in comports() if (p.vid, p.pid, p.serial_number) == ADAPTER]
    if len(ports) != 1:
        raise RuntimeError("Cannot uniquely identify Barnaby's CH343")
    return serial.Serial(ports[0], 1_000_000, timeout=0.1, write_timeout=0.1)


def sample(bus, motor):
    if motor not in JOINTS:
        raise ValueError("Unexpected motor ID")
    # Only READ, registers 40..65 inclusive (torque, position and status).
    body = bytes((motor, 4, 0x02, 40, 26))
    request = b"\xff\xff" + body + bytes((~sum(body) & 255,))
    bus.reset_input_buffer()
    if bus.write(request) != len(request):
        raise RuntimeError("Incomplete READ request")
    reply = bus.read(32)
    if (len(reply) != 32 or reply[:4] != bytes((255, 255, motor, 28))
            or sum(reply[2:]) & 255 != 255):
        raise RuntimeError(f"ID {motor}: missing or corrupt reply")
    data = reply[5:-1]
    return data[0], int.from_bytes(data[16:18], "little"), reply[4], data[25]


STEPS = [14, 13, 12, 11, 10, 24, 23, 22, 21, 20, 32, 33, 31, 30]
HINT = {
    "ankle": "Cradle the shin and rock the foot slightly relative to it. The leg can sway.",
    "knee": "Support the thigh and gently bend and unbend the knee.",
    "hip_pitch": "Support the body and swing the thigh slightly forward or back.",
    "hip_roll": "Support the body and move the thigh slightly out to the side.",
    "hip_yaw": "Turn the whole leg slightly about the vertical hip axis.",
    "head_yaw": "Support the neck and turn the head slightly left or right.",
    "head_roll": "Support the neck and tilt one side of the head down.",
    "head_pitch": "Support the neck and nod the head slightly.",
    "neck_pitch": "Pivot the neck at its base. Let the head follow the neck.",
}
FLAGGED = set()  # IDs that reported the voltage flag.


def positions(bus):
    result = {}
    for motor in JOINTS:
        torque, pos, err, status = sample(bus, motor)
        # Bit 0 of the error byte and of the status register is the voltage flag. Diagnostic only.
        if torque or err & ~1 or status & ~1 or pos > 4095:
            raise RuntimeError(f"ID {motor}: torque {torque}, error {err}, status {status}, ticks {pos}")
        if (err | status) & 1:
            FLAGGED.add(motor)
        result[motor] = pos
    return result


class Motion:
    """Track alternating strokes, ignoring small reversals and one-way drift."""
    def __init__(self, pos):
        self.last = pos
        self.x = self.pivot = self.tip = self.direction = 0
        self.strokes = []
        self.score = self.peak = 0

    def add(self, pos):
        self.x += (pos - self.last + 2048) % 4096 - 2048
        self.last = pos
        self.peak = max(self.peak, abs(self.x))
        if not self.direction:
            if abs(self.x) < 6:
                return
            self.direction = 1 if self.x > 0 else -1
            self.tip = self.x
        advance = (self.x - self.tip) * self.direction
        if advance > 0:
            self.tip = self.x
        elif advance <= -6:
            self.strokes.append(abs(self.tip - self.pivot))
            self.pivot, self.tip = self.tip, self.x
            self.direction *= -1
        # A score of N requires four successive alternating strokes of >= N ticks.
        if len(self.strokes) >= 3:
            span = min(*self.strokes[-3:], abs(self.tip - self.pivot))
            self.score = max(self.score, span)


def rank(traces, current):
    for motor, pos in current.items():
        traces[motor].add(pos)
    return sorted(traces, key=lambda m: (traces[m].score, traces[m].peak), reverse=True)


def classify(traces, order, target, used):
    first, second = order[:2]
    strength = traces[first].score
    if strength < 16:
        return "insufficient"
    if strength < 2 * traces[second].score:
        return "ambiguous"
    if first in used:
        return "duplicate"
    return "candidate" if first == target else "unexpected"


class Guide:
    def __init__(self, root):
        self.root = root
        self.bus = None
        self.timer = None
        self.index = 0
        self.results = {}
        self.used = set()
        self.log = Path(__file__).resolve().parents[2] / time.strftime("joint_rock_%Y%m%d_%H%M%S.csv")
        with self.log.open("x", newline="") as file:
            csv.writer(file).writerow(["physical_joint", "expected_id", "leading_id", "result",
                                       *[f"repeat_{m}" for m in JOINTS],
                                       *[f"peak_{m}" for m in JOINTS]])
        root.title("Barnaby  |  Rocking test (read-only)")
        root.protocol("WM_DELETE_WINDOW", self.close)
        panel = ttk.Frame(root, padding=22)
        panel.pack(fill="both", expand=True)
        def label(size=11, bold=False):
            widget = ttk.Label(panel, font=("Segoe UI", size, "bold" if bold else "normal"),
                               wraplength=620, justify="left")
            widget.pack(anchor="w", pady=5)
            return widget
        self.step = label(11, True)
        self.title = label(19, True)
        self.hint = label(13)
        label().configure(text="Use Barnaby's own left and right. Support the body and limb. "
                          "Never force a joint. Stop if it resists or a cable pulls.")
        ttk.Separator(panel).pack(fill="x", pady=10)
        self.status = label(12, True)
        self.live = label(11)
        self.live.configure(justify='left')
        buttons = ttk.Frame(panel)
        buttons.pack(anchor="w", pady=14)
        self.start = ttk.Button(buttons, text="Start reading", command=self.begin)
        self.record = ttk.Button(buttons, text="Save & next", command=self.accept)
        self.skip = ttk.Button(buttons, text="Skip joint", command=lambda: self.save(None))
        for button in (self.start, self.record, self.skip, ttk.Button(buttons, text="Close", command=self.close)):
            button.pack(side="left", padx=(0, 10), ipady=5)
        self.progress = label()
        label(9).configure(text="Results saved in Barnaby / " + self.log.name)
        self.show_step()

    def stop(self):
        if self.timer is not None:
            self.root.after_cancel(self.timer)
            self.timer = None
        if self.bus is not None:
            self.bus.close()
            self.bus = None
        self.record.configure(state="disabled")

    def close(self):
        self.stop()
        self.root.destroy()

    def show_step(self):
        count = list(self.results.values()).count("candidate")
        self.progress.configure(text=f"{count} expected candidates    |    {self.index - count} for review"
                                "    |    Read-only, no mapping changes")
        self.live.configure(text="")
        self.start.configure(text="Start reading")
        if self.index == len(STEPS):
            self.step.configure(text="SESSION COMPLETE")
            self.title.configure(text=f"{count} expected candidates out of 14")
            self.hint.configure(text="Review the CSV before drawing conclusions. The adapter is closed.")
            self.status.configure(text="Repeated movement alone cannot prove the mapping.", foreground="#263546")
            self.start.configure(state="disabled")
            self.skip.configure(state="disabled")
            return
        self.target = STEPS[self.index]
        name = JOINTS[self.target]
        self.step.configure(text=f"JOINT {self.index + 1} OF 14    /    EXPECTED ID {self.target}")
        self.title.configure(text=name.replace("_", " ").capitalize())
        self.hint.configure(text=HINT[name.removeprefix("left_").removeprefix("right_")])
        self.status.configure(text="Click Start reading. Wait for the torque check before moving.", foreground="#263546")

    def begin(self):
        self.stop()
        self.live.configure(text="")
        try:
            self.bus = connect()
            self.traces = {m: Motion(pos) for m, pos in positions(self.bus).items()}
            self.started = time.monotonic()
            self.start.configure(text="Try again")
            self.poll()
        except (RuntimeError, OSError) as exc:
            self.fail(exc)

    def fail(self, exc):
        self.stop()
        self.status.configure(text="Stop moving. Reading paused.", foreground="#a02a19")
        self.live.configure(text=str(exc))

    def measure(self):
        if time.monotonic() - self.started > 120:
            raise RuntimeError("Two-minute pause. Start again when ready.")
        self.order = rank(self.traces, positions(self.bus))
        self.result = classify(self.traces, self.order, self.target, self.used)

    def poll(self):
        self.timer = None
        try:
            self.measure()
        except (RuntimeError, OSError) as exc:
            self.fail(exc)
            return
        first = self.order[0]
        active = [f"ID {m}  {self.traces[m].score}" for m in self.order[:4] if self.traces[m].score]
        note = f"\nVoltage flag seen at ID {', '.join(map(str, sorted(FLAGGED)))}. Diagnostic only." if FLAGGED else ""
        self.live.configure(text="Repeated travel in ticks     " + ("     /     ".join(active) or "Waiting for two cycles") + note)
        messages = {
            "insufficient": "Torque off on all 14. Gently rock back and forth 3 times. Some drift is fine.",
            "ambiguous": "Several IDs follow the motion. Save for review or try again.",
            "duplicate": f"ID {first} already led another test. Save for review or try again.",
            "unexpected": f"ID {first} leads instead of {self.target}. Save for review or try again.",
            "candidate": f"ID {first} leads. Finish 3 cycles, then save as a candidate.",
        }
        color = "#085946" if self.result in ("insufficient", "candidate") else "#934600"
        self.status.configure(text=messages[self.result], foreground=color)
        self.record.configure(state="normal" if active else "disabled")
        self.timer = self.root.after(35, self.poll)

    def accept(self):
        if self.bus is None:
            return
        try:
            self.measure()
        except (RuntimeError, OSError) as exc:
            self.fail(exc)
            return
        self.save(self.order[0])

    def save(self, first):
        self.stop()
        result = self.result if first else "skipped"
        evidence = ([self.traces[m].score for m in JOINTS] + [self.traces[m].peak for m in JOINTS]
                    if first else [""] * (2 * len(JOINTS)))
        try:
            with self.log.open("a", newline="") as file:
                csv.writer(file).writerow([JOINTS[self.target], self.target, first, result, *evidence])
        except OSError as exc:
            self.fail(exc)
            return
        if result in ("candidate", "unexpected"):
            self.used.add(first)
        self.results[self.target] = result
        self.index += 1
        self.show_step()


if __name__ == "__main__":
    window = tk.Tk()
    Guide(window)
    window.mainloop()
