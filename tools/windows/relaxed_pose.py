"""Show relaxed joint errors relative to assembly zero. READ requests only."""
import runpy
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk
import serial
from serial.tools.list_ports_windows import comports

config = runpy.run_path(str(Path(__file__).with_name("read_servos.py")))
JOINTS = config["JOINTS"]
ADAPTER = config["ADAPTER"]
flagged = set()  # IDs that reported the voltage flag.


def read(bus, motor):
    if motor not in JOINTS:
        raise ValueError("Invalid ID")
    body = bytes([motor, 4, 2, 40, 26])
    request = b"\xff\xff" + body + bytes([~sum(body) & 255])
    bus.reset_input_buffer()
    if bus.write(request) != len(request):
        raise RuntimeError("Incomplete read")
    r = bus.read(32)
    if len(r) != 32 or r[:4] != bytes([255, 255, motor, 28]) or sum(r[2:]) % 256 != 255:
        raise RuntimeError(f"Bad reply from ID {motor}")
    # Bit 0 of the error byte and of the status register is the voltage flag. Diagnostic only.
    if r[4] & ~1 or r[5] or r[30] & ~1:
        raise RuntimeError(f"ID {motor}: torque {r[5]}, error {r[4]}, status {r[30]}")
    if (r[4] | r[30]) & 1:
        flagged.add(motor)
    return int.from_bytes(r[21:23], "little")


def window():
    root = tk.Tk()
    root.title("Barnaby  |  Assembly zero  |  Read only")
    pane = ttk.Frame(root, padding=16)
    pane.pack()
    status = ttk.Label(pane, text="Checking torque...", font=("Segoe UI", 13, "bold"))
    status.grid(row=0, columnspan=4, sticky="w", pady=6)
    for i, title in enumerate(("ID    Joint", "Ticks", "From 2048", "Degrees")):
        ttk.Label(pane, text=title, font=("Segoe UI", 10, "bold")).grid(row=1, column=i, padx=8, sticky="w")
    cells = {}
    for j, (m, name) in enumerate(JOINTS.items(), 2):
        ttk.Label(pane, text=f"{m}    {name.replace('_',' ')}", font=("Segoe UI", 11)).grid(row=j, column=0, sticky="w", padx=8)
        cells[m] = []
        for i in range(1,4):
            w = ttk.Label(pane, text="-", anchor="e", width=9, font=("Consolas", 12))
            w.grid(row=j,column=i,padx=8,pady=1)
            cells[m].append(w)
    ttk.Label(pane,text="Green = within 2 ticks. No motor commands. Close to release the adapter.").grid(row=16,columnspan=4,pady=8)
    ttk.Button(pane,text="Close",command=root.destroy).grid(row=17,columnspan=4)
    port = None
    log = Path(__file__).resolve().parents[2] / time.strftime("relaxed_%Y%m%d_%H%M%S.csv")
    started = time.monotonic()
    def poll():
        nonlocal port
        try:
            if time.monotonic()-started > 300:
                raise RuntimeError("Five-minute session ended")
            if port is None:
                ports = [p.device for p in comports() if (p.vid,p.pid,p.serial_number)==ADAPTER]
                if len(ports) != 1:
                    raise RuntimeError("Check adapter")
                port = serial.Serial(ports[0],1_000_000,timeout=0.07,write_timeout=0.07)
                with log.open("x") as f:
                    print("seconds",*JOINTS,sep=",",file=f)
            pos = {m:read(port,m) for m in JOINTS}
            for m, p in pos.items():
                diff = p-2048
                for cell, value in zip(cells[m], (str(p),f"{diff:+d}",f"{diff*360/4096:+.2f}")):
                    cell.configure(text=value, foreground="#126346" if abs(diff)<=2 else "#9a4500")
            count = sum(abs(p-2048)<=2 for p in pos.values())
            note = f"     |     Voltage flag seen at ID {', '.join(map(str, sorted(flagged)))}" if flagged else ""
            status.configure(text=f"Torque off on all 14     |     {count}/14 near zero{note}")
            with log.open("a") as f:
                print(round(time.monotonic()-started,2),*pos.values(),sep=",",file=f)
            root.after(200,poll)
        except Exception as exc:
            if port:
                port.close()
            status.configure(text=f"Stopped: {exc}",foreground="#932313")
            for row in cells.values():
                for w in row:
                    w.configure(text="-")
    root.after(100,poll)
    try:
        root.mainloop()
    finally:
        if port:
            port.close()


if __name__ == "__main__":
    window()
