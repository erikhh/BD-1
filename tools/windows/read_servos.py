"""Barnaby Windows diagnostic. Only unicast STS3215 READs, no runtime startup."""

import argparse
from pathlib import Path
import time

import serial
from serial.tools.list_ports_windows import comports

# Expected mapping from rustypot_position_hwi.HWI, not a physical verification.
JOINTS = {
    10: "right_hip_yaw", 11: "right_hip_roll", 12: "right_hip_pitch",
    13: "right_knee", 14: "right_ankle",
    20: "left_hip_yaw", 21: "left_hip_roll", 22: "left_hip_pitch",
    23: "left_knee", 24: "left_ankle",
    30: "neck_pitch", 31: "head_pitch", 32: "head_yaw", 33: "head_roll",
}
# Match this adapter even if Windows reassigns its COM number.
serial_id = Path(__file__).with_name("adapter.local").read_text(encoding="ascii").strip()
if not serial_id.isalnum():
    raise ValueError("Expected the USB adapter serial number in adapter.local")
ADAPTER = (0x1A86, 0x55D3, serial_id)


def read_feedback(bus, motor):
    if motor not in JOINTS:
        raise ValueError("Unexpected motor ID")
    # Same framing as pypot v1 DxlReadDataPacket. READ 10 bytes from 56 to 65.
    body = bytes((motor, 4, 0x02, 56, 10))
    request = b"\xff\xff" + body + bytes((~sum(body) & 255,))
    bus.reset_input_buffer()
    if bus.write(request) != len(request):
        raise serial.SerialException("Incomplete READ request")
    reply = bus.read(16)
    if len(reply) != 16 or reply[:4] != bytes((255, 255, motor, 12)):
        raise ValueError(reply.hex(" ") if reply else "timeout")
    if sum(reply[2:]) & 255 != 255:
        raise ValueError("bad checksum")
    data = reply[5:-1]
    return int.from_bytes(data[:2], "little"), data[6] / 10, data[7], reply[4], data[9]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--passes", type=int, default=5)
    args = parser.parse_args()
    if args.passes < 1:
        parser.error("--passes must be positive")
    ports = [p.device for p in comports() if (p.vid, p.pid, p.serial_number) == ADAPTER]
    if len(ports) != 1:
        raise SystemExit("Cannot uniquely identify Barnaby's CH343. No port opened.")

    print(f"{ports[0]} at 1000000 baud, {args.passes} passes")
    samples = {motor: [] for motor in JOINTS}
    with serial.Serial(ports[0], 1_000_000, timeout=0.1, write_timeout=0.1) as bus:
        for i in range(args.passes):
            for motor in JOINTS:
                try:
                    samples[motor].append(read_feedback(bus, motor))
                except ValueError as exc:
                    print(f"Pass {i+1}, ID {motor}: {exc}")
                time.sleep(0.005)

    print("ID Expected joint   Valid      Last ticks   V    C   Error/Status (all seen)")
    healthy = True
    for motor, rows in samples.items():
        count = f"{len(rows)}/{args.passes}"
        prefix = f"{motor} {JOINTS[motor]:16} {count:10}"
        if not rows:
            print(prefix, "no valid reply")
            healthy = False
            continue
        pos, volts, temp, _, _ = rows[-1]
        flags = sorted({(err, status) for *_, err, status in rows})
        codes = " ".join(f"0x{err:02X}/0x{status:02X}" for err, status in flags)
        print(f"{prefix} {pos:6}    {volts:4.1f}  {temp:3}   {codes}")
        if len(rows) != args.passes or flags != [(0, 0)]:
            healthy = False
    total = sum(map(len, samples.values()))
    print(f"{sum(map(bool, samples.values()))}/{len(JOINTS)} IDs, "
          f"{total}/{args.passes * len(JOINTS)} valid replies")
    return 0 if healthy else 1


if __name__ == "__main__":
    raise SystemExit(main())
