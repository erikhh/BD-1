"""Barnaby Pi hardware inventory and unicast STS3215 feedback, run with python3 -I.

No PWM, output GPIO changes, torque commands, audio capture, or IMU configuration.
The camera test captures a still to /dev/null. No photos are saved.
"""
import os
import pathlib
import socket
import subprocess
import sys
import time
from collections import defaultdict


def command(*args):
    print(">", " ".join(args), flush=True)
    try:
        return subprocess.run(args, timeout=16, check=False).returncode == 0
    except (OSError, subprocess.TimeoutExpired) as exc:
        print(exc)
        return False


def imu():
    # I2C register pointer followed by a byte read. No writes to register contents.
    for address in ("0x28", "0x29"):
        def read(register):
            return int(subprocess.check_output(
                ["/usr/sbin/i2cget", "-y", "1", address, register, "b"], timeout=3, text=True
            ).strip(), 16)
        try:
            if read("0x00") != 0xA0:
                continue
            mode = read("0x3d") & 0x0f
            self_test = read("0x36") & 0x0f
            error = read("0x3a")
            print("BNO055", address, "mode", hex(mode), "self-test", hex(self_test),
                  "system status", hex(read("0x39")), "system error", hex(error))
            ids = [read("0x00") for _ in range(5)]
            print("Chip ID repeats:", [hex(v) for v in ids])
            return self_test == 0x0f and error == 0 and all(v == 0xA0 for v in ids)
        except (OSError, subprocess.SubprocessError, ValueError) as exc:
            print(address, exc)
    return False


def servos():
    """Same READ and response layout as Open_Duck_Mini_Runtime/scripts/read_servos.py."""
    import fcntl
    import termios as t
    import select
    serial_id = pathlib.Path(__file__).with_name("adapter.local").read_text(encoding="ascii").strip()
    if not serial_id.isalnum():
        raise ValueError("Expected the USB adapter serial number in adapter.local")
    matches = []
    for tty in pathlib.Path('/sys/class/tty').glob('ttyACM*'):
        dev = (tty / 'device').resolve().parent
        try:
            identity = tuple((dev / x).read_text().strip().lower()
                             for x in ('idVendor', 'idProduct', 'serial'))
        except FileNotFoundError:
            continue
        if identity == ('1a86', '55d3', serial_id.lower()):
            matches.append('/dev/' + tty.name)
    if len(matches) != 1:
        raise ValueError('Expected exactly one matching Waveshare USB adapter. No port opened.')
    port = matches[0]
    print('Adapter', port)
    if subprocess.run(['fuser', port]).returncode != 1:
        raise ValueError('port in use or unavailable')
    ids = [10, 11, 12, 13, 14, 20, 21, 22, 23, 24, 30, 31, 32, 33]
    fd = os.open(port, os.O_NOCTTY | os.O_RDWR | os.O_NONBLOCK)

    def read_feedback(motor):
        if motor not in ids:
            raise ValueError('bad id')
        body = bytes((motor, 4, 0x02, 56, 10))  # READ ten bytes, registers 56 through 65
        request = bytes([255, 255]) + body + bytes((~sum(body) & 255,))
        t.tcflush(fd, t.TCIFLUSH)
        if os.write(fd, request) != 8:
            raise OSError('short READ')
        end = time.monotonic() + 0.1
        reply = b''
        while len(reply) < 16 and select.select([fd], [], [], max(0, end - time.monotonic()))[0]:
            chunk = os.read(fd, 16 - len(reply))
            if not chunk:
                break
            reply += chunk
        if len(reply) != 16 or reply[:4] != bytes((255, 255, motor, 12)) or sum(reply[2:]) & 255 != 255:
            raise ValueError(reply.hex() or 'timeout')
        data = reply[5:-1]
        return (int.from_bytes(data[:2], 'little'), data[6] / 10, data[7], reply[4], data[9])
    rows = defaultdict(list)
    try:
        old = t.tcgetattr(fd)
        fcntl.ioctl(fd, t.TIOCEXCL)
        a = t.tcgetattr(fd)
        a[:6] = [0, 0, t.CS8 | t.CREAD | t.CLOCAL, 0, t.B1000000, t.B1000000]
        a[6][t.VMIN] = 1
        a[6][t.VTIME] = 0
        t.tcsetattr(fd, t.TCSANOW, a)
        for k in range(5):
            for i in ids:
                try:
                    rows[i].append(read_feedback(i))
                except ValueError as exc:
                    print(k + 1, i, exc)
                time.sleep(0.007)
    finally:
        try:
            if 'old' in locals():
                t.tcsetattr(fd, t.TCSANOW, old)
        finally:
            os.close(fd)
    print('ID good last_position voltage_range temp_range error/status')
    for i in ids:
        r = rows[i]
        if not r:
            print(i, 'missing')
            continue
        print(i, len(r), r[-1][0], *[(min(vals), max(vals)) for vals in list(zip(*r))[1:3]], sorted(set((x[3:] for x in r))))
    print('Valid feedback:', sum(map(len, rows.values())), '/ 70')
    return all((len(rows[i]) == 5 and all((v[3:] == (0, 0) for v in rows[i])) for i in ids))


def main():
    if socket.gethostname().lower() != "bd-1" or sys.platform != "linux":
        sys.exit("Run this only on BD-1")
    ok = True
    for args in [
        ("uptime",), ("vcgencmd", "measure_temp"), ("vcgencmd", "get_throttled"),
        ("df", "-h", "/"), ("free", "-h"), ("systemctl", "--failed", "--no-pager"),
        ("pinctrl", "get", "0-27"), ("aplay", "-l"), ("arecord", "-l"), ("lsusb",),
        ("rpicam-still", "--list-cameras"),
        ("rpicam-still", "-n", "-t", "2000", "--width", "2304", "--height", "1296", "-o", "/dev/null"),
    ]:
        if not command(*args):
            ok = False
            print("Check failed:", args[0])
    for name, test in (("IMU communication", imu), ("Servo replies and flags", servos)):
        try:
            passed = test()
            ok &= passed
            print(name, "OK" if passed else "CHECK")
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            ok = False
            print(name, "CHECK:", exc)
    command("vcgencmd", "get_throttled")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
