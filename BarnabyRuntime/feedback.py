"""STS3215 read protocol and calibrated joint coordinates. No motor writes."""

import json
import math
import os
import select
import struct
from dataclasses import dataclass, field
from time import monotonic, sleep

import numpy as np
from policy import IDS, NAMES


@dataclass
class Calibration:
    offsets: np.ndarray
    signs: np.ndarray

    @classmethod
    def load(cls, path):
        data = json.loads(path.read_text())
        if any(
            data.get(k)
            for k in (
                "legs_swapped",
                "swapped_pairs",
                "servo_ids",
                "imu_upside_down",
                "phase_frequency_factor_offset",
            )
        ):
            raise ValueError("Check BD-1 joint, IMU and phase mapping")
        offsets = np.array([data["joints_offsets"][j] for j in NAMES], dtype=float)
        signs = np.array([data["joints_signs"][j] for j in NAMES], dtype=float)
        if (
            offsets.shape != (14,)
            or not np.isfinite(offsets).all()
            or max(abs(offsets)) > 0.3
            or signs.shape != (14,)
            or not np.isin(signs, [-1, 1]).all()
        ):
            raise ValueError("Unexpected calibration for Barnaby")
        return cls(offsets, signs)

    def decode(self, ticks, speeds):
        if np.any((ticks < 0) | (ticks > 4095)):
            raise ValueError("Position outside single-turn range")
        q = (ticks * (math.tau / 4096) - math.pi - self.offsets) * self.signs
        signed = np.where(speeds & 32768, -(speeds & 32767), speeds)
        return q, signed * (math.tau / 4095) * self.signs

    def encode(self, q):
        raw = q * self.signs + self.offsets
        ticks = np.rint((raw + math.pi) * (4096 / math.tau))
        if (
            ticks.shape != (14,)
            or not np.isfinite(ticks).all()
            or min(ticks) < 0
            or max(ticks) > 4095
        ):
            raise ValueError("Invalid motor target")
        return ticks.astype(int)


def packet(body):
    return b"\xff\xff" + body + bytes([~sum(body) & 255])


READS = {
    (mid, reg, n): packet(bytes((mid, 4, 2, reg, n)))
    for mid in IDS
    for reg, n in [(16, 8), (33, 1), (40, 26), (40, 1)]
}


class BadReply(OSError):
    """Framing/checksum error, distinct from a servo's own alarm."""


class VoltageReply(bytes):
    """Valid payload with only the voltage flag set in the response header."""


def parse(reply, mid, n):
    if (
        len(reply) != n + 6
        or reply[:4] != bytes([255, 255, mid, n + 2])
        or sum(reply[2:]) & 255 != 255
    ):
        raise BadReply(f"Servo {mid} corrupt reply {reply.hex()}")
    if reply[4] & ~1:
        raise OSError(f"Servo {mid} error 0x{reply[4]:02x}")
    return VoltageReply(reply[5:-1]) if reply[4] else reply[5:-1]


def read(fd, mid, reg, n):
    if os.write(fd, READS[mid, reg, n]) != 8:
        raise OSError(f"Short READ request for {mid}")
    end = monotonic() + 0.015
    data = b""
    while len(data) < n + 6:
        wait = end - monotonic()
        if wait <= 0 or not select.select([fd], [], [], wait)[0]:
            raise TimeoutError(f"Servo {mid} register {reg} timed out")
        chunk = os.read(fd, n + 6 - len(data))
        if not chunk:
            raise OSError(f"Lost Waveshare at servo {mid}")
        data += chunk
    return parse(data, mid, n)


@dataclass
class Frame:
    ticks: np.ndarray
    q: np.ndarray
    velocity: np.ndarray
    volts: np.ndarray
    temp: np.ndarray
    torque: np.ndarray
    goals: np.ndarray
    # Source mask per ID: 1 = packet, 2 = register 65, 3 = both.
    voltage_flags: np.ndarray = field(default_factory=lambda: np.zeros(len(IDS), dtype=np.uint8))

    def verify(self, enabled, goals=None):
        for i, mid in enumerate(IDS):
            if self.torque[i] != int(enabled):
                raise RuntimeError(f"Servo {mid} unexpected torque {self.torque[i]}")
            if goals is not None and self.goals[i] != goals[i]:
                raise RuntimeError(f"Servo {mid} goal mismatch {self.goals[i]} vs {goals[i]}")
            # A low reading alone must never release the legs. Hardware
            # status bits are checked independently by parse/read_joint.
            if self.volts[i] > 8.5:
                raise RuntimeError(f"Servo {mid} overvoltage {self.volts[i]} V")
            if not valid_temperature(self.temp[i]):
                raise RuntimeError(f"Servo {mid} temperature {self.temp[i]} C")


def valid_temperature(temp):
    return 1 <= temp < 60


def sample(fd, cal, limit=None):
    # Match TNKR's three read attempts. Restart the entire scan after a
    # missed reply. Never retry a goal write or a hardware alarm.
    for attempt in range(3):
        try:
            return _scan(fd, cal, limit)
        except (TimeoutError, BadReply) as exc:
            if attempt == 2:
                raise
            print(f"Discarding incomplete scan, retry {attempt+1}/2: {exc}", flush=True)
            sleep(.020)
            if fd is not None:
                import termios
                termios.tcflush(fd, termios.TCIFLUSH)


def _scan(fd, cal, limit):
    """Keep low readings. Confirm high voltage or abnormal temperatures before acting."""
    def read_joint(mid):
        raw = read(fd, mid, 40, 26)
        if raw[25] & ~1:
            raise OSError(f"Servo {mid} status 0x{raw[25]:02x}")
        if limit is not None:
            if raw[24] or raw[15] != 1:
                raise RuntimeError(f"Servo {mid} pending write or unlocked")
            if int.from_bytes(raw[8:10], "little") != limit:
                raise RuntimeError(f"Unexpected RAM torque limit at {mid}")
        row = struct.unpack("<BxH12xHH2xBB2x", raw)
        if row[2] > 4095:
            raise ValueError(f"Position outside single-turn range at {mid}")
        flags = int(isinstance(raw, VoltageReply)) | (raw[25] << 1)
        return (*row, flags)

    rows = [read_joint(mid) for mid in IDS]
    suspect = [i for i, row in enumerate(rows) if row[4] > 85 or not valid_temperature(row[5])]
    if suspect:
        sleep(.002)
    for i in suspect:
        mid, first = IDS[i], rows[i]
        again = read_joint(mid)
        if first[:2] != again[:2]:
            raise RuntimeError(f"Torque or goal changed during telemetry check at {mid}")
        # A recheck can only confirm the field that triggered it.
        volts = again[4] if first[4] > 85 else first[4]
        temp = again[5] if not valid_temperature(first[5]) else first[5]
        rows[i] = first[:4] + (volts, temp, first[6] | again[6])
    torque, goals, ticks, speeds, volts, temp, flags = np.asarray(rows, dtype=int).T
    q, vel = cal.decode(ticks, speeds)
    return Frame(ticks, q, vel, volts / 10, temp, torque, goals, flags.astype(np.uint8))
