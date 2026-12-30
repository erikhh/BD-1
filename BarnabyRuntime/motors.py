"""Only imported for explicitly armed modes or offline tests."""

import os
import sys
import time
from contextlib import contextmanager

import numpy as np
from feedback import packet, read, sample
from policy import DT, HOME, IDS, limit, say

UNKNOWN = "TORQUE UNKNOWN. Support Barnaby and cut motor power."


def notice(*args):
    say(*args, file=sys.stderr)


def drain(fd):
    # A late reply from a failed scan would misalign every verification read.
    if fd is None:
        return
    import termios
    try:
        termios.tcflush(fd, termios.TCIFLUSH)
    except termios.error as exc:
        # Not an OSError. Convert it so release() counts a failed attempt.
        raise OSError(*exc.args) from exc


def sync(reg, values):
    width = {40: 1, 42: 2}[reg]
    high = 1 if reg == 40 else 4095
    body = bytearray([254, 4 + len(IDS) * (1 + width), 0x83, reg, width])
    for mid, value in zip(IDS, values, strict=True):
        if not 0 <= value <= high or int(value) != value:
            raise ValueError(f"Bad value for {mid}")
        body.append(mid)
        body.extend(int(value).to_bytes(width, "little"))
    return packet(bytes(body))


class Output:
    def __init__(self, fd, cal, poll=None, tap=False):
        self.fd = fd
        self.cal = cal
        self.poll = poll
        self.tap = tap
        self.touched = False
        self.enabled = False
        self.goals = None
        self.walk_target = None
        self.release_started = self.released = False
        self.recovery = "none"

    @contextmanager
    def checking_bus(self):
        """A failed servo transaction invalidates the path back to HOME."""
        try:
            yield
        except BaseException:
            self.walk_target = None
            raise

    def send(self, data):
        self.touched = True
        with self.checking_bus():
            if os.write(self.fd, data) != len(data):
                raise OSError("Short motor packet")

    def preload(self, frame):
        if self.touched:
            raise RuntimeError("Cannot re-arm")
        frame.verify(False)
        self.goals = frame.ticks.copy()
        self.send(sync(42, self.goals))

    def enable(self, frame):
        if self.enabled or self.goals is None or max(abs(frame.ticks - self.goals)) > 10:
            raise RuntimeError("Joints moved during arming")
        frame.verify(False, self.goals)
        self.send(sync(40, [1] * 14))
        self.enabled = True

    def move(self, target, *, walking=False):
        if not self.enabled:
            raise RuntimeError("Output disabled")
        self.goals = self.cal.encode(target)
        self.send(sync(42, self.goals))
        # Only recover from a successfully transmitted floor target. Never
        # start moving from a cradle, partial preload or failed lift.
        self.walk_target = target.copy() if walking else None

    def release(self):
        if not self.touched or self.released:
            return
        self.release_started = True
        self.enabled = False
        while True:
            # Honour an explicit release even after a partial goal or enable packet.
            for _ in range(2):
                try:
                    self.send(sync(40, [0] * 14))
                    time.sleep(0.005)
                    drain(self.fd)
                    if all(read(self.fd, mid, 40, 1) == b"\x00" for mid in IDS):
                        self.released = True
                        notice("Torque OFF verified on all 14 servos")
                        return
                except OSError:
                    continue
            if self.poll is None:
                raise RuntimeError(UNKNOWN)
            self.await_press()

    def await_press(self):
        """Only a new operator request repeats an unverified release."""
        notice("TORQUE UNKNOWN. Keep supporting Barnaby. To repeat the release press B again or",
               "tap LB again," if self.tap else "press and let go of LB,", "or cut motor power.")
        held = None
        while True:
            start = time.monotonic()
            try:
                _, lb, _, b = self.poll()
            except Exception as exc:
                notice("No controller:", exc)
                raise RuntimeError(UNKNOWN) from exc
            now = bool(lb), bool(b)
            if held is not None:
                lb_edge = now[0] and not held[0] if self.tap else held[0] and not now[0]
                if lb_edge or (now[1] and not held[1]):
                    return
            held = now
            time.sleep(max(0., DT - (time.monotonic() - start)))

    def end_motion(self, poll, tap, expected_limit):
        """No policy, IMU or foot-switch dependency. Never auto-resume."""
        target = self.walk_target
        returning = target is not None and not np.array_equal(target, HOME)
        self.recovery = "returning" if returning else "no new targets"
        notice("Control ended.", "Attempting standing pose." if returning else "No new targets.",
               "Support before B or", "LB." if tap else "letting go of LB.")
        while True:
            start = time.monotonic()
            if poll is not None:
                try:
                    _, lb, _, b = poll()
                except Exception as exc:
                    notice("No controller:", exc)
                    poll = None
                else:
                    if b or (bool(lb) if tap else not lb):
                        if returning:
                            self.recovery = "operator interrupted return"
                        self.release()
                        return
            if returning:
                try:
                    # Check all fourteen goals, torque states and alarms before
                    # each increment, and once more after the last write.
                    frame = sample(self.fd, self.cal, limit=expected_limit)
                    frame.verify(True, self.goals)
                    if np.array_equal(target, HOME):
                        returning = False
                        self.recovery = "standing goals verified"
                        notice("Standing goals verified. Torque remains on.")
                    else:
                        target = limit(HOME, target, 1.)
                        self.move(target)
                except Exception as exc:
                    returning = False
                    self.recovery = f"return interrupted: {exc}"
                    notice("Standing recovery interrupted:", exc)
            if not returning and poll is None:
                notice("Torque may remain ON. Support Barnaby and use the power switch.")
                return
            time.sleep(max(0., DT - (time.monotonic() - start)))


@contextmanager
def output(fd, cal, *, poll=None, tap=False, expected_limit=None):
    driver = Output(fd, cal, poll, tap)
    try:
        yield driver
    finally:
        if driver.touched and not driver.release_started and poll is not None:
            if sys.exc_info()[1] is not None:
                notice("Control fault:", sys.exc_info()[1])
            driver.end_motion(poll, tap, expected_limit)
