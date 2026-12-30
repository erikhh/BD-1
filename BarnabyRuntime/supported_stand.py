"""One supervised crouch and optional transfer. first_steps.py supplies a one-shot trial."""
import math
import os
import signal
import struct
import subprocess
import sys
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, nullcontext
from pathlib import Path

import numpy as np
from feedback import Calibration, packet, read, sample
from motors import output
from policy import DT, HIGH, HOME, IDS, LOW, NAMES

PERIOD = .03
LIMIT = 150
TRIAL_LIMITS = (350, 500)
SOFT_KP = (2,) * len(IDS)
WALK_KP = tuple(8 if name.startswith(("head_", "neck_")) else 30 for name in NAMES)
ORIGINAL_KP = (32,) * len(IDS)
HOLD_SECONDS = 20
WARNING_SECONDS = 5


@contextmanager
def speaker():
    # Short, low-level PCM beeps. Keep ALSA process startup off the control loop.
    t = np.arange(7200) / 48000
    wave = 1500 * np.sin(2 * np.pi * 880 * t) * np.hanning(len(t))
    beep = np.repeat(wave.astype("<i2"), 2).tobytes() + bytes(19200)
    tr = np.arange(19200) / 48000
    ready = 2300 * np.sin(2 * np.pi * 440 * tr) * np.hanning(len(tr))
    low_tone = np.repeat(ready.astype("<i2"), 2).tobytes() + bytes(19200)
    command = ["aplay", "-q", "-D", "plughw:CARD=sndrpigooglevoi,DEV=0",
               "-t", "raw", "-r", "48000", "-c", "2", "-f", "S16_LE"]

    def play(data):
        subprocess.run(command, input=data, timeout=3, check=True)

    with ThreadPoolExecutor(max_workers=1) as audio:
        audio.submit(play, bytes(19200)).result()
        jobs = []
        def cue(count):
            jobs.append(audio.submit(play, low_tone if count == "ready" else beep * count))
        try:
            yield cue
        finally:
            for job in jobs:
                if job.exception():
                    print("Speaker error:", job.exception(), flush=True)


def check_start(q):
    # Calibration.decode validates every single-turn encoder value before this.
    # The passive resting angles may be outside the commanded working range.
    if np.shape(q) != HOME.shape or not np.isfinite(q).all():
        raise RuntimeError("Invalid measured pose")


LEGS = [0,1,2,3,4,9,10,11,12,13]


def lift_pose(start):
    # Shorten each leg by bending the knee and preserving sole pitch.
    # Scale the whole triple together so no joint moves farther out of bounds.
    lift = start.copy()
    for hip, knee, ankle, sign in ((2,3,4,-1), (11,12,13,1)):
        room = start[hip]-LOW[hip] if sign < 0 else HIGH[hip]-start[hip]
        bend = max(0., min(.20, HIGH[knee]-start[knee], 2*room, 2*(start[ankle]-LOW[ankle])))
        lift[hip] += sign*bend/2
        lift[knee] += bend
        lift[ankle] -= bend/2
    return lift


def check_goal(previous, target):
    # Until a joint enters its normal range it may only hold or move inward.
    # Once inside, even the first walking command must stay inside.
    low, high = np.minimum(previous, LOW), np.maximum(previous, HIGH)
    if not np.all((low - 1e-10 <= target) & (target <= high + 1e-10)):
        raise RuntimeError("Target outside recovery or working range")


def target_at(start, seconds, *, from_stand=False):
    check_start(start)
    # Ease the chin off the chest before moving the neck and legs.
    delta = HOME - start
    travel = np.full(14, max(0., seconds - 1.5) * .30)
    travel[6] = seconds * .30
    target = start + np.clip(delta, -travel, travel)
    if from_stand:
        lift = lift_pose(start)
        t = max(0., seconds - 1.5)
        duration = max(3.5, max(abs(HOME[LEGS] - lift[LEGS])) / .30)
        if t < .75:
            target[LEGS] = start[LEGS] + (lift[LEGS] - start[LEGS]) * (t/.75)
        else:
            target[LEGS] = lift[LEGS] + (HOME[LEGS] - lift[LEGS]) * min(1., (t-.75)/duration)
    return target


def limit_packet(value):
    if value not in (LIMIT, *TRIAL_LIMITS, 1000):
        raise ValueError("Unexpected RAM torque limit")
    body = bytes([254, 4 + 3*len(IDS), 0x83, 48, 2])
    return packet(body + b"".join(struct.pack("<BH", mid, value) for mid in IDS))


def set_limit(fd, value):
    packet_data = limit_packet(value)
    if os.write(fd, packet_data) != len(packet_data):
        raise OSError("Incomplete torque limit packet")


def scan(fd, cal, limit):
    return sample(fd, cal, limit=limit)


def check_gains(fd, expected):
    for mid, kp in zip(IDS, expected, strict=True):
        cfg = read(fd, mid, 16, 8)
        if int.from_bytes(cfg[:2], "little") != 1000 or cfg[5:] != bytes([kp, 0, 0]):
            raise RuntimeError(f"ID {mid}: expected max 1000, P/D/I {kp}/0/0, got {cfg.hex()}")


def temporary_kp(fd, cal, values, *, powered=False, goals=None):
    # Guard the full bus before every Kp change. scan checks lock=1, no
    # pending writes, RAM limit 1000 and alarms. Never write register 55.
    if values not in (SOFT_KP, WALK_KP, ORIGINAL_KP) or powered != (values == WALK_KP):
        raise ValueError("Unexpected gain transition")
    scan(fd, cal, 1000).verify(powered, goals)
    body = bytes([254, 4 + 2*len(IDS), 0x83, 21, 1])
    data = packet(body + b"".join(bytes([mid, kp]) for mid, kp in zip(IDS, values, strict=True)))
    if os.write(fd, data) != len(data):
        raise OSError("Incomplete Kp packet")
    time.sleep(.01)
    check_gains(fd, values)
    print("Verified Kp in policy order", values, flush=True)


def attempt(driver, sense, stop, *, transfer=None, tap_cue=None, from_stand=False, trial=None,
            begin_imu=None):
    tap = tap_cue is not None
    if trial is not None and not from_stand:
        raise ValueError("First steps require the stand")
    torque_limit = LIMIT if trial is None else trial.torque_limit
    tnkr = trial is not None and trial.tnkr
    if trial is not None and torque_limit not in ((1000,) if tnkr else TRIAL_LIMITS):
        raise ValueError("Unexpected walking torque setting")
    hold_seconds = HOLD_SECONDS if trial is None else trial.hold_seconds
    if trial is not None:
        trial.cue = tap_cue
    if from_stand and not tap:
        raise ValueError("Stand start requires tap")
    unloading = None
    if tap and transfer is None:
        raise ValueError("Tap requires weight test")
    tapped = False
    discard_press = False
    signalled = False
    last_contacts = None
    warned = False
    began = time.monotonic()
    stage = "waiting"
    ready = 0
    released = False
    pressed_at = None
    elapsed = 0.
    low = 100.
    while True:
        t = time.monotonic()
        on_floor = transfer is not None and stage == "hold"
        timed = on_floor and hold_seconds is not None
        if timed and t - held >= hold_seconds:
            return f"{hold_seconds} s transfer window ended"
        if timed and tap and not warned and t - held >= hold_seconds - WARNING_SECONDS:
            tap_cue(3)
            warned = True
        if stage == "waiting" and t - began > 60:
            raise TimeoutError(stage)
        if stop:
            return f"Signal {stop[0]}"
        if begin_imu is not None:
            begin_imu()
        if stage != "waiting":
            with driver.checking_bus():
                f = scan(driver.fd, driver.cal, torque_limit)
            # A position write can energise the STS3215. Only accept that
            # transition immediately after writing the captured positions.
            if stage == "preload" and f.torque.any():
                if not np.all(f.torque == 1):
                    raise RuntimeError(f"Mixed torque after preload {f.torque.tolist()}")
                f.verify(True, driver.goals)
                if max(abs(f.ticks - driver.goals)) > 10:
                    raise RuntimeError("Joints moved during preload")
            else:
                try:
                    with driver.checking_bus():
                        f.verify(driver.enabled, driver.goals)
                except RuntimeError as err:
                    if trial is not None:
                        trial.failed_scan(f, err)
                    raise
        imu, feet, pad = sense()
        gyro, accel, up = imu
        cmd, lb, a, b = pad
        if tap and stage == "waiting" and tuple(feet) != last_contacts:
            last_contacts = tuple(feet)
            print("Waiting, L/R contacts", last_contacts, flush=True)
        if on_floor:
            transfer.append((t-held, *feet, up, *np.degrees((f.q-HOME)[[3,12]]), min(f.volts)))
        if b or (stage != "waiting" and not tap and not lb):
            driver.release()
            return "Operator stop"
        if stop:
            return f"Signal {stop[0]}"
        if tap:
            if discard_press:
                # Never queue a rejected tap for later, even if contact clears.
                discard_press = bool(lb)
                time.sleep(.015)
                continue
            if tapped and lb:
                driver.release()
                return "Second LB press"
            if stage == "waiting":
                if lb and not released:
                    raise RuntimeError("LB already held at startup")
                if not lb:
                    released = True
                    if pressed_at is not None:
                        tapped = True
                elif pressed_at is None:
                    pressed_at = t
                if pressed_at is not None and not tapped and t-pressed_at > 1:
                    raise TimeoutError("Tap LB briefly")
        elif stage == "waiting":
            if not lb:
                if pressed_at is not None:
                    return "Cancelled before capture"
                released = True
            elif not released:
                raise RuntimeError("LB already held at startup")
            elif pressed_at is None:
                pressed_at = t
        # Ignore the sticks during placement. Only free driving uses them on the floor.
        reason = None
        if stage == "waiting":
            unloading = tuple(feet) if from_stand and sum(feet) == 1 else None
        elif not any(feet):
            unloading = None
        initial_contact = tuple(feet) == unloading and elapsed < 2.55
        if any(feet) and not on_floor and not initial_contact:
            reason = f"Keep both feet clear during {stage}, L/R contacts {feet}"
        elif not tap and (a or np.any(cmd)):
            reason = f"Controller input during {stage}, A={a}, sticks={cmd[:3]}"
        if reason:
            if tap and stage == "waiting" and (lb or tapped):
                print(f"Tap ignored: {reason}. Release LB and retry when clear.", flush=True)
                signalled = False
                discard_press = bool(lb)
                pressed_at = None
                tapped = False
                ready = 0
                time.sleep(.015)
                continue
            if stage != "waiting" or lb or tapped:
                raise RuntimeError(reason)
            ready = 0
            time.sleep(.02)
            continue

        if stage == "soft":
            if t < deadline:
                time.sleep(.015)
                continue
            stage = "limit"
        if stage == "initial_pose":
            if t < deadline:
                time.sleep(.015)
                continue
            if any(feet):
                raise RuntimeError("Still touching the stand before raising gains")
            temporary_kp(driver.fd, driver.cal, WALK_KP, powered=True, goals=driver.goals)
            deadline = time.monotonic() + .5
            stage = "settling"
            continue
        if stage == "settling":
            if t < deadline:
                time.sleep(.015)
                continue
            stage = "hold"
            held = t
            print("Standing target held. Lower onto both feet.", flush=True)
            tap_cue(1)
            continue
        if stage in ("waiting", "limit", "preload"):
            steady = (up > .94 and math.hypot(*gyro) < .35 and
                      8 < math.hypot(*accel) < 11.5)
            if stage == "waiting":
                ready = ready + 1 if steady else 0
                if ready == 12:
                    print("Steady. Ready for LB.", flush=True)
                    if tap and not signalled and pressed_at is None:
                        tap_cue(2)
                        signalled = True
                if not (tapped if tap else lb):
                    time.sleep(.015)
                    continue
                if t - pressed_at >= 2.:
                    raise TimeoutError("Did not settle within 2 s of LB")
                if ready < 12:
                    time.sleep(.015)
                    continue
                f = scan(driver.fd, driver.cal, 1000)
                f.verify(False)
                if max(abs(f.velocity)) >= .3:
                    time.sleep(.01)
                    continue
            if not steady or max(abs(f.velocity)) >= .3:
                raise RuntimeError(f"Moved during {stage}, gyro={math.hypot(*gyro):.2f}, "
                                   f"up={up:.2f}, joint speed={max(abs(f.velocity)):.2f}")
            check_start(f.q)
            if stop:
                return f"Signal {stop[0]}"
            if stage == "waiting":
                began = t
                if tnkr:
                    check_gains(driver.fd, ORIGINAL_KP)
                    driver.restore_kp = True
                    temporary_kp(driver.fd, driver.cal, SOFT_KP)
                    deadline = time.monotonic() + 1
                    stage = "soft"
                else:
                    driver.limit_requested = True
                    set_limit(driver.fd, torque_limit)
                    stage = "limit"
            elif stage == "limit":
                start = target = f.q.copy()
                driver.preload(f)
                stage = "preload"
            else:
                if f.torque.all():
                    # All 14 torque flags and goals were just verified.
                    driver.enabled = True
                else:
                    driver.enable(f)
                if tnkr:
                    # TNKR uses one low-gain standing target, no intermediate
                    # cradle trajectory. Retain the verified current-pose preload.
                    check_goal(start, HOME)
                    target = HOME.copy()
                    driver.move(target)
                    deadline = time.monotonic() + 1
                    stage = "initial_pose"
                else:
                    stage = "ramp"
        else:
            low = min(low, min(f.volts))
            error = abs(target - f.q)
            # On the cradle a foot has physically caught before. This check
            # ends at placement. Tracking error on the floor is diagnostic.
            if not on_floor and max(error) > .14:
                raise RuntimeError(f"Tracking error {NAMES[error.argmax()]} {max(error):.3f} rad")
            if on_floor:
                # The static test never supplies a trial. Keep its goals latched.
                new = None if trial is None else trial.step(t-held, f, imu, feet, a, command=cmd)
                if stop:
                    return f"Signal {stop[0]}"
                if new is not None:
                    check_goal(target, new)
                    target = new
                    driver.move(target, walking=True)
                period = DT if trial is not None else PERIOD
                time.sleep(max(0., period - (time.monotonic() - t)))
                continue
            elapsed += PERIOD
            new = target_at(start, elapsed, from_stand=from_stand)
            check_goal(target, new)
            target = new
            if np.allclose(target, HOME):
                if stage != "hold":
                    stage = "hold"
                    held = t
                    if tap:
                        tap_cue(1)
                        print("Crouch ready. Lower onto both feet.", flush=True)
                    elif transfer is not None:
                        print("Crouch reached. Lower onto both feet while holding LB.", flush=True)
                elif t - held >= 2.:
                    return f"Crouch held 2 s, max final error {math.degrees(max(error)):.1f} deg, min {low:.1f} V"
            elif stage == "hold":
                raise RuntimeError("Lost hold")
            if stop:
                return f"Signal {stop[0]}"
            driver.move(target)
        time.sleep(max(0., PERIOD - (time.monotonic() - t)))


def summarize(rows):
    if not rows:
        return "No transfer samples"
    data = np.asarray(rows)
    contact = (data[:,1] == 1) & (data[:,2] == 1)
    if not contact.any():
        return "No double contact"
    longest = 0.
    for i, down in enumerate(contact):
        if down:
            if i == 0 or not contact[i-1]:
                start = data[i,0]
            longest = max(longest, data[i,0]-start)
    both = data[contact]
    return (f"Longest double contact {longest:.2f} s, "
            f"peak tilt {np.degrees(np.arccos(np.clip(min(both[:,3]),-1,1))):.1f} deg, "
            f"max abs knee error L/R {np.max(abs(both[:,4:6]),axis=0).round(1)} deg, "
            f"min reported {min(data[:,6]):.1f} V across transfer")


def run(*, weight_test=False, tap=False, from_stand=False, trial=None):
    import devices

    devices.check_host()
    devices.check_idle()
    cal = Calibration.load(Path.home() / "duck_config.json")
    stop = []
    for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda n, _: stop.append(n))
    with devices.xbox() as poll, devices.foot_inputs() as feet, devices.servo_bus() as fd:
        scan(fd, cal, 1000).verify(False)
        with ((speaker() if tap else nullcontext()) as cue, devices.imu() as imu,
              (ThreadPoolExecutor(max_workers=1) if trial is not None else nullcontext()) as worker):
            pending = None
            def begin_imu():
                nonlocal pending
                pending = worker.submit(devices.imu_read, imu)

            def sense():
                reading = pending.result() if worker else devices.imu_read(imu)
                return reading, [v.value for v in feet.get_values([22, 27])], poll()
            driver = None
            # Rolling two minutes at 50 Hz. The separate policy log contains
            # every step even when the operator holds the stance for longer.
            rows = deque(maxlen=6000) if weight_test else None
            try:
                with output(fd, cal, poll=poll, tap=tap,
                            expected_limit=trial.torque_limit if trial else LIMIT) as driver:
                    if trial is not None:
                        print("Manual release only. Support before B or LB.", flush=True)
                    print("Stand start, waiting for LB" if from_stand else
                          "Waiting for both feet clear and a new LB press", flush=True)
                    try:
                        result = attempt(driver, sense, stop, transfer=rows, tap_cue=cue,
                                         from_stand=from_stand, trial=trial,
                                         begin_imu=begin_imu if worker else None)
                        if trial is not None and stop:
                            trial.fault["failure"] = result
                    except Exception as exc:
                        if trial is not None:
                            trial.fault.setdefault("failure", str(exc))
                        raise
            finally:
                inactive = driver is not None and (not driver.touched or driver.released)
                if trial is not None and driver is not None and driver.touched:
                    trial.fault.update(recovery=driver.recovery, release_verified=driver.released)
                if inactive and getattr(driver, "restore_kp", False):
                    # output() has exited. Verify all motors off independently
                    # before changing the gain back, including on early exits.
                    temporary_kp(fd, cal, ORIGINAL_KP)
                    scan(fd, cal, 1000).verify(False)
                    print("Original Kp 32 restored. Torque off, limits 1000, locks on.", flush=True)
                if inactive and getattr(driver, "limit_requested", False):
                    # Restore original limits only after independently verifying release.
                    if not all(read(fd, mid, 40, 1) == b"\x00" for mid in IDS):
                        raise RuntimeError("Torque not verified off. Cut motor power.")
                    set_limit(fd, 1000)
                    time.sleep(.01)
                    scan(fd, cal, 1000).verify(False)
                    print("Original RAM limits restored, all torque OFF", flush=True)
                if weight_test:
                    print(summarize(rows), flush=True)
            print(result, flush=True)


if __name__ == "__main__":
    if sys.argv[1:] not in (["--arm"], ["--arm", "--weight-test"], ["--arm","--weight-test","--tap"],
                            ["--arm","--weight-test","--tap","--from-stand"]):
        sys.exit("Requires --arm [--weight-test [--tap]] and a fresh LB press with feet free")
    run(weight_test="--weight-test" in sys.argv, tap="--tap" in sys.argv,
        from_stand="--from-stand" in sys.argv)
