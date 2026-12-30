"""Barnaby runtime. No arguments runs an offline policy check."""

import argparse
import os
import signal
import sys
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from datetime import datetime
from pathlib import Path

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np
from control import Session, Stop
from feedback import Calibration, sample
from policy import DT, HOME, IDS, NAMES, ROOT, Policy, infer, load_net

clock = time.monotonic


def offline(net, replay):
    if replay:
        with np.load(replay, allow_pickle=False) as data:
            errors = [
                max(abs(infer(net, x) - y))
                for x, y in zip(data["obs"], data["action"], strict=True)
            ]
        if not errors or not np.isfinite(errors).all() or max(errors) > 1e-4:
            raise RuntimeError("Empty or inconsistent policy replay")
        print(f"Replayed {len(errors)} observations. Max action difference {max(errors):.3g}")
        return
    policy = Policy(net)
    for _ in range(50):
        policy.step([0] * 3, [0, 0, 9.81], [0] * 7, HOME, np.zeros(14), [1, 1])
    print("Offline OK. 50 synthetic observations, 101 inputs, 14 actions.")


def report(records, path, mode, reason, pending):
    fault = {}
    if pending is not None:
        fault = {"last_" + k: v for k, v in vars(pending).items()}
        print("Last frame V by servo", dict(zip(IDS, pending.volts.tolist())))
    if not records:
        if fault:
            with path.open("xb") as file:
                np.savez(file, mode=mode, reason=reason, joints=NAMES, **fault)
            print("Log", path)
        return
    data = {k: np.asarray([row[k] for row in records]) for k in records[0]}
    elapsed = data["elapsed_ms"]
    print(
        f"{mode}: {len(records)} cycles, {len(records) * 14} servo replies, "
        f"{sum(elapsed > 20)} deadlines missed"
    )
    print(
        "Scheduled to done ms (median, p95, p99, max)",
        np.round(np.percentile(elapsed, [50, 95, 99, 100]), 2),
    )
    print(
        "Rail V",
        data["volts"].min(),
        "to",
        data["volts"].max(),
        "max C",
        data["temp"].max(),
        "foot states L/R",
        np.unique(data["feet"], axis=0).tolist(),
    )
    low = np.argwhere(data["volts"] < 6.8)
    if len(low):
        i, j = low[0]
        print(
            f"WARNING: {len(low)} low values. First at {data['t'][i]:.3f}s on ID {IDS[j]}",
            data["volts"][i],
        )
    print(
        "Mean accel",
        data["accel"].mean(axis=0).round(3),
        "min up-Z",
        round(float(min(data["up_z"])), 3),
    )
    valid = data["policy_ran"]
    data["policy_frames"] = np.flatnonzero(valid)
    for k in ("obs", "action"):
        data[k] = data[k][valid]
    with path.open("xb") as file:
        np.savez(file, mode=mode, reason=reason, joints=NAMES, **data, **fault)
    print("Log", path)


def live(args, net):
    import devices

    devices.check_host()
    devices.check_idle()
    cal = Calibration.load(Path.home() / "duck_config.json")
    path = ROOT / "runs" / (datetime.now().strftime("%Y%m%d-%H%M%S-%f") + "-" + args.mode + ".npz")
    path.parent.mkdir(exist_ok=True)
    records = deque(maxlen=6000)  # two minutes at 50 Hz on the Zero 2 W
    pending = None
    stopping = []
    for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, lambda number, _: stopping.append(number))
    reason = "requested duration"
    try:
        with devices.xbox() as poll, devices.foot_inputs() as switches, devices.servo_bus() as bus:
            pending = baseline = sample(bus, cal)
            baseline.verify(False)
            print("14 motors OFF, calibrated radians", baseline.q.round(3), flush=True)
            pending = None
            output = nullcontext()
            if args.arm:
                from motors import output as motor_output

                output = motor_output(bus, cal, poll=poll)
            # Only the I2C read overlaps the serial scan. Join before inference.
            # Unwind motor output first, then the worker, then restore IMU mode.
            with (
                devices.imu() as imu,
                ThreadPoolExecutor(max_workers=1) as worker,
                output as driver,
            ):
                worker.submit(devices.imu_read, imu).result(timeout=1)
                session = Session(args.mode, net, driver)
                print("Starting", args.mode, f"for {args.seconds} s" if args.seconds
                      else "until operator stop", flush=True)

                def fresh():
                    if stopping:
                        raise Stop(f"signal {stopping[0]}")

                start = due = clock()
                while True:
                    if (wait := due - clock()) > 0:
                        time.sleep(wait)
                    t0 = clock()
                    if stopping or (args.seconds is not None and t0 >= start + args.seconds):
                        reason = f"signal {stopping[0]}" if stopping else "time limit"
                        break
                    imu_reading = worker.submit(devices.imu_read, imu)
                    t1 = clock()
                    with driver.checking_bus() if driver else nullcontext():
                        pending = frame = sample(bus, cal)
                    t2 = clock()
                    imu_data = imu_reading.result()
                    t3 = clock()
                    feet = [v.value for v in switches.get_values([22, 27])]
                    pad = poll()
                    previous = session.state
                    prior_target = session.target
                    result = session.step(frame, imu_data, feet, pad, fresh)
                    done = clock()
                    obs, action, target = result or (np.zeros(101), np.zeros(14), session.target)
                    records.append(
                        {
                            "t": t0 - start,
                            "state": session.state,
                            "elapsed_ms": (done - due) * 1000,
                            "imu_wait_ms": (t3 - t2) * 1000,
                            "servo_ms": (t2 - t1) * 1000,
                            "gyro": imu_data[0],
                            "accel": imu_data[1],
                            "up_z": imu_data[2],
                            "feet": feet,
                            "cmd": pad[0],
                            "buttons": pad[1:],
                            "q": frame.q,
                            "tracking_error": frame.q - prior_target,
                            "velocity": frame.velocity,
                            "volts": frame.volts,
                            "voltage_flags": frame.voltage_flags,
                            "temp": frame.temp,
                            "torque": frame.torque,
                            "goals": frame.goals,
                            "policy_ran": result is not None,
                            "obs": obs,
                            "action": action,
                            "target": target,
                        }
                    )
                    pending = None
                    if previous != session.state:
                        print("State", session.state, flush=True)
                    due = max(due + DT, done)
            if driver is None or not driver.touched or driver.released:
                sample(bus, cal).verify(False)
                print("Final torque OFF on all 14")
    except Stop as stop:
        reason = str(stop)
    except Exception as err:
        reason = str(err)
        print("Fault:", reason, file=sys.stderr, flush=True)
        raise
    finally:
        print("Stopped:", reason, flush=True)
        report(records, path, args.mode, reason, pending)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument(
        "mode", choices=["offline", "shadow", "stand", "walk"], nargs="?", default="offline"
    )
    parser.add_argument("--model", type=Path)
    parser.add_argument(
        "--replay", type=Path, help="offline only, compare saved observations with actions"
    )
    parser.add_argument("--seconds", type=int, help="Explicit session duration. Defaults to 15 s for shadow and manual stop for powered modes.")
    parser.add_argument(
        "--arm", action="store_true", help="permit motor output in stand or walk only"
    )
    args = parser.parse_args()
    if args.arm != (args.mode in ("stand", "walk")):
        parser.error("Only stand and walk require --arm. No implicit motor output.")
    if args.seconds is None and not args.arm:
        args.seconds = 15
    if (args.seconds is not None and not 1 <= args.seconds <= 120) or (args.replay and args.mode != "offline"):
        parser.error("Choose 1 to 120 seconds. Replay is offline only.")
    net = load_net(args.model)
    if args.mode == "offline":
        offline(net, args.replay)
    else:
        try:
            live(args, net)
        except (RuntimeError, ValueError, OSError) as err:
            sys.exit(f"Runtime stopped: {err}")


if __name__ == "__main__":
    main()
