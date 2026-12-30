"""Run our controller in the existing MuJoCo experiment, without any Pi imports."""

import argparse
import math
import sys
import time
from threading import Event
from types import SimpleNamespace

import numpy as np
from policy import HIGH, HOME, LOW, NAMES, ROOT, Policy, load_net


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simulation", default=ROOT.parent / "simulation", type=type(ROOT))
    parser.add_argument("--headless", action="store_true", help="Run without a window for automated checks")
    parser.add_argument("--first-steps", action="store_true", help="Preview the short trial from the standing pose")
    parser.add_argument("--five-seconds", action="store_true", help="Request five seconds forward during first steps")
    parser.add_argument("--limit-500", action="store_true", help="Preview the five-second 500/1000 trial")
    parser.add_argument("--tnkr", action="store_true", help="Five-second walk with the stock model force range")
    args = parser.parse_args()
    if args.tnkr and (args.limit_500 or not args.five_seconds):
        parser.error("--tnkr requires --five-seconds and excludes --limit-500")
    if args.limit_500 and not args.five_seconds:
        parser.error("--limit-500 requires --five-seconds")
    if args.five_seconds and not args.first_steps:
        parser.error("--five-seconds requires --first-steps")
    sys.path.insert(0, str(args.simulation))
    import mujoco as mj
    from duck import Duck

    sim = Duck("flat")
    m, d = sim.m, sim.d
    ids = m.actuator_trnid[:, 0]
    if (
        tuple(m.joint(i).name for i in ids) != NAMES
        or not np.allclose(sim.home, HOME)
        or not np.allclose(m.jnt_range[ids], np.stack([LOW, HIGH], axis=1))
    ):
        raise RuntimeError("Robot XML differs from runtime mapping")
    net = load_net(args.simulation / "BEST_WALK_ONNX_2.onnx")
    if args.first_steps and not args.tnkr:
        # Force scaling only approximates the RAM setting on a real servo.
        m.actuator_forcerange[:] *= .50 if args.limit_500 else .35
    if args.headless:
        run(sim, mj, net, args.first_steps, five_seconds=args.five_seconds, limit_500=args.limit_500, tnkr=args.tnkr)
        return

    import mujoco.viewer
    space = Event()
    def key(code):
        if code == 32:
            space.set()

    with mujoco.viewer.launch_passive(m, d, key_callback=key,
                                      show_left_ui=False, show_right_ui=False) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = [0, 0, .18]
            viewer.cam.distance = .82
            viewer.cam.azimuth = 180 if args.five_seconds else 115
            viewer.cam.elevation = -12
        while viewer.is_running():
            run(sim, mj, net, args.first_steps, viewer, space, five_seconds=args.five_seconds,
                limit_500=args.limit_500, tnkr=args.tnkr)
            if not viewer.is_running():
                break
            viewer.set_texts((None, None, "Finished    |    Space to replay", ""))
            while viewer.is_running() and not space.is_set():
                viewer.sync()
                time.sleep(.025)
            space.clear()
            if viewer.is_running():
                with viewer.lock():
                    sim.reset()
                    viewer.cam.lookat[0] = 0


def run(sim, mj, net, short, viewer=None, space=None, *, five_seconds=False, limit_500=False, tnkr=False):
    m, d = sim.m, sim.d
    if short:
        from first_steps import FirstSteps
        trial = FirstSteps(net, five_seconds=five_seconds, limit_500=limit_500, tnkr=tnkr)
        print("Simulated force scale", trial.torque_limit, "/ 1000", flush=True)
    else:
        policy = Policy(net)
    peak = 0
    start = d.qpos[0]
    command = np.zeros(7)
    count = 100 + trial.total_ticks + 65 if short else 500
    paused = False
    due = time.perf_counter()
    for i in range(count):
        if viewer:
            while True:
                if not viewer.is_running():
                    return
                if space.is_set():
                    space.clear()
                    paused = not paused
                    due = time.perf_counter()
                if not paused:
                    break
                viewer.set_texts((None, None, "Paused    |    Space to resume", ""))
                viewer.sync()
                time.sleep(.025)
        mj.mj_step(m, d, nstep=10)
        pairs = m.geom_bodyid[d.contact.geom]
        feet = [
            np.any(
                ((pairs[:, 0] == k) & (pairs[:, 1] == sim.floor))
                | ((pairs[:, 1] == k) & (pairs[:, 0] == sim.floor))
            )
            for k in sim.feet
        ]
        # The existing simulation compensates for its IMU mount. The Pi uses measured data.
        gyro = d.sensor("gyro").data
        accel = d.sensor("accelerometer").data + [1.3, 0, 0]
        q, vel = d.qpos[sim.qindex], d.qvel[sim.vindex]
        if short:
            frame = SimpleNamespace(q=q, velocity=vel, volts=None)
            target = trial.step(d.time, frame, (gyro, accel, d.xmat[sim.base,8]), feet, i==100)
            phase = {"waiting":"Standing", "return":"Returning to stance",
                     "settle":"Settling", "done":"Standing"}.get(trial.phase, "Stepping")
            if trial.phase == "policy" and 27 < trial.policy.tick <= trial.forward_end:
                phase = "Walking forward"
        else:
            command[0] = 0.12 if 100 <= i < 400 else 0
            _, _, target = policy.step(gyro, accel, command, q, vel, feet)
            phase = "Walking forward" if command[0] else "Zero speed request"
        if target is not None:
            d.ctrl[:] = target
        tilt = math.degrees(math.acos(np.clip(d.xmat[sim.base, 8], -1, 1)))
        peak = max(tilt, peak)
        if tilt > 55 or d.qpos[2] < 0.075 or not np.isfinite(d.qpos).all():
            raise RuntimeError(f"Fall at {d.time:.2f} s")
        if viewer:
            with viewer.lock():
                viewer.cam.lookat[0] = d.qpos[0]
            viewer.set_texts((None, None, f"{phase}    {d.time:.1f} s    |    Space to pause", ""))
            viewer.sync()
            due += .02
            time.sleep(max(0., due - time.perf_counter()))
    distance = d.qpos[0] - start
    print(
        f"{d.time:.1f} simulated seconds, forward displacement {distance:.3f} m, peak tilt {peak:.1f} degrees",
        flush=True,
    )
    if short:
        if trial.phase != "done" or len(trial.rows) != trial.total_ticks:
            raise RuntimeError("The short sequence did not finish")
    elif distance < 0.1 or abs(d.time - 10) > 0.001:
        raise RuntimeError("No forward progress or simulation reset")


if __name__ == "__main__":
    main()
