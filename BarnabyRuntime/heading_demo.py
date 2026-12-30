"""Visible A/B test of gyro heading feedback. Simulation only.

From BarnabyRuntime, run ../simulation/.venv/Scripts/python.exe heading_demo.py
"""
import argparse
import csv
import math
import sys
import time
from threading import Event
from types import SimpleNamespace

import mujoco as mj
import mujoco.viewer
import numpy as np

from first_steps import FirstSteps, HeadingPolicy
from policy import DT, HOME, NAMES, ROOT, load_net

sys.path.insert(0, str(ROOT.parent / "simulation"))
from duck import Duck


def line(scene, a, b, color, width=.002):
    geom = scene.geoms[scene.ngeom]
    kind = mj.mjtGeom.mjGEOM_CAPSULE
    mj.mjv_initGeom(geom, kind, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                    np.array(color, dtype=np.float32))
    mj.mjv_connector(geom, kind, width, np.array(a), np.array(b))
    scene.ngeom += 1


def draw(viewer, paths):
    scene = viewer.user_scn
    scene.ngeom = 0
    line(scene, [-.1, 0, .001], [.85, 0, .001], [1, 1, 1, 1], .001)
    for path, color in zip(paths, [[1, .45, .05, 1], [.05, .95, .75, 1]]):
        for a, b in zip(path, path[1:]):
            line(scene, a, b, color)


def run(sim, net, viewer, space, paths, gain, torque, rows):
    m, d = sim.m, sim.d
    sim.reset()
    trial = FirstSteps(net, five_seconds=True, tnkr=True)
    controller = trial.policy = HeadingPolicy(net, gain)
    name = "Baseline" if gain == 0 else "Gyro correction"
    path = []
    paths.append(path)
    reference = None
    errors = []
    peak = 0.
    due = time.perf_counter()
    paused = False
    for i in range(100 + trial.total_ticks + 65):
        while True:
            if not viewer.is_running():
                return
            if space.is_set():
                paused = not paused
                space.clear()
                due = time.perf_counter()
            if not paused:
                break
            viewer.set_texts((None, None, "Paused    |    Space to resume", ""))
            viewer.sync()
            time.sleep(.025)
        # Optional external twisting load acts over the same 250 physics intervals.
        d.xfrc_applied[sim.base, 5] = torque if controller.moving else 0.
        mj.mj_step(m, d, nstep=10)
        pairs = m.geom_bodyid[d.contact.geom]
        feet = [np.any(((pairs[:, 0] == k) & (pairs[:, 1] == sim.floor)) |
                       ((pairs[:, 1] == k) & (pairs[:, 0] == sim.floor))) for k in sim.feet]
        gyro = d.sensor("gyro").data
        accel = d.sensor("accelerometer").data + [1.3, 0, 0]
        frame = SimpleNamespace(q=d.qpos[sim.qindex], velocity=d.qvel[sim.vindex], volts=None)
        R = d.xmat[sim.base]
        tilt = math.degrees(math.acos(np.clip(R[8], -1, 1)))
        peak = max(tilt, peak)
        if tilt > 55 or d.qpos[2] < .075 or not np.isfinite(d.qpos).all():
            raise RuntimeError(f"{name} fell at {d.time:.2f} s")
        was_moving = controller.moving
        target = trial.step(d.time, frame, (gyro, accel, R[8]), feet, i == 100)
        if target is not None:
            d.ctrl[:] = target
        # Ground truth is for evaluation and display only.
        yaw = math.atan2(R[3], R[0])
        xy = d.xpos[sim.base, :2]
        if controller.moving and reference is None:
            reference = yaw, xy.copy(), d.time
        phase = "Preparing"
        if reference is not None:
            start, origin, t0 = reference
            heading = math.degrees(math.remainder(yaw - start, math.tau))
            c, s = math.cos(start), math.sin(start)
            x, y = np.array([[c, s], [-s, c]]) @ (xy - origin)
            if was_moving or controller.moving:
                path.append([*xy, .003])
                rows.append([name, d.time-t0, heading, math.degrees(controller.heading),
                             controller.turn, x, y, tilt])
            if was_moving:
                errors.append(abs(heading))
            if was_moving and not controller.moving:
                end = f"{name}   {heading:+.1f} deg   |   {100*x:.1f} cm forward   |   {100*y:+.1f} cm left"
                print(end, f"mean abs {np.mean(errors):.2f} deg, gyro {math.degrees(controller.heading):+.2f} deg", flush=True)
            phase = f"{d.time-t0:.1f} s   |   yaw {heading:+.1f} deg   |   turn {controller.turn:+.2f} rad/s" if controller.moving else "Returning to stand"
        with viewer.lock():
            draw(viewer, paths)
        viewer.set_texts((None, None, f"{name}    |    {phase}    |    Space to pause",
                          f"External yaw torque {torque:+.3f} Nm" if torque else ""))
        viewer.sync()
        due += DT
        time.sleep(max(0., due - time.perf_counter()))
    if trial.phase != "done" or len(errors) != 250:
        raise RuntimeError("Incomplete walking trial")
    print(f"Peak tilt {peak:.1f} deg, settled yaw {heading:+.1f} deg", flush=True)
    return end


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gain", type=float, default=2., help="Turn rate per radian of error")
    parser.add_argument("--torque", type=float, default=0., help="External yaw torque in Nm")
    args = parser.parse_args()
    if not math.isfinite(args.gain) or args.gain <= 0 or not math.isfinite(args.torque):
        parser.error("Use a positive gain and finite torque")
    sim = Duck("flat")
    net = load_net()
    assert tuple(sim.m.joint(i).name for i in sim.m.actuator_trnid[:, 0]) == NAMES
    assert np.allclose(sim.home, HOME) and np.isclose(10 * sim.m.opt.timestep, DT)
    space = Event()
    with mj.viewer.launch_passive(sim.m, sim.d, key_callback=lambda k: space.set() if k == 32 else None,
                                  show_left_ui=False, show_right_ui=False) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = [.28, 0, .10]
            viewer.cam.distance = 1.15
            viewer.cam.azimuth = 0
            viewer.cam.elevation = -55
        while viewer.is_running():
            paths, rows, results = [], [], []
            for gain in (0., args.gain):
                result = run(sim, net, viewer, space, paths, gain, args.torque, rows)
                if result is None:
                    return
                results.append(result)
            log = ROOT / "runs" / f"heading-{time.time_ns()}.csv"
            log.parent.mkdir(exist_ok=True)
            with log.open("x", newline="") as out:
                writer = csv.writer(out)
                writer.writerow(["run","s","yaw_deg","gyro_deg","turn_rad_s","forward_m","left_m","tilt_deg"])
                writer.writerows(rows)
            print("Log", log, flush=True)
            viewer.set_texts((None, None, "\n".join(results) + "\nSpace to replay both", ""))
            while viewer.is_running() and not space.is_set():
                viewer.sync()
                time.sleep(.03)
            space.clear()


if __name__ == "__main__":
    main()
