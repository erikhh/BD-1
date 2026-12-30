"""View measured servo angles relative to the torso. Offline only."""
from argparse import ArgumentParser
from pathlib import Path
from queue import SimpleQueue
from time import perf_counter, sleep
import sys

import mujoco as mj
import mujoco.viewer
import numpy as np

from policy import NAMES, ROOT


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--speed", type=float, default=.2)
    args = parser.parse_args()
    if not np.isfinite(args.speed) or args.speed <= 0:
        parser.error("Use a positive playback speed")
    with np.load(args.log, allow_pickle=False) as data:
        t, q, obs = data["t"], data["q"], data["obs"]
        if (tuple(data["joints"]) != NAMES or len(t) < 2 or not (np.diff(t)>0).all()
                or q.shape != (len(t),14) or obs.shape != (len(t),101)
                or not all(np.isfinite(v).all() for v in (t,q,obs))):
            raise ValueError("Expected a complete first-steps log in policy order")
    t = t - t[0]
    sys.path.insert(0, str(ROOT.parent / "simulation"))
    from duck import model_for
    m = model_for("flat")
    d = mj.MjData(m)
    # No measured world position or full orientation. Omit the ground plane
    # instead of implying a particular distance, height or contact geometry.
    m.geom("floor").rgba[3] = 0
    indices = [m.joint(name).qposadr[0] for name in NAMES]
    mj.mj_resetDataKeyframe(m, d, m.keyframe("home").id)
    base = d.qpos[:7].copy()
    d.qpos[indices] = q[0]
    keys = SimpleQueue()
    with mujoco.viewer.launch_passive(m, d, key_callback=keys.put,
                                      show_left_ui=False, show_right_ui=False) as view:
        with view.lock():
            view.cam.lookat[:] = [0, 0, .18]
            view.cam.distance = .76
            view.cam.azimuth = 125
            view.cam.elevation = -8
        print(f"Playing {len(t)} measured samples, {t[-1]:.2f}s at {args.speed:g}x", flush=True)
        stamp = perf_counter()
        cursor = 0.
        paused = False
        i = 0
        while view.is_running():
            now = perf_counter()
            if not paused:
                cursor += (now - stamp)*args.speed
                if cursor >= t[-1] + .22:
                    cursor = 0.
            stamp = now
            while not keys.empty():
                key = keys.get()
                if key == 32:
                    paused = not paused
                elif key in (263,262):  # GLFW left/right arrows
                    paused = True
                    i = max(0, min(len(t)-1, i + (1 if key == 262 else -1)))
                    cursor = t[i]
            i = max(0, int(np.searchsorted(t, cursor, side="right"))-1)
            j = min(i+1, len(t)-1)
            alpha = (cursor-t[i])/(t[j]-t[i]) if j != i else 0.
            with view.lock():
                d.qpos[:7] = base
                d.qpos[indices] = q[i] + alpha*(q[j]-q[i])
                d.time = min(cursor,t[-1])
                mj.mj_forward(m, d)
            left, right = ("pressed" if x else "open" for x in obs[i,97:99])
            state = "Paused" if paused else f"{args.speed:g}x"
            view.set_texts([
                (None,None,f"Barnaby   |   Measured joints   |   {state}\n"
                           f"{d.time:.2f} / {t[-1]:.2f} s     Frame {i+1} / {len(t)}",""),
                (None,mj.mjtGridPos.mjGRID_TOPRIGHT,"Foot switches\nLeft\nRight",f"\n{left}\n{right}"),
                (None,mj.mjtGridPos.mjGRID_BOTTOMLEFT,
                 "Fixed torso   |   Space to pause or resume   |   Arrows to step","")])
            view.sync()
            sleep(.01)


if __name__ == "__main__":
    main()
