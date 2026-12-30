"""Penalty checks that step the simulator. No hardware or window."""

import sys
import unittest

import numpy as np
from policy import ROOT

sys.path.insert(0, str(ROOT.parent / "simulation"))
from football import Football, Setup


def rolling_distance(speed, slowdown):
    """Roll the ball sideways, clear of Barnaby and the goal, until it stops."""
    sim = Football(Setup(slowdown=slowdown))
    d = sim.d
    for _ in range(100):  # It starts just above the floor.
        sim.roll()
    start = d.qpos[sim.ball_pos + 1]
    d.qvel[sim.ball_dof + 1] = speed
    d.qvel[sim.ball_dof + 3] = -speed / sim.radius
    for _ in range(int(2 * speed / slowdown / sim.m.opt.timestep)):
        sim.roll()
        if np.hypot(*d.qvel[sim.ball_dof : sim.ball_dof + 2]) < 1e-3:
            break
    else:
        raise AssertionError("The ball did not stop")
    return d.qpos[sim.ball_pos + 1] - start


class RollingTests(unittest.TestCase):
    def test_ball_stops_at_the_requested_slowdown(self):
        for speed, slowdown, expected in (
            (0.1, 0.2, 0.025),
            (0.3, 0.2, 0.225),
            (0.6, 0.2, 0.90),
            (0.3, 0.1, 0.45),
            (0.3, 0.3, 0.15),
        ):
            with self.subTest(speed=speed, slowdown=slowdown):
                distance = rolling_distance(speed, slowdown)
                self.assertLess(abs(distance - expected), 0.1 * expected, distance)


if __name__ == "__main__":
    unittest.main()
