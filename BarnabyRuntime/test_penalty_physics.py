"""Penalty checks that step the simulator. No hardware or window."""

import contextlib
import io
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from penalties import (
    SPEEDS,
    START_GAP,
    STRAIGHT,
    TOE,
    Attempt,
    Game,
    Runner,
    make_attempt,
    new_run,
    rerun,
)
from policy import DT, ROOT, load_net

sys.path.insert(0, str(ROOT.parent / "simulation"))
from duck import Duck
from first_steps import FirstSteps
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


def existing_walk(x, y, ticks):
    """Drive the flat scene the way simulate.py and heading_demo.py do."""
    sim, trial = Duck("flat"), FirstSteps(load_net(), drive=True)
    m, d = sim.m, sim.d
    d.qpos[:2] = x, y
    mj.mj_forward(m, d)
    states = []
    for i in range(ticks):
        mj.mj_step(m, d, nstep=10)
        pairs = m.geom_bodyid[d.contact.geom]
        feet = [
            np.any(
                ((pairs[:, 0] == k) & (pairs[:, 1] == sim.floor))
                | ((pairs[:, 1] == k) & (pairs[:, 0] == sim.floor))
            )
            for k in sim.feet
        ]
        gyro = d.sensor("gyro").data
        accel = d.sensor("accelerometer").data + [1.3, 0, 0]
        frame = SimpleNamespace(q=d.qpos[sim.qindex], velocity=d.qvel[sim.vindex], volts=None)
        command = np.zeros(7)
        command[0] = 0.12 if i > 100 else 0
        with contextlib.redirect_stdout(io.StringIO()):
            target = trial.step(
                d.time, frame, (gyro, accel, d.xmat[sim.base, 8]), feet, i == 100, command=command
            )
        if target is not None:
            d.ctrl[:] = target
        states.append(d.qpos.copy())
    return np.array(states)


class AttemptTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.game = Game()

    def test_walk_is_unchanged_with_the_ball_out_of_reach(self):
        # Two seconds standing, then ten seconds driving, five metres from the ball.
        ticks = 600
        frames = []
        self.game.play(Attempt(x=-5, y=0, heading=0, speed=0.12, limit=10.02), frames)
        walked = np.array(frames)[:ticks, :21]
        expected = existing_walk(-5, 0, ticks)
        self.assertGreater(expected[-1, 0] - expected[0, 0], 0.4)
        np.testing.assert_array_equal(walked, expected)

    def test_same_attempt_gives_the_same_result(self):
        attempt = Attempt(x=-0.4, y=-0.06, heading=0, speed=0.12, limit=6)
        first, other, second = [], [], []
        a = self.game.play(attempt, first)
        self.game.play(Attempt(x=-0.4, y=0.06, heading=0, speed=0.12, limit=6), other)
        b = self.game.play(attempt, second)
        self.assertEqual(a, b)
        np.testing.assert_array_equal(first, second)
        self.assertFalse(np.array_equal(first, other))

    def test_ball_on_his_left_is_left_of_his_centre_line(self):
        for offset in (0.12, -0.12):
            self.game.sim.place(-0.3, -offset, 0)
            self.assertAlmostEqual(self.game.ball_from_him()[1], offset)

    def test_turned_start_keeps_the_spot_and_the_heading_correction(self):
        frames = []
        heading = np.radians(10)
        self.game.play(Attempt(x=-2, y=0, heading=heading, speed=0.12, limit=10), frames)
        x, y = np.array(frames)[:, :2].T
        self.assertLess(np.hypot(x[0] + 2, y[0]), 0.002)
        # Barnaby drifts left by about 14% of the distance. Without correction he turns away.
        self.assertTrue(self.game.trial.policy.moving)
        walked = np.degrees(np.arctan2(y[-1] - y[150], x[-1] - x[150]))
        self.assertLess(abs(walked - 10 - 8), 6)

    def test_ball_out_of_his_path(self):
        result = self.game.play(Attempt(x=-START_GAP - TOE - 0.06, y=-0.4, heading=0, speed=0.15, limit=60))
        self.assertEqual(result.outcome, "no touch")
        self.assertLess(result.end, 30)

    def test_ball_rolls_in_while_he_stands(self):
        sim = self.game.sim
        self.game.start(Attempt(x=-1, y=0, heading=0, speed=0.12, limit=10))
        sim.d.qvel[sim.ball_dof] = 0.8
        sim.d.qvel[sim.ball_dof + 4] = 0.8 / sim.radius
        self.assertEqual(self.game.finish().outcome, "no touch")

    def test_he_scores_then_stops_and_stays_up(self):
        result = self.game.play(make_attempt(12, STRAIGHT, "A", 0, 0.062, Setup(), 0.2))
        self.assertEqual(result.outcome, "goal")
        self.assertGreater(result.offset, 0)
        self.assertLess(result.touched, result.crossed)
        self.assertGreater(result.end - result.crossed, 2)
        self.assertEqual(self.game.trial.phase, "waiting")

    def test_initial_contact_is_timed_before_integration(self):
        self.game.start(Attempt(x=-0.07, y=-0.08, heading=0, speed=0.12, limit=1))
        sim = self.game.sim
        self.assertIn(sim.ball, sim.d.contact.geom)
        self.game.step(0, False, deadline=1)
        self.assertEqual(self.game.referee.first_touch, 0)

    def test_crossing_on_the_last_step_counts(self):
        # This shot clears the line at 15.600 s, exactly 13.580 s after A.
        attempt = make_attempt(12, STRAIGHT, "A", 0, 0.063, Setup(), 0.2)
        frames = []
        result = self.game.play(replace(attempt, limit=13.580), frames)
        sim = self.game.sim
        self.assertEqual(result.outcome, "goal")
        self.assertAlmostEqual(result.crossed, 15.600)
        crossing = round(result.crossed / DT) - 1
        self.assertLess(frames[crossing - 1][sim.ball_pos] - sim.radius, sim.line)
        self.assertGreater(frames[crossing][sim.ball_pos] - sim.radius, sim.line)
        self.assertEqual(self.game.trial.phase, "waiting")

    def test_deadline_within_a_control_tick(self):
        # A ball in free flight clears the line on the 12 ms physics sample.
        for deadline in (0.011, 0.013):
            with self.subTest(deadline=deadline):
                self.game.start(Attempt(x=-1, y=0, heading=0, speed=0.12, limit=1))
                sim = self.game.sim
                sim.d.qpos[sim.ball_pos : sim.ball_pos + 3] = sim.line + sim.radius - 0.011, 0, 0.2
                sim.d.qvel[sim.ball_dof] = 1
                timed_out = self.game.step(0, False, deadline)
                if deadline < 0.012:
                    self.assertTrue(timed_out)
                    self.assertIsNone(self.game.referee.crossed)
                    self.assertAlmostEqual(sim.d.time, 0.010)
                else:
                    self.assertFalse(timed_out)
                    self.assertAlmostEqual(self.game.referee.crossed_at, 0.012)

    def test_clock_starts_when_drive_accepts_a(self):
        attempt = Attempt(x=-5, y=0, heading=0, speed=0.12, limit=10)
        result = self.game.play(attempt)
        first_policy_time = self.game.trial.rows[0][0]
        self.assertAlmostEqual(result.end - first_policy_time, attempt.limit)

    def test_tipping_over_is_a_fall(self):
        sim = self.game.sim
        self.game.start(Attempt(x=-1, y=0, heading=0, speed=0.12, limit=10))
        tilt = np.radians(70) / 2
        sim.d.qpos[3:7] = np.cos(tilt), np.sin(tilt), 0, 0
        self.assertEqual(self.game.finish().outcome, "fall")

    def test_ball_against_a_post_hits_the_frame(self):
        sim = self.game.sim
        self.game.start(Attempt(x=-1, y=0, heading=0, speed=0.12, limit=1))
        sim.d.qpos[sim.ball_pos + 1] = 0.3
        sim.d.qvel[sim.ball_dof] = 0.8
        sim.d.qvel[sim.ball_dof + 4] = 0.8 / sim.radius
        self.game.finish()
        self.assertTrue(self.game.referee.hit_frame)
        self.assertIsNone(self.game.referee.crossed)

    def test_ball_under_him(self):
        sim = self.game.sim
        for ahead, left, under in ((0, 0, True), (0.12, 0, False), (-0.12, 0, False), (0, 0.2, False)):
            with self.subTest(ahead=ahead, left=left):
                sim.place(-1, 0, np.radians(90))  # Facing left, so ahead is +y.
                sim.d.qpos[sim.ball_pos : sim.ball_pos + 2] = -1 - left, ahead
                mj.mj_forward(sim.m, sim.d)
                self.assertEqual(self.game.ball_under(), under)


class ReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        game = Game(Setup(ball_diameter=0.14))
        cls.folder = new_run(Path(temp.name), game.setup)
        runner = Runner(game, dict.fromkeys(SPEEDS, 0.062), cls.folder)
        with contextlib.redirect_stdout(io.StringIO()):
            cls.results = runner.play(12, STRAIGHT, "A")

    def test_replay_repeats_the_recorded_attempt(self):
        for number in (1, 10):
            replay = rerun(self.folder, number)
            self.assertTrue(replay.matches)
            self.assertEqual(replay.result, self.results[number - 1])
            # A timeout can end the last frame partway through a policy tick.
            self.assertEqual(len(replay.frames), int(np.ceil(round(replay.result.end / DT, 8))))

    def test_replay_uses_the_ball_of_that_run(self):
        self.assertAlmostEqual(rerun(self.folder, 1).game.sim.radius, 0.07)

    def test_changed_record_is_reported(self):
        table = self.folder / "attempts.csv"
        original = table.read_text()
        self.addCleanup(table.write_text, original)
        recorded = self.results[1].outcome
        rows = original.splitlines()
        rows[2] = rows[2].replace(f",{recorded},", ",out of time,")
        table.write_text("\n".join(rows) + "\n")
        replay = rerun(self.folder, 2)
        self.assertFalse(replay.matches)
        self.assertIn(f"now gives {recorded}, not the recorded out of time", replay.title)

    def test_changed_touch_is_reported(self):
        table = self.folder / "attempts.csv"
        original = table.read_text()
        self.addCleanup(table.write_text, original)
        table.write_text(original.replace(str(self.results[0].touched), "1.5"))
        replay = rerun(self.folder, 1)
        self.assertFalse(replay.matches)
        self.assertIn("DIFFERS FROM THE RECORD", replay.title)

    def test_wedged_ball_is_trapped(self):
        self.assertEqual(self.results[0].outcome, "trapped")

    def test_unknown_attempt(self):
        with self.assertRaisesRegex(SystemExit, "No attempt 11"):
            rerun(self.folder, 11)


if __name__ == "__main__":
    unittest.main()
