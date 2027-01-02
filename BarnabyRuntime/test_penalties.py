"""Penalty scene and scoring rules. Offline, without physics steps."""

import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from penalties import (
    POSITIONS,
    SPEEDS,
    STRAIGHT,
    Result,
    Runner,
    Setting,
    full_test,
    make_attempt,
    rolling_check,
    run_rounds,
)
from penalty_rules import Referee, outcome, position_passes, verdict
from policy import ROOT

sys.path.insert(0, str(ROOT.parent / "simulation"))
from duck import SCENES, model_for
from football import Football, Setup

SOLES = ("left_foot_bottom_tpu", "right_foot_bottom_tpu")


def can_touch(m, a, b):
    """MuJoCo filters contacts per body first, then per shape."""

    def match(types, affinities, i, j):
        return bool(types[i] & affinities[j] or types[j] & affinities[i])

    i, j = m.geom_bodyid[a], m.geom_bodyid[b]
    return match(m.body_contype, m.body_conaffinity, i, j) and match(
        m.geom_contype, m.geom_conaffinity, a, b
    )


def shapes(m, body):
    return np.flatnonzero(m.geom_bodyid == m.body(body).id)


def top(sim):
    """Highest point of Barnaby's meshes in the current pose."""
    m, d = sim.m, sim.d
    heights = []
    for g in sim.robot_geoms:
        mesh = m.geom_dataid[g]
        first = m.mesh_vertadr[mesh]
        points = m.mesh_vert[first : first + m.mesh_vertnum[mesh]]
        heights.append((points @ d.geom_xmat[g].reshape(3, 3)[2]).max() + d.geom_xpos[g][2])
    return max(heights)


class SceneTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = Football()

    def test_ball_touches_floor_goal_and_all_of_barnaby(self):
        m, ball = self.sim.m, self.sim.ball
        self.assertTrue(can_touch(m, ball, m.geom("floor").id))
        for g in shapes(m, "goal"):
            self.assertTrue(can_touch(m, ball, g))
        for body in ("foot_assembly", "foot_assembly_2", "knee_and_ankle_assembly_2",
                     "trunk_assembly", "head_assembly"):
            self.assertTrue(any(can_touch(m, ball, g) for g in shapes(m, body)), body)

    def test_goal_touches_all_of_barnaby(self):
        m = self.sim.m
        for body in ("foot_assembly", "knee_and_ankle_assembly_4", "trunk_assembly", "head_assembly"):
            for post in shapes(m, "goal"):
                self.assertTrue(any(can_touch(m, post, g) for g in shapes(m, body)), body)

    def test_barnaby_gains_no_contact_with_himself_or_the_floor(self):
        m = self.sim.m
        soles = {m.geom(name).id for name in SOLES}
        floor = m.geom("floor").id
        for i, a in enumerate(self.sim.robot_geoms):
            self.assertEqual(can_touch(m, a, floor), a in soles)
            for b in self.sim.robot_geoms[i + 1 :]:
                self.assertEqual(can_touch(m, a, b), {a, b} == soles)

    def test_goal_opening(self):
        m, d = self.sim.m, self.sim.d
        left, right, bar = (m.geom(n).id for n in ("left_post", "right_post", "crossbar"))
        inner = d.geom_xpos[left][1] - d.geom_xpos[right][1] - m.geom_size[left][0] - m.geom_size[right][0]
        self.assertAlmostEqual(inner, 0.60)
        self.assertAlmostEqual(d.geom_xpos[bar][2] - m.geom_size[bar][0], 0.50)
        # Only the two posts reach the floor, and the line is at their rear face.
        self.assertEqual(set(shapes(m, "goal")), {left, right, bar})
        for post in (left, right):
            self.assertAlmostEqual(d.geom_xpos[post][2] - m.geom_size[post][1], 0)
            self.assertAlmostEqual(d.geom_xpos[post][0] + m.geom_size[post][0], self.sim.line)
        self.assertAlmostEqual(self.sim.line - d.geom_xpos[self.sim.ball][0], 0.50)

    def test_measured_ball_and_goal(self):
        sim = Football(Setup(ball_diameter=0.14, ball_mass=0.08, goal_width=0.8, goal_height=0.55, post=0.04))
        m = sim.m
        self.assertAlmostEqual(m.geom_size[sim.ball][0], 0.07)
        self.assertAlmostEqual(m.body("ball").mass[0], 0.08)
        left, right, bar = (m.geom(n).id for n in ("left_post", "right_post", "crossbar"))
        self.assertAlmostEqual(m.geom_size[left][0], 0.02)
        self.assertAlmostEqual(m.geom_pos[left][1] - m.geom_pos[right][1] - 0.04, 0.8)
        self.assertAlmostEqual(m.geom_pos[bar][2] - 0.02, 0.55)

    def test_antennas_are_folded_forward(self):
        self.assertLess(top(self.sim), 0.42)

    def test_existing_scenes_keep_their_contacts(self):
        for scene in SCENES:
            m = model_for(scene)
            active = {
                m.geom(g).name: (int(m.geom_contype[g]), int(m.geom_conaffinity[g]))
                for g in range(m.ngeom)
                if m.geom_contype[g] or m.geom_conaffinity[g]
            }
            expected = {"floor": (1, 0), **{name: (1, 1) for name in SOLES}}
            if scene == "steps":
                expected.update({f"strip{i}": (1, 0) for i in range(18)})
            self.assertEqual(active, expected, scene)


LINE, RADIUS = 0.5, 0.06


def watch(path, touches=(), frame_hits=()):
    """Show the referee one ball position every 0.1 s. Touches and hits are indices."""
    referee = Referee(LINE, 0.6, 0.5, RADIUS)
    for i, (x, y) in enumerate(path):
        referee.contacts(i / 10, i in touches, i in frame_hits)
        referee.see(i / 10, (x, y, RADIUS))
    return referee


def judge(referee, **end):
    facts = dict(fallen=False, under=False, time=1.0, ball_speed=0.0)
    return outcome(referee, **{**facts, **end})


class ScoringTests(unittest.TestCase):
    IN = ((0, 0), (0.3, 0.1), (0.53, 0.1), (0.57, 0.1))

    def test_goal(self):
        self.assertEqual(judge(watch(self.IN, touches=[0])), "goal")

    def test_goal_then_fall(self):
        self.assertEqual(judge(watch(self.IN, touches=[0]), fallen=True, time=1.3), "fall")

    def test_ball_goes_in_without_him(self):
        self.assertEqual(judge(watch(self.IN)), "no touch")
        self.assertEqual(judge(watch(self.IN, touches=[3])), "no touch")

    def test_ball_stuck_between_his_feet(self):
        stuck = watch([(0.1, 0)] * 10, touches=[8])
        self.assertEqual(judge(stuck, under=True, time=1.2), "trapped")
        self.assertEqual(judge(stuck, under=True, time=1.4), "stopped short")
        self.assertEqual(judge(stuck, under=False, time=1.2), "stopped short")

    def test_off_the_post(self):
        path = ((0.3, 0.3), (0.42, 0.3), (0.3, 0.25))
        self.assertEqual(judge(watch(path, touches=[0], frame_hits=[1])), "wide")

    def test_in_off_the_post(self):
        path = ((0.3, 0.3), (0.42, 0.25), (0.6, 0.1))
        self.assertEqual(judge(watch(path, touches=[0], frame_hits=[1])), "goal")

    def test_still_dribbling(self):
        self.assertEqual(judge(watch([(0.2, 0), (0.4, 0)], touches=[0, 1]), ball_speed=0.06), "out of time")

    def test_ball_still_on_the_line(self):
        referee = watch([(0.3, 0), (0.559, 0)], touches=[0])
        self.assertIsNone(referee.crossed)
        self.assertEqual(judge(referee, ball_speed=0.1), "out of time")

    def test_first_crossing_counts(self):
        self.assertEqual(judge(watch([*self.IN, (0.4, 0.1)], touches=[0])), "goal")
        around = ((0.3, 0.4), (0.6, 0.45), (0.8, 0.1), (0.4, 0.1), (0.6, 0.1))
        self.assertEqual(judge(watch(around, touches=[0])), "wide")

    def test_over_the_bar(self):
        referee = Referee(LINE, 0.6, 0.5, RADIUS)
        referee.contacts(0, True, False)
        referee.see(0, (0.3, 0, 0.6))
        referee.see(0.1, (0.6, 0, 0.6))
        self.assertEqual(judge(referee), "wide")

    def test_position_and_test_bars(self):
        def attempts(goals):
            return ["goal"] * goals + ["wide"] * (10 - goals)

        self.assertTrue(position_passes(attempts(8)))
        self.assertFalse(position_passes(attempts(7)))
        self.assertTrue(verdict([True] * 7 + [False] * 2))
        self.assertFalse(verdict([True] * 6 + [False] * 3))

    def test_invalid_attempt_gives_no_verdict(self):
        invalid = position_passes(["goal"] * 9 + ["invalid"])
        self.assertIsNone(invalid)
        self.assertIsNone(verdict([True] * 8 + [invalid]))


def results(goals):
    return [Result("goal" if i < goals else "wide", 0.0, 1.0, None, 9.0) for i in range(10)]


class Script:
    """Made-up attempts. goals(position, setting, starts, slowdown) gives goals out of ten."""

    def __init__(self, goals):
        self.goals, self.calls = goals, []

    def __call__(self, position, setting, starts, slowdown=None):
        self.calls.append((position, setting, starts, slowdown))
        return results(self.goals(position, setting, starts, slowdown))

    def played(self, starts):
        return [c[:2] for c in self.calls if c[2] == starts]


class RoundTests(unittest.TestCase):
    good = POSITIONS[:6]  # One short of a pass.
    bad = POSITIONS[6]

    def fixes(self, goals):
        """Six positions pass at once. goals() decides the rest."""
        return Script(lambda p, s, starts, _: 10 if p in self.good else goals(p, s, starts))

    def test_good_first_round_needs_no_fixes(self):
        play = Script(lambda p, *_: 8 if p in POSITIONS[:7] else 0)
        final, passed = run_rounds(play)
        self.assertTrue(passed)
        self.assertEqual(play.calls, [(p, STRAIGHT, "A", None) for p in POSITIONS])

    def test_fixes_run_at_every_failed_position(self):
        play = self.fixes(lambda *_: 0)
        _, passed = run_rounds(play)
        self.assertFalse(passed)
        tried = play.played("B")
        self.assertEqual({p for p, _ in tried}, set(POSITIONS[6:]))
        self.assertEqual(len(set(tried)), 3 * 14)
        self.assertNotIn(STRAIGHT, {s for _, s in tried})
        self.assertEqual(play.played("C"), [])

    def test_confirmed_fix_passes(self):
        fix = Setting(0.15, -5)
        play = self.fixes(lambda p, s, starts: 9 if (p, s) == (self.bad, fix) else 0)
        final, passed = run_rounds(play)
        self.assertTrue(passed)
        self.assertEqual((final[self.bad].setting, final[self.bad].starts), (fix, "C"))

    def test_lucky_fix_fails_without_a_second_try(self):
        lucky, second = Setting(0.12, 5), Setting(0.15, 10)
        counts = {(lucky, "B"): 8, (lucky, "C"): 6, (second, "B"): 8, (second, "C"): 10}
        play = self.fixes(lambda p, s, starts: counts.get((s, starts), 0) if p == self.bad else 0)
        final, passed = run_rounds(play)
        self.assertFalse(passed)
        self.assertEqual(play.played("C"), [(self.bad, lucky)])
        self.assertEqual(final[self.bad].goals, 6)

    def test_seven_goals_get_no_confirmation(self):
        play = self.fixes(lambda p, s, starts: 7 if s == Setting(0.12, 5) else 0)
        _, passed = run_rounds(play)
        self.assertFalse(passed)
        self.assertEqual(play.played("C"), [])

    def test_ties_prefer_the_smaller_turn_then_the_usual_speed(self):
        for equal, best in (
            ({Setting(0.12, 10), Setting(0.15, -5)}, Setting(0.15, -5)),
            ({Setting(0.15, 5), Setting(0.10, 5)}, Setting(0.10, 5)),
        ):
            play = self.fixes(lambda p, s, starts, equal=equal: 9 if s in equal else 0)
            run_rounds(play)
            self.assertEqual({s for _, s in play.played("C")}, {best})

    def test_rolling_check_reuses_the_final_attempts(self):
        play = Script(lambda p, s, starts, slowdown: 0 if slowdown == 0.3 else 10)
        final, passed = run_rounds(play)
        self.assertTrue(passed)
        play.calls.clear()
        self.assertEqual(rolling_check(final, play), {0.1: True, 0.3: False})
        self.assertEqual(
            play.calls, [(p, STRAIGHT, "A", slowdown) for slowdown in (0.1, 0.3) for p in POSITIONS]
        )

    def test_start_variations(self):
        seen = set()
        for speed in SPEEDS:
            starts = [
                make_attempt(p, Setting(speed, 0), name, k, 0.6 * speed, Setup(), 0.2)
                for name in "ABC"
                for k in range(10)
                for p in (12, 0, -12)
            ]
            for i, a in enumerate(starts):
                position = (12, 0, -12)[i % 3]
                # Where his straight path passes the ball, against the undisturbed start.
                meeting = a.y - a.x * np.tan(a.heading)
                self.assertLessEqual(abs(meeting + position / 100), 0.015)
            seen = {(a.x, a.y, a.heading) for a in starts}
            self.assertEqual(len(seen), len(starts))
            spread = [a.x for a in starts[:30:3]]
            np.testing.assert_allclose(np.diff(spread), -0.6 * speed * 0.54 / 10)


class RunnerTests(unittest.TestCase):
    def run_test(self, play):
        game = SimpleNamespace(setup=Setup(), play=play)
        with tempfile.TemporaryDirectory() as folder:
            runner = Runner(game, dict.fromkeys(SPEEDS, 0.06), Path(folder))
            text = full_test(runner)
            rows = (Path(folder) / "attempts.csv").read_text().splitlines()
        return text, rows

    def test_result_text(self):
        text, rows = self.run_test(lambda a: Result("goal" if a.y < 0.08 else "fall", 0.03, 1.0, 2.0, 9.0))
        self.assertIn("Test passed", text)
        self.assertRegex(text, r"12 cm left +10/10")
        self.assertRegex(text, r"12 cm right +0/10.*10 fall")
        self.assertIn("Ball 12 cm, 50 g", text)
        self.assertIn("would not change", text)
        self.assertEqual(len(rows), 1 + 90 + 180)

    def test_error_in_one_attempt_gives_no_verdict(self):
        # Attempt 17 is in the first round, attempt 100 in the rolling check.
        for number in (17, 100):
            with self.subTest(number=number):
                count = iter(range(1, 1000))

                def play(attempt, count=count, number=number):
                    if next(count) == number:
                        raise FloatingPointError("Unexpected simulation reset")
                    return Result("goal", 0.0, 1.0, 2.0, 9.0)

                text, rows = self.run_test(play)
                self.assertIn("No verdict", text)
                self.assertIn(f"attempt {number}:", text)
                self.assertNotIn("Test passed", text)
                self.assertIn("invalid", rows[number])


if __name__ == "__main__":
    unittest.main()
