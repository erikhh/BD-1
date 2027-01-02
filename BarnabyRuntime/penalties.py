"""Scripted penalties: can Barnaby's present walk score? Simulation only.

Run without arguments for the full test. It takes several minutes and opens no window.
"""

import argparse
import contextlib
import csv
import io
import json
import math
import sys
import time
from collections import Counter
from dataclasses import asdict, astuple, dataclass, fields
from datetime import datetime
from pathlib import Path
from statistics import median
from threading import Event
from types import SimpleNamespace
from typing import NamedTuple

import numpy as np
from first_steps import FirstSteps
from penalty_rules import (
    AT_REST,
    GOAL,
    GOALS_PER_POSITION,
    INVALID,
    MISSES,
    POSITIONS_TO_PASS,
    Referee,
    outcome,
    position_passes,
    verdict,
)
from policy import DT, ROOT, load_net, say

sys.path.insert(0, str(ROOT.parent / "simulation"))
from football import BALL_TO_LINE, Football, Setup

START_GAP = 0.20  # Between the front of his soles and the ball, in metres.
STAND_TICKS = 100  # Two seconds on both feet before A, as in simulate.py.
CELEBRATE = 2.0  # Seconds he must stay up after his normal stop.
# Sole geometry from the home pose, in metres.
TOE = 0.035  # Front of the soles, ahead of the base.
SOLE_LENGTH, SOLE_WIDTH = 0.103, 0.041

POSITIONS = tuple(range(12, -13, -3))  # Ball left of his centre line, in cm.
SPEEDS = (0.10, 0.12, 0.15)  # Requests in m/s. He does not walk forward at 0.08.
HEADINGS = (-10, -5, 0, 5, 10)  # Degrees at the start, left positive.
ATTEMPTS = 10
SIDEWAYS, TURN = 0.007, 1.2  # Largest start variation, in metres and degrees.
CHECK_SLOWDOWNS = (0.1, 0.3)
TIME_ALLOWANCE = 1.5
GAIT_TICKS = 27


class Setting(NamedTuple):
    speed: float
    heading: int


STRAIGHT = Setting(0.12, 0)
FIXES = tuple(Setting(v, h) for v in SPEEDS for h in HEADINGS if (v, h) != STRAIGHT)


@dataclass(frozen=True)
class Attempt:
    """Where he starts and what he is asked to do. SI units, heading in radians."""

    x: float
    y: float
    heading: float
    speed: float
    limit: float  # Seconds from the A press.
    slowdown: float = Setup.slowdown


@dataclass(frozen=True)
class Result:
    outcome: str
    offset: float | None  # Ball left of his centre line at first touch, in metres.
    touched: float | None  # Times in seconds from the start of standing.
    crossed: float | None
    end: float
    error: str = ""


class Game:
    """Play attempts one after another in one simulator."""

    def __init__(self, setup=Setup()):
        self.setup = setup
        self.sim = Football(setup)
        self.net = load_net()
        # Plain sets are much faster than arrays for the few contacts in each physics step.
        self.robot_geoms = set(self.sim.robot_geoms.tolist())
        self.goal_geoms = set(self.sim.goal_geoms.tolist())

    def start(self, attempt):
        self.attempt = attempt
        self.sim.place(attempt.x, attempt.y, attempt.heading)
        self.sim.slowdown = attempt.slowdown
        self.trial = FirstSteps(self.net, drive=True)
        self.referee = Referee(
            self.sim.line, self.setup.goal_width, self.setup.goal_height, self.sim.radius
        )
        self.tick = 0
        self.offset = None

    def from_him(self, point):
        """Position ahead and to the left of his base, along his heading."""
        d, base = self.sim.d, self.sim.base
        yaw = math.atan2(d.xmat[base, 3], d.xmat[base, 0])
        c, s = math.cos(yaw), math.sin(yaw)
        x, y = (point - d.xpos[base])[:2]
        return np.array([c * x + s * y, c * y - s * x])

    def ball_from_him(self):
        return self.from_him(self.sim.d.xpos[self.sim.ball_body])

    def step(self, forward, a, deadline):
        """Advance one policy tick, returning True if time runs out before a goal."""
        sim, d = self.sim, self.sim.d
        dt = sim.m.opt.timestep
        ball = d.qpos[sim.ball_pos : sim.ball_pos + 3]
        for i in range(10):
            before = d.time
            sim.roll()
            # MuJoCo computes contacts and xpos before integrating qpos and time.
            other = {g for pair in d.contact.geom.tolist() if sim.ball in pair for g in pair}
            touched = not other.isdisjoint(self.robot_geoms)
            self.referee.contacts(before, touched, not other.isdisjoint(self.goal_geoms))
            if touched and self.offset is None:
                self.offset = float(self.ball_from_him()[1])
            self.referee.see(d.time, ball)
            # Include the last complete physics step at or before the deadline.
            timed_out = self.referee.crossed is None and d.time + dt > deadline
            if timed_out:
                break
        expected = self.tick * DT + (i + 1) * dt
        if not np.isfinite(d.qpos).all() or abs(d.time - expected) > 1e-5:
            raise FloatingPointError("Unexpected simulation reset")
        if timed_out:
            return True
        self.tick += 1
        frame = SimpleNamespace(q=d.qpos[sim.qindex], velocity=d.qvel[sim.vindex], volts=None)
        command = np.zeros(7)
        command[0] = forward
        with contextlib.redirect_stdout(io.StringIO()):
            target = self.trial.step(d.time, frame, sim.imu(), sim.feet_down(), a, command=command)
        if target is not None:
            d.ctrl[:] = target
        return False

    def ball_speed(self):
        return math.hypot(*self.sim.d.qvel[self.sim.ball_dof : self.sim.ball_dof + 2])

    def soles(self):
        return np.array([self.from_him(self.sim.d.geom_xpos[g]) for g in self.sim.soles])

    def ball_behind(self):
        """At rest and wholly behind his soles, so he cannot reach it any more."""
        heel = self.soles()[:, 0].min() - SOLE_LENGTH / 2
        return self.ball_speed() < AT_REST and self.ball_from_him()[0] + self.sim.radius < heel

    def ball_under(self):
        """Between his feet or under him. A ball in front of his toes is not."""
        soles = self.soles()
        ahead, left = self.ball_from_him()
        toe = soles[:, 0].max() + SOLE_LENGTH / 2
        heel = soles[:, 0].min() - SOLE_LENGTH / 2
        inside = soles[:, 1].min() - SOLE_WIDTH / 2 < left < soles[:, 1].max() + SOLE_WIDTH / 2
        return bool(inside and heel < ahead < toe + self.sim.radius / 2)

    def finish(self, frames=None):
        """Play until the attempt ends. Append the pose after every tick to frames."""
        deadline = math.inf
        standing = None
        while True:
            scored = self.referee.crossed == "in"
            start = not scored and self.tick == STAND_TICKS
            stop = scored and self.trial.phase == "policy" and self.trial.stopping is None
            # Drive mode ignores A unless the sticks are centred.
            driving = self.tick > STAND_TICKS and not scored
            timed_out = self.step(self.attempt.speed if driving else 0, start or stop, deadline)
            if frames is not None:
                frames.append(self.sim.d.qpos.copy())
            now = self.sim.d.time
            if start:
                if self.trial.phase != "policy":
                    raise RuntimeError("He did not start walking")
                # A is accepted at the end of the tick. Allow for clock roundoff.
                deadline = now + self.attempt.limit + 1e-9
                timed_out = now + self.sim.m.opt.timestep > deadline
            if self.sim.check_fall() or timed_out:
                break
            if self.referee.crossed == "in":
                if self.trial.phase == "waiting":
                    standing = now if standing is None else standing
                    if now - standing >= CELEBRATE:
                        break
            elif self.referee.crossed == "out" or self.ball_behind():
                break
        return Result(
            outcome=outcome(
                self.referee,
                fallen=self.sim.fallen,
                under=self.ball_under(),
                time=now,
                ball_speed=self.ball_speed(),
            ),
            offset=self.offset,
            touched=self.referee.first_touch,
            crossed=self.referee.crossed_at,
            end=now,
        )

    def play(self, attempt, frames=None):
        self.start(attempt)
        return self.finish(frames)

    def walking_speed(self, request):
        """Steady speed on open floor, over ten strides."""
        frames = []
        # Keep the original measurement window ending 10 s after the standing ticks.
        self.play(Attempt(x=-5, y=0, heading=0, speed=request, limit=10 - DT), frames)
        strides = 10 * GAIT_TICKS
        return math.dist(frames[-1][:2], frames[-1 - strides][:2]) / (strides * DT)


def make_attempt(position, setting, starts, k, walking, setup, slowdown):
    """Attempt k of a set of ten. walking is his measured speed for this request.

    The three sets A, B and C share no start. Each spreads the distance to the ball
    over one stride, so that every part of the stride meets it.
    """
    index = "ABC".index(starts)
    n = ATTEMPTS * index + k + 1
    # Additive sequences fill the range evenly for any number of attempts.
    side = SIDEWAYS * (2 * (n * 0.7548776662 % 1) - 1)
    turn = TURN * (2 * (n * 0.5698402910 % 1) - 1)
    stride = walking * GAIT_TICKS * DT
    x = -(START_GAP + TOE + setup.ball_diameter / 2 + stride * (k + index / 3) / ATTEMPTS)
    return Attempt(
        x=x,
        y=side - position / 100,
        heading=math.radians(setting.heading + turn),
        speed=setting.speed,
        limit=TIME_ALLOWANCE * (BALL_TO_LINE - x) / walking,
        slowdown=slowdown,
    )


class Block(NamedTuple):
    """Ten attempts at one position."""

    setting: Setting
    starts: str
    results: list

    @property
    def outcomes(self):
        return [r.outcome for r in self.results]

    @property
    def goals(self):
        return self.outcomes.count(GOAL)

    @property
    def passes(self):
        return position_passes(self.outcomes)

    def rank(self):
        """Most goals, then the smallest turn, then the usual speed."""
        speed, heading = self.setting
        return self.goals, -abs(heading), -abs(speed - STRAIGHT.speed)


def run_rounds(play):
    """Return the deciding block per position and the verdict.

    play(position, setting, starts) returns ten results.
    """

    def block(position, setting, starts):
        return Block(setting, starts, play(position, setting, starts))

    def judged():
        return verdict([b.passes for b in final.values()])

    final = {p: block(p, STRAIGHT, "A") for p in POSITIONS}
    if judged() is not False:
        return final, judged()
    for p in [p for p in POSITIONS if not final[p].passes]:
        tries = [final[p], *(block(p, setting, "B") for setting in FIXES)]
        invalid = [t for t in tries if t.passes is None]
        best = invalid[0] if invalid else max(tries, key=Block.rank)
        # A lucky setting must repeat its result from ten new starts.
        final[p] = block(p, best.setting, "C") if best.passes else best
    return final, judged()


def rolling_check(final, play):
    """Verdict at other rolling slowdowns, with the same settings and starts."""
    return {
        slowdown: verdict(
            [b._replace(results=play(p, b.setting, b.starts, slowdown)).passes for p, b in final.items()]
        )
        for slowdown in CHECK_SLOWDOWNS
    }


class Runner:
    """Play blocks of ten and write one row per attempt."""

    COLUMNS = (
        "attempt", "round", "position_cm", "heading_deg", "starts", "start",
        *(f.name for f in fields(Attempt)), *(f.name for f in fields(Result)),
    )  # fmt: skip
    ROUNDS = {"A": "first round", "B": "fixes", "C": "confirmation"}

    def __init__(self, game, walking, folder):
        self.game, self.walking, self.folder = game, walking, folder
        self.count = 0
        self.invalid = []

    def play(self, position, setting, starts, slowdown=None):
        name = self.ROUNDS[starts] if slowdown is None else "rolling check"
        setup = self.game.setup
        results = []
        with (self.folder / "attempts.csv").open("a", newline="") as out:
            writer = csv.writer(out)
            if not self.count:
                writer.writerow(self.COLUMNS)
            for k in range(ATTEMPTS):
                self.count += 1
                attempt = make_attempt(
                    position, setting, starts, k, self.walking[setting.speed], setup,
                    setup.slowdown if slowdown is None else slowdown,
                )  # fmt: skip
                try:
                    result = self.game.play(attempt)
                except Exception as error:  # A simulator error is not a miss.
                    result = Result(INVALID, None, None, None, 0, f"{type(error).__name__}: {error}")
                    self.invalid.append((self.count, result.error))
                results.append(result)
                writer.writerow(
                    [self.count, name, position, setting.heading, starts, k + 1]
                    + [*astuple(attempt), *astuple(result)]
                )
        say(f"{name:13s} {side(position):12s} {describe(setting):25s} {Block(setting, starts, results).goals}/10")
        return results


def side(cm):
    """A sideways distance in words."""
    return "centre" if round(cm) == 0 else f"{abs(cm):.0f} cm {'left' if cm > 0 else 'right'}"


def describe(setting):
    turn = setting.heading
    return f"{setting.speed:.2f} m/s, " + (
        f"{abs(turn)} deg {'left' if turn > 0 else 'right'}" if turn else "straight"
    )


def result_map(final):
    """One line per ball position, seen from behind Barnaby from left to right."""
    lines = [f"{'Ball position':14s} {'Goals':6s} {'Result':7s} {'Speed and heading':22s} {'At first touch':15s} Misses"]
    for position, b in final.items():
        offsets = [100 * r.offset for r in b.results if r.offset is not None]
        counts = Counter(b.outcomes)
        misses = ", ".join(f"{counts[m]} {m}" for m in (*MISSES, INVALID) if counts[m])
        result = {True: "pass", False: "fail", None: "none"}[b.passes]
        lines.append(
            f"{side(position):14s} {f'{b.goals}/{ATTEMPTS}':6s} {result:7s} {describe(b.setting):22s} "
            f"{side(median(offsets)) if offsets else '-':15s} {misses or '-'}"
        )
    return "\n".join(lines)


def full_test(runner):
    """Run every round and return the map and verdict as text."""
    final, passed = run_rounds(runner.play)
    s = runner.game.setup
    lines = [result_map(final), ""]
    if passed is not None:
        checks = rolling_check(final, runner.play)
        if runner.invalid:
            passed = None
    if passed is None:
        lines += [f"No verdict. The simulator failed in attempt {n}: {error}" for n, error in runner.invalid]
    else:
        good = sum(b.passes for b in final.values())
        lines.append(
            f"Test {'passed' if passed else 'failed'}. {good} of {len(POSITIONS)} positions scored at least "
            f"{GOALS_PER_POSITION} of {ATTEMPTS}. The test needs {POSITIONS_TO_PASS}."
        )
        for slowdown, other in checks.items():
            change = "would not change" if other == passed else "would change"
            lines.append(f"Rolling check: at a slowdown of {slowdown:g} m/s2 the verdict {change}.")
    lines.append(
        f"Ball {100 * s.ball_diameter:g} cm, {1000 * s.ball_mass:g} g. Goal opening {100 * s.goal_width:g} x "
        f"{100 * s.goal_height:g} cm, posts {100 * s.post:g} cm. Rolling slowdown {s.slowdown:g} m/s2."
    )
    return "\n".join(lines)


def new_run(parent, setup):
    folder = parent / datetime.now().strftime("%Y%m%d-%H%M%S-penalties")
    folder.mkdir(parents=True)
    (folder / "settings.json").write_text(json.dumps(asdict(setup), indent=2))
    return folder


class Replay(NamedTuple):
    game: Game
    frames: list
    result: Result
    matches: bool
    title: str


def rerun(folder, number):
    """Play a recorded attempt again with the settings of its run."""
    folder = Path(folder)
    with (folder / "attempts.csv").open(newline="") as table:
        row = next((row for row in csv.DictReader(table) if row["attempt"] == str(number)), None)
    if row is None:
        raise SystemExit(f"No attempt {number} in {folder}")
    if row["outcome"] == INVALID:
        raise SystemExit(f"Attempt {number} has no result to replay: {row['error']}")
    game = Game(Setup(**json.loads((folder / "settings.json").read_text())))
    frames = []
    result = game.play(Attempt(**{f.name: float(row[f.name]) for f in fields(Attempt)}), frames)
    recorded = [row[f.name] for f in fields(Result)]
    matches = ["" if v is None else str(v) for v in astuple(result)] == recorded
    title = (
        f"Attempt {number}, {row['round']}: ball {side(float(row['position_cm']))}, "
        f"{describe(Setting(float(row['speed']), int(row['heading_deg'])))}\n"
    )
    if matches:
        title += f"Result: {result.outcome}"
    elif result.outcome != row["outcome"]:
        title += f"DIFFERS FROM THE RECORD: now gives {result.outcome}, not the recorded {row['outcome']}"
    else:
        title += f"DIFFERS FROM THE RECORD: {result.outcome}, but the touch or the times are not the same"
    return Replay(game, frames, result, matches, title)


def show(replay):
    """Play the poses at normal speed. Space pauses, and replays after the end."""
    import mujoco as mj
    import mujoco.viewer

    sim, frames = replay.game.sim, replay.frames
    space = Event()

    def key(code):
        if code == 32:
            space.set()

    with mujoco.viewer.launch_passive(
        sim.m, sim.d, key_callback=key, show_left_ui=False, show_right_ui=False
    ) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = [0.1, 0, 0.15]
            viewer.cam.distance = 1.6
            viewer.cam.azimuth = 35
            viewer.cam.elevation = -20
        i, paused, due = 0, False, time.perf_counter()
        while viewer.is_running():
            finished = i == len(frames) - 1
            if space.is_set():
                space.clear()
                if finished:
                    i, finished = 0, False
                else:
                    paused = not paused
            with viewer.lock():
                # Poses only, so dragging with the mouse cannot change the attempt.
                sim.d.qpos[:] = frames[i]
                mj.mj_forward(sim.m, sim.d)
            hint = "replay" if finished else "resume" if paused else "pause"
            elapsed = replay.result.end if finished else (i + 1) * DT
            text = f"{replay.title}\n{elapsed:.1f} s    |    Space to {hint}"
            viewer.set_texts((None, None, text, ""))
            viewer.sync()
            if not (paused or finished):
                i += 1
            due = max(due + DT, time.perf_counter() - DT)
            time.sleep(max(0.0, due - time.perf_counter()))


def main():
    def positive(text):
        value = float(text)
        if not (math.isfinite(value) and value > 0):
            raise argparse.ArgumentTypeError("use a positive number")
        return value

    default = Setup()
    parser = argparse.ArgumentParser(description=__doc__)
    ball = parser.add_argument_group("measurements of the real ball, floor and goal")
    ball.add_argument("--ball-cm", type=positive, default=100 * default.ball_diameter, help="Ball diameter")
    ball.add_argument("--ball-g", type=positive, default=1000 * default.ball_mass, help="Ball weight")
    ball.add_argument("--slowdown", type=positive, default=default.slowdown, help="Rolling slowdown in m/s2")
    ball.add_argument("--goal-width-cm", type=positive, default=100 * default.goal_width, help="Inside the posts")
    ball.add_argument("--goal-height-cm", type=positive, default=100 * default.goal_height, help="Under the bar")
    ball.add_argument("--post-cm", type=positive, default=100 * default.post, help="Post and crossbar thickness")
    parser.add_argument("--replay", nargs=2, metavar=("FOLDER", "NUMBER"),
                        help="Show one recorded attempt in the viewer")  # fmt: skip
    args = parser.parse_args()
    if args.replay:
        replay = rerun(*args.replay)
        say(replay.title)
        show(replay)
        return
    setup = Setup(
        ball_diameter=args.ball_cm / 100,
        ball_mass=args.ball_g / 1000,
        goal_width=args.goal_width_cm / 100,
        goal_height=args.goal_height_cm / 100,
        post=args.post_cm / 100,
        slowdown=args.slowdown,
    )
    game = Game(setup)
    walking = {speed: game.walking_speed(speed) for speed in SPEEDS}
    for speed, measured in walking.items():
        say(f"At a request of {speed:.2f} m/s he walks {100 * measured:.1f} cm/s")
    folder = new_run(ROOT / "runs", setup)
    text = full_test(Runner(game, walking, folder))
    (folder / "map.txt").write_text(text + "\n")
    say(f"\n{text}\n\nRun folder {folder}")


if __name__ == "__main__":
    main()
