"""Scripted penalties: can Barnaby's present walk score? Simulation only."""

import contextlib
import io
import math
import sys
from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np
from first_steps import FirstSteps
from penalty_rules import AT_REST, Referee, outcome
from policy import DT, ROOT, load_net

sys.path.insert(0, str(ROOT.parent / "simulation"))
from football import Football, Setup

START_GAP = 0.20  # Between the front of his soles and the ball, in metres.
STAND_TICKS = 100  # Two seconds on both feet before A, as in simulate.py.
CELEBRATE = 2.0  # Seconds he must stay up after his normal stop.
# Sole geometry from the home pose, in metres.
TOE = 0.035  # Front of the soles, ahead of the base.
SOLE_LENGTH, SOLE_WIDTH = 0.103, 0.041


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


class Game:
    """Play attempts one after another in one simulator."""

    def __init__(self, setup=Setup()):
        self.setup = setup
        self.sim = Football(setup)
        self.net = load_net()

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

    def step(self, forward, a):
        """One 20 ms policy tick. The ball is checked after each physics step."""
        sim = self.sim
        m, d = sim.m, sim.d
        for _ in range(10):
            sim.roll()
            pairs = d.contact.geom
            other = pairs[(pairs == sim.ball).any(1)].ravel()
            bodies = m.geom_bodyid[other]
            touched = (m.body_rootid[bodies] == sim.base).any()
            self.referee.see(d.time, d.xpos[sim.ball_body], touched, (bodies == sim.goal_body).any())
            if touched and self.offset is None:
                self.offset = float(self.ball_from_him()[1])
        self.tick += 1
        if not np.isfinite(d.qpos).all() or abs(d.time - self.tick * DT) > 1e-5:
            raise FloatingPointError("Unexpected simulation reset")
        pairs = m.geom_bodyid[d.contact.geom]
        on_floor = (pairs == sim.floor).any(1)
        feet = [bool(((pairs == foot).any(1) & on_floor).any()) for foot in sim.feet]
        # The existing simulation compensates for its IMU mount.
        imu = d.sensor("gyro").data, d.sensor("accelerometer").data + [1.3, 0, 0], d.xmat[sim.base, 8]
        frame = SimpleNamespace(q=d.qpos[sim.qindex], velocity=d.qvel[sim.vindex], volts=None)
        command = np.zeros(7)
        command[0] = forward
        with contextlib.redirect_stdout(io.StringIO()):
            target = self.trial.step(d.time, frame, imu, feet, a, command=command)
        if target is not None:
            d.ctrl[:] = target

    def fallen(self):
        """The rule in simulate.py."""
        d = self.sim.d
        tilt = math.degrees(math.acos(np.clip(d.xmat[self.sim.base, 8], -1, 1)))
        return tilt > 55 or d.qpos[2] < 0.075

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
        pressed = stopped = standing_since = None
        while True:
            time = self.sim.d.time
            scored = self.referee.crossed == "in"
            walking = self.trial.phase == "policy"
            a = False
            if scored:
                # A second press starts the normal stop.
                if walking and stopped is None:
                    a, stopped = True, time
            elif pressed is None and self.tick == STAND_TICKS:
                a, pressed = True, time
            # Drive mode ignores A unless the sticks are centred.
            forward = self.attempt.speed if pressed is not None and not (a or scored) else 0
            self.step(forward, a)
            if frames is not None:
                frames.append(self.sim.d.qpos.copy())
            time = self.sim.d.time
            if self.fallen():
                break
            if pressed is not None and a and self.trial.phase != "policy" and not scored:
                raise RuntimeError("He did not start walking")
            if self.referee.crossed == "in":
                if self.trial.phase == "waiting":
                    standing_since = standing_since or time
                    if time - standing_since >= CELEBRATE:
                        break
            elif self.referee.crossed == "out" or self.ball_behind():
                break
            elif pressed is not None and time - pressed >= self.attempt.limit:
                break
        return Result(
            outcome=outcome(
                self.referee,
                fallen=self.fallen(),
                under=self.ball_under(),
                time=time,
                ball_speed=self.ball_speed(),
            ),
            offset=self.offset,
            touched=self.referee.first_touch,
            crossed=self.referee.crossed_at,
            end=time,
        )

    def play(self, attempt, frames=None):
        self.start(attempt)
        return self.finish(frames)
