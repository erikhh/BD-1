"""Hold LB to power, A to toggle the walking policy, B or LB release to stop."""

import math

import numpy as np
from policy import HOME, Policy, limit


class Stop(Exception):
    """Normal operator stop."""


class Session:
    def __init__(self, mode, net, driver=None):
        if mode not in ("shadow", "stand", "walk") or (mode == "shadow") != (driver is None):
            raise ValueError("Incorrect output for mode")
        self.mode = mode
        self.driver = driver
        self.policy = Policy(net)
        self.state = "shadow" if driver is None else "neutral"
        self.target = HOME.copy()
        self.prev_a = True

    def step(self, frame, imu, feet, pad, fresh):
        cmd, lb, a, b = pad
        gyro, accel, upright = imu
        if b:
            if self.driver is not None:
                self.driver.release()
            raise Stop("B pressed")
        if self.driver is None:
            frame.verify(False)
            return self.policy.step(gyro, accel, cmd, frame.q, frame.velocity, feet)

        out = self.driver
        if self.state not in ("neutral", "wait") and not lb:
            out.release()
            raise Stop("LB released")
        # A goal write energised Barnaby's actual servos during preload.
        auto_enabled = self.state == "preload" and frame.torque.any()
        with out.checking_bus():
            frame.verify(out.enabled or auto_enabled, out.goals)
        neutral = not np.any(cmd)
        if self.state in ("neutral", "wait", "preload"):
            if not np.isfinite(frame.q).all():
                raise RuntimeError("Invalid measured angles")
            steady = (
                neutral
                and not a
                and upright > 0.94
                and 8 < math.hypot(*accel) < 11.5
                and math.hypot(*gyro) < 0.35
                and max(abs(frame.velocity)) < 0.3
            )
            if self.state == "neutral":
                if steady and not lb:
                    self.state = "wait"
                return None
            if not steady:
                if self.state == "wait":
                    self.state = "neutral"
                    return None
                raise RuntimeError("Hold upright and still with sticks centred and A released")
            if self.state == "wait":
                if lb:
                    self.target = frame.q.copy()
                    fresh()
                    out.preload(frame)
                    self.state = "preload"
                return None
            fresh()
            if auto_enabled:
                if max(abs(frame.ticks - out.goals)) > 10:
                    raise RuntimeError("Joints moved during preload")
                out.enabled = True
            else:
                out.enable(frame)
            self.state = "ramp"
            return None

        if self.state == "ramp":
            self.target = limit(HOME, self.target, 0.55)
            if np.array_equal(self.target, HOME):
                self.state = "hold"
                self.prev_a = True
        else:
            if self.mode == "walk" and a and not self.prev_a:
                if self.state == "walking":
                    self.state = "paused"
                elif self.state == "paused" or (neutral and all(feet)):
                    self.state = "walking"
                else:
                    print("Still holding. Centre sticks and place both feet before A.", flush=True)
            self.prev_a = a
            if self.state in ("hold", "paused"):
                return None  # Keep the last latched goals. Continue checking feedback and LB.

        result = None
        if self.state == "walking":
            result = self.policy.step(gyro, accel, cmd, frame.q, frame.velocity, feet)
            self.target = result[2]
        fresh()
        out.move(self.target, walking=self.state == "walking")
        return result
