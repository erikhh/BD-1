"""One short policy trial or one-tap Xbox driving. No hardware access on import."""
import math
import os
import sys
from collections import deque
from datetime import datetime

if __name__ == "__main__":
    os.environ["OPENBLAS_NUM_THREADS"] = "1"

import numpy as np
from policy import DT, HOME, NAMES, ROOT, Policy, limit, load_net


class HeadingPolicy(Policy):
    """Keep the original policy and change only the requested turn rate."""

    def __init__(self, net, gain, *, drive=False):
        super().__init__(net)
        self.drive = drive
        self.gain = gain
        self.heading = self.filtered = self.turn = 0.
        self.moving = False

    def step(self, gyro, accel, command, q, velocity, feet):
        correcting = command[0] > 0
        if self.drive:
            # The right stick owns yaw. Take a new heading on the next straight segment.
            correcting = bool(command[0] or command[1]) and command[2] == 0
            if not correcting:
                self.heading = self.filtered = self.turn = 0.
                self.moving = False
                return super().step(gyro, accel, command, q, velocity, feet)
        if self.moving:
            # Gyro Z approximates yaw rate while the torso is upright.
            self.heading += gyro[2] * DT
            self.filtered += .2 * (self.heading - self.filtered)
        self.moving = correcting
        self.turn = np.clip(-self.gain * self.filtered, -.5, .5) if correcting else 0.
        cmd = list(command)
        cmd[2] = self.turn
        return super().step(gyro, accel, cmd, q, velocity, feet)


class FirstSteps:
    """Run a fixed trial or repeatedly toggle between driving and static hold."""
    hold_seconds = None  # Stay powered after returning to HOME until B or LB.

    def __init__(self, net, *, five_seconds=False, limit_500=False, tnkr=False, heading=False, drive=False):
        self.drive = drive
        if drive:
            tnkr = heading = True
        self.stopping = None
        if heading and not tnkr:
            raise ValueError("Heading trial requires the TNKR five-second sequence")
        if tnkr and (not (five_seconds or drive) or limit_500):
            raise ValueError("TNKR requires five seconds and the original torque limit")
        self.tnkr = tnkr
        if limit_500 and not five_seconds:
            raise ValueError("The 500 comparison requires the five-second trial")
        self.torque_limit = 1000 if tnkr else (500 if limit_500 else 350)
        self.forward_end = 27 + (250 if five_seconds else 81)
        self.total_ticks = self.forward_end + 27
        self.heading_gain = 2.0 if heading else 0.0
        self.policy = HeadingPolicy(net, self.heading_gain, drive=drive) if heading else Policy(net)
        self.phase = "waiting"
        self.previous_a = True
        self.target = HOME.copy()
        self.rows = deque(maxlen=6000) if drive else []
        self.commands = deque(maxlen=6000)
        self.ready = False
        self.last_reason = None
        self.cue = None
        self.fault = {}

    def step(self, t, frame, imu, feet, a, *, command=None):
        gyro, accel, up = imu
        pressed = a and not self.previous_a
        self.previous_a = a
        if self.phase == "waiting":
            reason = None if all(feet) else "foot contact"
            if self.drive and np.any(command):
                reason = "centre both sticks"
            if reason:
                if reason != self.last_reason or pressed:
                    print("A ignored" if pressed else "Waiting", reason, f"{t:.2f}s", feet, flush=True)
                self.ready = False
                self.last_reason = reason
                return None
            if not self.ready and not a:
                self.ready = True
                self.last_reason = None
                print(f"Ready for A at {t:.2f}s", flush=True)
                if self.cue:
                    self.cue("ready")
            if not pressed or not self.ready:
                if pressed:
                    print(f"A before ready cue at {t:.2f}s. Release and retry.", flush=True)
                return None
            if self.drive:
                self.policy = HeadingPolicy(self.policy.net, self.heading_gain, drive=True)
                self.stopping = None
                pressed = False
                print("Driving. Tap A to return to standing.", flush=True)
            else:
                print(f"Starting steps at {t:.2f}s", flush=True)
            self.phase = "policy"
        if self.phase == "done":
            return None
        if self.phase == "policy":
            i = self.policy.tick
            # One gait cycle with zero velocity request on either side of the walk.
            if self.drive:
                if pressed and self.stopping is None:
                    self.stopping = i + 27
                    print("Returning to standing", flush=True)
                request = command if i >= 27 and self.stopping is None else np.zeros(7)
            else:
                speed = .12 if 27 <= i < self.forward_end else 0.
                request = [speed,0,0,0,0,0,0]
            obs, action, self.target = self.policy.step(
                gyro, accel, request, frame.q, frame.velocity, feet)
            # Blend in over 400 ms. Feed the commanded target into the next
            # observation and slew limiter, preserving the network's raw action.
            if i < 20:
                self.target = HOME + ((i + 1) / 20) * (self.target - HOME)
                self.policy.target = self.target.copy()
            self.rows.append((t, obs, action, self.target, frame.q, frame.volts, up,
                              getattr(frame, "voltage_flags", None)))
            if self.drive:
                self.commands.append(np.array(command, copy=True))
            if self.policy.tick == (self.stopping if self.drive else self.total_ticks):
                self.phase = "return"
        elif self.phase == "return":
            self.target = limit(HOME, self.target, 1.)
            if np.array_equal(self.target, HOME):
                self.phase = "settle"
                self.returned = t
        elif t - self.returned >= .30:
            self.phase = "waiting" if self.drive else "done"
            self.ready = False
            print("Standing. Support the torso and tap B or LB to release.", flush=True)
            if self.cue:
                self.cue(1)
        return self.target

    def failed_scan(self, frame, reason):
        self.fault = {"failure": str(reason)}
        self.fault.update({"last_" + k: v for k,v in vars(frame).items()})

    def save(self):
        if not self.rows and not self.fault:
            print("No policy samples")
            return
        folder = ROOT / "runs"
        folder.mkdir(exist_ok=True)
        suffix = "-drive.npz" if self.drive else "-first-steps.npz"
        path = folder / (datetime.now().strftime("%Y%m%d-%H%M%S-%f") + suffix)
        if "last_volts" in self.fault:
            print("Last scan V", self.fault["last_volts"], "C", self.fault["last_temp"])
        if not self.rows:
            with path.open("xb") as file:
                np.savez(file, joints=NAMES, phase=self.phase, torque_limit=self.torque_limit,
                         tnkr=self.tnkr, heading_gain=self.heading_gain, **self.fault)
            print("No policy samples. Log", path)
            return
        t, obs, action, target, q, volts, up, flags = map(np.asarray, zip(*self.rows))
        with path.open("xb") as file:
            np.savez(file, t=t, obs=obs, action=action, target=target, q=q,
                     volts=volts, voltage_flags=flags, up_z=up, joints=NAMES, phase=self.phase,
                     torque_limit=self.torque_limit, tnkr=self.tnkr, heading_gain=self.heading_gain,
                     **({"sticks": np.asarray(self.commands)} if self.drive else {}), **self.fault)
        if self.heading_gain and not self.drive:
            print(f"Forward gyro estimate {math.degrees(self.policy.heading):+.1f} deg, "
                  f"turn request {obs[:,8].min():+.3f} to {obs[:,8].max():+.3f} rad/s")
        i, j = np.unravel_index(volts.argmin(), volts.shape)
        print("Minimum reported during policy", volts[i,j], "V on", NAMES[j],
              f"at {t[i]:.2f}s")
        # Compare actual angles to the previous target, not this tick's new command.
        error = np.abs(q - obs[:,83:97])
        print("Policy frames", len(t), "phase", self.phase,
              "peak tilt", round(math.degrees(math.acos(np.clip(up.min(),-1,1))),1),
              "max tracking error deg", round(math.degrees(float(error.max())),1),
              "foot states", np.unique(obs[:,97:99],axis=0).tolist(),
              "max interval ms", round(1000*np.diff(t).max(initial=0.),2))
        print("Log", path)


if __name__ == "__main__":
    flags = ["--arm", "--from-stand"]
    drive = sys.argv[1:] == flags + ["--drive"]
    if not drive and sys.argv[1:] not in (flags, flags + ["--five-seconds"], flags + ["--five-seconds", "--limit-500"],
                            flags + ["--five-seconds", "--tnkr"],
                            flags + ["--five-seconds", "--tnkr", "--heading"]):
        sys.exit("Requires --arm --from-stand [--drive | --five-seconds [--limit-500 | --tnkr [--heading]]], then LB and separate A")
    from supported_stand import run
    trial = FirstSteps(load_net(), five_seconds="--five-seconds" in sys.argv,
                       limit_500="--limit-500" in sys.argv, tnkr="--tnkr" in sys.argv,
                       heading="--heading" in sys.argv, drive=drive)
    if trial.heading_gain:
        print("Gyro heading correction, gain", trial.heading_gain, "1/s, max 0.5 rad/s", flush=True)
    print("RAM limit", trial.torque_limit, "/ 1000", "TNKR gains" if trial.tnkr else "existing gains", flush=True)
    if drive:
        print("Xbox drive. A toggles drive/stand. B or LB releases.", flush=True)
    else:
        print("Forward request", trial.forward_end - 27, "ticks at 50 Hz", flush=True)
    try:
        run(weight_test=True, tap=True, from_stand=True, trial=trial)
    finally:
        trial.save()
