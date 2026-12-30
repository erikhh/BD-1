"""One 50 Hz policy tick. No Pi dependencies or device access."""

import hashlib
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
MODEL = "BEST_WALK_ONNX_2.onnx"
SHA = "3c606f9381a1710cc8fecdb7442787dcbfce3ee9bc02a6f1224774ab2b3a1067"
DT = 0.020
LEG = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle")
NAMES = (
    *("left_" + j for j in LEG),
    "neck_pitch",
    "head_pitch",
    "head_yaw",
    "head_roll",
    *("right_" + j for j in LEG),
)
IDS = (20, 21, 22, 23, 24, 30, 31, 32, 33, 10, 11, 12, 13, 14)
HOME = np.array(
    [0.002, 0.053, -0.63, 1.368, -0.784, 0, 0, 0, 0, -0.003, -0.065, 0.635, 1.379, -0.796]
)
# Hinge limits from open_duck_mini_v2.xml, in policy order.
LOW = np.radians([-30, -25, -70, -90, -90, -20, -45, -160, -30, -30, -25, -30, -90, -90])
HIGH = np.radians([30, 25, 30, 90, 90, 65, 45, 160, 30, 30, 25, 70, 90, 90])


def say(*args, file=None):
    # A closed SSH stream must not interrupt control, a recovery, an operator
    # release or the saving of a log.
    try:
        print(*args, file=file, flush=True)
    except (OSError, ValueError):
        pass


def load_net(path=None):
    import onnxruntime as ort

    if path is None:
        path = ROOT.parent / "simulation" / MODEL
        if not path.exists():
            path = Path.home() / "Open_Duck_Mini_Runtime" / "scripts" / MODEL
    blob = Path(path).read_bytes()
    if hashlib.sha256(blob).hexdigest() != SHA:
        raise ValueError(f"Unexpected walking policy at {path}")
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = opts.inter_op_num_threads = 1
    net = ort.InferenceSession(blob, opts, providers=["CPUExecutionProvider"])
    (x,) = net.get_inputs()
    (y,) = net.get_outputs()
    if x.name != "obs" or x.shape != [1, 101] or y.shape != [1, 14]:
        raise ValueError("Unexpected ONNX interface")
    for _ in range(10):
        infer(net, np.zeros(101))
    return net


def infer(net, obs):
    if obs.shape != (101,) or not np.isfinite(obs).all():
        raise ValueError("Invalid policy observation")
    action = net.run(None, {"obs": obs[None, :].astype(np.float32)})[0][0]
    if action.shape != (14,) or not np.isfinite(action).all() or np.max(np.abs(action)) > 1:
        raise ValueError("Invalid policy action")
    return action


def limit(target, previous, rate):
    delta = rate * DT
    return np.clip(np.clip(target, LOW, HIGH), previous - delta, previous + delta)


class Policy:
    def __init__(self, net):
        self.net = net
        self.history = np.zeros((3, 14))
        self.target = HOME.copy()
        self.tick = 0

    def step(self, gyro, accel, command, q, velocity, feet):
        # Like the MuJoCo experiment, use a 27-sample gait clock.
        self.tick += 1
        angle = math.tau * (self.tick % 27) / 27
        obs = np.concatenate(
            (
                gyro,
                accel,
                command,
                q - HOME,
                velocity * 0.05,
                self.history.ravel(),
                self.target,
                feet,
                [math.cos(angle), math.sin(angle)],
            )
        )
        action = infer(self.net, obs)
        self.history[1:] = self.history[:-1].copy()
        self.history[0] = action
        self.target = limit(HOME + 0.25 * action, self.target, 5.24)
        return obs, action, self.target
