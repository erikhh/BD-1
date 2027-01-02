"""Compile scene assets and check the policy interface without running a simulation."""
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "simulation"), str(ROOT / "BarnabyRuntime")]

from duck import SCENES, XML, model_for
from football import Setup, football_model
from policy import HIGH, HOME, LOW, NAMES


def main():
    if not XML.is_dir():
        raise SystemExit("Missing XML assets. Run git submodule update --init simulation/Open_Duck_Playground")
    for scene in (*SCENES, "football"):
        model = football_model(Setup()) if scene == "football" else model_for(scene)
        ids = model.actuator_trnid[:, 0]
        names = tuple(model.joint(i).name for i in ids)
        if names != NAMES:
            raise SystemExit(f"{scene} actuator order differs from BarnabyRuntime: {names}")
        pose = model.keyframe("home").ctrl
        if not np.allclose(pose, HOME):
            raise SystemExit(f"{scene} home targets differ from BarnabyRuntime: {pose}")
        if not np.allclose(model.jnt_range[ids], np.stack([LOW, HIGH], axis=1)):
            raise SystemExit(f"{scene} joint limits differ from BarnabyRuntime")
        print(f"{scene}: compiled, {model.nu} actuators in policy order, home pose OK")


if __name__ == "__main__":
    main()
