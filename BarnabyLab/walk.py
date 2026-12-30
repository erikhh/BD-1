import sys
import time
from pathlib import Path
import mujoco.viewer

sys.path.insert(0, str(Path("../simulation").resolve()))

from duck import Duck

barnaby = Duck("flat")

# Request a forward velocity of 0.12 m/s
# barnaby.cmd[0] = 0.12

with mujoco.viewer.launch_passive(barnaby.m, barnaby.d) as viewer:
    while viewer.is_running():
        start = time.perf_counter()

        t = barnaby.d.time

        barnaby.cmd[0] = 0.12
        barnaby.cmd[2] = 0.5

        barnaby.step()
        viewer.sync()

        if barnaby.fallen:
            print("Oops, Barnaby fell over!")
            break

        elapsed = time.perf_counter() - start
        time.sleep(max(0, 0.02 - elapsed))