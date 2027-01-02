# Barnaby

Barnaby is a TNKR-built [Open Duck Mini v2](https://github.com/apirrone/Open_Duck_Mini) biped. This project runs a pretrained walking policy at 50 Hz, adds Xbox control and heading correction, and uses the same policy for MuJoCo experiments and replay of real walks.

## Try it without the robot

From the project root on Windows, with the simulation environment already installed:

```powershell
.\tools\check.ps1
.\simulation\.venv\Scripts\python.exe .\BarnabyRuntime\simulate.py --first-steps --five-seconds --tnkr
```

The checks use fake hardware, synthetic policy inputs and five scene definitions. Add `-Physics` for the penalty tests that step the simulator. The second command opens the viewer for a five-second forward command. Space pauses or replays. Close the window to finish.

### Fresh checkout

Use Git and [uv](https://docs.astral.sh/uv/). The requirements capture the Windows Python 3.11 environments. For the walking experiments, start with these commands, then run the checks above.

```powershell
git submodule update --init
.\tools\fetch_policy.ps1
uv venv --python 3.11 .\simulation\.venv
$py = ".\simulation\.venv\Scripts\python.exe"
uv pip install --python $py --index-url https://download.pytorch.org/whl/cpu --no-deps "torch==2.16.0+cpu"
uv pip install --python $py -r .\simulation\requirements.txt
```

The fetcher checks the [original ONNX file](https://github.com/apirrone/Open_Duck_Mini/blob/b23317a485b3cec7d8417f352478778b3475173c/BEST_WALK_ONNX_2.onnx) against the runtime's SHA-256 pin. It leaves existing files intact. For the learning exercises, use a separate environment with [BarnabyLab requirements](BarnabyLab/requirements.txt). The two environments use different MuJoCo versions.

## Project map

| Location | Purpose |
| --- | --- |
| [BarnabyRuntime](BarnabyRuntime/README.md) | Controller, hardware interfaces, policy, visible previews, tests and drive instructions |
| [simulation](simulation/) | MuJoCo scenes and experimental PPO training of four corrections to the frozen gait |
| [BarnabyLab](BarnabyLab/) | Learning exercises from pendulums to policy inspection |
| [tools](tools/) | Offline checks, gait analysis, standalone Raspberry Pi and Windows diagnostics |
| [Open Duck Playground](https://github.com/apirrone/Open_Duck_Playground) | Pinned simulation assets in `simulation/Open_Duck_Playground` |
| [Open Duck Mini Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime) | Pinned upstream reference in `Open_Duck_Mini_Runtime`. The Pi uses a separate [TNKR checkout](https://github.com/tnkrai/Open_Duck_Mini_Runtime/commit/9c69548d40469582420c0de27b5afe3a1de34327). |

Use `tools/windows` for the maintained copies of the early diagnostic scripts. The original local copies under the upstream checkout are untracked. Changes there do not enter this project's history.

## Working with real hardware

Simulation and replay need no hardware configuration. For live servo access, place the exact case-sensitive Waveshare USB serial in a one-line ASCII file named `adapter.local` alongside the code being used (`BarnabyRuntime`, `tools/pi` or `tools/windows`). Keep the Pi's own calibration in `~/duck_config.json`. The Windows zeroing tools read the encoder positions measured on this robot from `tools/windows/zero.local`, a JSON object. `ankle_zero.py` needs `right_ankle_start`, a `[low, high]` pair of ticks. `joint_zero.py --all-zero` needs `left_ankle_goal` in ticks. Deployment is manual. Check the adapter file before updating the runtime on the Pi.

Read the [operating notes](BarnabyRuntime/README.md) first. Powered modes and the Windows zeroing tools can move an assembled robot. Some Pi benchmarks change IMU mode. Never assume a script is read-only based on its name.

Keep recordings in `BarnabyRuntime/runs/`. With local drive logs, `.\tools\check.ps1 -Replay` compares the saved policy outputs to a fresh calculation. This checks software reproducibility. It cannot establish physical speed, balance or battery life.

## Walking experiments

Keep CPU MuJoCo as the reference for now. It already loads the upstream joint geometry and can compare flat ground, backlash, rough terrain and raised strips. Start by measuring signed distance travelled under equal forward and reverse commands, heading drift and falls. Compare one change at a time against the frozen policy. Check foot motion on video for real-world trials. If training throughput becomes the bottleneck, benchmark [MuJoCo Warp](https://github.com/google-deepmind/mujoco_warp) against the same cases before changing the simulator.

The [penalty test](BarnabyRuntime/README.md#penalties-in-simulation) checks whether the frozen gait can push a foam ball into a goal.

The upstream projects and policy retain their respective terms. Raw runs, camera captures, personal settings, third-party fabrication files, model weights and environments stay local.
