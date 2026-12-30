# Working on Barnaby

- Start with [the project map](README.md) and [runtime notes](BarnabyRuntime/README.md). Keep the Windows checkout and the Pi deployment distinct.
- Inspect scripts, imports and constructors before using hardware. Default to offline work. Get explicit permission before enabling torque, moving joints, writing registers, calibrating, deploying or running a policy on the robot.
- For motion previews use a visible MuJoCo window. Run `./tools/check.ps1` for offline tests. Add `-Replay` when local drive recordings are available.
- Preserve the operator's release controls. Low voltage and voltage-only flags are diagnostic. Discuss changes to stop or release behaviour before implementing them.
- Keep personal recordings, calibration and hardware identifiers local. Work in the parent project's code. Treat the two upstream submodules as pinned references.
