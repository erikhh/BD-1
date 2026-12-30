# Barnaby coding standards

[Working on Barnaby](AGENTS.md#working-on-barnaby) in `AGENTS.md` is the authority for the rules below.

## Motor control

- Only the operator requests torque-off. In one-tap modes, press B or tap LB again to release. In hold-to-run modes, press B or let go of LB. Timers, signals and exception cleanup must never request torque-off. See [When control ends](BarnabyRuntime/README.md#when-control-ends).
- Keep low voltage and voltage-only flags diagnostic. Neither alone may trigger another read, block startup, interrupt motion or release torque. Preserve the separate fault handling for other alarm bits and confirmed high voltage. See [Sensor-only check on BD-1](BarnabyRuntime/README.md#sensor-only-check-on-bd-1).

## Local data

Keep personal recordings, calibration data and hardware identifiers out of tracked files. See [Working with real hardware](README.md#working-with-real-hardware).

## Maintaining this file

Add a rule when a fixed review finding, a bug fix, a project-wide cleanup or a documented solution shows a defect that reviewers can spot in a diff and automated checks miss. Expand the existing rule when the same mistake appears in a new form. Remove a rule once an automated check covers it in full.
