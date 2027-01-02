# BarnabyRuntime

A standalone 50 Hz controller for BD-1. The original ONNX network supplies the gait. This code handles the sensors, command mapping, timing, joint targets and diagnostics. It leaves TNKR's files, service, calibration and policy unchanged. No background service starts it.

Before deploying this checkout, put the Waveshare USB serial number in `adapter.local` next to devices.py. Offline commands do not need it.

## Try it on Windows

From the BarnabyRuntime directory, use the existing simulation environment.

```powershell
$py = "..\simulation\.venv\Scripts\python.exe"
& $py -B walk.py
& $py -B simulate.py
& $py -B simulate.py --first-steps
& $py -B simulate.py --first-steps --five-seconds
& $py -B -m unittest -v
```

The first command checks the pinned model on synthetic inputs. The second runs ten seconds in MuJoCo with a forward command during seconds 2–8. The third previews the one-tap walking trial starting on the floor, with simulated A at two seconds and a 35% actuator force approximation. The last uses fake motor I/O including an intentional disconnect. No Pi connection is made by these commands.

On the laptop, show the MuJoCo viewer at real-time speed by default for motion previews. Press Space to pause or resume and Space after completion to replay. Close the window to end the program. Reserve `--headless` for explicitly unattended runs.

## Penalties in simulation

`penalties.py` tests whether Barnaby can score with his present walk. He walks at a still foam ball, 50 cm in front of a goal, from nine sideways positions with ten attempts each. If fewer than seven positions score at least 8 of 10, it tries other speeds and turned starts at the positions that failed. It uses no hardware.

From the project root, run the full test. It opens no window and takes several minutes.

```powershell
$py = ".\simulation\.venv\Scripts\python.exe"
& $py .\BarnabyRuntime\penalties.py
```

It prints a map with the goals, misses, speed and heading for each ball position, then the verdict. The last lines show whether the verdict would change on a floor where the ball rolls further or less far. Every run gets its own folder in `BarnabyRuntime/runs/` with the settings, the map and `attempts.csv`, which has one row per attempt.

Watch any attempt at normal speed with its run folder and the number from `attempts.csv`. Space pauses, and replays after the end.

```powershell
& $py .\BarnabyRuntime\penalties.py --replay .\BarnabyRuntime\runs\<run folder> 17
```

### Use your own ball, floor and goal

```powershell
& $py .\BarnabyRuntime\penalties.py --ball-cm 12 --ball-g 50 --slowdown 0.2 --goal-width-cm 60 --goal-height-cm 50 --post-cm 2.5
```

These are the defaults, so give only the values you measured. The goal width and height are the opening inside the frame.

To measure the rolling slowdown, let the ball roll down a low ramp onto the floor. Measure the height it drops on the ramp and the distance it rolls from the foot of the ramp until it stops, both in metres. The slowdown is about 7 × height ÷ distance. A 5 cm drop and a 1.75 m roll give 0.2 m/s². This assumes that the ball rolls down the ramp without slipping. A gentle ramp helps, because the ball loses speed if it bumps onto the floor.

A pass in simulation does not approve a trial with the real robot. The foam's grip and squash are estimates, and the simulated goal does not move when he hits it.

## Read the code in this order

1. **policy.py** owns the policy state. Read `Policy.step` first. Every 20 ms it builds one observation, runs ONNX and turns the 14 outputs into absolute targets in radians. A network output of +0.4 adds 0.1 radian to that joint's starting angle. The target is limited to the model's joint range and at most 5.24 rad/s between updates.
2. **feedback.py** maps IDs 20–24, 30–33 and 10–14 to left leg, head/neck and right leg. Raw encoder angles become joint angles using `sign * (raw - offset)` from `~/duck_config.json`. Both directions are tested. Each scan reads registers 40–65. Invalid checksums and incomplete replies invalidate the scan. Voltage-only flags are recorded.
3. **devices.py** owns the Waveshare by serial number, software I²C bus 1 at 0x28, GPIO22/27 active-low switches and SDL Xbox controller. The raw IMU axes become [-Y, X, Z]. The BNO055 must start in CONFIG. Only its mode changes to NDOF, with CONFIG restored and checked on exit. No stored IMU calibration is written. MuJoCo's simulated X acceleration correction stays in simulate.py.
4. **control.py** decides whether targets can leave the policy. Shadow has no motor driver. Stand has no path to walking. Walk requires a separate button press after the crouch. No automatic reconnect or restart.
5. **walk.py** waits for fresh IMU and all 14 servo readings every tick. A single worker overlaps I²C with serial I/O. ONNX uses one thread. Sampling never reuses a previous frame after failure. The code buffers the log in RAM and saves it after leaving the device contexts.
6. **motors.py** is imported only for armed sessions or offline tests. It uses [Feetech SYNC WRITE](https://ftservo.github.io/ftservo-wiki/reference/protocol/ft-scs/) restricted to [torque enable and goal position](https://docs.rs/rustypot/latest/src/rustypot/servo/feetech/sts3215.rs.html) on the 14 IDs. It sends no gain, offset, speed, torque-limit or EEPROM writes. The target rate limit is a software slew limit. It does not impose a current limit.

### The 101 inputs

| Python slice | Meaning |
| --- | --- |
| 0:6 | Gyro in rad/s, then acceleration in m/s² |
| 6:13 | Forward, lateral, yaw and four unused head commands |
| 13:27 | Measured joint angles minus home |
| 27:41 | Joint velocities times 0.05 |
| 41:83 | Three previous raw actions, newest first |
| 83:97 | Previous limited targets in radians |
| 97:99 | Left and right contacts |
| 99:101 | Cosine and sine of the 27-tick gait phase |

The gait clock starts at tick 1 like the existing simulation. TNKR starts with two zeros and its target rate limiter is commented out. The model SHA-256 must match the one used in simulation. Left stick gives up to 0.15 m/s forward and 0.20 m/s lateral, right X up to 1 rad/s yaw, with a 10% dead zone.

## Sensor-only check on BD-1

Keep Studio idle and the Xbox controller connected. This version checks Studio health on localhost at startup and uses the existing runtime environment. It takes exclusive serial access. Avoid starting other diagnostics during a run.

```bash
cd ~/BarnabyRuntime
P=~/Open_Duck_Mini_Runtime/.venv/bin/python
"$P" -B walk.py shadow --seconds 15
```

No servo writes. B ends the run. The software prints measured angles and reports timing, rail readings and foot states.

All modes share `feedback.py`. Low servo voltage is telemetry only. A low number alone never triggers an extra read, blocks startup, interrupts motion or releases torque, even across several joints or successive frames. Keep the original reading in the log. The 6.8 V comparison in `walk.py` is a post-run warning only. A voltage-only flag in the reply or register 65 is also advisory. Other error bits invalidate the reading. No firmware alarm settings were changed.

Temperatures below 1°C or at least 60°C and voltage above 8.5 V get a second reading. The 2 ms recheck confirms each suspect field separately. Both a confirmed fault and a changed torque flag or goal stop the run.

Reproduce the ONNX calculation on a saved shadow log without hardware.

```bash
"$P" -B walk.py --replay "$(ls -t runs/*shadow.npz | head -1)"
```

The file contains timestamps, commands, buttons, gyro, acceleration, up-Z, feet, joint angles, velocities, torque, raw goals, voltage, temperature, target angles and timing. Use `policy_frames` to align observations and actions with the other arrays. When a complete servo frame triggers an exception its fields are saved separately with the prefix `last_`. An incomplete bus transaction has no valid frame. Check the stop reason. Power loss or a killed process can lose the log.

## Powered modes are experimental

### One-tap walking trial

Use the cradle for the approach in `first_steps.py --arm --from-stand`. The two LB control schemes below are different.

| Cue | Action |
| --- | --- |
| Two beeps | Tap LB once to capture the resting pose and approach the crouch. |
| One beep | Lower Barnaby onto a level surface. |
| Low tone | Both foot switches are closed. Tap A once when ready. An earlier press is discarded. |
| One beep after the gait | The controller has returned to the standing target. Support his weight before pressing B or LB to release. |

The initial LB window lasts 60 seconds with torque off. After placement there is no A deadline and no timed release. End the session deliberately. A standing target holds the joints powered without actively balancing. The release buttons work throughout motion.

This trial uses the temporary 350/1000 RAM torque setting. The existing stand routine captures measured encoder ticks, including joints resting outside the model range. A joint beyond its commanded range can hold or move inward. The head leads, then both legs lift from the cradle. A foot previously caught on the stand, so during approach a new contact, failure to unload an initially pressed foot after 1.05 seconds of leg motion or an error above 0.14 rad still ends the approach. These checks end at placement.

At 50 Hz the trial runs 27 ticks with zero requested velocity, 81 ticks requesting 0.12 m/s forward and 27 with zero requested velocity. Even a zero request can move the robot. The first 20 targets blend into policy control, then the end of the sequence slews back to HOME. Only one sequence runs. Every policy frame is saved to runs on exit. The placement summary covers the last 6,000 samples.

Append `--five-seconds` to `first_steps.py --arm --from-stand` for 250 forward ticks instead of 81. Including the two 27-tick transitions, the policy runs for 304 ticks (nominally 6.08 seconds). The simulator uses a front view for this option. Controls, speed, torque setting and manual release stay the same.

For the torque comparison only, append `--limit-500` after `--five-seconds` in the preview or the armed trial. The trial uses 500/1000 from the initial lift through the final hold. Default trials remain at 350/1000. New logs include `torque_limit`. The preview scales actuator force as an approximation.

For the TNKR actuator comparison append `--tnkr` after `--five-seconds` instead of `--limit-500`. It expects locked servos with limits of 1000, P 32 and D/I 0. After LB, it checks low gain (P 2), waits one second, preloads the current pose and sends the standing target directly. The previous cradle ramp is skipped. After one second with feet clear it sets P 30 on legs and 8 on neck/head, then signals placement after half a second. Only P is changed with the EEPROM lock kept on. On release it verifies torque off before restoring P 32. The original torque limits are left untouched. Controller cues and the five-second gait are unchanged. The front-view preview starts from standing with the stock model force range. It does not model the physical gain switch or the stand.

Append `--heading` after `--five-seconds --tnkr` for the gyro comparison. The reference is the start of forward motion. Each forward interval contributes gyro Z times 0.020 s to the estimated angle, in radians. A low-pass filter moves 20% toward that angle each tick. The turn request is minus twice the filtered angle, bounded to ±0.5 rad/s. Steering ends at the first zero-speed request. The estimate assumes roughly upright motion and a 50 Hz loop. It can drift. The log stores `heading_gain`, gyro Z in `obs[:,2]` and requested turn in `obs[:,8]`. Run `heading_demo.py` in the simulation environment for the visible comparison.

### One-tap Xbox driving

On BD-1 use `~/Open_Duck_Mini_Runtime/.venv/bin/python -B -u first_steps.py --arm --from-stand --drive` from `~/BarnabyRuntime`. This uses TNKR gains and the same one-tap LB stand sequence. Centre the sticks and wait for the low tone with both feet down. Tap A once to drive. The policy starts with 0.54 seconds at zero requested speed. Left stick moves, right stick X turns. During translation, centring the right stick sets a new heading to hold. Centring both requests zero speed while the policy stays active.

Tap A again for a zero-speed cycle followed by a return to the standing pose. Wait for the low tone to restart with A. There is no walking timer. Support the torso before pressing B or LB to release. The drive log saves the last 6,000 policy samples, including sticks before correction and commands in `obs[:,6:13]`.

### Other modes

* The separate static weight test in `supported_stand.py --arm --weight-test --tap` uses its temporary 150/1000 limit. The three beeps mark five seconds left in the 20-second recording window. The motors stay powered until manual release. Adding `--from-stand` selects the cradle approach.
* The separate Xbox modes in `walk.py` require `--arm`. Start supported with sticks centred. Hold LB to capture and approach the crouch. These modes use the existing motor settings, without the trial's temporary limit or cradle lift. Release LB or press B to stop. Stand stays in hold. Walk accepts a fresh A press with centred sticks and both feet down. Subsequent A presses toggle pause and resume. Pause holds the last targets, which may be mid-stride. It does not execute a recovery step. Powered sessions have a timer only if you explicitly supply `--seconds`. Shadow still defaults to 15 seconds. The rolling log retains 6,000 frames.

### What changes motion

* After placement, tilt, tracking error, low voltage and missed periods are diagnostics. They do not switch torque off. A late cycle does not trigger a burst of catch-up commands.
* A servo timeout or corrupt packet discards the partial scan. An I²C read error or invalid quaternion discards that IMU sample. Each gets up to three attempts with a 20 ms pause between attempts, following TNKR's serial retry count. No new target or policy tick is issued during retries. There is no automatic reconnect. A failed write is never replayed as a new movement.
* A valid packet with only bit 0 set in the response or register 65 still supplies normal feedback. In policy logs, `voltage_flags` is aligned with `volts`. Values 0, 1, 2 and 3 mean clear, packet flag, register flag and both sources respectively. The flag alone does not distinguish high from low voltage.

### When control ends

* **Only the operator requests torque-off.** In one-tap modes press B or tap LB again. In hold-to-run modes press B or let go of LB. Support Barnaby first. The runtime verifies all 14 flags after a release. Timers, signals and exception cleanup never request torque-off.
* If the 14 flags cannot be verified, the runtime prints TORQUE UNKNOWN and waits without sending anything. Keep supporting Barnaby. Only a new request repeats the torque-off and the check: press B again, tap LB again in one-tap modes, or press and let go of LB in hold-to-run modes. A button that is still held does not count. If the controller is gone, the program exits and the power switch is the only control left.
* During walking, loss of the Xbox, IMU, foot input, policy or a handled process signal ends the gait. The controller tries to return directly from the last transmitted walking target to HOME at up to 1 rad/s per joint. This skips the normal A button's extra gait cycle. Each increment needs a fresh verified servo scan. The last scan checks the standing goals. This does not measure balance or guarantee that the feet landed.
* A partial motor write, failed servo scan, other alarm bits (including mixed alarms), confirmed voltage above 8.5 V, invalid temperature on recheck, or inconsistent goals or torque stop further position writes. There is also no automatic movement from a failed lift. The servos may remain powered at their last goals, even mid-step.
* After a fault the runtime accepts only manual release if the controller remains available. It never resumes walking. If the controller is gone, the program exits after the recovery attempt. Support the torso and switch off the pack if the controller or servo link is unavailable. Temporary gains or limits are restored only with verified torque off. Check them before the next start after an interrupted session.
* The one-tap log includes `recovery` and `release_verified` after motor output. `failure` describes a fault or handled signal. A closed SSH session only drops the status messages. The return to standing, the release and the log continue. A hard process kill or loss of Pi power can prevent both recovery and logging. Servo firmware and TNKR Studio act independently of this runtime.

### Changing the control rules

Record the observed failure and a reproducing test before adding an automatic intervention. Explain why the proposed response improves the outcome for a standing biped. Start with a diagnostic when the evidence is inconclusive. The 6.6 V event after the first command is covered by `test_voltage_dip_after_first_policy_target_keeps_support`. A firmware alarm is independent of the reported voltage.
