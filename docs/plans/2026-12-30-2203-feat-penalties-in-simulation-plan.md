---
title: Penalties in Simulation - Plan
type: feat
date: 2026-12-30
topic: penalties-in-simulation
artifact_contract: ce-unified-plan/v1
product_contract_source: ce-brainstorm
execution: code
---

# Penalties in Simulation - Plan

## Goal Capsule

- **Objective:** Barnaby's owner knows whether Barnaby's present walk can score penalties well enough to justify trying a ball with the real robot, and why the misses happen.
- **Means:** A scripted penalty test in the existing MuJoCo simulator (KTD1, KTD3).
- **Product authority:** This plan covers penalties in simulation only. The later football steps listed under "How this work fits together" are not active scope.
- **Execution profile:** Offline simulator code on Windows. No step connects to, deploys to or moves the real robot.
- **Stop and ask the owner when:** the walk with the ball out of reach differs from today's walk (R5), or meeting a requirement would mean changing the walking policy, the pass bar or the start rule in R20.
- **Finishing:** The implementer finishes the units, runs the full test once and hands the owner the verdict, whichever way it falls. Commit or push only when the owner asks.
- **Open blockers:** None.

---

## Product Contract

**Product Contract preservation:** changed: R12, R14, R15, R16 and R17 clarified, and R19 to R22 added. The owner confirmed these in the planning scope.

### Summary

A penalty test in the simulator, in which Barnaby walks at a still foam ball from nine sideways positions and tries to put it in a goal.
If walking straight ahead is not enough, the test tries other speeds and slightly turned approaches.
The owner gets a map of goals, misses and falls, a pass or fail verdict, and a viewer replay of any attempt.

### Problem Frame

The owner wants to play football with the real Barnaby: the owner passes and Barnaby scores.
Barnaby's walking policy was not trained with a ball, and nobody has tested whether an ordinary step can push one towards a goal while he stays upright.
Passing, ball vision and trials on the real robot all depend on that answer, so work on them could be wasted without it.

The simulator cannot answer the question today.
It has no ball or goal, and only the soles of Barnaby's feet and the floor can touch anything.
A ball would roll through the upper part of his foot, his shins and his body.

### Key Decisions

- **Penalties come before the rest of football** (session-settled: user-directed — chosen over a combined penalties and Teammates plan, or adding a real touch test: the penalty result decides whether the later steps are worth planning).
- **Attempts are scripted** (session-settled: user-directed — chosen over steering him with the Xbox controller: a steered miss could be the driver's aim or the walk). Governs R6, R7, R8.
- **He must score from most positions** (session-settled: user-directed — chosen over one dependable spot, or judging by watching: a real game needs a forgiving result). The owner approved the exact numbers in the scope synthesis. Governs R10, R11.
- **Easy fixes come before a failing verdict** (session-settled: user-directed — chosen over stopping at a partial result, or moving straight to training: this shows whether the bar is reachable with the present walk). Governs R12, R14.
- **The approach may depend on the ball position** (session-settled: user-directed — chosen over one approach for all positions: in the later game Barnaby will know where the ball is). Governs R13.
- **The ball is the Idena 40226 foam ball** (session-settled: user-directed — chosen over the Mondo Soft Ball 120 and the alldoro 60305: its size is stated consistently, and it is plain foam rather than stitched). Governs R1.
- **The goal opening is 60 cm wide and 50 cm high** (session-settled: user-approved — chosen over a 60 cm high opening: he fits under a lower crossbar with his antennas folded). Governs R2, R3.
- **The ball and goal can touch all of Barnaby** (session-settled: user-directed — chosen over solid feet and lower legs only: it also catches his head or body hitting the goal). Governs R4.
- **The verdict assumes a hard floor and a rolling slowdown of 0.2 m/s²** (session-settled: user-approved — chosen over an unfounded placeholder: RoboCup teams use 0.30 to 0.35 for a similar foam ball on artificial turf, and a hard floor should slow it less). Governs R19, R22.
- **A turned approach keeps the same start spot** (session-settled: user-approved — chosen over also moving the start: a free start would turn every position into the easiest one). Governs R20.
- **A goal counts only if he stops and stays up** (session-settled: user-approved — chosen over letting him walk on: he could hit a post after scoring). Governs R21.
- **Barnaby does not become solid to himself** (session-settled: user-approved — chosen over a fully solid robot: in a simulator check, overlapping hip and neck shapes made him fall after about 1.2 seconds). Governs R4.

### Requirements

**Ball, goal and contact**

- R1. The ball starts as a 12 cm, 50 g foam ball, and its diameter and weight can be replaced with measurements of the real ball.
- R19. On the simulated floor the ball loses speed at 0.2 m/s² while rolling. The value can be replaced with one measured on the real floor.
- R2. The goal has two solid posts and a solid crossbar, an opening 60 cm wide and 50 cm high measured inside the frame, an open back and nothing on the floor. Its width, height and post thickness can be replaced with those of the real goal.
- R3. Barnaby appears with his antennas folded forward.
- R4. The ball and the goal can touch any part of Barnaby, and all contacts that exist today stay as they are.
- R5. With the ball and goal out of reach, Barnaby walks exactly as he does in the current simulator for the same commands.

**Attempts**

- R6. The ball starts still on the goal's centre line, 50 cm from the goal line. Barnaby starts so that the ball is at one of nine positions relative to his centre line, from 12 cm left to 12 cm right in 3 cm steps.
- R7. Each position gets ten attempts with small, repeatable variations in the start, so that different parts of his stride meet the ball.
- R8. Each attempt uses Barnaby's existing walk, with the heading correction that Xbox driving already uses. The first round walks straight ahead at the 0.12 m/s request used in the current previews.

**Scoring and verdict**

- R21. After the ball crosses the line, Barnaby makes his normal stop and the attempt ends after he has stayed upright for 2 seconds.
- R9. An attempt is a goal when Barnaby has touched the ball, the whole ball crosses the goal line inside the frame, and he stays upright until the attempt ends.
- R10. A position passes when at least 8 of its 10 attempts are goals.
- R11. The test passes when at least 7 of the 9 positions pass.

**Easy fixes**

- R12. If the first round does not meet R11, the test tries other walking speeds and slightly turned approaches at every position that failed.
- R13. Each position may use the speed and angle that work best there.
- R14. A position that needed a fix passes only if its best speed and angle also meet R10 in ten attempts with start variations not used before. Each position gets one such confirmation.
- R20. A turned approach changes only the direction Barnaby faces at the start. His start spot stays the same.

**Results**

- R15. The owner gets a map that shows goals, misses and falls for each ball position, with the speed and angle used and the ball's actual sideways offset at first touch.
- R16. Every failed attempt is given one reason: fall, no touch, wide, trapped, stopped short, or out of time. A ball that hits the frame and does not score counts as wide.
- R17. The result states whether the test passed, how many goals each position scored, and which ball, goal and rolling values it used.
- R18. The full test runs without a window, and the owner can replay any single attempt at normal speed in the visible viewer.
- R22. After the verdict, the final speed and angle for each position also run at rolling slowdowns of 0.1 and 0.3 m/s². The result shows whether the verdict would change.

### Key Flows

- F1. Get a verdict
  - **Trigger:** The owner starts the penalty test.
  - **Steps:** The straight-ahead round runs at all nine positions. If it falls short, the fixes run at the failed positions and the chosen ones are confirmed with new attempts. The map and verdict appear.
  - **Outcome:** The owner knows whether to consider a touch test with the real robot.
  - **Covered by:** R6 to R17, R19 to R22
- F2. Look at an attempt
  - **Trigger:** The owner wants to see why an attempt succeeded or failed.
  - **Steps:** The owner picks an attempt from the results. The viewer replays that same attempt.
  - **Outcome:** The owner sees the touch, miss or fall behind the recorded result.
  - **Covered by:** R16, R18
- F3. Match the real ball or goal
  - **Trigger:** The owner has measured the ball, its rolling slowdown or the goal.
  - **Steps:** The owner enters the measurements and runs the test again.
  - **Outcome:** The verdict describes the equipment the owner has.
  - **Covered by:** R1, R2, R17, R19

```mermaid
flowchart TB
  A[Walk straight at all nine positions] --> B{At least 7 positions pass?}
  B -->|yes| P[Test passes]
  B -->|no| C[Try speeds and angles at failed positions]
  C --> D[Confirm the best choice with ten new attempts]
  D --> E{At least 7 positions pass?}
  E -->|yes| P
  E -->|no| N[Test fails, with reasons for the misses]
```

### Acceptance Examples

- AE1. A goal followed by a fall
  - **Covers R9, R16.**
  - **Given** Barnaby touches the ball and it crosses the line inside the frame, **when** he falls before the attempt ends, **then** the attempt is a failure with the reason "fall".
- AE2. The ball goes in without him
  - **Covers R9.**
  - **Given** Barnaby never touches the ball, **when** it crosses the goal line, **then** the attempt is not a goal.
- AE3. The first round is good enough
  - **Covers R11, R12.**
  - **Given** seven positions pass while he walks straight ahead, **when** the first round ends, **then** the test passes and no fixes are tried.
- AE4. A lucky fix
  - **Covers R14.**
  - **Given** a turned approach scores 8 of 10 while fixes are being tried, **when** it scores 6 of 10 in the new attempts, **then** that position does not pass.
- AE5. A centred ball gets stuck
  - **Covers R16.**
  - **Given** the ball starts straight in front of him, **when** it stays caught between his feet until the attempt ends, **then** the failure reason is "trapped".
- AE6. Off the post
  - **Covers R16.**
  - **Given** Barnaby touches the ball, **when** it hits a post, bounces back and never crosses the line, **then** the failure reason is "wide".
- AE7. Still dribbling
  - **Covers R16.**
  - **Given** Barnaby is still pushing the ball towards the goal, **when** the attempt reaches its time limit, **then** the failure reason is "out of time".

<!-- ce-section: work-relationships -->
### How this work fits together

This plan covers penalties in simulation. The steps below are the current understanding of the route to football with the real robot. They are not a committed roadmap.

- Touch test with the real robot, with the owner steering by Xbox controller
  - Depends on the verdict from this plan and on separate approval for a powered trial.
  - Shows whether real ball contact resembles the simulated contact.
  - Folding the antennas before a walk belongs here, because BarnabyRuntime does not control them today.
- Teammates in simulation, where the owner passes and Barnaby picks his approach
  - Depends on this plan. Shares its ball, goal and scoring rule.
- Seeing the ball and goal, first with a virtual camera and then with the Pi camera
  - Can proceed independently of Teammates.
- Football with the real robot, where Barnaby finds the ball and scores by himself
  - Depends on all of the steps above.

### Scope Boundaries

- Nothing in this plan runs on, deploys to or changes the real robot. A pass does not approve a real trial.
- The walking policy is not retrained, and no kick is added.
- Rolling passes, Xbox steering in the simulator and ball vision are deferred.
- Choosing, designing or building the real goal is the owner's separate work.

### Dependencies and Assumptions

- The ball's size and weight come from its listing, which gives the size as approximate. The owner has not confirmed buying it.
- No measurement of a foam ball on a hard floor was found. The value in R19 is an estimate, and how the foam squashes and grips is one too. A pass in simulation does not prove that the real ball will behave the same way.
- In the simulator, the posts stay fixed when something hits them. A light real goal may move.
- In the simulator's standing pose, the inner edges of his soles are about 12 cm apart, so a centred ball could wedge between his feet.
- With his antennas folded, the top of his head is about 40 cm high in the model. How far the real antennas fold has not been checked.
- He walks at about 6 cm/s when 0.12 m/s is requested. Saved simulator runs with heading correction drifted 3.6 to 4.8 cm left over about 29 cm. The test does not correct for this, so the positions furthest to his right may be the hardest.
- The bar is strict. If every attempt had an independent 80% chance of a goal, the first round would pass about 40% of the time. At 90% it would pass about 98% of the time.

### Sources and Research

- `docs/ideation/2026-12-30-barnaby-next-ideation.html`, idea 6, holds the original football idea, the comparison of ball games and research on other robots.
- `simulation/duck.py` builds the scene from a private copy of the pinned upstream model, so the ball and goal need no upstream changes.
- `BarnabyRuntime/simulate.py` holds the existing fall rule: tilt above 55 degrees or base height below 0.075 m. It checks foot contact against the floor only, every 20 ms, so it can miss a brief ball touch.
- `BarnabyRuntime/heading_demo.py` shows the heading correction in the viewer and draws walked paths.
- `BarnabyRuntime/README.md` asks for a visible viewer for motion previews and reserves running without a window for unattended runs.
- A simulator check on 2026-12-30 made every part of Barnaby solid to every other part. The hips overlapped by almost 3 cm and the neck joint by about 4.5 cm throughout. In a straight walk with normal contacts, no other parts of his body would have touched. Turning was not checked.
- RoboCup's Standard Platform League uses a soft foam ball of 10 cm and 44 g ([2022 rules](https://spl.robocup.org/wp-content/uploads/SPL-Rules-2022.pdf)). B-Human's released settings slow it by [0.35 m/s² in 2021](https://github.com/bhuman/BHumanCodeRelease/blob/coderelease2021/Config/Locations/Default/ballSpecification.cfg) and [0.30 m/s² in 2025](https://github.com/bhuman/BHumanCodeRelease/blob/coderelease2025/Config/Locations/Default/ballSpecification.cfg).

---

## Planning Contract

### Key Technical Decisions

- KTD1. **Build the football scene as a second private scene.** It adds the ball, goal and contact settings to the in-memory copies of the scene and robot XML before MuJoCo compiles them. The pinned upstream files and the existing scenes stay as they are. Editing contacts after compiling is unreliable, because MuJoCo also filters contacts per body.
- KTD2. **Give football contacts their own bit.** This meets R4 without new contacts between Barnaby's parts or between his body and the floor. MuJoCo lets two shapes collide when one's `contype` shares a bit with the other's `conaffinity`.

  | Shape | contype | conaffinity |
  |---|---|---|
  | Floor (unchanged) | 1 | 0 |
  | Collision soles | 1 | 3 |
  | Other robot shapes, except the visual copies of the soles | 0 | 2 |
  | Ball | 2 | 3 |
  | Goal frame | 2 | 0 |

- KTD3. **Drive the attempts through the existing Xbox drive sequence.** `FirstSteps` in drive mode already supplies the start blend, heading correction, normal stop and return to stance that R8 and R21 need. The test supplies scripted commands and A presses. Motors keep the full stock force range, as in `heading_demo.py`.
- KTD4. **Turn by setting the start heading.** A yaw command would switch off heading correction in drive mode, which would break R8.
- KTD5. **Slow the ball with an explicit force.** The ball gets no rolling friction. Before each 2 ms physics step in which it touches the floor, apply a horizontal force at its centre, against its velocity, of 1.4 × mass × the slowdown in R19. Cap the force so that it cannot reverse the ball. The factor 1.4 also slows the spin of a solid ball that does not slip. MuJoCo's rolling friction was rejected: in a simulator check, a value tuned to stop the ball correctly from 0.3 m/s let it roll 5.5 cm instead of 2.5 cm from 0.1 m/s. The force gave 2.7 cm.
- KTD6. **Check touch and ball position after every 2 ms physics step.** The policy and foot contacts keep their 20 ms rhythm, so the walk is unchanged and brief touches are not missed.
- KTD7. **Use three fixed sets of ten start variations.** Set A is for the first round, B for trying fixes and C for confirmation. Runs repeat exactly, so reusing a set would only repeat its result. Each set adds an extra start distance to the common start gap, spread evenly over one measured stride. Small sideways and heading changes may move the meeting point by at most 1.5 cm in total, half the spacing between positions.
- KTD8. **Try a small fixed grid of fixes.** The grid is every combination of 0.10, 0.12 and 0.15 m/s with headings of -10, -5, 0, 5 and 10 degrees, except the first-round setting. These speeds stay within the 0.15 m/s drive limit. In a simulator check he walked at about 3.4, 6.2 and 9.8 cm/s for these requests and did not move forward at 0.08 m/s. The best setting has the most goals. Ties go to the smallest turn, then to the speed closest to 0.12 m/s.
- KTD9. **End an attempt on the first of five events.**
  1. Barnaby falls, by the existing rule in `BarnabyRuntime/simulate.py`.
  2. After a goal, he has finished his normal stop and stayed upright for 2 seconds.
  3. The whole ball crosses the goal line outside the frame.
  4. The ball is at rest and wholly behind him.
  5. The time limit runs out before a goal. It is 1.5 times the time he needs to reach the goal line at the speed measured for that request.
- KTD10. **Store settings and outcomes, then replay by running the attempt again.** A replay uses the stored settings, checks that its outcome matches the record, and plays the recorded poses. A mouse drag in the viewer cannot change the result.
- KTD11. **Run attempts one after another in one process.** The largest run is about 1,600 attempts. In a timing check, 30 simulated seconds with a check after every physics step took about 0.4 s, so a full run should take roughly 10 to 20 minutes. Parallel workers were considered and not built.

### High-Level Technical Design

```mermaid
flowchart TB
  D[simulation/duck.py: private scene text] --> S[simulation/football.py: ball, goal, contacts]
  S --> A[BarnabyRuntime/penalties.py: run one attempt]
  W[FirstSteps drive mode and walking policy] --> A
  A --> R[BarnabyRuntime/penalty_rules.py: outcome, reason, verdict]
  R --> O[Rounds, fixes and confirmation in penalties.py]
  O --> F[Run folder: settings, attempts, map]
  F --> V[Viewer replay]
```

One attempt moves through these states:

```mermaid
stateDiagram-v2
  [*] --> Standing
  Standing --> Walking: scripted A press
  Walking --> Stopping: goal
  Walking --> Ended: wide, ball behind him, or time limit
  Walking --> Ended: fall
  Stopping --> Ended: upright for 2 s
  Stopping --> Ended: fall
  Ended --> [*]
```

The rounds use the variation sets as follows:

| Round | Positions | Setting | Starts | Decides |
|---|---|---|---|---|
| First | All nine | Straight ahead, 0.12 m/s | Set A | Which positions pass without a fix |
| Fixes | Failed positions, if R11 is not met | Grid in KTD8 | Set B | The best setting per position |
| Confirmation | Positions whose best setting meets R10 | That setting | Set C | Whether the position passes |
| Rolling check | All nine | Final setting | The set that decided the position | Whether the verdict depends on the rolling estimate |

### How outcomes are classified

The first matching rule gives the reason in R16:

1. **Fall:** he fell at any time, including after the ball crossed the line.
2. **No touch:** no part of him touched the ball.
3. **Wide:** the whole ball crossed the line outside the frame, or it hit the frame and did not score.
4. **Trapped:** the ball is between his feet or under him at the end, and he touched it in the last 0.5 s.
5. **Stopped short:** the ball is at rest before the line.
6. **Out of time:** anything else.

The goal line is at the rear face of the posts. The first valid crossing counts, even if the ball rolls back out. A simulator error is not a miss: the attempt is marked invalid and the run gives no verdict.

### Risks

- **Solver settings.** The scene uses one solver iteration. In a synthetic test, a resting ball changed a falling robot's motion, while other tests stayed identical. U3 checks this with the real walk. Do not change solver settings to make it pass, because that changes the walk.
- **Simplified shapes.** MuJoCo wraps each part in a convex shape, so contact areas are slightly larger than the real parts. Inspect them once in the viewer.
- **A centred ball.** The gap between his feet is about as wide as the ball. Expect "trapped" there and do not tune the ball to avoid it.

### Settled during implementation

- The start gap. Begin with 20 cm between the front of his soles and the ball, and lengthen it only if his gait has not settled by first contact. Use one gap for every attempt, plus the extra start distance in KTD7.
- The achieved speed and stride for each request, measured in a short walk without a ball. Stride at 0.12 m/s is about 3.3 cm in saved runs.
- Foam softness. Begin with MuJoCo's default contact softness and a sliding friction of 0.6.
- Post thickness. Begin with round posts of 2.5 cm.

---

## Implementation Units

### U1. Football scene

- **Goal:** A scene with Barnaby, the foam ball and the goal, in which only the intended shapes can touch.
- **Requirements:** R1, R2, R3, R4, R19 (KTD1, KTD2, KTD5)
- **Dependencies:** None
- **Files:**
  - Create `simulation/football.py`
  - Modify `simulation/duck.py`
  - Modify `tools/check_models.py`
  - Modify `tools/check.ps1`
  - Create `BarnabyRuntime/test_penalties.py`
  - Create `BarnabyRuntime/test_penalty_physics.py`
- **Approach:**
  1. Separate building the scene text and assets from compiling them in `simulation/duck.py`, and let `Duck` accept a prepared model. Existing callers keep their behaviour.
  2. Add the ball after the robot, so its position comes last in the state and existing indices stay valid.
  3. Start the ball just above the floor. `Duck.reset` measures every contact and fails if anything starts inside the floor.
  4. Make the goal from separate posts and a crossbar in its own body. If it were part of the floor body, a foot on a post would count as ground contact.
  5. Rotate the two antenna shapes forward around their mounts. Body masses are set explicitly in the model, so this does not change his balance.
  6. Put the slowing force in one stepping helper in `simulation/football.py`. The rolling test and the attempts both use it.
  7. Add a `-Physics` switch to `tools/check.ps1` for tests that step the simulator. The default run stays free of physics steps, as its header promises.
- **Patterns to follow:** The "steps" scene in `simulation/duck.py` edits a private copy of the XML. `-Replay` in `tools/check.ps1` is an optional extra check.
- **Test scenarios:**
  - The compiled scene lets the ball touch the floor, both soles, a shin, the body, the head and the goal.
  - The compiled scene allows no contact between two robot parts other than the soles, or between the floor and any part other than the soles.
  - The goal opening measures 60 cm by 50 cm inside the frame, and no goal shape touches the floor across the opening.
  - A ball of another diameter and weight, and a goal of another width, height and post thickness, appear in the compiled scene.
  - With the antennas folded, no part of him in the home pose is higher than 42 cm.
  - The four existing scenes compile with the same contact settings as before.
  - Physics: a ball rolling at 0.1, 0.3 and 0.6 m/s stops after about 2.5, 22.5 and 90 cm at a slowdown of 0.2, each within 10%.
  - Physics: a ball rolling at 0.3 m/s stops after about 45 cm at a slowdown of 0.1 and 15 cm at 0.3, each within 10%.
- **Verification:** Both check commands pass, and the scene looks right in the viewer with contact shapes shown.

### U2. Scoring and verdict rules

- **Goal:** Goals, miss reasons, position results and the verdict follow from recorded facts, without a simulator.
- **Requirements:** R9, R10, R11, R14, R16, R21 (KTD9)
- **Dependencies:** None
- **Files:**
  - Create `BarnabyRuntime/penalty_rules.py`
  - Modify `BarnabyRuntime/test_penalties.py`
- **Approach:** Take the ball path, touches, frame hits and falls as input. Apply the order under "How outcomes are classified". Keep the module free of MuJoCo and device imports.
- **Execution note:** Write the tests first. The rules are fully specified here.
- **Test scenarios:**
  - Covers AE1. The ball crosses inside the frame after a touch and he falls one second later: fall.
  - Covers AE2. The ball crosses inside the frame and he never touched it: no touch.
  - Covers AE5. The ball is between his feet with a touch in the last 0.5 s: trapped.
  - Covers AE6. The ball hits a post and rolls back: wide.
  - Covers AE7. The ball is still moving towards the goal at the time limit: out of time.
  - A ball that touches a post and then goes in is a goal.
  - A ball with its trailing edge still on the line is not a goal.
  - A ball that goes in and rolls back out is a goal.
  - A ball that passes outside a post and rolls in from behind is wide.
  - Eight goals of ten pass a position and seven do not. Seven passing positions of nine pass the test and six do not.
  - One invalid attempt gives no verdict.
- **Verification:** `tools/check.ps1` passes and runs these tests without stepping the simulator.

### U3. One scripted attempt

- **Goal:** Given a ball position, speed, heading and start variation, Barnaby walks at the ball and the attempt returns its recorded facts.
- **Requirements:** R5, R6, R8, R9, R20, R21 (KTD3, KTD4, KTD6, KTD9)
- **Dependencies:** U1, U2
- **Files:**
  - Create `BarnabyRuntime/penalties.py`
  - Modify `BarnabyRuntime/test_penalty_physics.py`
- **Approach:**
  1. Place him for the requested position and heading, with the ball on the goal's centre line.
  2. Let him stand with a zero command and A released until both feet are down. Send the A press with a zero command, then the forward request from the next tick. Drive mode ignores an A press that comes with a movement command.
  3. On a goal, send the second A press for the normal stop.
  4. Record the first touch, the ball's sideways offset at that moment, frame hits, crossings, falls and the end time.
  5. Keep the drive sequence's status messages out of the test output.
- **Patterns to follow:** The sensor handling, accelerometer correction and fall rule in `BarnabyRuntime/simulate.py`, and the measured heading and path in `BarnabyRuntime/heading_demo.py`.
- **Test scenarios:**
  - With the ball and goal 5 m away, ten seconds of walking gives the same robot states as the current flat scene. If they differ, stop and ask the owner, because R5 is theirs to relax.
  - The same attempt run twice gives the same facts and final state.
  - A ball 12 cm left at the start is 12 cm left of his centre line, and a ball 12 cm right is on the other side.
  - A 10 degree turned start leaves the start spot unchanged, and heading correction stays active while he walks.
  - A ball placed out of his path gives "no touch" and ends before the time limit.
  - A ball sent into the goal while he stands gives "no touch".
- **Verification:** `tools/check.ps1 -Physics` passes, and one attempt watched in the viewer matches its recorded facts.

### U4. Full test and result

- **Goal:** One command runs all rounds and leaves a map, miss reasons and a verdict.
- **Requirements:** R7, R10 to R17, R19, R22, F1, F3 (KTD7, KTD8, KTD10, KTD11)
- **Dependencies:** U3
- **Files:**
  - Modify `BarnabyRuntime/penalties.py`
  - Modify `BarnabyRuntime/test_penalties.py`
  - Modify `BarnabyRuntime/test_penalty_physics.py`
- **Approach:**
  1. Measure speed and stride for each request without a ball, and derive the variations and time limits from them.
  2. Run the rounds in the table under High-Level Technical Design.
  3. Accept ball, goal and rolling values as command options, with the values in R1, R2 and R19 as defaults.
  4. Write one new folder per run in `BarnabyRuntime/runs/`, which Git already ignores. It holds the settings, one row per attempt and the text map.
  5. Print the map with one row per ball position: goals, miss reasons, speed, heading and typical offset at first touch. Print the verdict and rolling check below it.
- **Test scenarios:**
  - Covers AE3. With made-up outcomes where seven positions pass the first round, no fixes run.
  - Covers AE4. A fix with 8 of 10 in set B and 6 of 10 in set C fails its position, and no second fix is confirmed.
  - With six passing positions, fixes run at all three failed positions.
  - A position whose best fix scores 7 of 10 gets no confirmation and fails.
  - Two fixes with equal goals resolve to the smaller turn, then to the speed closest to 0.12 m/s.
  - The three variation sets share no start, and no variation moves the meeting point more than 1.5 cm.
  - The rolling check changes the reported comparison and never the verdict.
  - An attempt that raises an error leads to "no verdict" with the attempt named.
- **Verification:** The full command finishes, and the printed verdict matches a recount of the attempt rows.

### U5. Replay an attempt

- **Goal:** The owner can watch any recorded attempt at normal speed.
- **Requirements:** R18, F2 (KTD10)
- **Dependencies:** U4
- **Files:**
  - Modify `BarnabyRuntime/penalties.py`
  - Modify `BarnabyRuntime/test_penalty_physics.py`
- **Approach:** Take a run folder and attempt number. Show the ball position, setting and recorded outcome in the window. Say clearly when the rerun does not match the record. Space pauses, and replays after the end.
- **Patterns to follow:** Real-time pacing and Space handling in `BarnabyRuntime/simulate.py`, and pose playback in `BarnabyRuntime/replay_motion.py`.
- **Test scenarios:**
  - Replaying a stored attempt gives its recorded outcome.
  - After a run with a 14 cm ball, replay uses 14 cm and not the default.
  - A stored outcome that was altered by hand produces the mismatch message.
  - An unknown attempt number gives a clear error and opens no window.
- **Verification:** A goal, if there is one, and a miss replay in the visible viewer and match the map.

### U6. Instructions and first verdict

- **Goal:** The owner has a verdict and knows how to rerun it with real measurements.
- **Requirements:** R15, R17, R18, R22, F1, F2, F3
- **Dependencies:** U5
- **Files:**
  - Modify `README.md`
  - Modify `BarnabyRuntime/README.md`
- **Approach:**
  1. Document the run, replay and measurement options.
  2. Explain how to measure rolling: release the ball from a low ramp and measure how far it rolls from the foot of the ramp. The slowdown is about 7 m/s² times the release height divided by that distance. This follows from energy conservation for a solid ball that does not slip.
  3. Run the full test once with the default values. Give the owner the map, verdict, rolling check and commands to replay one attempt for each kind of result.
- **Test expectation:** none -- documentation and one run of tested code.
- **Verification:** The documented commands work as written from a fresh terminal.

---

## Verification Contract

| Check | Command, from the repository root | Proves |
|---|---|---|
| Existing and new offline tests | `.\tools\check.ps1` | Rules, contact settings and existing behaviour, without physics steps |
| Simulator tests | `.\tools\check.ps1 -Physics` | Rolling, unchanged walk, repeatability and replay |
| Full penalty test | `.\simulation\.venv\Scripts\python.exe .\BarnabyRuntime\penalties.py` | All rounds finish and give a verdict |
| Visible replay | The replay command documented in U6 | Recorded outcomes match what the owner sees |

Do not use scripts under `tools/pi` or `tools/windows`, or any command with `--arm`. Running without a window is correct for the full test. Use the visible viewer for replays.

---

## Definition of Done

- U1 to U6 meet their verification, and both check commands pass.
- One full run with the default values has given a verdict. A failed penalty test is a valid result and does not mean the work is unfinished.
- The owner has the map, the reasons for misses, the rolling check and working replay commands.
- The walking policy, pinned submodules, existing scenes and existing walk are unchanged.
- No run data is tracked by Git, and code from abandoned attempts is removed.
