# The pickup hitch in the stack demo (variant B)

## Result

- **The hitch:** in every pickup of the stack demo, the hand stopped dead 0.12 s into the learned grab's descent and then set off again. It happens right at the policy's second decision.
- **Where in the code:** `rl_test.GoalStream.set`, carry mode. It is the ramp that carries speed between policy decisions (the earlier fix), and it does run in the stack demo.
  - The ramp keeps a joint moving at a decision only when that joint's step goes the same way as its previous step.
  - The first step after `start()` has no previous step, so all five joints were sent to rest at the end of it.
  - That first ramp was also exactly one decision long (0.120 s), so the sent goal stopped just as the second decision arrived.
- **Fix:** `GoalStream.first_carries = True` (the new default, `rl_test.py:70` and `:116`).
  - The first step may also end moving. The same lowest-peak-acceleration rule picks its end speed.
  - The first ramp gets the same 1.15 x margin as the later ones (0.138 s).
  - Nothing else changed: the policy, decision rate, servo model and limits, settle, slide, close and lift timing, and B's route are all the same.
- **Matching number (ref table 0, every pickup of the demo):**

  | | pickup 1 (red) | pickup 2 (green) | pickup 3 (blue) |
  |---|---|---|---|
  | slowest point at the first decision boundary, share of descent median speed | 0.30 -> 0.94 | 0.34 -> 1.23 | 0.34 -> 0.36 (the policy reverses there) |
  | near-stops (< 30 mm/s and back) in active descent | 1 -> 0 | 3 -> 1 | 10 -> 11 |
  | stutter frames in the 25 fps video | 1 (14.20 s) -> 0 | 1 (23.12 s) -> 1 (23.60 s, a different one, see below) | 2 -> 1 |
  | peak wrist-camera angular speed in descent | 32.9 -> 29.6 deg/s | 36.6 -> 28.0 | 93.9 -> 78.8 |

- **Replay command** (from `C:\dev\arm_v4\practice\vision_sim`, MuJoCo python `C:\dev\arm_venv\Scripts\python.exe -B`):

  ```
  python pickup_compare.py              # records ref 0 both ways, writes the clips below (about 1 min)
  python pickup_compare.py pickup=2     # the green pickup
  python xfer_video.py kind=ref seed=0 name=ref_ABC_after   # the three-way demo video again, with the fix
  ```

## 1. Reproducing the video, and where the hitch is

- **Reproduced:** `pickup_trace.py` runs the same entry point as `ref_ABC.mp4`: `xfer_video.film_one` -> `xfer_trace.run("stack3", 0, "B", kind="ref")` -> `xfer.run_stack`, policy `g12_640`.
  - It records every 2 ms instead of every 40 ms.
  - B finishes at 45.26 s on the video clock, as in `ref_ABC.mp4` (45.2 s).
  - The "before" recording is bit-identical to the first one (max difference 0.0).
- **Video clock:** video time = simulation time - 2.04 s. The video's clock starts at the first trace sample.
- **First red pickup (video clock):**

  | video s | phase (controller) | moving or deliberate |
  |---|---|---|
  | 11.22-12.53 | `Skill.grab` -> `arm.over(start)` -> `Arm.travel` (B's planner falls back: the survey pose is tilted) | moving |
  | 12.53-13.06 | lined look: one wrist picture, outline -> turn | pause (looking) |
  | 13.06-13.75 | `arm.move_joints(p)`: wrist roll -40 deg to the block's outline (`Arm.go` -> `sv.ramp`, minimum jerk) + 0.15 s | moving, then deliberate stop |
  | 13.89-14.01 | first `wrist.look(1)`: 0.12 s, arm still | pause (looking) |
  | **14.01-14.73** | **`Skill._steps`: policy descent, 6 decisions at 0.12 s, `GoalStream` carry** | **moving approach. The hitch is here: speed minimum 14.18 s (sim 16.22 s), the frame at 14.20 s** |
  | 14.73-14.81 | `gs.stop()` + `Skill.settle()` | deliberate stop |
  | 14.81-15.36 | `slide_to`: 1.5 mm up and along the pads to the outline's centre (`move_joints`) | small deliberate move |
  | 15.36-16.26 | `close`: wait 0.15, jaws 0.6 s, wait 0.2, grip check | deliberate pause (closing) |
  | 16.26-17.26 | lift to 60 mm + `holding()` check | moving, then grasp check |
  | 18.57-19.42 | (in `put`) jaws open | deliberate pause (release) |

- **The hitch, per video frame:** hand travel per 40 ms frame at 14.08-14.28 s was 1.5, 4.3, 3.9, **1.3**, 3.0, 4.4 mm.
  - The other two pickups show the same dip at their second decision: green 4.6, 3.8, **1.5**, 4.1 mm at 23.04-23.16 s; blue 4.6, **0.85**, 3.8 mm at 31.68-31.76 s.
  - The rest of the 13-15 s window is deliberate: the turn, the looks, the settle and slide, the close.
- **Clip:** `ref0_hitch_before.mp4`, real time, 13.6-14.7 s. Left: the video's own view, 2x around the hand. Right: the close view. A red frame marks the hitch.
- **Controller at the hitch:** `rl_test.Skill._steps` -> `GoalStream` (carry), between decision 1 (14.012) and decision 2 (14.132).

## 2. The earlier fix reaches this code path

- **Path of one policy output** (B, stack demo):
  1. `xfer.run_stack` (xfer.py:361) sets `arm.skill = Skill(arm, Net("g12_640"), lined=Net("g12_640_lined"))` (:383).
  2. `DirectBuilder.stack` (:280) -> `self.grab(b, pitches=(90,))` (:291) -> `tasks.Builder.grab` (tasks.py:81) -> `self.skill.grab` (:85).
  3. `rl_test.Skill.grab` (rl_test.py:165):
     - `arm.over(start)` (:175): B's `glide`/`stream`, or `Arm.travel`.
     - Lined turn: `arm.move_joints(p)` (:187).
     - `gs = GoalStream(arm, 0.12, "carry")` (:193). It starts from `arm.goal` plus gravity help (:196), the goal the servos already have, so the handoff from the turn has no jump (first goal change 0.09 deg, one count).
  4. `Skill._steps` (:203), each decision:
     - `wrist.look(1)` (0.12 s, the arm keeps moving);
     - `act = net(frames)` (:212);
     - new tip and turn;
     - `Skill.joints` (IK at pitch 90, roll = yaw - turn) (:238);
     - plus `P.gravity_ff`;
     - `gs.set(cmd)` (:243) for **all five arm joints and the gripper**.
  5. `World.run` calls every ticker each 20 ms (world.py:137). `GoalStream.tick` (rl_test.py:127) -> `arm.sv.move(here)` -> `pairing.Duet.move` (control/pairing.py:369) -> SYNC WRITE of the goal register -> `World.run`'s servo model (PD with the back-EMF speed limit) every 0.5 ms.
- **Ramp per joint during the descent:** the same carry `GoalStream` drives base yaw, shoulder, elbow, wrist pitch and wrist roll (the gripper is held). The scripted minimum-jerk `sv.ramp` runs only before (the turn) and after (the slide, the jaws, the lift).
- **Nothing overwrites it:**
  - Bus writes during the descent are every 20.0 ms: 36 of 38 gaps, plus the start and one 80 ms gap at stop/settle.
  - `GoalStream` is created once per grab. Nothing reinitialises it between decisions.
  - The decision interval is exactly 0.120 s in both runs.
- **The isolated test** (`approach_compare.py`, `rl_test` seeds) builds the same `Skill` with the same `g12_640` + `g12_640_lined` and the same carry `GoalStream`. Its leftover "1 gripper dip (0.06 s)" in the earlier table was this same first-step stop.
  - With the fix, seed 0 has 0 gripper dips.
  - Seeds 0-3: gripper dips 1, 1, 1, 1 -> 0, 0, 1, 2; pitch dips 0, 1, 1, 2 -> 0, 0, 0, 1. The ones left are the policy reversing, below.
- **Conclusion:** the wiring was not bypassed, so nothing needed re-wiring. The cause is inside the ramp.

## 3. The first signal where it appears

Trace of the red pickup, before the fix. Per joint: the sent goal register, measured angle and speed. Also the gripper centre, wrist-camera orientation, decisions, bus writes and frames, all on one clock (`ref0_B_before.npz`).

- **Sent goal per 20 ms tick after decision 1** (14.012):
  - elbow -1.41, -2.20, -2.55, -2.29, -1.49, **-0.35** deg;
  - pitch +0.88, +1.41, +1.67, +1.49, +0.97, **+0.26** deg;
  - at **14.142 s** every joint's goal moves less than 0.4 deg in the tick.
- **Ramp end speeds** (`GoalStream.v1`) at decision 1: 0, 0, 0, 0, 0 deg/s. At decision 2 only the elbow and pitch carry (-40, +48 deg/s), because only they kept their direction.
- **The first signal is the sent goal.** Its stop at 14.142 comes 40 ms before the measured joints and the gripper centre slow to 25 mm/s (14.18 s), and 60 ms before the video frame that shows it (14.20 s).
- **The policy did not ask to stop:** its decisions keep going down at a steady rate (tip z -9.8, -9.7, -8.4, -6.0, -4.5 mm per decision).
- **Wrist camera:** it turns 12-33 deg/s during the descent. That is at most 1.2 deg between frames, and it does not lurch at the hitch (0.12-0.43 deg per frame either side). The hitch is a position stop, not a camera swing.
- **The render is not the cause:** frames are every 40 ms of simulated time with no gaps, the same rate as the video.

## 4. The change

- **What:** `rl_test.GoalStream`, carry mode only, the first step after `start()`.
  - `goes_on = step*prev > 0 if prev is not None else self.first_carries` (:116). The first step may end at its average speed or below; the existing rule picks the end speed with the lowest peak acceleration.
  - The first ramp is 1.15 x 0.12 s (:73), like every later one.
- **Safety:**
  - If decision 2 reverses a joint, the next cubic starts from that joint's speed and turns it round, as it does for every later reversal.
  - In the red pickup the hand's peak speed in the descent is 109 against 122 mm/s.
  - It also accelerates less at the start: in the first 0.2 s the elbow peaks at -106 instead of -133 deg/s and the pitch at 69 instead of 86 deg/s. A cubic from rest that ends moving at its average speed needs 2/3 of the peak acceleration of one that ends at rest.
- **Switch:** the old ramp is `GoalStream.first_carries = False` (`pickup_trace.py first_carries=0`, `xfer_eval.py gs=first_carries:0`).

## 5. Results

- **Clip:** `ref0_pickup1_before_after.mp4`. Before | after, the close view of the hand, real time and synchronised, with the speed plot and a cursor underneath. The plot alone is `ref0_pickup1_before_after.png`.
  - In "before" the hand drops, catches at 14.18 s and goes again.
  - In "after" it accelerates once and keeps going.
  - Same for green: `ref0_pickup2_before_after.mp4`.
- **Speed at the first boundary** (slowest point as a share of the descent median): see the table at the top. Over all 183 pickups of the 61 held-out stacks (`metrics.md`, `pickup_compare.py batch`):

  | per pickup, 183 pickups | before | after |
  |---|---|---|
  | slowest point at the first decision boundary, median share of descent speed | 0.19 | 0.98 |
  | pickups that nearly stop there (share < 0.5) | 174 | 22 |
  | pickups with at least one stutter frame in the 25 fps video | 156 | 48 |
  | stutter frames, all pickups | 185 | 72 |
  | near-stops (< 30 mm/s and back), all pickups | 617 | 491 |
  | median peak wrist-camera angular speed in the descent | 35.1 deg/s | 30.8 deg/s |
  | grasped | 183/183 | 183/183 |
  | median descent / grab-to-grasp time | 0.72 / 6.10 s | 0.72 / 6.12 s |

  The 22 pickups that still nearly stop at the first boundary, and most of the remaining near-stops, are places where the policy's second step reverses a joint. The ramp has to turn that joint round, and does so from its speed.
- **Held-out replay** (B, every evaluation scene: open and pillar 500-529, ref 0, so pillar 503 included; then 60 more unused scenes, open and pillar 530-559):

  | B, 121 held-out stacks | before | control: before + 0.01 % friction | after |
  |---|---|---|---|
  | full stacks | 121/121 | 120/121 | 121/121 |
  | grasps that held (61 recorded stacks) | 183/183 | - | 183/183 |
  | stable placements | 362/363 | 360/363 | 355/363 |
  | stacks with a placement miss | 1 | 2 | 5 |
  | stacks whose outcome changed vs before | - | 1 (pillar 535 failed) | 4 (all still complete) |
  | median stack time | 47.17 s | 47.16 s | 46.99 s |
  | paired stack time vs before | - | median +0.00 s | median +0.02 s, mean +0.00 s |
  | pillar 503 | good, 47.86 s | | good, 47.76 s |
  | ref 0 | good, 47.27 s | | good, 46.59 s (the blue pickup's search is 0.67 s shorter) |

  - **Cycle time:** unchanged. The descent still takes 0.72 s (median) and grab to grasp 6.10 vs 6.12 s.
  - **Pickup success:** unchanged, 183/183 grasps held.
  - **The 4 changed stacks** all still complete; one block in each fails the strict placement check (offset < 8 mm, twist < 12 deg), and the blocks above then fail too because they are counted from it.
    - open 520: red sits 9.5 mm off, against 6.6 mm before. This was already the worst grasp before (block 7.4 mm along the pads, now 10.0 mm).
    - open 552: 8.5 mm against 6.8 mm.
    - open 538: the whole stack sits 11 mm off the spot.
    - pillar 506: the policy's search for green's wrist turn ended 46 deg off the block. That is a diagonal grasp the jaws cannot square, so green sits 43 deg twisted. Before, it closed 25 deg off and the jaws turned the block straight.
  - **Spread of grasp precision** (truth, 183 grasps each): unchanged. Block along the pads after lifting: median 0.81 -> 0.86 mm, p90 2.42 -> 2.41 mm. Twist after lifting: median 0.3 deg both. Only the tails differ: the two cases above.
  - **The control:** the old ramp with a 0.01 % friction change also changed an outcome (a full failure). So tail events here are sensitive to any change in the run. Still, 4 against 1 is in the wrong direction. With 121 stacks I cannot tell a small placement-precision cost from chance; a larger run (for example 300 scenes each) would settle it.
  - **Crash found by this replay:** with the fix, pillar 527 crashed on its third carry in `DirectBuilder.stream` (gravity help on a None pose). This is an older bug in B: `stream` checks IK at 121 poses but streams poses in between, and one was just past a joint limit. It now uses the nearest checked pose there (`xfer.py`). Re-run: pillar 527 good, 3/3, 49.2 s (48.6 s before the fix).

## Tool-point descent (12-09): selectable, tested, now the default

**Switch:** `rl_test.set_descent("orig" | "carry" | "tool")`. On the command line: `xfer_eval.py ... descent=tool` or `pickup_trace.py ... descent=tool`.
- `orig`: the joint ramp from before 12-09.
- `carry`: the joint ramp whose first step carries its speed (the default until 12-09).
- `tool`: the new `ToolStream` in `rl_test.py`, used by `Skill.grab` / `_steps`. **The code default since 12-09** (`Skill.stream_space = "tool"`).

**How `tool` works:**
- **Targets:** each 0.12 s decision gives a target (tip x, y, z, turn). The same "carry" cubic is planned per axis from the commanded tool pose *and its velocity*. Turn is unwrapped against the commanded turn.
- **Each 20 ms bus tick:** the next sample is taken and solved with `Skill.joints` (grasp geometry, pitch 90, roll limit, joint limits). Gravity help is added and the result is sent.
- **When a sample is infeasible:** if it fails IK or needs more than 250 deg/s on any joint, the trajectory clock advances by only 0.5, 0.25 or 0.1 of a tick ("slowed"). If none of those works, the last valid pose is held and the commanded speed goes to zero ("held"). Both are logged.
- **Policy authority:** a target that stops, backs off or reverses is planned from the current commanded speed. So the policy can still stop or correct.
- **At the close:** `finish()` ends at the accepted target with the shortest duration (0.12-0.6 s) whose peak acceleration is at most 1500 mm/s^2. There is no snap. Settle, slide and the jaw sequence then start from that terminal command.
- **Bus check:** every write is read back from the goal registers. The largest difference from the requested pose is 0.044 deg (count rounding) in every mode.

**Paired benchmark** (121 stacks: ref 0 + open/pillar 500-559; same B transfer controller and the same `xfer.py` stream fix for all; `eval3/`). Motion metrics are from separate 2 ms recordings of the same 363 pickups (`metrics.md`).

| | orig | carry | tool |
|---|---|---|---|
| stable placements | **362/363** | 355/363 | 360/363 |
| placement offset median / p90 (mm) | 0.83 / 2.50 | 0.86 / 2.44 | 0.83 / 2.57 |
| full stacks, grasps | 121/121, 363/363 | 121/121, 363/363 | 121/121, 363/363 |
| median stack (s) | 47.2 | 47.0 | 47.2 (paired: +0.3 vs orig, +0.2 vs carry) |
| near-stops per pickup (active descent) | 3.08 | 2.35 | **2.01** |
| pickups with a z stall | 303 | 161 | **121** |
| close surge, median (p90), mm/s | 18.1 (28.2) | 20.5 (30.2) | **0.0 (2.8)** |
| pickups with a close surge > 10 mm/s | 301 | 336 | **1** |
| pickups with a stutter frame | 310 | 116 | **87** |
| gripper speed when the jaws start closing, max (mm/s) | 12.2 | 17.3 | **4.6** |
| close request -> jaws start closing, median (s) | 0.63 | 0.63 | 0.71 (+0.08) |
| slowed / held samples (all 363 pickups) | - | - | 35 / 26 ticks; IK limits at the edge of reach and 250 deg/s; all grasped |

**ref 0, green (23.60 s) and red (14.68 s)** (`ref0_pickup2_yz.png`, `ref0_pickup1_yz.png`):
- Green: in tool mode y decelerates and reverses (+60 -> -35 mm/s) while z keeps going down at 35-80 mm/s.
- Green: at the close there is one deceleration to rest in 0.12 s. The commanded spike (orig -120 / -210 mm/s, carry -210 / -260) and the actual catch-up (vy -45, vz -55) are gone.
- Red: the same pattern. Close surge 0.0 mm/s (orig 17, carry 21).

**Misses.**
- **Carry's misses are recovered:**
  - open 520 / 538 / 552 place correctly in tool mode.
  - open 538 green: along-pad offset after lift -11.2 mm in carry, -0.4 in tool, -0.3 in orig.
  - open 520 red: -10.0 mm (carry), -7.9 (tool), -7.4 (orig). Tool is still placed, on the stack at 7.6 mm.
- **Common miss:** pillar 556 red misses in all three modes (8.0 / 8.8 / 8.4 mm). It does not come from the descent.
- **Tool's extra miss, pillar 506 green.** It cascades, so blue counts as a miss too. Twist after lift: +43 deg (tool), -43 (carry), -0.2 (orig).
  - The first divergence is a search decision, not the ramp.
  - All three runs square the wrist on green (block twist about 0-5 deg) at about video 24.2-24.3 s.
  - At the next decision orig keeps turning toward square (turn -14.6 -> -10.7 -> -8.3). Tool and carry reverse (-18.6 -> -19.5 -> -23.1) and start down.
  - From there the policy turns about 4-5 deg further away from square at every decision while descending. Orig does it too, but for fewer decisions.
  - Jaw close: orig at 25 deg (the pads square it), tool at 43 deg (on the corners).
  - The camera input had already drifted 2.6 deg in requested turn by decision 6, because the path over the previous 1.5 s differs.
  - Offsets and twist at jaw close, after lift and at release for all four scenes and all modes are in `metrics_misses.json` (fields `hand_close`, `hand_lift`, `release`, `released`).

**Blue pickup (ref 0, 31.5-34.2 s): the policy's own search.** It is the same in all three modes, within 0.5 deg per decision.
- The square turn for blue is -16.8 deg. The policy starts 27 deg off.
- Decisions 31.66-32.14 turn the wrong way (-46 -> -69 deg; twist past 45, i.e. chasing the other face).
- It then sweeps back at the 8 deg/decision cap for 11 decisions with z held for 1.3 s.
- At 33.02 it passes square (twist 2.8 deg) without slowing, overshoots to twist -28 at 33.50, then comes back while descending.
- Requested motion: 137 deg of total turn for 23 deg net, and 103-126 mm of xy path.
- The responsible decisions are the opening wrong-way turn (31.66) and the overshoot past square (33.02-33.50). The ramp was not tuned to hide it.

**Verdict:** the late hitch is gone across the pickups (close surge from 301 pickups over 10 mm/s to 1; z stalls -60 % vs carry). Placement recovers most of the way (355 -> 360) but does not match orig (362): one scene, pillar 506, through the search fork above. The orig control with a 0.01 % friction change also scored 360. By the rule set for this test it would stay experimental. Since it beats the previous default (carry) on both placement and smoothness, it was **made the code default on request (12-09)**. A ref 0 run with no switch reproduces the tool run exactly (47.4 s, 3/3).

**Replay:**
```
cd C:\dev\arm_v4\practice\vision_sim
C:\dev\arm_venv\Scripts\python.exe -B pickup_compare.py                              # ref 0, three modes: clips + y/z plots
C:\dev\arm_venv\Scripts\python.exe -B pickup_trace.py kind=pillar seed=506 descent=tool close=1
bash ../../cad_v4/out/pickup/eval3.sh                                                  # the 121 x 3 benchmark
```
Patch: `tool_descent.patch` (rl_test.py, xfer_eval.py, xfer.py, pickup_trace.py, pickup_compare.py; includes the earlier uncommitted changes to those files).

## Close handoff waits for the terminal sample (12-09, after review)

**Problem:** `ToolStream.tick()` advances its trajectory clock by 1/2, 1/4, 1/10 or 0 of a tick when a sample is infeasible. But the close waited a fixed `finish() + 0.02` s. After shortened ticks the last target could still be ahead. `settle()` only checks that the joints are slow, so a hand that had stopped short could slide and close there.

**Fix (`rl_test.py`):**
- `ToolStream.done` becomes True only on the tick that sends the terminal sample (exactly the accepted pose).
- `ToolStream.arrive(planned)` runs the world one 20 ms bus tick at a time:
  - at least the old `planned + 0.02` s, so an unhindered close is unchanged;
  - then until `done`, at most `planned + late` s (`late = 0.3`).
- It fills `handoff`: requested target, last sent target, measured pose (fk of the servo readings), their errors, slowed and held ticks during the finish (and in the whole descent), and whether the old fixed wait would already have arrived.
- **On timeout:** a `short` event is logged with the remaining mm and degrees. `_steps` returns False without closing, which is the existing failed-grasp path (`tasks` raises "closed on nothing", folds up and retries).

**Normal case unchanged:**
- ref 0 and open 506 / 537 / 540 are identical sample for sample to the benchmarked tool runs.
- None of the 363 benchmark closes had a slowed or held tick during the finish, so the benchmark results stand.

**Handoff on ref 0, green and blue** (pose = tip x, y, z mm and turn; errors are from the requested target). The stress rows lower `ToolStream.cap` to force slowed ticks: `pickup_trace.py ... tool='{"cap": 50}'`.

| block | run | close (video s) | requested | last sent | measured | sent / measured error (mm) | slowed / held ticks | planned / waited (s) | old wait: still to go (mm) | arrived |
|---|---|---|---|---|---|---|---|---|---|---|
| green | default (cap 250) | 23.72 | (62.8, 142.7, 24.0) 56.8 | (62.8, 142.7, 24.0) 56.8 | (62.1, 141.4, 21.7) 57.0 | 0.00 / 2.74 | 0 / 0 | 0.12 / 0.14 | 0.00 | yes |
| blue | default (cap 250) | 34.34 | (78.2, -101.2, 21.3) -20.7 | (78.2, -101.2, 21.3) -20.7 | (77.4, -100.7, 19.8) -20.8 | 0.00 / 1.76 | 0 / 0 | 0.14 / 0.16 | 0.00 | yes |
| green | stress: cap 50 | 24.10 | (61.9, 144.0, 17.0) 58.4 | (61.9, 144.0, 17.0) 58.4 | (60.7, 143.5, 15.8) 58.4 | 0.00 / 1.72 | 6 / 0 | 0.12 / 0.18 | **1.11** | yes |
| blue | stress: cap 50 | 37.48 | (82.5, -94.5, 17.0) 5.5 | same | (81.9, -94.7, 16.7) 5.4 | 0.00 / 0.66 | 0 / 0 | 0.12 / 0.14 | 0.00 | yes |
| green | stress: cap 50, late 0.04 | 24.10 | (61.9, 144.0, 17.0) 58.4 | (61.9, 144.2, 17.3) 58.4 | (60.8, 143.7, 16.5) 58.3 | 0.31 / 1.23 | 6 / 0 | 0.12 / 0.16 | 1.11 | no: failed-grasp path, re-grabbed at 26.52 s, stack 3/3 (53.4 s) |

**Reading the table:**
- **Stress, green:** the old fixed wait would have handed over with the command still 1.11 mm short. The new wait sends the last sample 0.06 s later.
- **The measured pose sits 0.7-2.7 mm from the command at the handoff in every row, mostly lower.** It is not a stopped command: green's z plot (`ref0_B_diag_p2_z.png`) shows the gap staying after the hand has stopped. It is the servos' steady droop under gravity, which the gravity help does not fully cancel. `settle()` then waits for the joints to stop, and the slide measures from where the hand really is (`where()` reads the servos).

## Descent wobble: where it comes from, and a second look (12-09)

**Logging added:**
- `Skill.align`: each alignment look and why it failed (`no box`, `edge` = outline cut off by the picture's edge, `no outline`, `unreachable` = aligned pose out of limits).
- `Skill.trace_steps`: each decision's raw policy target, which IK fallback was used (0 full, 1 z frozen, 2 xyz kept, 3 all kept) and the accepted target.
- Both are recorded by `pickup_trace.py`. `descent_diag.py` plots the raw, accepted, commanded and actual z with the fallbacks and the slowed/held ticks.

**ref 0** (`ref0_B_diag_p2_z.png`, `ref0_B_diag_p3_z.png`):
- **Green:** all 6 decisions accepted the full target. No fallback, no slowed or held tick. The slowdown near the block is requested by the policy: its z steps shrink from 10 to 4 mm per decision.
- **Blue:** alignment failed with `edge`. The box was 387 x 361 px and touched the top of the 480 px picture, so the outline was incomplete. The unaligned policy then dipped, climbed back to the top and held while it turned 137 deg in total. Raw z itself paused and reversed, so the policy requested it.

**Patch (`rl_test.py`, `Skill.second_look = True`):**
- When the first look fails, one more look from 12 mm higher (else 20 or 6 mm), the first reachable. If it works, the aligned policy runs; otherwise the arm goes back and the old fallback runs.
- When the aligned pose is out of limits at the start point, it also tries the start pulled 8 or 15 mm toward the base.
- **Tried and dropped:** second looks from 10-20 mm nearer the base. Only 7 of 46 found the outline, and the extra moves added 1.5 s to the median stack.
- With `second_look = False` the run is identical to the benchmarked tool run, sample for sample.

**All 363 pickups and 121 stacks, tool descent** (`metrics_look0/1/3.json`, `eval_look/`, `eval_look3/`):

| | one look (before) | + second look, higher | + pulled-in aligned start (final) |
|---|---|---|---|
| aligned pickups | 301 / 363 | 310 | **320** |
| pickups with a stutter frame | 87 | 79 | **72** |
| near-stops (active descent) | 729 | 649 | **550** |
| pickups with a z stall | 121 | 115 | 111 |
| grasps | 363 / 363 | 363 | 363 |
| stable placements | 360 / 363 | 360 | 360 (same three misses) |
| placement offset median / p90 (mm) | 0.83 / 2.57 | 0.83 / 2.46 | 0.81 / 2.48 |
| grab -> grasp median (mean), s | 6.18 (6.27) | 6.16 (6.29) | 6.16 (6.25) |
| full stack, paired against one look | | median 0.00 s | median 0.00 s, mean -0.11 s; faster in 18, slower in 7 |

**Aligned against unaligned (final):**
- aligned (320): 0.55 near-stops per pickup, 42 with a stutter frame, grab -> grasp median 6.06 s;
- unaligned (43): 8.72 near-stops per pickup, 30 with a stutter frame, 7.66 s.

**Still unaligned (43):**
- 19 `no box` and 17 `edge` where no higher pose was reachable. All are at the edge of reach (143-151 mm out, start already lowered to 63-71 mm).
- 7 where the second look also failed.

**What the 97 remaining stutter frames line up with** (within 0.25 s):

| cause | aligned | unaligned |
|---|---|---|
| IK fallback 2 (xyz kept, only the turn moves: a full stall) | 1 | **33** |
| IK fallback 1 (z frozen) | 0 | 5 |
| slowed / held tick | 0 | 2 |
| policy raw z pauses or rises | 0 | 10 |
| policy raw z still descending (xy/turn reversal or servo dynamics) | **42** | 4 |

- Over all 2991 decisions, fallback 0 was used 2850 times, fallback 2 117 times, fallback 1 15 times and fallback 3 9 times.
- **The trajectory generator is not the cause:** slowed and held ticks line up with only 2 stutter frames.
- **The largest attributable source:** unaligned pickups at the edge of reach whose targets are unreachable, so the IK fallback keeps the whole position (fallback 2).
- **The fix for that** is the one proposed: try smaller xy and turn steps that keep the requested descent before freezing. It is not done yet.

## Stalls at the edge of reach, and the micro peaks (12-09)

**Descent-keeping fallback** (`Skill.keep_descent = True`, `rl_test.py`):
- When the policy's full target is unreachable and it asks to go down, `_steps` tries 1/2, 1/4, then 0 of the sideways step at the requested height before the old fallbacks (z frozen, xyz kept).
- This applies only while the tip stays at least `KEEP_CLEAR` = 6 mm above the block's top. Lower than that it never picks a new spot.
- Logged as fallbacks 4/5/6.

**Micro peaks** (the ripple circled on the clip's speed strip):
- 88 % of the ripple faster than one bus tick sits at 50 Hz, the rate of the 20 ms goal writes. Each write is a position step, and the servo answers each step with a short speed pulse. The commanded curve has no such ripple.
- **Fix:** `ToolStream.bus_dt = 0.01`. While the descent streams alone on the bus, the world's ticker period is set to 10 ms, then put back. A 5-servo sync write is about 22 bytes, about 0.2 ms at 1 Mbaud.
- **Not checked on the real arm:** whether the PC loop holds 10 ms there, and how the real servo answers steps.
- `ref0_blue_ripple.png` shows blue's vy and vz both ways: ripple 1.41 -> 0.54 mm/s rms (vy) and 1.49 -> 0.50 (vz).

**All 363 pickups and 121 stacks, tool descent with the second look:**

| | before (second look) | + descent-keeping fallback | + 10 ms writes (final) |
|---|---|---|---|
| pickups ending in a full stall (fallback 2) | 117 decisions | 87 | 88 |
| stutter frames on those stalls | 33 | 17 | 16 |
| near-stops (active descent) | 550 | 515 | **440** |
| fast ripple in vz, median per descent (mm/s rms) | 1.97 | 1.97 | **0.75** |
| pickups with a stutter frame (frames) | 72 (97) | 75 (91) | 78 (105) |
| pickups with a z stall | 111 | 117 | 113 |
| grasps | 363/363 | 363 | 363 |
| stable placements | 360/363 | | **361/363** (misses: pillar 556 red, as always; pillar 535 red 9.7 mm, new) |
| placement offset median / p90 (mm) | 0.81 / 2.48 | | 0.79 / 2.61 |
| grab -> grasp median (mean), s | 6.16 (6.25) | 6.16 (6.26) | 6.16 (6.26) |
| full stack, paired against before | | | median 0.00 s, mean +0.11 s (faster in 13, slower in 22) |

**Reading the table:**
- **The stutter-frame count did not improve** (97 -> 105 frames). Against the before run, 25 pickups gained a stutter frame and 19 lost one, so at this level the count churns from run to run.
- **What the 105 line up with:**
  - 56 on aligned pickups, where the policy's target is still descending and no fallback is in use. Its z steps vary from decision to decision (for example 10, 4, 8 mm), so the hand's speed dips between them.
  - 16 on full stalls and 15 on the new fallback, both on unaligned pickups at the edge of reach.
  - 8 where the policy's own z pauses, 4 on z frozen, 4 on slowed/held ticks.
- **The generator and the bus are not behind them:** slowed and held ticks line up with only 4 frames.
- **What did improve:** near-stops (-20 %), the fast ripple (-62 %) and full stalls at the edge of reach (-27 % of decisions), with grasps unchanged and one more block placed.
- **Write rate tried down to 1 ms** (ref 0; ripple in vz, mm/s rms, for red, green, blue):
  - 20 ms: 1.73, 1.50, 1.64
  - 10 ms: 0.61, 0.73, 0.64
  - 5 ms: 0.52, 0.69, 0.58
  - 2 ms: 0.51, 0.66, 0.57
  - 1 ms: 0.50, 0.66, 0.57
  - Grasps, near-stops and stack time are the same at every rate.
  - From 2 ms down, each write moves the goal about one servo count (0.088 deg), so faster writes add nothing. What is left is slower motion the policy asks for.
- **2 ms chosen as the default (`ToolStream.bus_dt = 0.002`, 12-09).** The full benchmark was then re-run at 2 ms (`metrics_bus2.json`, `eval_bus2/`):

| | 10 ms | 2 ms (default) |
|---|---|---|
| fast ripple in vz, median (p90) per descent, mm/s rms | 0.75 (0.90) | **0.62 (0.81)** |
| near-stops | 440 | 430 |
| pickups with a stutter frame (frames) | 78 (105) | 71 (92) |
| pickups with a z stall | 113 | 117 |
| grasps | 363/363 | 363/363 |
| stable placements | 361/363 | 361/363 (same two scenes: pillar 535 red 9.0 mm, pillar 556 red 9.6 mm) |
| placement offset median / p90 (mm) | 0.79 / 2.61 | 0.76 / 2.53 |
| full stack | median 47.56 s | median 47.56 s; paired mean +0.03 s |
| slowed / held time, all 363 pickups | 0.51 / 0.34 s | 0.70 / 0.66 s (17 scenes, at the edge of reach) |

  The real bus and PC loop must keep a 2 ms rate; not checked on the arm.
- **Defaults:** `second_look`, `keep_descent` and `bus_dt = 0.002` are all on. Each can be switched off for paired replay (`skill=`, `tool=` in `pickup_trace.py` and `pickup_compare.py batch`, `skill=` in `xfer_eval.py`).

## What is still not smooth (not changed)

- **End of the descent, about 0.1 s before the close** (green 23.60 s, red 14.68 s):
  - The policy's last steps correct sideways in y while z keeps going down (green: y +4.6 then -2.1, -3.5 mm; z -5.4, -4.0, -4.8 mm).
  - In joint space that reverses the shoulder, elbow and pitch together. The ramp brings every reversing joint to rest at the boundary, so z stalls too: hand speed falls to about 22 mm/s.
  - Then `gs.stop()` jumps the goal to the last target and the servos catch up: about 67 mm/s for a moment, then stop.
  - I tried a smooth stop (finish the last cubic to rest instead of jumping). It only softened the final halt (red 2.28 -> 1.83 mm per frame) and did not remove the stall, so I left it out.
  - What would remove the stall: ramp the tool point (x, y, z, turn) instead of the joints and solve IK every 20 ms, as B's carries already do. A y reversal would then not stop z.
- **The blue pickup's long search** (31.5-34.2 s): without a lined outline the unaligned policy turns the wrist -75 deg and back +45 deg and re-centres. Its many near-stops are its own reversals, not the ramp.

## Files

- **Code** (`C:\dev\arm_v4\practice\vision_sim`, uncommitted):
  - `rl_test.py`: the fix (`GoalStream.first_carries`).
  - `pickup_trace.py` (new): the 2 ms recorder of the demo run.
  - `pickup_compare.py` (new): clips, plot, metrics, batch.
  - `xfer_eval.py`: `gs=` and `descent=` switches.
  - `rl_test.py` also: `ToolStream`, `set_descent`, `Skill.stream_space`.
  - `xfer.py`: the stream IK-gap fix (see the held-out replay).
- **Output** (`C:\dev\arm_v4\cad_v4\out\pickup\`):
  - clips: `ref0_hitch_before.mp4`, `ref0_pickup1_before_after.mp4` + `.png`, `ref0_pickup2_before_after.mp4` + `.png`;
  - recordings: `ref0_B_before.npz`, `ref0_B_after.npz` (+ `_frames\`);
  - `metrics.md`, `metrics.json`;
  - `eval\`, `eval2\`, `control\`, `eval_527\` (`results.jsonl`, `summary.md`); `eval.sh`, `eval2.sh`, `control.sh`;
  - `..\transfer\video\ref_ABC_after.mp4`: the three-way demo with the fix (B 44.6 s, C 43.2 s, A 56.2 s on the video clock; before: 45.2, 43.9, 56.2).

## Retraining the unaligned grab for less search wobble (12-09)

**The question.** When the wrist misses its first alignment, the unaligned grab (g12_640) can ask for a large turn and then turn back. The smooth ramp still carries out both turns. Can fine-tuning it with an action-change penalty fix that, without losing grasp accuracy?

**Training** (`rl_gpu.py`, GPU, each 30 min from g12_640; `smooth_train.sh`, `smooth_train.log`). The aligned policy and ToolStream stay fixed.
- **Hand response matched to the demo.** Fitted from the 2 ms run's 1919 decision pairs: the hand moves 0.77 of a new step plus 0.27 of the last move per decision. Servo lag is drawn from 0.15 to 0.35, against 0 to 0.35 before.
- **Wrong first estimates.** A quarter of starts are turned 15 to 40 deg off the block, so the policy must correct (`wrong=0.25`).
- **Grasp accuracy weighted up.** More reward is lost per mm off centre (`center=0.1`) and per degree of twist (`skewk=0.04`) at a good grab.
- **Action-change penalty.** `smooth` × sum((a_now − a_prev)²) over normalized x, y, z and turn. The close command and the first decision are left out. Weights tried: 0, 0.05 and 0.2 (`g12s_w0`, `g12s_lo`, `g12s_mid`).

**In the training world** (`rl_smooth_eval.py`; 20,000 scenes, half with a wrong first estimate; `smooth_gpu_eval.json`):

| | unaligned: won | turn per pickup | turn reversals | wrong start: won | turn | reversals | grasp off-centre / twist |
|---|---|---|---|---|---|---|---|
| g12_640 | 95.4 % | 107 deg | 1.01 | 77.8 % | 102 deg | 1.10 | 1.71 mm / 2.8 deg |
| weight 0 | 97.8 % | 78 | 0.59 | 96.4 % | 64 | 0.75 | 1.61 / 2.3 |
| weight 0.05 | 99.7 % | 71 | 0.65 | 98.8 % | 58 | 0.73 | 1.23 / 1.7 |
| weight 0.2 | 96.2 % | 68 | 0.25 | 96.2 % | 54 | 0.27 | 1.34 / 2.0 |

**In the MuJoCo stack demo** (41 scenes: ref 0, open 500-519, pillar 500-519; tool descent, 2 ms writes; `smooth_mj.sh`, `metrics_un_*.json`, `metrics_off_*.json`).
- Every pickup is done by the unaligned grab (`skill={"use_lined": false}`).
- A second set starts each pickup 25 deg off the block's turn (+, −, + by pickup; `start_off=25`).
- Turn reversals = direction changes in the requested turn during the descent. "Strict" = placed under 8 mm and 12 deg. Grab time is paired against g12_640.

| all unaligned | grasped | failed grabs | strict placed | stacks | wrist turn mean (p90) | reversals mean; pickups with 2+ | stutter pickups (frames) | grab time | twist at close median (p90) |
|---|---|---|---|---|---|---|---|---|---|
| g12_640 | 124/124 | 0 | 115 | 41/41 | 147 (162) | 2.88; 123 | 91 (148) | 6.98 s | 3.8 (15) |
| weight 0 | 114/131 | 17 | 76 | 27/41 | 114 (130) | 4.09; 131 | 65 (105) | −0.74 s | 15.4 (37) |
| weight 0.05 | 121/127 | 6 | 111 | 40/41 | 92 (104) | 2.46; 108 | 49 (67) | −1.16 s | 3.8 (28) |
| weight 0.2 | 131/137 | 6 | 127 | 36/41 | 90 (105) | **1.05; 17** | **27 (35)** | −0.35 s | 5.0 (23) |

| started 25 deg off | grasped | failed grabs | strict placed | stacks | wrist turn mean (p90) | reversals mean; pickups with 2+ | stutter pickups (frames) | grab time | twist at close median (p90) |
|---|---|---|---|---|---|---|---|---|---|
| g12_640 | 124/124 | 0 | 119 | 40/41 | 130 (168) | 2.55; 114 | 93 (158) | 7.88 s | 5.5 (14) |
| weight 0 | 115/134 | 19 | 87 | 30/41 | 93 (127) | 3.37; 105 | 65 (94) | −0.90 s | 13.1 (36) |
| weight 0.05 | 111/129 | 18 | 83 | 35/41 | 91 (116) | 2.02; 87 | 49 (69) | −0.93 s | 6.2 (37) |
| weight 0.2 | 126/131 | 5 | 107 | 40/41 | 86 (106) | **1.37; 43** | **30 (35)** | −0.41 s | 10.8 (30) |

**What it shows.**
- **The penalty does what was asked of it.** At weight 0.2:
  - repeated undoing nearly disappears (unaligned pickups with two or more turn reversals: 123 → 17);
  - the wrist turns 40 % less;
  - stutter pickups fall by 70 %.
  - Weight 0 also turns less, but reverses *more* (4.1 a pickup), so the penalty term is what removes the back-and-forth.
- **None can replace g12_640 yet: grasp accuracy regressed in MuJoCo, though not in the training world.**
  - The failed grabs all close at about 30 deg of twist. The fine-tunes stop turning early and close while still crooked.
  - In the training world the same policies close at 2 deg.
  - g12_640 never fails in MuJoCo; its long sweep (147 deg) is what makes it robust.
  - So the fine-tunes learned a turn cue that holds in the GPU world's box model but not with MuJoCo's camera and detector. Each training run saw more decisions than g12_640's whole training, which allows that over-fit.
- **Blue on ref 0** (`ref0_pickup3_smooth_policies.mp4`):
  - g12_640: 143 deg turned, 2 reversals, 6.3 s;
  - weight 0.2: 98 deg turned, 1 reversal, 4.9 s;
  - all four grasp it, but weight 0 closes at +34 deg.
- **Green-style hitch, checked first on the current ref 0 replay.** The raw policy Z steps are 9.9, 9.8, 5.2, 3.9 and 4.6 mm; accepted equals raw at every decision, with no fallback. The policy (there the aligned one) slows Z itself, so this is not a controller patch.

**Not done.** The default demo with these fine-tunes as the fallback grab after a failed alignment has not been run. No policy default is changed: g12_640 stays.

**Next, if pursued.**
1. Measure how MuJoCo's detector box changes with twist, and fit or widen the GPU world's box model to it.
2. Gate the reward so a crooked close costs as it does in MuJoCo.
3. Fine-tune for less time (5 to 10 min) at weight 0.2, then re-check on these same 41 scenes.

### Round 2: what MuJoCo did differently, and the fix (12-09)

**Looking for the gap** (`box_fit.py`; 80 runs on new scenes open/pillar 600-609, 2,356 decisions logged with the truth):
- **Box model: matches.** For the same geometry, the GPU world's box agrees with MuJoCo's detector to a few pixels in width, height and aspect at every height and twist.
  - Along MuJoCo's own pickups, swapping in the GPU world's boxes leaves the policy's turn and close commands unchanged (close > 0 at twist over 16 deg, z 30-50 mm: 85 % with MuJoCo boxes, 88 % with GPU boxes).
  - The centre does differ by 10-14 px rms (up to 25-30 px in single frames), and the policy reacts to that.
- **The first decision was blind: a real mismatch.** The skill made its first decision with no box yet: 8 frames of "nothing seen". The GPU world always starts with a box from a picture already taken.
  - Replayed in the GPU world from the logged starts, a blind first decision takes g12_640 from 16 to 23 decisions; MuJoCo took 25.
  - So the long search, including the first wrong-way turn, comes from acting on no picture.
- **Fix:** `Skill.first_look` takes one picture before the first decision (0.12 s), so MuJoCo starts as training does. It is a test switch for now, off by default.
- **New fine-tune** (`g12s_mid10`): weight 0.2, 10 min, twice the twist cost (`skewk=0.08`), camera-mount and tool-point errors × 2 (`widen=2`), 30 % blind starts (`blind=0.3`).

**The same 41 scenes with the first look** (`metrics_*_fl_*.json`). Pickup counts include retries after a failed grab.

| all unaligned | failed grabs | strict placed | stacks | wrist turn mean | reversals; 2+ | stutter pickups | near-stops | grab time | twist at close median (p90) |
|---|---|---|---|---|---|---|---|---|---|
| g12_640, blind first decision (round 1) | 0 | 115/124 | 41 | 147 | 2.88; 123 | 91 | 797 | 6.98 s | 3.8 (15) |
| g12_640 + first look | 3 | 115/124 | 40 | 103 | 1.27; 19 | 16 | 377 | 6.29 s | 3.2 (14) |
| weight 0.05 + first look | 3 | **120/124** | 40 | 65 | 0.92; 18 | 6 | 203 | **5.46 s** | **1.1 (3.2)** |
| weight 0.2 + first look | 4 | 119/126 | 38 | **63** | **0.65; 7** | 7 | **120** | 5.75 s | 2.0 (6.4) |
| weight 0.2, 10 min, wider + first look | **0** | 116/124 | 40 | 98 | 1.06; 5 | 15 | 314 | 6.23 s | 2.3 (6.6) |

| started 25 deg off | failed grabs | strict placed | stacks | wrist turn mean | reversals; 2+ | stutter pickups | near-stops | grab time | twist at close median (p90) |
|---|---|---|---|---|---|---|---|---|---|
| g12_640, blind (round 1) | 0 | 119/124 | 40 | 130 | 2.55; 114 | 93 | 715 | 7.88 s | 5.5 (14) |
| g12_640 + first look | 6 | 96/125 | 39 | 83 | 1.28; 24 | 15 | 315 | 7.35 s | 4.9 (24) |
| weight 0.05 + first look | 1 | **123/124** | **41** | 53 | 0.90; 19 | 5 | 172 | 6.49 s | 1.8 (8.3) |
| weight 0.2 + first look | 1 | **123/124** | **41** | **50** | **0.52; 2** | **3** | **88** | 6.46 s | 2.7 (6.5) |
| weight 0.2, 10 min, wider + first look | **0** | 118/123 | **41** | 76 | 0.85; 9 | 11 | 238 | 6.88 s | 2.4 (6.7) |

- **Which failures are common to every policy.** Pillar 504's knocked-off block (64 mm) happens for every policy, and pillar 519 fails for every fine-tune when all pickups are unaligned. Most of g12_640's "not strict" placements are 8-10 mm, just over the limit.
- **With the first look, the round 1 fine-tunes are the best:** fewer reversals, less stutter and straighter closes than g12_640.
  - The crooked closes that failed round 1 were caused by the blind start, not by the box model.
  - The wider 10-min fine-tune never fails a grab, but it is less smooth: it stays closer to g12_640.

**The normal stack demo, all 121 stacks** (second look, aligned policy, unaligned grab only after a failed alignment; `metrics_fl.json`, `metrics_fl_lo.json`):

| | failed grabs | strict placed | stacks | stutter pickups (frames) | near-stops | unaligned pickups: wrist turn, reversals, stutter | median stack |
|---|---|---|---|---|---|---|---|
| now (2 ms defaults) | 0 | 355/363 | 121/121 | 71 (92) | 430 | 43: 150 deg, 2.58, 31 | 47.56 s |
| + first look | 0 | 358/366 | 121/121 | 16 (17) | 129 | 40: 103 deg, 1.12, 14 | 47.25 s (paired −0.13) |
| + first look + weight 0.05 as the unaligned grab | 0 | 358/366 | 121/121 | **3 (3)** | **69** | 40: **56 deg**, 1.20, **0** | **46.60 s (paired −0.32)** |

- **The first look also helps the aligned policy.** It too was making its first decision blind; that explains most of the stutter that the green-style hitch analysis found in aligned pickups.
- **Now the defaults (12-09).**
  - `Skill.first_look = True`.
  - `rl_test.UNALIGNED = {"g12_640": "g12s_lo"}`: the demo (`tasks.py`, `xfer.py`) keeps g12_640's aligned policy and uses g12s_lo as the unaligned grab. `Skill.unaligned_policy` still overrides it for tests.
  - Ref 0 at the defaults reproduces the tested run sample for sample.
  - Clip: `ref0_pickup3_first_look.mp4`.
- **121-stack benchmark at the new defaults** (`xfer_eval.py`, `eval_newdef/`), against the 2 ms run:
  - all 121 stacks good;
  - **362/363 placed** (before 361; the one miss is pillar 530 red);
  - placement offset median 0.71 mm, p90 1.98 (before 0.76 / 2.53);
  - median stack 46.60 s (before 47.56; paired mean −0.32 s).
