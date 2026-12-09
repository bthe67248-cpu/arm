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
