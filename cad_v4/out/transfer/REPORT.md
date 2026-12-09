# Faster block stacking in the simulator: A (original) vs B (direct scripted) vs C (learned transfer)

Simulation only. Nothing is committed or pushed. The default controller (`tasks.Builder`, A) is unchanged.

## Recommendation

1. **Take B, the direct scripted transfer and return.** It saves **13.5 s per three-block stack** (median, IQR 10.9 to 15.9; 60.2 s down to 46.8 s, -22 %). Placements stay at 183/183, with no contacts and no drops on the 61 held-out stacks. Almost all of the gain comes from dropping two detours. The neutral fold-over on loaded moves costs 5.6 s per carry against 2.0 s. The park-and-look between blocks costs 6.3 s of empty time against 2.9 s.
2. **Do not adopt the learned transfer, C.** C is reliable: 183/183, no learned fallbacks, and no failure that B's own path does not also make. It also learned sensible obstacle-dependent clearance. But its 1.8 s per stack over B comes from turning its joints faster than B allows itself: a median of 276 deg/s and peaks of 414, against B's 110 deg/s convention. Give B the same allowance (B400: loaded joint cap 400 deg/s, nothing else changed) and **B400 beats C** by 0.2 s per stack, faster in 60 of 61 paired stacks. That is with no network, no training, and the same reliability. The learned controller did not earn its complexity.
3. **The speed allowance is a hardware question, not a sim question.** The sim limits joint speed only through the motor back-EMF model. Raising the loaded cap (B280/B400) saves another 1.8 to 2.0 s per stack in simulation. Before using it on the arm, check what the shoulder pair and elbow actually do at 7.2 V with a block in hand.
4. I left A as the default. B relies on the A010 obstacle map and the wrist check, and neither has run on the arm. To try B, use `xfer.DirectBuilder` where `tasks.Builder` is used, or `xfer.run_stack(..., variant="B")`.

## Results: held-out stacks (seeds 500-529, never used for tuning or training)

30 open tables + 30 pillar tables (the pillar stands across one of the two longer carries) + the reference table (red -35 deg, seed 0). Every variant ran on the same 61 scenes. A placement counts only if it is stable 0.6 s after release: upright, on target, and nothing else moved.

| variant | stable placements | full stacks | median loaded s | median empty s | median stack s | fell / crash / timeout | fallbacks (planner / check / recover / learned) | contacts in carry | median loaded travel mm | median max carry height mm |
|---|---|---|---|---|---|---|---|---|---|---|
| A original | 183/183 | 61/61 | 5.60 | 6.28 | 60.2 | 0/0/0 | 0/0/0/0 | 0 | 493 | 165 |
| B direct scripted | 183/183 | 61/61 | 1.97 | 2.92 | 46.8 | 0/0/0 | 103/6/0/0 | 0 | 150 | 55 |
| **C learned transfer + B's return** | 183/183 | 61/61 | 1.31 | 2.92 | 45.1 | 0/0/0 | 102/6/0/0 | 0 | 152 | 56 |
| *ablation:* C200 (C at 200 mm/s, `run_c`) | 183/183 | 61/61 | 1.53 | 2.92 | 45.7 | 0/0/0 | 102/6/0/0 | 0 | 156 | 55 |
| *ablation:* B280 (loaded joint cap 280 deg/s) | 183/183 | 61/61 | 1.33 | 2.92 | 45.2 | 0/0/0 | 103/6/0/0 | 0 | 151 | 55 |
| *ablation:* B400 (loaded joint cap 400 deg/s) | 183/183 | 61/61 | 1.23 | 2.92 | 44.9 | 0/0/0 | 103/6/0/0 | 0 | 151 | 55 |

Split by table type (median stack s / median loaded s):

| variant | open (30) | pillar (30) | ref |
|---|---|---|---|
| A | 57.6 / 2.09 | 66.5 / 5.74 | 58.3 / 2.04 |
| B | 46.1 / 1.77 | 48.4 / 2.10 | 47.3 / 1.81 |
| C | 44.3 / 1.25 | 46.1 / 1.37 | 45.9 / 1.37 |
| B400 | 44.2 / 1.23 | 45.9 / 1.25 | 45.8 / 1.23 |

Paired savings per stack (median, IQR):

- A - B: **13.5 s** (10.9 to 15.9); loaded time 7.41 s. B is faster in 60/61 stacks.
- A - C: 15.7 s (12.6 to 18.1). C is faster in 60/61.
- B - C: 1.8 s (1.6 to 2.1). C is faster in 61/61.
- **B400 - C: -0.2 s (-0.2 to -0.1). C is faster in only 1/61.**
- B280 - C: 0.1 s. C is faster in 55/61, but C turns its joints faster than 280 deg/s.

What the columns mean:

- **Loaded** runs from grasp confirmed to release. **Empty** runs from release to the next grab's start pose.
- **Planner fallbacks** are empty moves that start from a tilted camera pose (survey or close look), which B's gripper-down planner hands back to the original travel. In 4 traced stacks, all 13 were this case; none was a loaded carry. A stack also has about 2 per pillar scene from close looks.
- **Check fallbacks** are wrist checks that fell back to an A010 look.
- **Learned fallbacks** count times C did not reach the pre-place point and B's planner finished the move. There were none.

Measured peak joint speed during loaded carries, 6 stacks each: B median 116 deg/s (max 132), C200 235 (358), C 276 (414).

## Robustness (seeds 500-504, open + pillar = 10 stacks each; one change at a time, unknown to the controller)

| change | A stacks / placements / median s | B | B400 | C |
|---|---|---|---|---|
| none (the same 10 scenes, from above) | 10/10 | 10/10 | 10/10 | 10/10 |
| grip friction x0.6 (blocks and finger pads) | 10/10, 30/30, 62.1 | 10/10, 30/30, 47.3 | 10/10, 30/30, 45.3 | 10/10, 30/30, 45.5 |
| block mass x1.6 | 10/10, 30/30, 62.7 | 10/10, 30/30, 47.3 | 10/10, 30/30, 45.3 | 10/10, 30/30, 45.5 |
| servo stiffness x0.75 | 10/10, 30/30, 61.8 | 10/10, 30/30, 46.7 | 10/10, 30/30, 44.8 | 10/10, 30/30, 45.0 |
| hidden calibration errors x1.6 | 9/10, 22/29, 66.9 | 8/10, 23/27, 49.5 | 8/10, 23/27, 46.9 | 8/10, 23/27, 46.7 |

The calibration case fails on the same two scenes for B, B400 and C (open 503, pillar 500). Both failures happen in the pickup and vision part (grab offsets), not in the transfer.

## Can it learn when to carry directly vs lift higher? (matched pair: pillar scene 503, pillar 20 mm vs 60 mm, everything else identical)

![pair](pair/pair_503.png)

Yes, in a modest way:

- With the 20 mm pillar, C ramps straight toward the pre-place height.
- With the 60 mm pillar, C starts climbing at once and passes about 18 mm over it. B passes about 10 mm over, with a sharp climb right before the pillar.
- C's loaded time is the same in both (1.39 s). B's grows from 2.05 to 2.43 s, because its timing has to slow for the corner.
- A goes up to its neutral pose (about 165 mm) either way, taking 6.2 s.

In most scenes the destination height (the top of the stack) sets the carry height more than the pillar does.

## Videos and plots

- `video/pillar_503_ABC.mp4`: the obstructed case. One clock, A | B | C side by side; the strip under each panel shows grab, loaded, looking and empty time.
- `video/ref_ABC.mp4`: the reference table (red -35 deg, seed 0). On the video clock A takes 56.2 s, B 45.2 s and C 43.9 s. That clock starts at the first frame, about 2 s after the stack timer the tables use.
- `video/learned_failure.mp4`: C's validation failure (pillar scene 402: the carried block touches the pillar), next to B's planned path from the same restored state. B's path touches it too. Of the 298 validation states there is no failure that C makes and B's path does not.
- `run_c36/curves.png`: training curves. Placement holds at the demonstrations' level throughout. Transfer-to-placed time falls from 3.53 s to 3.32 s within about 5,000 episodes, then stays flat.
- `pair/pair_503.png`: the matched pair (above).

## Where the original sequence loses time (the "neutral detours")

- **Loaded:** `brain.Arm.travel` (brain.py:156) checks the straight joint move and an up-across-down move with `path_clear`, which interpolates in joint space and is conservative near the stack. When both fail, it calls `Arm.fold_over` (brain.py:102). That runs `Arm.up` (brain.py:94): shoulder 90, elbow -90, pitch 0. So the block rises to about 165 mm, swings over and comes down: 5.6 s per carry on the pillar tables.
- **Empty:** `tasks.Builder.stack` -> `height_at` (tasks.py:252) -> `Arm.find` (brain.py:206) -> `Arm.park` (brain.py:108) parks the arm at PARK between blocks so the overhead A010 can see the stack. This has a real purpose: the A010 sees the arm. B keeps the purpose in a cheaper form. It checks the placed block with the wrist camera (`DirectBuilder.wrist_sees_it`), and parks for an A010 look only for the final check and before choosing a staging spot.

## What B does (`xfer.DirectBuilder`)

- **Plan** (`plan`): the tool point goes in a straight line in xy. Its height is the higher of a linear ramp and what the A010 map needs along the line (`need`: tallest point within reach of the line + the block hanging below + 10 mm margin; 3 mm right over the start and goal). Dips are filled so it never climbs and falls back, then the profile is smoothed upward, with vertical legs if an end is too low.
- **Stream** (`stream`): IK every 20 ms with gravity help, one minimum-jerk timing over the whole path. The time is the shorter of two schedules: one in path length, capped by the fastest joint; and one where each stretch is timed by whatever limits it (300 mm/s or 110 deg/s). The second schedule fixed a 4.1 s carry over a 60 mm pillar, now 2.4 s.
- Then it **settles** and puts the block down with the original put (holding check, controlled descent, release, lift).
- The empty return goes straight to the next grab's start pose (z 71 over the block, the learned grab's entry condition).

## What C learns (`xfer_learn.py`)

- **Task:** starts after the learned grab and its lift check. The policy drives the loaded transfer to the pre-place pose. The episode ends after the scripted descent, release, lift and a 0.6 s stability check.
- **Start states:** 1,794 post-grasp training states and 298 validation states, saved from B's own stacks on train seeds 100-399 and validation seeds 400-449. Each holds the physics state, the servo bus, the hidden-error random state and what the controller knows. Restoring one and holding still for 0.24 s moves the cube in the hand by 0.01 mm: no teleport, no drop.
- **Action** (8 Hz, every 0.12 s, the same as the learned grab): two numbers in [-1, 1].
  - Progress along the straight line from the lift-check point to the pre-place point: x 36 mm, and it may go back.
  - Tool-point height: x 24 mm, within 33-140 mm.
  - Each decision becomes an IK pose (gripper down, wrist roll interpolated) that the speed-carrying goal ramp (`rl_test.GoalStream` "carry") sends 50 times a second.
- **Observation** (35 numbers, all available to the real controller; no physics truth):
  - progress share, distance left, total distance;
  - commanded height, and height relative to the pre-place point and to the start;
  - how far the hand (from servo angles and forward kinematics) trails the command, along the line and in height;
  - the last action and the step count;
  - at 12 points along the line, the clearance height the A010 map requires (relative to the commanded height), and each point's distance ahead.
- **Reward:**
  - -1 per second, including any settle and placement time beyond 2.4 s;
  - +1 per 40 mm closer;
  - +10 if placed;
  - -10 if it fails: touched anything, knocked anything, misplaced, or did not arrive within 30 decisions (3.6 s).
- **Anti-exploit:** success is judged on the physics truth.
  - The episode ends at the first contact between the arm or carried block and anything else, including dragging along the table.
  - "Knocked" means another block moved more than 3 mm or tipped over compared with the start.
  - The placement must be upright, |dz| < 2.5 mm, within 8 mm of the block below, twist < 12 deg, and within 15 mm of the destination.
  - The descent and release are scripted, so the policy cannot skip them.
- **Training:**
  - Behaviour cloning on the 1,760 successful stepped demonstrations of B's planned path (400 epochs).
  - Then PPO with a cloning term that fades out: 264 episodes per iteration, 149 iterations, about 39,000 episodes, about 1 h. The learner ran on the RX 9070 (ROCm torch in the Unsloth python); 11 MuJoCo worker processes ran the episodes.
  - The best checkpoint was chosen on validation: placed share first, then time.
- **Earlier run `run_c`:** 24/16 mm steps (200 mm/s), 60 iterations. That policy sat at its speed limit 93 % of the time. So I gave C the same 300 mm/s peak as B, which became `run_c36`, and that is what the main table calls C.

## Things I fixed along the way (each would have biased the comparison)

- **Pillar placement:** pillars beside a block broke the wrist camera's pickups, and that showed up as 90 s "transfers". Pillars are now at least 74 mm from every block and on one of the two longer carries. This was fixed before any held-out run.
- **B's staging look:** B now parks before it (the A010 was mapping the arm as an obstacle).
- **B's stream timing:** see above. B was re-evaluated after each change, and all B rows are from the final code.
- **Episode check:** the tall pillar never reads "upright", so the first training run (`run_main`, stopped after 5 iterations) counted it as knocked over. Fixed; training restarted.
- **Robustness setup:** `mj_setConst` reset the blocks to the model's default positions. Friction now scales the finger pads too, because contact friction takes the larger of the two surfaces. The first two robustness batches (`robust_*`, and friction in `robust2_*`) are invalid and kept only as a record. The valid ones are `robust2_mass/kp/level` and `robust3_friction`.

## Files (all in `C:\dev\arm_v4\practice\vision_sim`, uncommitted)

**New:**

| file | purpose |
|---|---|
| `xfer.py` | scenes and seed splits, `DirectBuilder` (B), perturbations, `run_stack` |
| `xfer_eval.py` | paired evaluation (resumable `results.jsonl`, summary tables) |
| `xfer_trace.py` | phase timeline of one stack |
| `xfer_learn.py` | C (`LearnedBuilder`), environment, state collection, worker |
| `xfer_train.py` | cloning + PPO learner |
| `xfer_wire.py` | pipe framing between learner and workers |
| `xfer_video.py` | three-way video |
| `xfer_pair.py` | matched pair |
| `xfer_curves.py` | training curves |
| `xfer_failure.py` | failure clip |

**Changed:**

| file | change |
|---|---|
| `world.py` | grey pillar colour; `CLASSES` made explicit (red, green, blue) |
| `rl_test.py` | ramp fix from the earlier task; see below |

`tasks.Builder` and `brain.Arm`, the defaults, are untouched by this experiment.

## Paths (`C:\dev\arm_v4\cad_v4\out\transfer\`)

- `eval_final/` (all variants together), `eval_main/` (A, B, C), `eval_b280/`, `eval_b400/`, `eval_c200/`
- `robust2_*`, `robust3_friction_0.6/`
- `states/` (train.pkl, val.pkl)
- `run_c36/` (C: best.npz, best_it*.npz, latest.npz, latest.pt, curves, train.log), `run_c/` (C200), `run_main/` (the first try)
- `video/`, `pair/`

## Commands (from `C:\dev\arm_v4\practice\vision_sim`; MuJoCo python `C:\dev\arm_venv\Scripts\python.exe -B`, torch python: one with ROCm torch, run with `-B`)

```
# held-out evaluation (resumes; add  policy=<npz>  for another C,  set=LOADED_SPEED:400,VMAX:600 label=B400  for the ablation)
python xfer_eval.py A,B,C kinds=open,pillar seeds=500-529 out=eval_main cores=10
python xfer_eval.py A,B,C kinds=ref seeds=0 out=eval_main cores=3
python xfer_eval.py summary out=eval_final
# robustness (one change at a time)
python xfer_eval.py A,B,C kinds=open,pillar seeds=500-504 out=robust2_level_1.6 cores=10 perturb=level:1.6
# training states, then training (torch python), then curves
python xfer_learn.py collect split=train cores=10 ;  python xfer_learn.py collect split=val cores=10
<torch python> xfer_train.py out=run_c36 hours=2.75 workers=11 episodes=264 per_scene=4 s_step=36 z_step=24
python xfer_curves.py out=run_c36
# videos and plots
python xfer_video.py kind=pillar seed=503 name=pillar_503_ABC
python xfer_video.py kind=ref seed=0 name=ref_ABC
python xfer_pair.py seed=503 low=20 high=60 variants=A,B,C
python xfer_failure.py
```

---

## The earlier task: stop-start motion in the final approach (report owed)

- **Diagnosis:** `rl_test.GoalStream` ramped each 0.12 s policy decision with a minimum-jerk profile, which starts and ends at zero speed. Every decision brought the wrist to a near-stop, which showed in the 1.4-2.2 s window of the speed trace as repeated dips. It was not the policy or the servos.
- **Fix:** `rl_test.py`.
  - `GoalStream` gained a "carry" mode: a cubic Hermite from the current commanded position and velocity. Its time is the smoothed measured decision interval x 1.15. Its end speed is chosen to keep peak acceleration lowest, and is kept only when the next step continues in the same direction.
  - `Skill.stream_mode = "carry"` is the default.
  - `Skill.settle()` runs before the outline slide, because carry mode leaves the hand still trailing the goal and the slide was measuring too early.
  - `approach_compare.py` (new) is the measurement and clip tool.
- **Seed 0, red -35 deg, minjerk -> carry:**

| measure | minjerk | carry |
|---|---|---|
| pitch dips < 15 deg/s | 5 (0.18 s) | 0 (0.04 s) |
| gripper dips < 30 mm/s | 3 (0.13 s) | 1 (0.06 s) |
| pitch speed CV | 0.67 | 0.47 |
| pitch acceleration RMS | 1317 | 839 |
| contact time | 3.19 s | 3.30 s |
| worst pitch error | 3.3 deg | 2.9 deg |
| lifted | yes | yes |

  - Seeds 1-11 all lifted. Pitch dips went from 5 to 1-2, gripper dips from 4-5 to 1-2.
  - Job regression over 24 tables: unchanged. stack2 and stack3 24/24; the four across and away jobs 22/24, failing on the same two seeds as before.
- **Outputs:** `cad_v4/out/approach/approach_0.png`, `approach_0_realtime.mp4`, `approach_0_slow4x.mp4`.
- **Reproduce:** `python approach_compare.py seeds=0 cores=2` (add `,1,2,...` for more seeds).
