# Lesson 6: Put your IK into MuJoCo and test it

Do lesson 5 first (writing `ik.py` yourself). This lesson uses the same formulas.

MuJoCo is a physics simulator. Your formulas say where the arm *should* go. MuJoCo adds weight, motors and time, and shows where it *does* go.

## Setup (already done on this PC)

| What | Where |
|---|---|
| Python with MuJoCo 4.0.1 and CadQuery 2.8.0, the versions Duet used | `C:\dev\arm_venv` |
| The lesson programs | `Desktop\arm_practice\mujoco_lesson` |
| Duet's arm, which the lesson only reads | `Desktop\arm` |

Open PowerShell and go to the lesson folder once:

```powershell
cd "C:\path\to\arm\practice\mujoco_lesson"
```

Then every program runs the same way: `C:\dev\arm_venv\Scripts\python.exe` and the file name.

| If you see | Do this |
|---|---|
| `No module named 'mujoco'` | You used `py`. Use `C:\dev\arm_venv\Scripts\python.exe` instead |
| `can't open file ... No such file or directory` | You're in another folder. Run the `cd` command above again |
| `XML parse error ... Line number=11` | A typo in the model text. Count from the `<mujoco>` line: usually a missing quote or bracket |
| You edited a file and can't get it back | Copy that file from the `originals` folder over yours |

For each step: **read the file first, guess the result, then run it.**

---

## Step 1: A tiny arm you can read

```powershell
C:\dev\arm_venv\Scripts\python.exe step1_tiny_model.py
```

**What it does:** builds a three-link arm in MJCF, MuJoCo's own language, and compares MuJoCo's tip position with your `fk`.

**How to read the model:**
- `<body>` is a solid piece. A body *inside* another body rides on it, which is why the angles add up along the arm.
- `pos` is where the piece starts, measured from its parent. `pos="0.110 0 0"` is your L2, in **meters**.
- `<joint axis="0 -1 0">` is a hinge. The minus makes a positive angle tip up.
- `<site>` is a marker point. This one is the grip point.

**Two words you'll see everywhere:**
- `m` (the **model**): things that never change, such as lengths and masses.
- `d` (the **data**): the state right now, such as angles and speeds.
- `mj_forward(m, d)` means "I changed the angles, work everything out again". `mj_step(m, d)` means "move time forward a little".

**You should see:** a difference around `1.9e-13` mm (a 2 with twelve zeros in front, which is only rounding), and straight out = `[335. 0. 87.5]`.

**Try:** `0.110` appears twice. Change the one in `<body name="fore" pos="0.110 0 0">` to `0.111`, guess the error, and run it (you should get 1.0 mm and 336). Change it back, then do the same to the one in `fromto`. The tip doesn't move at all. Why? (One number says where the next piece *starts*, the other only shapes and weighs this piece.) Change it back.

## Step 2: Your IK on the real arm

First test the `ik.py` **you** wrote in lesson 5. If something is wrong, it says which step to look at:

```powershell
C:\dev\arm_venv\Scripts\python.exe check_my_ik.py
```

**You should see** `fk: correct`, `ik: correct on the lesson's targets`, 2,649 usable targets, and `Your IK works.` The other programs use a copy of the same formulas in `arm_math.py`, so they run even if yours isn't finished.

Then run the same test on that copy, with the interesting targets printed:

```powershell
C:\dev\arm_venv\Scripts\python.exe step2_real_model.py
```

**What it does:** loads the model Duet generated from the CAD, sets your IK's angles, and asks where the grip point landed. This is a real test, because the model comes from the CAD and not from your formulas.

**You should see:** `[120. 90. 20.]` for the first target, the limit problem at (200, 0, 20, 90), no reach at (300, 0, 20, 90), then 2,589 usable targets with only rounding errors.

**Notice `LIFT = 1.0` in `common.py`:** Duet's model measures height from under the base, and you measure from the table, 1 mm lower because of the foam tape under the base.

## Step 3: Gravity, three ways

```powershell
C:\dev\arm_venv\Scripts\python.exe step3_gravity.py
```

**What it does:** your hand sum (lesson 2), Duet's controller formula, and MuJoCo all calculate the torque that gravity puts on the joints.

| Arm straight out and level | Hand | Controller | MuJoCo |
|---|---|---|---|
| Shoulder (N·m) | 0.5588 | 0.5588 | 0.5590 |
| Elbow | | 0.2564 | 0.2565 |
| Wrist | | 0.0770 | 0.0771 |

That's 95 % of the rating for each shoulder servo at 6 V. Over 12,768 poses the controller and MuJoCo never differ by more than 0.0002 N·m.

## Step 4: Let it move, and watch it sag

```powershell
C:\dev\arm_venv\Scripts\python.exe step4_move.py
```

**What it does:** runs the arm in half-millisecond steps. At each step every servo pushes according to:

```text
torque = KP x (goal - angle) - KV x speed        KP = 8, KV = 0.13
```

**Why it sags:** to push, a servo needs a difference between the goal and its angle. Holding 0.28 N·m needs 0.28 / 8 = 0.035 rad = **2.0°** of sag.

**The cure:** ask for an angle that's too high by exactly that much. This is gravity feed-forward: `extra = gravity torque / (KP x number of servos)`.

| Target | Off by, no help | Off by, with help |
|---|---|---|
| 120, 90, 20, pitch 90 | 4.7 mm | 0.2 mm |
| 160, −120, 40, pitch 60 | 6.8 mm | 0.2 mm |
| 300, 0, 25, pitch 30 | 13.4 mm | 0.1 mm |

**Don't expect 0.1 mm for real.** Here the controller knows the exact weights and stiffness, because both sides use the same model. Your real servos will differ.

**Speed costs torque.** Moving to (300, 0, 25):

| Move time | Hardest shoulder servo | Peak current at 6 V |
|---|---|---|
| 1.2 s | 0.219 N·m | 0.77 A |
| 0.8 s | 0.287 N·m | 1.15 A |
| 0.5 s | 0.445 N·m | 2.25 A |
| 0.3 s | 0.700 N·m (the shoulder torque limit) | 4.32 A |

The rating is 0.294 N·m at 6 V, so 0.8 s just reaches it and 0.5 s goes well over it. (Per servo, with the 2:1 shoulder gear and no spring.)

**Watch it.** A window opens for about 8 seconds. Drag with the left mouse button to turn the view, and scroll to zoom:

```powershell
C:\dev\arm_venv\Scripts\python.exe watch_it.py 300 0 25 30
```

```powershell
C:\dev\arm_venv\Scripts\python.exe watch_it.py 300 0 25 30 sag
```

The picture `sag.png` shows both: left without help, right with it. The red ball is the target.

## Step 5: The other kind of IK (the Jacobian)

```powershell
C:\dev\arm_venv\Scripts\python.exe step5_jacobian_ik.py
```

**The idea:** you don't need a formula for the answer. You only need to know which way the tip moves when each joint turns a little. That table is the **Jacobian**:

```text
At (120, 90, 20), mm of tip movement per degree:
        yaw   shoulder  elbow   wrist
x     -1.571    0.984   2.290   1.745
y      2.094    0.738   1.718   1.309
z      0.000    2.618   1.607   0.000
```

**Check one by hand.** Yaw swings the tip around a circle of radius 150 mm, and one degree is π/180 rad, so the tip moves 150 × π/180 = 2.618 mm. Now √(1.571² + 2.094²) = 2.618. It matches.

**Why is the wrist's z zero?** The tool points straight down, so turning the wrist swings the tip sideways, not up.

**The loop:**
1. Work out how far off the tip is.
2. Use the Jacobian to pick joint changes that would cancel it.
3. Take that step, never more than 0.2 rad and never past a limit.
4. Repeat until the error is tiny.

**You should see** the error shrink from 12.5 mm to 0.8, then 0.007, then 0.0001. On 500 random targets it found your formula's answer every time, usually in 8 tries.

**"Damped" least squares:** near a straight arm, the plain method asks for enormous joint changes. Damping keeps them small. Your formula is faster and exact. The Jacobian works on arms that have no formula.

## Step 6: Testing claims instead of believing them

```powershell
C:\dev\arm_venv\Scripts\python.exe step6_startup_tests.py
```

**What it does:** earlier, Claude read Duet's code and said some of it was wrong. This runs the real, unchanged `pairing.py` with a pretend USB adapter (`sim_bus.py`) that moves the MuJoCo arm. Test F uses Duet's own fake servos instead.

| Test | Claim from reading | What running it showed |
|---|---|---|
| A, B | `home` jumps 2° at the shoulder, so it's a safety bug | **Misleading.** The goal jumps 2.0°, but the arm strays at most 0.3° from its path, because the jump carries the arm's weight. Without it the arm drops 2.7°. Fading it in over 0.5 s, the obvious fix, still drops 2.3°. **But this assumes the servo stiffness is 8.** If yours is 5 or 20, the arm strays up to 1.8°, and at 20 the help does more harm than good. Measure it first (lesson 10). |
| C | A joint past its limit gets snapped back | **True.** 10° past the limit gives a 10° jump at 170 to 311°/s. A normal ramp in the same runs peaks at 68 to 80. |
| D | Faults go unseen during a move | **True.** No replies were read, and the arm was driven for another 1.48 s with the fault on. |
| E | Torque off lets the arm drop | **True, and fast, from the home pose too.** Cutting power to every servo brings the grip point within 15 mm of the table in 0.22 s from home (1.4 m/s), 0.18 s reaching out (1.7 m/s) and 0.12 s from level (1.2 m/s). Parked low, 30 mm up, it falls at 0.4 m/s. |
| F | A failed zero still changes the servo | **True.** And `home` accepts the pair up to 8 counts (0.7°) apart, which puts 0.049 N·m extra on one servo. From 9 counts it refuses. |
| G | Typed-in lengths go stale | **True.** A 5 mm change in the arm makes the tip miss by 5.0 mm while IK still says "ok". |
| H | The supply can be overloaded | **Only in a bad jam.** Moves peak at 3.5 A at 7.2 V. Five stalled servos use all of the 5 A adapter, and six go over both the adapter and the 8 A buck (assuming 90 % efficiency). |

**Two things to take from this:**
- **Test A is the lesson.** The code reading was right about the number and wrong about what it meant. The "fix" would have made things worse. Then the correction itself turned out to depend on a number nobody has measured.
- **Test E changes the safety advice.** Cutting power, E-stop included, makes the arm *fall*, **even from the upright home pose** (Claude first said home was safer, then tested it and it isn't). Keep hands and face out of the arm's whole reach, put foam under it, and before you switch off, lower the gripper to just above the foam so it has nowhere to fall.

---

## What Claude ran, step by step

1. **Looked first.** Found that Windows Python had no MuJoCo, that `uv` already had Duet's exact Python 3.13.18, and which versions Duet had used.
2. **Made a separate environment** in `C:\dev\arm_venv`, so your normal Python and the duck project stay the same.
3. **Copied the repo** with `git archive 82b3bed` into `C:\dev\arm_check`, so reruns can't overwrite your files.
4. **Ran the pairing tests**, including the gravity one that was skipped before. Duet's test saves to `/tmp`, so only that path was redirected.
5. **Rebuilt everything in Duet's order:** CAD meshes, STL and STEP files, MuJoCo model, torque, motion, tipping, grasp, cameras, joint ranges, screw holes, then the build-guide checker.
6. **Compared** every saved number with Duet's.
7. **Wrote steps 1 to 5 and `check_my_ik.py`** and checked each against something independent.
8. **Wrote step 6**, saw that the first version of some tests was misleading, and tightened them: compared with the planned ramp, added a slow adapter, tried the "obvious fix", and gave test F a realistic start.
9. **Did a full dry run** in plain PowerShell: every command, every exercise, and the likely mistakes, on throwaway copies. That caught the wrong safety advice, the step 1 exercise, and three problems in `watch_it.py`, now fixed.

### Does Duet's work reproduce on this PC?

| Piece | Result |
|---|---|
| Pairing tests | All 6 pass. Gravity is within 0.1 % of MuJoCo (the limit is 10 %) |
| Link masses, motion, cameras, joint ranges, part info, screw holes, grasp animation | Every number identical |
| Print files (23 STL) | Same size and volume. The bytes differ, so the triangles are arranged differently |
| Torque | All torques identical. 8 entries differ in *which* pose ties for the worst |
| Cube grab | 4 numbers differ in the last digit, only in the test that's meant to fail (friction 0.04) |
| Tipping and sliding | 54 of 649 values differ. **One verdict changed**, below |
| Build guide data | `guide.json` identical. The part meshes have the same points, with some triangles arranged differently |
| Guide page math (Node) | 3,072 samples, no mismatches, worst difference 0.00008 |
| Guide checker | "No problems found", both without pictures and in the full run that draws every step |

Of 186 yes/no verdicts, 185 match. The one that changed: the base block **printed at 30 % and standing on bare plastic**, 0.5 s moves. Duet's run said it stays put. Here it slid 0.3 mm and twisted 0.36°. Sliding contacts are very sensitive to tiny differences, so treat that case as too close to call.

**What matters for your print (v2 base, checked again after the redesign):** the base is a flat 5 mm plate with a 12 mm rear bar, about 530 g printed, 900 g with the arm's base side. For the 300 mm swing in 0.8 s, with the arm parts at 50 %:

| Base on the desk | Slides | Twists |
|---|---|---|
| Foam tape pads or screws (fixed base) | 0 | 0 |
| Rubber mat (friction 0.6) | 32 mm | 14° |
| Bare PLA (friction 0.3) | 105 mm | 60° |

So tape it down. Free-standing it only stays put if the swing takes 1.2 s or more on bare PLA (1.0 s on a mat). It does not tip over at 1.0 s or slower, with 50 g in the gripper.

### Still not tested

- **Anything on real hardware:** servo sizes, directions, stiffness, the load sign, real friction, the real buck and adapter. The simulation uses Duet's numbers, so it can't tell you whether they're right.
- **The software guide's own tests.** They need pyserial and OpenCV, and they're for a different example arm. Its MuJoCo demo does run.
- **The real fall speed in test E.** An unpowered gearbox may resist more than the model, so the real arm may fall more slowly.

---

## Your turn

1. Run steps 1 to 5. Which two things make the (300, 0, 25) target sag the most: weight, distance or both? Use the gravity formula to explain.
2. (Copies of every file are in `originals`, in case an edit goes wrong.) In `step4_move.py`, change `payload=0.0` to `payload=0.05`, so the arm carries 50 g. Guess what happens to (300, 0, 25, 30) *with* gravity help, then run it. The answer may surprise you: which line lets the help know about the extra weight? Then give the help its own model that doesn't know: add `mg = S.load(payload=0.0)`, make `dg` with `mujoco.MjData(mg)`, use `mg` inside `gravity_torques`, and run it again. Change everything back afterward.
3. Work out by hand how far yaw moves the tip per degree at (300, 0, 25), then check it. Make a file `my_jacobian.py` in the same folder with these three lines, and run it. Your number is in the yaw column:

   ```python
   from step5_jacobian_ik import *
   J = jacobian(np.radians(ik(300, 0, 25, 30)))
   print(np.round(J*math.pi/180, 3))
   ```
4. Test D says faults go unseen. Test E says torque off makes the arm fall. **What should the program do when a servo reports overload in the middle of a move?** There's no single right answer, and you'll need one in lesson 9.
