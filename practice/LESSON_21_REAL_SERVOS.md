# Lesson 21: Real servo numbers, current limits, and an arm that calibrates itself

```powershell
cd "C:\path\to\arm\practice\vision_sim"
```

## "Can't I just use the maker's and XGO's numbers?"

**Mostly yes.** You don't have to hang weights on it. But using them showed that my simulation had been wrong.

| Number | From the maker | From XGO | What I had used |
|---|---|---|---|
| motor (KT, resistance) | 0.735 N·m/A, about 3.7 Ω | 0.624, 4.91 Ω (a second fit: 0.590, 3.87) | XGO's |
| stiffness | not given | about **0.84** N·m per radian at `P = 5` and 6.0 V | **8**, which is `P = 48` |
| friction | not given | yes, and it's big | almost none |
| gear play | 0.5° or less | trains with 3° | none |
| current limit | stall 1.6 A at 6 V | protection at 2 A | none |

Two things follow:
1. **`P` decides the stiffness.** XGO sets its duck to `P = 5`. With that, my old programs did **0 of 24** podium jobs and pushed the fingers into the table. Now the program reads `P` and the voltage, and sets `P` to about 48 until the power goes off.
2. **The gears stick.** The arm stops up to 1° early. That was missing from every simulation before this lesson.

XGO's numbers: Luwu Dynamics, `xgoduck_rl`, files `1910_m6.json`. The friction model is BAM M6 (Rhoban).

## What if those numbers are wrong for your servos?

The calibrated arm, 16 podium jobs each, with a number changed that it doesn't know about:

| Changed | Result |
|---|---|
| stiffness 40 % lower | 16 of 16 |
| stiffness 60 % higher | 16 of 16 |
| gear play 3° (six times the maker's) | 16 of 16 |
| friction 1.5 times | 8 of 8 |
| **friction 2 times** | **4 of 16**: at your current limits it can't lift itself back up |
| friction 2 times, 1.2 A allowed | 8 of 8 |

So the only number worth a test is friction, and the arm does that itself: `run_pc.py COM5 weigh` (two small moves, its own weight tells).

## Your current limits

Your chat of 28 November: DPS-150 at **6.0 V**, **0.6 A per servo**, **5.0 A** for everything. My simulations had none of that.

| Limit, holding a 28 g trophy | What happens |
|---|---|
| 0.6 A everywhere | reaches down, then **can't get back up** from farther out |
| 0.8 A shoulder, 0.75 A elbow, 0.6 A the rest | worked with the v2 arm (spring, no gear). v3 has the 2:1 shoulder and no spring: its limit is the 0.7 N m torque limit, 1.12 A in the sim, not re-trained or confirmed on the real servos |

In the simulation the supply never gave more than **2.1 A**: at part power a servo takes less from the supply than flows in its motor. One thing nobody has published is whether this servo *obeys* the limit register, so test that on one servo first (`bench.py`, in FIRST_POWER_UP). As a second layer the program reads every servo's current and stops if it's too high.

## A joint that can't keep up

Coming up from fully stretched, the shoulder hit its limit and fell behind, while the wrist swung down on schedule. The arm left the path that had been checked, and the fingers came down to the table. Now every move **waits for its slowest joint**, and stops with `cannot follow` after 2.5 s.

## The arm calibrates itself

One trophy on the bare table (no podium yet). It looks at it from many poses, carries it to four other spots by itself, and touches the table with closed fingers. About 12 minutes.

```powershell
C:\dev\arm_venv\Scripts\python.exe calib_test.py 6
```

Only one set of small errors makes all the pictures agree: joint zeros, how the camera was screwed on, its lens, the sensors' wobble, bending parts, a table that isn't level.

| (12 arms with hidden errors) | before | after | worst |
|---|---|---|---|
| look at something, go above it | 2.4 mm | **0.3 mm** | 0.9 mm |
| height | 0.74 mm | **0.15 mm** | 0.4 mm |
| the A010's map of the table | 3.4 mm | 1.0 mm | 2.8 mm |
| joints zeroed about 1° wrong: go above it | 2.9 mm | 0.3 mm | 0.7 mm |

One servo step is 0.23 mm at that distance, so this is close to as good as these servos can do. With perfect looks the calibration itself is off by 0.07 mm: the rest is stopping exactly there.

**Why touch?** A camera that looks down is bad at heights. Pressing gently (3.7 N at most) until the joints stop tells the height to 0.07 mm, and how sticky the gears are doesn't matter, because the joint sensors are on the arm's side of the gears. Without touching, the height error is three times bigger.

**How it checks itself:** it solves the puzzle without some of the touches, and predicts those. If it can't (over 1 mm), it changes nothing and says so.

**What it can't find:** the yaw zero, because nothing on the table says where "straight ahead" is. The podium does: after the calibration the A010 measures where you put it (it needs to be within 16 mm), in the arm's own frame.

## Results

On arms nobody had tried anything on before, with bending parts, a tilted table, 6.0 V, the current limits and a podium put down by hand. 12 arms, all four jobs:

| | Worked | Typical miss | 19 of 20 within | Worst | Said "done" but wasn't |
|---|---|---|---|---|---|
| before this lesson | 46 of 48 | 4.1 mm | 7.8 mm | 8.5 mm | 0 |
| **calibrated** | **48 of 48** | **0.8 mm** | **2.1 mm** | **4.1 mm** | **0** |
| before, errors doubled | 22 of 48 | 5.5 mm | 9.5 mm | 10.4 mm | 17 |
| **calibrated, errors doubled** | **48 of 48** | **1.4 mm** | **2.9 mm** | **8.2 mm** | **0** |

("Before" got the right `P` and the current limits too: with `P = 5` nothing works at all. Each arm did all four jobs, so the 48 aren't fully independent.)

With normal errors the old arm already finished almost every job. What changed there is the accuracy. All 240 grabs worked the first time, and none needed the learned grab.

After that a few things were still fixed, so it was all confirmed on 16 more new arms: 32 of 32 (1.4 mm typical) and 32 of 32 with doubled errors (1.2 mm). And in real time through the PC link, with a calibration made through the link: 4 of 4 jobs, 1.4 to 2.7 mm.

Full CAD shapes, 12 jobs: no part went into a trophy, the podium, the base or the mast.

**Surprise:** on a calibrated arm the plain script beats the learned grab. If you know exactly where something is, you don't need a policy that copes with not knowing. The learned grab is now for what the script can't reach or missed.

## Training

| | What I did | Result |
|---|---|---|
| `grab4_a` | 60 min, 812 million decisions, with sticky gears | 84.1 → 85.3 %: nothing |
| `grab5_a` | 35 min, small errors, the grip has to be centered | kept the wrong checkpoint |
| `grab5_b` | the same, 45 min, and the mistakes below fixed | 90.4 % on 60,000 new tables, grip 1.9 → 1.3 mm off |

As the fallback for a calibrated arm, in the full physics: `grab5_b` needed **74** grabs for 72 trophies, the old one 118.

Sonnet agents (six in all) looked for errors. In the training, they found, and I checked:
- **More of the same was pointless:** a hand-written controller that is allowed to know everything wins only 91 % (and 3 to 4 % of the tables can't be won at all). The missing part is information, not practice.
- **The critic's gradient drowned the actor's:** they were clipped together.
- **I kept the checkpoint with the best score on always the same 4,000 tables**, and by win rate alone. That threw away the better grip.

## What else the agents found

- `--stiffness` was silently ignored.
- My fix against "pushing harder and harder" gave up before a sticking joint could break loose.
- `park` refused to move a **hot** servo: exactly when you need it.
- After Ctrl+C the self-test still drove home.
- Calibrating a second time would have spoiled the A010's map, because it built on the first one.
- An arm stretched too far can't lift itself back: such a position is refused now, before anything moves.
- The calibration could be fooled by anything I hadn't simulated: bending parts, a tilted table. Now both are in the world and in the puzzle.

**And three times the simulation itself was wrong**, not the arm: the fingers went through the table, my tilted table didn't tilt, and trophies slid down a 0.1° slope on their own (a MuJoCo quirk). *When a result surprises you, check the world before you change the robot.*

## Try it

```powershell
C:\dev\arm_venv\Scripts\python.exe test_real.py 2 hand
```

```powershell
cd "C:\path\to\arm\practice\pc_arm"
```

```powershell
C:\dev\arm_venv\Scripts\python.exe run_pc.py fake weigh
```

## Still not known

- Whether the HD1910 obeys register 48, and what happens when 44 to 47 are written as 0 (XGO does that, and its duck walks).
- How a trained Vision AI sees real trophies: here a color finder with 1 pixel of jitter stands in for it.
- How much printed parts really bend. The simulation uses up to 0.5° per N·m.
- 48 of 48 sounds like 100 %. It proves about 94 % or more, 19 times out of 20, and only for a world like the simulated one.

## Think about

1. Why does friction make the arm stop early, and why doesn't it disturb the touch?
2. The supply shows 2 A, but the motors together carry more. Where does the extra current come from?
3. Why can't the arm find its own yaw zero by looking at a trophy, however often it looks?
