# Test one servo before you build the arm

A small printed stand holds ONE servo, with a lever on its horn. With a kitchen scale, a caliper, a string and a weight you measure what the servo really does: how hard it pushes, what it holds, how fast it turns, how loose it is, and whether its size matches the drawings. A program (`bench.py`) does the timing and the sums, and at the end tells you in plain words if the servo is good enough for each joint.

**Tested on pretend hardware only.** The stand was checked on the computer (fit, print, strength, tipping). The program was run only against a pretend servo (`fake_usb.py bench`). Nobody has run any of it on a real HD1910M. Go slowly, stop if anything is different from what this page says.

## What you need

| | Qty | Note |
|---|---|---|
| Printed `stand_base` | 1 | 26 g |
| Printed `stand_lever` | 1 | 7.5 g |
| Printed `stand_gauge` | 1 | 1.7 g. Print this one first: it takes 5 minutes |
| M2×6 countersunk | 8 (12 if you use both walls) | the same screw as the arm. 4 hold the servo case, 4 hold the lever on the horn |
| Foam mounting tape, 1 mm | about 26 cm of the 25 mm wide tape per place the stand sits | the same tape as the arm (5 N/cm² pull-off). Do these tests BEFORE you build the arm: then the 1 m roll covers two places and the arm |
| One HD1910M servo with its horns, its power and the USB adapter | | the same as the arm's, set up as in `FIRST_POWER_UP.md` (6.0 V, 5 A limit) |

Nothing else to buy. Things most homes have: a kitchen scale that reads to 1 g and has a zero button, a caliper, thin string, a weight of 100 g to 1 kg (a water bottle, weighed on the scale), a pen, this page printed.

## Print

PLA, 0.2 mm layers, 3 walls, 30 % infill, **no supports**. The orientation in `out/parts_info.json`-style notes (`out/stand_parts_info.json`):

| Part | How it lies on the bed | Mass 30 % | Time (guess) |
|---|---|---|---|
| `stand_base` | floor down, as it stands | 26.3 g | 1.3 h |
| `stand_lever` | flat on the horn side (the thin pointer tail prints first) | 7.5 g | 0.4 h |
| `stand_gauge` | upside down | 1.7 g | 0.1 h |

All three together: 35.5 g, about 1.8 hours. The time is a rule of thumb (20 g an hour); there was no slicer on the computer. The repo's print check finds no overhang or bridge problem in any of the three.

## Put it together

1. **Try the gauge first** (no power, no stand). Lay `stand_gauge` on the servo's horn face with the horn through its big hole and the hook over the case end.

   ![the gauge on a servo](../out/renders/test_stand_gauge_on.png)

   It must drop on with a little play, sit flat, and not jam. This checks the one number nobody could read off a drawing: the horn axis is 9.5 mm from the case end. The gauge allows 0.3 mm. It also checks the case width. **If it jams or will not go on: stop.** Measure with the caliper (the `dims` test below) and tell whoever draws the arm: every link length depends on it.
2. Look at the base. The servo stands on its end between two walls, horn up, case end on the two small shelves, cable dropping between them.

   ![the base](../out/renders/test_stand_base_only.png)
3. Lower the servo in from above, horn on the side of the pointer scale (the half circle with the little notches). Four M2×6 countersunk screws go through the wall into the case holes on the horn side. Snug, not tight. If your four spare screws allow, put four more through the other wall.

   ![servo in the stand](../out/renders/test_stand_servo_only.png)
4. Put the lever on the horn: its flat face on the horn, the pointer tail to the scale. Four M2×6 countersunk on the 12 mm circle of the horn (any 4 of its 8 holes, evenly spread). Do the horn's own centre screw as in the arm. The lever's engagement in the horn is only about 2 mm: snug, not tight.
5. Turn the lever by hand with the power OFF to the lowest and highest point: it must clear the base and the pointer must pass over the notches (-15 to +40 degrees).

   ![the finished stand, horn side](../out/renders/test_stand_horn_side.png)

The lever has holes at **25, 50, 75 and 100 mm** from the axis (tie the string there), a ruler of little notches along its top edge, and a foot at 100 mm (the bump on the underside, for pushing on the scale).

### Where it stands (this matters)

The stand weighs about 55 g with the servo. **Without tape it tips over with only 5 g hanging on the 100 mm hole.** Always tape it. Two places:

- **Place A, flat on the table:** zero, dims, speed with no load, stall, backlash. Tape three pads under the floor (the rear, the middle and the front, 65 cm² in all). Table must be smooth and hard. Press for 30 seconds.

  ![stand from the side](../out/renders/test_stand_side.png)
- **Place B, at the table edge:** hold, and speed with a weight. Slide the stand so the front edge of the middle pad is exactly at the table edge (the front part sticks out over nothing). Tape the rear and middle pads, 35 cm². The weight hangs from the lever beyond the edge. Hold the weight with a hand under it for the first seconds.

How strong is it? At the table edge with 1 kg on the 100 mm hole, the rear tape carries 16 N and holds 78 N (safety 4.7: the arm's own rule is 3). On the scale, the tape peels at the edges first: at 1.18 N m the worst place is at 27 % of what the tape can take (safety 3.7); at 1.47 N m it is at safety 2.9 to 3.0, a little under the rule, so push only as far as the program asks. The tape alone is good for pushes up to about 1.5 N m; if you see a corner lift, stop.

The lever: 1 kg on the 100 mm hole bends it 0.5 mm (computer model) and the peak stress is at safety 3.5 (against the long-term limit of the plastic), 1.6 even with the sharpest corner counted. A full stall push of 1.18 N m bends it 0.6 mm at the foot (0.34 degrees) and is at safety 5.9 (13 with smoothing). The pointer is at the hub, so bending does not move its reading. 1 kg at 100 mm is the most the program lets you hang.

## Run the tests

Open a terminal in the `pc_arm` folder (see `FIRST_POWER_UP.md` for the Python path). Replace `COM5` with your port and `11` with the servo's number. If you want to try everything without a servo, start `python fake_usb.py bench` in one window and use `fake` instead of `COM5` in another.

Each test saves its numbers in `bench_results.json` (next to the program; add `out=FILE` to choose another). Nothing is ever written to the servo's permanent memory. If you press Ctrl+C the torque goes off (and a hanging weight falls, so take it off yourself first if you can).

Do them in this order. Write what it shows on the sheet at the end.

| # | Command | You do | It tells you |
|---|---|---|---|
| 1 | `python bench.py COM5 11 dims` | caliper readings, one by one (Enter skips one) | each size against the drawing, and which arm parts would be affected if one is too far off |
| 2 | `python bench.py COM5 11 zero` | stand in place A. Read the pointer when it holds still, say if it went up | where the printed scale's zero is. All later angles are the scale's |
| 3 | `python bench.py COM5 11 speed` | nothing | how fast it turns with no load, up and down, 3 sweeps each |
| 4 | `python bench.py COM5 11 stall limit=30` | scale under the foot, 10 to 25 mm above the table, press ZERO on it. Read the scale while it says PUSHING (2 s), type the grams | the real torque (grams x arm), the current, the torque per amp |
| 5 | the same with `limit=60`, then `limit=100` | the same | how the torque grows with the limit; the full stall |
| 6 | `python bench.py COM5 11 hold mass=300 hole=100` | stand in place B, hang the weight when it asks | does it hold, how much it sags, how stiff it is, current, heat |
| 7 | the same with more weight: `mass=500 hole=100`, then `mass=1000 hole=100` | | the biggest weight it holds |
| 8 | `python bench.py COM5 11 speed mass=300 hole=100` | place B, hang the weight | speed while lifting a weight (never more than 0.45 N m for this one) |
| 9 | `python bench.py COM5 11 backlash` | the servo goes limp. Push the lever gently up and down; read the pointer at each end, 3 times | the free play, from its own sensor and from your readings |
| 10 | `python bench.py COM5 11 report` | nothing | the verdict (below) |

Things the program will not do, on purpose:

- It never moves the lever outside -15 to +40 degrees on the printed scale. A weight can still pull the lever down: if it passes -15, the hold test stops.
- A stall push lasts at most 2 seconds. Then the lever lifts off and there is a cool-down (20 s each, so about 40 s for three pushes). It stops a series at 55 degrees C.
- It will not hang more than 1 N m (1 kg at 100 mm), and only at the lever's own holes.
- Above 60 % limit it asks if the stand is taped down properly.

### What the numbers mean

- **Stall torque** = scale grams / 1000 x 9.81 x the distance from the axis to the foot (the program works it out from the angle where the foot touches, about 98 mm). The maker says **1.18 N m at 6 V**. The model the simulation uses says **0.74 N m**. They disagree by 1.6 times, and this test is what settles it: if you read about 0.7 at limit 100, the model is right and the shoulder's 0.7 N m limit protects almost nothing; if you read about 1.2, the maker is right. Anything in between: believe your reading.
- **Torque per amp** from the stall: the model uses 0.62 N m per amp.
- **Hold**: the largest weight it holds with less than 5 degrees of sag and no letting go. The arm needs about 8 N m per radian of stiffness: the report prints yours. If it gets hot (more than 10 degrees in the run) the number is marked: it is not a long-time number.
- **Speed**: the planner asks for at most 331 degrees a second. If your servo is slower, the report tells you to lower one number.
- **Free play**: the maker says 0.5 degrees or less; up to 3 still worked in the practice simulation. The elbow, wrist and yaw feel all of it; the geared shoulder feels half.

### The verdict

`report` lines up your numbers against: the supplier's rated torque (0.29 N m at 6 V, 0.36 at 7.4 V), the supplier's stall, the model's stall, and what each joint of the arm needs from each servo (from `sim/results_torque.json`: shoulder 0.19, elbow 0.18, wrist 0.14 N m worst pose with 50 g; 0.23, 0.24, 0.20 with 100 g). For each joint it says GOOD ENOUGH (your usable torque at least 1.5 times the need with 50 g), THIN (1 to 1.5 times) or NOT ENOUGH. That scale of 1.5 and 1.0 is a choice of this program, not a law. If you did not run `hold`, it only guesses from a quarter of the stall and says so.

It also lists, for you to change by hand if you want the simulation to use your numbers: `sim/servo.py` (STALL_BAM, STALL_SUPPLIER, RATED, LASH_DEG), `control/pairing.py` (SHOULDER_STALL_NM, SHOULDER_TORQUE_LIMIT_NM, SERVO_NOLOAD_DPS), `practice/vision_sim/real_servo.py` (FITS kt and R), `cad/params.py` (SERVO sizes, SERVO['y_top']). **Nothing is changed for you.** The simulation and the arm programs do not read `bench_results.json`.

## Before you build the arm: what to do, in this order

1. Print `stand_gauge` and try it on a servo. Passes: the horn axis is where the drawings say (to 0.3 mm). Fails: stop here.
2. `dims` on one servo (best on two, they can differ). Every reading inside its tolerance: the printed arm parts will fit. If one is off, the program says which parts are affected.
3. Print the stand and fit the servo. It dropping in with the four holes lined up is the same fit the arm's cradles ask for.
4. `zero`, `speed`, `stall` at 30, 60, 100, `hold` at 300, 500, 1000, `backlash`, `report`.
5. Decide: if `report` says any joint NOT ENOUGH, or the full stall is far under the maker's number, think again about the arm (a lighter payload, a shorter arm, the 7.2 V supply, or a different servo) before you print 890 g of it.
6. Do it again for a second servo: they are not all alike. Pairs (shoulder, elbow) work best with servos that match.

## Measurement sheet (print this page)

Servo number ____  Date ____  Supply ____ V  P setting ____  Where the stand sits: A / B

**Sizes (caliper, mm)**

| Size | Expected | Fine within | Reading | OK? |
|---|---|---|---|---|
| Case width | 20.00 | 0.30 | | |
| Case thickness | 23.00 | 0.30 | | |
| Case length | 34.00 | 0.30 | | |
| Output horn diameter | 16.00 | 0.50 | | |
| Output horn height | 3.00 | 0.30 | | |
| Idler horn diameter | 16.00 | 0.50 | | |
| Idler horn height | 3.00 | 0.30 | | |
| Horn centre to case end | 9.50 | 0.30 | | |
| Case screw holes, across | 16.00 | 0.20 | | |
| Case screw holes, along | 30.00 | 0.20 | | |
| Gauge fits? yes / no / tight | | | | |

**Zero:** pointer reads ____ degrees at count 2048. Up turns the pointer up? yes / no.

**Speed, degrees a second:** no load: up ____ ____ ____ down ____ ____ ____. With ____ g at ____ mm lifting: ____ ____ ____.

**Stall (scale under the foot)**

| Limit % | Scale (g) | Arm (mm, shown) | Torque (N m, shown) | Amps | Temp before / after |
|---|---|---|---|---|---|
| 30 | | | | | |
| 30 | | | | | |
| 60 | | | | | |
| 100 | | | | | |
| 100 | | | | | |

**Hold (place B)**

| Mass (g) | Hole (mm) | Torque (N m, shown) | Sag (deg) | Amps | Temp before / after | Holds? |
|---|---|---|---|---|---|---|
| 300 | 100 | | | | | |
| 500 | 100 | | | | | |
| 1000 | 100 | | | | | |

**Free play:** pointer at the top end ____ ____ ____ bottom end ____ ____ ____ (degrees). The sensor says ____.

**Verdict (from `report`):** shoulder ____ elbow ____ wrist ____ speed ____ free play ____ sizes ____

## Safety

- Cutting power drops whatever the lever holds. Keep a hand under a hanging weight, and fingers out of the lever's swing.
- Never leave a stalled servo powered: the program pushes for 2 seconds at most. If it ever keeps pushing, cut the power.
- If a servo gets hot (too hot to touch), stop and let it cool for 5 minutes.
- Use only the lever's own holes and no more than 1 kg at 100 mm.

## What was checked, and what was not

Checked on the computer (see `out/check_test_stand.json`, `fea/results/test_stand_lever.json`): the servo and lever fit the stand at every angle from -15 to +40; the four case screws and the four horn screws clear everything; the gauge passes up to 0.30 mm of horn-axis error and jams from 0.35 mm; the three parts print with no supports; the lever strength and bending; the tape and tipping numbers above. The tape pull-off (5 N/cm²) is an assumed number, not tested: if your tape is weaker, stall pushes can lift the stand.

Run on pretend hardware only: all the `bench.py` jobs and `test_bench.py` (12 tests, about 3 minutes: `python test_bench.py`). The pretend servo uses the same model as the arm's practice simulation (the numbers XGO measured), so a pretend stall near 0.74 N m only shows the program reads it back, not that your servo does.

Not checked: any real servo, the real servo's protection (it may switch off in less than 2 s at a full stall, and the program shows that as a message), what register 48 really means on the HD1910M, and the STL files in a slicer.
