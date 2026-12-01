# Lesson 18: The award ceremony (sorting, two new learned skills)

```powershell
cd "C:\path\to\arm\practice\vision_sim"
```

A podium with steps of 24, 16 and 8 mm, and gold, silver and bronze trophies. The arm finds them, decides the moves, and checks its work.

## Watch it

```powershell
C:\dev\arm_venv\Scripts\python.exe podium.py award 5 watch
```

| Job | What it does |
|---|---|
| `award` | Trophies lie around the table. Put gold on 1st, silver on 2nd, bronze on 3rd |
| `fix` | They stand on the **wrong** steps. Work out the moves, parking one if everyone is in someone else's place |
| `heights` | Three blocks: **measure** them, and the tallest goes on 1st. Nobody tells it the order |
| `crowded` | Like award, but two trophies stand close together |

Add `film` for a video, or `script` to turn the learned skills off. For the newest version with real servo numbers: `test_real.py` (lesson 21).

## Results

*Newer still (lesson 21): these numbers come from ideal servos that don't stick, and from a world where the fingers could pass through the table. With XGO's servo numbers and the arm calibrated, the **script** grabs first (it is more exact), the learned grab is for what the script can't reach, and placing by feel is off: sticky gears fool it.*

*Newer: the grab was trained further in lesson 20 and does 95 of these 96 tables. The numbers below are from the first version (`test_podium.py 24 grab=grab2`).*

Every job on random tables, judged by the truth: standing upright, on the right step, within 11 mm of its middle.

| Job | With the learned skills | Script alone | Time |
|---|---|---|---|
| `award` | 23 of 24 | 15 of 24 | 196 s |
| `fix` | 24 of 24 | | 168 s |
| `heights` | 22 of 24 | | 203 s |
| `crowded` | 24 of 24 | 18 of 24 | 192 s |

With the hidden errors doubled: `award` 12 of 16, `fix` 14 of 16.

"With the learned skills" means the policy grabs first and the script is plan B: it made 248 grabs and the script 78. Two of the three misses failed safely (a trophy wedged by the base or podium). In the third the arm said "done" with a block lying on its side: that block is about as wide as it is tall, so the height check can't tell.

## The two new skills, trained on your GPU

**Grab with neighbors** (`grab2`): 471 million practice decisions, 99.2 % in training. New: it knows where the A010 sees up to two other things, and it chooses how wide to open.

**Place by feel** (`place`): 127 million decisions, 99.9 % in training. The arm has no touch sensor. It has the *difference* between the height it was told and the height its servos report. The policy learned what touching looks like through sag, friction and noise.

Does feeling help? The steps were secretly built at the wrong height:

| The step is really | Script lets go | By feel lets go |
|---|---|---|
| 6 mm lower | 6.4 mm too high: it drops | while touching |
| 3 mm lower | 3.4 mm too high | while touching |
| right | 0.4 mm too high | while touching |
| 3 mm higher | pressing 2.3 N | pressing 2.3 N |
| 6 mm higher | 10 of 15 stand | 10 of 15 (step 1 is then out of reach) |

It presses about 2 to 3 N in the physics world, against 0.4 N in training. That's a real gap between the two simulators. Gentle enough here, but expect another gap on the real arm.

Train them yourself (GPU, 24 and 5 minutes):

```powershell
python -B ppo.py grab2 24 seed=21 name=my_grab
```

```powershell
python -B ppo.py place 5 seed=31 name=my_place
```

## What went wrong on the way

1. **Perfect placing, then it dragged the trophy off.** On a 30 mm step the fingers would have to rise to 82 mm to clear the trophy, and the wrist can't go above about 67 there. Lower steps, nearer the arm, and straight-up exits fixed it. On the real arm that would have been a very confusing afternoon.
2. **Silver washed out** in bright light and wasn't recognized. Real cameras do this too.
3. **The learned grab put a finger into the base** (734 mm³ of overlap). The physics doesn't collide the fingers with it, so it looked like success. Only the full CAD check showed it.
4. So now there's a **safety shield**: plain geometry checks both fingers against the base and the podium before every move, and the policy can't overrule it. Rule of thumb: **let learning decide how, never let it decide whether something is safe.**

## Why not a screw?

A real M3 screw is out of reach for this arm: it places within about 2 mm, sees 6 mm pixels from above, and has pads much bigger than the head. A giant printed screw (square head, 12 mm shaft, steep thread) should be possible: pick it up, insert it by feel, then ratchet it around. It wasn't built, because the podium was the better idea.

## Print it

`arm_practice\podium_parts` has the podium (44 × 138 × 24 mm) and three trophies (30 × 30 × 30 mm, numbered). All four are watertight single pieces. I haven't sliced them: the settings are yours.

```powershell
start "C:\path\to\arm\practice\podium_parts"
```

Put the podium 120 mm in front of the yaw axis, with 2nd place on the arm's left. Print the trophies in strong, different colors (not white or gray: silver can be blue), and tape the podium down.

## Still pretend

- The Vision AI is a color finder.
- Only the finger pads touch things in the physics. I checked the rest with the full CAD shapes on the final code: 15 jobs (11 learned, 4 script), and no part went into a trophy, the podium, the table, the base or the mast.
- A trophy that has tipped over is noticed but can't be stood up again.
- Nothing has run on the real arm.

## Think about

1. In `fix`, when is it impossible without parking a trophy on the table? How many moves does the worst arrangement need?
2. Why does it fill the lowest step first?
3. The shield made some tables unsolvable. Was it worth it? What would you teach it next?
