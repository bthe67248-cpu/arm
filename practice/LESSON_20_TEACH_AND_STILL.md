# Lesson 20: Teach it by hand, and the tip that stays still

```powershell
cd "C:\path\to\arm\practice\pc_arm"
```

## Part 1: record positions with Space

Opens the pretend arm and a control window. Click the control window first, so it gets your keys.

```powershell
C:\dev\arm_venv\Scripts\python.exe teach.py
```

| Key | What it does |
|---|---|
| **Space** | record this position (up to **50**; a held-down key counts once) |
| **Enter** | play them all, in order |
| Esc | stop: it holds still |
| Backspace | forget the last one |
| arrows, Page Up, Page Down | move the tip |
| Q E, A D, Z X | tilt, roll, close and open the gripper |
| H | hand mode |

The sliders work too. Everything is kept in `moves.json`, so it's still there tomorrow. Use `--file dance.json` to start another list.

**Try:** record a pick and place. Above the block, down, closed, up, above the new spot, down, open, up. In the test, 9 positions put a block down three times, each 0.3 mm from the same spot (with no hidden errors).

### Hand mode

In videos like that, the motors usually go limp while you pose the arm. Yours would fall. So in hand mode the motors stay **on**, and the arm follows when you push: if a joint is more than about 0.8° from where it should be (1.2° for yaw), its goal moves after your hand. When you let go, it stays. (It measures what the sag looks like at rest, so it doesn't mistake gravity for your hand.)

| Test | Result |
|---|---|
| Left alone for 6 s | moved 0.0° |
| Pushed sideways with 5 N | followed 71°, then drifted 0.0° in 3 s |
| Pushed up with 8 N | followed 38°, then drifted 0.0° |
| Pushed down with 8 N | followed 15 to 25°, then drifted 0.0° |
| Pushed at the table with 12 N | refused to go in |

(With XGO's sticky gears, lesson 21. You have to push harder than with ideal servos, and the first version hardly followed.)

**On a real arm, hand mode is the part to trust least:** it depends on real friction. The first time, foam under it and a hand ready to catch it.

### Two safe positions can have an unsafe path between them

Before anything moves, every path is checked by the path guard (lesson 19). If something is in the way, it goes around by way of the folded-up pose. Of 334 pairs of low poses, 40 had something in the way. It found a safe way around all 40. A position inside the table is refused, and nothing moves.

It remembers **positions, not things**: if the block isn't where it was, it grabs air. The camera programs (lessons 16 to 18) are for that.

```powershell
C:\dev\arm_venv\Scripts\python.exe test_teach.py
```

## Part 2: the tip stays, the arm moves

```powershell
C:\dev\arm_venv\Scripts\python.exe ..\vision_sim\still.py watch
```

**Why it's possible:** keeping a point still takes 3 joints (left/right, out/in, up/down). The arm has 4 that move the tip. The spare one lets it swing. Roll is free too, because the tip is on the roll axis. Four lines of math: for every angle of the hand, ask `ik` for the joints that keep the tip at the same point.

| (8 arms with hidden errors) | typical | worst arm |
|---|---|---|
| plain: math and gravity help | 0.65 mm | 1.9 mm |
| plus aiming ahead for lag | 0.65 mm | 2.0 mm |
| plus feedback from the servos | 0.63 mm | 2.0 mm |
| feedback, slower | **0.49 mm** | 1.9 mm |
| feedback, errors doubled | 0.85 mm | 3.4 mm |

The hand swings about 90° while the tip moves about half a millimeter.

**Why I didn't train a policy for this.** First I worked out what training could win. Even perfect joints would leave 0.29 mm, because joints zeroed by eye are a bit off and the servos can't feel it. One step of a servo is 0.09°, which is 0.37 mm at that distance. Half a millimeter is already at the edge of what the sensors can see, so there's nothing to learn. *If you have an exact formula, use it. Learning is for what you can't write down.*

## Part 3: more training

The old policies scored 99 % in their own practice worlds, so more of the same had no point. I made the worlds harder, from what went wrong in lesson 18: the base and podium as obstacles, up to 1.7 times the hidden errors, late sensor readings.

| In the harder practice world | before | after |
|---|---|---|
| Place by feel (`place2_a`), 10 minutes | 77.2 % | 99.6 % |
| Grab with neighbors, base and podium (`grab3_a`), 45 minutes, 1.1 billion decisions | 69.9 % | 87.5 % |

A practice score proves nothing. What counts is the full physics, on tables the policies had never seen:

| In the full physics | old | new |
|---|---|---|
| Grab: the same 96 tables as lesson 18 | 93 | **95** (no false "done") |
| Grab and place: 96 fresh tables, half of them with doubled errors | 87 | 89 (so close it could be luck) |
| How often the script had to step in, on those fresh tables | 96 of 378 grabs | **43 of 304** |
| Place: how hard it pushes | 2.6 N | 1.6 N |
| Place: jobs done with the new grab, 72 more fresh tables | 64 | 63 |

**What I kept:** the new grab. **What I threw out:** the new place. It pushes softer, but it did no more jobs, and with doubled errors it once let go 5.6 mm too high and once pressed a finger pad into the table. *A better score on one number isn't a better skill.* (It's still there: `place=place2_a`.)

One table (`crowded 2`) worked with the old grab and doesn't with the new one. And with doubled errors, it wrongly said "done" in 1 of 48 tables with the old skills and 4 of 48 with the new grab (other tables), mostly with a trophy that had fallen over: lying down it is nearly as tall as standing, so the A010 can't tell. Without doubled errors: 0 of 226 (the new grab, which did 224 of those tables right: 95 of 96, then 33 of 34, then 96 of 96 fresh ones).

Full CAD shapes, 15 jobs with the new grab: no part went into a trophy, the podium, the table, the base or the mast.

**A mistake of mine:** the log stood still and the GPU showed 100 %, so I decided it had hung, and stopped a run that was fine. Python hands work to the GPU faster than the GPU does it, and the score was waiting behind minutes of queued training. Now it waits for the GPU every round.

```powershell
cd "C:\path\to\arm\practice\vision_sim"
```

```powershell
python -B train_more.py grab3 45 seed=51 name=my_grab3
```

## Think about

1. Which joints move most while the tip stays still? Why does yaw never move?
2. Where would you put the still point to get the biggest swing?
3. In hand mode, what would happen if it did *not* measure the sag at rest, and the servos were softer than it believes?
