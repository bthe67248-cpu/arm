# Lessons 11 to 13: gripper, cube grab, build-guide checker

```powershell
cd "C:\path\to\arm\practice\lessons"
```

## Lesson 11: The gripper

**By hand first:**
1. The gears have module 1.5 and 16 teeth. Pitch radius = module × teeth ÷ 2. How far apart are the two pivots?
2. The servo pushes 8 N·m per radian (with its `P` set right, lesson 21). If its goal is 3° past where the cube stops it, what's the torque?
3. Two fingers share it, and the pad's middle is 48 mm from the pivot. What's the force on each pad?
4. The cube weighs 33.5 g. Friction must carry it: force needed per pad = weight ÷ 2 ÷ friction. Work it out for friction 0.35.

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson11_gripper.py
```

**You should see** 24 mm, 0.419 N·m, 4.35 N and 0.47 N. The gap between the pads is worked out with geometry and then measured in the CAD model, and they agree to 0.01 mm.

**Think about:** the pads are parallel only at one gap, 30 mm. Which size of object does the gripper hold best, and what happens with a 10 mm or a 45 mm one?

## Lesson 12: Grab a cube

Only friction holds the cube in this simulation. Nothing is glued.

**Guess first:** the grip you worked out was about 4.35 N, and some is lost to friction in the gears. At which friction (0.08, 0.06 or 0.04) does it drop the cube?

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson12_cube.py
```

It takes about 25 seconds.

| Friction | Squeeze | Needs | Gets | Result |
|---|---|---|---|---|
| 0.35 | 3° | 0.47 N | 3.92 N | holds |
| 0.06 | 3° | 2.74 N | 3.92 N | holds |
| 0.04 | 3° | 4.11 N | 3.92 N at most | drops it |
| 0.04 | 6° | 4.11 N | 7.19 N | holds |

In the program, the row that drops the cube shows 0.65 N, because that's the average after the cube slipped out.

The rule "weight ÷ 2 ÷ friction" predicts every row. To see it:

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson12_cube.py picture
```

```powershell
start cube.png
```

**Think about:** why not always squeeze 10°? (What does the gripper servo feel while it holds?)

## Lesson 13: The build-guide checker

Duet wrote a program that checks the 3D build guide. **But does the checker itself work?** Make mistakes on purpose and see if it notices:

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson13_break_it.py
```

**You should see** no problems in the real guide (124 of 124 holes filled), and every real mistake caught. The last one, 0.01 mm, is meant to be ignored.

Only the first two parts of the checker run here. The whole thing takes about 4 minutes:

```powershell
cd C:\dev\arm_check\build-guide
```

```powershell
C:\dev\arm_venv\Scripts\python.exe verify_guide.py --no-pictures
```

It ends with `No problems found.` Then go back:

```powershell
cd "C:\path\to\arm\practice\lessons"
```

**Try:** open `lesson13_break_it.py` and add a mistake of your own. Copy `move`, rename it, change what it does, and add its name to the list near the bottom. Can you make one the checker *doesn't* catch?
