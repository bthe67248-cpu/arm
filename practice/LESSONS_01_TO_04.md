# Lessons 1 to 4: servo facts, layout, CAD, weights

Go to the lesson folder once:

```powershell
cd "C:\path\to\arm\practice\lessons"
```

Every program runs with `C:\dev\arm_venv\Scripts\python.exe`. The CAD lessons use `C:\dev\arm_check`, a copy of the arm you're free to break.

---

## Lesson 1: How big is the servo really?

**Why:** no official drawing exists, so every hole depends on numbers taken from another robot.

1. Open the file, and replace each `None` with what you measured (measure three times, use the middle value). The table of what to measure is in the main chat.

```powershell
notepad lesson01_measure.py
```

2. Save and run it:

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson01_measure.py
```

**You should see** one line per measurement, with how far off it is and whether that matters. Anything you haven't measured says `----`.

**Don't have the servo in hand?** Skip to lesson 2 and come back before you print.

## Lesson 2: Layout and torque

The calculator `torque_check.py` is in the main chat. You should get 0.559 N·m in all, 0.279 for each of two servos, and 95 %.

---

## Lesson 3: Draw a part with code

**Why code?** Change one number and every part that uses it changes too.

**The idea in CadQuery:** start with a flat shape, stretch it into a solid (`extrude`), then cut holes into a face.

1. Make a new file:

```powershell
notepad my_part.py
```

2. Type this round plate, which screws onto a servo horn:

```python
import cadquery as cq

PLATE_R = 12.0       # plate radius, mm
PLATE_T = 4.0        # plate thickness
PCD_R = 6.0          # the screws sit on a circle of this radius
SCREW_D = 2.4        # M2 clearance hole
HEAD_D = 4.2         # room for the screw head
HEAD_DEPTH = 1.0
CENTER_D = 7.0       # room for the horn's own screw

part = cq.Workplane("XY").circle(PLATE_R).extrude(PLATE_T)
part = part.faces(">Z").workplane().hole(CENTER_D)
part = (part.faces(">Z").workplane()
        .polarArray(PCD_R, 0, 360, 4)
        .cboreHole(SCREW_D, HEAD_D, HEAD_DEPTH))
```

**What the lines mean:**
- `circle(12).extrude(4)`: a disc, 24 mm across and 4 mm thick.
- `faces(">Z").workplane()`: draw on the top face from here on.
- `hole(7)`: a hole all the way through.
- `polarArray(6, 0, 360, 4)`: four points on a circle of radius 6.
- `cboreHole(...)`: a screw hole with a wider, shallow part for the head.

3. **Work out the volume by hand first:** disc π × 12² × 4, minus the middle hole π × 3.5² × 4, minus four screw holes π × 1.2² × 4, minus four head rings π × (2.1² − 1.2²) × 1.

4. Check it:

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson03_check.py
```

**You should see** `checking YOUR my_part.py`, 1545.9 mm³ three times, and `Same part.` It compares your solid with Duet's, not only the volume.

**Try:** set `HEAD_D = 4.6` and run it again. How much plastic is left between the screw head and the middle hole? (By hand: 6 − 4.6/2 − 7/2.) Put it back.

### What if the servo isn't the size the code says?

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson03_what_if.py 10.0
```

This pretends measurement F is 10.0 instead of 9.5. Try 9.8 and 10.5 too. **Look for the number at which the horn starts touching its clearance hole.** Before that, everything fits and the mistake stays hidden. That's why F is the dangerous one.

---

## Lesson 4: How heavy is it?

**Why:** gravity torque needs every part's weight, before anything is printed.

**The idea:** a print is a solid shell (walls and skins) filled with a lattice.

```text
mass = density x (shell + infill x (volume - shell))
shell = flat faces x 0.8 mm + upright faces x 1.2 mm
density of PLA = 0.00124 g per mm3
```

1. **By hand first:** a 40 × 20 × 10 mm box at 50 % infill.
   - Flat faces: 2 × 40 × 20 = 1600 mm². Upright faces: 2 × 40 × 10 + 2 × 20 × 10 = 1200 mm².
   - Shell: 1600 × 0.8 + 1200 × 1.2 = ?
   - Volume: 8000 mm³. Mass: ?

2. Write it as a function. Make `my_weigh.py`:

```powershell
notepad my_weigh.py
```

```python
DENSITY = 0.00124
WALL = 1.2
SKIN = 0.8


def weigh(mesh, infill):
    flat = abs(mesh.face_normals[:, 2]) > 0.7          # True for triangles facing up or down
    flat_area = mesh.area_faces[flat].sum()
    upright_area = mesh.area_faces[~flat].sum()        # ~ means "not"
    shell = ...                                        # you fill this in
    shell = min(shell, mesh.volume)                    # thin parts are all shell
    return ...                                         # and this
```

3. Check it against all 23 parts:

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson04_weights.py
```

**You should see** `using YOUR weigh()`, a biggest difference of about 0.06 g, the box at 6.65 g, and then the weight of each moving section. (Still has `...` in it? You'll get a `TypeError` with `ellipsis`.)

**Think about:** the base (with the mast and the yaw servo) weighs about 900 g and everything that moves weighs about 400 g. Why is that a good thing? (Lesson 7 shows it.)
