# Lesson 7: Will it lift, will it tip, can it see?

```powershell
cd "C:\path\to\arm\practice\lessons"
```

In each part, **do the hand sum before you run it.**

## 7a: Lifting

**By hand:** straight out, the arm alone needs 0.559 N·m at the shoulder. A payload adds 9.81 × 0.335 × kg. Two servos share it, and the 2:1 shoulder gear (95 % per mesh) divides it by 2 × 0.95 for each servo. There is no spring in v3. Work out 50 g per servo, as a percentage of 0.294.

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson07_torque.py
```

| Reach (gripper as steep as possible) | Most it can lift at 6 V | At 7.4 V |
|---|---|---|
| 140 mm | 206 g | 307 g |
| 220 mm | 55 g | 119 g |
| 300 mm | 19 g | 66 g |

**Why does reach matter so much?** Two reasons: the payload's lever gets longer, and the arm uses up more of the servos carrying itself.

These use the *rated* torque, which the servo can hold for long. It can push harder for a moment.

## 7b: Tipping and sliding

**By hand:** the balance point is (weight × position, added up) ÷ total weight. The arm tips when the balance point passes the front edge of the base plate, at x = 68 mm.

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson07_tipping.py
```

**You should see** the hand sum and MuJoCo agree within 0.1 mm, and 40.9 mm to spare with 50 g (52.7 mm with nothing in the gripper).

**Then it tries to knock the arm over** with a fast swing. Compare the rubber mat and the bare plastic. The rows marked `NOT ok` slide over 1 mm, twist over 0.3° or tilt over 0.2°. Both fail at 0.8 s, which is why the base is taped down.

**Think about:** holding still, the base has 41 mm to spare. So why does it twist 14° on the mat in the swing? (What does the yaw servo push against?)

## 7c: The depth camera

**By hand:** the A010 is 429 mm above the table and sees 70° × 60° with 100 × 100 pixels. How wide is the view? (2 × 429 × tan 35°.) How many millimeters is one pixel?

```powershell
C:\dev\arm_venv\Scripts\python.exe lesson07_camera.py
```

**Two traps this shows:**
1. **UNIT=1 can't see the table.** The biggest number it can send is 255, so 255 mm. (And UNIT=2 stops at 510 mm: fine if it measures straight down, but **not** enough for the corners if it measures along each ray, 579 mm. Use UNIT=3 to find out which yours is. Lesson 16.)
2. **Slanted rays.** If the sensor measures along each ray, a bare table looks 150 mm too far away in the corner. Subtracting a saved picture of the bare table fixes that, whichever way your sensor measures. Look at the 60 mm box: 60.0 mm with the map, 29.0 without.

## Motion

You already did this in lesson 6, step 4 (sag, speed and torque).
