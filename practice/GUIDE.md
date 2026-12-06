# The guide: from printed parts to a working arm

*Updated 1 December 2026, and for v3 on 3 December 2026. It replaces the list "after the plates are printed, these steps are left" in the main chat. Nothing here has been tried on real hardware yet.*

**v3:** the shoulder spring is gone. Each shoulder servo now drives a printed 2:1 gear through an Oldham coupling (`v3_reports/shoulder.md`), and the build guide has 48 steps, starting with testing every servo on a printed test stand ([SERVO_TEST_STAND.md](SERVO_TEST_STAND.md)).

Two tracks, and you can mix them:
- **Learning:** the lessons in [START_HERE.md](START_HERE.md), 1 to 21. They need no hardware, except lesson 1 (calipers and one servo).
- **Building:** the steps below.

## What changed since the old list

| Old list | Now | Why |
|---|---|---|
| 12 V adapter, fuse, E-stop, 7.2 V buck | **DPS-150 at 6.0 V, 5.0 A**, over-voltage 6.5 V | your plan of 28 November |
| 0.6 A per servo | **1.12 A** shoulder (v3: the 0.7 N·m limit through the 2:1 gear; it was 0.8 A with the spring), **0.75 A** elbow, **0.6 A** the rest | with 0.6 A it can't lift itself back up holding a trophy |
| hang a weight to measure the stiffness | not needed | the program reads `P` and the voltage, and the arm weighs itself |
| `pairing.py` / `safer_tool.py home` | `run_pc.py home` | sets `P` and the limits, watches current, heat and lag |
| keep a hand on the E-stop | the DPS-150's output button, and it **drops** the arm | there is no E-stop in your wiring |
| UNO Q, cameras over Wi-Fi | your PC, three USB cables | you decided that on 30 November |
| touch known points to find the cameras | `run_pc.py calibrate` | one trophy, about 12 minutes, by itself |

## 1. Print

1. `fit_coupon` and the servo test stand (`stand_gauge`, `stand_base`, `stand_lever`) first. Check the coupon against lesson 1 and test every servo on the stand ([SERVO_TEST_STAND.md](SERVO_TEST_STAND.md)) before you print anything big.
2. Then the plates in `Desktop\arm\print_ready`. You choose the print settings.
3. The podium and trophies: `podium_parts`.
4. The two `timing_rest` clips: they hold the upper arm at the gear timing pose while you fit the shoulder (guide steps 20 to 27), then come off.

## 2. Buy

The table in the main chat ("What's left to buy", 1 December). Before you cut or order servo cables: a photo of the servo's sockets, its plug, and any "AWG" printed on the wire.

## 3. Power and wiring

Output **off** whenever you plug or unplug anything.

| Branch | Servos | Most motor current at once |
|---|---|---|
| A | base 11, shoulder 21 and 22 | 2.2 A |
| B | elbow 31 and 32, wrist 41 | 2.1 A |
| C | roll 51, gripper 61 | 1.2 A |

- Together 5.5 A of motor current, if all eight were at their limits at once. The supply gives less than that, because a servo at part power takes less from the supply than flows in its motor: in the simulation never more than 2.1 A. The program stops if all motors together pass 5.0 A.
- If the DPS-150 itself reaches its 5.0 A, the voltage falls, the servos reset and **the arm drops**. That's the backup, not the limit you work with.
- FE-URT-1: signal and ground only. Its V stays taped off.
- Branches B and C have to be longer than a servo cable (main chat): lengthen them with the 22 AWG wire.

## 4. One servo on the bench

[FIRST_POWER_UP.md](FIRST_POWER_UP.md), the first half. Set the IDs, then **the one test nobody can look up**: does the servo obey its current limit? Do this before you build anything around it.

```powershell
cd "C:\path\to\arm\practice\pc_arm"
```

```powershell
C:\dev\arm_venv\Scripts\python.exe bench.py COM5 11 limit 0.6
```

Then, on the printed test stand, the rest of the bench jobs for every servo: `dims`, `zero`, `speed`, `stall`, `hold`, `backlash` and `report`. `report` tells you for each joint whether that servo is good enough. The steps are in [SERVO_TEST_STAND.md](SERVO_TEST_STAND.md).

## 5. Assemble

Build guide steps 1 to 43, wiring in step 44 (with **your** wiring from section 3, not the repo's). Step 1 is the servo test from section 4. Then open http://localhost:8000:

```powershell
python -m http.server 8000 --directory "C:\path\to\arm\build-guide"
```

## 6. First power-up

[FIRST_POWER_UP.md](FIRST_POWER_UP.md), the second half, in exactly that order: `scan`, `watch`, `zero`, `check`, then `home`, `weigh`, `park`.

**Stop and ask** if `weigh` says friction over 0.2 N·m. It's the one number that broke the arm in every simulation.

## 7. Plug in the cameras, calibrate

The servo adapter, the A010 and the Vision AI are three USB ports:

```powershell
C:\dev\arm_venv\Scripts\python.exe find_ports.py learn
```

**Before this works:** train the Vision AI on photos of **your** trophies, from the gripper, in your light. In the simulation a color finder stands in for it, so this is the biggest unknown.

```powershell
C:\dev\arm_venv\Scripts\python.exe run_pc.py COM5 calibrate
```

## 8. Use it

In this order: `still`, `teach.py` (record positions with Space), then the podium. Hand mode last, with a hand ready to catch it.

```powershell
C:\dev\arm_venv\Scripts\python.exe teach.py COM5
```

```powershell
C:\dev\arm_venv\Scripts\python.exe run_pc.py COM5 podium award
```

Always `run_pc.py COM5 park` before you switch off.

## Try all of it without hardware

Put `fake` where it says `COM5` (only `teach.py` takes no port then). Add `watch` to the `pick`, `podium` and `still` jobs to see it.

```powershell
C:\dev\arm_venv\Scripts\python.exe run_pc.py fake podium fix watch seed=6
```

## The old software guide (ROS 2, MATLAB, training)

Optional now: your PC programs don't need it. It's example code for a different arm (IDs 1 to 8, other lengths, a camera that stands still). Lesson 15 lists what to change before any of it may move yours.

## What the simulation says you can expect

Parts that bend, a tilted table, a podium put down by hand, arms nobody had tried anything on before: **48 of 48** podium jobs, 0.8 mm typical (46 of 48 and 4.1 mm before). With all errors doubled 48 of 48 (22 before). After the last fixes another 64 of 64. The details and what they don't prove: [LESSON_21_REAL_SERVOS.md](LESSON_21_REAL_SERVOS.md).
