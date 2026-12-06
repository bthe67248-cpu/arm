# Servo robot arm

A 5-axis desktop arm built from 8 Feetech HD1910M serial bus servos, with a two-finger pinch gripper. The shoulder and elbow each use two servos working together. The base is a thin printed plate (about 510 g) that is stuck to the desk with foam tape and the shoulder is a printed 2:1 spur reduction, each servo driving its own pinion into a gear sector on its own upper-arm plate. A Grove Vision AI V2 camera (XIAO ESP32S3 + OV5647) rides on the gripper for tracking, and a MaixSense A010 depth camera looks down from a mast to measure object heights.

All the parts are parametric Python (CadQuery), and the arm is simulated in MuJoCo. There is one M2 screw (M2×6 countersunk) and one M3 screw (M3×12, plus three M3×30: the yaw bolt and one core screw in each shoulder pinion), with M3 nuts that sit in slots printed into the parts (no heat-set inserts or grub screws), eight 608 bearings and 20×20 aluminium tube. About 855 g of PLA (30 % infill; 900 g at 50 %) prints the whole arm, so one 1 kg spool is enough.

## What's here

| Folder / file | What it holds |
|---|---|
| `NOTES.md` | Design notes: layout, weights, joint ranges, torque and reach results (v2 numbers, with the spring; v3 numbers are in `v3_reports/sim.md`), staying on the desk, print settings, wiring, cameras, what v2 changed, rebuild steps |
| `BOM.md` | Parts list: servos, screws, bearings, foam tape, electrical parts, printed parts and filament totals |
| `out/stl/` | Printable parts, 36 files: print `fit_coupon.stl` first and the servo test stand (`stand_base`, `stand_lever`, `stand_gauge`) before the arm. The shoulder parts are `shoulder_cheek_L/R`, `pinion_L/R`, `shoulder_coupler_L/R` (Oldham hubs), `shoulder_oldham_L/R` (discs) and the two `upper_arm_plate` files with the gear sectors. `timing_rest.stl` (print two, 3 g each) is an assembly aid that holds the upper arm at its timing pose while the cheeks go on; it comes off again and is not part of the arm or its print totals. The full print list with quantities is in `BOM.md` |
| `out/step/` | STEP files of each part and the assembled arm |
| `out/renders/` | Pictures of the arm: whole arm, the exploded shoulder, the servo test stand, the timing rest in use, the yaw coupler exploded |
| `cad/` | CadQuery source. `params.py` holds every dimension |
| `sim/` | MuJoCo and URDF models, plus the torque, motion, tipping, camera and cube-grab checks and their results |
| `control/` | Code to drive the paired servos as one joint (`pairing.py`) and its tests |
| `build-guide/` | Animated 3D step-by-step build guide (48 steps, starting with testing the servos), with the arm grabbing a cube, and the checker that verifies every step. Rebuild all of it with `bash build-guide/regenerate.sh` |
| `v3_reports/` | v3 reports: `shoulder.md` (spring removed, geared shoulder, one pinion per servo), `sim.md` (simulation and control rerun for the geared shoulder), `fea.md` (strength, lash and checks of the final v3 CAD). Rerun all checks: `python sim/run_all_checks.py` |
| `v2_reports/` | The reports behind the v2 redesign: base, fasteners, servo load and spring, build guide |
| `practice/` | Lessons that use the arm's real numbers. `practice/SERVO_TEST_STAND.md`: test one servo before you build (printed stand in `cad/test_stand.py`, tests in `practice/pc_arm/bench.py`) |
| `software-guide/` | Software guide: ROS 2, inverse kinematics, MATLAB, vision and training, with code snippets |

## Viewing the build guide

The guide page loads its data files, so serve the folder rather than opening the file directly:

```
cd build-guide
python3 -m http.server 8000
```

Then open http://localhost:8000 in a browser.

## Rebuilding

See "Rebuild" at the end of `NOTES.md`.
