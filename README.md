# Servo robot arm

A 5-axis desktop arm built from 8 Feetech HD1910M serial bus servos, with a two-finger pinch gripper. The shoulder and elbow each use two servos working together. The base is one solid printed block that sits on rubber feet, with no screws into the table. A Grove Vision AI V2 camera (XIAO ESP32S3 + OV5647) rides on the gripper for tracking, and a MaixSense A010 depth camera looks down from a mast to measure object heights.

All the parts are parametric Python (CadQuery), and the arm is simulated in MuJoCo. Screws are M2 and M3 only, plus M3 nuts that sit in slots printed into the parts (no heat-set inserts or grub screws), two 608 bearings and 20×20 aluminium tube.

## What's here

| Folder / file | What it holds |
|---|---|
| `NOTES.md` | Design notes: layout, joint ranges, torque and reach results, print settings, wiring, stability, cameras, rebuild steps |
| `BOM.md` | Parts list: servos, screws, electrical parts, printed parts and filament totals |
| `out/stl/` | Printable parts. Print `fit_coupon.stl` first |
| `out/step/` | STEP files of each part and the assembled arm |
| `out/renders/` | Pictures of the arm |
| `cad/` | CadQuery source. `params.py` holds every dimension |
| `sim/` | MuJoCo and URDF models, plus the torque, motion, tipping, camera and cube-grab checks and their results |
| `control/` | Code to drive the paired servos as one joint (`pairing.py`) and its tests |
| `build-guide/` | Animated 3D step-by-step build guide, with the arm grabbing a cube, and the checker that verifies every step |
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
