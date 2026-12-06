# Build guide, documents and checks for v2 (report from the guide agent)

Branch `v2-guide` in `/home/user/wt/guide`. Nothing was pushed. Python `/home/user/venv/bin/python`. Heavy jobs were run one at a time.

## 1. Guide steps (`build-guide/make_assets.py`, 37 entries: step 0 is an overview, 1 to 36 are numbered steps)

0. What you are building
1. Tower nuts into the base
2. Yaw servo into the pocket
3. Screw the yaw servo in from below
4. Foam tape pads on the base
5. Horn coupler
6. Nut and shaft
7. Bearings into the tower
8. Tower over the shaft
9. Turntable and bolt
10. Shoulder servos
11. Upper arm: nuts
12. Elbow servos into the cradle
13. Left upper-arm plate
14. Upper arm onto the shoulder
15. Right upper-arm plate
16. Shoulder spring
17. Forearm: nuts
18. Wrist pitch servo
19. Left forearm plate
20. Forearm onto the elbow
21. Right forearm plate
22. Roll servo into the wrist bracket
23. Bracket onto the wrist servo
24. Gripper frame onto the roll horn
25. Gripper servo
26. Fingers
27. Camera onto the cover
28. Cover
29. Mast
30. Mast corner and boom
31. A010 on the boom
32. Tape the base to the desk
33. Wiring
34. Check directions
35. Zero each joint
36. Home, then watch it work

Notes on the new steps: 1 to 4 build the base side (nuts, servo, 4 screws up from below with the base on 70 mm stacks, tape pads stuck on the underside); 16 fits the spring (default fin hole B1, steel M3x12 pins); 30 fits the mast corner and boom with M3x12; 32 sticks the base to the desk; 36 ends with the park command. Counts in the guide match BOM.md: 76 M2x6 countersunk, 14 steel and 18 aluminium M3x12, 32 M3 nuts, the M3x30 bolt and its nut, 6 tape pads, 1 spring. The foot proto and the finger axle, nyloc and bushing steps are gone. The spring is a new metal item (coil with two hooks) and the tape pads are a new item kind.

## 2. Task 1: OV5647 camera screws

Four M2x6 countersunk, head on the board side, into the printed mount, so there is one M2 kind. No CAD geometry change was needed (the mount holes were already a thread-cutting size for M2). `cad/check_screws.py` now checks it (`CAM_SCREW` in `params.py`): head 1.07 mm proud of the board, tip 3.93 mm into the mount, 2.07 mm of plastic left under it, ok. The sim mass does not change (a 6 mm M2 screw instead of a 5 mm one is below the resolution of `cad/mass.py`). BOM row updated (76 M2x6 countersunk).

## 3. Checks, all run on this tree

| Check | Result | Time |
|---|---|---|
| CAD rebuild: `A.load_meshes(rebuild=True)`, `build.py`, `joint_ranges.py` | ran; closest table pick 80 mm at every yaw | a few minutes |
| `cad/check_screws.py` | M2 screws 72, M3 screws with nuts 34 (this file), **0 problems** | seconds |
| `cad/check_print.py` (all 23 parts) | **0 problem regions in every part** | about 1 min |
| `cad/check_print.py base_block tower_upper` | base_block 0 problem regions, 4 bridges up to 15 mm, tower_upper 0, 1 bridge | seconds |
| `build-guide/holes.py` | ran, `holes.json` written | seconds |
| `build-guide/make_assets.py` | ran | 3 s per run |
| `build-guide/verify_guide.py` (full, with pictures) | **No problems found.** 189 items, 37 steps, 104 screw holes each with one screw (+2 spare spring-pin holes left empty on purpose), 32 nut slots each with a nut, 113 seated overlaps all fasteners in their holes, 109 screws all with 25 mm or more of straight tool room, every step's camera shows 43 to 100 % of its new parts | 399 s with pictures, 365 s without |
| `build-guide/check_page.py` (Node 22 + three@0.147.0 from npm) | 3204 samples, 0 visibility mismatches, worst difference 6.2e-05 | about 20 s |
| `cad/make_renders.py` through `/home/user/scripts/run_capslice.py` | ran, all pictures written, including `base_section.png` (the base cutaway) | 6 s |
| `sim/build_model.py` | base 904 g, moving arm 399.8 g, total 1303.8 g at 50 % infill (888.8 / 387.5 / 1276.3 g at 30 %) | 5 s |
| `sim/check_torque.py` | 50 g held to 320 mm at 6 V and 7.4 V; worst shoulder 0.191 N m with 50 g; max payload straight out 141 g (6 V) / 183 g (7.4 V) | 5 s |
| `sim/check_motion.py` | tracking error 2.8 / 4.2 / 6.6 deg, peak bus current 0.60 / 0.81 / 1.45 A for 1.2 / 0.8 / 0.5 s moves; lowest part 8.6 to 9.2 mm above the table | 16 s |
| `sim/check_tipping.py` | static margin with 50 g 10.7 mm; tips at 169 g at 300 mm; only the 0.8 s swing at 300 mm lifts (-6.7 mm); free-standing on bare PLA needs a swing of 1.2 s or more | 246 s |
| `sim/check_cameras.py` | A010 covers 95.8 % of the table, 92.8 % visible with the arm parked, 82.3 % at home; wrist camera sees the cube 100 % down to 10 mm | 7 s |
| `sim/grasp_cube.py` | ok: cube lifted 64.4 mm, slip 0.36 mm, placed within 0.4 mm, bus peak 0.82 A; holds down to friction 0.08, drops at 0.04; `grasp_anim.json` regenerated | 19 s |
| `sim/check_spring_clearance.py` | body to nearest part 1.3 / 2.3 / 2.2 mm for B0 / B1 / B2; spring to the mast 35.7 mm | 254 s |
| `sim/check_poweroff.py` | park pose stays (with and without spring, with 50 g); every lower pose drops | 12 s |
| `control/test_pairing.py` | all 7 tests pass (gravity feed-forward within 0.1 % of MuJoCo with the spring) | seconds |
| `base_analysis/holddown.py` (rerun for the new pad layout) | 98 cm2 of tape: worst tension 0.49 N/cm2 (10.1x margin), shear 0.69 N/cm2 (14.6x) | 57 s |
| Practice: `lesson04_weights`, `lesson07_tipping`, `lesson09_run_tests` (6 of 6 pass), `mujoco_lesson` step 1, 2, 3, 6 | ran, in a throwaway copy with the Windows path pointed at this tree | |

Renders: `out/renders/arm_home_iso.png` and `base_section.png` were looked at and are right (flat base, mast, tower and servo in the cutaway). Camera check results are in the table. The storyboard (`build-guide/storyboard/step_00..36.png`) was redrawn; steps 3, 4 and 16 were looked at.

## 4. Documents changed

`NOTES.md` (rewritten for v2: layout, weights table with the new totals and the 810 g whole print, results with and without the spring, motion, staying on the desk and free-standing limits, grasp, power off, spring clearance, cameras, structure summary with the swing finding and the decision not to lighten the links, print settings with no supports, assembly order, defaults, what v2 changed, not verified, files, rebuild commands), `BOM.md` (checked against the checker; tape pad sizes and 98 cm2, printed table totals 763 / 790 g, books for the stands added to the tools), `README.md`, `practice/` (LESSON_6_MUJOCO, LESSON_07_CHECKS, LESSONS_01_TO_04, LESSONS_14_TO_15, ANSWERS_spoilers, FIRST_POWER_UP, `mujoco_lesson/common.py` LIFT 1.0, `arm_math.py` and `step1_tiny_model.py` shoulder 87.5, `lessons/my_arm.py`), comments in `cad/params.py`, `cad/mass.py`, `sim/build_model.py`, `sim/servo.py`, `sim/grasp_cube.py`, `control/pairing.py` (guide step number 35), and `build-guide/index.html` (one word). `software-guide/` was grepped: it describes a different example arm and needed no change.

## 5. Problems found and fixed (the checker found most of them)

- **Tape pads overlapped** each other (the old core pad was 66 x 60 mm). Rearranged to 6 non-overlapping rectangles, 98 cm2 (core pad 46 x 68 mm); hold-down analysis rerun, margin still about 10x.
- **Mast clamp and A010 holder screws had no stroke margin** when pressing on the tube. `CLAMP_WALL` 11.5 to 11.0 mm: the head is now at least 0.9 mm proud when the tip touches (checker needs 0.5).
- **Cover screw tip was 0.3 mm from the end of the post hole**. The hole is 0.4 mm deeper (0.55 mm free).
- **Servos could not be put in as drawn.** The shoulder servos hit the spring post flare and the elbow servos hit the fin when lowered straight down. They now go down in front of their place (8 mm for the shoulder, 20 mm for the elbow), slide back, then outward. Texts say so.
- **The spring cannot go in as a rigid part**: both slots face each other, and a search of all translations found only 14 reachable positions, none leading out. The guide slides it in 13 mm from the front (the most that is clear) and says to flex it a little. This is an animation limit, not a design problem, but see the open questions.
- **Spring mesh was not a closed solid** (side faces wound the wrong way against the end caps). Fixed in `tube_along`.
- **Step 3 and 4 cameras** looked at the base from under the table plane (the old storyboard drew the table as a solid box, so the picture was grey). The storyboard now leaves the table out when the camera is below it, as the page does.
- **Checker**: BOM rows for the tape and spring (label regex), counts for the two non-fastener rows, `None` meshes in check 5, tape colour, spare fin holes B0 and B2 declared as spare.
- **Stale numbers/words** in NOTES, README, BOM, practice, comments, step texts ("block", "feet", M3x16, M3x8, axle, 1.8 kg, "step 33", "all 24 parts").
- Numbers in BOM.md that disagreed with `parts_info.json`: mast_corner 42 / 51 g (now 41 / 50), totals 764 / 791 (now 763 / 790), pad sizes.

## 6. Not verified

- Anything on real hardware. Tape strength and friction are assumed; the spring fits only if its outside diameter is 15.3 mm or less; nothing was test-printed (nut slots, 608 bores, the 70 mm stands).
- The spring step is not animated as a stretch.
- `practice/pc_arm/test_pc.py`, `test_teach.py`, `test_podium_pc.py`, `vision_sim` scripts: need OpenGL or the Windows rig.
- `sim/arm_taped_base.xml` was regenerated but not run as a transient.
- The page itself was not opened in a browser (no WebGL here); only `check_page.py` ran.
- FEA was not rerun (CAD changes in this pass are two small ones: the clamp wall and a hole depth).

## 7. Open questions for the owner

1. Tape, screws or clamps? The guide assumes tape (pads in `TAPE_PADS`); the analysis needs a tape that states 5 N/cm2 pull-off and 10 N/cm2 shear.
2. The spring is bought, not made: buy 3 to 5 near the spec and measure them (BOM.md, `v2_reports/spring.md`). Is a Ø15 spring with 2.3 mm to the turntable acceptable, or should the post/fin move for more room?
3. The shoulder servo shafts now carry about 12 N of radial spring pull (3x before). Not checked against the HD1910M rating; worth a look at the datasheet or a bench test.
4. The links were not lightened (the FEA prototypes save 5.6 g in all and cost stiffness). Say if you want the roll-link windows anyway.

Packages: `three@0.147.0` from npm into `/tmp/three` for `check_page.py`, as allowed. Nothing else was installed.
