# Build guide, documents and renders for v3 (report from the guide agent)

Branch `v3-guide`. Nothing was pushed. Python `/home/user/venv/bin/python`. Heavy jobs were run one at a time.

## Regenerate everything with one command

```
PY=/home/user/venv/bin/python bash build-guide/regenerate.sh
```

It rebuilds the CAD meshes, STL and STEP, the pictures in `out/renders/`, the holes, the grasp animation (`sim/grasp_cube.py --anim`), `guide.json` / `parts.*`, runs `verify_guide.py` (with the storyboard), `check_page.py` (needs `NODE_PATH` to reach three@0.147.0, default `/tmp/three/node_modules`) and `cad/check_screws.py`. It stops at the first failure.

## 1. Guide steps (47 entries: step 0 is an overview, 1 to 46 are numbered steps)

0. What you are building
1. Test your servos first
2. Tower nuts into the base
3. Yaw servo into the pocket
4. Screw the yaw servo in from below
5. Foam tape pads on the base
6. Horn coupler
7. Nut and shaft
8. Bearings into the tower
9. Tower over the shaft
10. Turntable and bolt
11. Cheek nuts into the rear beam
12. Shoulder servos
13. Oldham hubs on the horns
14. Oldham discs onto the hubs
15. Upper arm: nuts
16. Elbow servos into the cradle
17. Shoulder bearings into the plates
18. Upper-arm plates
19. Upper arm onto the turntable
20. Pinions into the cheeks
21. Pinion screw and nut, left cheek
22. Pinion screw and nut, right cheek
23. Cheeks onto the turntable: gear timing
24. Cheek screws
25. Raise the arm
26. Forearm: nuts
27. Wrist pitch servo
28. Left forearm plate
29. Forearm onto the elbow
30. Right forearm plate
31. Roll servo into the wrist bracket
32. Bracket onto the wrist servo
33. Gripper frame onto the roll horn
34. Gripper servo
35. Fingers
36. Camera onto the cover
37. Cover
38. Mast
39. Mast corner and boom
40. A010 on the boom
41. Tape the base to the desk
42. Wiring
43. Check directions
44. Zero each joint
45. Home, then watch it work
46. Trim the shoulder pair, then park

## 2. What changed

- The spring is gone from the guide: no spring step, no spring post, fin or pins. The shoulder is now steps 12 to 25: shoulder servos, Oldham hubs on the horns, Oldham discs on the hubs, nuts in the upper arm, elbow servos, 608 bearings into the plates, plates, upper arm onto the turntable, pinions and bearings into the cheeks on the bench, M3x30 core nut and screw (one step per cheek), the cheeks slid in with the gear timing marks matched, the cheek foot screws, and "Raise the arm", which turns the gears from the timing pose to home.
- Everything from the turntable to the cheek screws is built at the timing pose (shoulder 42.5 degrees up, pinions at their zero). A new `pinion` link is driven by the shoulder angle (pinion angle = -2 x (shoulder - 42.5 deg)); the page (`index.html`), the checker (`verify_guide.py`) and `check_page.js` all use the same `drive` field in `guide.json`.
- New step 1, "Test your servos first", on the printed test stand (`practice/SERVO_TEST_STAND.md`).
- `holes.py` is now a wrapper around `cad/holes_v3.record_all()`; it no longer imports the removed spring module.
- Fastener counts now match `BOM.md` and the CAD: 72 M2x6, 36 M3 nuts (34 in slots, 2 in the pinions), 16 steel and 18 aluminium M3x12, 3 M3x30 (yaw shaft bolt, one per pinion), 1 yaw shaft nut, 8 x 608, 6 tape pads. BOM.md had stale counts and a missing yaw nut row; both fixed, printed totals 853 g at 30 % infill, 897 g at 50 % (917 g with the fit coupon).
- Docs: `README.md` (part list, print list for the v3 STLs, regenerate command), `NOTES.md` (v3 banner, assembly order, build guide section, fasteners, files, not-verified list; v2 numbers marked as v2), `BOM.md`, comments in `cad/params.py`, `cad/holes_v3.py`, `cad/check_screws.py`, step references in `control/pairing.py` and `practice/FIRST_POWER_UP.md` (zero step is now 44). The v2 history reports were not touched.
- Grasp animation regenerated (`build-guide/grasp_anim.json`, 290 frames).

## 3. Check results (final tree)

- `verify_guide.py`: No problems found. All seven checks pass (holes and fasteners, BOM counts and masses against `out/parts_info.json`, 115 seated overlaps all fasteners in their holes, threads or press fits; no part passes through another along any step path; sub-assemblies built beside the arm; every screw reachable; joint moves above the table; every step camera shows its new parts). Storyboard `step_00.png` to `step_46.png` rewritten.
- `check_page.py`: 3895 samples, 0 visibility mismatches, worst difference 1.5e-05.
- Earlier runs found and I fixed in the guide (not in CAD): bearings overlapping when dropped together, cheek groups staged too close to the base (pinion cut 78 mm3 into the base block; cheeks are now staged 175 mm out), a camera that could not see the M3x30 nut and screw (the step is now one per cheek with a camera on each side).

## 4. Renders (`out/renders/`, from `cad/make_renders.py`, `cad/render_shoulder.py`, `cad/render_test_stand.py`)

- `arm_home_iso.png`: the whole arm in the home pose.
- `shoulder_exploded.png`: one shoulder side pulled apart outward from the servo: servo, Oldham hub, Oldham disc, upper-arm plate with the gear sector and its bearing, pinion with its core screw, the pinion bearing, the cheek. `shoulder_side_home.png` is the same side assembled.
- `test_stand_iso.png` (servo with lever), also `test_stand_lever_up.png`, `test_stand_side.png`, `test_stand_horn_side.png`, `test_stand_gauge_on.png`.

## 5. Assembly problems found (reported, not fixed)

1. The upper arm rests on nothing between steps 19 and 23 (after it is dropped on the turntable, until the cheeks and their pins carry it). The guide says to hold it, tilted 42.5 degrees. A third hand or a stack of books is the practical answer; a small printed rest would be a CAD change.
2. The gear mesh at step 22 is rigid-body clean in the checker, but the pinion teeth and sector teeth have to drop in at the marked gap while the cheek slides sideways with the hub discs entering the pinion slot at the same time. Whether that is easy with real prints is not modelled (tooth tip clearance is a single mesh). A one-tooth error leaves the arm 22.5 degrees off; the guide says how to see it.
3. The M3x30 core screw goes in from outside the cheek, through the cheek end wall, so it is built on the bench before the cheek goes on. Once the cheek is on the turntable the screw head is still reachable (checked), but the nut cannot be fitted from there.
4. The yaw coupler and rear beam are the other agent's; the guide follows the current CAD only.
