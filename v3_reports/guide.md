# Build guide, documents and renders for v3 (report from the guide agent)

Branch `v3-guide`. Nothing was pushed. Python `/home/user/venv/bin/python`. Heavy jobs were run one at a time.

## Regenerate everything with one command

```
PY=/home/user/venv/bin/python bash build-guide/regenerate.sh
```

It rebuilds the CAD meshes, STL and STEP, the pictures in `out/renders/`, the holes, the grasp animation (`sim/grasp_cube.py --anim`), `guide.json` / `parts.*`, runs `verify_guide.py` (with the storyboard), `check_page.py` (needs `NODE_PATH` to reach three@0.147.0, default `/tmp/three/node_modules`) and `cad/check_screws.py`. It stops at the first failure.

## 1. Guide steps (49 entries: step 0 is an overview, 1 to 48 are numbered steps)

0. What you are building
1. Test your servos first
2. Tower nuts into the base
3. Yaw servo into the pocket
4. Screw the yaw servo in from below
5. Foam tape pads on the base
6. Yaw hub on the horn
7. Cross disc into the hub
8. Nut and shaft
9. Bearings into the tower
10. Tower over the shaft
11. Turntable and bolt
12. Cheek nuts into the rear beam
13. Shoulder servos
14. Oldham hubs on the horns
15. Oldham discs onto the hubs
16. Upper arm: nuts
17. Elbow servos into the cradle
18. Shoulder bearings into the plates
19. Upper-arm plates
20. Timing rest on the turntable
21. Upper arm onto the turntable
22. Pinions into the cheeks
23. Pinion screw and nut, left cheek
24. Pinion screw and nut, right cheek
25. Cheeks onto the turntable: gear timing
26. Cheek screws
27. Raise the arm (the rest comes off)
28. Forearm: nuts
29. Wrist pitch servo
30. Left forearm plate
31. Forearm onto the elbow
32. Right forearm plate
33. Roll servo into the wrist bracket
34. Bracket onto the wrist servo
35. Gripper frame onto the roll horn
36. Gripper servo
37. Fingers
38. Camera onto the cover
39. Cover
40. Mast
41. Mast corner and boom
42. A010 on the boom
43. Tape the base to the desk
44. Wiring
45. Check directions
46. Zero each joint
47. Home, then watch it work
48. Trim the shoulder pair, then park

## 2. What changed

- The spring is gone from the guide: no spring step, no spring post, fin or pins. The shoulder is now steps 13 to 27: shoulder servos, Oldham hubs on the horns, Oldham discs on the hubs, nuts in the upper arm, elbow servos, 608 bearings into the plates, plates, timing rest, upper arm onto the turntable, pinions and bearings into the cheeks on the bench, M3x30 core nut and screw (one step per cheek), the cheeks slid in with the gear timing marks matched, the cheek foot screws, and "Raise the arm", which turns the gears from the timing pose to home.
- Everything from the turntable to the cheek screws is built at the timing pose (shoulder 42.5 degrees up, pinions at their zero). A new `pinion` link is driven by the shoulder angle (pinion angle = -2 x (shoulder - 42.5 deg)); the page (`index.html`), the checker (`verify_guide.py`) and `check_page.js` all use the same `drive` field in `guide.json`.
- New step 1, "Test your servos first", on the printed test stand (`practice/SERVO_TEST_STAND.md`).
- `holes.py` is now a wrapper around `cad/holes_v3.record_all()`; it no longer imports the removed spring module.
- Fastener counts now match `BOM.md` and the CAD: 72 M2x6, 36 M3 nuts (34 in slots, 2 in the pinions), 16 steel and 18 aluminium M3x12, 3 M3x30 (yaw shaft bolt, one per pinion), 1 yaw shaft nut, 8 x 608, 6 tape pads. BOM.md had stale counts and a missing yaw nut row; both fixed, printed totals 853 g at 30 % infill, 897 g at 50 % (917 g with the fit coupon).
- Docs: `README.md` (part list, print list for the v3 STLs, regenerate command), `NOTES.md` (v3 banner, assembly order, build guide section, fasteners, files, not-verified list; v2 numbers marked as v2), `BOM.md`, comments in `cad/params.py`, `cad/holes_v3.py`, `cad/check_screws.py`, step references in `control/pairing.py` and `practice/FIRST_POWER_UP.md` (zero step is now 46). The v2 history reports were not touched.
- Grasp animation regenerated (`build-guide/grasp_anim.json`, 290 frames).

## 2b. This pass (final CAD: in-plane yaw Oldham, timing rest)

- Yaw coupler steps 6 to 8: hub on the servo horn (two U pockets on x), loose cross disc into the hub (4-fold symmetric, either way up), then the shaft flange teeth into the disc with the pockets on y; the shaft turned 90 degrees stands 3 mm proud, so it cannot go in wrong. Shoulder Oldham steps 14 and 15 and the pinion nut steps 23 and 24 follow the nut channel and round access hole to the hex pocket.
- Timing rest: `cad/timing_rest.py`, two identical printed C-clips (qty 2, 3.3 and 3.5 g, 34.3 x 52.3 x 9.8 mm, printed on the side, no supports, no hardware). Each has a V-notch (face A under the upper-arm spacer, face B behind it) at the spacer's lower-rear corner, so the arm CoM sits in a stable window of about -8.9 to +13.6 mm. The notch opens straight up at the timing pose: the arm lowers vertically, and after "Raise the arm" the clips pull off forward. They fit only one way (a clip on each side of the turntable, both fully seated or not at all). Checked by `cad/check_timing_rest.py` (fit gaps 0.25 turntable, 0.30 spacer, 0.34 tower; lowering, raising 42.5 to 90 and pull-out sweeps 0 mm3; statics) and `check_print`. Listed in BOM.md and README as an assembly aid, kept separate from the arm totals.
- Page and checker: items can carry a `gone` field (step, t0, dur, path) so a part is removed again; `index.html`, `verify_guide.py` (`item_state`, movers) handle it. A new `aid` colour marks the clips.
- yaw_shaft 20 mm bridge note is in NOTES.md print notes and the guide intro.
- `regenerate.sh` now also exports the rest, renders it and runs `check_timing_rest.py`.
- Stale text fixed (dog coupler, notches, spring wording in FEA and CAD comments, v2 headings in NOTES.md, BOM.md yaw wording and fastener counts).

## 3. Check results (final tree)

- `verify_guide.py`: No problems found (115 seated overlaps, all fasteners in holes, threads or press fits; no part passes through another on any step path, including the rest going on and off; every screw reachable; every step camera shows its new parts). Storyboard `step_00.png` to `step_48.png`.
- `check_page.py`: page maths agree with the checker (0 visibility mismatches).
- `check_screws.py`, `check_print` (yaw_shaft bridge known, timing_rest clean), `check_oldham`, `check_test_stand`: pass. `check_shoulder.py`: exit 0 (about 12 minutes); distal-part hits at the folded corner are a known CAD matter, not changed.
- `check_timing_rest.py`: PASS (see above).
- `practice/pc_arm/test_pc.py`: 16 of 17 on a full run; the one miss ("a normal move", fake serial, no reply from the servos) passed twice when run alone (7.4 s quick, 9.3 s slow, 3.1 s echo), so it was load timing on the fake adapter. Needs `xvfb-run` for the camera tests, PYTHONPATH `sim:control:software-guide/snippets` and a temporary `arm -> .` symlink (removed). `control/test_pairing.py`: pass.

## 4. Renders (`out/renders/`, from `cad/make_renders.py`, `cad/render_shoulder.py`, `cad/render_test_stand.py`)

- `arm_home_iso.png`: the whole arm in the home pose.
- `shoulder_exploded.png`: one shoulder side pulled apart outward from the servo: servo, Oldham hub, Oldham disc, upper-arm plate with the gear sector and its bearing, pinion with its core screw, the pinion bearing, the cheek. `shoulder_side_home.png` is the same side assembled.
- `test_stand_iso.png` (servo with lever), also `test_stand_lever_up.png`, `test_stand_side.png`, `test_stand_horn_side.png`, `test_stand_gauge_on.png`.
- `timing_rest_in_use.png`: the clips holding the upper arm at the timing pose. `yaw_coupler_exploded.png`: hub, cross disc, shaft flange.
- Arm renders (`arm_home_iso`, `arm_reaching`, and so on) were redone on the final tree.

## 5. Assembly problems found (reported, not fixed)

1. The timing rest holds the arm only if both clips are fully seated before the arm is lowered; it is a printed part with 0.25 to 0.34 mm gaps, so a warped or elephant-footed print may need a little filing. It must come off before the arm is raised (step 27 says so).
2. The gear mesh at step 22 is rigid-body clean in the checker, but the pinion teeth and sector teeth have to drop in at the marked gap while the cheek slides sideways with the hub discs entering the pinion slot at the same time. Whether that is easy with real prints is not modelled (tooth tip clearance is a single mesh). A one-tooth error leaves the arm 22.5 degrees off; the guide says how to see it.
3. The M3x30 core screw goes in from outside the cheek, through the cheek end wall, so it is built on the bench before the cheek goes on. Once the cheek is on the turntable the screw head is still reachable (checked), but the nut cannot be fitted from there.
4. The yaw cross disc is loose and 4-fold symmetric; it can be dropped into the hub before the shaft is placed, which the guide does, but it can fall out if the base is turned over before step 8.
