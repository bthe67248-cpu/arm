# FEA report: 6-axis arm (v3 section first, then the v2 report)

All numbers come from `fea/results/*.json` (re-run with `python run_models.py <model>`, `run_shoulder.py`, `run_yaw.py`, see README.md).

## v3 shoulder, turntable and yaw drive (final geometry, branch v3-fea)

### Plain summary

The v3 shoulder has no spring. Each of the two shoulder servos drives its own pinion (2:1 gear to a 32-tooth sector on the upper-arm plate) through a printed Oldham coupling; the pinion runs in a cheek screwed to a reinforced rear beam of the turntable (variant e3). The yaw drive was also changed, from the v2 two-dog coupler to an in-plane Oldham coupler (hub, floating cross disc, shaft flange).

Result, from FEA runs on the final CAD solids (every number below is in `results/sh_fin_*.json` or `results/yawo_*.json`):

- **Everything meets its requirement on the smoothed stress, and nothing has a large margin on the hold case.** Hold (0.44 N m at the pinion, creep allowables 10 / 4.4 MPa, SF >= 1.0): the lowest parts are the pinion journal (1.11), the turntable (1.18), the Oldham disc (1.20) and the hub (1.52). Stall (1.18 N m, abuse allowables, SF >= 1.5): the lowest are the yaw shaft (1.56, only 4 % over), the Oldham disc (2.02), the turntable (2.03) and the yaw hub (2.06). Every other number is higher.
- The **raw and far-from-patch** readings are below 1 on many parts (disc 0.10, plate 0.13, pinion 0.45, hub 0.56). They are the singular peaks at tie and patch edges, which do not converge with the mesh (the same behaviour as in section 2 below), and the smoothed value is the one to design with, as in v2. They are listed so nobody has to wonder, not because they predict a break. The weakest honest statement is that the smoothed margins on the hold case (1.1 to 1.5) are thin for a creep case on printed PLA, and the first real test should load the pinion, the disc and the turntable beam.
- Why v2 changed: (1) the v2 yaw coupler with two dogs and 0.14 mm of slot clearance has only one dog touching in 79 % of the sampled builds (`results/yaw_dogs_v2.json`), so one dog carries the whole 1.47 N m stall (181 N); the yaw shaft stall SF with one dog is 1.4, below 1.5. The Oldham coupler cannot do that: it takes up to 0.6 mm of offset in both axes by sliding and always loads two opposite teeth as a couple. (2) The turntable with the shoulder servos behind the hub carried the shoulder reaction in thin plate walls: the first layout had SF 0.54 on hold and 0.82 on stall. The reinforced rear beam (e3) with raised feet, key grooves and cheek screws brings it to 1.18 and 2.03.
- **Lash** at the tool (335 mm), measured on the CAD solids (`fea/lash.py`, `results/lash.json`): shoulder Oldham 5.9 mm (1.00 deg at the joint), 8.0 mm with the gear mesh; yaw 12.4 mm (2.11 deg, +-6.2 mm; v2 had 11.7 mm, +-5.8 mm). The pair trim does **not** remove the shoulder lash: it moves 2 servo counts against about 40 counts of play. Nothing removes the yaw lash except approaching a target from one side.
- **Mass:** 903 g at 50 % infill (925 g with the fit coupon), limit 950 g. The arm is 130 mm wide at the shoulder (cheek outer faces), 132.2 mm with the screw heads.
- **Swing:** with the geared shoulder the up-and-down mode goes from 3.74 to 4.97 Hz (50 g, arm straight out); the side mode stays at 3.25 Hz (v2 model 3.31 Hz).

### Per part, final geometry (smoothed governs; raw / far explained above)

Cells are minimum SF over the cases of the category, in the order smoothed / raw (integration-point maximum) / far (raw without the elements next to the load and clamp patches). Required: hold >= 1.0 and yaw dynamic >= 1.0, stall >= 1.5. Smoothing radius: pinion 0.5, plate 0.6, cheek 0.8, hub, disc and yaw parts 0.5, turntable 1.5 mm. Pinion: tip load and pitch-point load, each at 0, 150 and 300 N screw preload; the table shows the worst, which is the pitch-point load at 0 preload (the M3x30 is only snug). The pinion with the M3x30 as steel core is a supplement (steel credit is not taken in the headline). Yaw cases: dynamic 0.356 N m (category dynamic), stall 1.47 N m (abuse).

| Part | Hold: smoothed / raw / far | Governing (hold) | Stall: smoothed / raw / far | Governing (stall) |
|---|---|---|---|---|
| pinion L/R, steel-free (M3x30 clamp, pitch-point and tip loads) | 1.11 / 0.45 / 0.59 | journal_root (a_hold_HPSTC_P0) | 1.87 / 0.75 / 0.99 | journal_root (b_stall_HPSTC_P0) |
| pinion with steel core (supplement) | 1.13 / 0.45 / 0.59 | journal_root (a_hold_HPSTC_P0) | 1.90 / 0.76 / 0.99 | journal_root (b_stall_HPSTC_P0) |
| Oldham hub (shoulder_coupler) | 1.52 / 0.56 / 0.56 | root (a_hold) | 2.55 / 0.93 / 0.94 | root (b_stall) |
| Oldham disc (shoulder_oldham) | 1.20 / 0.10 / 0.10 | pin_tongues (a_hold) | 2.02 / 0.16 / 0.16 | pin_tongues (b_stall) |
| cheek L/R | 1.75 / 0.45 / 1.15 | rear_block (a_hold_+) | 2.81 / 0.88 / 1.81 | tongue (b_stall_-) |
| upper-arm plate L/R (sector) | 2.88 / 0.13 / 0.75 | tooth_root_band (a_hold_k15) | 4.83 / 0.22 / 1.25 | tooth_root_band (b_stall_k15) |
| turntable (rear beam e3) | 1.18 / 0.24 / 0.46 | plate_hub (a_hold_both) | 2.03 / 0.26 / 0.65 | plate_hub (b_stall_L+) |
| yaw hub (horn_coupler), dynamic / stall | 3.78 / 0.69 / 0.69 | teeth (dyn) | 2.06 / 0.37 / 0.37 | teeth (stall) |
| yaw cross disc, dynamic / stall | 3.99 / 0.64 / 0.64 | stubs (dyn) | 2.17 / 0.35 / 0.35 | stubs (stall) |
| yaw shaft flange, dynamic / stall | 2.85 / 0.71 / 0.71 | journal (dyn) | 1.56 / 0.39 / 0.39 | journal (stall) |

Margins read at the smoothed value: pinion hold 1.11 (stall 1.87, needs 1.5, so it passes), Oldham disc hold 1.20, turntable hold 1.18, yaw shaft stall 1.56 (needs 1.5). All required values are met; no requirement fails. The yaw shaft stall margin of 0.06 is the thinnest.

How the final geometry was established: the cheek, plate, turntable (e3), disc and hub solves of `sh_tt_e3`, `sh_plate`, `sh_disc`, `sh_hub` were checked against the final CAD by mesh md5 and part volume (identical), and their cached solutions were re-read into `sh_fin_*.json`; the cheek, pinion (with the nut access hole, channel and M3x30 core) and plate were solved again, and the yaw hub, cross and shaft were solved on the final yaw geometry (`yawo_*.json`, h 0.38 to 0.45 mm in the teeth). The old v2 rows for `horn_coupler` and `yaw_shaft` (dog coupler) and the dog models were removed from `results/summary.md`, `models.py` and `run_models.py`.

### What changed from v2 and why

| Part | v2 | v3 | Why |
|---|---|---|---|
| Shoulder | spring + direct drive, horn coupler dogs | 2:1 gear, one pinion per servo, Oldham hub + disc, cheek, sector plate | torque at the joint halves per servo, no spring, the pair can carry the arm |
| Turntable | plate with spring post | e3 rear beam, raised feet, key grooves, cheek screws, no spring post | SF 0.54 / 0.82 (hold / stall) in the first layout, 1.18 / 2.03 now |
| Yaw coupling | two dogs in two shaft notches | hub, cross disc, shaft flange (in-plane Oldham) | one-dog finding: 79 % of builds, stall SF 1.4 < 1.5 |
| Yaw shaft | shaft with two dogs | flange with tooth pairs (D flat kept at the top), M3x30 bolt, 7 mm nut recess | the Oldham needs a flange |
| Base block | plain top over the yaw servo | round cup r 14.8 above the yaw servo | room for the wider hub and flange |

### Lash

| | Formula (2c/r) | Measured on the CAD solids | At the tool (335 mm) |
|---|---|---|---|
| Shoulder hub stage (at the pinion) | 1.24 deg | 0.53 deg (first touch at the disc groove-floor fillet); 1.17 deg without the fillet | |
| Shoulder pinion stage (at the pinion) | 1.58 deg | 1.47 deg | |
| Shoulder Oldham at the joint | 1.41 deg | 1.00 deg (1.32 deg on straight walls) | 5.9 mm (7.7 mm straight walls), formula 8.2 mm |
| Gear mesh at the joint | | 0.36 deg | 2.1 mm |
| Shoulder total | | 1.36 deg (1.68 deg straight walls) | 8.0 mm (9.8 mm) |
| Yaw (two stages of 1.06 deg) | 2.41 deg | 2.11 deg | 12.4 mm, +-6.2 mm (v2 11.7 mm, +-5.8 mm) |

The shoulder trim, which the earlier text called the fix, preloads both meshes and both Oldham stages, but at 6 mN m per count and MAX_TRIM 2 it closes a few per cent of about 40 counts; at a loaded pose both servos push the same flank anyway. What actually keeps the arm quiet is gravity, which always loads one flank, so the lash only appears on a reversal (8 mm at the tool). The yaw lash (+-6 mm) is not reduced by anything but the control code. No redesign was made: the 0.10 mm clearance can be halved (to 0.05 mm) if the fit coupon (piece I) shows it slides.

### Checks on the final CAD

`build.py`: all parts valid, `out/stl` regenerated with no change. `check_print.py`: 0 problem regions in 29 of 30 parts; **`yaw_shaft` has one**: its flange ceiling at 3.3 mm above the bed (448 mm2, reach 10.3 mm) is a bridge when the shaft stands on its teeth; print it with bridging on or a 3 mm support (it is a print risk, not a strength risk). `check_screws.py`: 0 problems (68 M2, 36 M3 with nut in this file, plus 4 camera screws); BOM counts match (72 M2, 34 M3x12, 36 hex nuts, 3 M3x30). `check_oldham.py`: all offset combinations 0.0000 mm3, the 90 deg shaft shows 280 mm3 (cannot go down, which shows the mistake). `check_shoulder.py`: minimum clearances 0.50 mm (plate vs turntable wall, hub vs wall), no shoulder part hits any other in the grid. `joint_ranges.py`: yaw free to +-180 at stowed and mid poses. `sim/run_all_checks.py` (full run, 416 s): all 8 steps ran; shoulder peak torque per servo 0.31 N m at 0.8 s moves and 0.43 to 0.45 N m at 0.5 s moves is over the 0.294 N m line used there (warnings, not crashes); static 50 g 0.187 N m per servo (63 %), tipping margin 4.6 mm dynamic, 18.9 mm static. `control/test_pairing.py`: ok; it warns that the 0.7 N m shoulder torque limit is not yet in the firmware. `build-guide/verify_guide.py` (report only): 7 problems, all in the v2-text guide (spring step, nut and screw totals), which another clone rebuilds.

### Open risks

- The hold cases have thin margins on a creep allowable (pinion 1.11, turntable 1.18, disc 1.20). They are a calculation for printed PLA with linear, bonded, homogenised infill, no screw preload and no layer-bond reduction beyond the orthotropic allowables. Test them under 0.44 N m at the pinion before trusting them.
- Yaw shaft stall SF 1.56 against 1.5. The yaw dynamic case used 0.356 N m; the final-mass sim now reports a yaw peak servo torque of 0.19 N m at 0.8 s moves and 0.476 N m at 0.5 s moves (v2 reference 0.452 on the same measure). Scaling the yaw dynamic SF by 0.356/0.476 still leaves 2.1 (shaft) and 2.8 (hub), above 1.0. The loads were not regenerated with `loads.py`.
- The pinion is checked at 0, 150 and 300 N screw preload; the steel M3x30 clamp is snug (about 0.15 N m), and no preload credit is taken. A metal 8 mm journal pin would remove this risk.
- Disc groove-floor fillet 0.037 mm from the hub tongue edge (fit risk). Disc raw SF 0.10 is the singular peak at the disc tongue edges (smoothed 1.20 / 2.02); a larger edge radius was not tried.
- Yaw shaft flange bridge on the print.
- Lash as above; the firmware torque limit is missing.
- The v2 body of this report (sections 1 to 8) still holds for the arm links, fingers, wrist and tower; its rows for the turntable, upper arm plates, `horn_coupler` and `yaw_shaft` are v2 history and are replaced by the table above.


---

## v2 report (branch v2-fea; arm links, wrist, fingers and tower still valid, see the last open-risk bullet above)

### FEA report: 6-axis arm, 8 x HD1910M (branch v2-fea)

All numbers come from `fea/results/*.json` (re-run with `python run_models.py <model>`, see README.md). cad/ and sim/ untouched.

## 1. Method and assumptions
- CadQuery part (straight from `cad/parts.py`, link frame) -> STEP -> gmsh 2nd-order tets (curvature sizing, global h 1.5-2.0 mm, 0.8 mm balls at the finger gear/pad) -> CalculiX 2.21 linear static (SPOOLES).
- PLA orthotropic per part: layer normal from `build.PRINT_ROT`, E = 3200 MPa in-plane, 2600 across layers, G 1185/950, nu 0.35/0.30; density set so each part has the 50 % infill mass of `cad/mass.py` (7.8 g plate, 17.5 g elbow cradle, ...). The 50 % infill is homogenised into the solid (no infill pattern is modelled, so stiffness is the solid-wall value: optimistic for flexure of thin printed walls, see 6).
- Real BCs: horn bolt circles as rigid patches (fixed at the proximal servo, loaded at the distal servo), servo case screw faces (4 holes) as rigid patches, M3 clamps plate/spacer/cradle as *TIE discs. Servo mass lumped at its patch.
- Loads from the sim (`loads.py`: MuJoCo `mj_inverse` + `cfrc_int` per joint): (a) straight, level, 50 g; (b) worst instant of the `check_motion` 0.5 s and 0.8 s moves incl. link inertia; (c) servo stall 1.47 N m against a blocked link, both signs, gravity included; (d) 10 N lateral push at the tip. 6 unit wrenches per interface + body-force cases are solved once and superposed, so a case costs nothing.
- Allowables: static 10 MPa, transient/push 20 MPa (in-plane; across layers scaled 20/45 = 8.9 / 4.4 MPa), abuse 45 / 20 MPa with SF >= 1.5. Three stress readings: raw integration-point, far from clamp patches, 1.5 mm volume-smoothed. The raw maximum is a singularity at tie edges, patch edges and re-entrant corners and does not converge with the mesh; smoothed is the number I design with, raw is the pessimistic bound.

## 2. Mesh convergence (compliance converges, smoothed stress nearly, raw does not)
| model | h mm | SF smoothed (static / stall / push) | SF raw (stall / push) | tool deflection static / push mm |
|---|---|---|---|---|
| wrist_bracket | 2.5 | 22.4 / 9.9 / 1.50 | 2.36 / 0.38 | 0.033 / 0.42 |
| wrist_bracket | 1.5 | 22.0 / 9.6 / 1.54 | 2.10 / 0.33 | 0.034 / 0.44 |
| wrist_bracket | 1.0 | 21.2 / 9.5 / 1.44 | 1.75 / 0.27 | 0.035 / 0.46 |
| upper_arm | 3.0 | 9.1 / 5.5 / 4.2 | 1.82 / 0.98 | 0.682 / 0.865 |
| upper_arm | 2.0 | 9.8 / 6.3 / 3.9 | 1.49 / 0.93 | 0.678 / 0.857 |

Compliance moves <= 5 % (stiffness is right); smoothed SF within about 10 %; raw SF falls with refinement (the peaks are at bolt clamps). The lowest raw SF in the arm, 1.49 on an upper-arm plate under elbow stall, sits at the M3 clamp edge (x 78, z 8, inner face); a hand check of that screw (147 N per screw on a 3.4 x 4 mm bearing area = 11 MPa) agrees with the smoothed 8 MPa, not with the raw peak. Hole/countersink Kt is not resolved.

## 3. Per part (min SF over the cases of each category: raw / far from clamps / smoothed)
| part | a static | b dynamic | c stall (req 1.5) | d push |
|---|---|---|---|---|
| upper_arm | 2.42 / 2.42 / 9.8 (upper arm plate R) | 2.15 / 4.08 / 10.4 (elbow cradle) | 1.49 / 1.49 / 6.2 (elbow cradle) | 0.93 / 1.41 / 3.9 (elbow cradle) |
| forearm | 3.99 / 3.99 / 19.2 (forearm plate R) | 7.86 / 7.86 / 24.8 (forearm plate L) | 2.91 / 3.09 / 9.1 (forearm plate L) | 2.12 / 2.41 / 5.1 (wrist cradle) |
| wrist_bracket | 4.71 / 6.77 / 22.0 (wrist bracket) | 7.44 / 19.41 / 41.5 (wrist bracket) | 2.10 / 2.62 / 9.6 (wrist bracket) | 0.33 / 0.87 / 1.5 (wrist bracket) |
| roll_link | 4.24 / 7.51 / 15.8 (gripper frame) | 6.97 / 12.73 / 33.8 (gripper frame) | 0.39 / 0.75 / 1.7 (gripper frame) | 0.60 / 1.11 / 2.4 (gripper frame) |
| finger_L | 9.21 / 9.21 / 17.8 (finger L) | 12.27 / 12.27 / 23.7 (finger L) | 0.63 / 0.63 / 5.0 (finger L) | 1.57 / 1.57 / 3.1 (finger L) |
| finger_R | 7.50 / 7.50 / 15.8 (finger R) | 10.00 / 10.00 / 21.0 (finger R) | 1.40 / 1.40 / 4.7 (finger R) | 0.83 / 0.83 / 2.8 (finger R) |
| turntable | 1.23 / 2.31 / 3.6 (turntable) | 2.18 / 5.16 / 6.9 (turntable) | 1.07 / 1.98 / 3.2 (turntable) | 0.25 / 0.79 / 1.3 (turntable) |
| tower_upper | 2.58 / 2.58 / 7.1 (tower upper) | 5.32 / 5.32 / 14.4 (tower upper) | 2.09 / 2.09 / 5.8 (tower upper) | 4.43 / 4.99 / 12.9 (tower upper) |

Max stresses per body with the layer direction (in-plane principal, across-layer normal, interlaminar shear) are in `results/summary.md`; utilisation maps in `results/map_*.png`.
Reading: static/dynamic/push SFs are all >= 1 on the smoothed value, usually 3-40. Stall (needs 1.5): every part passes on the smoothed value (lowest: gripper frame 1.7, finger L 5.0, turntable 3.2); raw values below 1.5 (gripper frame 0.39, finger L 0.63, yaw coupler 0.93, yaw shaft 0.75, turntable 1.07, upper-arm plate 1.49) are at rigid-patch / clamp / point-load edges and are not resolved by this model. Needs a real test, not more FEA: the gripper frame back plate at the horn screws, finger L gear tooth (61 N tooth force at stall), yaw shaft D flat. Weakest part under the 10 N side push is the wrist bracket (smoothed SF 1.5, raw 0.33); the corner is the cross plate / side plate junction at the roll-servo screws.
Part masses are tiny (plates 7-8 g, cradles 15-18 g, bracket 13 g, frame 18 g, cover 13 g), the plastics are lightly stressed (smoothed utilisation <= 0.26 almost everywhere, 81-100 % of every part's volume < 10 % utilisation).

### Tool-centre deflection contributed by each part's plastic (mm)
| part | (a) static 50 g (z) | (d) 10 N push (y) |
|---|---|---|
| turntable | 0.68 | 4.94 (yaw twist 14.5 mrad) |
| upper arm | 0.68 | 0.86 |
| forearm | 0.25 | 0.45 |
| wrist bracket | 0.034 | 0.44 |
| roll link | 0.046 | 0.19 |
| finger L / R (tip) | 0.04 | 0.43 / 0.49 |
| sum | about 1.7 | about 7 |

## 4. Natural frequencies and what dominates the swinging
Beam network of the 6x6 link flexibilities + lumped masses, joints as torsional springs at the sim servo stiffness (KP = 8 N m/rad per servo, `sim/servo.py`), base clamped, 50 g payload, arm stretched out (`modal.py`, `results/modal.json`):
- First modes: **3.24 Hz (side, yaw-dominated) and 3.71 Hz (vertical, shoulder + elbow)**, then 21.8 Hz (elbow/wrist), 54.9 Hz, 97 Hz.
- Plastic only (servo joints rigid): 14.0 / 15.8 / 82 Hz; servo only (links rigid): 3.28 / 3.85 / 22.6 Hz. So the swing is the servo position loop: TCP compliance z 12.1 mm/N servo vs 0.93 mm/N plastic, y 14.0 vs 0.62 mm/N (plastic = 7 % / 4 %). In z the servo share is upper arm 7.0, forearm 3.2, wrist 2.0 mm/N; in y it is all yaw 14.0 mm/N. Largest plastic terms: turntable (0.31 z / 0.48 y mm/N), upper arm (0.35 z), forearm 0.18 z.
- Sensitivities (`results/modal_sens.json`, f1/f2): servo stiffness x2: 4.43 / 5.07 Hz, x0.5: 2.38 / 2.67; plastic stiffness x2: 3.37 / 3.78 (+4 %); 5.6 g lighter links: 3.26 / 3.73 (+0.6 %); payload 0 g: 3.87 / 4.59, 100 g: 2.84 / 3.19.
- Validation of the beam model: CalculiX *FREQUENCY of the upper-arm link (clamped at the horns, 0.3 kg lumped at the servos) gives 55.9 / 63.8 Hz against 57.4 / 64.1 Hz from its 6x6 flexibility with 0.24 of the link mass (y / z bending); `validate_modal.py`.
- Backlash: plastic is not the limit, so gear backlash and servo deadband matter. Not measured (no data in the repo). As a scale, 0.5 deg at the yaw servo moves the TCP (335 mm) by 2.9 mm, at the shoulder 2.9 mm, at the elbow (225 mm) 2.0 mm, at the wrist (125 mm) 1.1 mm; that is the same order as the whole plastic deflection under the push.
- Base block (1767 g, 68 % of the 2586 g model): in a clamped base it does not enter the swinging at all, so hollowing it changes nothing in these modes. If the base rocks on its four rubber feet or on the table, that is an extra compliance this model does not contain; I did not model it and did not verify the tipping margin of a hollow base.

## 5. Prototypes (re-run through FEA; `proto_links.py`, `proto_wrist.py`)
Shoulder torque saved is the static change of the straight-arm torque per servo (baseline 359 mN m shoulder, 183 elbow, 138 wrist) from the MuJoCo mass/COM edit; grams at 50 % infill.
| variant | change | grams | shoulder torque | stall SF sm | push SF sm | TCP deflection static / push |
|---|---|---|---|---|---|---|
| upper arm v1 | plate slots 9 -> 15 mm tall (same ends, 3.5 mm rails), cradle rear-block pockets (|y| 11-18) + wall windows | -2.2 | -0.62 mN m | 6.1 / 8.8 (was 6.3 / 8.8) | 3.9 (3.9) | 0.75 / 1.00 mm (was 0.68 / 0.86) |
| forearm v1 | same | -2.1 | -1.7 (elbow -0.56) | 8.1 (10.7) | 2.9 (5.1) | 0.29 / 0.71 (0.25 / 0.45) |
| forearm, plates only | slots only | -0.8 | -0.53 | 10.7 | 5.1 | 0.27 / 0.52 |
| forearm, cradle only | pockets + windows | -1.3 | -1.16 | 8.1 | 2.9 | 0.27 / 0.65 |
| wrist bracket v1 | 6 x 4 mm outer flanges on the cross plate + 10 x 8 window | +1.4 | +1.56 | 11.5 (10.1) | 1.59 (1.59) | 0.032 / 0.437 (0.034 / 0.437) |
| roll link v1 | 2 floor windows (frame) + camera-tray wall windows (cover) | -1.3 | -1.78 (elbow -1.08, wrist -0.89) | 1.59 (1.71) | 2.4 (2.5) | 0.046 / 0.205 (0.046 / 0.192) |
| turntable v1 | hub boss r 14.5 + 2 outer rear gussets | +1.7 | 0 | 3.1 (3.2) | 1.6 (1.6) | 0.59 / 4.28 (0.68 / 4.94) |

Verdict (honest): the links are so lightly stressed that material can be removed, but the print is mostly walls, so little mass comes out: all lightening together is about 5.6 g (links 4.3, roll link 1.3) = 0.2 % of the arm, about 4.1 mN m (1 %) of the shoulder torque and +0.6 % on f1, at a cost of 10-55 % more link flexibility in the push direction (forearm cradle pockets +43 %). I would take only the roll-link windows (-1.3 g at the far end is the best torque per gram) and the plate slots; I would NOT take the cradle rear-block pockets. The wrist-bracket flange does nothing (stiffness unchanged to 0.1 %, +1.4 g): its push stress is at the roll-servo screw patch, not in plate bending; reject it. The turntable boss/gussets cut yaw twist deflection 13 % for 1.7 g: not worth it, because the servo (14 mm/N) dominates 30:1. The one real stiffening lever on the plastic side is the turntable (largest plastic term, 4.9 mm of the 7 mm push); the lever that matters for swinging is the servo loop (stiffness x2 = f x 1.37), then payload/reach.
Roll-link v1 stall SF fell 1.71 -> 1.59 (one point near the 1.5 limit; part of that is mesh noise between two different meshes), so it is safe only if the squeeze stall is treated as a rare event. All prototypes keep screws, nut slots, horn patterns and print orientation (windows go along the print direction, no supports).

## 6. Not verified / limits
- Bolted joints are idealised (tie discs, rigid patches): clamp-edge and screw-bearing stresses are not resolved (raw peaks); no hole Kt, no friction/preload, no unilateral contact, no screw failure.
- Infill is homogenised; real 50 % infill printed walls are less stiff in flexure than this solid, so deflections are optimistic and frequencies slightly high for the plastic part (plastic is only 4-7 % of the compliance, so f1 moves little).
- Linear small-deflection analysis; PLA creep, fatigue, humidity/temperature not modelled (sustained 10 MPa is the only creep guard). Interlaminar strength is the 20 MPa allowable, not tested.
- Servo: gear compliance, backlash, deadband, real P-gain (KP = 8 N m/rad per servo is the sim's value) not measured; the swing frequencies scale with it. Base/table rocking not modelled.
- Link own-mass dynamics approximated from specific force (a - g) at the link frame; payload 50 g rigid at the TCP.
- Fingers: pad / gear-tooth loads are point patches; tooth bending is not resolved. Yaw coupler/shaft push case is capped at the 1.47 N m servo stall.
- Gripper frame mesh needed straight-sided mid-nodes (an inverted curved tet).
- Turntable mesh also falls back to straight-sided mid-nodes for the prototype.
