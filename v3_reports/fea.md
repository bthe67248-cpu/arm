# v3 FEA report

Strength analysis of the v3 shoulder, turntable and yaw drive on the final CAD. The full method, the mesh studies and the v2 arm-link results are in `fea/REPORT.md`; the lash script is `fea/lash.py`.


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

