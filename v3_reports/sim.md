# v3 simulation and control: geared shoulder, no spring

Branch `v3-sim` (from `8ad540f`). Everything here is simulation. Rerun all of it with `python sim/run_all_checks.py` (about 10 minutes; `--quick` skips the two slow checks). The numbers come from `sim/results_*.json`; the v2 (spring, direct drive) results are kept in `sim/v2_reference/` and embedded as `v2_*_reference` in the new JSONs.

## 1. What changed in the model

- **Gear.** Each shoulder servo drives its own pinion (`j2_pinion_L/R` bodies, hinge `j2_pinion`) and an equality constraint ties the pinion to the shoulder joint: pinion angle = -R (q2 - 42.5 deg), R = `SH_RATIO` = 2. The shoulder motors act on the pinion with gear = `SH_EFF` = 0.95 (new constant in `cad/params.py`), so joint torque = R x 0.95 x servo torque. Because the pinion is a real body, the armature is reflected as x R^2 and joint friction as x R by the constraint, and the servo position loop sees the servo angle. This is in all of `arm.xml`, `arm_i30.xml`, `arm_free_base*.xml`, `arm_taped_base.xml` and the URDF (pinion mimic joint and effort limit).
- **Servo layer (`sim/servo.py`).** `servo_torque` saturates at the servo's own limits (rated 0.294 / 0.363 N m at 6 / 7.4 V; a 0.7 N m shoulder torque limit; stall supplier 1.18 / 1.47, BAM fit 0.74 / 0.91). `ServoBank` runs the loop on the servo angle for all 8 servos, with an optional lash dead band (+-0.37 deg on each shoulder servo's sensed arm angle, a backlash operator: it models the position error, not impacts). Lash is on in the motion and grasp checks and off in the static checks.
- **Spring removed** from `build_model.py`, `servo.py`, all checks, `relief_lib.py`, `control/`, `practice/`, the guide and the `cad/joint_ranges.py` shim. Deleted: `spring_opt/phys/table.py`, `study_counterbalance/motion_spring/spring_final/spring_tolerance.py`, `study_elbow.py`, `grid_cache.py/.npz`, `check_spring_clearance.py`, `trim_helper.py`, `control/spring.json` and their results.

## 2. Static torque (`check_torque.py`, per servo, 6 V rating 0.294 N m)

| | v3 geared | no spring, no gear | v2 spring |
|---|---|---|---|
| Shoulder, arm straight out, 0 g | 0.143 | 0.272 | 0.062 |
| 25 g | 0.165 | 0.314 | 0.103 |
| 50 g | 0.187 (63 %) | 0.355 | 0.144 |
| 100 g | 0.230 (78 %) | 0.437 | 0.226 |
| Whole range worst, 50 g: shoulder | 0.187 (at 0/0/0) | 0.355 | 0.191 (spring over-lifting, folded) |
| elbow / wrist | 0.181 / 0.137 | same | same |
| Max payload straight out, 6 V | 152 g (elbow limits) | 13 g (shoulder) | 141 g |
| 7.4 V | 215 g (elbow) | 55 g | 183 g |
| 50 g reach at table (z 25 and 60), 6 V and 7.4 V | 320 mm (full reach) | not reached | 320 mm |

The gear fully replaces the spring for torque: the shoulder is no longer the limit, the elbow is. Table picks: for a 25 mm TCP height, 140 / 200 / 300 mm reach, 472 / 359 / 189 g at 6 V (rated); at 60 mm height 428 / 309 / 179 g; trim 2 costs about 28 g at the short reaches. The shoulder holds more of its torque margin at the cost of speed (section 4).

## 3. Motion (`check_motion.py`, 50 g, 100 Hz bus, lash on, gravity feed-forward on)

| move time | V | bus peak / mean (limit 5 A) | shoulder peak per servo | worst tracking error | v2 peak / mean |
|---|---|---|---|---|---|
| 1.2 s | 6.0 | 0.79 / 0.41 A | 0.242 N m | 2.8 deg | 0.60 / 0.39 A |
| 0.8 s | 6.0 | 1.16 / 0.43 A | **0.308 N m (over 0.294)** | 4.2 deg | 0.81 / 0.40 A |
| 0.5 s | 6.0 | 1.99 / 0.48 A | **0.434 N m** | 6.7 deg | 1.45 / 0.44 A |
| 0.8 s | 7.2 | 1.00 / 0.40 A | 0.308 N m | 4.2 deg | |
| 0.5 s | 7.2 | 1.97 / 0.44 A | 0.446 N m | 6.7 deg | |

The bus stays far below 5 A. The shoulder servo pair is the busiest part in fast moves (elbow 0.25, wrist 0.17 at 0.8 s). The peak shoulder torque per servo is higher than v2's because the spring no longer helps, but the gear keeps it close to the rating at 0.8 s. The tracking error of the shoulder itself is small (2.1 deg at 0.8 s); the largest error is the wrist pitch, as in v2. Lash changes the lowest point of the arm over the table by 1.4 mm (7.8 vs 9.2 mm at 1.2 s) and nothing else of note. Without gravity feed-forward at 0.8 s the lowest part is 3.7 mm above the table (feed-forward stays necessary). A pair mismatch of 20 servo counts puts 93 % of the rating on the loaded shoulder servo and 40 counts 135 % (`pair_fight_hold_240mm`).

## 4. Which moves get slower

The geared shoulder joint has half the servo's speed: 275 deg/s no load at 6 V (servo 551). `control/pairing.py` plans for 60 % of that, 165 deg/s at the arm, and `ramp()` stretches any move that is too fast for the shoulder. Full-range shoulder moves (115 deg) take at least 0.70 s. Of the pick-and-place segments, only the fast ones touch it: at 0.8 s per move `retreat -> home` asks the shoulder for 113 deg/s (41 % of no-load, fine); at 0.5 s it asks 181 deg/s (66 %, so it is stretched by about 10 %). The 1.2 s and 0.8 s plans need nothing. Moves that use mostly yaw, elbow and wrist are unchanged.

## 5. Power-off (`check_poweroff.py`)

PARK (shoulder 100, elbow -10) stays up in all three variants (friction x1, x3, with 50 g): gravity pushes it back 0.05 N m and the two back-driven servos hold it through the gear (friction x ratio). Every lower pose, HOME included (0.25 N m), falls to the -15 deg shoulder stop and the arm tip passes the table after 0.1 to 0.3 s at 55 to 240 deg/s (v2 with the spring: the same, then folded; v2 without the spring: the same too). The 2:1 gear back-drives at up to 290 deg/s joint speed (466 deg/s at the pinion), so the servos' limp friction decides how hard it lands; with x3 friction HOME stays at a lowest point of -4.5 mm (it rests on the table). Conclusion: `park_and_off()` to the upright PARK is required, exactly as before.

## 6. Tipping, grasp, cameras

- Tipping (`check_tipping.py`, taped base): static margin 17.9 mm at 50 g (v2 10.7). Dynamic worst: 3.8 mm margin for a +-90 deg yaw swing at 300 mm in 0.8 s (v2 -6.7, i.e. tipping), 15.2 mm at 1.0 s. The 10 mm target is met for pick and place and for swings of 1.0 s or slower. Free-standing on bare PLA, a fast swing slides 63 mm; on a rubber mat 9 mm (see `results_tipping.json`). The improvement over v2 was not traced to one cause (the removed spring post and the changed arm masses are the likely ones).
- Grasp (`grasp_cube.py`, lash on): cube lifted 66.7 mm, slip 0.37 mm, grip 3.9 N per pad, 4.3 N peak; same as v2 within 2.5 mm. The build-guide animation (`build-guide/grasp_anim.json`) is v2 and was not regenerated (`python sim/grasp_cube.py --anim` does it).
- Cameras (`check_cameras.py`): unchanged apart from the arm geometry; best A010 park pose is still back, upright.

## 7. Control (`control/pairing.py`, `test_pairing.py`)

- Shoulder ratio, directions and the 42.5 deg zero come from `cad/params.py` (`SH_RATIO`, `SH_Q2_TIMING`, `SH_SERVO_MID`, `SH_EFF`). counts = 2048 + sgn x R x (deg - 42.5) x 4096/360 + trim; sgn is A +1, B -1 (the v2 directions times -1). One count is 0.044 deg at the arm.
- **Trim** is in servo counts: n counts = n/2 counts at the shoulder. It preloads the two meshes against each other (about 4.3 counts of play in all; `MAX_TRIM` 2 closes about half); the preload is KP x n/2 per servo and holds both flanks only while the gravity share per servo is below it, so under load both servos push the same flank and the lash is open again.
- Speed limit, minimum ramp time, `check_config` (refuses an old arm_config.json without ratio), warning in `home()`, `gravity_ff` with ratio and efficiency, park procedure and the zero procedure text (zero the arm upright; 1 deg error at the arm is 2 deg at the servos) were updated.
- **Shoulder torque limit.** `SHOULDER_TORQUE_LIMIT_NM = 0.7` (about 60 % of the 1.18 N m supplier stall, per `v3_reports/shoulder.md`). No register write exists in the repo for ids 21 and 22 (`pc_arm/bench.py` writes register 48 for one servo only), so it is a constant plus a TODO, not written to the servos. In the sim it is the saturation limit; note it is only 5 % under the BAM-fit stall (0.74 N m), so it protects little if the fit is right.
- `test_pairing.py` passes (new tests for the shoulder numbers, geared counts, speed limit and gravity feed-forward).
- Practice (`practice/`) and the software guide (`joint_map.py` has a `ratio`, `my_arm.py` uses the pairing numbers, section 03 and the tick lab explain the ratio, `index.html` rebuilt): `lesson15_check` now shows goals agreeing within 1 count (before the fix up to 1138 counts at the shoulder). The practice real-servo shoulder current limit follows the 0.7 N m constant (1.12 A, was 0.8 A).

## 8. Uncertainties and open points

1. All servo constants (KT, resistance, friction, stall) are the bench fit for one servo; the supplier stall is about 1.6x the BAM fit, so the 0.7 N m limit is not a safe margin if the fit is right.
2. Gear efficiency 0.95 per mesh is an assumption (`SH_EFF`); backlash is 0.37 deg per side, a design number. Impact and decoupling of the two meshes when the lash opens are not modelled; the pair-fight numbers are static.
3. Real servos have not been tested at 1.12 A shoulder limit or with the 0.7 N m register; the current-limit behaviour of the HD1910 register 48 is unknown.
4. Torque-off drop speeds through the gear depend on limp friction of the real servos (x1 and x3 shown); landing loads on the printed gear sectors are not computed.
5. `fea/loads.py` (not edited) still calls the old `servo_torque` signature; it needs a one-line update by whoever owns `fea/`.
6. Not touched: `cad/` (except the spring shim and `SH_EFF`), `fea/`, `build-guide/`, `BOM.md`, `v3_reports/shoulder.md`. NOTES.md carries a v3 banner; its v2 numbers and spring text in the CAD/BOM/build-guide parts were left as the v2 record.
