# v3 shoulder: spring removed, 2:1 printed spur reduction, one pinion per servo

Branch `v3-shoulder2` (reworks `v3-shoulder` / dd2cdd7). Hardware kinds are unchanged: M2x6 countersunk, M3x12 socket head with captive M3 nuts, one M3x30 (yaw bolt), 608 bearings. No new fastener kind or package.

## 1. Key coordinates (yaw-link frame: x forward, y left, z up, yaw axis at 0, mm)

| Item | Value |
|---|---|
| H_SHOULDER | 86.5 (same as v2), shoulder axis x 0 |
| Pinion axis (SH_PINION_X) | x -36.431, z 86.5 (SH_CENTER_DIST 36.431, behind the shoulder axis) |
| Servos | y = +-15 (PAIR_C), horns OUTWARD (|y| 26.5-29.5), cases extend FORWARD from the horn axis (x -45.9 to -11.9), v2 cradle walls and 4 M2x6 each |
| Gears | m 1.5, 20 deg; pinion 16T with profile shift +0.30, gear 32T; face 12; backlash 0.15; operating pitch radii 12.144 + 24.288 (tangent); tips r 13.931 / 25.5 |
| Sector arc | 58.75 to 216.25 deg in the arm frame (q2 -15..100 plus margin) |
| Timing | SH_Q2_TIMING 42.5 deg at servo count 2048 (SH_SERVO_MID) |

y stack, |y|: horn 26.5-29.5, cradle wall 26.5-29.0, coupler disc 29.5-33.5, dogs 33.5-38.5, arm plate 29.5-33.5, sector web (r 22) to 35, teeth 35-47, axial gap 47-49 (2.0), cheek 49-65, pinion journal 49-63.1 through two 608 (pocket 49-63.2), arm hub bearing 39.8-46.8 on a fixed pin from the cheek.

Servo sign and ratio: pinion angle = -2 x (q2 - 42.5 deg) about -y. This differs from v2 (sign and x2); the sim and control read SH_RATIO, SH_Q2_TIMING, SH_SERVO_MID, so the sign must be set there. Servo zero offsets must be read after assembly (the horn spline quantises at 14.4 deg).

## 2. Parts

New: `shoulder_cheek_L/R` (bearing block: pin, pinion bearing pocket, 3 mm foot flange with 2 M3x12, tongue), `pinion_L/R` (one piece: teeth, dog notches, 8 mm journal, timing groove), `shoulder_coupler_L/R` (disc, 4 dogs, 4 x M2x6 csk onto the horn).
Changed: `turntable` (rear beam with raised feet, key grooves, nut slots, v2-style cradle walls, no spring post), `upper_arm_plate_L/R` (carry the 32T sector as part of the same print, hub r 14, 608 pocket, timing groove), `fit_coupon` (pieces A-H only).
Removed: spring post and fin, central pinion, gear, stubs, hubs, caps, hex and D keys, coupon pieces I/J, the two M2 screws that held the plates.

Hardware vs v2: M2x6 76 (unchanged), M3x12 steel 16 (+4 cheek screws, -2 spring pins), M3 nuts 34, 608 bearings 8 (+6), spring pins 0.

## 3. Beginner assembly sequence

1. Print the fit coupon first and check the dog and bearing fits (coupon A-H).
2. Press one 608 into each upper-arm plate hub pocket and two 608 into each cheek's pinion pocket (thumb pressure; warm the pocket if tight).
3. Screw each shoulder coupler onto its servo horn with 4 M2x6; set the servo to count 2048 with torque off.
4. Fit both shoulder servos in the turntable cradle walls (4 M2x6 per case), horns outward, cases forward.
5. Slide an M3 nut into each cheek-screw slot in the turntable rear beam (open side outward).
6. Slide each pinion journal through its cheek bearings; drop the cheek tongue into the beam groove; fit 2 M3x12 per cheek into the nuts. Hand-snug, do not crush the PLA.
7. Turn each pinion so its dog notches take the coupler dogs and the pinion timing mark is where section 4 says; the cheek goes on as one unit with the pinion.
8. Put each upper-arm plate hub bearing on its cheek pin, meshing the sector at the timing marks (section 4).
9. Continue with the upper-arm spacer, elbow cradle, forearm etc. exactly as in v2.

## 4. Gear timing procedure

1. Servo at count 2048 (torque off), horn and coupler fitted.
2. Hold the arm plate at q2 = 42.5 deg (upper arm pointing as the sim's timing pose, see SH_Q2_TIMING).
3. Line up the timing groove on the pinion's outer face with the timing groove on the plate's sector. Slide the pinion in; the dogs take the coupler in one of two positions, 180 deg apart, and both are equal because there are four symmetric dogs and an even tooth count.
4. Repeat on the other side, then check the arm sits square. Read the servo counts at the physical q2 = 42.5 and store them as the offsets.
5. Trim: with torque on, nudge servo B against A by one or two counts until both servos read similar load. The two servos are rigidly tied through the arm, so a small trim preloads both meshes and takes out the lash.

## 5. Hand calcs (`cad/shoulder_calc.py`)

Operating pressure angle 21.79 deg, pinion operating pitch radius 12.144. PLA 40 MPa static, 20 MPa fatigue; Lewis Y16 = 0.296, Y32 = 0.365 (no credit for the profile shift), face 12.

| | (a) 100 g hold, 0.44 N.m per side | (b) one servo stall 1.18 N.m |
|---|---|---|
| Tooth force Wt / normal Fn | 36.2 / 39.0 N | 97.2 / 104.6 N |
| Pinion bending, SF static / fatigue | 6.8 MPa, 5.9 / 2.9 | 18.2 MPa, 2.2 / 1.10 |
| Gear bending, SF static / fatigue | 5.5 MPa, 7.3 / 3.6 | 14.8 MPa, 2.7 / 1.35 |
| Pinion bearings inboard / outboard | 103 / 64 N | 277 / 172 N (608 static about 1370 N) |
| Journal d8 von Mises | 9.8 MPa | 26.3 MPa; SF 1.5 static, 0.9 with a 0.6 layer derate (printed standing) |
| Plate pin bending | 4.7 MPa | 12.5 MPa |
| Dog bending (4 dogs) | 3.9 MPa | 10.5 MPa |
| Cheek tooth-force couple / screw tension | 1.3 N.m / 91 N | 3.5 N.m / 244 N (M3 steel, fine) |

Cheek out-of-plane deflection at the pivot: 0.06 mm at 20 N, 0.30 mm at 100 N (I about 4100 mm^4, L 48), plus about 0.8 mm tongue slack.

Firmware torque limit: still needed. Tooth breakage is not the issue (SF 2.2 static at stall) but the standing-printed journal is about 0.9 with a layer derate, and fatigue SF is 1.1 at stall. Limit each servo to about 60 % of stall (0.7 N.m) in firmware, which gives journal SF about 1.5 derated. At 100 g holding there is large margin.

Lash: mesh 0.37 deg at the joint (0.75 deg at the pinion, 0.16 mm at the pitch circle); dogs 0.1 mm per side at r 7.5 give about 0.38 deg at the joint. Together about 0.75 deg, about 4.4 mm at the tool (335 mm) before the trim in section 4 preloads it out.

## 6. Mass (50 % infill, base solid)

| | 30 % | 50 % |
|---|---|---|
| Whole print, no coupon | 846 g | 888 g |
| With the fit coupon (19 / 21 g) | 865 g | 909 g |
| v2 / previous pass | 811 g | 894 g (without coupon) |

Per part at 50 %: base 510, mast_corner 50, turntable 44, a010 38, cheeks 24 each, plates 20 each, pinions 7.6 each, couplers 1.5 each. The 880 g target with coupon is NOT met (909 g); without the coupon it is 888 g, 6 g under the previous pass.

## 7. Checks

- `build.py`: all parts valid solids. `check_print.py`: 0 problems. `check_screws.py`: 0 problems (72 M2 in this file plus 4 camera, 34 M3 with nut; cheek nuts: seat to nut 9.2, tip past nut 1.6).
- Gear mesh (3D overlap): 0.000 mm3 at q2 -15, 20, 42.5, 70, 100 on both sides; a 3 deg turn gives 20.5 mm3 and 6 deg gives 58.8 mm3 (negative control). Centre distance 36.431, pitch circles tangent.
- Yaw -115..115 at five arm poses against the mast, boom, mast_corner and A010: minimum 6.3 mm (shoulder_cheek_L vs the mast tube at yaw 70). `joint_ranges.py`: yaw free to +-180 at the stowed and mid poses; the only yaw stop is wrist_bracket vs the mast at yaw -135 in the stowed pose (outside the +-115 working range).
- Interference grid (q2 -15..100 step 5 x q3 x q4 at yaw 0, 360 poses): no hit involves a shoulder part (cheek, pinion, plate, coupler, turntable cradle). Hits are distal parts (gripper, wrist, fingers) against the base, yaw servo and bearings at the folded corner q3 -100 to -128 with q4 -90, plus wrist_cradle vs base at q2 -15, q3 -128; these are the same reach limits as v2 and are enforced by the joint limits.
- Minimum clearances, q2 sweep: plate vs turntable wall 0.50, coupler vs turntable 0.50, plate vs cheek 1.70, plate vs the pin bearing 2.05, coupler vs plate 2.08, plate vs servo 3.0, pinion vs turntable 4.8, pinion vs servo 5.5 mm. Contacts at 0.00 to 0.10 are the intended mating surfaces (coupler on horn, bearing in pocket, journal, tooth mesh).

## 8. Open risks

- The 2 mm running clearance is not met in three places: plate to cradle wall and coupler to wall 0.5 mm (wall ends at |y| 29.0, plate starts 29.5, same gap as v2), plate to cheek 1.7 mm. Printed layers may bulge; test the swing on the coupon before the final print.
- Pinion journal printed standing is the weakest link at stall (SF 0.9 derated). Use the torque limit; consider a metal 8 mm pin later.
- Whole-print mass 909 g with coupon exceeds the 880 g aim.
- Cheek-to-turntable joint relies on the tongue and two M3: check for creep and a loose fit under load.
- Servo sign and the 2x ratio change from v2 must be applied in sim and control.

## 9. Superseded first layout and why

The first pass (dd2cdd7) used one central pinion fed by both servos through press-fitted hex and D-keyed stubs, with H_SHOULDER 102, one M2 screw per plate, Lewis SF 0.9 at stall and several degrees of play. This layout gives each servo its own pinion and plate sector, returns H_SHOULDER to 86.5, removes every keyed or pressed joint, and doubles the load paths so the stall case drops to SF 2.2 on the teeth.
