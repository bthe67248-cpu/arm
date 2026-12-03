# v3 shoulder: spring removed, 2:1 printed spur reduction, one pinion per servo, Oldham coupling to each horn

Branch `v3-fea` (builds on `v3-shoulder2`). Hardware kinds are unchanged: M2x6 countersunk, M3x12 socket head with captive M3 nuts, M3x30 (yaw bolt and one steel core screw per pinion), 608 bearings. No new fastener kind or package. Strength results for every part are in `v3_reports/fea.md` and `fea/REPORT.md`.

## 1. Key coordinates (yaw-link frame: x forward, y left, z up, yaw axis at 0, mm)

| Item | Value |
|---|---|
| H_SHOULDER | 86.5 (same as v2), shoulder axis x 0 |
| Pinion axis (SH_PINION_X) | x -36.431, z 86.5 (SH_CENTER_DIST 36.431, behind the shoulder axis) |
| Servos | y = +-15 (PAIR_C), horns OUTWARD (|y| 26.5-29.5), cases extend FORWARD from the horn axis (x -45.9 to -11.9), v2 cradle walls and 4 M2x6 each |
| Gears | m 1.5, 20 deg; pinion 16T with profile shift +0.30, gear 32T; face 12; backlash 0.15; operating pitch radii 12.144 + 24.288 (tangent); tips r 13.931 / 25.5 |
| Sector arc | 58.75 to 216.25 deg in the arm frame (q2 -15..100 plus margin) |
| Timing | SH_Q2_TIMING 42.5 deg at servo count 2048 (SH_SERVO_MID) |

y stack, |y|: horn 26.5-29.5, cradle wall 26.5-29.0, Oldham hub 29.5-32.5 (tongues to 34.8), floating disc 32.6-38.8 (flange r 12.4 at 32.6-34.4), pinion pocket floor 39.2, channel floor 41.7, arm plate 29.5-33.5, sector web (r 22) to 35, teeth 35-47, axial gap 47-49 (2.0), cheek 49-65, pinion journal 49-63.1 through two 608 (pocket 49-63.2), arm hub bearing 39.8-46.8 on a fixed pin from the cheek.

Servo sign and ratio: pinion angle = -2 x (q2 - 42.5 deg) about -y. This differs from v2 (sign and x2); the sim and control read SH_RATIO, SH_Q2_TIMING, SH_SERVO_MID, so the sign must be set there. Servo zero offsets must be read after assembly (the horn spline quantises at 14.4 deg).

**Servo count seam.** The servo counts run 0..4095 and wrap. At the timing pose the servo must be near 2048 and the working range must not cross the seam: the shoulder needs about 1308..2788 counts (q2 -15..100 at 2:1 is 230 deg of servo travel, 2620 counts), so mount the hub with the servo at 2048 and q2 at 42.5 deg. A hub put on the horn 90 deg off (the four M2 holes allow it) shifts the whole range by 1024 counts and crosses the seam; the timing procedure below catches it because the servo reading at the timing pose is not near 2048.

## 2. Parts

Shoulder: `shoulder_cheek_L/R` (bearing block: pin, pinion bearing pocket, 3 mm foot flange with 2 M3x12, tongue), `pinion_L/R` (one piece: teeth, Oldham pocket and channel, 8 mm journal, M3x30 steel core, timing groove), `shoulder_coupler_L/R` (Oldham hub: disc r 12, two tongue segments, 2 x M2x6 csk onto the horn), `shoulder_oldham_L/R` (floating Oldham disc), `upper_arm_plate_L/R` (carry the 32T sector as part of the same print, hub r 14, 608 pocket, timing groove).
Changed: `turntable` (variant e3: rear beam with raised feet, key grooves, nut slots, v2-style cradle walls, no spring post, reinforced rear beam), `fit_coupon` (pieces A-I; piece I is the Oldham tongue and groove and also covers the yaw cross disc, which uses the same 5.4 mm tongue in a 5.6 mm slot).
Yaw drive (new in this pass): `horn_coupler` is now the hub of an in-plane Oldham coupler, `yaw_cross` is the floating cross disc, `yaw_shaft` carries the second tooth pair (section 8).
Removed: spring post and fin, central pinion, gear, stubs, hubs, caps, hex and D keys, the old 4-dog shoulder couplers, coupon piece J, the two M2 screws that held the plates.

Hardware vs v2: M2x6 72 (68 in the CAD holes plus 4 camera screws: 8 fewer than v2, the hubs take 2 each), M3x12 steel 16, M3 nuts 36 (34 in slots + 2 in the pinions), M3x30 3 (yaw bolt + 2 pinion cores), 608 bearings 8 (+6), spring pins 0.

## 3. The Oldham coupling

Why: a printed horn-to-pinion dog coupler sees an axis offset between the servo output and the cheek's bearings (printed fits, 0.2 mm mean, 0.6 mm at the 99th percentile, 1.1 mm worst in 400 000 sampled builds). A dog coupler then puts the torque through one dog and loads the servo shaft sideways. The Oldham coupling takes any offset by sliding.

Three printed parts, torque on two pairs of opposite faces:

| Part | What it does |
|---|---|
| hub (on the horn) | disc r 12 with two tongue segments on the x axis (radial 4.2 to 10.0, 5.4 wide, 2.3 high) |
| floating disc | groove across its horn-side face takes the hub tongue (5.6 wide, 2.45 deep); two tongue segments on its pinion side lie on the z axis; a 1.8 mm flange r 12.4 on the horn side carries the groove walls out to r 10; 5.0 mm hole for the M3x30 shank |
| pinion | stadium pocket r 9.4 (0.9 stroke along z, floor 39.2) holds the disc body; the channel across the pocket floor (to 41.7) takes the disc's tongue |

An offset along x slides the hub tongue in the disc groove (stroke 2.1 mm available); an offset along z slides the disc in the pinion pocket (stroke 0.9). `fea/misalign.py` samples the offset stack-up: no sampled build exceeded either stroke (worst 1.09 mm total offset). The two loaded faces of each stage always bear together (a couple), so no radial load reaches the servo shaft except sliding friction: at most 32 N at hold and 87 N at stall (cyclic), against 181 N for a one-dog coupler.

**Added lash** (clearance 0.10 mm per side, tongue 5.4 in a 5.6 slot): 1.24 deg (hub stage) + 1.58 deg (pin stage) = 2.82 deg at the pinion = **1.41 deg at the joint = 8.2 mm at the tool (335 mm)**. With 0.05 mm clearance, 0.70 deg and 4.1 mm. **Measured on the CAD solids** (`fea/lash.py`, `fea/results/lash.json`: the disc turned against the hub and the pinion until the solids first touch): hub stage 0.53 deg free, pinion stage 1.47 deg free, 2.01 deg at the pinion = **1.00 deg at the joint = 5.9 mm at the tool**, below the 2c/r formula because the 1.0 mm groove-floor fillet of the disc passes within 0.037 mm of the top edge of the hub tongue, so the hub stage touches early. On straight walls (no fillet) the same measurement gives 1.17 + 1.47 = 2.65 deg at the pinion = 1.32 deg at the joint = 7.7 mm; the formula's 8.2 mm is the upper bound. The tooth mesh adds 0.36 deg at the joint (2.1 mm). Total shoulder lash at the tool: 8.0 mm measured (9.8 mm on straight walls) before the trim. The 0.04 mm clearance between the fillet and the tongue edge is a fit risk: a printed tongue 0.04 mm fat would bind there; the coupon (piece I) tests it.

**What the trim does and does not do.** The pair trim (`control/pairing.py`, MAX_TRIM 2 servo counts, 6 mN m per count on the servo shaft) preloads the two meshes and the two Oldham stages against each other, but the lash is about 40 servo counts, so two counts close only a few per cent of it. The trim helps only near balanced poses; at a loaded pose both servos push the same flank. The earlier statement that the trim 'takes the lash out' is therefore too strong: the shoulder lash stays at about 8 mm at the tool unless the load always comes from one side (it does: gravity), in which case the arm sits on one flank and the lash only shows on a reversal.

**Can a beginner assemble it wrong?**

- The disc has a groove on one face and tongues on the other; upside down it cannot reach the hub tongue (`check_oldham.py flip`: at least 272 mm3 of overlap at every axial position).
- Hub: the two M2 holes are 90 deg off the tongue, but the hub can be put on the horn in the two positions 180 deg apart, which are identical, and 90 deg off (see the seam note in section 1; harmless for the coupling, it only shifts the servo counts).
- Pinion: the channel and the pocket are symmetric, so either 180 deg position works equally.
- Disc left out: the pinion then does not turn with the servo; obvious at the first power-on (torque off, hand turn: the pinion spins freely).
- Nothing in the stack can be forced together: every combination of axis offset up to +-2.0 mm in x and +-0.9 mm in z has zero overlap (`check_oldham.py offsets`).

## 4. Beginner assembly sequence

1. Print the fit coupon first and check the tongue and groove (piece I slides along its groove by hand with no play you can feel across it) and the bearing fits.
2. Press one 608 into each upper-arm plate hub pocket and two 608 into each cheek's pinion pocket (thumb pressure; warm the pocket if tight).
3. Screw each hub (`shoulder_coupler`) onto its servo horn with 2 x M2x6; set the servo to count 2048 with torque off. Tongue segments point along the pinion frame's x axis (along the arm, fore and aft).
4. Fit both shoulder servos in the turntable cradle walls (4 M2x6 per case), horns outward, cases forward.
5. Lay each floating disc on its hub with the groove down onto the hub tongue (it can only go one way). It sits loose; that is right.
6. Slide an M3 nut into each cheek-screw slot in the turntable rear beam (open side outward), and a hex nut into each pinion's inner-face pocket (the pocket opens toward the disc; the round access hole in the channel lets it drop in any orientation).
7. Put the M3x30 through the cheek end wall and the pinion journal and snug it into the nut (about 0.15 N m, enough to clamp the layers, not to crush the PLA).
8. Slide the cheek unit (cheek, pinion, bearings, screw) in from outside along y: the pinion pocket takes the disc, the cheek tongue drops into the beam groove; 2 x M3x12 per cheek into the nuts. Turn the pinion a little by hand to find the channel if it does not drop on the disc tongue. Pull-out order is the reverse: the unit slides off the disc, the disc stays on the hub (`check_oldham.py slide`: free to 40 mm; if the disc rides out with the pinion it grazes the plate's tooth tips by under 1 mm3).
9. Put each upper-arm plate hub bearing on its cheek pin, meshing the sector at the timing marks (section 5).
10. Continue with the upper-arm spacer, elbow cradle, forearm etc. exactly as in v2.

## 5. Gear timing procedure

1. Servo at count 2048 (torque off), hub fitted.
2. Hold the arm plate at q2 = 42.5 deg (the sim's timing pose, see SH_Q2_TIMING).
3. Line up the timing groove on the pinion's outer face with the timing groove on the plate's sector. Slide the unit in; the pinion's channel takes the disc in one of two positions, 180 deg apart, and both are equal.
4. Repeat on the other side, then check the arm sits square. Read the servo counts at the physical q2 = 42.5 and store them as the offsets; each should be within a few counts of 2048 (a hub put on 90 deg off is the exception, see section 1).
5. Trim: with torque on, nudge servo B against A by one or two counts until both servos read similar load. The two servos are rigidly tied through the arm, so a small trim preloads both meshes and both Oldham stages and takes out the lash.

## 6. Hand calcs (`cad/shoulder_calc.py`)

Operating pressure angle 21.79 deg, pinion operating pitch radius 12.144. PLA 40 MPa static, 20 MPa fatigue; Lewis Y16 = 0.296, Y32 = 0.365 (no credit for the profile shift), face 12. These are hand calculations; the FEA numbers in `fea.md` are the ones to use.

| | (a) 100 g hold, 0.44 N.m per side | (b) one servo stall 1.18 N.m |
|---|---|---|
| Tooth force Wt / normal Fn | 36.2 / 39.0 N | 97.2 / 104.6 N |
| Pinion bending, SF static / fatigue | 6.8 MPa, 5.9 / 2.9 | 18.2 MPa, 2.2 / 1.10 |
| Gear bending, SF static / fatigue | 5.5 MPa, 7.3 / 3.6 | 14.8 MPa, 2.7 / 1.35 |
| Pinion bearings inboard / outboard | 103 / 64 N | 277 / 172 N (608 static about 1370 N) |
| Journal d8 von Mises (all printed, no steel core) | 9.8 MPa | 26.3 MPa; SF 2.5 static, 0.9 with a 0.6 layer derate (printed standing) |
| Plate pin bending | 4.7 MPa | 12.5 MPa |
| Oldham face force, hub stage / pin stage | 23.8 / 30.3 N | 63.8 / 81.4 N |
| Cheek tooth-force couple / screw tension | 1.3 N.m / 91 N | 3.5 N.m / 244 N (M3 steel, fine) |

Cheek out-of-plane deflection at the pivot: 0.06 mm at 20 N, 0.30 mm at 100 N (I about 4100 mm^4, L 48), plus about 0.8 mm tongue slack.

The M3x30 steel core screw in each pinion (head on the journal end through the cheek's end wall, nut in the pinion's inner-face pocket) turns the journal into a steel-cored composite in bending; the FEA treats it as such (`fea/REPORT.md`). Without it the hand calc above gives 0.9 at stall for the standing-printed journal.

Firmware torque limit: still sensible. Limit each servo to about 60 % of stall (0.7 N.m) if you want margin in the pinion journal and the Oldham disc. At 100 g holding there is large margin.

Lash: mesh 0.37 deg at the joint (0.75 deg at the pinion, 0.16 mm at the pitch circle) plus the Oldham 1.41 deg at the joint (section 3): about 1.4 deg, 8.0 mm at the tool (335 mm) as measured on the solids (1.7 deg, 9.8 mm on straight walls; see section 3 for what the trim does and does not remove). With 0.05 mm Oldham clearance about half the Oldham part.

## 7. Mass (50 % infill, base solid)

| | 30 % | 50 % |
|---|---|---|
| Whole print, no coupon | 859 g | 903 g |
| With the fit coupon (21 / 22 g) | 879 g | 925 g |
| Previous pass (HEAD of this branch before the final CAD) | 846 g | 888 g (without coupon), 909 g with |

The limit for v3 (950 g with the coupon) is met with 25 g to spare. Per part at 50 %: base 507, mast_corner 50, turntable 57, a010 38, cheeks 24 each, plates 20 each, pinions 5.8 each, Oldham hubs 1.7 each and discs 2.2 each; yaw: horn_coupler 3.0, yaw_cross 0.9, yaw_shaft 3.8. Overall width of the arm at the shoulder (cheek outer faces |y| 65): 130 mm; the base plate is 200 mm wide.

## 8. The yaw drive coupler

The v2 yaw coupler (two opposite dogs in two shaft notches, 0.14 mm tangential gap per side) was analysed in the previous pass: with the printed-part axis offset stack (0.17 mm mean, 0.40 mm at p99) 79 % of builds have only one dog touching, so one dog carries the whole stall torque (1.47 N m / 8.1 mm = 181 N). Yaw shaft stall SF with one dog: 1.4 < 1.5 (hub: worse). **That coupler fails the stall requirement.**

Fix: an in-plane Oldham coupler in the same space (one layer, z 33.7..36.6 rel). The hub (`horn_coupler`, disc r 13.7) has two tooth pairs on the x axis, the shaft flange (r 13.8) has two tooth pairs on the y axis, each pair joined by an end wall into a U pocket; the floating `yaw_cross` (disc r 7.6 with four stubs 5.4 wide, tip r 11.0, 2.9 thick, prints flat) has its x stubs in the hub's pockets and its y stubs in the shaft's. The cross follows the shaft in x and the hub in y, so an axis offset of up to 0.6 mm in each axis (sampled maximum 0.52 mm at the 99.99th percentile, 5 in a million over 0.6) only slides the cross, and the loaded tooth of each pair always bears together with its twin on the other side of the axis. The base block gets a round cup r 14.8 above the servo (z rel 28 and up) for the wider hub and flange. No new hardware: the same M2 screws, the same bolt and nut. It is 3.7 g heavier than v2's two parts.

Lash: 0.2 mm slot play at a contact lever of 9.5 mm is 1.2 deg per stage by formula (2.4 deg at the yaw joint = 14 mm at the tool, 335 mm). Measured on the CAD solids (`fea/lash.py`): 1.06 deg free per stage, **2.11 deg at the yaw joint = 12.4 mm at the tool (+-6.2 mm)** at 0.10 mm clearance (v2 dog coupler: 2.0 deg, 11.7 mm, +-5.8 mm), so the yaw lash is 0.7 mm worse at the tool than v2. 0.05 mm clearance halves it; check on the coupon (piece I, same fit). With a single servo there is no second servo to preload against, so this lash stays; the control code can take the yaw lash out by always approaching a target from the same side. Nothing in the yaw drive removes it by itself.

Assembly: the hub goes on the yaw horn (servo at 2048, teeth along x), the cross disc is laid in the hub's pockets (symmetric part: either side up, either 90 deg), the shaft with the tower is lowered on with its teeth on the y axis. A shaft put on 90 deg off has its teeth on the hub's (`check_oldham.py yaw`: 280 mm3 overlap) and stands 3 mm proud: the bolt cannot be tightened, which shows the mistake; turn the turntable until the shaft drops. The cross left out: the shaft then turns freely, nothing moves.

Print: the shaft stands wide end down, so its flange ceiling (r 13.8 with the tooth pockets below) is a 20 mm bridge 4 mm above the bed. `check_print.py` reports it as the one problem region (the only one in the 24 parts). Print it with bridging settings (slow, cooling on), or add a 4 mm support under the flange; the loads are in the teeth and the journal, not the ceiling.

## 9. Checks (final CAD)

- `build.py`: all parts valid solids, out/stl and out/step regenerated. `check_print.py`: 0 problem regions in 23 parts, 1 in `yaw_shaft` (the bridge above). `check_screws.py`: 0 problems (68 M2 in this file plus 4 camera, 34 M3 with nut; cheek nuts: seat to nut 9.2, tip past nut 1.6; pinion M3x30 tip 1.9 below the pinion face).
- Gear mesh (3D overlap): 0.000 mm3 at q2 -15, 20, 42.5, 70, 100 on both sides; a 3 deg turn gives 20.5 mm3 and 6 deg gives 58.8 mm3 (negative control). Centre distance 36.431, pitch circles tangent.
- `check_oldham.py`: fit, offsets (hub axis against pinion axis dx +-2.0, dz +-0.9: 0.0000 mm3 in all 9 combinations), flip, slide, yaw (all 9 combinations of dx, dy +-0.6: 0.0000 mm3).
- Yaw -115..115 at five arm poses against the mast, boom, mast_corner and A010: minimum 3.0 mm (turntable vs the mast tube at yaw 70; v3 first pass 6.3 mm with the cheek). `joint_ranges.py`: yaw free to +-180 at the stowed and mid poses; the only yaw stop is wrist_bracket vs the mast at yaw -135 in the stowed pose (outside the +-115 working range).
- Interference grid (q2 -15..100 step 5 x q3 x q4 at yaw 0, 360 poses): no hit involves a shoulder part (cheek, pinion, plate, coupler, turntable cradle). Hits are distal parts (gripper, wrist, fingers) against the base, yaw servo and bearings at the folded corner q3 -100 to -128 with q4 -90 (the wider yaw hub and the cross disc are now also in that set, with the fingers at q2 55-70, q3 -128; the same corner already hits the tower and bearings), the same reach limits as v2 enforced by the joint limits.
- Minimum clearances, q2 sweep: plate vs turntable wall 0.50, coupler hub vs turntable 0.50, plate vs Oldham disc 0.60, plate vs hub 0.71 (the larger hub disc; was 2.08), plate vs cheek 1.70, plate vs the pin bearing 2.05, pinion vs turntable 2.94, plate vs servo 3.0, disc vs turntable 3.6, pinion vs servo 5.7 mm. Contacts at 0.00 to 0.10 are the intended mating surfaces (hub on horn, bearing in pocket, journal, tooth mesh).
- `sim/run_all_checks.py` and `control/test_pairing.py`: see fea.md for the final run. `build-guide/verify_guide.py`: 6 problems, all in the guide, which is still the v2 text (spring step, nut and screw totals); another agent is rebuilding it.

## 10. Open risks

- The 2 mm running clearance is not met in four places: plate to cradle wall and hub to wall 0.5 mm (wall ends at |y| 29.0, plate starts 29.5, same gap as v2), plate to Oldham disc 0.6, plate to hub 0.7, plate to cheek 1.7 mm. Printed layers may bulge; test the swing on the coupon before the final print.
- The pinion journal printed standing is the weakest hand-calc link at stall; the FEA with the steel core screw gives SF 1.9 (see fea.md), but the screw is only snug (0.15 N m). Use the torque limit; consider a metal 8 mm pin later.
- Oldham lash: measured 5.9 mm (shoulder Oldham), 8.0 mm with the mesh, and 12.4 mm for yaw at the tool at 0.10 mm clearance. The shoulder trim (2 counts of about 40) does not remove the shoulder lash; neither does anything at the yaw. Print the coupon and try 0.05 mm if it slides; the disc groove fillet comes within 0.04 mm of the hub tongue edge.
- The yaw shaft flange bridge (section 8) is a print risk, not a strength risk.
- Cheek-to-turntable joint relies on the tongue and two M3: check for creep and a loose fit under load.
- Servo sign and the 2x ratio change from v2 must be applied in sim and control (done in `sim/` and `control/` on this branch).

## 11. Superseded first layouts and why

The first pass (dd2cdd7) used one central pinion fed by both servos through press-fitted hex and D-keyed stubs, with H_SHOULDER 102, one M2 screw per plate, Lewis SF 0.9 at stall and several degrees of play. The second layout gave each servo its own pinion and plate sector with a 4-dog coupler on each horn; its dogs carried the torque through one or two dogs under the printed axis offset and loaded the servo shaft sideways, so the dogs were replaced by the Oldham coupling (hold SF 0.93 for the first Oldham disc, fixed with the disc flange, the groove-floor fillet and a thicker web).
