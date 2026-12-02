# v3 shoulder: spring removed, 2:1 printed spur reduction

Branch `v3-shoulder`. Hardware kinds are unchanged: M2x6 countersunk self-tapping (1.75 mm pilot), M3x12 socket head with captive M3 nuts, one M3x30 (yaw bolt), 608 bearings. No new kind was needed.

## 1. Layout (yaw-link frame, x forward, z up, yaw axis at 0, mm)

| Item | Value |
|---|---|
| H_SHOULDER | 102.0 (v2: 86.5, so +15.5) |
| Shoulder axis | x 0, z 102 |
| Pinion axis (SH_PINION_X) | x -36 (SH_CENTER_DIST 36), z 102 |
| Pinion / gear | m 1.5, 20 deg, 16T / 32T sector, face 10, backlash 0.15, pitch radii 12 / 24 |
| Gear sector arc | 58.75 to 216.25 deg in the arm frame |
| Servo y (each side) | +-40.6 (case face 29.1), horns face INWARD |
| Walls (inner) | y 5.5 to 15.9 (|y|), x -54 to 18.5; bearing pocket |y| 7.1 to 14.3 |
| Caps | one per wall, 13.5 tall above z = H, 3 x M3x12 each into captive nuts (x 15.2, -18, -50.7; |y| 10.7) |
| Arm plates | |y| 29.5 to 33.5, tied to the gear stub D ends |

y stack, |y|: gear/pinion face 5, wall 5.5-15.9, collar 16.3-21.8, coupler 22.1-26.1, servo mount plate 26.6-29.1, arm plate 29.5-33.5.
Why +15.5 mm: the gear tip (r 25.5) sweeps straight below the axis at q2 = 100 and must clear the yaw bolt head (top at z 75 after a 1 mm recess in the turntable).

## 2. Parts

New: `shoulder_cap_L/R`, `pinion` (flat disc, hex bore), `pinion_stub_L/R`, `pinion_hub_L/R`, `shoulder_coupler_L/R`, `shoulder_gear` (flat disc, hex bore), `shoulder_stub_L/R`, plus fit-coupon pieces I (hex and double-D sockets) and J (matching rods).
Changed: `turntable` (bearing walls with lightening windows, servo mount plates, ribs, half-bores, nut slots, 1 mm yaw bolt head recess), `upper_arm_plate_L/R` (boss r 9 plus single-D socket plus one M2 csk each), `elbow_cradle` (spring fin removed).
Removed: spring post, spring fin, `spring_mount.py`, `proto_counterbalance.py`, SPRING* params, spring masses, BOM spring rows and the 2 steel spring pins.
No other yaw, base, elbow, forearm, wrist or gripper change.

Hardware change vs v2: M2x6 76 to 78; M3x12 steel 14 to 18 (+6 cap screws, -2 spring pins); nuts 32 to 36; 608 bearings 2 to 6; couplers: 2 new dog couplers (shoulder) beside the yaw one.

Deviation from the recommended concept: a gear lying flat can only grow a shaft from one face, so the pinion and gear are flat discs with a hex through-bore (AF 9.6) and two identical stubs (hex key, 7.2 shoulder as bearing stop, 8 mm round journal, keyed end) pressed in from both faces. Pinion stubs end in a double-D, gear stubs in a single-D. The arm plates connect through the gear stub D ends (no keel block). All parts print flat, no supports; orientations are in build.py PRINT_ROT.

## 3. Beginner assembly sequence

1. Slide 6 M3 nuts into the wall slots (from the outer face of each wall).
2. Fit the yaw bolt (head in the recess) before the gear goes in.
3. Press a 608 onto each of the four stubs (thumbs), then press two stubs into each disc from opposite faces (vise or thumbs): pinion assembly and gear assembly.
4. Put both assemblies into the half-bores at the timing pose (section 4), marks aligned.
5. Fit both caps and fasten with 6 x M3x12.
6. Push a hub onto each pinion double-D end.
7. Servos: push each servo in from outside with its horn and coupler fitted; turn the shaft by hand so the dogs enter the hub notches.
8. M2 case screws (4 per servo, from the inboard gap).
9. Press the plates onto the gear single-D ends, one M2x6 from the outside each.
10. Spacer, elbow cradle and forearm as in v2.

## 4. Gear timing procedure

1. Both servos to 2048, torque off.
2. Hold the arm at q2 = 42.5 deg; mesh the marked pinion tooth (groove on the +y face) into the marked gear gap.
3. Fit hubs and servos as above.
4. Read both servo counts and store them as the zero offsets (SH_SERVO_MID is nominal 2048; keep within about +-740 counts of 2048 to avoid the encoder seam).
Pinion angle = -SH_RATIO * (q_upper - 42.5 deg). Servo A/B rotation signs flip in control/pairing because the horns now face inward (the sim/control engineer must handle this).

## 5. Hand calcs

Lewis, PLA, 40 MPa static allowable, 20 MPa fatigue-reduced; Y16 = 0.296, Y32 = 0.365.

| Case | Pinion torque | Wt | sigma pinion | SF | sigma gear | SF |
|---|---|---|---|---|---|---|
| (a) 100 g, worst holding pose | 0.441 N.m | 36.8 N | 8.3 MPa | 4.8 (2.4 fatigue) | about 7 MPa | about 5.7 |
| (b) both servos at stall 1.18 N.m | 1.18 N.m | 197 N | 44 MPa | 0.9 FAIL | 36-37 MPa | 1.07 |

(b) fails. Servo torque-limit setting: about 45 % of stall (about 0.53 N.m total, register about 450/1000), giving pinion SF >= 2. Per-servo hold at 100 g is about 0.22 N.m against the 0.294 rating.
Bearings: about 20 N each at 100 g, about 105 N each at stall, well under a 608 rating. Journals: pinion stubs about 23 MPa von Mises at stall; gear stubs about 42 MPa at stall (about 19.7 MPa at the 45 % limit), so the torque limit is also needed there. Key bearing: gear hex about 31 MPa at stall (14 MPa at 45 %), D ends about 11 MPa; dogs about 7.6 MPa bearing, 16 MPa bending at stall.

## 6. Mass (50 % infill, base solid)

| | v2 | v3 |
|---|---|---|
| Whole print without coupon | 790.4 g | 868.2 g (+77.8) |
| With coupon | 811 g | 894.0 g (+83) |
Key v3 parts: turntable 68.4 g (v2 29.6), caps 7.1 each, gear 9.5, pinion 4.4, stubs 1.5/1.9, hubs 1.6, couplers 1.3, plates 10.4 each. The target of about 880 g is missed by 14 g with the coupon (met without it, 868 g). Single spool still enough.

## 7. Check results

- build.py: ok, all parts exported.
- check_print.py: 0 problem regions on every part (bridges <= 15 mm only). The first lightening windows had round roofs that failed (turntable, 4 regions); they now have 45 deg roof corners and a flat roof of 14 mm or less.
- check_screws.py (extended, uses `cad/holes_v3.py`): 0 problems; 74 M2, 36 M3 entries (plus camera screws in the BOM); cap screws seat to nut 9.60, tip past nut 1.20; plate M2 engagement 2.30 (must be 2.0-3.0); couplers 2.20.
- Gear: centre distance 36, pitch circles tangent; mesh overlap volume 0.0 mm3 at q2 = -15, 20, 42.5, 70, 100 (negative control gave 85 mm3). Free rotation measured +-0.45 deg at the pinion.
- joint_ranges.py: new shoulder parts are in the swept meshes. Closest table pick unchanged at 80 mm. The spring-fin collision is gone (fore toward +180 free to 130, v2 94).
- Interference sweep (q2 -15..100 step 5, q3 in -128/-100/-60/-20/20, q4 in -90/0/105, shoulder stack vs all, 0.5 mm3): 360 poses, no hits except at q3 = -128 with q4 = -90 (elbow fully folded, wrist folded back into the arm), where the gripper hits the turntable, upper plate R, caps and gear. v2 collides in the same pose (turntable vs gripper frame/servo/finger), so this is a pre-existing corner outside the working envelope; the plate R hit is new.
- Mast sweep (yaw -115..115, 5 poses): min clearance 16.4 mm (forearm plate R at yaw -115, q2 -15), shoulder stack min 21.5 mm (upper_arm_plate_R, yaw -115, straight out), shoulder servo A about 23 mm.

## 8. Open risks

- Lash: mesh +-0.45 deg at the pinion = 0.45 deg at the joint (0.9 deg total play); nominal design 0.36 deg. Dog play 2 x 0.7 deg at the pinion = 0.7 deg at the joint. Keyed interfaces dominate and depend on printer tolerance: 0.85 to 1.35 deg each way per interface at 0.05-0.08 mm oversize (hex 1.06-1.7, double-D 1.35-2.15). Total joint lash is therefore a few degrees at worst. At the tool (reach about 335 mm, mm = rad x r) 1 deg is about 5.8 mm. Slit-clamp hubs or plate bosses would reduce it (not implemented). Tune KEY_OVER / END_OVER with coupon pieces I and J first.
- Servo speed halves at the shoulder (2:1), resolution doubles.
- Stall torque breaks the pinion teeth (SF 0.9): the torque limit of about 45 % is mandatory, set in firmware.
- With H_SHOULDER 102 a straight arm raised beyond q2 about 64 deg hits the A010 holder, and the fore sweep from q2 = 90 toward -180 hits it at -26 (v2 free to -130). Mast and boom were not changed; suggested fix: raise BOOM_Z, A010_LENS_Z and MAST_LEN by about 20 mm.
- Upper toward -90 sweep is free to -12 (v2 -8): table contact because H is higher.
- Turntable is wider (servo spacing +-40.6); cable path is the plate lightening slot at x 18-39 with the servo leads leaving from the case rear.
- Plate boss plus a single M2 is the only retention of the plates on the gear stub: check it by hand on first build.
- A "spring_setup" shim in joint_ranges.py exists because the not-yet-merged sim/servo.py still imports it. The README/NOTES/v2_reports sections about the spring torque results are v2 history.
