# FEA report: 6-axis arm, 8 x HD1910M (branch v2-fea)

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
| horn_coupler_p | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 1.75 / 3.68 / 14.5 (horn coupler) | 0.93 / 1.95 / 7.7 (horn coupler) | 0.41 / 0.86 / 3.4 (horn coupler) |
| horn_coupler_n | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 2.19 / 3.26 / 15.0 (horn coupler) | 1.16 / 1.73 / 7.9 (horn coupler) | 0.52 / 0.77 / 3.5 (horn coupler) |
| yaw_shaft_p | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 1.42 / 1.43 / 8.1 (yaw shaft) | 0.75 / 0.76 / 4.3 (yaw shaft) | 0.33 / 0.34 / 1.9 (yaw shaft) |
| yaw_shaft_n | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 1.21 / 1.38 / 8.1 (yaw shaft) | 0.64 / 0.73 / 4.3 (yaw shaft) | 0.28 / 0.32 / 1.9 (yaw shaft) |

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
