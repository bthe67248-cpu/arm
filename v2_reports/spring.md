# Shoulder counterbalance spring, built into the design (branch v2-spring, base 328057c)

Units: mm, N, N·m per servo unless stated. Everything below was run on the final geometry in this branch (numbers from `sim/results_*.json`, `out/joint_ranges.json`, `fea/results/spring_*.json`). "Before" = the committed results of the base commit (no spring).

## 1. What was built

**One set of numbers.** `cad/params.py` holds `SPRING` (k, F0, Lf, wire, OD, coils, hook length, default holes), `SPRING_A_HOLES`, `SPRING_B_HOLES`, `SPRING_SLOT`, the cheek thicknesses and `spring_setup()`. CAD (`cad/spring_mount.py`), the sim (`sim/build_model.py`, `sim/servo.py`), the checks and the controller all take their numbers from it. The controller must not need cadquery, so `sim/build_model.py` writes `control/spring.json` from `params.py`, and `control/pairing.py` carries the same numbers as `SPRING_DEFAULT`, used when the file is missing; `control/test_pairing.py::test_spring_numbers` fails if `params.py`, `spring.json` and `SPRING_DEFAULT` ever differ.

| item | value |
|---|---|
| Anchor A (post, turntable, yaw frame, from the shoulder axis) | x -24.8, z +40.0 (absolute z 126.5), pin along y |
| Anchor B (fin, upper-arm frame), default hole B1 | x 88.0, z +38.0 |
| Fin holes B0 / B1 / B2 | (83, 46) / (88, 38) / (92, 28) |
| Spring | music wire Ø0.9, OD 15, free length inside the hooks Lf 42 (pin centre distance 45 with the Ø3 pin), 17.5 active coils, body 16.6, hooks flat in the XZ plane, k 0.13 N/mm, F0 2.1 N |
| Law | F = F0 + k (L - Lf - 3), L = pin centre distance; MuJoCo spatial tendon between sites `spA` and `spB`, `stiffness = k`, `springlength = -F_base/k`, F_base = F0 - k (Lf + 3) = -3.75 N |
| Length over the shoulder range (-15..100) | B0 47.9..118.1, B1 48.8..122.4, B2 49.4..126.4 mm |
| Force over the range | B1: 2.6 N (q2 100) .. 12.2 N (q2 -15); B0 max 11.5 N, B2 max 12.7 N |

This is not the study's anchor pair (A -24.8/+36, B 84/+35): with real posts and cheeks the Ø15 body hit the turntable and the cradle, so A went to z +40 and B to (88, 38), and the fin holes were laid out around it. Worst shoulder demand per servo stayed at least as good as the study's (section 5).

**CAD, no new printed parts.**
- Post: in `turntable()`. The back wall now reaches the plate's rear edge (x -29, was -27.5), a stem rises from it with a 45° buttress on the rear side (8 mm deeper root, added after the first FEA of the post) and a front flare above the servo tops; two cheeks with a 2.6 mm slot between them; the post fans out to ±18 mm at the wall top.
- Fin: in `elbow_cradle()` (rear block, x 75..84.5, top z +10). The fin is part of the cradle's solid, so the load path is cradle → the two M3 clamp screws and the yoke screws → upper-arm plates, and the cradle's own walls to the elbow servos. Three pin holes (B0..B2) with nut slots; only one is populated. Hole B0 is at (83, 46), not 82: at 82 the closest pin distance was 46.96 mm, 1.96 mm over the closed length of 45, so it moved 1 mm to give 47.9 (margin 2.9 mm).
- Pin: M3×12 **steel** socket head screw along y into a captive M3 nut. The 7075 aluminium arm screw (the usual kind in the arm) was not used here because the spring hook turns on the shank and would wear aluminium threads; the steel M3×12 is already a BOM item. Strength is no issue either way (12 N on a 7 mm² shank). y layout: head cheek 4.0 mm (head on the outer face, no counterbore), slot 2.6 mm centred on y = 0 for the hooks (0.9 mm wire, loop and transition two wires thick), nut cheek 6.0 mm with the nut centre 2.6 mm from the slot face (slides in from the side). `check_screws.py`: seat to nut centre 9.1..9.2 mm, **tip 1.6..1.7 mm past the nut** (≥ 1), slot exit ok, 0 problems. The slot is cut only where a hook can be (union of the hook envelope, OD wide, over every shoulder angle and every hole pair, +0.6 mm).
- Printing: no supports in `PRINT_ROT`: `check_print.py` 0 problem regions in all parts (turntable 10 short bridges ≤ 15 mm, elbow cradle 30; all inside the existing bridge allowance). Screw access: the head cheeks face outward (post: -y side, fin: -y side), so a 2.5 mm hex key reaches every pin head with nothing in the way; the nuts slide in from the +y side.
- Cables: the fin starts at z' +10 on the cradle block and rises away from the channel; the spring body stays at least 1.0 mm (B2), 3.9 mm (B1), 6.3 mm (B0) from a cable envelope that extends to z' +12 in both links (section 3).
- Added mass (50 % infill model): turntable +10.1 g, elbow cradle +7.0 g, spring 4.4 g (computed from wire length: 7.85 g/cm³), pin screws and nuts 3.0 g; total +24.3 g (arm 1280.3 → 1304.6 g, moving parts 375.5 → 399.8 g); yaw link centre of mass moves back 3.7 mm (x -5.8 → -9.5). All in `sim/link_masses.json` and `cad/mass.py` (`shoulder_spring`, `spring_mass_g()`).
- BOM.md: +2 steel M3×12, +2 M3 nuts, +1 spring (buy 3 to 5 to choose from).

## 2. Joint ranges and clearance

`cad/joint_ranges.py` (real meshes, post and fin included): ranges inside `JOINT_LIMITS` are free. Shoulder up: first hit at 104° (upper-arm spacer against the post), the software limit is 100°, so the post is now a hard stop 4° beyond it (before the spring: free to 190°). Elbow: -132 (unchanged, forearm plates against upper-arm plates) and +96 (was +132; the fin against the forearm spacer), the limits are -128 and +20. Yaw ±115: free against `tube_mast` in every sweep pose; the sweep that is first to hit the mast does so at -135 (wrist bracket), as before.

`sim/check_spring_clearance.py` (spring = Ø15 capsule from hook to hook on the pin axis, hooks as flat OD-wide rectangles in y = 0, post/fin/everything as the real meshes; shoulder -15..100 in 5°, elbow -128/-90/-40/0/20, wrist -90/0/105, all three hole pairs, feasible = lowest part ≥ 2 mm above the table):

| fin hole | spring length mm | body to nearest part | hook envelope to slot wall | to cable envelope (z' ≤ +12) |
|---|---|---|---|---|
| B0 (83, 46) | 47.9 .. 118.1 | 1.3 (turntable, q 100/-128/-90) | 0.3 | 6.3 |
| **B1 (88, 38), default** | 48.8 .. 122.4 | **2.3** (turntable, same pose) | 0.9 | 3.9 |
| B2 (92, 28) | 49.4 .. 126.4 | 2.2 (elbow cradle) | 0.4 | 1.0 |

Spring against the mast (plan view, yaw ±115, every q2 and hole): 35.7 mm. Length margins: shortest pin distance minus the closed 45 mm = 2.9 (B0), 3.8 (B1), 4.4 mm (B2), all ≥ 2. Longest extension past free: 73.1 / 77.4 / 81.4 mm (1.74 / 1.84 / 1.94 × Lf); body shear stress 12.2 N: 655 MPa (about 30 % of the 2200 MPa UTS of 0.9 mm music wire), so the extension limit comes from the hooks, not the body (section 8). The 1.3 to 2.3 mm gaps between the coil body and the turntable are small: a real spring with OD above 15.3 mm will not fit, and the first thing to do on the real arm is to sweep the shoulder by hand with the spring fitted. The hook-to-slot-wall values are the slot's own 0.6 mm margin minus sampling; the real hook is smaller than the OD-wide rectangle used.

## 3. Sim and control

- `sim/build_model.py` puts the spring (sites `spA`, `spB`, tendon `shoulder_spring`, masses of both ends) into every model it writes: `arm`, `arm_i30`, `arm_free_base`, `arm_free_base_i30`, `arm_taped_base`, `arm.urdf` meshes. `servo.load(..., spring=True)` default, `servo.set_spring(m, on)` switches the tendon stiffness for before/after runs; `servo.gravity_torques` uses `mj_inverse`, which counts the passive tendon force, so check_torque, check_motion's feed-forward, check_tipping, grasp_cube and the FEA loads all include the spring. `sim/relief_lib.py` (study code) now edits the built-in tendon instead of adding its own.
- Only other place that read gravity from `qfrc_bias`: `practice/vision_sim/real_servo.py`; now `qfrc_bias - qfrc_spring` (the tendon force is part of `qfrc_passive`/`qfrc_spring`, not of `qfrc_bias`).
- `control/pairing.py`: `spring_lift(q_shoulder_deg)` (pin geometry → length → force → lever arm) is subtracted from the shoulder term of `gravity_ff()`; `spring=False` gives the old behaviour; `load_spring()` reads `control/spring.json`.
- `control/test_pairing.py`: gravity test now compares against MuJoCo with the spring, 10 % criterion kept (result: within 0.1 %), on four reach poses and two folded poses where the spring wins (shoulder servo torque negative: -0.18 N·m at q 0/-128/90; gravity alone would be positive); the lift is also checked against the spring-off MuJoCo difference to 5 mN·m. New: `test_spring_numbers`, `test_park`. All of `test_pairing.py` passes (7 tests).
- Other tests: `practice/lessons/lesson09_run_tests.py` (and `safer`) 6 of 6 pass (run from a copy with the Windows work path pointed at this tree); `lesson10_safer_tests.py`, `mujoco_lesson/step3_gravity.py` (controller vs MuJoCo worst difference 0.00014 N·m over 12768 poses) and `step6_startup_tests.py` run and the parts that print spring-dependent numbers were updated (lesson07 torque/tipping hand calculations, step3 hand sum). `pc_arm/test_pc.py`: 11 of 17 pass, identical to the base commit; the six failures are the ones that render with OpenGL, which this machine does not have. `test_teach`, `test_podium_pc`, `vision_sim` tests were not run (need rendering or the Windows rig).

## 4. Before → after (check scripts, default 50 % infill model; per servo)

**check_torque** (supplier rating 0.294 at 6 V, 0.363 at 7.4 V):

| straight out, level, TCP 335 mm | shoulder before → after | elbow | wrist |
|---|---|---|---|
| 0 g | 0.273 → 0.062 | 0.126 | 0.076 |
| 25 g | 0.314 → 0.103 | 0.153 | 0.106 |
| 50 g | 0.356 → 0.144 | 0.181 | 0.137 |
| 100 g | 0.438 → 0.226 | 0.236 | 0.198 |

Max payload straight out and level: 6 V 13 → 141 g; 7.4 V 55 → 183 g (+128 g). From then on the elbow is the limit. Whole-range worst with 50 g payload: shoulder 0.356 (arm straight out) → 0.191 (q 0.-15/-128/-30, the spring over-lifting a folded arm, not gravity), so the 6 V rating (0.294) is no longer exceeded anywhere (before: 121 % straight out); elbow 0.181 and wrist 0.137 unchanged. Table picks, TCP z 25 mm, max payload g (6 V / 7.4 V), before → after:

| reach mm | 6 V | 7.4 V |
|---|---|---|
| 100 | 417 → 485 | 558 → 625 |
| 160 | 163 → 313 | 250 → 401 |
| 200 | 89 → 261 | 159 → 332 |
| 260 | 47 → 193 | 101 → 247 |
| 320 | 19 → 153 | 62 → 197 |

Near picks are elbow limited and barely change. The 30 % infill model gives the same picture (`results_torque.json`).

**check_motion** (pick and place with 50 g, gravity feed-forward on; supply limit 5 A; `results_spring.json`, same model with the spring switched off for the "before"):

| move | V | mean A | peak A | energy J | shoulder peak N·m | max shoulder tracking error |
|---|---|---|---|---|---|---|
| 1.2 s | 6.0 | 0.57 → 0.39 | 0.79 → 0.60 | 44.6 → 30.2 | 0.289 → 0.173 | 1.8° → 1.7° |
| 0.8 s | 6.0 | 0.59 → 0.40 | 1.00 → 0.81 | 33.2 → 22.6 | 0.326 → 0.205 | 2.6° → 2.6° |
| 0.5 s | 6.0 | 0.63 → 0.44 | 1.76 → 1.45 | 25.6 → 17.7 | 0.437 → 0.299 | 4.2° → 4.1° |
| 0.8 s | 7.2 | 0.53 → 0.37 | 0.87 → 0.72 | 35.9 → 25.3 | 0.326 → 0.205 | same |

Energy -31 to -32 %, peak bus current -17 to -24 %, always far below 5 A (peak 1.45 A at 6 V in the fastest move); no time at the voltage limit; the arm's lowest point over the table is unchanged (9.2 mm). Gravity sag with feed-forward that knows the spring: 0.0 mm at the three table poses (without feed-forward 3.7 / 6.3 / 10.3 mm). A pair mismatch of 2 counts costs the loaded servo 0.012 N·m, as before.

**check_tipping** (base now 905 g with the arm): static margin with 50 g 9.7 → 10.7 mm (30 % infill 10.1 → 11.0); payload that tips at 300 mm 161 → 169 g, at 240 mm 296 → 306 g; dynamic margins +1.0 / +1.0 mm (pick and place 0.8 s / 0.5 s), +0.6 mm (yaw swing at 240 mm), +2.1 mm (1.0 s swing at 300 mm, 5.1 → 7.2); the one that is worse: the 0.8 s swing at 300 mm, -6.0 → -6.7 mm (negative, i.e. still beyond the tipping margin, as before). Free-standing slide/yaw numbers move by a few tenths of a mm; no pass/fail changed. The spring is internal to the arm, so the shifts are mass: the post pulls the yaw link's centre of mass back.

**grasp_cube** (`results_grasp.json`): cube lifted 64.3 → 64.4 mm, slip 0.36 mm, carried tilt 11.74°, peak grip force 4.5 → 4.3 N at friction 0.25; the friction 0.04 case still slips out (164 mm), unchanged. Nothing sensitive to the shoulder spring.

Radial load on each shoulder output shaft (spring pull minus half the arm weight, worst at q2 -15): about 6.0 N per shaft with the spring (11.9 N in all) against about 1.5 to 2.0 N before: 3×. Not verified against the HD1910M output shaft rating.

## 5. Power off

`sim/check_poweroff.py` → `results_poweroff.json`: all servos limp (ctrl 0), joint friction = bench fit (0.02 N·m per servo) and 3× that, 6 s. The arm meshes have no collision geometry, so table contact is reported as the time and joint speed at the first touch; what happens after the touch is not simulated.

| start pose | with spring (friction 1×) | without spring |
|---|---|---|
| **PARK: shoulder 100, elbow -10, wrist 0** | **stays**, 0 deg/s (leans back at most to the 104° post stop) | stays |
| shoulder 90, elbow 0 (arm straight up) | stays (91.2 / -0.6) | stays |
| HOME (90 / -90) | forearm drops, tip touches the table after 0.24 s at 240°/s, then shoulder settles at 53°, elbow -128 (stop), wrist -10; 1.4 s | falls to q2 -15 at 620°/s, touches at 0.22 s |
| old park (150 mm out, 26 mm up, pitch 80) | tip touches the table after 0.10 s at 92°/s; same final fold | 0.08 s at 121°/s |
| pick poses, straight out, 45/-45 | touch after 0.06 to 0.22 s at 110 to 300°/s | similar |

So the spring does not make a switch-off from a lowered pose worse (the gravity torque beats the spring in every extended pose), and it does not make it better: the arm collapses onto the table in about a tenth of a second whether or not a spring is fitted. What the spring changes is the end state: shoulder and elbow fold up to about shoulder 55° with the elbow against its stop, instead of lying flat at q2 -15. With friction 3× the arm stops earlier (30 to 70°) and slower. Nothing swings up by itself at power-off, whatever the study suggested, except a folded arm.

PARK is not a true equilibrium: the net passive torque on the shoulder there is 0.042 N·m pushing backwards (gravity 0.048 minus 0.006 from the spring: the spring lift changes sign at about 98° and is -0.0065 N·m at 100°); friction holds it (0.04) or it creeps at most 4° until the spacer touches the post; the elbow (0.008 N·m) and wrist (0.008) are inside their friction. It is the one pose in the control code that is already gentle, so **no pose change was needed; the torque-off sequence was**: `control/pairing.py` got `PARK` (the same pose as `practice/vision_sim/brain.PARK`) and `Servos.park_and_off()` (ramp with gravity and spring feed-forward to PARK, then every servo off; CLI `pairing.py <port> park`), tested in `test_pairing.py::test_park`. Programs: `practice/pc_arm/run_pc.py park` and `lesson10_safer_tests` now park upright instead of 30 mm above the table (which used to drop onto the table; with the spring it still drops, then folds). `practice/mujoco_lesson/step6_startup_tests.py` E-stop table gained the PARK row.

First power-off tests on the real arm: hold the upper arm with a hand (or stand a foam block under the wrist) and switch off from HOME, from PARK and from a lowered pose, one at a time; expect HOME and low poses to drop and then fold, PARK to stay or lean back onto the post; a loose arm with the spring fitted and a stiff servo gear train may creep, so test PARK with a 50 g payload too (sim: stays, `spring_f1_50g`). Do not use the old low park. Zeroing the shoulder at 90° with its torque off is unchanged: the spring lifts only 0.036 N·m there.

## 6. FEA

Method: the `fea/` toolkit (CadQuery, gmsh, CalculiX; orthotropic PLA, in-plane / across-layer allowables from `fea/REPORT.md`: static 10 / 4.44 MPa, transient 20 / 8.9, abuse 45 / 20, smoothed over 1.5 mm; mesh 2.0 mm, 1.2 / 0.9 mm refined at the pin). The spring force is applied as a pin bearing load on the real hole through the slot cheeks (`fea/run_spring.py`, results `fea/results/spring_post*.json`, `spring_fin0/1/2.json`). Stress is linear in force, so the table gives MPa per newton (smoothed von Mises / in-plane principal / across-layer normal):

| part | vM | p1 | s_n (across layers) |
|---|---|---|---|
| post on the turntable (8 mm buttress) | 0.370 | 0.302 | 0.184 |
| fin hole B0 on the cradle | 0.307 | 0.349 | 0.285 |
| fin hole B1 | 0.249 | 0.266 | 0.227 |
| fin hole B2 | 0.186 | 0.177 | 0.152 |

Safety factor against the static allowable (governed by the across-layer normal stress, 4.44 MPa; mesh sensitivity about 10 %):

| load | post | B0 | B1 | B2 |
|---|---|---|---|---|
| nominal peak (11.5 N B0, 12.2 N B1, 12.7 N B2) | 2.0 | 1.35 | 1.6 | 2.3 |
| 1.5 x stiff spring (18.3 N) | 1.3 | 0.9 (not allowed) | 1.07 | 1.5 |
| per-hole cap (14 N B0, 16 N others) | 1.5 | 1.1 | 1.2 | 1.6 |

Consequences: all holes are acceptable at their caps against the static allowable; B0 only up to 14 N (this is why the trim helper and hole table cap B0 at 14 N); a spring that would pass 16 N is rejected, not reinforced. The peak force happens only near shoulder q2 -15 (arm low); at normal working poses the load is far below it, and the abuse allowables (45 / 20 MPa) are not reached anywhere. An earlier post version without the buttress gave 9.3 MPa across layers at 24 N (failed); the 8 mm rear buttress is the reinforcement and was enough, no further changes were made. Pin: steel M3x12 in shear and bearing, not critical.

Rerun of the existing models with the spring present: turntable (standard load cases, cached spring-off loads; the spring pin cases are superposed, which is the consistent way since the cached loads are spring-off) minimum SF 3.4 / 6.5 / 2.9 / 1.4 (static / dynamic / stall / push) against 3.6 / 6.9 / 3.2 / 1.3 before. upper_arm (with the fin on the cradle, h 3.0 mm) cradle: static 9.3 (was 9.1), dynamic 10.5 (10.4), stall 5.65 (5.51), push 4.1 (4.2); plates unchanged within 2 %. The fin changes the existing upper_arm result by less than the mesh sensitivity. Not verified: fatigue of printed PLA at the pin over many sweeps; print and test the post and fin before relying on them, with the 14 / 16 N caps as the stop rule.

## 7. Buying spec and trimming

**Spring to buy (nominal; buy 3 to 5 close to it and measure them):**

| item | value |
|---|---|
| Type | extension spring, close wound with initial tension, **both hook loops in the same plane** (machine/German hooks or side hooks, planes aligned within about 10°) |
| Wire | music wire (ASTM A228), Ø0.9 mm (Ø0.8 to 1.0 passes the table if k comes out in range; stainless 302 has 12 % lower G, so about 12 % lower k) |
| Outside diameter | **15.0 mm, at most 15.3** (the coil body clears the turntable by 1.3 to 2.3 mm; anything bigger does not fit) |
| Free length, inside the hooks | **42 mm, not longer**. With the three holes: Lf ≤ 43.4 (B0), 44.3 (B1), 44.9 (B2) still keeps 1.5 mm to coil bind; at 42 the margin is 2.9 / 3.8 / 4.4 mm |
| Body length / coils | 16.6 mm closed, 17.5 active coils (18.5 turns) |
| Hook | inner width at least 3.4 mm (the pin is Ø3), bend radius at least 2 mm (hook fatigue is the weak point), hook length about 12.7 mm from the loop to the first coil (pin centre to body 14.2 mm) |
| Rate k | **0.13 N/mm** (0.10 to 0.18 is covered by the holes, below) |
| Initial tension F0 | **2.1 N** at Lf 42 (1 to 3 N covered) |
| Load and extension | working peak 12.2 N at 77 mm extension past free (B1); ask for a maximum load of at least 16 N, or a maximum extension of at least 1.9 × the free length (about 80 mm); body stress at 16 N is 859 MPa (39 % of UTS); hook stress was estimated 54 % of UTS at 11.5 N (study), not verified |
| Mass | 4.4 g |

**What the three fin holes cover** (`sim/results_spring_table.json`, `sim/spring_table.py`, A fixed): k 0.10 to 0.18 N/mm and F0 (corrected to a 42 mm free length: F0eff = F0 + k (42 - Lf)) 1.0 to 3.0 N, except k 0.18 with F0eff 2.5 or more (every hole above its cap). Pick rule: the hole with the lowest worst shoulder demand at 100 g, with peak force at most 14 N for B0 and 16 N for B1 and B2 (the FEA caps; post and fin are checked to 1.5 x 16 N) and shortest pin distance at least Lf + 4.5. Worst shoulder demand per servo with the pick, nominal spring (k 0.13, F0eff 2.1): 0 / 50 / 100 g = 0.108 / 0.169 / 0.235 N·m (B1); across the whole covered range the 100 g worst case is 0.212 to 0.288 N·m (inside the 6 V rating 0.294), the 50 g worst case 0.154 to 0.207. Hole choice moves the worst demand by typically 0.02 and at most 0.045 N·m, and the peak force by up to 1.4 N: trimming is a refinement and a safety limit, not a rescue.

**Hole table** (rows k in N/mm, columns F0eff in N; nearest cell):

| k \ F0eff | 1.0 | 1.5 | 2.0 | 2.5 | 3.0 |
|---|---|---|---|---|---|
| 0.10 | B1 | B1 | B1 | B0 | B0 |
| 0.12 | B1 | B1 | B1 | B1 | B1 |
| 0.13 | B2 | B2 | B1 | B1 | B1 |
| 0.14 | B2 | B2 | B2 | B2 | B1 |
| 0.16 | B2 | B2 | B2 | B2 | B1 |
| 0.18 | B2 | B1 | B1 | none: too stiff | none: too stiff |

B0 = (83, 46) is the shortest lever and lowest force; B2 = (92, 28) the longest and highest. Full rows with the peak force in `results_spring_table.json`.

**Trimming procedure (before fitting the spring on the arm):**
1. Measure the free length Lf inside the hooks (inner edge of one loop to the inner edge of the other, calipers' inside jaws; or the overall length over the hooks minus 1.8 mm).
2. Hang the spring from a hook and put 300 g on it (2.94 N, more than F0 so it opens). Read the length inside the hooks L1. Then 700 g (6.87 N): L2.
3. k = 3.93 N / (L2 - L1 in mm). F0eff = 2.94 N - k × (L1 - 42). Example for the nominal spring: L1 48.5, L2 78.7 → k 0.130, F0eff 2.1 N.
4. Look up the hole in the table, or run `python sim/trim_helper.py Lf 300 L1 700 L2`, which prints k, F0 and, for each hole, peak force, shortest and longest pin distance, worst demand at 0/50/100 g and OK / NOT OK, then the hole to use ("NONE" = pick another spring). Do not use a hole marked NOT OK even if it is the best one.
5. Fit the pin (steel M3×12 into the captive nut) in the chosen fin hole; the post has only one hole. Spring orientation: hook planes in the XZ plane (hooks flat in the arm's plane), slot is 2.6 mm.
6. Sweep the shoulder by hand from -15 to 100 with the elbow folded and then straight: the spring must not touch the turntable, the cradle or the cables, and must never go slack. With the shoulder torque on and nothing in the gripper, straight out and level, the shoulder load should be about 0.06 N·m per servo (the sim; 21 % of the 6 V rating; the sign and scale of the servo's load reading are not verified); a much higher value means the spring is weak, go one hole out (B0 → B1 → B2), a negative one means too strong, go one hole in.

**Check a listing without measuring** (`python sim/trim_helper.py listing d OD body`): active coils n = body length / d - 1 for a close-wound spring (body = (n + 1) d), D = OD - d, **k = G d⁴ / (8 D³ n)**, G = 79 000 N/mm² (music wire). Nominal: d 0.9, OD 15, body 16.6: n = 17.4, k = 0.132 N/mm. Others: d 1.0 / OD 16 / body 20 gives k 0.154 (but OD 16 does not fit); d 0.8 / OD 12 / body 15 gives 0.162. Real springs scatter ±15 % in k and ±1 N in F0; initial tension is rarely listed, so measure it as above. Reject any listing with OD above 15.3, free length (inside hooks; many listings give the length over the hooks, which is the inside length plus about 1.8 mm for Ø0.9) above 44, or a maximum extension below about 80 mm.

## 8. Not verified, open questions

**Not verified**
- A real spring: k, F0, closed length, hook shape and fatigue life (about 57 % of UTS in the hook at the 12.2 N peak is general knowledge from the study, not a calculation here; every shoulder sweep is one cycle).
- HD1910M output shaft radial rating against 6 N per shaft (3× the old load) and whether the servo gear train backs-drives when limp (friction in the power-off test is the sim's bench fit, with 3× shown).
- PLA creep of the post and the fin under 2.6 to 12 N held for hours (FEA is linear and short-term), and the interlaminar strength across layers (an allowable, not a measurement). A pull test of the printed post with 25 N is the check.
- The 1.3 to 2.3 mm gap between the Ø15 body and the turntable relies on the OD staying at 15 mm and on printed-part accuracy.
- Spring against cables (modelled as a box to z' +12), and the real routing of the servo leads past the fin.
- Not run: `test_teach.py`, `test_podium_pc.py` and the `vision_sim` scripts (rendering, Windows rig); `pc_arm/test_pc.py` 11 of 17 as at the base commit (OpenGL tests fail here). `build-guide` scripts (verify_guide, make_assets, make_renders, check_cameras) were not run, as instructed, and the build guide does not mention the spring, the three pin holes or the new PARK yet; `build-guide/holes.py` runs. (Done afterwards in the guide pass: step 16 fits the spring, and the guide, renders and checks were rerun; see `v2_reports/guide.md`.)
- The elbow stays the limit after the spring (about 213 g at 7.4 V): the study's elbow numbers are unchanged.

**Open questions for the owner**
1. Buy: three to five springs near 0.9 / 15 / 42 / 0.13 N/mm (kit or custom)? A custom spring would cost more but fixes the hook shape and Lf; it is the owner's decision.
2. Is a printed post and fin acceptable for a permanently loaded 2.6 to 12 N pin, or should the post be a metal bracket? (FEA below says it is lightly stressed; creep is not tested.)
3. The post is now a hard stop at 104° and the software limit is 100°: keep 100? (Park uses 100.)
4. Park/shut-down behaviour: is "stand the arm up before power-off" (`park_and_off`) enough, or should the arm get a lanyard / foam stop for power loss? A plain power cut from a lowered pose still drops the arm.
5. The shoulder shaft radial load, 3× higher: ask the servo supplier for the radial rating, or test with the spring fitted and a 7.4 V supply before leaving it assembled.
