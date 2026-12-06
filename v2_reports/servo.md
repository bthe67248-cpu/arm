# Servo relief study (branch v2-servo, base 334b95c)

Units: N·m per servo unless stated. Demand = joint torque / servos in the joint (shoulder 2, elbow 2, others 1). Ratings: 0.294 at 6 V, 0.363 at 7.4 V (0.353 at 7.2 V). Static gravity torque from MuJoCo `mj_inverse` over the full q2/q3/q4 grid (12768 poses, 8395 feasible = lowest part at least 2 mm above the table and no base overlap). Link lengths and reach are unchanged by every measure here.

## 1. Sensitivity (mN·m per gram, per servo, worst pose = arm straight out)
Shoulder / elbow / wrist-pitch. Rule: shoulder = 0.0098 mN·m/g per mm of horizontal distance from the shoulder axis, elbow = same from the elbow axis (forearm and beyond), wrist = same from the wrist axis. Only the parts beyond a joint load that joint.

| Item (mass g) | Shoulder | Elbow | Wrist |
|---|---|---|---|
| Fingers (6.2 each) | 1.54 | 1.00 | 1.02 |
| Gripper cover (13.3) | 1.40 | 0.86 | 0.73 |
| Vision AI V2 + XIAO + OV5647 (21) | 1.37 | 0.83 | 0.68 |
| Gripper servo (21) | 1.37 | 0.83 | 0.68 |
| Gripper frame (17.9) | 1.32 | 0.78 | 0.57 |
| Wrist roll servo (21) | 1.19 | 0.65 | 0.31 |
| Wrist bracket (13.3) | 1.10 | 0.56 | 0.13 |
| Wrist pitch servo (21) | 0.99 | 0.45 | 0 |
| Wrist cradle (15.5) | 0.91 | 0.37 | 0 |
| Forearm plates (7.1 each) / spacer (6.5) | 0.71 / 0.76 | 0.17 / 0.22 | 0 |
| Elbow servos (21 each) | 0.50 | 0 | 0 |
| Elbow cradle (17.5) | 0.43 | 0 | 0 |
| Upper arm plates / spacer | 0.20 to 0.25 | 0 | 0 |
| Turntable, shoulder servos, yaw parts | 0 | 0 | 0 |

Along-arm table (any point mass) is in `sim/results_sensitivity.json` (`along_arm`). Payload at TCP (335 mm) costs about 1.67 / 1.13 / 1.28 mN·m per gram. Worst unloaded poses: shoulder 0.276 (arm straight out), elbow 0.128, wrist about 0.09. At 50 g: 0.359 / 0.183 / 0.139.

## 2. Shoulder extension-spring counterbalance (recommended)
Spring between a post on the turntable (yaw frame) and a fin on the upper arm (upper frame). Spring torque depends on q2 only, so elbow and wrist demand are unchanged (verified, change 0.000).

**Geometry (frames of cad/params.py, mm, XZ plane, y = 0 centre line)**
- Anchor A on turntable, yaw frame: x -24.8, z 36.0 above the shoulder axis (absolute z 122.5). Pin axis along y.
- Anchor B on upper arm, upper frame: x 84.0, z 35.0 (above the arm centreline, pin axis along y).
- Post (cad/proto_counterbalance.py `post()`, STL `v2_reports/servo_proto/spring_post.stl`): stem on the back-wall top, top box x[-29,-21.5] y[-9,9], pin pad with 3 mm pin hole. About 3.6 g. Fin (`fin()`, `spring_fin.stl`): box x[78.5,89.5] y[-7,7] z[10,39], 3 mm pin hole at (84,35). About 3.3 g. Keep cables below z' +12 in the channel (spring passes above).
- Spring spec (general knowledge, not a listing): music wire 0.9 mm, OD 15 mm, body about 16.6 mm, 17.5 active coils, free length (inside hooks) 42 mm max, rate k 0.13 N/mm ±15 %, initial tension F0 2.1 N ±1 N, machine/German or side hooks aligned in the XZ plane. Fmax about 11.5 N at 72.5 mm extension (1.73 x free length). Body stress 28 % of UTS, hook stress 54 % of UTS (hook fatigue is the weak point, hooks should have a generous radius). Spring mass 4.3 g plus post/fin 6.9 g (3 g tab allowance used in sim).
- Availability: springs of this size (OD 12 to 16, wire 0.8 to 1.0, free length 40 to 55) are common in hobby extension-spring assortment kits, but a kit rarely holds this exact k and F0 together; expect to pick the nearest and trim by moving A or B (see tolerance). Closed length is about 45 to 46 mm so minimum pin length 47.3 mm leaves only 2.3 mm margin: do not use a spring with free length above 42 mm.
- Law implemented: F = F0 + k(L - Lf - 3 pin), MuJoCo spatial tendon between sites A and B (springlength = -F_base/k, F_base = F0 - k(Lf+3)); analytic vs MuJoCo error 0.000 N·m.

**Spring torque on the shoulder (total, both servos), N·m:** q2 -15: 0.348; 0: 0.372; 15: 0.366; 30: 0.330; 45: 0.270; 60: 0.193; 75: 0.113; 90: 0.044; 100: 0.007.

**Worst-case demand per servo, before then after** (feasible poses; whole range in JSON):

| Payload | Before | After | Pose of worst after (q2,q3,q4) | Most negative after |
|---|---|---|---|---|
| 0 g | 0.276 (76 % of 7.4 V) | 0.113 (31 %) | 100, 20, 60 (spring wins, arm pushed up) | -0.113 |
| 50 g | 0.359 (99 %) | 0.181 (50 %) | -15, 16, 0 | -0.160 |
| 100 g | 0.441 (121 %) | 0.262 (72 %) | -15, 16, 0 | -0.208 |

Poses over the 7.4 V rating: 100 g before 17.7 % of feasible poses, after 0 %. Over the 6 V rating (0.294): 50 g 19 % to 0 %, 100 g 39 % to 0 %. Whole range (including below-table) after: 0.138 / 0.181 / 0.262.

**Overcompensation:** the spring over-lifts when the arm is folded up (q2 near 100) and empty: signed demand -0.113 at 0 g (41 % of the old worst case), -0.208 at 100 g payload extremes of the opposite sign. It is inside the rating everywhere, but demand magnitude rises up to +0.056 (0 g), +0.069 (50 g), +0.083 (100 g) in 6 to 8 % of feasible poses (mostly q2 20 to 75 with elbow bent). The shoulder floor near q2 = 100 cannot be improved by any shoulder spring.

**Capacity (max payload at TCP, shoulder-limited, before then after):**
- Straight out (TCP 335 mm): 6 V 11 to 123 g; 7.2 V 47 to 159 g; 7.4 V 53 to 165 g (+112 g).
- Level 320 mm: 7.4 V 66 to 178 g.
- Table picks z 25 mm: r 160: 250 to 389 g; r 200: 157 to 313; r 260: 100 to 232; r 320: 61 to 178 (7.4 V). Near picks r 80 are elbow-limited (658 g), unchanged.
- After the spring the elbow becomes the limit at about 213 g (7.4 V). Elbow trim of 2 counts lowers every number by about 8 g.

**Radial shaft load on the shoulder shafts** (|M g ez - F_spring|, per shaft): without spring 1.5 to 2.0 N; with spring up to 5.7 N at q2 = -15 (11.3 to 11.4 N total, all payloads). Roughly 3x increase. NOT VERIFIED against the HD1910M output-shaft rating; treat as a risk and check the datasheet or test.

**Stress and tolerance** (`results_spring_tolerance.json`): k -15 %: capacity 153 g, Fmax 10.1 N; k +15 %: 180 g, 12.9 N; F0 -1 N: 155 g (shoulder worst at 100 g 0.275); F0 +1 N: 177 g, most negative at 0 g -0.113; free length +2 mm leaves 0.3 mm margin to closed length (risk of coil bind), -2 mm gives 4.3 mm. A or B off by 1.5 mm changes capacity 162 to 170 g. Overcompensation stays near -0.11 in all cases; so tolerances are tolerable. Hook-end margin is the thing to check: A 1.5 mm up gives 1.1 mm margin, B 1.5 mm in 0.9 mm.

**Clearance** (`results_spring_clearance.json`, feasible poses): spring body to nearest part 5.3 mm (upper-arm spacer at q = 98, -128, -90), post 7.1 mm, fin 24.9 mm. Below-table poses give 2.2 mm post to finger. Spring-to-cable interference not modelled.

**Motion check (check_motion hooked, sim/study_motion_spring.py)**, 5 A supply limit; bus current is far below it:

| Segment | V | Mode | Mean A | Peak A | Energy J | Shoulder peak N·m |
|---|---|---|---|---|---|---|
| 1.2 s | 6.0 | no spring | 0.57 | 0.80 | 44.8 | 0.290 |
| 1.2 s | 6.0 | spring | 0.40 | 0.60 | 31.3 | 0.182 |
| 0.8 s | 6.0 | no spring | 0.59 | 1.00 | 33.4 | 0.327 |
| 0.8 s | 6.0 | spring | 0.41 | 0.82 | 23.4 | 0.216 |
| 0.5 s | 6.0 | no spring | 0.64 | 1.77 | 25.7 | 0.437 |
| 0.5 s | 6.0 | spring | 0.45 | 1.45 | 18.3 | 0.313 |
| 0.8 s | 7.2 | no / spring | 0.53 / 0.38 | 0.88 / 0.72 | 36.1 / 26.2 | 0.327 / 0.216 |

Energy drops about 30 %, peak current about 20 to 30 %, tracking error unchanged. Without feedforward ("unaware") the spring causes up to 1.3 degree shoulder droop and 6.9 mm TCP error at 50 g; with spring-aware gravity feedforward the error is 0.0. Feed-forward: tau_spring(q2) = Bw.x*Fz - Bw.z*Fx with spring force F = F0 + k(L - Lf - 3) toward A, B in world coordinates; or tabulate the nine values above and interpolate. Not modelled: e-stop or power-off behaviour. On power loss the spring (0.37 N·m at q2 = 0) will lift the arm until it hits the stop at the unpowered holding torque of the servos; expect an arm that rises, so add a tie or a soft stop before first power-off tests.

## 3. Elbow counterbalance
A spring between the two links is internal and cannot change shoulder demand. Elbow torque with a perfect compensator that is a function of q3 only: 0.105 / 0.154 / 0.203 (0 / 50 / 100 g) versus now 0.128 / 0.183 / 0.238, i.e. 13 to 18 % lower. A function of the absolute forearm angle (needs a parallelogram or cable to the turntable) would give 0.039 / 0.069 / 0.100 but that is a large redesign. Verdict: no elbow spring now; after the shoulder spring the elbow is the limit only above about 213 g.

## 4. Camera board relocation
Only OV5647 stays on the gripper. Moving the Vision AI V2 + XIAO + 5 V buck (about 21 g + 2.7 g) back:

| Location | Shoulder | Elbow | Wrist | Payload gain straight out |
|---|---|---|---|---|
| Forearm near elbow (x 32, z 16) | 10.1 mN·m | 10.7 | 11.0 | +6 g (shoulder-limited) |
| Forearm mid (x 55) | 8.2 | 8.8 | 11.0 | +5 g |
| Wrist bracket (x 23) | 2.4 | 3.0 | 7.1 | +1.5 g |

Net of +2.5 g FFC and -1.4 g power wire. That is about 3 % of the rating. FFC path 247 mm total for the forearm option (15 to 30 cm requirement met only at the wrist option). Roll crossing over the helix: 15-pin 1.0 mm ribbon (16 mm wide) with 46 mm twist length gets 4 % edge strain at roll +-95 degrees; 120 mm gets 0.6 %; guideline for copper is 0.2 to 0.5 %, so FFC would fail. A 22-pin 0.5 mm FFC at 120 mm twist: 0.32 %. **Verdict: NO.** Gain is ~3 %, one added part (FFC) and reliability risk, with the pitch and roll crossings. Not worth it relative to the spring.

## 5. Other measures (shoulder / elbow / wrist, mN·m per servo)

| Measure | Sh | El | Wr | Cost / notes |
|---|---|---|---|---|
| 7.2 V to 7.4 V supply | 10.0 | 10.0 | 10.0 | free if PSU allows (rating 0.353 to 0.363) |
| Pair trim 2 to 0 counts | 12.3 | 12.3 | 0 | software, calibration |
| Print 30 % infill, 3 walls, 4 layers (-7.7 g) | 6.4 | 2.8 | 1.7 | slicer settings |
| Print 2 walls, 3 layers, 20 % infill (-39 g) | 34.5 | 16.0 | 10.0 | slicer, weaker plates/cradles |
| 10 % infill, same walls (-46.5 g) | 40.8 | 18.9 | 11.8 | slicer, weaker |
| Pocket gripper frame + cover (-11 g) | 14.9 | 8.9 | 7.1 | CAD edit |
| Plus wrist bracket pocketed (-4 g) | 19.2 | 11.1 | 7.6 | CAD edit |
| Wrist-pitch servo to forearm root + push rod | 5.6 | 7.2 | 0 | redesign, play |
| Elbow servos to turntable, parallelogram | 16.8 | -1.1 | 0 | big redesign |
| 60 g counterweight at x -50 | 14.7 | 0 | 0 | +60 g, +BOM, yaw inertia |
| 100 g counterweight at x -60 | 29.4 | 0 | 0 | +100 g, +BOM |
| Boards to forearm | 10.1 | 10.7 | 11.0 | FFC risk, rejected |

## 6. Ranking
1. Shoulder spring: about 0.186 per servo at straight-out (51 % of 7.4 V rating), +112 g payload. BOM: one spring, two printed pins/tabs (about 11 g) and a 3 mm pin pair. Spring torque dwarfs every item below by roughly 5 to 15x.
2. 7.4 V supply: 10 mN·m (2.8 %), zero BOM, no mechanical change.
3. Pair trim: 12 mN·m per servo, software only.
4. Slicer shell/infill: up to -34 mN·m, free, with stiffness to test.
5. Pocketing gripper parts: 15 to 19 mN·m, CAD time.
6. Board relocation, counterweight, parallelogram, wrist rod: not recommended (3 % gain, FFC risk, +BOM, large redesign).

**Recommended package:** items 1, 2, 3 plus 20 % infill with 2 walls on the gripper and wrist parts if tests allow. Parameters: A (-24.8, 36.0) yaw frame; B (84.0, 35.0) upper frame; spring as above; boards stay on the gripper.

## 7. Not verified
- HD1910M output-shaft radial load rating (spring raises it to about 5.7 N per shaft).
- Real spring k, F0 and hook fatigue life; coil bind margin 2.3 mm.
- FFC connector pin count for Vision AI V2 and its flex life.
- Slicer actual masses versus the sim assumptions.
- Post and fin strength under 11.5 N; cable/spring interference; power-off rise; stop at q2 = -15.

## 8. Open questions
- Is the PSU adjustable to 7.4 V without exceeding the servo spec?
- Can the owner accept hooks with a 3 mm pin and a printed post (steel pin) or does it want a metal bracket?
- Does the owner want e-stop behaviour handled (spring lifts the arm)?
