# Robot arm from Feetech HD1910M serial servos (v3)

> **v3 status.** The shoulder counterbalance spring is gone and the shoulder has a printed 2:1 reduction (`v3_reports/shoulder.md`). The build guide, BOM, CAD, simulation, servo model, `control/pairing.py` and the practice lessons are all on v3; the results are in `v3_reports/sim.md` (rerun everything with `python sim/run_all_checks.py`) and the guide is in `v3_reports/guide.md` (regenerate it with `bash build-guide/regenerate.sh`). **The sections below that give torque, current, power-off, tipping and park numbers are the v2 numbers with the spring** and are kept as the record, marked "v2"; `sim/v2_reference/` and `v3_reports/sim.md` have the same checks side by side. The servo test stand (`cad/test_stand.py`, `practice/SERVO_TEST_STAND.md`) is new in v3 and is step 1 of the build guide.

A 5-axis arm with a two-finger pinch gripper and 8 servos on one bus. The shoulder and elbow each use two servos, mounted back to back. The base is a thin printed plate (about 510 g) that is stuck to the desk with foam tape pads, with no feet. The v3 shoulder has no spring: each servo drives its own printed 16T pinion that meshes with a 32T sector on its own upper-arm plate (2:1), see `v3_reports/shoulder.md`. A MaixSense A010 hangs on a mast above the work area to measure object heights. The Grove Vision AI V2, with the XIAO ESP32 and OV5647-62, rides on top of the gripper.

Everything here is parametric Python (CadQuery + MuJoCo). Change `cad/params.py`, then rebuild (see "Rebuild" at the end). The step-by-step build guide is `build-guide/index.html` (see "Build guide").

## What to print first

Print `out/stl/fit_coupon.stl` before anything else. The servo dimensions come from the supplier sheet and the XGO-Duck model, since there is no official drawing. The coupon tests:
- **A:** the cradle wall, horn hole and case screws
- **B:** the horn plate with its 12 mm screw circle
- **C:** the 608 bearing seat
- **D:** the 8 mm pin
- **E:** two M3 nut slots, one entered from the side and one from the top. A nut should slide in by hand and stop over the screw hole.
- **F:** the double-D shaft in its socket
- **G:** a single-servo slot. The case should slide in by hand.

If anything is tight, change the matching value in `params.py` and rebuild. Do this before the base. The base is a 510 g print, which is a much shorter job than the old 1.8 kg block, but the nut slots and the 608 bores in it matter.

## Layout

| Joint | Servos | Range (deg) | Notes |
|---|---|---|---|
| Yaw | 1 (id 11) | ±115 | Stands on two 608 bearings with an M3×30 shaft bolt, so the servo carries no side load. The limit keeps the forearm clear of the mast. |
| Shoulder | 2 (21, 22) | −15…100 | Pair at y ±15, horns outward, each servo with its own pinion and plate sector; 2:1 printed reduction (v3, `v3_reports/shoulder.md`). |
| Elbow | 2 (31, 32) | −128…20 | Pair. The plates collide at −132. The IK only uses elbow-up. |
| Wrist pitch | 1 (41) | −90…105 | |
| Wrist roll | 1 (51) | ±95 | Kept off the encoder seam. The gripper is symmetric under a half turn, so ±90 covers every grip angle. |
| Gripper | 1 (61) | 0…32 | 0 = fingertips touching. The pads are square to each other at a 30 mm gap (13.7°), and about 50 mm apart at the roots when fully open. |

- **Gripper:** two fingers on meshing 16-tooth gears (module 1.5), so they close together. The servo drives the left finger through its horn. The right finger turns on a pin printed into it, in a blind bore in the cover (no axle screw, no nut, no bushing). A cover over the fingers carries the camera stack.
- **Lengths:** shoulder axis 86.5 mm above the underside of the base plate, so 87.5 mm above the desk with the 1 mm tape. Upper arm 110, forearm 100. Wrist axis to the tool centre point 125 mm (13 mm in from the fingertips), about 138 mm to the tips. Table reach is 80–320 mm.
- **Base:** one flat print, no supports, 100 % infill: a 5 mm nose plate (a disc segment of radius 68 mm around the yaw axis), a 12 mm rear bar (x −125…−62, y ±100), a 70 × 68 mm core 46 mm tall around the yaw servo pocket, and the mast column (12 mm walls) at the back right. It has no feet. Under it go 6 foam tape pads (98 cm² in all); or screw it down through its 6 holes, or clamp the rear bar and the nose rim. The plate never limits a table pick: the closest pick is 80 mm out at every yaw (78 mm is the nearest the plate itself would allow).
- **Mast:** 20×20 aluminium tube in the back-right corner of the base. The boom is 250 mm, with the A010 lens at x = 120 mm, about 425 mm above the base.
- **Shoulder spring (v2, REMOVED in v3; this bullet is v2 history, v3 has a 2:1 spur gear instead):** an extension spring between a post on the turntable (pin A) and a fin on the elbow cradle with three pin holes (B0, B1, B2). B1 is the default and fits a spring close to the spec in BOM.md. Steel M3×12 pins go into captive nuts. Full study, spec and trimming steps: `v2_reports/spring.md`. Numbers live in `SPRING` in `cad/params.py`; `sim/build_model.py` writes `control/spring.json` from them, and `control/pairing.py` subtracts the spring's lift from the shoulder feed-forward.

## Weights (online part weights, printed parts at 30–50 % PLA)

Printed parts are modelled with 3 walls (1.2 mm) and 4 top/bottom layers (0.8 mm) solid, and the rest at the infill. The yaw shaft, the yaw coupler hub and cross disc, the shoulder pinions and Oldham parts, the base and the tower are printed solid.

| | 30 % infill | 50 % infill |
|---|---|---|
| Printed parts, total (without the fit coupon) | 859 g | 903 g |
| Printed parts with the fit coupon | 879 g | 925 g |
| Of which the base plate (100 %) | 507 g | 507 g |
| Moving arm (yaw stage up), incl. 7 servos, camera stack, screws, leads, cable | 479 g | 508 g |
| Base side (base, tower, mast, boom, A010, yaw servo, bearings) | 886 g | 901 g |
| Whole thing | 1365 g | 1409 g |

The whole print is about 925 g at 50 % infill with the fit coupon (903 g without it; the v3 limit was 950 g), so one 1 kg spool is enough but not by much. (v1: a 1767 g block, 2027 g of printed parts and 2536 g in all; v2 810 g.) The v3 shoulder gear train, the Oldham couplings, the reinforced turntable and the yaw coupler add 115 g over v2, of which the yaw coupler's three parts about 4 g.

Bought-part weights, with their sources, are in `cad/mass.py` (`BOUGHT`):

| Part | Weight | Source |
|---|---|---|
| Servo | 21 g | Supplier sheet |
| Vision AI V2 | 11 g | Botland |
| XIAO ESP32S3 | 4 g | |
| OV5647 | 3 g | |
| A010 | 10 g | |
| 608 bearing | 12 g | NSK / SKF |
| 20×20×1.5 tube | 0.30 g/mm | |

Per-part masses are in `out/parts_info.json` and per-link masses in `sim/link_masses.json`.

## Results (v2 numbers, with the spring; MuJoCo, servo model from bench fits: KP 8 N·m/rad, KT 0.624, R 4.91 Ω)

All numbers below were rerun on this tree (`sim/results_*.json`). The model has the spring in it, at the default hole B1.

### Holding torque
The supplier rating is 0.294 N·m per servo at 6 V and 0.363 at 7.4 V. A pick here is a grasp at the steepest tool angle that fits, with the tool centre 25 mm above the table (`sim/results_torque.json`).

**Arm straight out and level (tool centre 335 mm), torque per servo in N·m:**

| Payload | Shoulder, no spring | Shoulder, with spring | Elbow | Wrist |
|---|---|---|---|---|
| 0 g | 0.273 | 0.062 | 0.126 | 0.076 |
| 50 g | 0.356 | 0.144 | 0.181 | 0.137 |
| 100 g | 0.438 | 0.226 | 0.236 | 0.198 |

The "no spring" column is the study run in `v2_reports/spring.md` (`sim/results_spring.json`), not a rerun of `check_torque` with the spring off.

| Heaviest payload, straight out and level | 6 V | 7.4 V |
|---|---|---|
| Without the spring | 13 g | 55 g |
| With the spring | 141 g | 183 g |

- **With the spring, 50 g can be held at the full 320 mm reach** on the table, at 6 V and 7.4 V, pair matched or trimmed to 2 counts. Without it, 6 V gave only 19 g at 320 mm. Heaviest payload at a table pick with the spring, 6 V / 7.4 V: 485 / 625 g at 100 mm, 261 / 332 g at 200 mm, 153 / 197 g at 320 mm. Near picks are limited by the elbow and barely change.
- **Worst case over the whole range with 50 g:** shoulder 0.191 N·m (at shoulder −15, elbow −128, wrist −30: the spring over-lifts a folded arm, not gravity), elbow 0.181, wrist 0.137. All are under the 6 V rating of 0.294, which the shoulder used to exceed (121 % straight out).
- The 30 % infill model gives the same picture.
- **Pair mismatch:** 2 counts loads one servo of the pair with 0.012 N·m extra. The pairing code refuses more than 8 counts at start-up and trims within ±2.
- The spring pulls on the shoulder shafts: about 6 N radial per shaft (12 N in all) against 1.5–2 N before. This is not checked against the HD1910M output shaft rating.
- Run the servos at 7.2–7.4 V as before, but the shoulder is no longer the limit at 6 V.

### Motion
Pick-and-place with 50 g at 6 V (the largest error is the wrist pitch), servo P-D model limited by voltage and back-EMF, 100 Hz bus updates, gravity feed-forward on and knowing about the spring (`sim/results_motion.json`).

| Move time | Max tracking error | Peak bus current | Mean bus current | Peak yaw torque |
|---|---|---|---|---|
| 1.2 s per move | 2.8° | 0.60 A | 0.39 A | 0.11 N·m |
| 0.8 s per move | 4.2° | 0.81 A | 0.40 A | 0.18 N·m |
| 0.5 s per move | 6.6° | 1.45 A | 0.44 A | 0.45 N·m |

(Without the spring the 0.8 s move had a peak of 1.00 A and a mean of 0.59 A; energy per move is 31–32 % lower with it.)

- **Gravity feed-forward is needed.** The servos are P-only. With it, the lowest part of the arm stays 8.6–9.2 mm above the table through the pick, and the tool centre sits on target (0.0 mm). Without it the tool centre sags 3.7, 6.3 and 10.3 mm at the three test poses.
- **Feed-forward depends on the model being right.** A 50 g mismatch costs 4.7 mm at 300 mm reach, so the controller must know when it is holding something.

### Staying on the desk
The base is taped (or screwed, or clamped) down. `sim/check_tipping.py` gives the loads on the base; `base_analysis/holddown.py` turns them into tape stress and clamp forces (`base_analysis/holddown.json`, report `v2_reports/base.md`).

**Tipping is not the problem; sliding and twisting are.** With the arm at 50 %:
- **Holding still** with 50 g, the base stays down at the full 320 mm reach in every direction. The smallest centre-of-pressure margin is 10.7 mm (yaw −65, straight and level; 21 mm with nothing in the gripper). The payload that would tip it at 300 mm reach in the worst direction is 169 g, and 306 g at 240 mm.
- **Moving:** the margin is 19–27 mm in pick-and-place, 12 mm in the ±90° swing at 240 mm in 1.0 s and 7 mm at 300 mm in 1.0 s. Only the ±90° swing at 300 mm in 0.8 s lifts the front edge (−6.7 mm).
- **Tape:** 6 pads, 98 cm² (two 40×39 mm at the rear corners, one 46×68 mm under the core, two 38×36 mm at the nose, one 43×20 mm under the mast column). With the assumed tape (5 N/cm² pull-off, 10 N/cm² shear, 3× safety wanted) the worst tape stress is 0.49 N/cm² in tension and 0.69 N/cm² in shear: 10× and 15× margin. Five 25×25 mm pads (31 cm²) would still give 5×. The tape values are assumptions, not a datasheet.
- **Clamps or screws:** twist is the driver: about 40–50 N per clamp (two rear clamps), 37 N with four, or six wood screws in the base holes.

**Free-standing (no tape, nothing holding it), base 904 g:**

| Contact | Pick-and-place 0.5 s per move | ±90° swing at 300 mm in 0.8 s | Shortest ±90° swing that stays put |
|---|---|---|---|
| Rubber or silicone mat (0.6) | Stays put | Slides 32 mm, twists 14° | 1.0 s at 300 mm, 0.9 s at 240 mm |
| Bare PLA on the desk (0.3) | Slides 0.6 mm, twists 0.9° | Slides 105 mm, twists 60°, lifts | 1.2 s at 300 mm, 1.0 s at 240 mm |

**Breakaway** (what it takes to twist or push the base on the desk):

| Contact | Twist | Push |
|---|---|---|
| Bare PLA | 0.30 N·m | 4.8 N |
| Mat | 0.57 N·m | 6.4 N |

For comparison, the yaw servo stalls at 0.74 N·m (bench-fit motor model), 1.18 N·m (supplier, 6 V) or 1.47 N·m (7.4 V), and the dynamic yaw reaction in a fast move is up to 0.72 N·m. So a free-standing base creeps on fast yaw moves, whatever it stands on.

**Recommendation:**
- Stick the 6 foam tape pads on (guide step 5) and press the base to the desk (guide step 43), or screw it down.
- Free-standing is for slow work only: swings of 1.2 s or longer on bare PLA, 1.0 s on a mat.
- With tape the shoulder axis is 87.5 mm above the desk. With screws and no tape, set `TAPE_T = 0` in `params.py` and rebuild (86.5 mm).

### Structure
FEA of the printed parts (`fea/REPORT.md`, `v2_reports/base.md`, `v2_reports/spring.md`):
- **Base:** with the worst load (4.8 N horizontal, 1.6 N·m about y, 5.3 N down) and the yaw stall of 1.47 N·m, the highest stress is 2.8 MPa in `tower_upper` at the flange root, 3.5× below the 10 MPa sustained limit used. The tool centre moves 0.11 mm at 320 mm reach from base rotation, and 0.03 mm more from the tape. The 5 N side bump at the boom tip moves it 0.1 mm.
- **Arm links:** the plastics are lightly stressed: the smoothed utilisation is at most 0.26 almost everywhere, and 81–100 % of every part's volume is under 10 % utilisation.
- **Weakest points (raw peaks at screw patches, not resolved by the model):** wrist bracket at the roll-servo screws under a 10 N side push (smoothed factor 1.5), gripper frame back plate at the horn screws, left finger gear tooth at stall. v3 adds the shoulder pinion (hold SF 1.1), the Oldham disc (hold 1.2) and the turntable beam (hold 1.2), and the yaw shaft at stall (1.56 against 1.5): see `fea/REPORT.md`. These need a real test.
- **Swing (v2 numbers; v3 below):** the arm swings at 3.2 Hz (side, yaw-dominated) and 3.7 Hz (up and down, shoulder and elbow), stretched out with 50 g. With the v3 2:1 shoulder the up-and-down mode rises from 3.7 to 5.0 Hz (50 g, straight; 6.35 Hz with no payload) and the side mode stays at 3.25 Hz (`fea/modal_v3.py`, `fea/REPORT.md`); the yaw mode is unchanged. Almost all of it is the servo position loop, not the plastic. At the tool centre, 1 N gives 12 mm of servo compliance in z and 14 mm in y, against 0.9 mm and 0.6 mm from all the plastic together. Doubling the servo stiffness raises the first modes by 37 %; doubling the plastic stiffness by 4 %.
- **Decision: the links are not lightened.** The prototypes (slots in the plates, pockets in the cradles, windows in the roll link, a flange on the wrist bracket, gussets on the turntable) save only 5.6 g in all (0.2 % of the arm, 1 % of the shoulder torque) because the print is mostly walls, and cost 10–55 % more flexibility in the push direction. Not worth it. The link shapes are unchanged from v1.

### Grasping a solid cube (`sim/grasp_cube.py`, `sim/results_grasp.json`)
A full MuJoCo contact run: the fingers have collision pads and the cube is a free body. The arm picks a 30 mm, 33.5 g cube at (130, 75) mm and places it at (125, −85), a 160 mm carry.
- The jaw closes to 13.64° and stops on the cube, with 3.9 N on each pad (4.3 N peak).
- The cube lifts 64.4 mm, slips 0.36 mm in the fingers and tilts 11.7° while carried.
- It lands within 0.4 mm of the target, upright. The lowest arm part stays 6.4 mm above the table, and the bus peaks at 0.82 A.
- It still holds with pad friction as low as 0.08 and drops at 0.04 (the model uses 0.35).

The frames of this run drive the "Watch it work" player on the build guide page (`build-guide/grasp_anim.json`).

### Power off (`sim/check_poweroff.py`, `sim/results_poweroff.json`)
All servos limp, 6 s, joint friction from the bench fit.
- **Park pose (v2 result)** (shoulder 100, elbow −10, wrist 0): the arm stays, with or without the spring, and with 50 g in the gripper. It is not a true balance: gravity pushes it back 0.04 N·m and friction (or the post stop at 104°) holds it.
- **Any lower pose, home included:** the arm drops and the tip touches the desk after 0.06 to 0.3 s, with or without the spring. With the spring it then folds up to shoulder 50–55° with the elbow against its stop, instead of lying flat. So use `pairing.py PORT park` before switching off. First tests on the real arm: keep a hand under the upper arm.

### Spring clearance (v2, the spring is gone in v3; `sim/check_spring_clearance.py`)
For each fin hole, over every shoulder angle: body to the nearest part 1.3 mm (B0), 2.3 mm (B1, default), 2.2 mm (B2); hook to slot wall 0.3 / 0.9 / 0.4 mm; to the cable envelope 6.3 / 3.9 / 1.0 mm; spring to the mast 35.7 mm. The gaps are small: a real spring with an outside diameter above 15.3 mm will not fit. First thing to do on the real arm is to sweep the shoulder by hand with the spring fitted.

### Cameras (`sim/results_cameras.json`, ray-cast)

**A010 on the mast**
- Covers 96 % of the reachable table, at 6 mm per pixel.
- 92.8 % stays visible with the arm parked folded to one side, 82.3 % at the home pose.
- Set `AT+UNIT=2` at boot. Sipeed's AT command page says 0 = auto, and 1–10 = that many mm per step. The output is 8-bit, so 1 mm only reaches 255 mm and won't see the table; 2 mm reaches 510 mm.
- **Method:** with the arm parked, take a bare-table reference map (16 frames). Then height = reference − reading, averaged over 8 frames.
- In the sim, a 20 mm cube, a 40 mm block, a 60 mm box and a 10 mm flat part all came out within ±1.1 mm in height and 3.6 mm in xy (8 frames).
- This works whether the A010 reports depth along the axis or distance along each ray. The simple "lens height − reading" is wrong by up to 31 mm if it reports ray distance. You can tell which one it reports from the bare-table map: if the corners read about 145 mm deeper than the centre, it reports ray distance.
- With the arm over an object, the object merges with the arm in the map, so measure with the arm parked.

**Wrist camera**
- Sits on the gripper cover, tilted 12° down from the tool axis, looking between the open fingers.
- On the descent onto a 20 mm cube with the fingers open, the gripper covers 0 % of the frame and the cube stays 100 % visible down to 10 mm above it.
- Use it to identify the object and correct its xy and yaw. Use the A010 height for the last few centimetres.
- The field of view is assumed to be 62° diagonal (`fovy = 39` in `sim/build_model.py`). Measure yours and update that value.

**Recommendation:** use both cameras. The A010 finds objects and their heights and confirms the pick afterwards. The wrist camera does the final alignment.

**Registering the A010 to the arm:**
1. Hold the closed gripper at 6 or more known points, at two heights.
2. Find them in the depth map.
3. Fit a rigid transform.

Redo it whenever the mast is knocked.

## Pairing procedure (`control/pairing.py`, tests in `control/test_pairing.py`)

1. Set the IDs (11, 21, 22, 31, 32, 41, 51, 61) one servo at a time, or change them in `arm_config.json`.
2. Run `python pairing.py PORT scan`. Every servo should answer with its position, voltage, gains and protection settings. Add `--echo` if your adapter echoes what it sends.
3. Run `python pairing.py PORT watch` and move each joint by hand. Check that every servo's reading moves the way the joint's direction note says. Feetech doesn't state the HD1910M's direction, so do this before the first `home`.
4. Zero each joint with torque off: `python pairing.py PORT zero --joint elbow`.
   - Set the zero pose by eye against a square or a straight edge (build guide step 46), not by hand-holding the arm.
   - The shoulder is zeroed upright (90°), so the arm's weight isn't on the joint.
   - Each servo is told what that pose reads in its own direction. Both are read back and must be within 1 count before anything is saved. A servo that doesn't acknowledge stops the save.
5. Run `check --joint shoulder` and `check --joint elbow` at the zero pose, then again with the joint moved by hand. Each should read 0 or ±1 both times. A direction error only shows away from zero. The single-servo joints have no pair to compare: `watch` should show their zero angle at the zero pose.
6. Run `home`. This reads every position, sets goal = present, turns torque on (both servos of a pair in one packet), then ramps to the home pose at 50 Hz with gravity feed-forward. It refuses a pair whose two servos disagree by more than 8 counts or have different gains.
7. When you stop for the day, run `python pairing.py PORT park`. It ramps to the park pose (shoulder 100, elbow -10, wrist 0, gripper 25) with gravity feed-forward (no spring in v3) and then switches every servo off. Do not cut the power with the arm lowered: it drops onto the desk (sim: about 0.1 to 0.25 s to touch) and folds.
8. Optional: `trim --joint shoulder` (torque must be on). This nudges B's offset, within ±2 counts, until both servos report similar load. **Check the load sign on the bench first:** pushing the arm down should raise both loads with the same sign. The load format is unverified on this servo.

If any servo reports overload, overheat or a voltage fault, its whole joint's torque goes off and the code raises an error. Both goals of a pair always go out in the same SYNC WRITE. Speed is clamped to 0…32767 because the servo uses sign-magnitude. The servo's own time field is never used.

## Wiring and power

**Servo plug pinout:** pin 1 signal, pin 2 VCC, pin 3 GND, and all three wires are black. Make any adapter lead by pin function and check it with a meter before plugging in.

**Power chain:**
1. 12 V 5 A adapter
2. 5 A slow-blow fuse
3. E-stop switch
4. Buck converter set to 7.2 V (8 A peak or more)
5. 2200 µF capacitor
6. Hub at the base

**Feeds:**
- **Hub output 1:** the yaw servo.
- **Hub output 2:** the bus, plus a 20 AWG silicone pair to a hub on the turntable (shoulders).
- **Elbow onward:** a 22 AWG pair to a hub at the elbow, then wrist → roll → gripper.

Stall is about 2 A per servo, so don't send all the current down the stock daisy chain.

**Camera:**
- Power: tap the gripper lead, then a 1 A polyfuse, a 5 V buck, a Schottky diode, and the XIAO's 5 V pin.
- Data: send it over the XIAO's Wi-Fi, so only two thin power wires run down the arm.
- Capture images only while the arm is stopped (rolling shutter).

**A010:** connects to the PC by USB-C.

**Controller:** a PC with a USB bus-servo adapter (signal and GND to the bus). If you want a hardware torque-off watchdog, use an RP2040 with a 74LVC1G125/126 pair instead.

**Yaw cables:** leave a slack loop through the zip-tie slot on `tower_upper`, and use 200–300 mm leads at the yaw. The 150 mm stock leads have no margin over ±115°.

## Print settings

- PLA, 0.2 mm layers, 3 walls, 4 top/bottom layers, 30–50 % infill (50 % for the arm links if you can). The yaw shaft is solid or 6 walls.
- **Base:** flat on its bottom face, 100 % infill, no supports. About 510 g of filament. It is 165 × 200 mm, so it fits a 220 × 220 bed.
- **No part needs supports** (`cad/check_print.py` slices every part every 0.2 mm: 0 problem regions except the yaw shaft's bridge below). Print orientation for each part is in `out/parts_info.json` (`print`). The ones that matter:
  - Fingers: flat, gear side down, pad standing up (`finger_R`: pivot pin up).
  - `gripper_frame`: on its back plate. `gripper_cover`: cover plate down, tray walls up.
  - `mast_corner` and `a010_holder`: on their chamfered edge (the 10 mm flat on the top / −y edge), so the boom tunnel stands as a diamond and the socket leans at 45°.
  - `wrist_bracket`: standing on the bottom edges of its plates and cross plate.
  - **`yaw_shaft` has a 20 mm bridge.** It stands on its wide end (flange down, teeth up the sides), so the flange's ceiling over the tooth pockets (r 13.8, 20 mm across) is an unsupported span about 3.3 mm above the bed; `check_print.py` reports it as its one problem region (448 mm2). No support is needed: print this part slowly (30 mm/s or less for the bridge), fan on full, 6 walls or solid, and check that the flange ceiling is flat and not sagging more than a layer before you use it. A sagging ceiling only costs a little tooth contact length at the flange's rim, not the tooth strength.
  - **`timing_rest` (two, an assembly aid, not part of the arm):** on its side (the 34 x 52 mm profile flat on the bed, 10 mm high), no supports, 0.2 mm layers, 3 walls, 30 % infill, about 3.3 g each. Print two identical copies. They hold the upper arm at the timing pose while the cheeks go on and come off again at "Raise the arm" (guide steps 20 to 27). They are not in the arm's mass or filament totals.
- The nut slots are bridged 5.8 mm slots and the countersinks are 45° cones, so they print cleanly. Clean each nut slot before use.

## Assembly order

Follow the 48 steps of the build guide (`build-guide/index.html`; step 0 is an overview). It only goes together in that order. The points that are easy to get wrong:
0. **Servo test stand first (step 1).** Print the stand, check each servo on the bench with `practice/SERVO_TEST_STAND.md` before it goes into the arm.
1. **Fit coupon first.** Then slide the two rear tower nuts into the base from inside the yaw servo pocket (they must go in before the yaw servo) and the two front ones in from the front face of the core. A 2.5 mm hex key or a spare M3 screw pushes them the last bit down the 26 mm slots.
2. **Yaw servo:** drop it into the pocket, then rest the base on two stacks of books about 70 mm high, one under the rear bar and one under the nose, and drive the 4 M2×6 countersunk screws up through the floor into the case. Push the servo to the front of its pocket first: that is where its holes line up, and the 8 mm spare for the plug is at the back. There is no turning the base over any more.
3. **Tape pads:** stick them to the underside while the base is still on its stands (step 5); leave the outer liner on. The core pad covers the servo screw holes, so the servo screws come first. The base only sticks to the desk in step 43, once the arm is finished.
4. **Tower and shaft (steps 6 to 11):** yaw hub on the horn, the loose cross disc into the hub, shaft nut and shaft (its tooth pairs go over the disc's free arms; if it stops 3 mm high it is a quarter turn out, turn it 90 degrees), bearings into `tower_upper`, the tower over the shaft with 4 steel M3×12 screws into the nuts from step 2, then the washer, the turntable and the M3×30 bolt (snug: the turntable must still turn freely).  Four M3 nuts go into the turntable's rear beam (step 12) for the cheek foot screws.
5. **Shoulder (steps 13 to 21):** servos into the turntable, an Oldham hub on each horn and a disc on each hub, nuts into the upper-arm spacer and the elbow cradle, elbow servos into the cradle, 608 bearings into the plates, both plates on, the two printed timing rests onto the turntable's front edge, then the whole upper arm onto the turntable: its spacer corner drops into the rests' V-notches and the arm stands at the timing pose by itself. All of this is built with the arm at its timing pose, 42.5 degrees up, where the pinions sit at their zero. The plates take 7075 aluminium M3×12 socket head screws; snug them gently, as aluminium threads strip under a long key.
6. **Pinions and cheeks (steps 22 to 27):** on the bench, two 608 bearings and the pinion into each cheek, a nut and the steel M3×30 screw along the pinion axis. Each cheek then slides in from the side with the groove on the pinion facing the groove on the gear sector: that is the gear timing. Then the cheek foot screws, and "Raise the arm" turns the gears from the timing pose to home; then the timing rests slide off forward and are put away. If a tooth is a tooth off, the arm sits 22.5 degrees out; lift the cheek and redo it.
7. **Wrist:** the wrist servo goes into its cradle bare; its horns are pressed on afterwards. Screw the roll servo to `wrist_bracket` before the bracket goes on the arm.
8. **Gripper:** first a nut into each of the frame's two cover posts from the front (the right-hand one can't come out again once the fingers are on), then the frame onto the roll horn, the gripper servo into the frame, then the fingers with the gears meshed and the tips touching on the centre line. Looking out along the arm from behind, `finger_L` is on the right (on the servo horn) and `finger_R` on the left (on its printed pin): the file names count left and right facing the gripper.
9. **Camera:** screw the OV5647 to the cover on the bench with 4 M2×6 countersunk screws (heads on the board side, cutting their own thread into the mount), off the arm. Then the cover goes on with its 2 M3×12 screws down through the cover bosses into the post nuts, and then the XIAO and Vision AI V2 go into the tray. Two zip ties hold the boards.
10. **Mast:** slide the nuts into `mast_corner` (4) and `a010_holder` (2) on the bench, from their −y side face. Drop the 2 clamp nuts into the slots in the base's mast column, push the mast tube into its socket and clamp it with 2 steel M3×12 screws from the column's back face. Then the corner on top, the boom, and the holder on the boom at x = 120 mm, held with M3×12 screws. The screws press on the tube, so snug is enough.
11. **Tape the base to the desk (step 43)**, wire it, check directions, then **zero the joints** against a square or a straight edge (step 46) and run the pairing procedure above.

## Build guide (`build-guide/`)

An interactive 3D page that places every part, screw and nut one step at a time, animated, with the camera flying to each step. You can orbit and zoom, show the parts still to come as ghosts, click a part in the list to highlight it, and jump to any step. The last panel, "Watch it work", plays the cube grab from the MuJoCo run with the grip force and cube height.

- `holes.py`: finds every screw hole and nut slot in the CAD and writes `holes.json`.
- `make_assets.py`: writes `guide.json` (the steps, where each part goes and how it moves in) and `parts.bin` / `parts.json` (the meshes). It builds the tape pads itself, and drives each pinion from the shoulder angle (2:1) in the animation.
- `verify_guide.py`: the checker. It checks that:
  - every CAD hole gets exactly one fastener, and the totals match the Mechanical table in `BOM.md` (read from the file): 72 M2×6 countersunk, 16 steel and 18 aluminium M3×12, 36 M3 nuts, the three M3×30 screws (yaw shaft bolt and one per pinion), 8 bearings and 6 tape pads;
  - each step's parts list names every item exactly once over the whole build;
  - no part passes through another on its way in or at rest, and a screw only sits in its own part, a thread it cuts, or a press fit. A screw that presses on a tube must have at least 0.5 mm of stroke left when its tip touches it;
  - a screwdriver can reach every screw (at least 20 mm of straight room; all have 25 mm or more);
  - joint moves and the lifting of the base stay clear of the table;
  - each step's camera is outside the parts and actually shows that step's new parts.
  It draws `storyboard/step_NN.png` (start, middle and end of each step) and writes `verify_report.txt`. `--no-pictures` skips the storyboard (about 6 minutes without pictures, 7 with them on this machine).
  `cad/render.py` needs embree (the `embreex` package); trimesh's fallback with `rtree` alone runs out of memory on these scenes. Run it with nothing else heavy going.
- `check_page.py` / `check_page.js`: run the page's own maths in Node and compare every part position with the checker's (about 3200 samples, worst difference 0.00006 mm).
- `index.html`, `guide.json`, `parts.json` (the meshes; `parts.bin` is the same data for the checker), `grasp_anim.json`: the page. To open it locally, run `python -m http.server` in `build-guide/` and go to `http://localhost:8000`. Without WebGL it falls back to every step as text.

The geared shoulder is built at its timing pose; the cheek-and-pinion units slide in sideways while the upper arm stands on the two printed timing rests (`cad/timing_rest.py`, a build aid that is not part of the arm and slides off again in "Raise the arm"), which the checker confirms is clear. Assembly problems it finds are listed in `v3_reports/guide.md`.

## Defaults I picked

- **Servos:** 8, with pairs on the shoulder and elbow, not the wrist. The wrist pitch peaks at about 0.14 N·m with 50 g, about half of rated.
- **Yaw:** carried on bearings, so its servo only turns the arm and carries no side load.
- **Base:** a flat plate with tape pads. Tape, screws and clamps all work; tape is the default because it needs nothing else to buy.
- **Shoulder spring (v2, REMOVED in v3; this bullet is v2 history, v3 has a 2:1 spur gear instead):** pin A at the post on the turntable, pin B in fin hole B1. B0 and B2 are for a spring that turns out stiffer or softer than the spec.
- **Park pose:** shoulder 100, elbow −10, wrist 0, gripper 25. In v3 the gears do not back-drive easily and the pair holds the pose by torque; see `v3_reports/sim.md` for what happens with the torque off.
- **Gripper:** geared fingers, pads square at a 30 mm grip, opening to about 50 mm.
- **Overhead camera:** the A010 on a 20×20 tube mast. Wood or 2020 extrusion work the same.
- **Camera position and IDs:** A010 at x = 120, lens about 425 mm above the base. Servo IDs 11–61 by joint. Supply 7.2 V.
- **Fasteners:** one M2 kind (M2×6 countersunk) into the servo cases, horns and camera board, and one M3 length (M3×12 socket head) into captive M3 nuts, except the three M3×30 (yaw bolt, and one in each pinion). 18 of the M3×12 are 7075 aluminium (moving arm and cover), 16 are steel (tower, mast clamp, cheek feet, mast corner, A010 holder). No heat-set inserts or grub screws, so no soldering iron. The only other screws are the M2.5 horn centre screws that come with the servos.

## What v2 changed

**Base (`v2_reports/base.md`):**
- The 1767 g solid block on four rubber feet became a flat 510 g plate (nose plate 5 mm, rear bar 12 mm, core, mast column). Printed 100 % solid, no supports, taped down with 6 pads, or screwed or clamped.
- Printed parts total went from 2027 g to 790 g (810 g with the coupon), the whole arm from 2536 g to 1304 g.
- The shoulder axis is 87.5 mm above the desk (was 90.5 mm on 4 mm feet).
- The tower and the mast clamp take M3×12 (were M3×16). The tower nuts are in the core, 6 mm under its top face.
- The closest table pick is 80 mm at every yaw (was 80–150 mm, limited by the block).
- The yaw servo screws are driven from below with the base on two stacks of books. There is no turning the base over and no feet to stick on.

**Fasteners (`v2_reports/fasteners.md`):**
- Reduced to one M2 kind (M2×6 countersunk, 76) and one M3 length (M3×12, 32; plus the M3×30 yaw bolt). Gone: M2×5 pan and countersunk, M3×8, M3×16, M3 nyloc.
- `finger_bushing` merged into `finger_R` as a printed pin in a blind bore in the cover: no axle screw, no nyloc.
- Cover screws, mast corner and A010 holder use M3×12 into captive nuts.

**Servo load (`v2_reports/servo.md`, `v2_reports/spring.md`):**
- A shoulder extension spring (post on the turntable, fin with three holes on the elbow cradle, steel M3×12 pins) cut the worst shoulder torque with 50 g from 0.356 to 0.144 N·m straight out, and the payload at full reach from 19 g to 153 g at 6 V. Energy per move fell by about 31 %.
- The park pose and `park_and_off()` (`pairing.py PORT park`) are new: from any lower pose the arm drops at power-off, from the park pose it stays.

**Guide agent (this pass):**
- OV5647 camera board: 4 × M2×6 countersunk (head on the board side, into the printed mount) replace the M2×5 pan screws, so there is only one M2 kind. Engagement checked in `cad/check_screws.py`: 3.9 mm of thread into the mount, 2.1 mm of plastic left behind it.
- `CLAMP_WALL` 11.5 → 11.0 mm, so the mast clamp screws and the A010 holder screws have 0.5 mm or more of stroke left when they touch the tube.
- The frame post screw hole is 0.4 mm deeper, so the tip of the cover screw has 0.55 mm free before the end of the hole.
- Foam tape pads rearranged to non-overlapping rectangles (98 cm², a smaller core pad): the guide checker found the old ones overlapped.
- The build guide has 36 steps rewritten for all of the above, the spring and the tape as new items, and the checker knows about both. The shoulder and elbow servos now go in a little in front of their place, because the spring post and fin are in the way from straight above.
- Lessons in `practice/` that quoted the old base, feet and numbers were updated.

**Earlier design reviews (still valid):**
- **Wrist roll:** the sign was backwards. It doubled the yaw instead of cancelling it. Fixed and checked in MuJoCo.
- **Pairing code:** skips adapter echoes, checks the calibrate acknowledgement and reads back before saving, handles the servo's error byte, sets goal = present before torque on, clamps speed, uses SYNC READ and checks gains.
- **Gripper:** range 0…32° with the pads square at a 30 mm gap; gear backlash 0.25 mm with chamfers; the cover starts just past the roll-horn screw heads.
- **Build guide checker:** it replaced the checks that excused any overlap involving a screw, tests every step's camera, and counts every part once.

## Not verified (check on the bench)

- **Servo dimensions and horn screw circle:** no official drawing, so print the coupon.
- **Servo behaviour:** the direction, the load register sign, the time field's meaning, and the stiffness. KP 8 N·m/rad is a fit in a 6–20 range; the reference runtime's stored default is KP 5. Hang a known weight to measure yours, and pass it to `gravity_ff(k_servo=…)`.
- **Stall torque:** the supplier says 1.18 N·m and the measured motor model 0.74 N·m. The sim uses the rated values as limits.
- **Foam tape:** the strength numbers are assumed (5 N/cm² pull-off, 10 N/cm² shear). Test a strip with a luggage scale, or use screws or clamps.
- **Friction:** 0.3 (bare PLA) and 0.6 (mat) are assumed. Push the base sideways with a luggage scale: it should take about 5 N on bare PLA.
- **Shoulder gears:** the printed 16T pinion and 32T sector, the Oldham coupling and the M3×30 core screw are checked by FEA and simulation but not test-printed; print one pair first (`v3_reports/shoulder.md`). Backlash and wear in PLA are open. The cheek-and-pinion slide-in is checked in the guide with rigid parts only; tooth engagement by hand is the real test.
- **Oldham couplers (v3):** the printed shoulder (pinion + disc + hub) and yaw (hub + cross + shaft flange) couplers are FEA-only; the sliding fit at 0.10 mm clearance, the 1 mm groove-floor fillet that comes within 0.04 mm of the hub tongue edge, and creep of loaded PLA teeth need the fit coupon and a loaded test. Lash at the tool: shoulder about 8 mm with the mesh, yaw about 12.4 mm (`fea/results/lash.json`); the pair trim (2 counts of about 40) does not remove the shoulder lash.
- **Pinion journal and yaw shaft:** hold SF 1.1 (pinion, smoothed) and stall SF 1.56 (yaw shaft, needs 1.5); the shaft flange ceiling is a bridge on the print (`check_print.py` reports it). Firmware torque limit of 0.7 N m per shoulder servo is not implemented yet (`control/test_pairing.py` warns).
- **Power-off:** the sim stops at the first touch of the desk; what happens next is not simulated. First tests: a hand under the upper arm.
- **Base print:** the nut slots, the 608 bores and the 70 mm stands are not test-printed. The 810 g total is an estimate; your slicer will say.
- **FEA:** linear, bonded, homogenised infill, no screw preload; layer strength across layers is 30–50 % lower, which the 3× margins on the base are meant to cover. Raw peaks at the screw patches are listed under "Structure".
- **Gripper:** gear backlash and pad friction (0.35 in the model; it still holds at 0.08). Add a strip of rubber or silicone to the pads if the cube slips.
- **A010:** its body dimensions are an estimate, and whether it reports planar or ray distance is unknown (the reference-map method works either way).
- **Camera boards:** the Vision AI V2 board size is from its listing; check it fits the tray before printing the cover. Also its actual field of view.
- **Sim scope:** table clearance is checked from the meshes. Cable stiffness and friction at the yaw aren't modelled. The tape's stiffness is analytic; the taped model `sim/arm_taped_base.xml` was not run as a transient.
- **Not run in this pass:** `practice/pc_arm/test_pc.py`, `test_teach.py`, `test_podium_pc.py` and the `vision_sim` scripts (they need OpenGL or the Windows rig). The Windows paths in the lesson programs were pointed at this tree in a throwaway copy to run `lesson04_weights`, `lesson07_tipping`, `lesson09_run_tests` and `mujoco_lesson/step1,2,3,6`.

## Files

- `BOM.md`: everything to buy and print, with quantities.
- `v2_reports/`: the reports behind v2 (`base.md`, `fasteners.md`, `servo.md`, `spring.md`, `guide.md`).
- `cad/`:
  - `params.py`: every dimension, joint limits, A010 position, shoulder gear and Oldham data (`SH_*`, `COUPLER`, `YAWO`, `SHAFT`), `TAPE_PADS`, `TAPE_T`
  - `parts.py`: the parts
  - `shoulder.py`, `shoulder_calc.py`: the v3 geared shoulder (pinions, cheeks, Oldham hubs and discs, upper-arm sector plates); `check_shoulder.py`, `check_oldham.py` (shoulder and yaw), `holes_v3.py` (hole list for `check_screws.py`)
  - `timing_rest.py`, `check_timing_rest.py`, `render_rest.py`: the two printed timing-rest clips that hold the upper arm at the timing pose while the cheeks go on (assembly aid; its parts info is `out/rest_parts_info.json`, not `parts_info.json`)
  - `test_stand.py`, `check_test_stand.py`: the servo test stand (guide: `practice/SERVO_TEST_STAND.md`)
  - `lib.py`: screw, nut slot and horn helpers
  - `mass.py`: weights and sources
  - `assembly.py`: joint frames and poses
  - `build.py`: writes STL/STEP and `parts_info.json`
  - `joint_ranges.py`: collision sweep and closest table picks
  - `check_screws.py`, `check_print.py`: screw engagement and printability checks (both must say 0 problems)
  - `make_renders.py`, `render.py`
- `out/stl`, `out/step`: printable parts and `assembly_home_pose.step`. `out/renders`: pictures, A010 height maps, wrist-camera views, the base cutaway.
- `sim/`:
  - `build_model.py`: writes `arm.xml`, `arm_free_base.xml`, `arm_taped_base.xml`, the `_i30` variants and `arm.urdf` (v3: with the pinion bodies and the shoulder gear constraint; `control/spring.json` is gone)
  - `servo.py`: servo model and IK
  - `check_torque.py`, `check_motion.py`, `check_tipping.py`, `check_cameras.py`, `grasp_cube.py`, `check_poweroff.py`, `run_all_checks.py` (rebuild and rerun all, one summary table) and their `results_*.json`
  - `study_*.py`: sensitivity, relief measures and camera-cable studies (the v2 spring studies were removed with the spring)
- `base_analysis/`: tape and clamp hold-down (`holddown.py`) and base FEA runs.
- `fea/`: the FEA toolkit and `REPORT.md`.
- `control/`: `pairing.py` (bus tool, pairing, park) and `test_pairing.py` (runs without hardware).
- `build-guide/`: the interactive build guide and its checker (see "Build guide").
- `practice/`: lessons that use the arm's real numbers.

## Rebuild

```
source venv/bin/activate        # cadquery, mujoco, trimesh, scipy, manifold3d, pyserial (for real hardware)
cd cad && python -c "import assembly as A; A.load_meshes(rebuild=True)" && python build.py && python joint_ranges.py
python /path/to/run_capslice.py make_renders.py   # the base cutaway needs a capped slice: see below
python check_screws.py && python check_print.py && python check_print.py base_block tower_upper
python timing_rest.py && python check_print.py timing_rest && python check_timing_rest.py   # the timing rest (assembly aid)
cd ../sim && python build_model.py && python check_torque.py && python check_motion.py && python check_tipping.py && python check_cameras.py && python grasp_cube.py && python check_poweroff.py   (or all of it, plus a summary table: python run_all_checks.py)
cd ../control && python test_pairing.py
cd ../build-guide && python holes.py && python make_assets.py && python verify_guide.py && python check_page.py
```

`make_renders.py` slices the base with `trimesh.intersections.slice_mesh_plane(..., cap=True)`, which needs `networkx`. If you do not have it, run the script through a small wrapper that does the capped slice with manifold3d instead. Run `check_screws.py`, `check_print.py`, `verify_guide.py` with pictures, `make_renders.py` and `check_cameras.py` one at a time, nothing else running: together they ran out of memory.

`check_page.py` needs Node and three.js 0.147 (`npm install --prefix /tmp/three three@0.147.0`, then `NODE_PATH=/tmp/three/node_modules`).
