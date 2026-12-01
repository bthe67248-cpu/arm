# Robot arm from Feetech HD1910M serial servos

A 5-axis arm with a two-finger pinch gripper and 8 servos on one bus. The shoulder and elbow each use two servos, mounted back to back. The whole base is one big printed block that stands on four rubber feet, with no screws into the table. A MaixSense A010 hangs on a mast above the work area to measure object heights. The Grove Vision AI V2, with the XIAO ESP32 and OV5647-62, rides on top of the gripper.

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

If anything is tight, change the matching value in `params.py` and rebuild. Do this before the block: it is a 1.5–2 day print.

## Layout

| Joint | Servos | Range (deg) | Notes |
|---|---|---|---|
| Yaw | 1 (id 11) | ±115 | Stands on two 608 bearings with an M3×30 shaft bolt, so the servo carries no side load. The limit keeps the forearm clear of the mast. |
| Shoulder | 2 (21, 22) | −15…100 | Pair, back to back |
| Elbow | 2 (31, 32) | −128…20 | Pair. The plates collide at −132. The IK only uses elbow-up. |
| Wrist pitch | 1 (41) | −90…105 | |
| Wrist roll | 1 (51) | ±95 | Kept off the encoder seam. The gripper is symmetric under a half turn, so ±90 covers every grip angle. |
| Gripper | 1 (61) | 0…32 | 0 = fingertips touching. The pads are square to each other at a 30 mm gap (13.7°), and about 50 mm apart at the roots when fully open. |

- **Gripper:** two fingers on meshing 16-tooth gears (module 1.5), so they close together. The servo drives the left finger through its horn. The right finger turns on a printed bushing around an M3×16 countersunk screw with a nyloc nut. A cover over the fingers carries the camera stack.
- **Lengths:** shoulder axis 86.5 mm above the block's bottom (90.5 mm above the table on the feet), upper arm 110, forearm 100. Wrist axis to the tool centre point 125 mm (13 mm in from the fingertips), about 138 mm to the tips. Table reach is 80–320 mm.
- **Base block:** 165 × 200 × 46 mm, printed solid. It holds the yaw servo in a pocket and the mast in a socket, mostly behind the yaw axis where the arm never goes. Its sides do cost close picks beside the base: the closest table pick is 80 mm out for |yaw| ≤ 45°, 90 mm at ±55°, 120 mm at ±65°, 140 mm at ±75…105° and 150 mm at ±115°.
- **Mast:** 20×20 aluminium tube in the back-right corner of the block. The boom is 250 mm, with the A010 lens at x = 120 mm, about 429 mm above the table.

## Weights (online part weights, printed parts at 30–50 % PLA)

Printed parts are modelled with 3 walls (1.2 mm) and 4 top/bottom layers (0.8 mm) solid, and the rest at the infill. The yaw shaft and the block are printed solid.

| | 30 % infill | 50 % infill |
|---|---|---|
| Printed parts, total | 2004 g | 2027 g |
| Moving arm (yaw stage up), incl. 7 servos, camera stack, screws, leads, cable | 380 g | 390 g |
| Base side (block, tower, mast, boom, A010, yaw servo, bearings) | 2144 g | 2158 g |
| Whole thing | 2524 g | 2548 g |

The block is 1767 g of that. At 50 % gyroid it would be about 953 g, at 30 % about 627 g (see "Staying on the table" for what that costs).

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

## Results (MuJoCo, servo model from bench fits: KP 8 N·m/rad, KT 0.624, R 4.91 Ω)

### Holding torque
The supplier rating is 0.294 N·m per servo at 6 V and 0.363 at 7.4 V. Values are from `sim/results_torque.json`. A pick here is a grasp at the steepest tool angle that fits, with the tool centre 25 mm above the table.

| 50 g held up to | 6 V | 7.4 V |
|---|---|---|
| Pair matched to 0 counts | 220 mm (240 mm at 30 % infill) | 320 mm, the full table reach |
| Pair trimmed to 2 counts | 200 mm (220 mm at 30 %) | 300 mm (320 mm at 30 %) |

At 50 % infill, with 30 % in brackets where it differs.

- **Run the servos at 7.2–7.4 V.** At 6 V the shoulder is already at 96 % of rated holding the empty arm straight out (94 % at 30 % infill).
- **Pair mismatch:** 2 counts loads one servo of the pair with 0.012 N·m extra. The pairing code refuses more than 8 counts at start-up and trims within ±2.

### Motion
Pick-and-place with 50 g at 6 V, servo P-D model limited by voltage and back-EMF, 100 Hz bus updates, gravity feed-forward on (`sim/results_motion.json`).

| Move time | Max tracking error | Peak bus current | Mean bus current | Peak yaw torque |
|---|---|---|---|---|
| 1.2 s per move | 2.8° | 0.8 A | 0.58 A | 0.11 N·m |
| 0.8 s per move | 4.2° | 1.0 A | 0.60 A | 0.18 N·m |
| 0.5 s per move | 6.6° | 1.8 A | 0.65 A | 0.46 N·m |

- **Gravity feed-forward is needed.** The servos are P-only. With it, the lowest part of the arm stays 8.6–9.2 mm above the table through the pick. Without it the arm sags to 0.2 mm off the table.
- **Feed-forward depends on the model being right.** A 50 g mismatch costs about 5 mm at 300 mm reach, so the controller must know when it is holding something.

### Staying on the table
Static checks use the centre of pressure with 50 g in the gripper. The free-standing runs put the block on the table with no screws or clamps, and model the four feet as separate contacts (`sim/results_tipping.json`).

**Holding still:** the solid block stays down at the full 320 mm reach in every direction. The worst margin is 45.2 mm (52 mm with nothing in the gripper). With the block at 30 % infill it drops to 15.5 mm.

**Moving:** the centre of pressure stays 38–50 mm inside the footprint in every move with the solid block. With the block at 30 %, the 0.8 s swing leaves only 3.5 mm and needs 130 g more.

**Free-standing runs:**

| Block, contact (friction) | Pick-and-place, 0.5 s per move | ±90° swing at 300 mm in 0.8 s |
|---|---|---|
| Solid, rubber feet (0.6) | Stays put | 0.1 mm slide, 0.04° twist |
| Solid, slick table under the feet (0.4) | | Slides 1.1 to 2 mm, twists 0.8 to 1.2° |
| Solid, bare PLA on the table (0.3) | Stays put | Slides 10 mm, twists 11 to 12° |
| 50 %, rubber feet | Stays put | Slides 1 to 1.3 mm, twists 0.8 to 0.95° |
| 50 %, bare PLA | | Slides 23 to 24 mm, twists 20 to 23° |
| 30 %, rubber feet | | Slides 14 mm, twists 12°, lifts 0.7 to 0.8° |

The 50 % block on feet passes the 300 mm swing at 1.0 s and 1.2 s and the 240 mm swing at 1.0 s.

**Breakaway** (what it takes to twist or push the block on the table):

| Block, contact | Twist | Push |
|---|---|---|
| Solid, feet | 1.18 to 1.19 N·m | 12.5 N |
| Solid, bare PLA | 0.62 to 0.74 N·m | 8.5 to 8.7 N |
| 50 %, feet | 0.83 N·m | 6.7 N |
| 50 %, bare PLA | 0.51 to 0.52 N·m | 6 to 6.2 N |
| 30 %, feet | 0.66 N·m | 4.8 N |
| 30 %, bare PLA | 0.38 N·m | 5.9 N |

For comparison, the yaw servo stalls at 0.74 N·m (bench-fit motor model), 1.18 N·m (supplier, 6 V) or 1.47 N·m (7.4 V). So on bare PLA a hard yaw stall can turn the block; on feet it can't.

**Recommendation:**
- Print the block solid and stick the 4 rubber feet into their recesses. It then needs no screws or clamps.
- If you'd rather save a kilo of filament, print it at 50 % gyroid on the feet and keep fast 180° swings with the arm stretched out to 1 s or longer.
- Don't run it on bare PLA.

### Grasping a solid cube (`sim/grasp_cube.py`, `sim/results_grasp.json`)
A full MuJoCo contact run: the fingers have collision pads and the cube is a free body. The arm picks a 30 mm, 33.5 g cube at (130, 75) mm and places it at (125, −85), a 160 mm carry.
- The jaw closes to 13.64° and stops on the cube, with 3.92 N on each pad (4.5 N peak).
- The cube lifts 64.3 mm, slips 0.36 mm in the fingers and tilts 11.7° while carried.
- It lands within 0.3 mm of the target, upright. The lowest arm part stays 6.4 mm above the table, and the bus peaks at 0.97 A.
- At 1.6× speed the grip peaks at 8 N and the cube slips 0.59 mm.
- It still holds with pad friction as low as 0.08 and drops at 0.04 (the model uses 0.35).

The frames of this run drive the "Watch it work" player on the build guide page (`build-guide/grasp_anim.json`).

### Cameras (`sim/results_cameras.json`, ray-cast)

**A010 on the mast**
- Covers 96 % of the reachable table, at 6 mm per pixel.
- 91.6 % stays visible with the arm parked folded to one side, 81.4 % at the home pose.
- Set `AT+UNIT=2` at boot. Sipeed's AT command page says 0 = auto, and 1–10 = that many mm per step. The output is 8-bit, so 1 mm only reaches 255 mm and won't see the table; 2 mm reaches 510 mm.
- **Method:** with the arm parked, take a bare-table reference map (16 frames). Then height = reference − reading, averaged over 8 frames.
- In the sim, a 20 mm cube, a 40 mm block, a 60 mm box and a 10 mm flat part all came out within ±1.1 mm in height and 3.8 mm in xy.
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
   - Set the zero pose by eye against a square or a straight edge (build guide step 33), not by hand-holding the arm.
   - The shoulder is zeroed upright (90°), so the arm's weight isn't on the joint.
   - Each servo is told what that pose reads in its own direction. Both are read back and must be within 1 count before anything is saved. A servo that doesn't acknowledge stops the save.
5. Run `check --joint shoulder` and `check --joint elbow` at the zero pose, then again with the joint moved by hand. Each should read 0 or ±1 both times. A direction error only shows away from zero. The single-servo joints have no pair to compare: `watch` should show their zero angle at the zero pose.
6. Run `home`. This reads every position, sets goal = present, turns torque on (both servos of a pair in one packet), then ramps to the home pose at 50 Hz with gravity feed-forward. It refuses a pair whose two servos disagree by more than 8 counts or have different gains.
7. Optional: `trim --joint shoulder` (torque must be on). This nudges B's offset, within ±2 counts, until both servos report similar load. **Check the load sign on the bench first:** pushing the arm down should raise both loads with the same sign. The load format is unverified on this servo.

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
- **Block:** flat on its bottom face, 100 % infill. About 1.8 kg of filament and roughly 1.5–2 days on a 0.4 mm nozzle. It is 165 × 200 mm, so it fits a 220 × 220 bed.
- Print orientation for each part is in `out/parts_info.json` (`print`). The ones that matter:
  - Fingers: flat, gear side down, pad standing up.
  - `gripper_frame`: on its back plate. `gripper_cover`: cover plate down, tray walls up.
  - `mast_corner`: upside down, with the mast socket opening up.
- Supports are needed only for `a010_holder`: under the cradle and inside the A010 pocket. Pull them out through the open end.

## Assembly order

Follow the 35 steps of the build guide (`build-guide/index.html`). It only goes together in that order. The points that are easy to get wrong:
1. **Fit coupon first.** Then slide the two rear tower nuts into the block from inside the yaw servo pocket. They must go in before the yaw servo.
2. **Yaw servo:** drop it into the block's pocket, then **stand the block on its front face** (the long side away from the mast socket) to drive the 4 M2×6 countersunk screws up through the floor into the case. Standing that way, the servo rests against the front wall of its pocket, where its holes line up; the 8 mm spare for the plug is then at the top. Stick the 4 feet on while it's standing, then set it down on them. Slide the two front tower nuts in from the front face once the block is back on its feet, before `tower_upper` goes on. A 2.5 mm hex key or a spare M3 screw pushes them the last bit down the 26 mm slots. `tower_upper` takes 4 M3×16 socket head screws.
3. **Shoulder and elbow pairs:** fit every servo's case screws before its plates go on (some end up under the plates). The middle idler horns come off the pairs, because the plates sit there. Also before the plates go on, slide 4 nuts into each spacer and into the back block of each cradle (elbow and wrist), from their rear faces. The plates take M3×12 socket head screws.
4. **Wrist:** the wrist servo goes into its cradle bare; its horns are pressed on afterwards. Screw the roll servo to `wrist_bracket` before the bracket goes on the arm.
5. **Gripper:** first a nut into each of the frame's two cover posts from the front (the right-hand one can't come out again once the fingers are on), then the frame onto the roll horn, the gripper servo into the frame, then the fingers with the gears meshed and the tips touching on the centre line. Looking out along the arm from behind, `finger_L` is on the right (on the servo horn) and `finger_R` on the left (on the bushing): the file names count left and right facing the gripper.
6. **Camera:** screw the OV5647 to the cover on the bench, off the arm. Then the cover goes on with its 2 M3×8 screws into the post nuts, then the finger axle and nyloc, and only then the XIAO and Vision AI V2 go into the tray (the axle head needs the room). Two zip ties hold the boards.
7. **Mast:** slide the nuts into `mast_corner` (4) and `a010_holder` (2) on the bench, from their −y side face (the right side, looking forward along the arm). Drop the 2 clamp nuts into the slots in the block's top face, push the mast tube into the block socket and clamp it with 2 M3×16 socket head screws from the block's back face. Then the corner on top, the boom, and the holder on the boom at x = 120 mm, held with M3×8 socket head screws. The small 4-hole plate beside the A010 pocket is a spare mount and stays empty.
8. **Zero the joints** against a square or a straight edge (step 33), then run the pairing procedure above.

## Build guide (`build-guide/`)

An interactive 3D page that places every part, screw and nut one step at a time, animated, with the camera flying to each step. You can orbit and zoom, show the parts still to come as ghosts, click a part in the list to highlight it, and jump to any step. The last panel, "Watch it work", plays the cube grab from the MuJoCo run with the grip force and cube height.

- `holes.py`: finds every screw hole and nut slot in the CAD and writes `holes.json`.
- `make_assets.py`: writes `guide.json` (the steps, where each part goes and how it moves in) and `parts.bin` (the meshes).
- `verify_guide.py`: the checker. It checks that:
  - every CAD hole gets exactly one fastener, and the totals match the Mechanical table in `BOM.md` (read from the file);
  - each step's parts list names every item exactly once over the whole build;
  - no part passes through another on its way in, at rest, or while the block is turned over, and a screw only sits in its own part, a thread it cuts, or a press fit;
  - a screwdriver can reach every screw (at least 20 mm of straight room; all 108 have 25 mm or more);
  - joint moves and the block turn stay clear of the table;
  - each step's camera is outside the parts and actually shows that step's new parts.
  It draws `storyboard/step_NN.png` (start, middle and end of each step) and writes `verify_report.txt`. `--no-pictures` skips the storyboard (about 15 minutes).
  After the screws-and-nuts revision the storyboard pictures and the camera check were not redrawn (`cad/render.py` needs embree through the `embreex` package; trimesh's fallback with `rtree` alone runs out of memory on these scenes), so `storyboard/` still shows the insert design. The 3D page itself is current.
- `check_page.py` / `check_page.js`: run the page's own maths in Node and compare every part position with the checker's (3072 samples, worst difference 0.00008 mm).
- `index.html`, `guide.json`, `parts.json` (the meshes; `parts.bin` is the same data for the checker), `grasp_anim.json`: the page. To open it locally, run `python -m http.server` in `build-guide/` and go to `http://localhost:8000`. Without WebGL it falls back to every step as text.

## Defaults I picked

- **Servos:** 8, with pairs on the shoulder and elbow, not the wrist. The wrist pitch peaks at about 0.14 N·m with 50 g, about half of rated.
- **Yaw:** carried on bearings, so its servo only turns the arm and carries no side load.
- **Base:** one solid printed block on 4 stick-on rubber feet, about Ø20 × 5 mm in 1 mm recesses.
- **Gripper:** geared fingers, pads square at a 30 mm grip, opening to about 50 mm.
- **Overhead camera:** the A010 on a 20×20 tube mast. Wood or 2020 extrusion work the same.
- **Camera position and IDs:** A010 at x = 120, lens about 429 mm above the table. Servo IDs 11–61 by joint. Supply 7.2 V.
- **Fasteners:** M2 into the servo cases and horns, M3 screws into captive M3 nuts everywhere else. No heat-set inserts or grub screws, so no soldering iron. The only other screws are the M2.5 horn centre screws that come with the servos.

## What the design review changed

**First design (four review passes: CAD, torque/sim, wiring/code, cameras/stability):**
- **Wrist roll:** the sign was backwards. It doubled the yaw instead of cancelling it. Fixed and checked in MuJoCo.
- **Holding claims:** the payload limits subtract the pair-trim penalty.
- **Motion check:** it now uses feed-forward and checks table clearance.
- **Pairing code:** skips adapter echoes, checks the calibrate acknowledgement and reads back before saving, handles the servo's error byte, sets goal = present before torque on, clamps speed, uses SYNC READ and checks gains.
- **Small fixes:** clearances (servo slots +0.15 mm, plates 0.15 mm off the horns, horn holes 17 mm, horn counterbores 4.2 mm), the bearing spacer (4.0 mm), the shaft flats, the bearing lip overhang, the A010 window chamfer, the camera cable in the weights, and tighter roll, elbow and yaw limits.

**Pinch gripper and solid block (review of the redesign):**
- The gripper cover clashed with the roll-horn screw heads; it now starts just past them.
- Bare PLA on a table is too slick for fast swings, so the block got the 4 rubber feet, and the tipping check was rerun at friction 0.3 with the feet as separate contacts and a yaw-stall case.
- The gripper range was set to 0…32° with the pads square at a 30 mm gap.
- Pivot play was tightened: finger hole 7.2 mm, bushing bore 3.1 mm, axle holes 3.2 mm, gear backlash 0.25 mm with chamfers.
- The cover's insert posts (now nut posts) moved in 1 mm, and the fourth roll-horn screw moved to a drivable angle.
- The old "printed gauge" for zeroing no longer exists, so the pairing tool now says to zero against a square or a straight edge.

**Build guide checker (`verify_guide.py`) drove these assembly changes:**
- The yaw servo's case screws come from under the block, so the guide turns the block over for them and for the feet.
- The finger axle's head grazed the Vision AI V2 board, so the boards now go into the tray after the axle.
- The camera screws had only 20 mm of screwdriver room beside the fingers, so the camera goes onto the cover on the bench first.
- The mast corner and A010 holder get their inserts (now nuts) on the bench, before they go on the tube.

**Review of the build guide (a separate agent pass) found and fixed:**
- On its back, the block let the yaw servo slide 8 mm down its pocket, off its screw holes. The block now stands on its front face, where the servo rests in the right place.
- Turning the block about its centre pushed a corner 20 mm through the table in the animation. It now lifts, turns in the air and sets down, and the checker tests the turn.
- Parts lists counted some parts twice (once on the bench, again when the sub-assembly went on). Each part is now listed once, and the checker tests that.
- The roll-servo step's camera sat inside the arm. It now looks at the bracket on the bench, and the checker tests every step's view.
- The zeroing step gave the wrong pose for the wrist (it is in line with the forearm), didn't say which way up the roll goes (camera facing back), and didn't list the joint names `pairing.py` takes. `check` on a single-servo joint now explains itself instead of failing.
- The gripper steps mixed two meanings of left and right. They now say "looking out along the arm from behind" and name the finger files.
- The checker used to excuse any overlap involving a screw, so a screw that was too long would pass. It now only allows a screw in its own part, its thread or a bare circuit board.
- Page: Reset view no longer restarts the cube run, browser back and forward change the step, the Labels button shows on phones, keyboard focus stays on the parts list, and without WebGL every step is shown as text.

**Screws-and-nuts revision:**
- **Why:** no heat-set inserts and no grub screws, so the build needs no soldering iron and is easier as a first build. Every M3 screw now goes into a hex nut.
- **Captive nuts:** each former insert is now an M3 nut in a slot printed into the part. The nut slides in on its flats and stops centred on the screw, so it needs no holding.
- **Block:** `tower_upper` takes 4 M3×16 socket head screws (were M3×8 into inserts). The rear two nuts go in from inside the yaw servo pocket, before the servo; the front two from the front face. The mast clamp is 2 M3×16 socket head screws from the back face, 4 mm either side of the mast's centre line, with nuts dropped in from the top face (were 2 grub screws).
- **Arm and gripper:** the upper arm and forearm plates take M3×12 socket head screws (were M3×8). Their nuts slide into the spacers and the cradles' back blocks from the rear, before the plates go on. The gripper cover keeps its 2 M3×8, with a nut in each frame post from the front.
- **Mast and yaw servo:** the mast corner (4) and A010 holder (2) take M3×8 socket head screws instead of grub screws, with nuts from the −y side face. The yaw servo case takes 4 M2×6 countersunk screws (were M2×8 flat heads), the same screw as the turntable and cradles.
- **Small fixes:** the yaw shaft's nut trap is 1.5 mm higher, so the M3×30 bolt shows past its nut. Both 608 bores have a 0.4 mm entry chamfer for elephant's foot. The idler-horn recess under the yaw servo has a deeper Ø8 centre for a horn screw head. Fit coupon piece E now tests one side-entry and one top-entry nut slot.
- **Unchanged:** link frames, lengths and joint limits. The sim was rerun: the longer M3×12 screws and their nuts add about 3 g to each of the upper arm and forearm (moving arm 380 g at 30 % infill, was 373 g), so the shoulder's worst-case torque rises about 1 %. Tracking, grasp and the recommended base setups are unchanged; a few borderline free-standing cells moved (tables above). The camera check was not rerun.

## Not verified (check on the bench)

- **Servo dimensions and horn screw circle:** no official drawing, so print the coupon.
- **Servo behaviour:** the direction, the load register sign, the time field's meaning, and the stiffness. KP 8 N·m/rad is a fit in a 6–20 range; the reference runtime's stored default is KP 5. Hang a known weight to measure yours, and pass it to `gravity_ff(k_servo=…)`.
- **Stall torque:** the supplier says 1.18 N·m and the measured motor model 0.74 N·m. The sim uses the rated values as limits.
- **Rubber feet friction:** the sim assumes 0.6 on the table. Push the block sideways with a luggage scale: it should take about 12 N to slide.
- **Block print:** the 1.5–2 day time and the solid density (1.24 g/cm³) are estimates; your slicer will say.
- **Gripper:** gear backlash and pad friction (0.35 in the model; it still holds at 0.08). Add a strip of rubber or silicone to the pads if the cube slips.
- **A010:** its body dimensions are an estimate, and whether it reports planar or ray distance is unknown (the reference-map method works either way).
- **Camera boards:** the Vision AI V2 board size is from its listing; check it fits the tray before printing the cover. Also its actual field of view.
- **Sim scope:** table clearance is checked from the meshes. Cable stiffness and friction at the yaw aren't modelled.

## Files

- `BOM.md`: everything to buy and print, with quantities.
- `cad/`:
  - `params.py`: every dimension, joint limits, A010 position
  - `parts.py`: the parts
  - `lib.py`: screw, nut slot and horn helpers
  - `mass.py`: weights and sources
  - `assembly.py`: joint frames and poses
  - `build.py`: writes STL/STEP and `parts_info.json`
  - `joint_ranges.py`: collision sweep and closest table picks
  - `make_renders.py`, `render.py`
- `out/stl`, `out/step`: printable parts and `assembly_home_pose.step`. `out/renders`: pictures, A010 height maps, wrist-camera views.
- `sim/`:
  - `build_model.py`: writes `arm.xml`, `arm_free_base.xml`, the `_i30` and `_pla` variants and `arm.urdf`
  - `servo.py`: servo model and IK
  - `check_torque.py`, `check_motion.py`, `check_tipping.py`, `check_cameras.py`, `grasp_cube.py` and their `results_*.json`
- `control/`: `pairing.py` (bus tool and pairing) and `test_pairing.py` (runs without hardware).
- `build-guide/`: the interactive build guide and its checker (see "Build guide").

## Rebuild

```
source venv/bin/activate        # cadquery, mujoco, trimesh, scipy, manifold3d, pyserial (for real hardware)
cd cad && python -c "import assembly as A; A.load_meshes(rebuild=True)" && python build.py && python joint_ranges.py && python make_renders.py
cd ../sim && python build_model.py && python check_torque.py && python check_motion.py && python check_tipping.py && python check_cameras.py && python grasp_cube.py
cd ../control && python test_pairing.py
cd ../build-guide && python holes.py && python make_assets.py && python verify_guide.py && python check_page.py
```

`check_page.py` needs Node and three.js 0.147 (`npm install --prefix /tmp/three three@0.147.0`).
