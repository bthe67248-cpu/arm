# Base redesign (v2): report from the base agent

Branch `v2-base` (from 334b95c). Owner: `base_block`, `tower_upper`, base parameters, the base body in `sim/build_model.py`, `sim/check_tipping.py`, base parts of `cad/joint_ranges.py`. Everything below was computed by the scripts in `base_analysis/`, `sim/` and `cad/` in this branch; nothing was pushed.

## 1. New base: shape, why, masses

One flat print on its bottom face, no supports, 100 % infill.

* **Nose plate**: 5 mm thick, a disc segment of radius 68 mm around the yaw axis over +-115 deg (the yaw range), with straight edges back to the rear bar at y = +-61.6. The arm never picks closer than 80 mm (joint_ranges), and the object stands on the desk, so the plate stops 12 mm short of the nearest pick.
* **Rear bar**: x -125..-62, y +-100, 12 mm thick, corner radius 8. It carries the mast column, gives tape or clamps a long lever arm, and is the ballast for free-standing use.
* **Tower core**: 70 x 68 mm rounded block (x -42..28, y +-34) to z = 46, around the yaw servo pocket. Wider than the old tower walls because tower stiffness is dominated by the housing and the core.
* **Mast column**: x -121..-78, y -82..-38, full height, 12 mm walls around the 20.5 mm socket (FEA: thinner walls doubled the boom-tip bump deflection).
* **Two rear gussets**: 3 mm webs behind the core.
* Block top z = 46, yaw axis, yaw pocket, 4 M2x6 countersunk case screws from below, cable channels, zip-tie slots: unchanged. 6 holes (Ø4.5, Ø9 head recess) for wood screws into the desk.
* Fasteners: tower_upper 4 x M3x12 (was M3x16) into captive M3 nuts (`m3_nut_slot`, 6 mm under the block top). Mast clamp 2 x M3x12 (was 16) into captive nuts, heads on the column back face. `housing_d` 32 -> 34 mm (stiffness).
* **Rubber feet removed.** BOM row to drop: "Stick-on rubber or silicone feet, about Ø20x5 mm, qty 4" (BOM.md line 30, and the sentence on line 33 and the 1.8 kg block note on line 100 need rewriting; not edited here).
* `FOOT_LIFT = TAPE_T = 1.0` mm in `params.py`, used by CAD, sim (`z0` of the base and `grasp_cube`) and `joint_ranges`. **Shoulder height above the desk: 87.5 mm (was 90.5 mm on 4 mm feet; the block is the same height, the 3 mm difference is the feet).** If the owner screws it down with no tape, set `TAPE_T = 0` (shoulder 86.5).

| Part (100 % infill) | old | new |
|---|---|---|
| base_block | 1767 g | 509.5 g (411 cc) |
| tower_upper | (see old parts_info) | 18.6 g |
| base_block + tower_upper | > 1767 g | 528 g (budget 620 g) |
| base link in the sim (block, tower, mast, yaw servo, bearings, screws) | 2158 g | 906 g |
| **printed total, whole arm (arm 50 %, base 100 %)** | 2047 g (2027 g in the brief) | **795 g** incl. the 19 g fit coupon (776 g without); budget 900 g |

Total mass in the sim 1284 g at 50 % arm infill.

## 2. Hold-down analysis

Method: `sim/check_tipping.py` (MuJoCo, fixed base) gives the wrench of arm + base + mast on the desk for static poses over the workspace (0 and 50 g payload, reach up to 320 mm, yaw -125..125), the `check_motion` moves, and the +-90 deg swing at 300 mm. Per-edge tipping moment `M_edge = -Fz x inward COP distance` for every edge of the convex hull of the plate (weights already subtracted; positive = the hold-down has to supply it). `base_analysis/holddown.py` turns the same samples into tape stress and clamp forces. Results: `sim/results_tipping.json`, `base_analysis/holddown.json`.

**Worst loads on the base (envelope over all samples, 50 g)**

| quantity | value |
|---|---|
| worst net overturning moment about any edge, static, 50 g | -0.13 N m (negative: still stays down, 9.7 mm COP margin at yaw -65) |
| same, static, no payload | -0.26 N m |
| worst overturning moment, dynamic (0.5 s pick-and-place) | -0.24 N m (stays down) |
| worst overturning moment, dynamic, +-90 deg swing 300 mm in 0.8 s | **+0.078 N m** (the only one that lifts; COP margin -6 mm) |
| worst horizontal force | 4.8 N (4.9 N with the yaw servo at stall) |
| worst yaw reaction torque (dynamic moves) | 0.72 N m |
| yaw reaction torque, servo stall (assumed 1.47 N m) | 1.47 N m |

So the hold-down mostly has to stop **sliding and twisting**, not lifting. The net lift-off moment is below 0.1 N m in the worst case.

**(a) Tape** (ASSUMED generic double-sided foam tape, 1 mm: tension 5 N/cm2, shear 10 N/cm2, E 0.5 MPa, G 0.15 MPa; no datasheet exists, buy tape with a stated value or test a sample). Safety factor 3 required; elastic-foundation model under the rigid plate, stall torque 1.47 N m added to the worst static case:

| layout | area | worst tension | worst shear | margin tension / shear |
|---|---|---|---|---|
| strips under the whole bottom | 199 cm2 | 0.31 N/cm2 | 0.42 N/cm2 | 16x / 24x |
| **recommended `TAPE_PADS`** (rectangles in `params.TAPE_PADS`: two rear pads, a centre pad under the core, two nose pads, one under the mast column) | 117 cm2 | 0.46 N/cm2 | 0.55 N/cm2 | **10.8x / 18.1x** |
| minimum: five 25 x 25 mm pads (rear corners, nose corners, core) | 31 cm2 | 0.97 N/cm2 | 1.82 N/cm2 | 5.1x / 5.5x |

Area needed for SF 3 with the pads in the recommended places: 33 cm2. Put tape at the extremes (the two rear corners and the nose), plus under the core and the mast column; do not rely on one central patch. Tape rocking stiffness with the recommended pads: 19 000 N m/rad about y, 14 000 about x (1.6 N m rocks the base by 0.08 mrad, 0.03 mm at 320 mm reach). Because the tape covers the servo-screw bores on the bottom, fit the case screws first.

**(b) Clamps / screws** (friction mu 0.3 plate on desk, SF 3):

| set | lift each (SF 3) | normal force to stop sliding, total | to hold the 1.47 N m stall twist, total | per clamp |
|---|---|---|---|---|
| 2 clamps at the rear corners | 1.1 N | 63 N | 97 N | 49 N |
| 4 clamps: rear and nose corners | 0.7 N | 63 N | 148 N | 37 N |
| 4 wood screws in the rear holes | 0.6 N | 63 N | 106 N | 27 N |

Twist is the driver: about 40 to 50 N per clamp (a normal desk clamp does 100 N+). The hold-down grips the plate, so clamp pads should sit on the rear bar (12 mm, stiff) and the nose rim, not on the 5 mm nose edge only. Wood screws in the six holes (M4 / No. 6) need no other hold-down.

**(c) Free-standing (bare PLA mu 0.3 on the desk; mat mu 0.6)**

* Tipping is not the problem. Static, no tape: stays down to the full 320 mm reach in every direction at 50 g (smallest COP margin 15 mm at yaw -45 / -90; no-payload margin 25 mm). Payload that tips it at 300 mm reach, worst direction (yaw -65): **161 g**; at 240 mm: **296 g**.
* Dynamic: +-90 deg swing at 300 mm lifts the front edge at 0.8 s (margin -6 mm, base turns 50 deg and slides 118 mm on bare PLA) and is fine at 1.0 s for tipping. Moves that also keep the base from sliding or turning: swing 300 mm and 240 mm >= 1.2 s on bare PLA, >= 1.0 s (300 mm) or 0.9 s (240 mm) on a rubber mat; pick-and-place >= 0.8 s on bare PLA, 0.5 s on a mat.
* The weak point is the yaw servo: twist torque to turn the base 0.34 N m on bare PLA (0.56 on a mat), push to slide 4.7 N (6.3 N), against 0.72 N m dynamic yaw reaction and 1.47 N m stall. So a free-standing base will creep on fast yaw moves. Use tape or a mat for anything but slow work.

## 3. FEA (gmsh 2nd-order tets, CalculiX linear, PLA E 3.2 GPa, nu 0.35, solid)

Setup: base_block + tower_upper bonded, bottom face fixed (old on feet: only the 4 foot disks fixed, rigid). Loads at the bearing seats (z 48..55 and 59..66, Ø22.05 bores) from the MuJoCo wrench about P = (0, 0, 57); yaw stall 1.47 N m at the M2 seats; mast: 5 N side bump at the boom tip (BOOM_Z, 250 mm from the socket) + weight. Seat rotation = rigid-body fit of the seat displacements. Tool-centre deflection = seat rotation x 320 mm + seat translation. Files: `base_analysis/fea_*.json`.

Old block: fine meshes of the old block did not finish (the fixed-bottom run was killed by CalculiX, the feet run needed > 1 h), so old values come from the 5.1 mm "coarse" mesh. The new base is given at the same coarse mesh (like for like) and at the fine 3.2 mm mesh (the two agree within 2 %).

Envelope case (4.8 N + 1.6 N m about y + 5.3 N down):

| | seat rotation | seat translation | tool centre @ 320 mm | max von Mises (sustained / worst case) |
|---|---|---|---|---|
| old block, fixed bottom (coarse) | 394 urad | 6.4 um | 0.13 mm | 3.1 MPa |
| old block on 4 feet, rigid (coarse) | 422 urad | 7.4 um | 0.14 mm (+ foot compliance below) | 3.1 MPa |
| new, coarse mesh | 313 urad | 6.2 um | 0.11 mm | 2.6 MPa |
| **new, fine mesh** | **321 urad** | 6.3 um | **0.11 mm** | **2.8 MPa** (tower_upper; block 1.9) |

* All cases (static yaw 0 and 90, swing peak moment and peak force, along y): new rotations 192..321 urad, vm <= 2.9 MPa. Old: 258..394 urad, vm <= 3.2 MPa. Limits: about 10 MPa sustained, 20 MPa peak: **3.5x margin on the sustained limit**. Highest stress is in tower_upper at the housing / flange root.
* Yaw stall 1.47 N m at the case-screw seats: 3.1 MPa in the block around the seats (old 3.2), seat rotation 2 urad.
* Mast socket, 5 N bump at the boom tip + weight: boom-tip movement 0.09 mm (along y) and 0.11 mm (along x), vm 1.8 / 1.4 MPa in the column; seat rotation at the housing < 1 urad. Old block: 0.03 / 0.04 mm (coarse; solid block). New is 3x softer here but still 0.1 mm per 5 N. If a stiffer mast is needed, widen the column or add a rib to the bar.
* Rubber feet (old): at an assumed rubber compressive modulus of 16 MPa a foot is about 1260 N/mm, rocking stiffness about 21 000 N m/rad, adding about 0.02 mm at 320 mm. Stick-on foam feet are often 10x softer: then about 0.25 mm. Not measured. The taped new base adds about 0.03 mm (tape pads above). Total new on tape about 0.14 mm at the tool centre.
* The bearing radial play (10 um at an 11 mm bearing spacing is about 0.9 mrad, about 0.3 mm at 320 mm) is 3x larger than the base compliance, in the old and the new design. The base is not the weak link of the yaw axis.

## 4. Sim and CAD results that changed

| | old | new |
|---|---|---|
| `check_torque` | | unchanged except a worst-pose tie argmax; payload table unchanged (21 g at 320 mm / 6 V rated, 65 g at 7.4 V) |
| `check_motion` | | unchanged (`results_motion.json` byte-identical, lowest part 0.3 mm above the table) |
| `link_masses.json` | base link 2158 g | base link 906 g, total 1284 g |
| `check_tipping` | rubber feet, 4-corner block | convex hull of the new plate; per-edge moments, tape and yaw-breakaway tables (`results_tipping.json`) |
| `joint_ranges` | see below | see below |

Closest table picks (`cad/joint_ranges.py`, ahead of the yaw axis, with the plate and the arm; the object stands on the desk):

| yaw | old closest pick | new closest pick |
|---|---|---|
| 0 deg | 80 mm | 80 mm |
| +-55 deg | 90 mm | 80 mm |
| +-65 deg | 120 mm | 80 mm |
| +-75 to +-105 deg | 140 mm | 80 mm |
| +-115 deg | 150 mm | 80 mm |

New: 80 mm everywhere, limited by the arm, not by the base. Footprint-limited minimum (plate edge + 10 mm): 78 mm for yaw -105..105, 80 at +-115, so the plate never limits.

## 5. Assembly (base only; all steps in this order)

Tools: 2.5 mm hex key (M3 socket heads), PH0 or 1.5 mm hex (M2 countersunk), small pliers.

1. **Print** `base_block` flat, bottom face down, no supports (overhangs are only the 45 deg countersink cones and the bridged 5.8 mm nut slots). Clean the nut slots.
2. **Mast nuts**: drop two M3 nuts straight down (from the top, z = 46) into the open slots in the mast column, 1.5 mm behind the socket wall (screw axes at z = 18 and 36, +-4 mm either side of the socket centre).
3. **Tower nuts**: slide the four M3 nuts into their slots, 6 mm under the block top. Rear pair (x = -29, y = +-15): from the yaw servo pocket, moving outward along +-y (drop the nut into the pocket, push it along the slot with a screwdriver). Front pair (x = 14, y = +-15): from the front face of the core (x = 28), moving -x. Check each nut with a bolt before moving on.
4. **Yaw servo** (do before any tape): lower the servo into the pocket from above, horn side down, cable towards the channel (+8 mm of pocket behind the case is for the plug). Turn the block over (rest it on its rear bar and the top face with a towel) and drive four M2x6 countersunk screws from the bottom face through the Ø head bores into the case (screwdriver goes in through the bores from underneath; the M2 seat is 2.7 mm under the servo, 3.3 mm of thread in the case). Fit the idler horn and its screw in the round recess under the servo (the recess is open to the bottom).
5. Route the servo cable up through the side cable channel to the zip-tie slots (x = -24 and -11, y = +-41) and tie it off.
6. **tower_upper** (before the turntable): put the 608ZZ bearing pair in as in the arm steps; seat `tower_upper` on the block top (z = 46) and drive four M3x12 socket-head screws from above through the flange (heads on the flange top at z = 50, the tip ends at z = 38, past the nut centre at z = 40 minus the nut thickness, i.e. through the nut). Straight down, key from above, nothing in the way until the turntable is fitted.
7. **Mast**: slide the 20 x 20 aluminium tube from above into the socket (40 mm deep), then tighten the two M3x12 screws from the back face of the column (x = -121) with the key pointing in +x: access from behind is free because the bar is only 12 mm tall and the screws are at z = 18 and 36 (above it). Snug, not crushing (aluminium wall 1.5 mm).
8. **Hold-down last**: stick the tape pads (`TAPE_PADS`) or place clamps or screws in the six holes (wood screw heads sink in the plate; head recesses are open to the top). Press the tape on for 60 s before the first fast move.

## 6. Not verified / open questions

* Tape strength numbers are assumptions, no datasheet. Buy a tape that states >= 5 N/cm2 tension (and 10 N/cm2 shear) or test a strip with a luggage scale, or decide to use clamps / wood screws (no tape purchase). **Decision for the owner: tape, clamp or wood screws.**
* Friction mu 0.3 / 0.6 for bare PLA / mat is assumed. The yaw servo stall of 1.47 N m is the supplier 7.4 V value from the brief.
* FEA is linear, bonded, one-piece, no bolt preload, no layer anisotropy (FDM prints are about 30 to 50 % weaker across layers; the 3x margin covers it). Old-block numbers are from the coarse mesh; the fine old run failed in CalculiX. Foot compliance is analytic, not simulated.
* The sim base contact is a grid of 1 mm spheres under the plate; the taped model `sim/arm_taped_base.xml` is generated but I did not run a transient with it (tape stiffness is analytic).
* Not run, as instructed: `build-guide/verify_guide.py`, `cad/make_renders.py`, `sim/check_cameras.py`, any ray-cast rendering. Not updated, outside my files: `NOTES.md`, `BOM.md` (feet row, 1.8 kg line, screw lengths), `build-guide/make_assets.py` and practice lessons 07 / 10 (they use the old API: `BLOCK_DELTA`, `block_model` with `block_infill`, `FOOT_XY`). `sim/grasp_cube.py` uses `FOOT_LIFT` and picks up the new value but was not re-run.
* Screw list change for the BOM owner: tower_upper and mast clamp M3x16 -> M3x12 (6 screws); M3 nuts: 4 (tower) + 2 (mast clamp); no change for the M2x6 countersunk case screws. The plate has 6 wood-screw holes if the owner chooses that option (6 x M4 or No. 6 screws, not in the BOM).
* The nut-slot and clearance geometry was checked in CAD (one valid solid) but not test-printed; print a quick test of the nut slots and the 608ZZ bores before the full block.
