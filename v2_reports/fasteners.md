# Fasteners and printability (branch v2-fasteners)

Scope: every printed part except `base_block` and `tower_upper` (base agent). Links were not lightened or restyled; kinematics and envelopes unchanged.

## Fastener map (old -> new)

| Old | New | Count |
|---|---|---|
| M2x6 csk (turntable, cradles, wrist bracket 4, gripper frame 4, yaw case) | M2x6 csk | same |
| M2x5 csk (horn coupler) | M2x6 csk | 4 |
| M2x5 pan (arm plates, wrist bracket, roll horn, left finger) | M2x6 csk, 4 mm plate (2.2 mm into the 3 mm horn; finger_L has a 1 mm head recess) | 36 |
| M2x5 pan (OV5647) | unchanged, any M2x6 head or self-tapper | 4 |
| M3x8 (cover 2, mast corner 4, holder 2) | M3x12 socket + captive nut | 8 |
| M3x12 alu (arm plates) | unchanged | 16 |
| M3x16 csk + nyloc (finger axle) | none: printed pin on finger_R in a blind bore in the cover | -1 screw, -1 nyloc |
| M3x16 (tower 4, clamp 2) | M3x12, base agent's change | 6 |
| M3x30 + nut (yaw shaft) | unchanged | 1 |

New BOM, Mechanical: M2x6 countersunk 72 (+4 camera screws); M3x12 socket 30 (18 aluminium: arm 16, cover 2; 12 steel: tower 4, clamp 2, mast corner 4, holder 2); M3 nut 30; M3x30 + nut 1. Eliminated kinds: M2x5 csk, M2x5 pan (except camera), M3x8, M3x16 csk, M3 nyloc, M3x16 socket. `BOM.md` and `NOTES.md` are updated.

Geometry changes behind it:
- Horn holes use new `lib.horn_pattern_csk` (M2x6 csk). Horn engagement is 2.2 mm in the 3 mm horn (0.8 mm margin) everywhere; case screws are unchanged.
- Cover screws: M3x12 on 2 mm bosses; tip ends inside the floor, nut slot sits just above the floor, tip 2.05 mm past the nut's far face.
- Mast corner and A010 holder: 6 mm walls with pads and bands so the head seat to the tube face is 11.5 mm (`CLAMP_WALL`); the tip stops 0.5 mm into the tube socket and ends 1.7 mm past the nut. The screw tip presses on the tube; it hits nothing else.
- Yaw stack: `horn_coupler` 3 -> 4 mm, `yaw_shaft` z_bot +1 mm; shaft notch still clears the dogs, M3x30 tip still inside its recess.
- Spare OV5647 plate on the A010 holder removed (it was unused).

`cad/check_screws.py` (reads `build-guide/holes.json` from `build-guide/holes.py`): 72 M2 and 24 nut-slot M3 screws checked (base_block's belong to the base agent), 0 problems. Horn engagement 2.2 mm; every M3x12 ends >= 1.7 mm past its nut; `holes.py` found a screw for every nut slot.

## Merges

- `finger_bushing` merged into `finger_R` (printed pin d 6.9 in a d 7.2 blind bore, 0.3 mm top gap). Part and STEP/STL removed.
- `horn_coupler` stays: it needs a driver path to the horn screws under the shaft, so it cannot join the shaft.
- `top_washer` stays: printed plate-down the ring would float over the shaft; it also sits on the far side of the bearing from anything it could join.
- `bearing_spacer` stays: the shaft passes the lower race through its d 8 bore, and `tower_upper` belongs to the base agent.

## Printability (`cad/check_print.py`, slices every 0.2 mm, flags overhangs steeper than 45 deg and bridges > 15 mm)

| Part | Problems before | After | Fix |
|---|---|---|---|
| a010_holder | 3 | 0 | print on a 45 deg chamfered edge (R_axis x 135), bevel, brim; tunnel is a diamond |
| mast_corner | 1 | 0 | same tilt and 7 mm bevel |
| turntable | 2 | 0 | cable notches arched at 45 deg (10 mm bridges); D socket relieved |
| gripper_cover | 1 | 0 | ribbon notch arched (10 mm bridge) |
| all others | 0 | 0 | none needed |

Elephant-foot relief added (0.3-0.4 mm chamfers) on the turntable socket, spacer and washer bores, and the cover pivot bore. `PRINT_ROT` in `cad/build.py` and `cad/mass.py` updated for the two mast parts (brim needed). `fit_coupon` has the new M2 seat, the nut slots and a pin-in-bore test (H).

## Masses (g, estimate at 50% / 30% infill)

mast_corner 49.0/41.9 -> 50.9/41.7; a010_holder 41.5/36.6 -> 38.2/32.0; turntable 20.0 -> 19.5; yaw_shaft 3.2 -> 2.9; horn_coupler 1.0 -> 1.3; gripper_cover 13.3 -> 13.8; finger_R 6.1 -> 6.3; finger_bushing 0.2 -> gone; wrist_bracket 13.3 -> 13.2; forearm plates 7.1 -> 7.0 each; fit_coupon 19.2 -> 20.5.
Moving arm (sim, includes bought parts): 378.1 -> 375.5 g at 50%, 368.2 -> 365.4 g at 30% (yaw 75.6 -> 75.1, roll 83.3 -> 81.0).

## Assembly-order changes for the build guide

- Gripper cover: 2 M3x12 go down through the cover bosses into the post nuts (nuts still pushed in from the post +x face before the fingers go on). No finger axle, nyloc or 2 mm key; step title is now "Cover". The XIAO and Vision AI V2 can go in the tray at any time.
- finger_R drops its pin into the floor-side boss area; no bushing step. finger_L and roll horn screws are M2x6 csk.
- Mast corner: 4 M3x12 (2 back, 2 top); holder 2 M3x12 on top; nuts still from the -y face. Tools: 2.5 mm hex key and small screwdrivers only.
- Print-guide notes: mast corner and holder print tilted on the chamfered edge with a brim.
`build-guide/make_assets.py` text and screw mapping were edited to match but NOT regenerated or run through `verify_guide.py`; `guide.json` / `parts.json` assets are stale.

## Not verified / open questions

- Real-world print tests: the overhang tool is a slicer-free approximation; the 45 deg tilt, brims, 0.3 mm pin clearance and the 0.8 mm roof of the pivot bore need a fit coupon print.
- `joint_ranges.py` ran: no new collisions apparent (jaw free -10..60, roll free); upper and fore limits and the fore/yaw hits look like the earlier known limits, but I did not diff against baseline.
- Guide assets, renders and camera checks were not regenerated (forbidden for this task).
- Cover screws assumed aluminium M3x12; steel adds about 0.8 g. Decide?
- Camera board still takes 4 non-M2x6 screws if you buy M2x5 pan; one M2x6 kind (any head) is advised.
- Base agent must apply M3x12 to the tower and clamp (head seat to nut centre 12.4 mm in the block would leave the tip short of the nut: `check_screws` flags it, not mine).
- No packages installed.
