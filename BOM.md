# Bill of materials

Common parts only: M2 and M3 screws, M3 hex nuts, 608 skate bearings and 20×20 aluminium tube. There are no heat-set inserts and no grub screws, so you need no soldering iron. Every M3 nut sits in a slot printed into the part: it slides in on its flats and stops centred on the screw, so it needs no holding. The only other screws are the M2.5 horn centre screws that come with the servos. Buy a few spares of every screw and nut.

The build guide (`build-guide/index.html`) places one fastener for every screw hole in the CAD, and `build-guide/verify_guide.py` checks that the guide's totals match this table.

## Bought parts you already have

| Part | Qty |
|---|---|
| Feetech HD1910M servo (with horns and M2.5 centre screws) | 8 |
| Grove Vision AI V2 + XIAO ESP32S3 + OV5647-62 | 1 set |
| MaixSense A010 | 1 |

## Mechanical

| Part | Qty | Where |
|---|---|---|
| M2×6 countersunk | 72 | All servo case and horn screws, one kind: turntable 8, elbow cradle 8, wrist cradle 8, wrist bracket 12, upper arm plates 8, forearm plates 8, gripper frame 8, left finger 4, horn coupler 4, yaw servo case 4 (driven up from under the block) |
| M2×6 any head (self-tappers fine) | 4 | OV5647 camera board |
| M3×12 socket head, steel | 14 | Tower to block 4, mast clamp 2, mast corner 4, A010 holder 2 (the tower and clamp pair follow the base redesign), shoulder spring pins 2 (steel, not aluminium: the spring hook turns on the shank) |
| M3×12 socket head, aluminium (7075) | 18 | Upper arm plates 8, forearm plates 8, gripper cover 2. Aluminium saves weight on the moving arm; snug them gently, as aluminium threads strip under a long key |
| M3 hex nut | 32 | In printed slots: block 6 (tower 4, mast clamp 2), upper arm 8 (spacer 4, elbow cradle 4), forearm 8 (spacer 4, wrist cradle 4), gripper frame 2, mast corner 4, A010 holder 2, spring pins 2 (turntable post 1, elbow cradle fin 1) |
| Shoulder counterbalance spring, extension, music wire | 1 (buy 3 to 5 to choose from) | Ø0.9 wire, Ø15 outside, 42 mm free length inside the hooks, about 17.5 coils, k about 0.13 N/mm, initial tension about 2.1 N. Full spec, the range the three fin holes cover and the trimming steps: `v2_reports/spring.md` |
| M3×30 socket head + M3 nut | 1 | Yaw shaft bolt |
| 608ZZ bearing | 2 | Yaw tower |
| 20×20×1.5 aluminium square tube | 436 mm + 250 mm | Mast and boom. Only the 20 × 20 outside matters: a 1 mm or 2 mm wall, or 2020 extrusion, also fits the printed sockets |
| Stick-on rubber or silicone feet, about Ø20×5 mm | 4 | Under the block |
| Small zip ties | 2 | Camera boards in the gripper tray |

The block needs no screws to the table: it is heavy and sits on the four feet.

The yaw shaft nut is counted in its own row, not in the 32 hex nuts. The right finger turns on a pin printed into it, so there is no finger axle screw.

## Tools

| Tool | For |
|---|---|
| 2.5 mm hex key | M3 socket head screws |
| Small screwdrivers or hex keys | M2 screws |
| Tweezers or needle-nose pliers | Putting the nuts into their slots |
| A square | Zeroing the joints |

A 2.5 mm hex key or a spare M3 screw can push a nut the last bit into a long slot. The block's front slots are 26 mm long.

## Electrical

| Part | Qty |
|---|---|
| 12 V 5 A power adapter + DC jack | 1 |
| Inline fuse holder + 5 A slow-blow fuses | 1 + spares |
| E-stop switch, rated 10 A or more | 1 |
| Buck converter set to 7.2 V, 8 A peak or more | 1 |
| Electrolytic capacitor 2200 µF 16 V | 1 |
| Electrolytic capacitor 470 µF 16 V | 2 |
| USB bus-servo adapter (or USB-UART + 74LVC1G125/126) | 1 |
| Servo hub board with 2.0 mm 3-pin headers | 2–3 |
| 2.0 mm 3-pin servo leads: 100 mm ×2, 200 mm ×3, 300 mm ×2 | 7 |
| Spare 2.0 mm 3-pin housings and crimps | a few |
| Silicone wire, 18, 20 and 22 AWG | about 1 m each |
| 5 V 3 A buck module (camera) | 1 |
| 1 A polyfuse (camera) | 1 |
| SS34 Schottky diode (camera) | 1 |
| U.FL 2.4 GHz antenna for the XIAO | 1 |
| 15-pin FFC for the OV5647, if the stock one is too short | 1 |
| USB-C cables (A010, XIAO) | 2 |
| Heat-shrink, braided sleeve, zip ties | — |

## Printed (PLA, `out/stl`)

| Part | Qty | 30 % infill | 50 % infill |
|---|---|---|---|
| fit_coupon (print first) | 1 | 18 g | 19 g |
| base_block (print solid, 100 %) | 1 | 1767 g | 1767 g |
| tower_upper | 1 | 11 g | 13 g |
| horn_coupler | 1 | 1 g | 1 g |
| yaw_shaft (solid) | 1 | 3 g | 3 g |
| bearing_spacer | 1 | 0.3 g | 0.3 g |
| top_washer | 1 | 0.1 g | 0.1 g |
| turntable | 1 | 18 g | 20 g |
| upper_arm_plate_L / _R | 1 each | 7 g each | 8 g each |
| upper_arm_spacer | 1 | 6 g | 7 g |
| elbow_cradle | 1 | 16 g | 18 g |
| forearm_plate_L / _R | 1 each | 7 g each | 7 g each |
| forearm_spacer | 1 | 6 g | 7 g |
| wrist_cradle | 1 | 14 g | 15 g |
| wrist_bracket | 1 | 13 g | 13 g |
| gripper_frame | 1 | 17 g | 18 g |
| gripper_cover | 1 | 13 g | 13 g |
| finger_L / finger_R | 1 each | 6 g each | 6 g each |
| finger_bushing | 1 | 0.2 g | 0.2 g |
| mast_corner | 1 | 42 g | 49 g |
| a010_holder | 1 | 37 g | 41 g |
| **Total (without the coupon)** | | **2004 g** | **2027 g** |
| Everything except the block | | 237 g | 260 g |

The block alone takes about 1.8 kg of filament, so start it on a full 2 kg spool. The infill columns only change the small parts: the block is printed solid either way. A 50 % gyroid block (about 950 g) also works on the rubber feet if fast 180° swings take at least 1 s; see `NOTES.md`.

Print orientation and supports for each part are in `NOTES.md` ("Print settings") and `out/parts_info.json`.
