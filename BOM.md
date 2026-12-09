# Bill of materials

For the arm in `cad_v4/`. Each link is one printed beam. The servos sit outermost, with their horns pointing inward. The shoulder is direct drive, with no gears. Links are 90 mm and 90 mm, and the wrist folds. The base, yaw stack, gripper, mast and A010 holder are the same parts as before.

Common parts only: M2 and M3 screws, M3 hex nuts, two 608 skate bearings, 20×20 aluminium tube and a little foam tape. There are no heat-set inserts, no grub screws, no gears and no spring, so you need no soldering iron for the mechanics. Every M3 nut sits in a slot printed into the part. There is one M2 screw kind (M2×6 countersunk) and one M3 screw length (M3×12), plus one M3×30 yaw bolt. The only other screws are the M2.5 horn centre screws that come with the servos. Buy a few spares of every screw and nut.

Not checked against the old build guide: `build-guide/` still describes the geared arm, and `build-guide/verify_guide.py` will report that this list no longer matches it.

## Bought parts you already have

| Part | Qty |
|---|---|
| Feetech HD1910M servo (with horns and M2.5 centre screws) | 8: yaw 1, shoulder 2, elbow 2, wrist pitch 1, wrist roll 1, gripper 1 |
| Grove Vision AI V2 + XIAO ESP32S3 + OV5647-62 | 1 set |
| MaixSense A010 | 1 |
| Your PC (runs everything over three USB cables: servo adapter, A010, XIAO) | 1 |

## Mechanical

| Part | Qty | Where |
|---|---|---|
| M2×6 countersunk | 58 | Shoulder horns into the upper arm's hub 8 (4 per horn). Shoulder servo cases to the turntable's posts 4 (2 per servo). Elbow servo cases to the upper arm's posts 4 (2 per servo). Elbow horns into the forearm's hub 8. Wrist pitch case to the forearm's post 2. Wrist pitch horn into the wrist bracket 4. Wrist roll case to the wrist bracket 4. Gripper frame 8. Left finger 4. Yaw hub 4. Yaw servo case 4 (driven up from under the base). OV5647 camera board 4 (cutting its own thread in the printed mount) |
| M3×12 socket head, steel | 12 | Tower to base 4, mast clamp 2, mast corner 4, A010 holder 2 |
| M3×12 socket head, steel or aluminium | 2 | Gripper cover. Aluminium saves 2 g on the hand; snug it gently |
| M3 hex nut | 14 | In printed slots: base 6 (tower 4, mast clamp 2), gripper frame 2, mast corner 4, A010 holder 2 |
| M3×30 socket head, steel | 1 | Yaw shaft bolt |
| Yaw shaft nut (M3 hex) | 1 | In the hex pocket in the bottom of the yaw shaft, for the yaw bolt |
| 608ZZ bearing | 2 | Yaw tower |
| 20×20×1.5 aluminium square tube | 436 mm + 250 mm | Mast and boom. Only the 20 × 20 outside matters: a 1 or 2 mm wall, or 2020 extrusion, also fits |
| Double-sided foam mounting tape, 1 mm thick | about 0.5 m of 25 mm wide (buy 1 m) | Six pads under the base, 98 cm² in all. Buy tape rated at least 5 N/cm² pull-off and 10 N/cm² shear, or screw the base down through its 6 holes instead |
| Small zip ties | 2 | Camera boards in the gripper tray |

To buy: a 100-pack of M2×6 countersunk, and about 20 each of M3×12 and M3 nuts, covers everything with spares.

The wrist bracket turns on a pin printed into it on the side opposite the wrist servo, and the right finger turns on its own printed pin, so neither needs an axle screw. Each shoulder, elbow and wrist pitch servo is held by 2 of its 4 horn-side case screws, the two farther from the horn, through a printed post. The two next to the horn sit under the hub and stay empty.

## Tools

| Tool | For |
|---|---|
| 2.5 mm hex key | M3 socket head screws |
| Small screwdriver or hex key for M2 countersunk | M2 screws. The horn screws are reached through the slot at the back of each hub |
| Tweezers or needle-nose pliers | Putting the nuts into their slots |
| A square | Zeroing the joints. Both shoulder servos turn one hub, and so do both elbow servos: zero each pair together, so they do not fight each other |
| Two stacks of books or boxes about 70 mm high | Lifting the base for the yaw servo screws |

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

Power: all servos run at 7.2 V. In the simulation the gripper draws about 1 A while it holds a block, and the shoulder pair is the hardest-working joint (84 % of its rated torque with a 50 g load straight out). Check the 7.2 V under load if a joint buzzes.

## Printed (PLA)

Ready-to-print plates are in `print_ready_v4/` (seven FlashPrint `.fpp` projects, already placed and oriented; set your own print settings). Single parts are in `print_ready_v4/parts_by_plate/`.

| Plate | Part | Qty | 30 % infill | 50 % infill |
|---|---|---|---|---|
| 1 | fit_coupon (print first) | 1 | 21 g | 22 g |
| 2 | horn_coupler (yaw hub, solid) | 1 | 3.0 g | 3.0 g |
| 2 | yaw_cross (solid) | 1 | 0.9 g | 0.9 g |
| 2 | yaw_shaft (solid) | 1 | 3.8 g | 3.8 g |
| 2 | bearing_spacer | 1 | 0.3 g | 0.3 g |
| 2 | top_washer | 1 | 0.1 g | 0.1 g |
| 2 | wrist_bracket (wrist horn hub, printed pivot pin, roll servo plate) | 1 | 11 g | 12 g |
| 3 | tower_upper | 1 | 19 g | 19 g |
| 3 | turntable (plate and two posts for the shoulder servos) | 1 | 24 g | 29 g |
| 3 | upper_arm (one beam: shoulder hub, elbow posts) | 1 | 22 g | 26 g |
| 3 | forearm (one beam: elbow hub, wrist post, pivot bore) | 1 | 24 g | 28 g |
| 4 | gripper_frame | 1 | 17 g | 18 g |
| 4 | gripper_cover | 1 | 13 g | 14 g |
| 4 | finger_L / finger_R | 1 each | 6 g each | 6 g each |
| 5 | mast_corner | 1 | 41 g | 50 g |
| 6 | a010_holder | 1 | 32 g | 38 g |
| 7 | base_block (print solid, 100 %) | 1 | 507 g | 507 g |
| | **Total (without the coupon)** | | **729 g** | **759 g** |
| | Everything except the base | | 222 g | 252 g |

Filament: one 1 kg spool is enough (about 780 g with the coupon at 50 % infill). The base is printed solid either way. The upper arm and forearm print lying flat, which keeps the layers along the beam; their diamond-shaped holes need no supports.

## Servo test stand (optional, one servo, before you build the arm)

Printed in PLA, `out/stl`, about 36 g in all, no supports. Not in the totals above. Guide: `practice/SERVO_TEST_STAND.md`.

| Part | Qty | 30 % infill | 50 % infill |
|---|---|---|---|
| stand_base | 1 | 26.3 g | 26.3 g |
| stand_lever | 1 | 7.5 g | 8.1 g |
| stand_gauge (axis check) | 1 | 1.7 g | 1.7 g |

Hardware: 8 to 12 M2×6 countersunk from the spares, and about 65 cm² of the same foam tape. The servo, its horns, the servo power and the USB adapter are the arm's own.
