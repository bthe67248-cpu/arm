# Bill of materials

Common parts only: M2 and M3 screws, M3 hex nuts, 608 skate bearings, 20×20 aluminium tube and a little foam tape. There are no heat-set inserts and no grub screws, so you need no soldering iron. Every M3 nut sits in a slot printed into the part: it slides in on its flats and stops centred on the screw, so it needs no holding. The only other screws are the M2.5 horn centre screws that come with the servos. There is one M2 screw kind (M2×6 countersunk) and one M3 screw length (M3×12; the M3×30 yaw bolt and the two M3×30 pinion core screws are the exception). There is no spring: the shoulder is a printed 2:1 spur gear (see `v3_reports/shoulder.md`). Buy a few spares of every screw and nut.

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
| M2×6 countersunk | 72 | Every servo case, horn, plate and camera screw, one kind: turntable 8 (shoulder servo cases), elbow cradle 8, wrist cradle 8, wrist bracket 12, forearm plates 8, gripper frame 8, left finger 4, yaw hub 4, shoulder Oldham hubs 4 (2 per hub), yaw servo case 4 (driven up from under the base), OV5647 camera board 4 (head on the board, cutting its own thread in the printed mount) |
| M3×12 socket head, steel | 16 | Tower to base 4, mast clamp 2, mast corner 4, A010 holder 2, shoulder cheeks 4 (2 per cheek, vertical, into the beam on the turntable) |
| M3×12 socket head, aluminium (7075) | 18 | Upper arm plates 8, forearm plates 8, gripper cover 2. Aluminium saves weight on the moving arm; snug them gently, as aluminium threads strip under a long key |
| M3 hex nut | 36 | In printed slots: base 6 (tower 4, mast clamp 2), upper arm 8 (spacer 4, elbow cradle 4), forearm 8 (spacer 4, wrist cradle 4), gripper frame 2, mast corner 4, A010 holder 2, shoulder cheeks 4 (turntable rear beam, slid in from the outer side), shoulder pinions 2 (hex pocket under the pinion's Oldham channel, dropped in through the round access hole in the channel before the screw) |
| M3×30 socket head, steel | 3 | Yaw shaft bolt 1; one in each shoulder pinion, head on the journal end (through the cheek's end wall), its nut is one of the 36 above (hex pocket in the pinion): clamps the layers of the journal and steels it, snug not tight (about 0.15 N·m) |
| Yaw shaft nut (M3 hex) | 1 | In the hex pocket in the bottom of the yaw shaft, for the M3×30 yaw bolt. Not one of the 36 slot nuts |
| 608ZZ bearing | 8 | Yaw tower 2, shoulder pinion journals 4 (2 per cheek), upper arm plate hubs 2 (1 per plate) |
| 20×20×1.5 aluminium square tube | 436 mm + 250 mm | Mast and boom. Only the 20 × 20 outside matters: a 1 mm or 2 mm wall, or 2020 extrusion, also fits the printed sockets |
| Double-sided foam mounting tape, 1 mm thick | 6 | Six pads cut from it, 98 cm² in all (about 0.5 m of 25 mm wide tape, buy 1 m): under the base, see below |
| Small zip ties | 2 | Camera boards in the gripper tray |

The base weighs only 510 g, so it is held to the desk by the foam tape (no feet, nothing under it but the pads). Pad sizes and places are in `TAPE_PADS` in `cad/params.py` and in guide step 5: two 40×39 mm at the rear corners, one 46×68 mm under the core, two 38×36 mm at the nose, one 43×20 mm under the mast column. Buy tape that states at least 5 N/cm² pull-off (tension) and 10 N/cm² shear, on a smooth hard desk; the analysis assumed those values and the margin with these pads is about 10×. If no tape states them, test a strip with a luggage scale, or skip the tape and screw the base down through its 6 holes (6 wood screws, M4 or No. 6, long enough for your desk, not in the table) or clamp the rear bar and the nose rim. With no tape, set `TAPE_T = 0` in `params.py` if you rebuild (the shoulder is then 1 mm lower).

The yaw shaft nut has its own row, not one of the 36 hex nuts. The right finger turns on a pin printed into it, so there is no finger axle screw.

## Tools

| Tool | For |
|---|---|
| 2.5 mm hex key | M3 socket head screws |
| Small screwdrivers or hex keys | M2 screws |
| Tweezers or needle-nose pliers | Putting the nuts into their slots |
| A square | Zeroing the joints |
| Two stacks of books or boxes about 70 mm high | Lifting the base for the yaw servo screws (guide step 4) |

A 2.5 mm hex key or a spare M3 screw can push a nut the last bit into a long slot. The base's front tower slots are 26 mm long.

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
| fit_coupon (print first) | 1 | 21 g | 22 g |
| base_block (print solid, 100 %) | 1 | 507 g | 507 g |
| tower_upper | 1 | 19 g | 19 g |
| horn_coupler (yaw hub: disc and two tooth pairs, solid) | 1 | 3 g | 3 g |
| yaw_cross (yaw coupler floating cross disc, solid) | 1 | 0.9 g | 0.9 g |
| yaw_shaft (solid; flange with two tooth pairs) | 1 | 3.8 g | 3.8 g |
| bearing_spacer | 1 | 0.3 g | 0.3 g |
| top_washer | 1 | 0.1 g | 0.1 g |
| turntable (cradle walls, reinforced rear beam, nut slots, key grooves) | 1 | 48 g | 57 g |
| shoulder_cheek_L / _R (bearing block, pin, flange) | 1 each | 20 g each | 24 g each |
| pinion_L / _R (16T, shifted +0.3, journal, Oldham pocket and channel) | 1 each | 5.8 g each | 5.8 g each |
| shoulder_coupler_L / _R (Oldham hub on the horn) | 1 each | 1.7 g each | 1.7 g each |
| shoulder_oldham_L / _R (Oldham floating disc, prints on its rim) | 1 each | 2.2 g each | 2.2 g each |
| upper_arm_plate_L / _R (with the 32T sector) | 1 each | 17 g each | 20 g each |
| upper_arm_spacer | 1 | 6 g | 7 g |
| elbow_cradle | 1 | 16 g | 18 g |
| forearm_plate_L / _R | 1 each | 7 g each | 7 g each |
| forearm_spacer | 1 | 6 g | 7 g |
| wrist_cradle | 1 | 14 g | 16 g |
| wrist_bracket | 1 | 13 g | 13 g |
| gripper_frame | 1 | 17 g | 18 g |
| gripper_cover | 1 | 13 g | 14 g |
| finger_L / finger_R | 1 each | 6 g each | 6 g each |
| mast_corner | 1 | 41 g | 50 g |
| a010_holder | 1 | 32 g | 38 g |
| **Total (without the coupon)** | | **859 g** | **903 g** |
| Everything except the base | | 352 g | 397 g |

Filament: one 1 kg spool is enough. The whole print is about 903 g at 50 % infill (925 g with the fit coupon; the limit set for v3 is 950 g). The infill columns only change the small parts: the base is printed solid (100 %) either way. The Oldham discs and hubs, the pinions and the yaw coupler parts are printed solid. All parts print without supports, with one exception: the yaw shaft's flange ceiling is a 20 mm bridge over the tooth pockets (`cad/check_print.py` flags it; print with bridging settings, see NOTES.md).

Print orientation for each part is in `NOTES.md` ("Print settings") and `out/parts_info.json`.

## Assembly aid: the timing rest (print two, not part of the arm)

Two identical clips, printed in PLA, `out/stl/timing_rest.stl`, about 3.3 g each at 30 % infill (3.5 g at 50 %), 6.6 g for the pair, no supports (they print on their side). They hold the upper arm at its 42.5 degree timing pose on the turntable while the cheeks go on (guide steps 20 to 26) and come off again in step 27 ("Raise the arm"). They are NOT in the arm's totals above, and nothing in the finished robot uses them. Details: `cad/timing_rest.py`, `out/rest_parts_info.json`, checks in `cad/check_timing_rest.py`. No hardware.

| Part | Qty | 30 % infill | 50 % infill |
|---|---|---|---|
| timing_rest (C-clip on the turntable's front edge with a V-notch for the upper-arm spacer's lower rear corner; assembly aid) | 2 | 3.3 g each | 3.5 g each |

## Servo test stand (optional, one servo, before you build the arm)

Printed in PLA, `out/stl`, about 35.5 g in all at 30 % infill (36.1 g at 50 %), no supports. These parts are NOT in the arm's totals above. Guide: `practice/SERVO_TEST_STAND.md`.

| Part | Qty | 30 % infill | 50 % infill |
|---|---|---|---|
| stand_base | 1 | 26.3 g | 26.3 g |
| stand_lever | 1 | 7.5 g | 8.1 g |
| stand_gauge (axis check) | 1 | 1.7 g | 1.7 g |

Hardware: only kinds that are already in this list. M2×6 countersunk: 8, or 12 if you use both walls (4 or 8 into the servo's case, 4 into the horn for the lever; take them from the spare ones). Foam mounting tape, 1 mm: about 65 cm² (26 cm of the 25 mm wide tape, from the same 1 m roll as above): three pads under the stand. The servo, its horns and its M2.5 centre screw, the servo power and the USB adapter are the same ones as the arm's.

Not in this BOM and needed only for the test (things most homes have, nothing to buy): a kitchen scale that reads to 1 g, a caliper, a bit of string, a known weight of 100 g to 1 kg (a water bottle works if you weigh it on the scale), a ruler, a pen and the printed measurement sheet.
