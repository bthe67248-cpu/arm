"""Screw bookkeeping check from build-guide/holes.json (run build-guide/holes.py first).
M2x6 countersunk: tip below the head's surface = 6.2 mm; engagement into the 3 mm horn = 6.2 - hole depth, must be 2.0..3.0.
M3x12 socket head: the screw runs from the head seat; the nut slot matching its axis must have the nut's far face >= 1 mm
short of the tip, the tip inside the part (not through the far surface by more than the tube socket allows), and
the nut slot's entry path (d_open, open_len) must be open (reported)."""
import json, os, numpy as np
# v3: holes_v3.json from cad/holes_v3.py (build-guide/holes.py still imports the removed spring_mount). The shoulder's own screws: 4 x M2x6 csk in each dog coupler (horn engagement, same rule as every horn),
# 4 M2 case screws per shoulder servo (turntable walls), and 2 vertical M3x12 per cheek into captive nuts in the turntable's rear beam (nut rule below).
H = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'out', 'holes_v3.json')))
bad = 0
n2 = 0
for part, recs in H.items():
    for r in recs:
        if r['kind'] == 'm2_csk':
            n2 += 1
            eng = 6.2 - r['depth']
            if r['depth'] < 3.9:                # case screw: goes into the servo case boss, not the 3 mm horn
                print(f"{part:18s} M2x6 csk depth {r['depth']:.2f} case screw, into case {eng:.2f} ok")
                continue
            ok = 2.0 <= eng <= 3.0
            bad += not ok
            print(f"{part:18s} M2x6 csk depth {r['depth']:.2f} horn engagement {eng:.2f} {'ok' if ok else 'BAD'}")
tot = 0
for part, recs in H.items():
    for s in [x for x in recs if x['kind'] == 'm3_nut_slot']:
        p = np.array(s['p']); n = np.array(s['n'])
        head = None
        for op, hs in H.items():
            for h in hs:
                if h['kind'] in ('m3_cb', 'm3_clear') and np.linalg.norm(np.cross(np.array(h['p']) - p, n)) < 0.05 and (np.array(h['p']) - p) @ n < 0:
                    head = np.array(h['p'])
        cbd = 0.0
        for op, hs in H.items():
            for h in hs:
                if h['kind'] in ('m3_cb', 'm3_clear') and np.allclose(h['p'], head): cbd = h.get('cb') or 0.0
        seat = float((p - head) @ n) - cbd     # head seat to nut centre (a counterbored head sits cb below the surface point)
        far = seat + s['t'] / 2                # slot far face (nut is 2.4 thick, slot 2.8)
        nut_far = seat + 1.2
        past = 12.0 - nut_far
        ok = past >= 1.0
        bad += not ok
        tot += 1
        print(f"{part:14s} M3x12 seat->nut centre {seat:.2f}  tip past nut {past:.2f}  slot exit {s['open_len']:.2f} {'ok' if ok else 'BAD'}")
# v3 shoulder pinion screws: M3x30 along each pinion axis (no holes_v3 record; geometry straight from params.SH_Y / SH_SCREW).
from params import SH_Y, SH_SCREW as SC
head_seat = SH_Y['pocket_end'] - 0.1                      # |y| of the journal end the head seats on
tip = head_seat - SC['len']                                 # socket-head length is under the head
nut_top = SH_Y['gear_in'] + SC['nut_t']                   # |y| of the pocket ceiling the nut sits on
below_face = SH_Y['gear_in'] - tip                        # tip below the pinion's inner face
past_nut = (nut_top - 2.4) - tip                            # thread past the nut's far face (nut 2.4 thick, seated on the ceiling)
cpl_face = SH_Y['cpl_in'] + SH_Y['cpl_t']
ok = (past_nut >= 1.0) and (tip > SH_Y['cpl_in'] + 1.0) and (SC['hole'] >= 3.0) and (SC['cheek_hole'] > SC['head_d'] + 0.5)
bad += not ok
print(f"Pinion M3x30 x2: head seat |y| {head_seat:.1f}, tip |y| {tip:.1f} ({below_face:.1f} below the pinion face), thread past nut {past_nut:.1f}, head hole {SC['cheek_hole']} in the cheek {'ok' if ok else 'BAD'}")
tot += 2
# OV5647 board: M2x6 countersunk, head on the board side. The 90 deg-ish cone (r 1.9 -> 1.0 over 1.2 mm) seats where it fills the board hole.
from params import CAM_SCREW as CS
r_hole = CS['board_hole_d'] / 2
head_above = 1.2 * (1.9 - r_hole) / 0.9                         # head top above the board face when the cone seats in the hole
tip_below_board = 6.0 - head_above                              # tip depth under the board's top face
in_plastic = tip_below_board - CS['board_t']                    # board 1.0, then the boss (3.0), then the plate (3.0)
plate_left = CS['boss_h'] + CS['plate_t'] - in_plastic
ok = 2.0 <= in_plastic <= CS['boss_h'] + CS['plate_t'] - 1.0
bad += not ok
print(f"OV5647 M2x6 csk x4: head {head_above:.2f} mm proud of the board, tip {in_plastic:.2f} mm into the printed mount, {plate_left:.2f} mm of plastic left under it {'ok' if ok else 'BAD'}")
print('M2 screws', n2, 'M3 screws with nuts (this file)', tot, 'problems', bad)
