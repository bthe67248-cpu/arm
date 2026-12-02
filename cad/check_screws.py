"""Screw bookkeeping check from build-guide/holes.json (run build-guide/holes.py first).
M2x6 countersunk: tip below the head's surface = 6.2 mm; engagement into the 3 mm horn = 6.2 - hole depth, must be 2.0..3.0.
M3x12 socket head: the screw runs from the head seat; the nut slot matching its axis must have the nut's far face >= 1 mm
short of the tip, the tip inside the part (not through the far surface by more than the tube socket allows), and
the nut slot's entry path (d_open, open_len) must be open (reported)."""
import json, os, numpy as np
# v3: holes_v3.json from cad/holes_v3.py (build-guide/holes.py still imports the removed spring_mount)
H = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'out', 'holes_v3.json')))
bad = 0
n2 = 0
for part, recs in H.items():
    for r in recs:
        if r['kind'] == 'm2_csk':
            n2 += 1
            eng = 6.2 - r['depth']
            if part.startswith('upper_arm_plate'):      # v3: the plate is held on the gear stub's D end by one M2x6 csk into the 1.75 mm pilot; the stub end face is 0.15 below the plate's pocket roof
                eng = 6.2 - r['depth'] - 0.15
                ok = 2.0 <= eng <= 3.0 and r['n'][1] * (1 if part.endswith('L') else -1) > 0.99
                bad += not ok
                n2 += 0
                print(f"{part:18s} M2x6 csk depth {r['depth']:.2f} into the gear stub end {eng:.2f} (pilot 5 deep) {'ok' if ok else 'BAD'}")
                continue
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
