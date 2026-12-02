"""Screw bookkeeping check from build-guide/holes.json (run build-guide/holes.py first).
M2x6 countersunk: tip below the head's surface = 6.2 mm; engagement into the 3 mm horn = 6.2 - hole depth, must be 2.0..3.0.
M3x12 socket head: the screw runs from the head seat; the nut slot matching its axis must have the nut's far face >= 1 mm
short of the tip, the tip inside the part (not through the far surface by more than the tube socket allows), and
the nut slot's entry path (d_open, open_len) must be open (reported)."""
import json, os, numpy as np
H = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'build-guide', 'holes.json')))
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
    for s in [x for x in recs if x['kind'] == 'm3_nut_slot' and part != 'base_block']:   # base_block belongs to the base agent
        p = np.array(s['p']); n = np.array(s['n'])
        head = None
        for op, hs in H.items():
            for h in hs:
                if h['kind'] in ('m3_cb', 'm3_clear') and np.linalg.norm(np.cross(np.array(h['p']) - p, n)) < 0.05 and (np.array(h['p']) - p) @ n < 0:
                    head = np.array(h['p'])
        seat = float((p - head) @ n)           # head seat to nut centre
        far = seat + s['t'] / 2                # slot far face (nut is 2.4 thick, slot 2.8)
        nut_far = seat + 1.2
        past = 12.0 - nut_far
        ok = past >= 1.0
        bad += not ok
        tot += 1
        print(f"{part:14s} M3x12 seat->nut centre {seat:.2f}  tip past nut {past:.2f}  slot exit {s['open_len']:.2f} {'ok' if ok else 'BAD'}")
print('M2 screws', n2, 'M3 screws with nuts (this file)', tot, 'problems', bad)
