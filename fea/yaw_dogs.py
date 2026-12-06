"""Yaw drive coupler (in-plane Oldham, cross disc between the horn hub and the shaft flange): how much axis offset can it take, and what lash does it add?
The v2 two-dog coupler needed a tangential offset below its 0.14 mm gap to share the torque; 79 % of sampled builds were over that (results/yaw_dogs_v2.json), so one dog carried the whole
stall torque (181 N on a 6 mm dog, yaw shaft stall SF 1.4 < 1.5).  The cross disc takes any offset up to +-stroke in BOTH axes and keeps the load on a couple, whatever the offset.
Axis offset d = (dx, dy) between the yaw servo horn axis and the yaw shaft axis, stack-up of the printed fits of THIS drive line (mm, 1 sigma unless noted):
  yaw servo case screws in the base block (csk M2, clearance) N(0, 0.08) per axis; horn spline + axis position N(0, 0.05); base block servo seat U(+-0.10);
  tower on the base block (4 M3 columns in 0.2 mm clearance holes) U(+-0.10); two 608 seats in the tower housing (0.1 clearance by design) U(+-0.05) each (counted twice);
  shaft journal in the bearing bore U(+-0.02); coupler centring on the horn N(0, 0.03).
    python yaw_dogs.py   -> results/yaw_dogs.json
"""
import json, math, os
import numpy as np
import fe
from params import COUPLER, YAWO

rng = np.random.default_rng(3)
N = 2000000


def sample(n=N):
    d = np.zeros((n, 2))
    d += rng.normal(0, 0.08, (n, 2)); d += rng.normal(0, 0.05, (n, 2)); d += rng.uniform(-0.10, 0.10, (n, 2)); d += rng.uniform(-0.10, 0.10, (n, 2))
    d += rng.uniform(-0.05, 0.05, (n, 2)) + rng.uniform(-0.05, 0.05, (n, 2)); d += rng.uniform(-0.02, 0.02, (n, 2)); d += rng.normal(0, 0.03, (n, 2))
    return d


if __name__ == '__main__':
    d = sample(); m = np.abs(d).max(1); r = np.hypot(*d.T)
    st = YAWO['stroke']
    gap_side = YAWO['clear']                                   # tangential clearance per side at a tooth pair (stub 5.4 in a 5.6 slot)
    x0 = COUPLER['tooth_x'][0]; x1 = YAWO['stub_r'] - st; xc = 0.5 * (x0 + x1)   # contact lever arm at the shortest engagement the offset allows
    lash_if = math.degrees(2 * gap_side / xc)                  # one interface: the stub crosses the whole slot clearance 2 x 0.10 before the opposite tooth takes the couple... see report
    out = dict(stroke_mm=st, d_abs_p99=float(np.percentile(r, 99)), d_axis_p999=float(np.percentile(m, 99.9)), d_axis_p9999=float(np.percentile(m, 99.99)),
               frac_axis_offset_over_stroke=float((m > st).mean()), frac_axis_offset_over_0p4=float((m > 0.4).mean()),
               lever_mm=xc, lash_interface_deg=lash_if, lash_total_deg=2 * lash_if, lash_tcp_mm_at_335=math.radians(2 * lash_if) * 335.0,
               v2_two_dog=dict(g_mm=0.1413716694115407, frac_one_dog=0.7949175, lash_deg=math.degrees(2 * 0.1413716694115407 / 8.1), note='previous coupler, from the same offset sampling (400 000 builds)'))
    json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results', 'yaw_dogs.json'), 'w'), indent=1)
    print(json.dumps(out, indent=1))
