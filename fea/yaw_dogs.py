"""Yaw drive: the v2 horn coupler (two opposite dogs, 44 deg wide) in the yaw shaft's two notches (46 deg wide): is the torque shared by the two dogs?
Axis offset d = (dx, dy) between the yaw servo horn axis and the yaw shaft axis, stack-up of the printed fits of THIS drive line (mm, 1 sigma unless noted):
  yaw servo case screws in the base block (csk M2, clearance) N(0, 0.08) per axis; horn spline + axis position N(0, 0.05); base block servo seat U(+-0.10);
  tower on the base block (4 M3 columns in 0.2 mm clearance holes) U(+-0.10); two 608 seats in the tower housing (0.1 clearance by design) U(+-0.05) each (counted twice);
  shaft journal in the bearing bore U(+-0.02); coupler centring on the horn N(0, 0.03).
The offset moves the dogs' walls along the tangent t_i at the dog: opposite dogs have opposite tangents, so the gaps become g - d.t and g + d.t.
Dog gap g = rm * (23 - 22) deg = 0.141 mm per side.  k_dog = tangential stiffness of a dog (N/mm), 2570 from the v3 first-pass coupler FEA (same 4 mm dog height, results/sh_coupler.json).
    python yaw_dogs.py   -> results/yaw_dogs.json
"""
import json, math, os
import numpy as np
import fe
from params import COUPLER

rng = np.random.default_rng(3)
N = 400000
RM = 0.5 * (COUPLER['dog_r'][0] + COUPLER['dog_r'][1])
G = RM * math.radians(23.0 - COUPLER['dog_half_deg'])
K = 2570.0
STALL = 1470.0


def sample(n=N):
    d = np.zeros((n, 2))
    d += rng.normal(0, 0.08, (n, 2)); d += rng.normal(0, 0.05, (n, 2)); d += rng.uniform(-0.10, 0.10, (n, 2)); d += rng.uniform(-0.10, 0.10, (n, 2))
    d += rng.uniform(-0.05, 0.05, (n, 2)) + rng.uniform(-0.05, 0.05, (n, 2)); d += rng.uniform(-0.02, 0.02, (n, 2)); d += rng.normal(0, 0.03, (n, 2))
    return d


def shares(d, theta, T, g=G, k=K):
    a = np.radians([45.0, 225.0])[None, :] + theta[:, None]
    t = np.stack([-np.sin(a), np.cos(a)], -1)
    gap = np.maximum(g - np.einsum('nj,nkj->nk', d, t), 0.0)
    lo = np.full(len(d), -0.3); hi = np.full(len(d), 3.0)
    for _ in range(60):
        u = 0.5 * (lo + hi)
        big = (k * np.maximum(0, u[:, None] - gap)).sum(1) * RM > T
        hi = np.where(big, u, hi); lo = np.where(big, lo, u)
    f = k * np.maximum(0, (0.5 * (lo + hi))[:, None] - gap)
    return f


if __name__ == '__main__':
    d = sample()
    th = rng.uniform(0, 2 * math.pi, len(d)) * 0.0          # the coupler turns with the shaft: the contact geometry is fixed in the rotating frame; the direction of d relative to the dogs is random:
    ang = rng.uniform(0, 2 * math.pi, len(d)); R = np.stack([np.cos(ang), np.sin(ang)], -1)
    dd = np.hypot(*d.T)[:, None] * R                          # isotropic offset direction (the yaw turns through 360 deg)
    f = shares(dd, th, STALL)
    mx = f.max(1) / f.sum(1)
    out = dict(g_mm=G, rm=RM, d_abs=dict(mean=float(np.hypot(*d.T).mean()), p95=float(np.percentile(np.hypot(*d.T), 95)), p99=float(np.percentile(np.hypot(*d.T), 99))),
               frac_one_dog=float(((f > 1e-9).sum(1) <= 1).mean()), frac_max_share_gt_0p75=float((mx > 0.75).mean()),
               share_p50=float(np.median(mx)), share_p95=float(np.percentile(mx, 95)), tangential_offset_gt_gap=float((np.abs(np.einsum('nj,nj->n', dd, np.stack([-np.sin(np.radians(45.0)) * np.ones(len(dd)), np.cos(np.radians(45.0)) * np.ones(len(dd))], -1))) > G).mean()))
    json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results', 'yaw_dogs.json'), 'w'), indent=1)
    print(json.dumps(out, indent=1))
