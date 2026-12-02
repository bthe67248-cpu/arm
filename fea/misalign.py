"""Shoulder servo-to-pinion axis misalignment: stack-up Monte-Carlo plus a dog-coupler contact model.

Offset d = (dx, dz) between the servo horn axis and the pinion axis (parallel axes, the dogs sit 35 mm from the cheek/beam tongue).
Sources (mm, 1 sigma unless noted), all printed-part tolerances:
  cheek yaw in the beam groove: gap total 2*clear + N(0, 0.07) (printed groove/tongue), tilt = U(-gap, gap)/L_tongue, radial offset at the dog plane = tilt * lever
  cheek x slack U(-gap/2, gap/2); servo case screw holes / csk clearance N(0, 0.08) per axis; horn spline + horn axis position N(0, 0.05) per axis;
  pinion bearing seat (608 in the printed pocket, 0.1 clearance by design) U(+-0.05) per axis; coupler centring on the horn N(0, 0.03).
Dog contact: 4 dogs at 90 deg, tangential gap g per side; the offset moves each dog's wall by d.t_i (opposite dogs: gap g -/+ d.t_i), dog tangential stiffness
k_dog from the coupler FEA (results/sh_coupler.json). Torque T share by f_i = k max(0, u - gap_i); radial force on the servo shaft F = |sum f_i t_i|.
    python misalign.py
"""
import json, math, os
import numpy as np
import fe            # puts cad/ on sys.path
import shoulder as SH
from params import SH_KEY, SH_Y

rng = np.random.default_rng(1)
N = 200000
RM = 0.5 * (SH.DOG_R[0] + SH.DOG_R[1])
G = SH.DOG_CLEAR
K_DOG = 2570.0
T_HOLD, T_STALL = 440.0, 1180.0
LEV = 57.0 - 0.5 * (SH_Y['cpl_in'] + SH_Y['cpl_in'] + SH_Y['cpl_t'])     # tongue mid-length to the coupler plane (mm)
L_T = 16.0


def sample(clear, n=N):
    gap = np.maximum(2 * clear + rng.normal(0, 0.07, n), 0.0)
    tilt = rng.uniform(-gap, gap, n) / L_T
    cx = tilt * LEV + rng.uniform(-gap / 2, gap / 2, n)
    d = np.zeros((n, 2))
    ang = rng.uniform(0, 2 * np.pi, n)                                  # direction of the yaw-induced offset in the dog plane: along x (tongue is a y-axis key)
    d[:, 0] += cx
    d += rng.normal(0, 0.08, (n, 2))                                    # servo case screws / csk clearance
    d += rng.normal(0, 0.05, (n, 2))                                    # horn spline + axis position
    d += rng.uniform(-0.05, 0.05, (n, 2))                               # bearing seat
    d += rng.normal(0, 0.03, (n, 2))
    return d


def dog_forces(d, theta, T, g=G, k=K_DOG):
    n = len(d)
    a = np.radians([0, 90, 180, 270])[None, :] + theta[:, None]
    t = np.stack([-np.sin(a), np.cos(a)], -1)                           # (n,4,2) dog tangents
    gap = g - np.einsum('nj,nkj->nk', d, t)
    gap = np.maximum(gap, 0.0)                                           # negative gap = pre-interference, dog loaded by the offset alone (floor 0: slight clearance-free)
    lo = np.full(n, -0.3); hi = np.full(n, 3.0)
    for _ in range(50):
        u = 0.5 * (lo + hi)
        f = k * np.maximum(0, u[:, None] - gap)
        tq = f.sum(1) * RM
        big = tq > T
        hi = np.where(big, u, hi); lo = np.where(big, lo, u)
    f = k * np.maximum(0, (0.5 * (lo + hi))[:, None] - gap)
    F = np.linalg.norm(np.einsum('nk,nkj->nj', f, t), axis=1)
    return f, F


def run(clear, g=G):
    d = sample(clear)
    th = rng.uniform(0, math.radians(230), len(d))
    out = dict(clear=clear, g=g, d_abs_mm=dict(mean=float(np.hypot(*d.T).mean()), p95=float(np.percentile(np.hypot(*d.T), 95)),
                                              p99=float(np.percentile(np.hypot(*d.T), 99)), worst=float(np.hypot(*d.T).max())))
    for nm, T in (('hold', T_HOLD), ('stall', T_STALL)):
        f, F = dog_forces(d, th, T, g)
        f4 = T / (4 * RM)
        out[nm] = dict(fmax_over_even_p50=float(np.median(f.max(1) / f4)), fmax_over_even_p95=float(np.percentile(f.max(1) / f4, 95)),
                       fmax_over_even_p99=float(np.percentile(f.max(1) / f4, 99)),
                       F_radial_N_p50=float(np.median(F)), F_radial_N_p95=float(np.percentile(F, 95)), F_radial_N_p99=float(np.percentile(F, 99)),
                       F_radial_N_max=float(F.max()), frac_ndogs_le2=float(((f > 1e-9).sum(1) <= 2).mean()),
                       frac_fmax_gt_2x=float((f.max(1) > 2 * f4).mean()))
    return out


if __name__ == '__main__':
    res = {}
    for c in (0.10, 0.05):
        res[f'clear_{c}'] = run(c)
    res['clear_0.05_dogclear_0.20'] = run(0.05, 0.20)
    res['lever_mm'] = LEV
    json.dump(res, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results', 'sh_misalign.json'), 'w'), indent=1)
    print(json.dumps(res, indent=1))
