"""Which fin hole to use for a given kit spring. Post hole fixed (A), fin holes B0..B2 (cad/params.py).
A spring is described by k (N/mm) and F0eff = F0 + k (42 - Lf): its initial tension corrected to a 42 mm free length (hook inner length Lf), so that
F = F0eff + k (L - 45) for the pin centre distance L (mm).  Pick the hole with the lowest worst shoulder demand at 100 g subject to
  F_max <= 16 N (14 N at hole B0) (design load of the post and fin, FEA in v2_reports/spring.md) and L_min >= Lf + 3.5 (hooks never slack: L_min of the hole, with Lf <= 42 so Lf + 3.5 <= 45.5).
Writes results_spring_table.json."""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from spring_opt import *
from params import SPRING_A_HOLES, SPRING_B_HOLES, SPRING, SPRING_PIN_D

FCAP, LF_REF = 16.0, 42.0
FCAP_HOLE = [14.0, 16.0, 16.0]      # B0 has the longest fin lever: FEA across-layer stress 0.29 MPa/N at the fin root against 4.4 MPa sustained, so 14 N (SF 1.1); B1 0.23 MPa/N, B2 0.15 MPa/N
KS = [0.10, 0.12, 0.13, 0.14, 0.16, 0.18]
F0S = [1.0, 1.5, 2.0, 2.5, 3.0]


def evaluate(env, k, F0eff, ia=0, ib=0, Lf=LF_REF):
    A, B = SPRING_A_HOLES[ia], SPRING_B_HOLES[ib]
    Fb = F0eff - k * (LF_REF + SPRING_PIN_D)
    tau, L, F, _, _ = spring_eval(A, B, k, Fb)
    w = env.worst(tau)
    return dict(worst_0_50_100g=[round(float(x), 3) for x in w], Fmax=round(float(F.max()), 1), Fmin=round(float(F.min()), 1),
                L_min=round(float(L.min()), 1), L_max=round(float(L.max()), 1), ok=bool(F.max() <= FCAP_HOLE[ib] and L.min() >= LF_REF + SPRING_PIN_D + 0.5))


def table(env=None):
    env = env or Env()
    rows = []
    for k in KS:
        for F0 in F0S:
            opts = [evaluate(env, k, F0, 0, ib) for ib in range(len(SPRING_B_HOLES))]
            ok = [i for i, o in enumerate(opts) if o['ok']]
            best = min(ok, key=lambda i: (opts[i]['worst_0_50_100g'][2], opts[i]['worst_0_50_100g'][1])) if ok else None
            rows.append(dict(k=k, F0eff=F0, best_B=best, options=opts))
    return rows


if __name__ == '__main__':
    env = Env()
    rows = table(env)
    json.dump(dict(A=SPRING_A_HOLES[0], B_holes=SPRING_B_HOLES, Fcap=FCAP, rows=rows), open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results_spring_table.json'), 'w'), indent=1)
    print('k     F0eff | pick  w100g  w50g  w0g   Fmax  Lmin   | other holes (w100g, Fmax)')
    for r in rows:
        b = r['best_B']
        if b is None:
            print(f"{r['k']:.2f}  {r['F0eff']:.1f}   | none: every hole exceeds F_max {FCAP} N or goes slack")
            continue
        o = r['options'][b]
        print(f"{r['k']:.2f}  {r['F0eff']:.1f}   | B{b}   {o['worst_0_50_100g'][2]:.3f} {o['worst_0_50_100g'][1]:.3f} {o['worst_0_50_100g'][0]:.3f}  {o['Fmax']:5.1f}  {o['L_min']:5.1f}  | " +
              '  '.join(f"B{i}:{x['worst_0_50_100g'][2]:.3f},{x['Fmax']:.1f}{'' if x['ok'] else '*'}" for i, x in enumerate(r['options'])))
