"""Sensitivity of the recommended spring to the things the builder can not control: rate k +-15 %, initial tension F0 +-1 N, free length +-2 mm,
pin positions +-1.5 mm (print tolerance).  Analytic shoulder torque (validated against MuJoCo), whole-grid worst demand and straight-out capacity."""
import json, math, numpy as np
from spring_phys import *
from study_counterbalance import DESIGNS
env = Env()
d0 = DESIGNS['F1_recommended']
SL = 1.643e-3          # straight-out shoulder slope N m / g / servo (arm model)
g0 = 0.276             # straight-out empty demand per servo
LIM = 0.363


def ev(A, B, k, F0, Lf):
    Fb = F0 - k * (Lf + PIN)
    tau, L, F, Fv, Bw = spring_eval(A, B, k, Fb)
    cap = (LIM - g0 + tau[3] / 2) / SL                  # straight out q2 = 0 (index 3)
    return dict(W=[round(float(w), 3) for w in env.worst(tau)], tau0=round(float(tau[3]), 3), cap_g=round(float(cap)), Fmax=round(float(F.max()), 1), Lmin_margin_mm=round(float(L.min() - Lf - PIN), 1),
                most_neg_empty=round(float(np.min(env.lo[0] - tau / 2)), 3), tau100=round(float(tau[-1]), 3))


out = {}
base = (d0['A'], d0['B'], d0['k'], d0['F0'], d0['Lf'])
out['nominal'] = ev(*base)
for nm, kw in {'k -15%': dict(k=d0['k'] * 0.85), 'k +15%': dict(k=d0['k'] * 1.15), 'F0 -1 N': dict(F0=d0['F0'] - 1), 'F0 +1 N': dict(F0=d0['F0'] + 1),
               'free length -2 mm': dict(Lf=d0['Lf'] - 2), 'free length +2 mm': dict(Lf=d0['Lf'] + 2)}.items():
    a = dict(A=d0['A'], B=d0['B'], k=d0['k'], F0=d0['F0'], Lf=d0['Lf']); a.update(kw)
    out[nm] = ev(a['A'], a['B'], a['k'], a['F0'], a['Lf'])
for nm, (dA, dB) in {'A +1.5 mm up': ((0, 1.5), (0, 0)), 'A -1.5 mm down': ((0, -1.5), (0, 0)), 'A +1.5 mm forward': ((1.5, 0), (0, 0)), 'A 1.5 mm back': ((-1.5, 0), (0, 0)),
                     'B +1.5 mm up': ((0, 0), (0, 1.5)), 'B 1.5 mm down': ((0, 0), (0, -1.5)), 'B +1.5 mm out': ((0, 0), (1.5, 0)), 'B 1.5 mm in': ((0, 0), (-1.5, 0))}.items():
    A = (d0['A'][0] + dA[0], d0['A'][1] + dA[1]); B = (d0['B'][0] + dB[0], d0['B'][1] + dB[1])
    out[nm] = ev(A, B, d0['k'], d0['F0'], d0['Lf'])
for k, v in out.items():
    print(f'{k:20s}', v)
json.dump(out, open('results_spring_tolerance.json', 'w'), indent=1)
