"""Task 2 (elbow): upper bound of any passive elbow counterbalance, from the cached whole-grid elbow demand.
A spring between upper arm and forearm only sees q3: ideal s(q3) minimising the worst |demand|.  A mechanism that references the absolute
forearm angle (parallelogram / link to the turntable) sees phi = q2 + q3: ideal s(phi).  Shoulder demand is unchanged by an elbow
spring (internal force)."""
import json, math, numpy as np
from grid_cache import *

G_, ok = load_cache()
res = {}
for pi, p in enumerate(PAYLOADS):
    el = G_[pi, ..., 2]                      # [q2, q3, q4] per-servo elbow demand
    base = np.abs(el[ok]).max()
    # s(q3)
    w3 = 0
    for j in range(len(Q3)):
        v = el[:, j, :][ok[:, j, :]]
        if v.size:
            w3 = max(w3, (v.max() - v.min()) / 2)
    # s(phi): bin by phi in whole degrees
    phi = np.round(np.degrees(Q2[:, None, None] + Q3[None, :, None] + 0 * Q4[None, None, :])).astype(int)
    bins = {}
    for i in range(len(Q2)):
        for j in range(len(Q3)):
            for k in range(len(Q4)):
                if ok[i, j, k]:
                    bins.setdefault(int(phi[i, j, k]), []).append(el[i, j, k])
    wphi = max((max(v) - min(v)) / 2 for v in bins.values())
    res[f'{int(p*1000)}g'] = dict(elbow_worst_now_Nm=round(float(base), 3), ideal_function_of_q3_worst_Nm=round(float(w3), 3), ideal_function_of_forearm_abs_angle_worst_Nm=round(float(wphi), 3))
    print(res[f'{int(p*1000)}g'])
json.dump(res, open('results_elbow_bound.json', 'w'), indent=1)
