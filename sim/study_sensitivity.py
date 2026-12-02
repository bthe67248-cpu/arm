"""Task 1: N m of per-servo shoulder / elbow / wrist demand per gram added at each part location.
Static, gravity only. For a point mass at p on a link: demand_k = m g dz/dq_k (Jacobian z row), per servo = / servos in the joint.
Columns: straight-out pose (0,0,0); the whole-range worst pose of that servo with 50 g (from the grid); max over the grid of |lever|."""
import json, os, sys, math
import numpy as np, mujoco
from relief_lib import *
import build_model as bm
import assembly as A

arm = Arm(None, 0.05)
m, d = arm.m, arm.d
bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
JD = [arm.da[1], arm.da[2], arm.da[3]]


def lever(body, pos_m, q):
    """dz/dq (m/rad) of the point pos_m (link frame) for shoulder, elbow, wrist."""
    d.qpos[:] = 0
    for k, a in enumerate(arm.qa):
        d.qpos[a] = q[k]
    mirror_fingers(m, d)
    mujoco.mj_forward(m, d)
    b = bid(body)
    p = d.xpos[b] + d.xmat[b].reshape(3, 3) @ np.asarray(pos_m)
    jp = np.zeros((3, m.nv))
    mujoco.mj_jac(m, d, jp, None, p, b)
    return np.array([jp[2, j] for j in JD]), p


# validate sign/scale: 100 g at the TCP vs set_payload
q0 = [0, 0.3, -0.5, 0.2, 0, 0]
arm.set_payload(0.0); g0 = arm.tau(q0)
arm.set_payload(0.1); g1 = arm.tau(q0)
lv, _ = lever('payload', [0, 0, 0], q0)
print('check sign: d(tau)/dm by payload', (g1 - g0)[1:4] / 0.1, ' by jacobian', G * lv)
arm.set_payload(0.05)

# worst pose per servo with 50 g (whole-range grid)
G50 = arm.grid(0.05)
worst = {}
for k, nm in ((1, 'shoulder'), (2, 'elbow'), (3, 'wrist')):
    idx = np.unravel_index(np.argmax(np.abs(G50[..., k])), G50.shape[:3])
    worst[nm] = (idx, float(G50[idx + (k,)]))
print({n: (Q2[i[0]] * 57.3, Q3[i[1]] * 57.3, Q4[i[2]] * 57.3, v) for n, (i, v) in worst.items()})
worst_q = {n: [0, Q2[i[0]], Q3[i[1]], Q4[i[2]], 0, 0] for n, (i, v) in worst.items()}
worst_sign = {n: math.copysign(1, v) for n, (i, v) in worst.items()}
arm.set_payload(0.05)


def sens(body, pos_m):
    """mN m per gram per servo: straight-out, at worst pose of each servo, and max |lever| over the grid."""
    row = {}
    ls, _ = lever(body, pos_m, [0] * 6)
    row['straight'] = (G * ls / NS[1:4] * 1e-3 * 1e3 * np.sign([1, 1, 1]))       # mN m per g per servo
    wp = []
    for k, nm in enumerate(('shoulder', 'elbow', 'wrist')):
        l, _ = lever(body, pos_m, worst_q[nm])
        wp.append(worst_sign[nm] * G * l[k] / NS[1 + k])
    row['worst'] = np.array(wp)
    mx = np.zeros(3)
    for a in Q2[::2]:
        for b in Q3[::2]:
            for c in Q4[::2]:
                l, _ = lever(body, pos_m, [0, a, b, c, 0, 0])
                mx = np.maximum(mx, np.abs(G * l / NS[1:4]))
    row['max'] = mx
    return {k: [round(float(v), 3) for v in x] for k, x in row.items()}      # mN m / g / servo


# ---- every component (printed part, servo, screws/leads, camera stack ...) ----
meshes = A.load_meshes()
comps = bm.link_components(meshes, 0.5)
rows = []
for link, items in comps.items():
    if link == 'base':
        continue
    for (name, mass, com, I) in items:
        s = sens(link, np.asarray(com))
        rows.append(dict(item=name, link=link, mass_g=round(mass * 1000, 1), com_mm=[round(float(c) * 1000, 1) for c in com],
                         mNm_per_g=s, whole_part_mNm={k: [round(v * mass * 1000, 1) for v in s[k]] for k in s}))
# ---- generic: 1 g at distance r along the straight-out arm on each link (upper / fore / wrist+tool)
gen = []
for r in range(0, 341, 20):
    if r <= 110:
        s = sens('upper', [r * 1e-3, 0, 0]); where = 'upper arm'
    elif r <= 210:
        s = sens('fore', [(r - 110) * 1e-3, 0, 0]); where = 'forearm'
    else:
        s = sens('wrist', [(r - 210) * 1e-3, 0, 0]); where = 'wrist/tool'
    gen.append(dict(x_from_shoulder_mm=r, on=where, mNm_per_g=s['straight']))
rows.sort(key=lambda r: -r['whole_part_mNm']['straight'][0])
for r in rows:
    print(f"{r['link']:6s} {r['item']:28s} {r['mass_g']:6.1f} g  com {r['com_mm']}  straight mNm/g {r['mNm_per_g']['straight']}  whole part mNm {r['whole_part_mNm']['straight']}")
print('generic', [(g['x_from_shoulder_mm'], g['mNm_per_g']) for g in gen])
json.dump(dict(unit='mN m per gram per servo (static, gravity). whole_part = times the part mass (mN m per servo)',
               worst_pose_50g={n: dict(q_deg=[round(math.degrees(v), 1) for v in worst_q[n][1:4]], Nm_per_servo=round(worst[n][1], 3)) for n in worst},
               components=rows, along_arm=gen), open('results_sensitivity.json', 'w'), indent=1)
