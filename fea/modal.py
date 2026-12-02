"""Natural frequencies and tool-centre compliance of the stretched-out arm.

Beam network: each link is a 6x6 elastic element whose flexibility comes from the FEA ('compliance_6x6' in results/<model>.json,
clamped at the horn bolt circle, wrench at the distal joint axis), joints are torsional springs (sim servo model, KP = 8 N m/rad
per servo, pairs add), masses are lumped from sim/link_masses.json (50 % infill), payload 50 g at the TCP.

    python modal.py          # baseline numbers -> results/modal.json
"""
import json, os, sys, math
import numpy as np
import fe
import params as PR
from params import *

RES = os.path.join(fe.HERE, 'results')
KP = 8000.0              # N mm / rad per servo
BIG = 1e9
X_ROLL = L2 + L3 + ROLL_FACE_X
LINKS = [  # name, root node position, tip node position, joint axis at the root, servos at that joint
    ('yaw', (0, 0, 67.0), (0, 0, H_SHOULDER), (0, 0, 1), 1),
    ('upper', (0, 0, H_SHOULDER), (L2, 0, H_SHOULDER), (0, 1, 0), 2),
    ('fore', (L2, 0, H_SHOULDER), (L2 + L3, 0, H_SHOULDER), (0, 1, 0), 2),
    ('wrist', (L2 + L3, 0, H_SHOULDER), (X_ROLL, 0, H_SHOULDER), (0, 1, 0), 1),
    ('roll', (X_ROLL, 0, H_SHOULDER), (X_ROLL + PIVOT_X, PIVOT_L[1], H_SHOULDER), (1, 0, 0), 1),
]
CFILE = {'yaw': 'turntable', 'upper': 'upper_arm', 'fore': 'forearm', 'wrist': 'wrist_bracket', 'roll': 'roll_link'}
TCP = np.array([X_ROLL + TCP_X, 0, H_SHOULDER])


def S_(r):
    return np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])


def load_C(tags=None):
    tags = tags or {}
    out = {}
    for l, f in CFILE.items():
        fn = os.path.join(RES, tags.get(l, f) + '.json')
        out[l] = np.array(json.load(open(fn))['compliance_6x6']) if os.path.exists(fn) else None
    return out


def assemble(Cd, flex_links=None, kjoint=None, kscale=1.0, mass_scale=None):
    """flex_links: set of link names that are flexible (default all); kjoint: dict link -> spring N mm/rad or None for rigid;
    default KP * servos * kscale. Returns K, M(diag vector), index helpers."""
    nl = len(LINKS)
    flex = set(Cd) if flex_links is None else set(flex_links)
    nn = nl + 2
    base = 3 * nn
    iu = lambda n: 3 * n
    ir = lambda i: base + 6 * i
    it = lambda i: base + 6 * i + 3
    nd = base + 6 * nl
    K = np.zeros((nd, nd))
    for i, (nm, rp, tp, ax, ns) in enumerate(LINKS):
        r = np.array(tp, float) - np.array(rp, float)
        C = Cd.get(nm)
        Kel = np.linalg.inv(C) if (nm in flex and C is not None) else np.eye(6) * BIG
        B = np.zeros((6, 12))
        B[:3, 0:3] = -np.eye(3); B[:3, 3:6] = S_(r); B[:3, 6:9] = np.eye(3)
        B[3:, 3:6] = -np.eye(3); B[3:, 9:12] = np.eye(3)
        idx = list(range(iu(i), iu(i) + 3)) + list(range(ir(i), ir(i) + 3)) + list(range(iu(i + 1), iu(i + 1) + 3)) + list(range(it(i), it(i) + 3))
        K[np.ix_(idx, idx)] += B.T @ Kel @ B
        a = np.array(ax, float); a /= np.linalg.norm(a)
        kj = (kjoint or {}).get(nm, kscale * KP * ns) if (kjoint is None or nm in kjoint) else kscale * KP * ns
        if kj is None:
            kj = BIG
        Pj = BIG * (np.eye(3) - np.outer(a, a)) + kj * np.outer(a, a)
        if i == 0:
            idxj = list(range(ir(0), ir(0) + 3)); K[np.ix_(idxj, idxj)] += Pj
        else:
            idxj = list(range(it(i - 1), it(i - 1) + 3)) + list(range(ir(i), ir(i) + 3))
            Bj = np.hstack([-np.eye(3), np.eye(3)])
            K[np.ix_(idxj, idxj)] += Bj.T @ Pj @ Bj
    # TCP node rigidly offset from the last tip node
    rt = TCP - np.array(LINKS[-1][2], float)
    idx = list(range(iu(nl), iu(nl) + 3)) + list(range(it(nl - 1), it(nl - 1) + 3)) + list(range(iu(nl + 1), iu(nl + 1) + 3))
    Bt = np.zeros((3, 9)); Bt[:, 0:3] = -np.eye(3); Bt[:, 3:6] = S_(rt); Bt[:, 6:9] = np.eye(3)
    K[np.ix_(idx, idx)] += Bt.T @ (np.eye(3) * BIG) @ Bt
    return K, dict(nd=nd, iu=iu, ir=ir, it=it, nn=nn)


def masses_vec(nd, iu, payload_g=50.0, dm=None):
    """Lumped masses (tonne) per dof. dm: optional {link: delta_g} change of link mass (e.g. lighter parts), at the link COM."""
    mj = json.load(open(os.path.join(fe.ROOT, 'sim', 'link_masses.json')))['infill_50']
    Mv = np.zeros(nd)
    nl = len(LINKS)
    for i, (nm, rp, tp, ax, ns) in enumerate(LINKS):
        c = mj[nm]['com_mm']
        g = mj[nm]['mass_g'] + (dm or {}).get(nm, 0.0)
        if nm == 'yaw':
            x, x0, x1 = c[2], 67.0, H_SHOULDER
        else:
            x, x0, x1 = c[0], 0.0, (float(tp[0] - rp[0]) if nm != 'roll' else PIVOT_X)
        f = float(np.clip((x - x0) / (x1 - x0), 0, 1))
        for k in range(3):
            Mv[iu(i) + k] += g * 1e-6 * (1 - f); Mv[iu(i + 1) + k] += g * 1e-6 * f
    for nm in ('jaw', 'jaw2'):
        for k in range(3):
            Mv[iu(nl + 1) + k] += mj[nm]['mass_g'] * 1e-6
    for k in range(3):
        Mv[iu(nl + 1) + k] += payload_g * 1e-6
    return Mv


def eig(K, Mv, iu, nmodes=8, nrot_free=True):
    free = np.ones(len(Mv), bool); free[iu(0):iu(0) + 3] = False
    ms = free & (Mv > 0); ss = free & (Mv == 0)
    Kmm = K[np.ix_(ms, ms)]; Kms = K[np.ix_(ms, ss)]; Kss = K[np.ix_(ss, ss)]
    Kr = Kmm - Kms @ np.linalg.solve(Kss, Kms.T)
    sc = 1 / np.sqrt(Mv[ms])
    w2, V = np.linalg.eigh(Kr * np.outer(sc, sc))
    f = np.sqrt(np.maximum(w2, 0)) / (2 * math.pi)
    return f[:nmodes], V[:, :nmodes] * sc[:, None], np.where(ms)[0]


def tip_static(K, nd, iu, nl, direction):
    """Displacement (mm) of the TCP node for a unit force (1 N) along direction."""
    free = np.ones(nd, bool); free[iu(0):iu(0) + 3] = False
    f = np.zeros(nd); f[iu(nl + 1):iu(nl + 1) + 3] = direction
    u = np.zeros(nd); u[free] = np.linalg.solve(K[np.ix_(free, free)], f[free])
    return u[iu(nl + 1):iu(nl + 1) + 3]


def report(Cd, kscale=1.0, payload_g=50.0, dm=None):
    nl = len(LINKS)
    out = {}
    cases = {'plastic_and_servo': dict(), 'plastic_only_rigid_joints': dict(kjoint={l[0]: None for l in LINKS}),
             'servo_only_rigid_links': dict(flex_links=set())}
    for nm, kw in cases.items():
        K, ix = assemble(Cd, kscale=kscale, **kw)
        Mv = masses_vec(ix['nd'], ix['iu'], payload_g, dm)
        f, V, idx = eig(K, Mv, ix['iu'], nmodes=6)
        # classify modes by tool-node motion direction
        modes = []
        for k in range(len(f)):
            v = np.zeros(ix['nd']); v[idx] = V[:, k]
            # (mass-lumped translational dofs only)
            u = v[ix['iu'](nl + 1):ix['iu'](nl + 1) + 3]
            modes.append(dict(f_Hz=round(float(f[k]), 2), tcp_dir=[round(float(x), 2) for x in u / (np.linalg.norm(u) + 1e-12)]))
        dz = tip_static(K, ix['nd'], ix['iu'], nl, [0, 0, 1.0]); dy = tip_static(K, ix['nd'], ix['iu'], nl, [0, 1.0, 0])
        out[nm] = dict(modes=modes, tcp_compliance_mm_per_N=dict(z=round(float(dz[2]), 4), y=round(float(dy[1]), 4)))
    # additive contribution of each source (series chain): one flexible element at a time, rest rigid
    contrib = {}
    for direction, key, comp in (([0, 0, 1.0], 'z', 2), ([0, 1.0, 0], 'y', 1)):
        row = {}
        for l in LINKS:
            nm = l[0]
            K, ix = assemble(Cd, flex_links={nm}, kjoint={x[0]: None for x in LINKS})
            row['plastic_' + nm] = float(tip_static(K, ix['nd'], ix['iu'], nl, direction)[comp])
            K, ix = assemble(Cd, flex_links=set(), kjoint={x[0]: (None if x[0] != nm else kscale * KP * l[4]) for x in LINKS})
            row['servo_' + nm] = float(tip_static(K, ix['nd'], ix['iu'], nl, direction)[comp])
        contrib[key] = {k: round(v, 5) for k, v in row.items()}
        contrib[key]['total_plastic'] = round(sum(v for k, v in row.items() if k.startswith('plastic')), 5)
        contrib[key]['total_servo'] = round(sum(v for k, v in row.items() if k.startswith('servo')), 5)
    out['tcp_compliance_split_mm_per_N'] = contrib
    return out


if __name__ == '__main__':
    Cd = load_C()
    print({k: (None if v is None else 'ok') for k, v in Cd.items()})
    r = report(Cd)
    json.dump(r, open(os.path.join(RES, 'modal.json'), 'w'), indent=1)
    print(json.dumps(r, indent=1))
