"""How far down can the v4 wrist pitch go before parts touch? Checks the straight-down grab poses over the table."""
import itertools, json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
import numpy as np, trimesh, manifold3d as mf
import v4
D = os.path.join(HERE, 'out', 'stl_link')
links = json.load(open(os.path.join(D, 'links.json')))
mesh = {n: trimesh.load(os.path.join(D, n + '.stl')) for n in links}
MF = {}
def to_mf(m):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))
ADJ_OK = {frozenset(p) for p in [('jaw', 'jaw2'), ('jaw', 'roll'), ('jaw2', 'roll')]}
def hits(q, tol=2.0):
    T = v4.fk(q); P = {}
    for n, (lk, k) in links.items():
        m = mesh[n].copy(); m.apply_transform(T[lk]); P[n] = (lk, m)
    out = []
    for (a, (la, ma)), (b, (lb, mb)) in itertools.combinations(P.items(), 2):
        if la == lb or frozenset((la, lb)) in ADJ_OK:
            continue
        lo = np.maximum(ma.bounds[0], mb.bounds[0]); hi = np.minimum(ma.bounds[1], mb.bounds[1])
        if np.any(hi <= lo):
            continue
        v = float((to_mf(ma) ^ to_mf(mb)).volume())
        if v > tol:
            out.append((a, b, round(v, 1)))
    low = min(float(m.bounds[0][2]) for n, (lk, m) in P.items() if lk not in ('base', 'yaw'))
    return out, low
H, L2, L3, T_ = v4.H4 + 1.0, v4.L2_4, v4.L3_4, 125.0
def ik(r, z, p=90):
    pr = math.radians(p); wr = r - T_*math.cos(pr); wz = z + T_*math.sin(pr) - H
    D_ = math.hypot(wr, wz); c = (D_*D_ - L2*L2 - L3*L3)/(2*L2*L3)
    if abs(c) > 1: return None
    el = -math.acos(c); sh = math.atan2(wz, wr) - math.atan2(L3*math.sin(el), L2 + L3*math.cos(el))
    return [math.degrees(sh), math.degrees(el), -p - math.degrees(sh) - math.degrees(el)]
res = dict(sweep={}, grabs=[])
# 1. the wrist alone, with the arm level and with the forearm pointing up or down: first touch each way
for sh, el in ((0, 0), (60, -60), (80, -40), (90, -110)):
    out = {}
    for sgn, rng in (('down', range(-90, -171, -5)), ('up', range(60, 171, 5))):
        lim = None
        for wr in rng:
            h, low = hits([0, math.radians(sh), math.radians(el), math.radians(wr), 0, 0])
            if [x for x in h if 'base' not in x[0] and 'base' not in x[1]]:
                lim = (wr, h[:2]); break
        out[sgn] = lim
    res['sweep'][f'sh{sh}_el{el}'] = out
    print('wrist alone at shoulder', sh, 'elbow', el, out, flush=True)
# 2. straight-down grab poses
for z in (21, 45, 72, 90):
    for r in range(60, 181, 15):
        a = ik(r, z)
        if a is None or not (-15 <= a[0] <= 100 and -125 <= a[1] <= 20) or a[2] < -150:
            continue
        h, low = hits([0] + [math.radians(v) for v in a] + [0, 0])
        res['grabs'].append(dict(r=r, z=z, sh=round(a[0]), el=round(a[1]), wr=round(a[2]), hits=h, lowest_arm_mm=round(low, 1)))
        print(res['grabs'][-1], flush=True)
json.dump(res, open(os.path.join(HERE, 'out', 'wrist_range.json'), 'w'), indent=1)
