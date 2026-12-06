"""Checks for the v4 concept: part validity, collisions over the joint ranges, holding torque, reach.
Run after v4.py:  python cad_v4/check_v4.py"""
import itertools, json, math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
import numpy as np
import trimesh
import manifold3d as mf
import v4
from params import *
import mass as MS

D = os.path.join(HERE, 'out', 'stl_link')
links = json.load(open(os.path.join(D, 'links.json')))
mesh = {n: trimesh.load(os.path.join(D, n + '.stl')) for n in links}
report = {}

# ---------- 1. every printed part is one closed solid ----------
bad = {n: dict(watertight=m.is_watertight, bodies=len(m.split(only_watertight=False)))
       for n, m in mesh.items() if links[n][1] == 'part' and (not m.is_watertight or len(m.split(only_watertight=False)) != 1)}
report['part_problems'] = bad
print('parts not one closed solid:', bad or 'none')


# ---------- 2. collisions ----------
def to_mf(m):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))


def posed(q):
    T = v4.fk(q)
    out = {}
    for n, (link, kind) in links.items():
        mm = mesh[n].copy(); mm.apply_transform(T[link]); out[n] = (link, mm)
    return out


ADJ_OK = {frozenset(p) for p in [('jaw', 'jaw2'), ('jaw', 'roll'), ('jaw2', 'roll')]}   # meshing gears / pivots touch by design


def collisions(q, tol=2.0):
    P_ = posed(q)
    hits = []
    for (a, (la, ma)), (b, (lb, mb)) in itertools.combinations(P_.items(), 2):
        if la == lb or frozenset((la, lb)) in ADJ_OK:
            continue
        lo = np.maximum(ma.bounds[0], mb.bounds[0]); hi = np.minimum(ma.bounds[1], mb.bounds[1])
        if np.any(hi <= lo):
            continue
        try:
            v = float((to_mf(ma) ^ to_mf(mb)).volume())
        except Exception as e:
            v = float('nan')
        if v > tol or v != v:
            hits.append((a, b, round(v, 1), 'base' if 'base' in (la, lb) else 'self'))
    return hits


R = math.radians
LIM = {'yaw': (-115, 115), 'upper': (-15, 100), 'fore': (-125, 20), 'wrist': (-125, 90)}
poses = []
for sh in (-15, 20, 60, 100):
    for el in (-125, -90, -45, 0, 20):
        for wr in (-125, -90, 0, 90):
            poses.append((0, sh, el, wr))
for yw in (-115, 115):
    for sh, el in ((100, -10), (60, -125), (-15, 0)):
        poses.append((yw, sh, el, 0))
col = {}
for p in poses:
    q = [R(p[0]), R(p[1]), R(p[2]), R(p[3]), 0, 0]
    # skip poses where the gripper is below the table: the planner never goes there
    T = v4.fk(q)
    h = collisions(q)
    if h:
        col[str(p)] = h
report['collisions'] = col
selfc = {k: [h for h in v if h[3] == 'self'] for k, v in col.items()}
selfc = {k: v for k, v in selfc.items() if v}
basec = [k for k, v in col.items() if any(h[3] == 'base' for h in v)]
report['self_collisions'] = selfc
report['poses_touching_base_or_table'] = basec
print('poses checked:', len(poses), '| arm hits itself or the shoulder:', len(selfc), '| arm reaches into the base:', len(basec))
for k, v in selfc.items():
    print('  ', k, [h[:3] for h in v])

# ---------- 3. masses and holding torque ----------
INFILL = 0.30
link_mass = {}          # link -> list of (g, com in link frame)
for n, (link, kind) in links.items():
    m = mesh[n]
    if kind == 'part':
        g, _ = MS.print_mass_g(n, m, INFILL)
    elif kind == 'servo':
        g = 21.0
    else:
        continue
    com = m.center_mass if m.is_watertight else m.bounds.mean(0)
    link_mass.setdefault(link, []).append((g, com, n))
# camera stack on the gripper cover, screws/leads per link (estimates, as in cad/mass.py)
link_mass['roll'].append((11 + 4 + 1 + 3 + 2, np.array([40.0, 0.0, 12.0]), 'camera stack'))
for lk, g in (('upper', 8.0), ('fore', 8.0), ('wrist', 4.0), ('roll', 5.0)):
    pts = [c for _, c, _ in link_mass[lk]]
    link_mass[lk].append((g, np.mean(pts, 0), 'screws+leads'))
PAY = 50.0
TCP = np.array([TCP_X, 0, 0])
CHAIN = {'upper': ['upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2'], 'fore': ['fore', 'wrist', 'roll', 'jaw', 'jaw2'],
         'wrist': ['wrist', 'roll', 'jaw', 'jaw2']}


def hold_torque(q, pay=PAY):
    T = v4.fk(q)
    out = {}
    for j, chain in CHAIN.items():
        o = T[j][:3, 3]; ax = T[j][:3, :3] @ np.array(v4.JOINTS[j][1], float)
        tau = 0.0
        items = [(g, (T[lk] @ np.r_[c, 1])[:3]) for lk in chain for g, c, _ in link_mass.get(lk, [])]
        items.append((pay, (T['roll'] @ np.r_[TCP, 1])[:3]))
        for g, p in items:
            F = np.array([0, 0, -g * 9.81e-3])            # N
            tau += np.dot(np.cross((p - o) / 1000.0, F), ax)
        out[j] = abs(tau)
    return out


moving = sum(g for lk in ('upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2') for g, _, _ in link_mass.get(lk, []))
straight = hold_torque([0, 0, 0, 0, 0, 0])
worst = {'upper': 0, 'fore': 0, 'wrist': 0}
for sh in range(-15, 101, 5):
    for el in range(-125, 21, 5):
        for wr in range(-125, 91, 15):
            t = hold_torque([0, R(sh), R(el), R(wr), 0, 0])
            for k in worst:
                worst[k] = max(worst[k], t[k])
PAIR = {'upper': 2, 'fore': 2, 'wrist': 1}
RATE6, RATE72 = 0.294, 0.294 + (0.363 - 0.294) * 1.2 / 1.4   # supplier 6 V and 7.4 V ratings, 7.2 V interpolated (0.353)
tq = {}
for k in worst:
    tq[k] = dict(straight_total=round(straight[k], 3), straight_per_servo=round(straight[k] / PAIR[k], 3),
                 worst_per_servo=round(worst[k] / PAIR[k], 3),
                 pct_of_6V=round(100 * worst[k] / PAIR[k] / RATE6), pct_of_7V2=round(100 * worst[k] / PAIR[k] / RATE72))
report['moving_arm_g'] = round(moving, 1)
report['holding_torque_N_m'] = tq
print('moving arm (shoulder up, no payload): %.0f g' % moving)
for k, v in tq.items():
    print(' ', {'upper': 'shoulder', 'fore': 'elbow', 'wrist': 'wrist'}[k], v)

# printed mass
pm = {n: round(MS.print_mass_g(n, mesh[n], INFILL)[0], 1) for n, (lk, kind) in links.items() if kind == 'part'}
report['print_mass_g_30pct'] = pm
report['print_total_g'] = round(sum(pm.values()), 1)
print('printed parts at 30 %%: %.0f g' % sum(pm.values()))
for n in ('turntable', 'upper_arm', 'forearm'):
    print('  ', n, pm[n], 'g')

# ---------- 4. reach ----------
W = ROLL_FACE_X + TCP_X
report['reach'] = dict(straight_out_mm=round(v4.L2_4 + v4.L3_4 + W, 1), wrist_to_tcp=W)
# table picks with the tool pointing straight down, TCP 25 mm above the table
H = v4.H4
zw = 25 + W - H
rmax = math.sqrt(max(0, (v4.L2_4 + v4.L3_4) ** 2 - zw ** 2))
report['reach']['tool_down_table_max_mm'] = round(rmax, 1)
print('reach straight out %.0f mm; tool-down table pick out to %.0f mm' % (v4.L2_4 + v4.L3_4 + W, rmax))
json.dump(report, open(os.path.join(HERE, 'out', 'report.json'), 'w'), indent=1, default=str)
