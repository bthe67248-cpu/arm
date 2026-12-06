"""Checks the build guide the way the page plays it.

Reads only guide.json, parts.bin and holes.json (the same files index.html loads) and re-evaluates every
item's transform with the same rules as the page:

  world = Trans(o_world) . G(group) . T_link(q) . Trans(o_link) . M . Trans(o_local) . Rz(spin)

  * an act's path is a list of points; each segment takes an equal share of the act's time and is eased
    with smoothstep; an item in an act starts at t0 + stagger * its index and is hidden before that
  * spin = spin_turns * 2 pi * (e - 1), e = eased progress along the whole path (0 when seated)
  * a group sits at its staged transform S until its mount step, follows its keys during the mount
    (p lerped, q slerped, about the group's centre c, segments eased) and is home after it
  * q: if a step has q_from, smoothstep from q_from to q over [q_t0, q_t0 + q_dur], else q

Checks
  1  every screw hole the CAD cuts (holes.json) has exactly one screw in it, on its axis; every captive-nut slot
     has exactly one nut seated in it (on the screw axis, inside the slot, flats along the slot) and exactly one
     screw on its axis; that screw goes through the nut by at least 1 mm (2 threads) and does not bottom out
     (a clamping screw has room left past its tip; a screw that presses a tube touches it with its head still
     proud of the part); the nut goes in before its screw, and its way in along the slot, from its seat until it
     is clear of the part, is free of everything on screen at the moment it is put in
  2  fastener totals match the parts list
  3  nothing moves through anything: along every act and every mount, the overlap volume between the
     moving thing and everything else on screen never exceeds the overlap the same pair has once seated
     (press fits, screws through their nuts and threads into servo cases overlap by design and are allowed for)
  4  nothing goes under the table, staged sub-assemblies rest on it or are held clear of the arm
  5  every screw can be reached: a 3.2 mm driver shaft straight out from the head, against everything on
     screen when it is driven, table included
  6  the joint moves in the last steps keep every part above the table
  7  each step's camera shows its new parts
  8  storyboard/step_NN.png: each step's start and end, new parts highlighted (for a reviewer to look at)
  7 and 8 render with cad/render.py, which needs trimesh's ray casting (the rtree package, or embreex); without it
  they are reported as not run.

Run: python verify_guide.py [--no-pictures]
Exit status: 0 when every check ran and passed, 1 when there are problems, 3 when checks 7 and 8 could not run.
"""
import json, re, math, os, sys
from collections import defaultdict
import numpy as np
import trimesh
import manifold3d as mf

HERE = os.path.dirname(os.path.abspath(__file__))
G = json.load(open(os.path.join(HERE, 'guide.json')))
HOLES = json.load(open(os.path.join(HERE, 'holes.json')))
BIN = open(os.path.join(HERE, 'parts.bin'), 'rb').read()
TABLE_Z = G['table_z']
PICTURES = '--no-pictures' not in sys.argv

# ---------------------------------------------------------------- meshes
MESH = {}
for name, d in G['meshes'].items():
    v = np.frombuffer(BIN, np.float32, d['nv'] * 3, d['v']).reshape(-1, 3).astype(float)
    f = np.frombuffer(BIN, np.uint16, d['nf'] * 3, d['f']).reshape(-1, 3).astype(np.int64)
    MESH[name] = trimesh.Trimesh(v, f, process=False)
MAN = {}
bad_manifold = []
for name, m in MESH.items():
    mm = mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))
    if mm.status() != mf.Error.NoError or mm.is_empty():
        # weld duplicate vertices and try again
        m2 = trimesh.Trimesh(m.vertices, m.faces, process=True)
        mm = mf.Manifold(mf.Mesh(vert_properties=np.asarray(m2.vertices, np.float32), tri_verts=np.asarray(m2.faces, np.uint32)))
        if mm.status() != mf.Error.NoError or mm.is_empty():
            bad_manifold.append(name); mm = None
    MAN[name] = mm

ITEMS = {it['id']: it for it in G['items']}
for it in ITEMS.values():
    M = np.eye(4); M[:3, :] = np.array(it['M']).reshape(3, 4); it['M4'] = M
STEPS = G['steps']
GROUPS = G['groups']
PRINTED = {'pla'}
FASTENER_PROTOS = {p for p in (it['proto'] for it in ITEMS.values()) if p}
SCREW_PROTOS = {'m2x6_flat', 'm3x12_socket', 'm3x12_steel', 'm3x30_socket'}
SLOT_NUT_PROTOS = {'m3_nut'}           # the M3 hex nuts in printed slots (the shaft nut is not)
SPARE = G.get('spare', [])             # holes and slots that stay empty on purpose (none in v3; the v2 spring-pin holes are gone)
for _p in FASTENER_PROTOS - SCREW_PROTOS - SLOT_NUT_PROTOS - {'m3_shaft_nut'}:
    raise SystemExit(f'verify_guide.py does not know the fastener prototype {_p}: add it to SCREW_PROTOS or SLOT_NUT_PROTOS')


# ---------------------------------------------------------------- kinematics, same as assembly.fk
def rot(axis, a):
    axis = np.array(axis, float); axis /= np.linalg.norm(axis)
    x, y, z = axis; c, s = math.cos(a), math.sin(a); C = 1 - c
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def fk(qdeg):
    q = dict(zip(G['qnames'], [math.radians(v) for v in qdeg])); q['jaw2'] = q['jaw']
    T = {'base': np.eye(4)}
    for link in G['links'][1:]:
        J = G['joints'][link]
        dr = J.get('drive')          # a driven joint (the shoulder pinion): k * (q_src - q0), as cad/assembly.fk
        ang = dr['k'] * (q[dr['src']] - math.radians(dr['q0'])) if dr else q.get(link, 0.0)
        A = np.eye(4); A[:3, 3] = J['o']; A[:3, :3] = rot(J['axis'], ang)
        T[link] = T[J['parent']] @ A
    return T


def trans(p):
    T = np.eye(4); T[:3, 3] = p; return T


def rz(a):
    T = np.eye(4); T[:3, :3] = rot((0, 0, 1), a); return T


def smooth(s):
    s = min(1.0, max(0.0, s)); return s * s * (3 - 2 * s)


def path_at(path, u):
    """returns (point, e) for linear progress u in [0, 1]"""
    n = len(path)
    if n == 1:
        return np.array(path[0], float), 1.0
    x = min(1.0, max(0.0, u)) * (n - 1); i = min(int(math.floor(x)), n - 2); s = smooth(x - i)
    p = (1 - s) * np.array(path[i], float) + s * np.array(path[i + 1], float)
    return p, (i + s) / (n - 1)


def quat_mat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def slerp(a, b, s):
    a = np.array(a, float); b = np.array(b, float)
    d = float(a @ b)
    if d < 0:
        b = -b; d = -d
    if d > 0.9995:
        r = a + s * (b - a); return r / np.linalg.norm(r)
    th = math.acos(d)
    return (math.sin((1 - s) * th) * a + math.sin(s * th) * b) / math.sin(th)


def group_T(g, k, t):
    Gd = GROUPS[g]; c = np.array(Gd['c'])
    if STEPS[k]['overview'] or Gd['step'] < k:
        return np.eye(4)
    if Gd['step'] > k:
        key = Gd['S']; p, q = np.array(key['p']), key['q']
    else:
        keys = Gd['keys']; n = len(keys)
        u = min(1.0, max(0.0, (t - Gd['t0']) / Gd['dur']))
        x = u * (n - 1); i = min(int(math.floor(x)), n - 2); s = smooth(x - i)
        p = (1 - s) * np.array(keys[i]['p']) + s * np.array(keys[i + 1]['p'])
        q = slerp(keys[i]['q'], keys[i + 1]['q'], s)
    W = np.eye(4); R = quat_mat(q); W[:3, :3] = R; W[:3, 3] = c + p - R @ c
    return W


def hold_T(k, t):
    """The step's lift of the whole base (onto two stacks of books for the screws and tape pads underneath)."""
    h = STEPS[k].get('hold')
    if not h:
        return np.eye(4)
    ks = h['keys']; c = np.array(h['c'])
    if t <= ks[0]['t']:
        p, q = np.array(ks[0]['p']), ks[0]['q']
    elif t >= ks[-1]['t']:
        p, q = np.array(ks[-1]['p']), ks[-1]['q']
    else:
        i = max(j for j in range(len(ks) - 1) if ks[j]['t'] <= t)
        span = ks[i + 1]['t'] - ks[i]['t']
        s = smooth((t - ks[i]['t']) / span) if span > 0 else 1.0
        p = (1 - s) * np.array(ks[i]['p']) + s * np.array(ks[i + 1]['p'])
        q = slerp(ks[i]['q'], ks[i + 1]['q'], s)
    W = np.eye(4); R = quat_mat(q); W[:3, :3] = R; W[:3, 3] = c + p - R @ c
    return W


def step_q(k, t):
    st = STEPS[k]
    if not st['q_from']:
        return st['q']
    s = smooth((t - st['q_t0']) / st['q_dur'])
    return [(1 - s) * a + s * b for a, b in zip(st['q_from'], st['q'])]


ACT_OF = {}            # item id -> (step, act, index)
for k, st in enumerate(STEPS):
    for a in st['acts']:
        for j, i in enumerate(a['ids']):
            ACT_OF[i] = (k, a, j)


def item_state(i, k, t, T=None):
    """(visible, 4x4 world transform, moving) for item i at step k, time t."""
    it = ITEMS[i]; st = STEPS[k]
    if T is None:
        T = fk(step_q(k, t))
    if st['overview']:
        return True, T[it['link']] @ it['M4'], False
    if it['step'] > k:
        return False, None, False
    ow = np.eye(4); ol = np.eye(4); oc = np.eye(4); moving = False
    gn = it.get('gone')
    if gn:                                   # an assembly aid that comes off again (the timing rest): gone after its step, sliding away during it
        if k > gn['step']:
            return False, None, False
        if k == gn['step']:
            u = (t - gn['t0']) / gn['dur']
            if u >= 1 - 1e-9:
                return False, None, False
            if u > 0:
                ow = trans(path_at(gn['path'], u)[0]); moving = u < 1.0
    if it['step'] == k:
        _, a, j = ACT_OF[i]
        ti = a['t0'] + a['stagger'] * j
        if t < ti - 1e-9:
            return False, None, False
        u = (t - ti) / a['dur']
        p, e = path_at(a['path'], u)
        moving = 0.0 < u < 1.0
        sp = rz(a['spin'] * 2 * math.pi * (e - 1.0)) if a['spin'] else np.eye(4)
        if a['frame'] == 'world':
            ow = trans(p)
        elif a['frame'] == 'link':
            ol = trans(p)
        else:
            oc = trans(p) @ sp
        if a['frame'] != 'local' and a['spin']:
            oc = sp
    W = group_T(it['group'], k, t) if it['group'] else (hold_T(k, t) if it['link'] == 'base' else np.eye(4))
    if it['group'] and GROUPS[it['group']]['step'] == k:
        Gd = GROUPS[it['group']]
        if Gd['t0'] < t < Gd['t0'] + Gd['dur']:
            moving = True
    return True, ow @ W @ T[it['link']] @ ol @ it['M4'] @ oc, moving


def world_bbox(name, X):
    v = MESH[name].vertices
    c = np.array([[x, y, z] for x in (v[:, 0].min(), v[:, 0].max()) for y in (v[:, 1].min(), v[:, 1].max())
                  for z in (v[:, 2].min(), v[:, 2].max())])
    w = (X[:3, :3] @ c.T).T + X[:3, 3]
    return w.min(0), w.max(0)


def overlap(n1, X1, n2, X2):
    a, b = MAN[n1], MAN[n2]
    if a is None or b is None:
        return 0.0
    lo1, hi1 = world_bbox(n1, X1); lo2, hi2 = world_bbox(n2, X2)
    if np.any(lo1 > hi2 - 0.05) or np.any(lo2 > hi1 - 0.05):
        return 0.0
    return (a.transform(X1[:3, :]) ^ b.transform(X2[:3, :])).volume()


def scene(k, t):
    T = fk(step_q(k, t)); out = {}
    for i in ITEMS:
        vis, X, mov = item_state(i, k, t, T)
        if vis:
            out[i] = (X, mov)
    return out


def lowest(name, X):
    v = MESH[name].vertices
    return float(((X[:3, :3] @ v.T).T + X[:3, 3])[:, 2].min())


report = []
problems = []


def say(s=''):
    print(s); report.append(s)


def problem(s):
    problems.append(s); say('  PROBLEM: ' + s)


say('Build guide check (verify_guide.py)')
say(f'{len(ITEMS)} items, {len(STEPS)} steps, {len(MESH)} meshes')
if bad_manifold:
    say('  meshes that are not closed solids (skipped in overlap checks): ' + ', '.join(bad_manifold))

# ---------------------------------------------------------------- 1 holes
say('\n1  Every hole has its screw, every nut slot its nut and screw')
SCREW_HOLES = {'m2_csk', 'm2_pan', 'm3_cb', 'm3_clear'}
JACK_MAX = 3.0                       # a screw that presses a tube may stand this far proud of its hole
n_holes = 0; n_missing = 0; n_spare = 0
HOST = {}          # fastener id -> the part whose hole or slot it sits in
HOLE_OF = {}       # screw id -> (part, hole record)
for part, hl in HOLES.items():
    host_link = ITEMS[part]['link']
    for h in hl:
        if h['kind'] == 'm3_nut_slot':
            continue
        if any(sp['part'] == part and sp['kind'] == h['kind'] and np.allclose(sp['p'], h['p'], atol=0.01) for sp in SPARE):
            n_spare += 1
            continue
        n_holes += 1
        p = np.array(h['p'], float); n = np.array(h['n'], float); n /= np.linalg.norm(n)
        if h['kind'] not in SCREW_HOLES:
            n_missing += 1
            problem(f'{part} has a {h["kind"]} hole at {np.round(p, 2).tolist()}, a kind this checker does not know')
            continue
        want_o = p - n * h['cb'] if h['kind'] in ('m2_pan', 'm3_cb') else p
        hits = []
        for it in ITEMS.values():
            if it['proto'] not in SCREW_PROTOS or it['link'] != host_link:
                continue
            o = it['M4'][:3, 3]; z = it['M4'][:3, 2]
            if z @ -n < 0.9999:
                continue
            if h['kind'] == 'm3_clear':     # head on the surface, or proud of it when the screw presses a tube
                if np.linalg.norm(np.cross(o - p, z)) < 0.02 and -0.01 <= (o - p) @ n <= JACK_MAX:
                    hits.append(it['id'])
            elif np.linalg.norm(o - want_o) < 0.02:
                hits.append(it['id'])
        if len(hits) == 1:
            HOST[hits[0]] = part; HOLE_OF[hits[0]] = (part, h)
        else:
            n_missing += 1
            problem(f'{part} {h["kind"]} hole at {np.round(p, 2).tolist()} has {len(hits)} screws {hits}')
for it in ITEMS.values():          # fasteners placed into pilot holes the hole list doesn't record (camera board)
    if it.get('host'):
        HOST.setdefault(it['id'], it['host'])
say(f'  {n_holes} screw holes in the CAD, {n_holes - n_missing} with exactly one screw' + (f' (plus {n_spare} spare holes left empty on purpose)' if n_spare else ''))

# the build once it is done, arm at home (a build step's pose)
last = len(STEPS) - 1
T_home = fk(next(st for st in STEPS if st['title'] == 'Wiring')['q'])      # the finished arm at home (the Wiring step's pose)
FINAL = {i: T_home[it['link']] @ it['M4'] for i, it in ITEMS.items()}


def proto_z(pr):
    v = MESH['proto_' + pr].vertices
    return float(v[:, 2].min()), float(v[:, 2].max())


NUT_T = proto_z('m3_nut')[1] - proto_z('m3_nut')[0]
_nv = MESH['proto_m3_nut'].vertices
NUT_AF = float(_nv[:, 0].max() - _nv[:, 0].min()); NUT_RC = float(np.abs(_nv[:, 1]).max())


def act_span(i):
    k, a, j = ACT_OF[i]
    t0 = a['t0'] + a['stagger'] * j
    return k, t0, t0 + a['dur']


def free_ahead(i, X, others, reach=5.0, r=1.45, step=0.1):
    """How far the screw i (world transform X) could still advance before its tip meets one of `others`
    ({id: world transform}); reach if nothing is that close."""
    z = X[:3, 2]; tip = X[:3, 3] + z * proto_z(ITEMS[i]['proto'])[1]
    far = tip + z * reach; lo_t = np.minimum(tip, far) - r; hi_t = np.maximum(tip, far) + r
    cand = []
    for oi, Xo in others.items():
        lo2, hi2 = world_bbox(ITEMS[oi]['mesh'], Xo)
        if np.any(lo_t > hi2) or np.any(lo2 > hi_t) or MAN[ITEMS[oi]['mesh']] is None:
            continue
        cand.append((oi, MAN[ITEMS[oi]['mesh']].transform(Xo[:3, :])))
    for s0 in np.arange(0.0, reach, step):
        Tc = np.eye(4); Tc[:3, :3] = X[:3, :3]; Tc[:3, 3] = tip + z * s0
        c = mf.Manifold.cylinder(step, r, r, 24).transform(Tc[:3, :])
        for oi, m in cand:
            if (c ^ m).volume() > 0.002:
                return float(s0), oi
    return reach, None


solid_final = {i: X for i, X in FINAL.items() if not ITEMS[i]['proto']}
n_slots = 0; slot_ok = 0; engage = []; jacks = []; paths = []
for part, hl in HOLES.items():
    link = ITEMS[part]['link']
    for h in hl:
        if h['kind'] != 'm3_nut_slot':
            continue
        if any(sp['part'] == part and sp['kind'] == h['kind'] and np.allclose(sp['p'], h['p'], atol=0.01) for sp in SPARE):
            continue
        n_slots += 1
        p = np.array(h['p'], float); n = np.array(h['n'], float); n /= np.linalg.norm(n)
        d = np.array(h['d_open'], float); t = h['t']
        where = f'{part} nut slot at {np.round(p, 2).tolist()}'
        nuts, screws = [], []
        for it in ITEMS.values():
            if it['link'] != link:
                continue
            M = it['M4']; o = M[:3, 3]; z = M[:3, 2]
            if it['proto'] in SLOT_NUT_PROTOS:
                c = o + z * NUT_T / 2
                if abs(z @ n) > 0.9999 and np.linalg.norm(np.cross(c - p, n)) < 0.02 and abs((c - p) @ n) <= (t - NUT_T) / 2 + 0.01:
                    nuts.append(it['id'])
            elif it['proto'] in SCREW_PROTOS:
                if z @ n > 0.9999 and np.linalg.norm(np.cross(o - p, z)) < 0.02 and (o - p) @ n < -t / 2:
                    screws.append(it['id'])
        bad = len(problems)
        if len(nuts) != 1:
            problem(f'{where} has {len(nuts)} nuts seated in it {nuts}')
        if len(screws) != 1:
            problem(f'{where} has {len(screws)} screws on its axis {screws}')
        if len(nuts) != 1 or len(screws) != 1:
            continue
        ni, si = nuts[0], screws[0]
        HOST[ni] = part
        Mn = ITEMS[ni]['M4']
        if abs(Mn[:3, 1] @ d) < 0.9999:
            problem(f'{where}: the nut is turned in its slot (its flats must run along the slot to slide in)')
        # thread engagement and bottoming out
        Ms = ITEMS[si]['M4']; L = proto_z(ITEMS[si]['proto'])[1]
        c_s = float((Mn[:3, 3] + Mn[:3, 2] * NUT_T / 2 - p) @ n)
        tip_s = float((Ms[:3, 3] + Ms[:3, 2] * L - p) @ n)
        past = tip_s - (c_s + NUT_T / 2)
        engage.append((past, f'{ITEMS[si]["name"]} ({si}) in {part}'))
        if past < 1.0:
            problem(f'{where}: {ITEMS[si]["name"]} ({si}) only reaches {past:.2f} mm past the nut (needs 1 mm, 2 threads)')
        if (Ms[:3, 3] - p) @ n > c_s - NUT_T / 2:
            problem(f'{where}: the head of {si} is not on the far side of the nut from its tip')
        if si not in HOLE_OF:
            problem(f'{where}: its screw {si} sits in no recorded screw hole')
        else:
            hp, hh = HOLE_OF[si]
            hn = np.array(hh['n'], float); hn /= np.linalg.norm(hn)
            want_o = np.array(hh['p']) - hn * (hh['cb'] if hh['kind'] in ('m2_pan', 'm3_cb') else 0.0)
            proud = float((Ms[:3, 3] - want_o) @ hn)
            ahead, who = free_ahead(si, FINAL[si], {i: X for i, X in solid_final.items()})
            if proud <= 0.05:                    # head seated: the tip must not be sitting on anything
                if ahead < 0.5:
                    problem(f'{where}: {si} bottoms out, its tip is {ahead:.1f} mm from {ITEMS[who]["name"]} with the head seated')
            else:                                # head proud: a screw that presses on something through the nut
                jacks.append((si, part, proud, ahead, ITEMS[who]['name'] if who else 'nothing'))
                if who is None:
                    problem(f'{where}: {si} stands {proud:.1f} mm proud but its tip presses on nothing')
                elif proud - ahead < 0.5:
                    problem(f'{where}: {si} bottoms out, its head lands {proud - ahead:.1f} mm after its tip reaches {ITEMS[who]["name"]}')
        # the nut goes in before its screw, along a free path
        kn, tn0, tn1 = act_span(ni); ks, ts0, _ = act_span(si)
        if (kn, tn1) > (ks, ts0 + 1e-6):
            problem(f'{where}: the nut ({ni}, step {kn}) goes in after its screw ({si}, step {ks})')
        sc = scene(kn, tn1 + 1e-3)
        Xn = sc[ni][0]
        dw = Xn[:3, 1]; zw = Xn[:3, 2]
        X0 = Xn.copy(); X0[:3, 3] = Xn[:3, 3] + zw * (t - NUT_T) / 2          # centred in the slot while it slides
        s_max = h['open_len'] + NUT_RC + 0.5                                   # until it is clear of the part
        lo_s, hi_s = world_bbox('proto_m3_nut', X0)
        X1 = X0.copy(); X1[:3, 3] = X0[:3, 3] + dw * s_max
        lo1, hi1 = world_bbox('proto_m3_nut', X1)
        lo_s = np.minimum(lo_s, lo1); hi_s = np.maximum(hi_s, hi1)
        cand = []
        for oi, (Xo, _) in sc.items():
            if oi == ni:
                continue
            lo2, hi2 = world_bbox(ITEMS[oi]['mesh'], Xo)
            if np.any(lo_s > hi2) or np.any(lo2 > hi_s) or MAN[ITEMS[oi]['mesh']] is None:
                continue
            cand.append((oi, MAN[ITEMS[oi]['mesh']].transform(Xo[:3, :])))
        worst = (0.0, None, 0.0)
        for s_ in np.arange(0.0, s_max + 1e-9, 0.5):
            Xs = X0.copy(); Xs[:3, 3] = X0[:3, 3] + dw * s_
            mn = MAN['proto_m3_nut'].transform(Xs[:3, :])
            for oi, m in cand:
                v = (mn ^ m).volume()
                if v > worst[0]:
                    worst = (v, oi, s_)
        paths.append((worst[0], ni, kn))
        if worst[0] > 0.1:
            problem(f'{where}: in step {kn} "{STEPS[kn]["title"]}" the nut ({ni}) cannot slide in, it meets '
                    f'{ITEMS[worst[1]]["name"]} ({worst[1]}) {worst[2]:.1f} mm out of its seat ({worst[0]:.1f} mm3)')
        if len(problems) == bad:
            slot_ok += 1
say(f'  {n_slots} nut slots in the CAD, {slot_ok} with exactly one nut seated, flats along the slot, exactly one screw on its '
    f'axis that goes through the nut and does not bottom out, the nut in first along a free path')
if engage:
    lo_e = min(engage)
    say(f'  screw tips past their nuts: {lo_e[0]:.2f} mm least ({lo_e[1]}), {max(engage)[0]:.2f} mm most')
for si, part, proud, ahead, who in jacks:
    say(f'    {ITEMS[si]["name"]} ({si}) in {part} presses on {who}: head {proud:.1f} mm proud, tip {ahead:.1f} mm from it')
if paths:
    say(f'  nut paths: largest overlap on the way in {max(paths)[0]:.2f} mm3 (allowed 0.1)')

# ---------------------------------------------------------------- 2 counts
say('\n2  Fastener totals against the parts list')
# BOM.md counts the yaw shaft's nut in its own row, not in the slot nuts' row
BOM_ROWS = [(r'M2×6 countersunk', ['M2x6 countersunk']),
            (r'M3×12 socket head, steel', ['M3x12 socket head, steel']),
            (r'M3×12 socket head, aluminium', ['M3x12 socket head, aluminium']), (r'M3 hex nut', ['M3 hex nut']),
            (r'M3×30 socket head', ['M3x30 socket head']),                 # yaw bolt 1 + one core screw in each shoulder pinion
            (r'Yaw shaft nut', ['M3 nut (shaft bolt)']),                   # its own row: not one of the slot nuts
            (r'Double-sided foam mounting tape', ['Foam tape pad'])]
EXPECT = {}
bom_txt = open(os.path.join(HERE, '..', 'BOM.md'), encoding='utf-8').read()
mech = bom_txt.split('## Mechanical', 1)[1].split('\n## ', 1)[0]
for line in mech.splitlines():
    cells = [c.strip() for c in line.strip().strip('|').split('|')]
    if len(cells) < 2 or not cells[1].isdigit():
        continue
    rows = [names for pat, names in BOM_ROWS if re.match(pat + r'(\s|,|$)', cells[0])]
    if len(rows) > 1:
        problem(f'BOM.md row "{cells[0]}" matches {len(rows)} fastener patterns')
    for names in rows[:1]:
        for nm in names:
            if nm in EXPECT:
                problem(f'BOM.md has two rows for {nm}')
            EXPECT[nm] = int(cells[1])
for pat, names in BOM_ROWS:
    if names[0] not in EXPECT:
        problem(f'BOM.md has no row matching "{pat}"')
say('  (counts read from BOM.md, "Mechanical")')
cnt = defaultdict(int)
for it in ITEMS.values():
    if it['proto'] or it['name'] == 'Foam tape pad':
        cnt[it['name']] += 1
for nm in sorted(set(cnt) | set(EXPECT)):
    flag = '' if cnt[nm] == EXPECT.get(nm) else '   <- parts list says %s' % EXPECT.get(nm)
    say(f'  {cnt[nm]:3d} x {nm}{flag}')
    if flag:
        problem(f'{nm}: guide has {cnt[nm]}, parts list {EXPECT.get(nm)}')
others = defaultdict(int)
for it in ITEMS.values():
    if not it['proto']:
        others[it['name']] += 1
say('  other items: ' + ', '.join(f'{v} x {k}' if v > 1 else k for k, v in others.items()))

listed = defaultdict(int)
for st in STEPS:
    for pr in st['parts']:
        listed[pr['name']] += pr['n']
names_all = defaultdict(int)
for it in ITEMS.values():
    names_all[it['name']] += 1
bad_list = [(nm, listed[nm], names_all[nm]) for nm in set(listed) | set(names_all) if listed[nm] != names_all[nm]]
say(f'  step parts lists: {sum(listed.values())} entries for {len(ITEMS)} items' + ('' if bad_list else ', each item listed once'))
for nm, a_, b_ in bad_list:
    problem(f'step parts lists show {a_} x {nm}, the build has {b_}')

# the printed totals in BOM.md against out/parts_info.json (the mass estimates of the parts as built)
_pi = json.load(open(os.path.join(HERE, '..', 'out', 'parts_info.json')))
for _tag, _key in (('30', 'est_mass_g_30pct'), ('50', 'est_mass_g_50pct')):
    _want = sum(p[_key] * p.get('qty', 1) for n_, p in _pi.items() if n_ != 'fit_coupon')
    _m = re.search(r'\*\*Total \(without the coupon\)\*\*\s*\|\s*\|\s*\*\*(\d+) g\*\*\s*\|\s*\*\*(\d+) g\*\*', bom_txt)
    _got = float(_m.group(1 if _tag == '30' else 2)) if _m else None
    say(f'  printed total at {_tag} % infill: BOM.md {_got} g, parts_info.json {_want:.0f} g')
    if _got is None or abs(_got - _want) > 1.0:
        problem(f'BOM.md printed total at {_tag} % infill is {_got} g, out/parts_info.json says {_want:.1f} g')
for _n in _pi:
    if _n not in ('fit_coupon',) and f'| {_n} ' not in bom_txt and f'| {_n}_L / _R ' not in bom_txt and f'| {_n[:-2]}_L / _R' not in bom_txt \
            and not any(f'{_n.rsplit("_", 1)[0]}_L / _R' in line for line in bom_txt.splitlines()) and not (_n.startswith('finger_') and 'finger_L / finger_R' in bom_txt):
        problem(f'printed part {_n} is not in the BOM.md printed table')

# ---------------------------------------------------------------- seated overlaps (allowed)
say('\n3  Nothing passes through anything')
seated = {}
ids = list(ITEMS)
for a_ in range(len(ids)):
    for b_ in range(a_ + 1, len(ids)):
        i, j = ids[a_], ids[b_]
        v = overlap(ITEMS[i]['mesh'], FINAL[i], ITEMS[j]['mesh'], FINAL[j])
        if v > 0.05:
            seated[frozenset((i, j))] = v


def threads_in(i, j):
    """A screw running into a servo case or a horn: modelled solid, cut by the thread in life."""
    a, b = ITEMS[i], ITEMS[j]
    for f, o in ((a, b), (b, a)):
        if f['proto'] in SCREW_PROTOS and o['kind'] in ('servo', 'horn'):
            return True
    return False


OWN = {'m3_shaft_nut': {'yaw_shaft'}}


def by_design(i, j):
    ki, kj = ITEMS[i], ITEMS[j]
    pi, pj = ki['proto'], kj['proto']
    if pi and pj:
        return True                    # screw through its nut, or two fasteners in one hole
    if pi or pj:
        f, o = (ki, kj) if pi else (kj, ki)
        if HOST.get(f['id']) == o['id'] or o['id'] in OWN.get(f['proto'], ()) or threads_in(f['id'], o['id']) \
                or (o['kind'] in ('pcb', 'pcb2') and f['proto'] in ('m2x6_flat',)):    # bought boards are modelled without their holes
            return True                # in its own hole, slot, pocket or recess, or cutting its thread into a servo/horn
        return False                   # a fastener in any other part is too long or in the wrong place
    names = {ki['mesh'], kj['mesh']}
    if any(n.startswith('bearing') for n in names):
        return True                    # 608 press fit
    return False


unexpected = [(ITEMS[i]['name'] + f' ({i})', ITEMS[j]['name'] + f' ({j})', v) for (i, j), v in ((tuple(k), v) for k, v in seated.items())
              if not by_design(i, j) and v > 1.0]
say(f'  seated overlaps: {len(seated)} pairs touch or overlap once built, {len(unexpected)} of them not a fastener in its own '
    f'hole, a thread, or a press fit, by more than 1 mm3')
for a, b, v in sorted(unexpected, key=lambda x: -x[2]):
    say(f'    {v:8.1f} mm3  {a} / {b}')
    problem(f'parts overlap once built: {a} / {b} {v:.1f} mm3')

# along every act and mount
SAMPLES = 14


under = defaultdict(float)
worst_by_step = {}
for k, st in enumerate(STEPS):
    if st['overview']:
        continue
    movers = []    # (label, [ids], t_start, t_end)
    for a in st['acts']:
        for j, i in enumerate(a['ids']):
            ti = a['t0'] + a['stagger'] * j
            movers.append((ITEMS[i]['name'] + ' (' + i + ')', [i], ti, ti + a['dur']))
    for g, Gd in GROUPS.items():
        if Gd['step'] == k:
            mem = [i for i, it in ITEMS.items() if it['group'] == g and it['step'] <= k]
            movers.append(('sub-assembly ' + g, mem, Gd['t0'], Gd['t0'] + Gd['dur']))
    for i_, it_ in ITEMS.items():          # assembly aids coming off again (the timing rests)
        gn = it_.get('gone')
        if gn and gn['step'] == k:
            movers.append((it_['name'] + ' (' + i_ + ') coming off', [i_], gn['t0'], gn['t0'] + gn['dur']))
    if st.get('q_from'):                   # the arm swings while an assembly aid is still on it: the aid must clear every part through the whole swing
        for i_, it_ in ITEMS.items():
            gn = it_.get('gone')
            if gn and gn['step'] == k:
                movers.append((it_['name'] + ' (' + i_ + ') while the arm swings', [i_], st['q_t0'], st['q_t0'] + st['q_dur']))
    hk = (st.get('hold') or {}).get('keys') or []
    if len(hk) > 1:
        held = [i for i, it in ITEMS.items() if it['link'] == 'base' and not it['group'] and it['step'] is not None and it['step'] <= k]
        movers.append(('lifting or lowering the base', held, hk[0]['t'], hk[-1]['t']))
    for label, mids, t0, t1 in movers:
        worst = {}
        # sample finely enough that nothing can jump a 2 mm wall between two looks
        probe = [item_state(mids[0], k, t0 + (t1 - t0) * s / 60)[1] for s in range(61)]
        v0 = MESH[ITEMS[mids[0]]['mesh']].vertices
        rad = 400.0 if len(mids) > 1 else float(np.linalg.norm(v0 - v0.mean(0), axis=1).max())
        travel = 0.0
        for A_, B_ in zip(probe[:-1], probe[1:]):
            if A_ is None or B_ is None:
                continue
            dR = A_[:3, :3].T @ B_[:3, :3]
            ang = math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2)))
            travel += np.linalg.norm(B_[:3, 3] - A_[:3, 3]) + ang * rad
        n_s = int(min(500, max(SAMPLES, travel / 1.5)))
        for s in range(n_s + 1):
            t = t0 + (t1 - t0) * s / n_s
            sc = scene(k, t)
            for mi in mids:
                if mi not in sc:
                    continue
                Xm = sc[mi][0]
                lz = lowest(ITEMS[mi]['mesh'], Xm)
                if lz < TABLE_Z - 0.5:
                    under[(k, label)] = max(under[(k, label)], TABLE_Z - lz)
                for oi, (Xo, _) in sc.items():
                    if oi in mids or threads_in(mi, oi):
                        continue
                    v = overlap(ITEMS[mi]['mesh'], Xm, ITEMS[oi]['mesh'], Xo)
                    if v <= 0.0:
                        continue
                    allow = seated.get(frozenset((mi, oi)), 0.0) + 1.0
                    if v > allow:
                        key = (mi, oi)
                        if key not in worst or v > worst[key][0]:
                            worst[key] = (v, t, allow - 1.0)
        for (mi, oi), (v, t, sv) in sorted(worst.items(), key=lambda x: -x[1][0])[:6]:
            problem(f'step {k} "{st["title"]}": {label} — {ITEMS[mi]["name"]} cuts {v:.1f} mm3 into {ITEMS[oi]["name"]} '
                    f'({oi}) at t={t:.2f} s (seated overlap {sv:.1f})')
    say(f'  step {k:2d} {st["title"]}: {len(movers)} moves checked')
for (k, label), dz in under.items():
    problem(f'step {k} "{STEPS[k]["title"]}": {label} goes {dz:.1f} mm under the table')

# ---------------------------------------------------------------- 4 staged groups
say('\n4  Sub-assemblies built beside the arm')
for g, Gd in GROUPS.items():
    k = Gd['step']
    mem = [i for i, it in ITEMS.items() if it['group'] == g]
    first = min(ITEMS[i]['step'] for i in mem)
    lows = []
    for kk in range(first, k + 1):
        sc = scene(kk, Gd['t0'] if kk == k else STEPS[kk]['dur'])
        lows += [lowest(ITEMS[i]['mesh'], sc[i][0]) for i in mem if i in sc]
    lo = min(lows)
    held = lo > TABLE_Z + 2.0
    say(f'  {g}: built in steps {first}-{k - 1 if k > first else k}, lowest point {lo - TABLE_Z:+.1f} mm above the table'
        + (' (held in the hand, not resting)' if held else ''))
    if lo < TABLE_Z - 0.3:
        problem(f'{g} sits under the table by {TABLE_Z - lo:.1f} mm')
# whole scene at the start and end of each step: nothing staged overlaps anything else
for k, st in enumerate(STEPS):
    if st['overview']:
        continue
    for t in (0.0, st['dur']):
        sc = scene(k, t); keys = list(sc)
        for a_ in range(len(keys)):
            for b_ in range(a_ + 1, len(keys)):
                i, j = keys[a_], keys[b_]
                if sc[i][1] or sc[j][1] or threads_in(i, j):
                    continue
                v = overlap(ITEMS[i]['mesh'], sc[i][0], ITEMS[j]['mesh'], sc[j][0])
                if v > seated.get(frozenset((i, j)), 0.0) + 1.0:
                    problem(f'step {k} at t={t:.1f}: {ITEMS[i]["name"]} and {ITEMS[j]["name"]} overlap {v:.1f} mm3 at rest')

# ---------------------------------------------------------------- 5 tool access
say('\n5  Every screw can be reached')
DRIVE = {p: 1.6 for p in SCREW_PROTOS}          # 3.2 mm driver shaft or hex key, straight out from the head
LEN = 60.0
access = []
for i, it in ITEMS.items():
    p = it['proto']
    if p not in DRIVE:
        continue
    k, a, j = ACT_OF[i]
    t = a['t0'] + a['stagger'] * j + a['dur'] + 1e-3
    sc = scene(k, t)
    X = sc[i][0]
    zmin = float(MESH[it['mesh']].vertices[:, 2].min())
    r = DRIVE[p]
    z = X[:3, 2]                      # local z: from the head into the work; the tool comes from -z
    head = X[:3, 3] + z * zmin
    # table: free length until the line meets the table plane
    free_table = LEN
    if -z[2] < -1e-6:
        free_table = min(LEN, (head[2] - TABLE_Z - r) / z[2]) if z[2] > 0 else LEN
    blockers = {}
    free = LEN
    for oi, (Xo, _) in sc.items():
        if oi == i or threads_in(i, oi):
            continue
        lo2, hi2 = world_bbox(ITEMS[oi]['mesh'], Xo)
        # quick reject with the tool's bbox
        tip = head - z * LEN
        tlo = np.minimum(head, tip) - r; thi = np.maximum(head, tip) + r
        if np.any(tlo > hi2) or np.any(lo2 > thi):
            continue
        # walk out in 2 mm slabs
        for s0 in np.arange(0.3, LEN, 2.0):
            if s0 >= free:
                break
            Tc = np.eye(4); Tc[:3, :3] = X[:3, :3]; Tc[:3, 3] = head - z * (s0 + 2.0)
            cylm = mf.Manifold.cylinder(2.0, r, r, 24).transform(Tc[:3, :])
            if (cylm ^ MAN[ITEMS[oi]['mesh']].transform(Xo[:3, :])).volume() > 0.02:
                free = s0; blockers[oi] = s0
                break
    free = min(free, free_table)
    who = sorted(blockers.items(), key=lambda x: x[1])
    access.append((free, i, it['name'], k, ITEMS[who[0][0]]['name'] if who and who[0][1] <= free else ('table' if free_table <= free else '')))
access.sort()
tight = [x for x in access if x[0] < 25]
say(f'  {len(access)} screws; {len(access) - len(tight)} have 25 mm or more of straight-line room for the tool')
for free, i, nm, k, who in tight:
    host = STEPS[k]['title']
    say(f'    {free:5.1f} mm  {nm} ({i}) in step {k} "{host}", stopped by {who}')
    if free < 20:
        problem(f'{nm} ({i}) in step {k}: only {free:.1f} mm of room for the tool before {who}')

# ---------------------------------------------------------------- 6 joint moves
say('\n6  Joint moves stay above the table')
for k, st in enumerate(STEPS):
    if not st['q_from']:
        continue
    lo = 1e9
    for s in range(21):
        t = st['q_t0'] + st['q_dur'] * s / 20
        sc = scene(k, t)
        lo = min(lo, min(lowest(ITEMS[i]['mesh'], X) for i, (X, _) in sc.items() if ITEMS[i]['link'] != 'base'))
    say(f'  step {k} {st["title"]}: lowest moving point {lo - TABLE_Z:.1f} mm above the table')
    if lo < TABLE_Z + 1:
        problem(f'step {k}: the arm reaches the table during the joint move')

# ---------------------------------------------------------------- 7 the camera sees each step's new parts
# cad/render.py casts its rays through trimesh, which needs the rtree package (or embreex for embree)
import importlib.util
RAYS = any(importlib.util.find_spec(m) is not None for m in ('rtree', 'embreex'))
NOT_RUN = []
if not RAYS:
    NOT_RUN.append('7')
    say("\n7  Each step's camera shows its new parts: NOT RUN. cad/render.py casts rays through trimesh, which needs "
        'the rtree package (or embreex); neither is installed in this Python.')
else:
    say("\n7  Each step's camera shows its new parts")
    sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
    from render import cast, look_at, save, edges_overlay


    def cam_eye(cam):
        az, el = math.radians(cam['az']), math.radians(cam['el'])
        tg = np.array(cam['target'], float)
        return tg + cam['dist'] * np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)]), tg


    VW, VH = 160, 120
    for k, st in enumerate(STEPS):
        fresh = [i for a in st['acts'] for i in a['ids']]
        fresh += [i for i, it in ITEMS.items() if it['group'] and GROUPS[it['group']]['step'] == k]
        if st['overview'] or not fresh:
            continue
        fresh = set(fresh)
        eye, tg = cam_eye(st['cam'])
        _, f, r, u = look_at(eye, tg)
        best = (-1.0, 0, 0.0); near = 1e9
        for tt in (0.4 * st['dur'], 0.7 * st['dur'], st['dur']):
            sc = scene(k, tt)
            every, mine = [], []
            for i, (X, _) in sc.items():
                m = MESH[ITEMS[i]['mesh']].copy(); m.apply_transform(X)
                every.append((m, (0.5, 0.5, 0.5)))
                if i in fresh:
                    mine.append((m, (0.5, 0.5, 0.5)))
            if not mine:
                continue
            _, d_all = cast(every, eye, f, r, u, VW, VH, 35)
            _, d_new = cast(mine, eye, f, r, u, VW, VH, 35)
            want_ = np.isfinite(d_new)
            seen_ = want_ & np.isfinite(d_all) & (np.abs(d_all - d_new) < 0.5)
            fr_ = seen_.sum() / max(1, want_.sum())
            if fr_ > best[0]:
                best = (fr_, int(want_.sum()), tt)
            if np.isfinite(d_all).any():
                near = min(near, float(np.nanmin(d_all)))
        frac, npx, tbest = best
        class _W:                                       # pixel count of the best moment
            def __init__(s_, n): s_.n = n
            def sum(s_): return s_.n
        want = _W(npx)
        say(f'  step {k:2d} {st["title"]}: up to {100 * frac:3.0f} % of the new parts in view ({int(want.sum())} px at t={tbest:.1f} s), nearest surface {near:.0f} mm')
        if near < 30:
            problem(f'step {k}: the camera is inside or against a part ({near:.0f} mm away)')
        if want.sum() < 8:
            problem(f'step {k}: the new parts are almost out of the picture ({int(want.sum())} px at {VW}x{VH})')
        elif frac < 0.35:
            problem(f'step {k}: only {100 * frac:.0f} % of the new parts can be seen from the step\'s camera')

# ---------------------------------------------------------------- 8 storyboard
if PICTURES and not RAYS:
    NOT_RUN.append('8')
    say('\n8  Storyboard: NOT RUN, for the same reason (rtree missing); storyboard/ was left as it was.')
elif PICTURES:
    from PIL import Image, ImageDraw
    COL = {'pla': (0.93, 0.55, 0.16), 'servo': (0.2, 0.2, 0.23), 'horn': (0.85, 0.85, 0.85), 'metal': (0.7, 0.72, 0.75),
           'steel': (0.55, 0.57, 0.6), 'brass': (0.8, 0.65, 0.3), 'tape': (0.93, 0.9, 0.8), 'rubber': (0.15, 0.15, 0.15), 'pcb': (0.1, 0.45, 0.25),
           'pcb2': (0.15, 0.25, 0.55), 'dark': (0.25, 0.25, 0.25)}
    NEW = (0.1, 0.65, 0.95)
    od = os.path.join(HERE, 'storyboard'); os.makedirs(od, exist_ok=True)
    W, H = 440, 330

    def shot(k, t, cam):
        sc = scene(k, t); ms = []
        for i, (X, mov) in sc.items():
            m = MESH[ITEMS[i]['mesh']].copy(); m.apply_transform(X)
            new = (ITEMS[i]['step'] == k or (ITEMS[i]['group'] and GROUPS[ITEMS[i]['group']]['step'] == k)) and not STEPS[k]['overview']
            ms.append((m, NEW if new else COL.get(ITEMS[i]['kind'], (0.6, 0.6, 0.6))))
        az, el = math.radians(cam['az']), math.radians(cam['el'])
        tg = np.array(cam['target']); d = cam['dist']
        eye = tg + d * np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
        if eye[2] > TABLE_Z:       # the page's table is a one-sided plane: from underneath you see through it (steps 3 and 4 look up at the base)
            tb = trimesh.creation.box((900, 900, 1)); tb.apply_translation((0, 0, TABLE_Z - 0.5)); ms.append((tb, (0.93, 0.93, 0.9)))
        _, f, r, u = look_at(eye, tg)
        img, depth = cast(ms, eye, f, r, u, W, H, 35)
        return edges_overlay(img, depth)

    for k, st in enumerate(STEPS):
        t0 = min([a['t0'] for a in st['acts']] + [g['t0'] for g in GROUPS.values() if g['step'] == k] + [0.0])
        mid = 0.5 * (t0 + st['dur'])
        frames = [shot(k, t0 + 0.05 if not st['overview'] else 0.0, st['cam'])]
        if st['acts'] or st['q_from'] or any(g['step'] == k for g in GROUPS.values()):
            frames += [shot(k, mid, st['cam']), shot(k, st['dur'], st['cam'])]
        im = Image.new('RGB', (W * len(frames), H + 24), 'white')
        for n, fr in enumerate(frames):
            im.paste(Image.fromarray((np.clip(fr, 0, 1) * 255).astype(np.uint8)), (W * n, 24))
        ImageDraw.Draw(im).text((8, 6), f'{k}. {st["title"]}   (start / middle / end, new parts blue)', fill=(0, 0, 0))
        im.save(os.path.join(od, f'step_{k:02d}.png'))
        print('  storyboard', k)
    say(f'\n8  Storyboard written to storyboard/step_00.png ... step_{len(STEPS) - 1:02d}.png')

if NOT_RUN:
    say('\n' + ('No problems found' if not problems else f'{len(problems)} problems') + ' in the checks that ran; not run: '
        + ', '.join(NOT_RUN) + ' (rtree missing). The exit status is 0 only when every check ran and passed.')
else:
    say('\n' + ('No problems found.' if not problems else f'{len(problems)} problems.'))
open(os.path.join(HERE, 'verify_report.txt'), 'w').write('\n'.join(report) + '\n')
sys.exit(1 if problems else (3 if NOT_RUN else 0))
