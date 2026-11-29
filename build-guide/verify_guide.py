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
  1  every screw / insert hole the CAD cuts (holes.json) has exactly one fastener in it, on its axis
  2  fastener totals match the parts list
  3  nothing moves through anything: along every act and every mount, the overlap volume between the
     moving thing and everything else on screen never exceeds the overlap the same pair has once seated
     (press fits, threads into servo cases and heat-set inserts overlap by design and are allowed for)
  4  nothing goes under the table, staged sub-assemblies rest on it or are held clear of the arm
  5  every screw and insert can be reached: a 3.2 mm driver shaft (4.4 mm iron for inserts) straight out
     from the head, against everything on screen when it is driven, table included
  6  the joint moves in the last steps keep every part above the table
  7  storyboard/step_NN.png: each step's start and end, new parts highlighted (for a reviewer to look at)

Run: python verify_guide.py [--no-pictures]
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
        A = np.eye(4); A[:3, 3] = J['o']; A[:3, :3] = rot(J['axis'], q.get(link, 0.0))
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
    """The step's turn of the whole base (block on its back for the screws and feet underneath)."""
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
say('\n1  Every hole has its fastener')
SCREW = {'m2_csk', 'm2_pan', 'm3_cb'}
fast_by_host = defaultdict(list)
for i, it in ITEMS.items():
    if it['proto']:
        fast_by_host[it['link']].append(it)
n_holes = 0; n_missing = 0
HOST = {}          # fastener id -> the part whose hole it sits in
for part, hl in HOLES.items():
    host_link = ITEMS[part]['link']
    for h in hl:
        n_holes += 1
        p = np.array(h['p'], float); n = np.array(h['n'], float); n /= np.linalg.norm(n)
        if h['kind'] == 'm3_insert':
            want_o, want_z = p, n
        elif h['kind'] == 'm2_csk':
            want_o, want_z = p, -n
        else:
            want_o, want_z = p - n * h['cb'], -n
        hits = []
        for it in ITEMS.values():
            if not it['proto']:
                continue
            o = it['M4'][:3, 3]; z = it['M4'][:3, 2]
            if it['link'] != host_link:
                continue
            if h['kind'] == 'm3_insert' and it['proto'] == 'm3_insert':
                if np.linalg.norm(o - want_o) < 0.02 and z @ want_z > 0.9999:
                    hits.append(it['id'])
            elif h['kind'] != 'm3_insert' and it['proto'] not in ('m3_insert', 'm3x6_grub', 'm3_nut', 'm3_nyloc', 'foot'):
                if np.linalg.norm(o - want_o) < 0.02 and z @ want_z > 0.9999:
                    hits.append(it['id'])
        # the item's link must be the link the hole's part rides on: compare in the item's own link frame
        if len(hits) == 1:
            HOST[hits[0]] = part
        if len(hits) != 1:
            n_missing += 1
            problem(f'{part} {h["kind"]} hole at {np.round(p, 2).tolist()} has {len(hits)} fasteners {hits}')
for it in ITEMS.values():          # fasteners placed into pilot holes the hole list doesn't record (camera board)
    if it.get('host'):
        HOST.setdefault(it['id'], it['host'])
# grubs: each sits on an insert's axis
grubs = [it for it in ITEMS.values() if it['proto'] == 'm3x6_grub']
ins = [it for it in ITEMS.values() if it['proto'] == 'm3_insert']
for gi in grubs:
    o = gi['M4'][:3, 3]; z = gi['M4'][:3, 2]
    ok = [x['id'] for x in ins if x['link'] == gi['link'] and abs(z @ x['M4'][:3, 2]) > 0.9999
          and np.linalg.norm(np.cross(o - x['M4'][:3, 3], z)) < 0.02]
    if len(ok) != 1:
        problem(f'grub {gi["id"]} is not on exactly one insert axis ({ok})')
    else:
        HOST[gi['id']] = HOST.get(ok[0])
say(f'  {n_holes} holes in the CAD, {n_holes - n_missing} with exactly one fastener; {len(grubs)} grub screws on insert axes')

# ---------------------------------------------------------------- 2 counts
say('\n2  Fastener totals against the parts list')
BOM_ROWS = [(r'M2×8 flat', ['M2x8 flat head']), (r'M2×6 countersunk', ['M2x6 countersunk']),
            (r'M2×5 countersunk', ['M2x5 countersunk']), (r'M2×5 pan head', ['M2x5 pan head']),
            (r'M3×8 socket head', ['M3x8 socket head']), (r'M3 heat-set insert', ['M3 heat-set insert']),
            (r'M3 grub screw', ['M3x6 grub screw']), (r'M3×30 socket head \+ M3 nut', ['M3x30 socket head', 'M3 nut']),
            (r'M3×16 countersunk \+ M3 nyloc', ['M3x16 countersunk', 'M3 nyloc nut']),
            (r'Stick-on rubber', ['Rubber foot 20 x 5'])]
EXPECT = {}
bom_txt = open(os.path.join(HERE, '..', 'BOM.md'), encoding='utf-8').read()
mech = bom_txt.split('## Mechanical', 1)[1].split('\n## ', 1)[0]
for line in mech.splitlines():
    cells = [c.strip() for c in line.strip().strip('|').split('|')]
    if len(cells) < 2 or not cells[1].isdigit():
        continue
    for pat, names in BOM_ROWS:
        if re.match(pat, cells[0]):
            for nm in names:
                EXPECT[nm] = int(cells[1])
for pat, names in BOM_ROWS:
    if names[0] not in EXPECT:
        problem(f'BOM.md has no row matching "{pat}"')
say('  (counts read from BOM.md, "Mechanical")')
cnt = defaultdict(int)
for it in ITEMS.values():
    if it['proto']:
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

# ---------------------------------------------------------------- seated overlaps (allowed)
say('\n3  Nothing passes through anything')
last = len(STEPS) - 1
FINAL = {}
T_home = fk(STEPS[last - 3]['q'])     # a build step: arm at home, every item seated once the build is done
for i, it in ITEMS.items():
    FINAL[i] = T_home[it['link']] @ it['M4']
seated = {}
ids = list(ITEMS)
for a_ in range(len(ids)):
    for b_ in range(a_ + 1, len(ids)):
        i, j = ids[a_], ids[b_]
        v = overlap(ITEMS[i]['mesh'], FINAL[i], ITEMS[j]['mesh'], FINAL[j])
        if v > 0.05:
            seated[frozenset((i, j))] = v


def threads_in(i, j):
    """A screw or grub running into a servo case, a horn or an insert: modelled solid, cut by the thread in life."""
    a, b = ITEMS[i], ITEMS[j]
    for f, o in ((a, b), (b, a)):
        if f['proto'] and f['proto'] not in ('m3_insert', 'foot') and o['kind'] in ('servo', 'horn', 'brass'):
            return True
    return False


OWN = {'m3_nut': {'yaw_shaft'}, 'foot': {'base_block'}, 'm3x6_grub': {'tube_mast', 'tube_boom'}}


def by_design(i, j):
    ki, kj = ITEMS[i], ITEMS[j]
    pi, pj = ki['proto'], kj['proto']
    if pi and pj:
        return True                    # screw in an insert or a nut, or two fasteners in one hole
    if pi or pj:
        f, o = (ki, kj) if pi else (kj, ki)
        if HOST.get(f['id']) == o['id'] or o['id'] in OWN.get(f['proto'], ()) or threads_in(f['id'], o['id']) \
                or (o['kind'] in ('pcb', 'pcb2') and f['proto'] in ('m2x5_pan',)):    # bought boards are modelled without their holes
            return True                # in its own hole, pocket or recess, or cutting its thread into a servo/horn/insert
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
    hk = (st.get('hold') or {}).get('keys') or []
    if len(hk) > 1:
        held = [i for i, it in ITEMS.items() if it['link'] == 'base' and not it['group'] and it['step'] is not None and it['step'] <= k]
        movers.append(('turning the base over', held, hk[0]['t'], hk[-1]['t']))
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
                if lz < TABLE_Z - 0.5 and not (ITEMS[mi]['proto'] == 'foot' and label != 'turning the base over'):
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
say('\n5  Every screw and insert can be reached')
DRIVE = {'m2x8_flat': 1.6, 'm2x6_flat': 1.6, 'm2x5_flat': 1.6, 'm2x5_pan': 1.6, 'm3x8_socket': 1.6, 'm3x30_socket': 1.6,
         'm3x16_flat': 1.6, 'm3x6_grub': 1.4, 'm3_insert': 2.2}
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
        if oi == i or threads_in(i, oi):      # a grub's key goes down the insert's thread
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
say(f'  {len(access)} screws and inserts; {len(access) - len(tight)} have 25 mm or more of straight-line room for the tool')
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
if PICTURES:
    from PIL import Image, ImageDraw
    COL = {'pla': (0.93, 0.55, 0.16), 'servo': (0.2, 0.2, 0.23), 'horn': (0.85, 0.85, 0.85), 'metal': (0.7, 0.72, 0.75),
           'steel': (0.55, 0.57, 0.6), 'brass': (0.8, 0.65, 0.3), 'rubber': (0.15, 0.15, 0.15), 'pcb': (0.1, 0.45, 0.25),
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
        tb = trimesh.creation.box((900, 900, 1)); tb.apply_translation((0, 0, TABLE_Z - 0.5)); ms.append((tb, (0.93, 0.93, 0.9)))
        az, el = math.radians(cam['az']), math.radians(cam['el'])
        tg = np.array(cam['target']); d = cam['dist']
        eye = tg + d * np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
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

say('\n' + ('No problems found.' if not problems else f'{len(problems)} problems.'))
open(os.path.join(HERE, 'verify_report.txt'), 'w').write('\n'.join(report) + '\n')
sys.exit(1 if problems else 0)
