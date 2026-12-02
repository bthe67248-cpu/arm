"""v3 copy of build-guide/holes.py (that one still imports the removed spring_mount and is not the CAD pass's to edit): same recorder, also patching shoulder.py,
writes out/holes_v3.json.
Records every screw hole and captive-nut slot the CAD cuts, per part, in the part's own (link) frame.
Writes holes.json: {part: [{kind, p, n, depth, cb, ...}]}.

  m2_csk, m2_pan, m3_cb  screw holes cut with the cad/lib.py helpers: p = point on the outer surface (where the
                         head seats, before the counterbore), n = outward normal, as in cad/lib.py
  m3_nut_slot            m3_nut_slot() calls: p = nut centre, n = screw axis (from the screw head toward the nut),
                         d_open = direction the nut slides out of the slot, open_len = nut centre to the part surface,
                         t / af = slot thickness and width; screw_part / screw_kind name the hole of its screw
  m3_clear               a plain M3 clearance cylinder (cut with cyl(), not a helper) that carries the screw of a
                         nut slot when no m3_cb hole of another part does: p = where it opens on the head-side surface,
                         n = outward normal, depth = from there to the end of the cylinder

The screws of the nut slots are found by axis: an m3_cb hole of any part on the same link whose axis runs
through the nut centre (tower flange, link plates, gripper cover), otherwise the plain clearance cylinder of the
slot's own part (mast clamp in the block, mast corner, A010 holder). The surface of a plain hole is found by
casting rays at its sides against the part's mesh in out/mesh_cache.pkl (read only)."""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))     # cad/
sys.path.insert(0, HERE)
import numpy as np
import lib
import parts as P
import shoulder as SHD
from params import M3_CLEAR, M3_NUT_SLOT_T, M3_NUT_SLOT_AF

REC = []
CYL = []
_real_cyl = lib.cyl


def r3(v, nd=3):
    return [round(float(x), nd) + 0.0 for x in v]


def recorder(kind, default_depth=None, default_cb=0.0):
    def f(p, n, depth=default_depth, cb=default_cb, **kw):
        n = np.array(n, float); n = n / np.linalg.norm(n)
        REC.append(dict(kind=kind, p=r3(p), n=r3(n, 4),
                        depth=None if depth is None else round(float(depth), 3), cb=round(float(cb), 3)))
        return []
    return f


def nut_slot(p_nut, n_screw, d_open, open_len, t=None, af=None):
    """Same arguments as lib.m3_nut_slot; d_open is made perpendicular to n_screw the same way."""
    n = np.array(n_screw, float); n /= np.linalg.norm(n)
    d = np.array(d_open, float); d = d - n * float(d @ n); d /= np.linalg.norm(d)
    REC.append(dict(kind='m3_nut_slot', p=r3(p_nut), n=r3(n, 4), d_open=r3(d, 4), open_len=round(float(open_len), 3),
                    t=round(float(M3_NUT_SLOT_T if t is None else t), 3), af=round(float(M3_NUT_SLOT_AF if af is None else af), 3),
                    depth=None, cb=0.0))
    return []


def cyl_rec(p0, d, r, h):
    """Real cylinder (it still gets cut); M3 clearance ones are noted so the screws of the nut slots can be found."""
    if abs(float(r) - M3_CLEAR / 2) < 1e-6:
        dd = np.array(d, float); dd /= np.linalg.norm(dd)
        CYL.append(dict(p0=np.array(p0, float), d=dd, h=float(h)))
    return _real_cyl(p0, d, r, h)


PATCH = {'m2_csk': recorder('m2_csk'), 'm2_pan': recorder('m2_pan', default_cb=0.0),
         'm3_cb': recorder('m3_cb', default_cb=3.0), 'm3_insert': recorder('m3_insert', default_depth=6.0),
         'm3_nut_slot': nut_slot}


def on_axis(q, p, n, tol=0.05):
    return float(np.linalg.norm(np.cross(np.asarray(q, float) - p, n))) < tol


def surface_along(mesh, p, n, s_from):
    """Where the solid starts along the axis (p, n) coming from s_from (head side, outside): first hit of rays cast
    parallel to the axis 2.3 mm off it (beside the 3.4 mm hole). Returns s (along n from p) or None."""
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = np.cross(n, a); e1 /= np.linalg.norm(e1); e2 = np.cross(n, e1)
    tri = np.asarray(mesh.triangles, float)
    v0, ed1, ed2 = tri[:, 0], tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    pv = np.cross(n, ed2); det = np.einsum('ij,ij->i', ed1, pv)
    ok = np.abs(det) > 1e-12
    hits = []
    for e in (e1, -e1, e2, -e2):                   # Moller-Trumbore, one ray against every triangle
        o = p + n * (s_from - 3.0) + 2.3 * e
        tv = o - v0
        u = np.einsum('ij,ij->i', tv, pv) / np.where(ok, det, 1.0)
        qv = np.cross(tv, ed1)
        w = (qv @ n) / np.where(ok, det, 1.0)
        tt = np.einsum('ij,ij->i', ed2, qv) / np.where(ok, det, 1.0)
        m = ok & (u >= 0) & (w >= 0) & (u + w <= 1) & (tt > 1e-6)
        if m.any():
            hits.append(s_from - 3.0 + float(tt[m].min()))
    if not hits:
        return None
    return float(np.median(hits))


def record_all():
    for k, f in PATCH.items():
        setattr(lib, k, f); setattr(P, k, f); setattr(SHD, k, f)
    P.cyl = cyl_rec; SHD.cyl = cyl_rec
    out, cyls = {}, {}
    for name, (fn, link, qty) in P.PARTS.items():
        REC.clear(); CYL.clear()
        fn()
        out[name] = list(REC); cyls[name] = list(CYL)
    # the screw of each nut slot
    import assembly as A
    meshes = A.load_meshes()                       # cached meshes only, never rebuilt here
    link_of = {name: v[1] for name, v in P.PARTS.items()}
    unmatched = []
    for name, recs in out.items():
        for r in [x for x in recs if x['kind'] == 'm3_nut_slot']:
            p = np.array(r['p']); n = np.array(r['n'])
            cb = [(other, h) for other, hs in out.items() if link_of[other] == link_of[name] for h in hs
                  if h['kind'] == 'm3_cb' and np.array(h['n']) @ n < -0.999 and on_axis(h['p'], p, n)
                  and (np.array(h['p']) - p) @ n < 0]
            if len(cb) == 1:
                r['screw_part'], r['screw_kind'] = cb[0][0], 'm3_cb'
                continue
            if cb:
                unmatched.append((name, r['p'], f'{len(cb)} m3_cb holes on its axis')); continue
            cands = []
            for c in cyls[name]:
                if abs(c['d'] @ n) < 0.999 or not on_axis(c['p0'], p, n):
                    continue
                s0 = float((c['p0'] - p) @ n); s1 = float((c['p0'] + c['d'] * c['h'] - p) @ n)
                if min(s0, s1) < -r['t'] / 2:
                    cands.append((min(s0, s1), max(s0, s1)))
            if len(cands) != 1:
                unmatched.append((name, r['p'], f'{len(cands)} plain clearance holes on its axis')); continue
            s_head, s_far = cands[0]
            s_surf = surface_along(meshes[name][1], p, n, s_head)
            if s_surf is None or not (s_head - 0.01 <= s_surf < -r['t'] / 2):
                unmatched.append((name, r['p'], f'no surface found for its clearance hole (got {s_surf})')); continue
            recs.append(dict(kind='m3_clear', p=r3(p + n * s_surf), n=r3(-n, 4), depth=round(s_far - s_surf, 3), cb=0.0))
            r['screw_part'], r['screw_kind'] = name, 'm3_clear'
    return out, unmatched


if __name__ == '__main__':
    h, unmatched = record_all()
    json.dump(h, open(os.path.join(HERE, '..', 'out', 'holes_v3.json'), 'w'), indent=0)
    for k, v in h.items():
        print(k, len(v))
        for r in v:
            extra = ''
            if r['kind'] == 'm3_nut_slot':
                extra = f" open {r['d_open']} {r['open_len']}  screw: {r.get('screw_part')} {r.get('screw_kind')}"
            print('   ', r['kind'], r['p'], r['n'], r['depth'], r['cb'], extra)
    for u in unmatched:
        print('NO SCREW FOUND for the nut slot in', u[0], 'at', u[1], ':', u[2])
    sys.exit(1 if unmatched else 0)
