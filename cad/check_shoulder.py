"""Checks for the v3 shoulder (second layout): gear mesh, interference sweeps, clearances.

usage: python check_shoulder.py mesh | grid | yaw | clear | all

  mesh   gear mesh: centre distance, pitch circles, overlap volume of each pinion with its plate at five q2 (and a negative control), free rotation
         (2D, from the real tooth outlines) at five q2
  grid   interference sweep over q2 -15..100 step 5 x q3 (-128, -100, -60, -20, 20) x q4 (-90, 0, 105) at yaw 0, every part against every part (0.5 mm3)
  yaw    yaw -115..115 step 5 at five arm poses: minimum distance from the turntable, cheeks and the whole arm to the mast tube, the boom, mast_corner and a010_holder
  clear  minimum distances of the shoulder's moving and fixed parts over the q2 range (the tight spots), and the standing clearances
"""
import sys, os, math, json, time
import numpy as np
import trimesh
from scipy.spatial import cKDTree
from shapely.geometry import Polygon
from shapely import affinity
from assembly import *
import shoulder as S

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'out')
d = math.radians
MESH = {}


def meshes():
    if not MESH:
        MESH.update(load_meshes())
    return MESH


def _pts(m, n):
    return np.vstack([m.vertices, m.sample(n)])


def min_dist(a, b, n=40000, k=300):
    """Distance between two meshes (not overlapping): KD tree on dense surface samples, then the exact point-to-surface distance for the closest candidates."""
    lo_a, hi_a = a.bounds; lo_b, hi_b = b.bounds
    gap = np.maximum(0, np.maximum(lo_a - hi_b, lo_b - hi_a))
    lb = float(np.linalg.norm(gap))
    pa, pb = _pts(a, n), _pts(b, n)
    tb = cKDTree(pb)
    dd, _ = tb.query(pa)
    idx = np.argsort(dd)[:k]
    best = float(dd.min())
    for (x, y, pts) in ((a, b, pa[idx]),):
        q = trimesh.proximity.ProximityQuery(y)
        best = min(best, float(np.abs(q.signed_distance(pts)).min()))
    ta = cKDTree(pa)
    dd2, _ = ta.query(pb)
    idx = np.argsort(dd2)[:k]
    q = trimesh.proximity.ProximityQuery(a)
    best = min(best, float(np.abs(q.signed_distance(pb[idx])).min()), float(dd2.min()))
    return max(best, lb)


def gear_mesh():
    print('== gear mesh ==')
    print('module %.2f, pressure angle %.1f, pinion %dT (profile shift %.2f), gear %dT; centre distance %.3f (nominal %.1f), pinion tip r %.3f, gear tip r %.2f'
          % (SH_GEAR['m'], SH_GEAR['pa_deg'], SH_GEAR['z_pinion'], SH_GEAR['x_pinion'], SH_GEAR['z_gear'], SH_CENTER_DIST,
             SH_GEAR['m'] * (SH_GEAR['z_pinion'] + SH_GEAR['z_gear']) / 2, SH_PINION_TIP, SH_GEAR['m'] * SH_GEAR['z_gear'] / 2 + SH_GEAR['m']))
    rp = SH_CENTER_DIST / 3.0; rg = 2 * rp
    print('operating pitch radii %.3f + %.3f = %.3f (pitch circles tangent: %s)' % (rp, rg, rp + rg, abs(rp + rg - SH_CENTER_DIST) < 1e-9))
    print('actual axis distance in the CAD: pinion link origin x = %.3f, shoulder axis x = 0 -> %.3f' % (SH_PINION_X, -SH_PINION_X))
    M = meshes()
    res = {}
    for q2 in (-15, 20, 42.5, 70, 100):
        pm = posed(M, [0, d(q2), 0, 0, 0, 0], names=['pinion_L', 'pinion_R', 'upper_arm_plate_L', 'upper_arm_plate_R'])
        res[q2] = [round(overlap_volume(pm['pinion_L'][1], pm['upper_arm_plate_L'][1]), 3), round(overlap_volume(pm['pinion_R'][1], pm['upper_arm_plate_R'][1]), 3)]
        print('q2 %6.1f: overlap volume pinion/plate L %.3f, R %.3f mm3' % (q2, res[q2][0], res[q2][1]))
    T = fk([0, d(42.5), 0, 0, 0, 0])
    pm = posed(M, [0, d(42.5), 0, 0, 0, 0], names=['upper_arm_plate_L'])
    for off in (3.0, 6.0):
        mm = M['pinion_L'][1].copy(); A = np.eye(4); A[:3, :3] = rot((0, -1, 0), d(off)); mm.apply_transform(A); mm.apply_transform(T['pinion'])
        print('negative control: pinion turned %.0f deg -> overlap %.1f mm3' % (off, overlap_volume(mm, pm['upper_arm_plate_L'][1])))
    pp = Polygon(S.pinion_pts()).buffer(0); gp = Polygon(S.gear_outline_pts()).buffer(0)
    for q2 in (-15, 20, 42.5, 70, 100):
        def area(delta):
            g = affinity.rotate(gp, q2, origin=(0, 0)); p = affinity.rotate(pp, -2 * (q2 - SH_Q2_TIMING) + delta, origin=(0, 0))
            return g.intersection(affinity.translate(p, SH_PINION_X, 0)).area
        free = [x for x in np.arange(-3, 3, 0.01) if area(x) < 1e-4]
        print('q2 %6.1f: free rotation of the pinion %.2f .. %.2f deg (%.2f deg, %.3f mm at the pitch circle) = %.2f deg at the joint'
              % (q2, min(free), max(free), max(free) - min(free), math.radians(max(free) - min(free)) * rp, (max(free) - min(free)) / 2))
    return res


def grid():
    print('== interference sweep (yaw 0) ==')
    M = meshes(); t0 = time.time()
    n = 0; hits = {}
    for q2 in range(-15, 101, 5):
        for q3 in (-128, -100, -60, -20, 20):
            for q4 in (-90, 0, 105):
                q = [0, d(q2), d(q3), d(q4), 0, 0]
                h = interference(M, q, tol=0.5)
                n += 1
                for a, b, v in h:
                    hits.setdefault((a, b), []).append((q2, q3, q4, v))
    print('%d poses, %.0f s' % (n, time.time() - t0))
    if not hits:
        print('no pair overlaps more than 0.5 mm3 in any pose')
    for (a, b), l in hits.items():
        print('HIT %s / %s in %d poses, e.g. %s, worst %.1f mm3' % (a, b, len(l), l[:2], max(x[3] for x in l)))
    json.dump({'%s|%s' % k: v for k, v in hits.items()}, open(os.path.join(OUT, 'check_shoulder_grid.json'), 'w'))
    return hits


FIXED_BASE = ['tube_mast', 'tube_boom', 'mast_corner', 'a010_holder']


def yaw():
    print('== yaw sweep against the mast / boom / A010 parts ==')
    M = meshes()
    poses = {'straight out (0, 0)': (0, 0, 0), 'up (100, -20)': (100, -20, 0), 'folded back (100, -128, 105)': (100, -128, 105),
             'low reach (-15, -100, 0)': (-15, -100, 0), 'mid (45, -60, 30)': (45, -60, 30)}
    mov_all = [n for n in M if M[n][0] not in ('base',)]
    out = {}
    for pn, (q2, q3, q4) in poses.items():
        best = {}
        for yawd in range(-115, 116, 5):
            q = [d(yawd), d(q2), d(q3), d(q4), 0, 0]
            pm = posed(M, q)
            fixed = {n: pm[n][1] for n in FIXED_BASE}
            for n in mov_all:
                m = pm[n][1]
                for f, fm in fixed.items():
                    lo_a, hi_a = m.bounds; lo_b, hi_b = fm.bounds
                    gap = float(np.linalg.norm(np.maximum(0, np.maximum(lo_a - hi_b, lo_b - hi_a))))
                    if gap > 60:
                        continue
                    if overlap_volume(m, fm) > 0.0:
                        dist = 0.0
                    else:
                        dist = min_dist(m, fm, n=8000, k=80)
                    if (n not in best) or dist < best[n][0]:
                        best[n] = (dist, f, yawd)
        grp = lambda names: min((v[0], k, v[1], v[2]) for k, v in best.items() if k in names) if any(k in best for k in names) else None
        shoulder_parts = ['turntable', 'shoulder_cheek_L', 'shoulder_cheek_R', 'pinion_L', 'pinion_R', 'shoulder_coupler_L', 'shoulder_coupler_R', 'shoulder_oldham_L', 'shoulder_oldham_R',
                          'upper_arm_plate_L', 'upper_arm_plate_R', 'servo_shoulder_A', 'servo_shoulder_B']
        allmin = min((v[0], k, v[1], v[2]) for k, v in best.items())
        sh = grp(shoulder_parts)
        print('%-30s whole arm: %.1f mm (%s vs %s, yaw %d)   shoulder parts: %s' % (pn, allmin[0], allmin[1], allmin[2], allmin[3],
              'none within 60 mm' if sh is None else '%.1f mm (%s vs %s, yaw %d)' % sh), flush=True)
        out[pn] = dict(whole=allmin, shoulder=sh, per_part={k: v for k, v in best.items() if k in shoulder_parts})
    json.dump(out, open(os.path.join(OUT, 'check_shoulder_yaw.json'), 'w'), indent=1, default=str)
    return out


def clearances():
    print('== minimum distances over the q2 sweep (q3 = -60, q4 = 0 unless noted) ==')
    M = meshes()
    pairs = [('upper_arm_plate_L', 'turntable'), ('upper_arm_plate_L', 'shoulder_cheek_L'), ('upper_arm_plate_L', 'servo_shoulder_A'),
             ('upper_arm_plate_L', 'shoulder_coupler_L'), ('upper_arm_plate_L', 'pinion_L'), ('pinion_L', 'turntable'), ('pinion_L', 'shoulder_cheek_L'),
             ('pinion_L', 'servo_shoulder_A'), ('shoulder_coupler_L', 'turntable'), ('shoulder_coupler_L', 'servo_shoulder_A'), ('shoulder_oldham_L', 'turntable'), ('shoulder_oldham_L', 'upper_arm_plate_L'),
             ('elbow_cradle', 'turntable'), ('upper_arm_spacer', 'turntable'), ('forearm_plate_L', 'turntable'), ('forearm_plate_L', 'shoulder_cheek_L'),
             ('bearing_sh_arm_L', 'shoulder_cheek_L'), ('upper_arm_plate_L', 'bearing_sh_pin_L')]
    worst = {}
    for q2 in list(range(-15, 101, 10)) + [100]:
        for (q3, q4) in ((-60, 0), (-128, 105), (20, 0)):
            pm = posed(M, [0, d(q2), d(q3), d(q4), 0, 0])
            for a, b in pairs:
                if a == 'pinion_L' and b == 'upper_arm_plate_L':
                    continue
                dist = min_dist(pm[a][1], pm[b][1], n=30000, k=150)
                key = (a, b)
                if key not in worst or dist < worst[key][0]:
                    worst[key] = (round(dist, 2), q2, q3, q4)
    for (a, b), v in sorted(worst.items(), key=lambda kv: kv[1][0]):
        print('%-20s vs %-20s min %.2f mm at q2 %d q3 %d q4 %d' % (a, b, *v))
    json.dump({'%s|%s' % k: v for k, v in worst.items()}, open(os.path.join(OUT, 'check_shoulder_clear.json'), 'w'), indent=1)
    return worst


if __name__ == '__main__':
    for mode in (sys.argv[1:] or ['all']):
        if mode in ('mesh', 'all'): gear_mesh()
        if mode in ('grid', 'all'): grid()
        if mode in ('yaw', 'all'): yaw()
        if mode in ('clear', 'all'): clearances()
