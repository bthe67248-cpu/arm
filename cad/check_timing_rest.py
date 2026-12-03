"""Checks of the timing rest (cad/timing_rest.py):  python check_timing_rest.py   ->  prints a report, writes out/check_timing_rest.json

  1 fit      at the timing pose the arm and everything else in the assembly clear the two clips (volume overlap 0, smallest gaps), the clip hangs on the turntable
  2 in/out   the arm lowers straight down into the notches (vertical sweep from 70 mm above: no overlap), and with the arm raised to the home pose the clips pull
             straight forward (+x, 80 mm) with no overlap
  3 statics  planar equilibrium of the arm (centre of mass from the printed-part masses, servos 21 g, bearings 12 g, M3 screws and nuts) on the two notch faces:
             how far the centre of mass may move forward / back of the notch corner before the arm tips out of the notch, against where it is
Run timing_rest.py first (STEP / STL / out/rest_parts_info.json), then check_print.py timing_rest.
"""
import os, sys, json, math
import numpy as np
import trimesh
from params import *
import assembly as A
import timing_rest as R

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'out')
res = {}
ok = True


def pose_q(upper_deg):
    return dict(zip(A.JOINT_NAMES, [0, math.radians(upper_deg), 0, 0, 0, 0]))


def min_gap(a, b):
    """smallest distance from a's vertices to b's surface (a few 1/100 mm accurate enough for gaps of 0.2 mm and up)"""
    pq = trimesh.proximity.ProximityQuery(b)
    _, d, _ = pq.on_surface(a.vertices)
    return float(np.abs(d).min())


def clips():
    out = []
    for s in (1, -1):
        m = A.shape_to_mesh(R.clip(s), tol=0.02)
        out.append(m)
    return out


def fit(meshes, cl):
    global ok
    pm = A.posed(meshes, pose_q(SH_Q2_TIMING))
    rows = {}
    for n, (link, m, kind) in pm.items():
        if m.bounds[1][2] < 60 or m.bounds[0][2] > 160:
            continue
        for k, c in enumerate(cl):
            lo = np.maximum(m.bounds[0], c.bounds[0] - 3); hi = np.minimum(m.bounds[1], c.bounds[1] + 3)
            if np.any(hi <= lo):
                continue
            v = A.overlap_volume(m, c)
            g = min_gap(c, m) if v <= 0 else 0.0
            rows.setdefault(n, []).append((k, round(v, 3), round(g, 2)))
    bad = {n: r for n, r in rows.items() if any(v > 0.01 for _, v, _ in r)}
    near = {n: min(g for _, _, g in r) for n, r in rows.items()}
    res['fit'] = dict(overlaps=bad, nearest_mm=near)
    if bad:
        ok = False
    print('1 fit: overlaps', bad or 'none'); print('   nearest parts (mm):', {n: round(g, 2) for n, g in sorted(near.items(), key=lambda t: t[1])[:8]})


def sweeps(meshes, cl):
    global ok
    # lowering: every arm part (upper link) moved up by d, d = 0 .. 70, vs the clips
    T0 = A.fk(pose_q(SH_Q2_TIMING))
    worst = 0.0
    names = [n for n, (l, m, k) in meshes.items() if l == 'upper']
    for d in np.arange(0, 70.1, 5.0):
        for n in names:
            m = meshes[n][1].copy(); T = T0['upper'].copy(); T[2, 3] += d; m.apply_transform(T)
            for c in cl:
                worst = max(worst, A.overlap_volume(m, c))
    res['lowering_worst_overlap_mm3'] = round(worst, 3)
    # raising the arm from the timing pose to the home pose (about the shoulder axis, pinions turning with it): the upper link sweeps away from the notches
    worst3 = 0.0
    for qd in np.arange(SH_Q2_TIMING, 90.01, 2.5):
        Tq = A.fk(pose_q(qd))['upper']
        for n in names:
            m = meshes[n][1].copy(); m.apply_transform(Tq)
            for c in cl:
                if qd > SH_Q2_TIMING:
                    worst3 = max(worst3, A.overlap_volume(m, c))
    res['raising_worst_overlap_mm3'] = round(worst3, 3)
    print('   raising the arm 42.5 -> 90 deg: worst overlap', res['raising_worst_overlap_mm3'], 'mm3')
    if worst3 > 0.01:
        ok = False
    # pull-out: clips move +x 0..80 with the arm at the home pose (90 deg), vs the upper link and the turntable / cheeks
    Th = A.fk(pose_q(90.0))
    worst2 = 0.0
    others = {n: A.posed({n: meshes[n]}, pose_q(90.0))[n][1] for n in meshes if meshes[n][0] in ('upper', 'yaw') and not n.startswith('servo_yaw')}
    for d in np.arange(0, 80.1, 5.0):
        for c in cl:
            cc = c.copy(); cc.apply_translation([d, 0, 0])
            for n, m in others.items():
                if m.bounds[1][2] < 60 or m.bounds[0][2] > 170:
                    continue
                worst2 = max(worst2, A.overlap_volume(m, cc)) if d > 0 else worst2
    res['pullout_worst_overlap_mm3'] = round(worst2, 3)
    print('2 in/out: lowering worst overlap', res['lowering_worst_overlap_mm3'], 'mm3; pull-out (arm at home) worst overlap', res['pullout_worst_overlap_mm3'], 'mm3')
    if worst > 0.01 or worst2 > 0.01:
        ok = False


def statics(meshes):
    global ok
    import json as js
    info = js.load(open(os.path.join(OUT, 'parts_info.json')))
    T = A.fk(pose_q(SH_Q2_TIMING))['upper']
    items = ['elbow_cradle', 'servo_elbow_A', 'servo_elbow_B', 'upper_arm_spacer', 'upper_arm_plate_L', 'upper_arm_plate_R', 'bearing_sh_arm_L', 'bearing_sh_arm_R']
    tot = 0.0; c = np.zeros(3)
    for n in items:
        m = meshes[n][1]
        g = 21.0 if n.startswith('servo') else 12.0 if n.startswith('bearing') else info[n]['est_mass_g_30pct']
        cc = m.bounds.mean(axis=0) if n.startswith('servo') else m.center_mass
        p = (T @ np.append(cc, 1))[:3]
        tot += g; c += g * p
    # screws and nuts: 8 M3x12 (0.8 g) in the plates near the spacer and elbow, 8 nuts (0.3 g): at the spacer / cradle, local x 50 and 80
    for lx, k in ((50.0, 4), (80.0, 4)):
        p = (T @ np.array([lx, 0, 0, 1]))[:3]
        tot += k * 1.1; c += k * 1.1 * p
    com = c / tot
    corner = np.array(R.W(*R.SPACER_CORNER)); cn = np.array(R.W(R.SPACER_CORNER[0] - R.REST['g_notch'], R.SPACER_CORNER[1] - R.REST['g_notch']))
    d_x = float(com[0] - corner[0])
    # local statics: the notch faces A (normal +z_local) and B (normal +x_local) on a corner; weight W down at com.  Contact point on A at distance d ahead
    # of the corner (0 .. a_len - overhang of the spacer 10), on B at height e above it (0 .. 2.5 skin, 0 .. 9 on the strip |y| 7 .. 9.5)
    a = math.radians(SH_Q2_TIMING)
    nA = np.array([-math.sin(a), math.cos(a)]); nB = np.array([math.cos(a), math.sin(a)])      # world (x, z) support directions on the arm
    tA = np.array([math.cos(a), math.sin(a)]); tB = np.array([-math.sin(a), math.cos(a)])       # along A (forward) and up B
    W = 1.0
    # solve N_A, N_B from force balance, then d and e from the moment about the corner, for the weight at dx from the corner
    M = np.column_stack([nA, nB]); NA, NB = np.linalg.solve(M, np.array([0.0, W]))
    def cross(r, f): return r[0] * f[1] - r[1] * f[0]
    # moment about the corner: d * cross(tA, nA) NA + e * cross(tB, nB) NB + cross(r_com, (0,-W)) = 0, r_com = (dx, h)
    def need(dx):
        mg = cross(np.array([dx, 1.0]), np.array([0.0, -W]))
        cA = cross(tA, nA) * NA; cB = cross(tB, nB) * NB
        if mg < 0:                         # weight ahead of the corner: the A contact moves forward
            return ('A', -mg / cA)
        return ('B', mg / -cB)
    lo = -(2.5 / abs(cross(tB, nB) * NB))   # dx at which B is at its 2.5 mm skin limit (behind the corner)
    lo_strip = -(R.REST['b_len'] / abs(cross(tB, nB) * NB))
    hi = 10.0 / cross(tA, nA) / NA * 1.0     # A limit: 10 mm of spacer bottom ahead of the corner
    face, dist = need(d_x)
    res['statics'] = dict(mass_g=round(tot, 1), com_world_mm=[round(float(v), 1) for v in com], corner_x=round(float(corner[0]), 2),
                          com_ahead_of_corner_mm=round(d_x, 2), contact=face, contact_dist_mm=round(float(dist), 2),
                          tolerated_dx_mm=[round(lo_strip, 2), round(float(abs(hi)), 1)], tolerated_dx_skin_only_mm=round(lo, 2))
    print('3 statics:', res['statics'])
    if not (lo_strip < d_x < abs(hi)):
        ok = False; print('   centre of mass outside the notch window')


def main():
    meshes = A.load_meshes()
    cl = clips()
    fit(meshes, cl)
    sweeps(meshes, cl)
    statics(meshes)
    res['ok'] = ok
    json.dump(res, open(os.path.join(OUT, 'check_timing_rest.json'), 'w'), indent=1)
    print('timing rest checks:', 'PASS' if ok else 'FAIL')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
