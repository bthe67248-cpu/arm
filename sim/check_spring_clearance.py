"""Clearance of the real shoulder spring (turntable post + elbow-cradle fin are part of the CAD meshes now) against everything, over the joint range.

Spring model: body = capsule on the pin-to-pin axis, radius OD/2, from hook_len to L - hook_len (the hooks are flat loops in the XZ plane, y = 0, inside the
2.6 mm slot between the cheeks); hook = the flat rectangle (OD wide) from the pin to the first coil, sampled on the plane y = 0.
Cables: an envelope |y| < 10, z in -6..+12 (cables stay below z' +12) along the upper arm (x -25..L2+10) and along the forearm (x -10..L3+60) in their own frames.
Poses: shoulder -15..100 (5 deg), elbow -128/-90/-40/0/20, wrist -90/0/105 (roll 0), every hole pair (A hole, B hole).
Feasible = lowest moving point >= 2 mm above the table (as in check_torque).  Output: results_spring_clearance.json."""
import json, math, os, sys, time
import numpy as np, trimesh
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
import assembly as A
from params import *

M = A.load_meshes()
R_SPRING = SPRING['OD'] / 2
HOOK = SPRING['hook_len']
Q2s = np.radians(np.r_[-15:100.1:5.0]); Q3s = np.radians([-128, -90, -40, 0, 20]); Q4s = np.radians([-90, 0, 105])
MOVING = ('upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2')
MOV_V = [(l, m.vertices) for n, (l, m, k) in M.items() if l in MOVING]
NEAR = {n: (l, m, m.bounds) for n, (l, m, k) in M.items()}


def feasible(T, gap=2.0):
    for l, v in MOV_V:
        w = v @ T[l][:3, :3].T + T[l][:3, 3]
        if w[:, 2].min() < gap:
            return False
    return True


def surface_samples():
    """points on every mesh surface (vertices + about one per 1.2 mm^2), in the mesh's link frame"""
    out = {}
    for n, (l, m, k) in M.items():
        n_s = int(min(m.area / 1.2, 60000))
        pts = np.vstack([m.vertices, trimesh.sample.sample_surface(m, n_s, seed=1)[0]])
        out[n] = (l, pts, pts.min(0), pts.max(0))
    return out


SURF = surface_samples()


def body_clearance(Aw, Bw, T):
    """signed clearance (mm) of the coil body (finite cylinder, radius R_SPRING, axial span hook..L-hook) to every mesh, from surface samples:
    positive = gap, negative = penetration depth. Returns dict name -> clearance."""
    L = np.linalg.norm(Bw - Aw); u = (Bw - Aw) / L
    s0, s1 = HOOK, L - HOOK
    mid = Aw + u * (s0 + s1) / 2
    rr = (s1 - s0) / 2 + R_SPRING + 25
    out = {}
    for n, (l, pts, lo, hi) in SURF.items():
        R, t = T[l][:3, :3], T[l][:3, 3]
        cen = (lo + hi) / 2; half = (hi - lo) / 2
        if np.linalg.norm(R @ cen + t - mid) > np.linalg.norm(half) + rr:
            continue
        w = pts @ R.T + t
        v = w - Aw
        s = v @ u
        r = np.linalg.norm(v - np.outer(s, u), axis=1)
        ax = np.maximum(np.maximum(s0 - s, s - s1), 0)
        rad = np.maximum(r - R_SPRING, 0)
        d = np.sqrt(ax * ax + rad * rad)
        inside = (ax == 0) & (r < R_SPRING)
        d = np.where(inside, -np.minimum(R_SPRING - r, np.minimum(s - s0, s1 - s)), d)
        out[n] = float(d.min())
    return out


def dists(pts_world, T, skip=()):
    out = {}
    for n, (l, m, bb) in NEAR.items():
        if n in skip:
            continue
        R, t = T[l][:3, :3], T[l][:3, 3]
        pl = (pts_world - t) @ R
        lo, hi = bb[0] - 30, bb[1] + 30
        if not ((pl >= lo) & (pl <= hi)).all(1).any():
            continue
        _, d, _ = trimesh.proximity.closest_point(m, pl)
        out[n] = (float(d.min()), int(d.argmin()))
    return out


def cable_dist(pts_world, T):
    """distance (mm) from points to the two cable envelopes (boxes in the upper / fore frames)."""
    best = 1e9
    for l, (x0, x1) in (('upper', (-25.0, L2 + 10)), ('fore', (-10.0, L3 + 60))):
        R, t = T[l][:3, :3], T[l][:3, 3]
        p = (pts_world - t) @ R
        dx = np.maximum(np.maximum(x0 - p[:, 0], p[:, 0] - x1), 0); dy = np.maximum(np.abs(p[:, 1]) - 10, 0)
        dz = np.maximum(np.maximum(-6 - p[:, 2], p[:, 2] - 12), 0)
        best = min(best, float(np.sqrt(dx * dx + dy * dy + dz * dz).min()))
    return best


def spring_pts(Aw, Bw):
    L = np.linalg.norm(Bw - Aw); u = (Bw - Aw) / L
    body = Aw + u * np.arange(HOOK, L - HOOK + 0.01, 3.0)[:, None]
    hook = []
    n = np.array([-u[2], 0.0, u[0]])
    for P0, uu in ((Aw, u), (Bw, -u)):
        for s in np.arange(0.0, HOOK + 0.01, 3.0):
            for t in np.linspace(-R_SPRING, R_SPRING, 7):
                hook.append(P0 + uu * s + n * t)
    return body, np.array(hook), L


def run(combos=None):
    t0 = time.time()
    combos = combos or [(a, b) for a in range(len(SPRING_A_HOLES)) for b in range(len(SPRING_B_HOLES))]
    res = {}
    for (ia, ib) in combos:
        Ah, Bh = SPRING_A_HOLES[ia], SPRING_B_HOLES[ib]
        W = {k: (1e9, None, None) for k in ('body', 'hook', 'cable')}
        W_all = dict(W)
        Lmin, Lmax = 1e9, 0.0
        for q2 in Q2s:
            for q3 in Q3s:
                for q4 in Q4s:
                    q = [0, q2, q3, q4, 0, 0]
                    T = A.fk(q)
                    feas = feasible(T)
                    Aw = np.array([Ah[0], 0.0, H_SHOULDER + Ah[1]])
                    Tu = T['upper']
                    Bw = Tu[:3, :3] @ np.array([Bh[0], 0.0, Bh[1]]) + Tu[:3, 3]
                    body, hook, L = spring_pts(Aw, Bw)
                    Lmin, Lmax = min(Lmin, L), max(Lmax, L)
                    pose = (round(math.degrees(q2)), round(math.degrees(q3)), round(math.degrees(q4)))
                    bc = body_clearance(Aw, Bw, T)
                    d = dists(hook, T)
                    for key, items in (('body', bc.items()), ('hook', [(n, v[0]) for n, v in d.items()])):
                        for n, dd in items:
                            if dd < W_all[key][0]: W_all[key] = (dd, n, pose)
                            if feas and dd < W[key][0]: W[key] = (dd, n, pose)
                    dc = cable_dist(body, T) - R_SPRING
                    if dc < W_all['cable'][0]: W_all['cable'] = (dc, 'cable envelope', pose)
                    if feas and dc < W['cable'][0]: W['cable'] = (dc, 'cable envelope', pose)
        f = lambda w: {k: dict(min_clearance_mm=round(v[0], 1), nearest=v[1], pose_q2_q3_q4_deg=v[2]) for k, v in w.items()}
        res[f'A{ia}_B{ib}'] = dict(A=Ah, B=Bh, L_min=round(Lmin, 1), L_max=round(Lmax, 1), feasible_poses=f(W), all_poses_incl_below_table=f(W_all))
        print(f'A{ia} {Ah} B{ib} {Bh}: L {Lmin:.1f}-{Lmax:.1f}', {k: (round(v[0], 1), v[1]) for k, v in W.items()}, f'{time.time()-t0:.0f}s', flush=True)
    return res


def mast_check():
    """spring body (axis in the yaw frame's XZ plane, radius OD/2) against the mast square (MAST_XY, 20 x 20) in plan view, yaw -115..115, every shoulder angle and hole pair.
    The post, the fin and the arm are covered by cad/joint_ranges.py (yaw sweeps with the real meshes against tube_mast)."""
    mx, my = MAST_XY; h = 10.0; best = (1e9,)
    for ia, Ah in enumerate(SPRING_A_HOLES):
        for ib, Bh in enumerate(SPRING_B_HOLES):
            for q2d in range(-15, 101, 5):
                q = math.radians(q2d)
                Bx = Bh[0] * math.cos(q) - Bh[1] * math.sin(q)
                xs = np.linspace(Ah[0], Bx, 60)
                for yaw in np.radians(np.arange(-115, 115.1, 1.0)):
                    px, py = xs * math.cos(yaw), xs * math.sin(yaw)
                    dx = np.maximum(np.maximum(mx - h - px, px - (mx + h)), 0); dy = np.maximum(np.maximum(my - h - py, py - (my + h)), 0)
                    d = float(np.sqrt(dx * dx + dy * dy).min()) - R_SPRING
                    if d < best[0]:
                        best = (d, f'A{ia}_B{ib}', q2d, round(math.degrees(yaw)))
    return dict(min_clearance_mm=round(best[0], 1), hole_pair=best[1], q2_deg=best[2], yaw_deg=best[3])


if __name__ == '__main__':
    r = run()
    r['spring_vs_mast_plan_view'] = mast_check()
    print('spring vs mast', r['spring_vs_mast_plan_view'])
    json.dump(r, open(os.path.join(HERE, 'results_spring_clearance.json'), 'w'), indent=1)
