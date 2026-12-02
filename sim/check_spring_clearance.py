"""Clearance of the shoulder spring (capsule on the axis A-B, radius OD/2), the turntable post and the upper-arm fin against the CAD meshes
over shoulder -15..100 x elbow -128..20 (x wrist -90/0/105).  Distances in mm, via closest-point queries in each mesh's own link frame."""
import json, math, os, sys
import numpy as np, trimesh
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
import assembly as A
import proto_counterbalance as PC
from params import H_SHOULDER

M = A.load_meshes()
POST = A.shape_to_mesh(PC.post()); FIN = A.shape_to_mesh(PC.fin())
R_SPRING = PC.SPRING_OD / 2
Q2s = np.radians(np.r_[-15:101:7.5]); Q3s = np.radians([-128, -90, -40, 0, 20]); Q4s = np.radians([-90, 105])


def dist_to_meshes(pts_world, T, skip_links=(), only=None):
    """min distance from world points to each mesh; returns dict name -> (dist, index of nearest point)."""
    out = {}
    for n, (l, m, k) in M.items():
        if l in skip_links or l == 'base' or (only and n not in only):       # base block/mast are far from the spring plane and the post
            continue
        R, t = T[l][:3, :3], T[l][:3, 3]
        pl = (pts_world - t) @ R                            # world -> link frame
        lo, hi = m.bounds[0] - 60, m.bounds[1] + 60        # cheap reject (60 mm)
        if np.all((pl >= lo).all(1) == False) and not ((pl >= lo) & (pl <= hi)).all(1).any():
            continue
        _, d, _ = trimesh.proximity.closest_point(m, pl)
        out[n] = (float(d.min()), int(d.argmin()))
    return out


MOVING = ('upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2')
MOV_V = [(l, m.vertices) for n, (l, m, k) in M.items() if l in MOVING]


def feasible(T, gap=2.0):
    for l, v in MOV_V:
        w = v @ T[l][:3, :3].T + T[l][:3, 3]
        if w[:, 2].min() < gap:
            return False
    return True


def run():
    res = dict(spring={}, post={}, fin={})
    post_pts = np.vstack([POST.vertices, trimesh.sample.sample_surface(POST, 60, seed=1)[0]])
    fin_pts = np.vstack([FIN.vertices, trimesh.sample.sample_surface(FIN, 60, seed=2)[0]])
    worst = {'spring': (1e9, None, None), 'post': (1e9, None, None), 'fin': (1e9, None, None)}
    worst_all = {'spring': (1e9, None, None), 'post': (1e9, None, None), 'fin': (1e9, None, None)}
    def upd(k, dd, n, pose, feas):
        if dd < worst_all[k][0]: worst_all[k] = (dd, n, pose)
        if feas and dd < worst[k][0]: worst[k] = (dd, n, pose)
    for q2 in Q2s:
        for q3 in Q3s:
            for q4 in Q4s:
                q = [0, q2, q3, q4, 0, 0]
                T = A.fk(q)
                feas = feasible(T)
                a, b = PC.spring_axis(q2=q2)
                ax = a + (b - a) * np.linspace(0, 1, 22)[:, None]
                # spring axis: skip the 7 mm next to each pin (it ends on the post / fin boss)
                ax_in = ax[2:-2]
                d = dist_to_meshes(ax_in, T)
                pose = (round(math.degrees(q2)), round(math.degrees(q3)), round(math.degrees(q4)))
                for n, (dd, i) in d.items():
                    dd -= R_SPRING
                    upd('spring', dd, n, pose, feas)
                # post: yaw link frame == world (yaw 0); distance to everything not in yaw/base
                dp = dist_to_meshes(post_pts, T, skip_links=('yaw', 'base'))
                for n, (dd, i) in dp.items():
                    upd('post', dd, n, pose, feas)
                # fin: upper link frame; distance to everything except the upper link itself (yaw, base, fore, wrist ...)
                fw = post_pts[:0]
                Tu = T['upper']
                fin_world = fin_pts @ Tu[:3, :3].T + Tu[:3, 3]
                df = dist_to_meshes(fin_world, T, skip_links=('upper',))
                for n, (dd, i) in df.items():
                    upd('fin', dd, n, pose, feas)
    return {'feasible_poses': {k: dict(min_clearance_mm=round(v[0], 1), nearest=v[1], pose_q2_q3_q4_deg=v[2]) for k, v in worst.items()},
            'all_poses_incl_below_table': {k: dict(min_clearance_mm=round(v[0], 1), nearest=v[1], pose_q2_q3_q4_deg=v[2]) for k, v in worst_all.items()}}


if __name__ == '__main__':
    r = run()
    print(json.dumps(r, indent=1))
    json.dump(r, open(os.path.join(HERE, 'results_spring_clearance.json'), 'w'), indent=1)
