"""Camera checks with the ray caster (no GL here):
1) A010 depth from the mast: 100 x 100 px, 70 x 60 deg (Sipeed wiki), 1% noise, 2 mm depth steps.
   How many pixels land on small objects, how well their heights come out, how much of the arm's
   table workspace it sees, and where to park the arm so it does not block the view.
2) OV5647 on the gripper: the view just before a grasp, to check the jaws don't block it."""
import math, json, os, sys
import numpy as np
import trimesh
import mujoco
from servo import *
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
import assembly as A
import render as RD
from params import A010_X, A010_Y, A010_LENS_Z, CAM_TILT_DEG, BLOCK

OUT = os.path.join(HERE, '..', 'out', 'renders'); os.makedirs(OUT, exist_ok=True)
MESH = A.load_meshes()
RNG = np.random.default_rng(1)
FOV_H, FOV_V, NPX = 70.0, 60.0, 100      # H assumed along the module's long side = world y here
NOISE, STEP = 0.01, 2.0
SUB = 3                                  # 3 x 3 rays per pixel, averaged: blended edge pixels like a real ToF

OBJECTS = [('cube 20 mm', (150, 60), (20, 20, 20)), ('block 40 mm tall', (230, -90), (30, 30, 40)),
           ('box 60 mm tall', (280, 40), (40, 30, 60)), ('flat part 10 mm', (110, -60), (35, 25, 10))]


def scene(q, objects=OBJECTS, with_arm=True):
    items = []
    table = trimesh.creation.box((1400, 1400, 10)); table.apply_translation((150, 0, -5))
    items.append((table, RD.PALETTE['table'], 'table'))
    for n, (l, m, k) in A.posed(MESH, q).items():
        if not with_arm and l != 'base':
            continue
        items.append((m, RD.PALETTE[k], n))
    for name, (x, y), (sx, sy, sz) in objects:
        b = trimesh.creation.box((sx, sy, sz)); b.apply_translation((x, y, sz / 2))
        items.append((b, RD.PALETTE['object'], name))
    return items


def a010_rays(sub=1):
    eye = np.array([A010_X, A010_Y, A010_LENS_Z - 0.5])
    n = NPX * sub
    j, i = np.meshgrid(np.arange(n), np.arange(n))
    ty = np.tan(math.radians(FOV_H / 2)) * ((j + 0.5) / n * 2 - 1)    # along world y
    tx = np.tan(math.radians(FOV_V / 2)) * ((i + 0.5) / n * 2 - 1)    # along world x
    dirs = np.stack([tx, ty, -np.ones_like(tx)], -1).reshape(-1, 3)
    return eye, dirs / np.linalg.norm(dirs, axis=1, keepdims=True)


def pixel_cos():
    """cos of each pixel's ray angle from the optical axis (radial distance * cos = planar depth)."""
    _, dirs = a010_rays(1)
    return (-dirs[:, 2]).reshape(NPX, NPX)


def a010_capture(items, mode='planar', frames=1):
    """mode 'planar': the sensor reports depth along the optical axis; 'radial': distance along each ray
    (what many ToF modules report). Each frame: noise, 2 mm steps; `frames` frames are averaged."""
    eye, dirs = a010_rays(SUB)
    meshes = [m for m, c, n in items]
    owner = np.concatenate([np.full(len(m.faces), k) for k, m in enumerate(meshes)])
    sc = trimesh.util.concatenate(meshes)
    tri, ray, loc = sc.ray.intersects_id(np.tile(eye, (len(dirs), 1)), dirs, multiple_hits=False, return_locations=True)
    rng = np.full(len(dirs), np.nan); who_s = np.full(len(dirs), -1)
    if mode == 'planar':
        rng[ray] = eye[2] - loc[:, 2]
    else:
        rng[ray] = np.linalg.norm(loc - eye, axis=1)
    who_s[ray] = owner[tri]
    n = NPX * SUB
    r4 = rng.reshape(NPX, SUB, NPX, SUB).transpose(0, 2, 1, 3).reshape(NPX, NPX, SUB * SUB)
    true = np.nanmean(r4, axis=2)                                    # blended edge pixels
    who = who_s.reshape(NPX, SUB, NPX, SUB)[:, SUB // 2, :, SUB // 2]
    acc = np.zeros((NPX, NPX))
    for _ in range(frames):
        f = true + RNG.normal(0, NOISE * np.nan_to_num(true))
        acc += np.round(f / STEP) * STEP
    meas = acc / frames
    meas[(true < 200) | np.isnan(true)] = np.nan                    # A010 minimum range 0.2 m
    xyz = np.full((len(dirs), 3), np.nan); xyz[ray] = loc
    xyz = xyz.reshape(NPX, SUB, NPX, SUB, 3)[:, SUB // 2, :, SUB // 2]
    return meas, who, xyz, eye


def workspace_points():
    pts = []
    lo, hi = JOINT_LIMITS['yaw']
    for r in range(80, 321, 10):
        for a in range(lo, hi + 1, 5):
            x, y = r * math.cos(math.radians(a)), r * math.sin(math.radians(a))
            if BLOCK['x'][0] - 5 <= x <= BLOCK['x'][1] + 5 and BLOCK['y'][0] - 5 <= y <= BLOCK['y'][1] + 5:
                continue                      # under or against the base block: not table workspace
            pts.append((x, y))
    return np.array(pts)


def coverage(items, eye):
    """Fraction of the arm's table workspace (r 80..320 mm, yaw within limits, off the base block) inside the A010 view and not hidden."""
    pts = workspace_points()
    in_fov = (np.abs(pts[:, 1] - eye[1]) <= eye[2] * math.tan(math.radians(FOV_H / 2))) & \
             (np.abs(pts[:, 0] - eye[0]) <= eye[2] * math.tan(math.radians(FOV_V / 2)))
    sc = trimesh.util.concatenate([m for m, c, n in items if n != 'table'])
    tgt = np.c_[pts, np.full(len(pts), 1.0)]
    dirs = tgt - eye; dist = np.linalg.norm(dirs, axis=1); dirs /= dist[:, None]
    blocked = np.zeros(len(pts), bool)
    tri, ray, loc = sc.ray.intersects_id(np.tile(eye, (len(pts), 1)), dirs, multiple_hits=False, return_locations=True)
    d_hit = np.linalg.norm(loc - eye, axis=1)
    blocked[ray[d_hit < dist[ray] - 2]] = True
    return dict(in_view_pct=round(100 * in_fov.mean(), 1), visible_pct=round(100 * (in_fov & ~blocked).mean(), 1))


def height_map(meas, ref, mode='planar'):
    """Height above the table from a bare-table reference map (same pixels): works whether the sensor
    reports planar depth or ray distance, and absorbs the lens height and a small tilt of the mast."""
    h = ref - meas
    return h * pixel_cos() if mode == 'radial' else h


def object_report(h, items, xyz_ref, thresh=5.0):
    """Find objects the way the real pipeline would: threshold the height map, label blobs, take the
    blob under each object's position, and estimate the height from its upper half (edge pixels blend)."""
    from scipy import ndimage
    lab, nb = ndimage.label(np.nan_to_num(h, nan=0) > thresh)
    rep = []
    for name, (x, y), (sx, sy, sz) in OBJECTS:
        # where each pixel's ray is at the measured height (the pipeline's own estimate, no ground truth)
        eye, dirs = a010_rays(1)
        t = (eye[2] - np.nan_to_num(h, nan=0).ravel()) / (-dirs[:, 2])
        pxy = (eye[:2] + dirs[:, :2] * t[:, None]).reshape(NPX, NPX, 2)
        dd = np.hypot(xyz_ref[..., 0] - x, xyz_ref[..., 1] - y)        # table point seen by each pixel
        i, j = np.unravel_index(np.nanargmin(dd), dd.shape)
        k = lab[i, j]
        if k == 0:
            rep.append(dict(object=name, true_height_mm=sz, found=False)); continue
        hv = np.sort(h[lab == k])
        top = hv[len(hv) // 2:]
        est = float(np.median(top))
        sel = (lab == k) & (np.nan_to_num(h, nan=0) >= hv[len(hv) // 2])         # upper half of the blob
        cx = float(np.mean(pxy[..., 0][sel])); cy = float(np.mean(pxy[..., 1][sel]))
        rep.append(dict(object=name, true_height_mm=sz, found=True, blob_pixels=int(len(hv)),
                        measured_height_mm=round(est, 1), error_mm=round(est - sz, 1),
                        xy_error_mm=round(float(math.hypot(cx - x, cy - y)), 1)))
    return rep


def depth_png(h, path):
    from PIL import Image
    # h: height above the table, mm
    t = np.clip(np.nan_to_num(h, nan=0) / 80.0, 0, 1)                 # 0..80 mm colour range
    stops = np.array([[0.20, 0.20, 0.35], [0.15, 0.55, 0.65], [0.55, 0.80, 0.30], [0.98, 0.85, 0.20]])
    x = t * (len(stops) - 1); i = np.minimum(x.astype(int), len(stops) - 2); fr = (x - i)[..., None]
    rgb = stops[i] * (1 - fr) + stops[i + 1] * fr
    rgb[np.nan_to_num(h, nan=0) > 85] = (0.95, 0.95, 0.95)            # the arm itself (above 85 mm)
    rgb[np.isnan(h)] = (0.0, 0.0, 0.0)                                # no reading (closer than 0.2 m)
    Image.fromarray((rgb * 255).astype(np.uint8)).resize((400, 400), Image.NEAREST).save(path)


def wrist_cam(q):
    m = load(False, 0.0); d = mujoco.MjData(m); qa = qadr(m)
    for k, a in enumerate(qa):
        d.qpos[a] = q[k]
    mirror_fingers(m, d)
    mujoco.mj_forward(m, d)
    cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, 'wrist_cam')
    eye = d.cam_xpos[cid] * 1000; R = d.cam_xmat[cid].reshape(3, 3)
    return eye, -R[:, 2], R[:, 0], R[:, 1], float(m.cam_fovy[cid])


def wrist_view(q, target='cube 20 mm', path=None, W=160, H=120):
    eye, f, r, u, fovy = wrist_cam(q)
    items = scene(q)
    if path:
        img, depth = RD.cast([(mm, c) for mm, c, n in items], eye, f, r, u, 320, 240, fovy)
        RD.save(RD.edges_overlay(img, depth), path)
    _, d_all = RD.cast([(mm, c) for mm, c, n in items], eye, f, r, u, W, H, fovy)
    own = [mm for mm, c, n in items if n in ('gripper_frame', 'finger_L', 'finger_R', 'gripper_cover', 'finger_bushing', 'servo_gripper')]
    _, d_own = RD.cast([(mm, (1, 0, 0)) for mm in own], eye, f, r, u, W, H, fovy)
    tgt = [mm for mm, c, n in items if n == target][0]
    _, d_t = RD.cast([(tgt, (0, 0, 1))], eye, f, r, u, W, H, fovy)
    vis = ~np.isnan(d_t) & (np.abs(np.nan_to_num(d_t, nan=-1) - np.nan_to_num(d_all, nan=-2)) < 0.5)
    ys, xs = np.nonzero(vis)
    return dict(frame_covered_by_gripper_pct=round(100 * float(np.mean(~np.isnan(d_own) & (np.abs(d_own - np.nan_to_num(d_all)) < 0.5))), 1),
                target_visible_pct=round(100 * vis.sum() / max(1, (~np.isnan(d_t)).sum()), 0),
                target_pixels=int(vis.sum()),
                target_centre_xy_frac=[round(float(xs.mean()) / W, 2), round(float(ys.mean()) / H, 2)] if len(xs) else None)


if __name__ == '__main__':
    out = {'a010': dict(fov_deg=[FOV_H, FOV_V], px=NPX, noise=f'{NOISE:.0%} of distance', depth_step_mm=STEP,
                        lens_mm=[A010_X, A010_Y, A010_LENS_Z],
                        ground_footprint_mm=dict(x=[round(A010_X - A010_LENS_Z * math.tan(math.radians(FOV_V / 2))),
                                                    round(A010_X + A010_LENS_Z * math.tan(math.radians(FOV_V / 2)))],
                                                 y=[round(-A010_LENS_Z * math.tan(math.radians(FOV_H / 2))),
                                                    round(A010_LENS_Z * math.tan(math.radians(FOV_H / 2)))]),
                        mm_per_pixel_on_table=round(2 * A010_LENS_Z * math.tan(math.radians(FOV_H / 2)) / NPX, 1))}
    parks = {'home (upper arm up, forearm forward)': np.radians([0, 90, -90, 0, 0, 0]),
             'parked left, folded': np.radians([115, 100, -128, 105, 0, 0]),
             'parked right, folded': np.radians([-115, 100, -128, 105, 0, 0]),
             'parked back, upright': np.radians([0, 100, -10, 0, 0, 0])}
    out['a010']['coverage_by_arm_pose'] = {}
    for nm, q in parks.items():
        items = scene(q)
        meas, who, xy, eye = a010_capture(items)
        out['a010']['coverage_by_arm_pose'][nm] = coverage(items, eye)
    best = max(out['a010']['coverage_by_arm_pose'], key=lambda k: out['a010']['coverage_by_arm_pose'][k]['visible_pct'])
    out['a010']['best_park_pose'] = best
    qp = parks[best]
    res = {}
    for mode in ('planar', 'radial'):
        # bare-table reference: arm parked, no objects, 16 frames
        ref, _, xy_ref, eye = a010_capture(scene(qp, objects=[]), mode, frames=16)
        items = scene(qp)
        m1, who, xy, eye = a010_capture(items, mode, frames=1)
        m8, who, xy, eye = a010_capture(items, mode, frames=8)
        naive = (A010_LENS_Z - m8) if mode == 'planar' else (A010_LENS_Z - m8)
        res[mode] = dict(single_frame=object_report(height_map(m1, ref, mode), items, xy_ref),
                         eight_frames=object_report(height_map(m8, ref, mode), items, xy_ref),
                         eight_frames_naive_lens_height_minus_reading=object_report(naive, items, xy_ref))
        if mode == 'planar':
            depth_png(height_map(m8, ref, mode), os.path.join(OUT, 'a010_height_map_parked.png'))
            # bare-table map corner vs centre: tells planar from radial on the real sensor
        res[mode]['bare_table_corner_minus_centre_mm'] = round(float(ref[0, 0] - ref[NPX // 2, NPX // 2]), 1)
    out['a010']['objects_with_arm_parked'] = res
    qg, ok, _ = ik_planar(0.23, -0.09, 0.06, 60)
    ref, _, xy_ref, eye = a010_capture(scene(qp, objects=[]), 'planar', frames=16)
    items = scene(qg)
    m8, who, xy, eye = a010_capture(items, 'planar', frames=8)
    out['a010']['objects_with_arm_over_the_40mm_block'] = object_report(height_map(m8, ref), items, xy_ref)
    depth_png(height_map(m8, ref), os.path.join(OUT, 'a010_height_map_arm_reaching.png'))
    # wrist camera: coming down onto the 20 mm cube (tool 80 deg down), then approaching the 60 mm box
    out['wrist_cam'] = dict(tilt_deg=CAM_TILT_DEG, fovy_deg=wrist_cam(np.zeros(6))[4], descent_onto_20mm_cube=[])
    for h in (80, 60, 40, 30, 20, 10):
        qp, ok, why = ik_planar(0.15, 0.06, 0.020 + h / 1000, 80)
        if not ok:
            out['wrist_cam']['descent_onto_20mm_cube'].append(dict(tcp_above_top_mm=h, reachable=False)); continue
        qp = np.array(qp); qp[5] = math.radians(25)
        r = wrist_view(qp, path=os.path.join(OUT, 'wrist_cam_pregrasp.png') if h == 60 else None)
        r['tcp_above_top_mm'] = h
        out['wrist_cam']['descent_onto_20mm_cube'].append(r)
    q_far, ok, _ = ik_planar(0.25, 0.035, 0.060 + 0.04, 30); q_far = np.array(q_far); q_far[5] = math.radians(25)
    out['wrist_cam']['approach_60mm_box_at_250mm'] = wrist_view(q_far, target='box 60 mm tall',
                                                               path=os.path.join(OUT, 'wrist_cam_approach_far.png'))
    print(json.dumps(out, indent=1))
    json.dump(out, open(os.path.join(HERE, 'results_cameras.json'), 'w'), indent=1)
