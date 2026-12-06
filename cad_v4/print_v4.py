"""Print set for the v4 beam arm: orientations, plates (one STL per plate, laid out for the Adventurer 5M's 220 x 220 bed)
and a preview. Unchanged v3 parts come from out/stl (already in v3's print orientation); the four new v4 parts are tried
in all six lie-flat orientations with cad/check_print.py's overhang test and printed in the best one.

    python cad_v4/print_v4.py       -> print_ready_v4/ (parts_by_plate, plates_stl, plates_preview.png, PLATES.md)
"""
import json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')
sys.path.insert(0, os.path.join(ROOT, 'cad'))
import numpy as np, trimesh
import check_print as CP

OUT = os.path.join(ROOT, 'print_ready_v4')
V3 = os.path.join(ROOT, 'out', 'stl')
LINK = os.path.join(HERE, 'out', 'stl_link')
BED, GAP = 220.0, 8.0
PLATES = {
    '1_fit_coupon': ['fit_coupon'],
    '2_small_parts': ['horn_coupler', 'yaw_cross', 'yaw_shaft', 'bearing_spacer', 'top_washer', 'wrist_bracket'],
    '3_arm': ['tower_upper', 'turntable', 'upper_arm', 'forearm'],
    '4_gripper': ['gripper_frame', 'gripper_cover', 'finger_L', 'finger_R'],
    '5_mast_corner': ['mast_corner'],
    '6_a010_holder': ['a010_holder'],
    '7_base_block': ['base_block'],
}
NEW = ('turntable', 'upper_arm', 'forearm', 'wrist_bracket')
FACES = {'-z down (as modelled)': np.eye(3), '+z down': trimesh.transformations.rotation_matrix(math.pi, (1, 0, 0))[:3, :3],
         '-y down': trimesh.transformations.rotation_matrix(-math.pi / 2, (1, 0, 0))[:3, :3],
         '+y down': trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0))[:3, :3],
         '-x down': trimesh.transformations.rotation_matrix(math.pi / 2, (0, 1, 0))[:3, :3],
         '+x down': trimesh.transformations.rotation_matrix(-math.pi / 2, (0, 1, 0))[:3, :3]}


def on_bed(m, R=np.eye(3)):
    m = m.copy(); T = np.eye(4); T[:3, :3] = R; m.apply_transform(T)
    m.apply_translation(-m.bounds[0])
    return m


def score(res):
    bad = sum(p['area'] * p['reach'] for p in res['problems'])
    return bad, len(res['problems']), len(res['bridges'])


def main():
    os.makedirs(OUT, exist_ok=True)
    notes, parts = {}, {}
    for name in NEW:
        m0 = trimesh.load(os.path.join(LINK, name + '.stl'))
        best = None
        for face, R in FACES.items():
            if name in ('upper_arm', 'forearm') and 'x' in face:
                continue                                   # standing on an end puts the layers across the beam: it would snap there
            m = on_bed(m0, R)
            r = CP.check_mesh(name, m)
            s = score(r)
            print(f'  {name:14s} {face:22s} overhang score {s[0]:8.1f}  problem spots {s[1]:3d}  bridges {s[2]:3d}  height {m.bounds[1][2]:5.1f}', flush=True)
            if best is None or (s[0], m.bounds[1][2]) < (best[0][0], best[2].bounds[1][2]):
                best = (s, face, m, r)
        s, face, m, r = best
        parts[name] = m
        notes[name] = dict(orientation=face, problem_spots=s[1], overhang_score=round(s[0], 1), bridges=s[2],
                           worst=[dict(z=p['z'], zhi=p['zhi'], area=p['area'], reach=p['reach']) for p in sorted(r['problems'], key=lambda p: -p['area'] * p['reach'])[:5]])
        print(f'=> {name}: {face}', flush=True)
    for plate, names in PLATES.items():
        for n in names:
            if n not in parts:
                parts[n] = on_bed(trimesh.load(os.path.join(V3, n + '.stl')))
                notes.setdefault(n, dict(orientation='v3 orientation (cad/build.py PRINT_ROT)'))
    # shelf packing, biggest first, then centre the lot on the bed
    summary = {}
    os.makedirs(os.path.join(OUT, 'plates_stl'), exist_ok=True)
    for plate, names in PLATES.items():
        d = os.path.join(OUT, 'parts_by_plate', plate); os.makedirs(d, exist_ok=True)
        order = sorted(names, key=lambda n: -parts[n].extents[1])
        x = y = row_h = 0.0; placed = []
        for n in order:
            m = parts[n].copy()
            if m.extents[0] < m.extents[1] and m.extents[1] > BED - 2 * GAP:
                m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, (0, 0, 1))); m.apply_translation(-m.bounds[0])
            w, h = m.extents[0], m.extents[1]
            if x > 0 and x + w > BED - 2 * GAP:
                x, y, row_h = 0.0, y + row_h + GAP, 0.0
            m.apply_translation([x, y, 0]); placed.append((n, m))
            x += w + GAP; row_h = max(row_h, h)
        allm = trimesh.util.concatenate([m for _, m in placed])
        lo, hi = allm.bounds[0], allm.bounds[1]
        shift = [(BED - (hi[0] - lo[0])) / 2 - lo[0] - BED / 2, (BED - (hi[1] - lo[1])) / 2 - lo[1] - BED / 2, 0]   # bed centre at (0, 0)
        for n, m in placed:
            m.apply_translation(shift)
            parts[n].export(os.path.join(d, n + '.stl'))          # the part alone, on the bed at the origin corner
        plate_m = trimesh.util.concatenate([m for _, m in placed])
        plate_m.export(os.path.join(OUT, 'plates_stl', plate + '.stl'))
        b = plate_m.bounds
        summary[plate] = dict(parts=names, footprint_mm=[round(b[1][0] - b[0][0], 1), round(b[1][1] - b[0][1], 1)], height_mm=round(b[1][2], 1),
                              fits=bool(b[1][0] - b[0][0] <= BED and b[1][1] - b[0][1] <= BED), triangles=int(len(plate_m.faces)))
        print(plate, summary[plate], flush=True)
    json.dump(dict(plates=summary, parts=notes), open(os.path.join(OUT, 'plates.json'), 'w'), indent=1)
    preview(summary)


def preview(summary):
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(16, 9))
    for k, plate in enumerate(summary):
        ax = fig.add_subplot(2, 4, k + 1, projection='3d')
        m = trimesh.load(os.path.join(OUT, 'plates_stl', plate + '.stl'))
        if len(m.faces) > 60000:
            m = m.simplify_quadric_decimation(face_count=60000) if hasattr(m, 'simplify_quadric_decimation') else m
        pc = Poly3DCollection(m.vertices[m.faces], facecolor=(0.93, 0.55, 0.16), edgecolor='none', alpha=1.0)
        n = m.face_normals; light = np.clip(n @ np.array([0.3, -0.5, 0.8]) / np.linalg.norm([0.3, -0.5, 0.8]), 0.15, 1)
        pc.set_facecolor(np.c_[0.93 * light, 0.55 * light, 0.16 * light, np.ones_like(light)])
        ax.add_collection3d(pc)
        ax.set_xlim(-110, 110); ax.set_ylim(-110, 110); ax.set_zlim(0, 110); ax.set_box_aspect((1, 1, 0.5))
        ax.view_init(35, -60); ax.set_title(plate + '\n' + ', '.join(summary[plate]['parts']), fontsize=8)
        ax.set_xticks([]); ax.set_yticks([]); ax.set_zticks([])
    plt.tight_layout(); plt.savefig(os.path.join(OUT, 'plates_preview.png'), dpi=110)


if __name__ == '__main__':
    main()
