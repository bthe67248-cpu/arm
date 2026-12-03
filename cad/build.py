"""Export every part: STEP (in its link frame) and STL (in print orientation, on the bed)."""
import os, math, json
import numpy as np
import cadquery as cq
from params import *
from lib import transform, servo_dummy
import parts as P
import mass as MS

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'out')
STL = os.path.join(OUT, 'stl'); STEP = os.path.join(OUT, 'step')
os.makedirs(STL, exist_ok=True); os.makedirs(STEP, exist_ok=True)


def R_axis(axis, deg):
    a = math.radians(deg); axis = np.array(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K

# rotation applied before laying the part on the bed
FLAT_Y_POS = R_axis((1, 0, 0), -90)   # +y face -> down? (y -> -z)
PRINT_ROT = {
    'base_block': (np.eye(3), 'flat on its bottom face (the plate), 100% infill, no supports'),
    'tower_upper': (np.eye(3), 'flange down'),
    'horn_coupler': (np.eye(3), 'disc down, teeth up (printed solid)'),
    'yaw_cross': (np.eye(3), 'flat (the cross disc lies on the bed; loads are in the layer plane), 100% infill'),
    'yaw_shaft': (np.eye(3), 'standing, wide end down, 100% infill or 6 walls'),
    'bearing_spacer': (np.eye(3), 'standing'),
    'top_washer': (np.eye(3), 'flat'),
    'turntable': (np.eye(3), 'plate down'),
    'upper_arm_plate_L': (R_axis((1, 0, 0), 90), 'flat on its INNER face (|y| 29.5); the gear layer and the bearing pocket grow upward, the pocket opens up (no supports)'),
    'upper_arm_plate_R': (R_axis((1, 0, 0), -90), 'flat on its INNER face (|y| 29.5); the gear layer and the bearing pocket grow upward, the pocket opens up (no supports)'),
    'shoulder_cheek_L': (R_axis((1, 0, 0), -90), 'on its OUTER face (the flat 16 mm plate), inner face up: pin, pocket and foot flange stand up (no supports; print 2: L and R are mirror images)'),
    'shoulder_cheek_R': (R_axis((1, 0, 0), 90), 'on its OUTER face (the flat 16 mm plate), inner face up: pin, pocket and foot flange stand up (no supports)'),
    'pinion_L': (R_axis((1, 0, 0), 90), 'STANDING on its inner face (the Oldham pocket face on the bed, the pocket and channel open downward), journal up, no supports (print 2: same print as _R)'),
    'pinion_R': (R_axis((1, 0, 0), -90), 'STANDING on its inner face (the Oldham pocket face on the bed, the pocket and channel open downward), journal up, no supports (same print as _L)'),
    'shoulder_coupler_L': (R_axis((1, 0, 0), 90), 'Oldham hub: disc down, tongue segments up (print 2: same print as _R)'),
    'shoulder_coupler_R': (R_axis((1, 0, 0), -90), 'Oldham hub: disc down, tongue segments up (same print as _L)'),
    'shoulder_oldham_L': (R_axis((0, 1, 0), 90), 'Oldham middle disc: ON ITS RIM (disc axis horizontal, groove vertical along the build direction, tongue segments as ribs on the side face), brim, no supports (print 2: same print as _R)'),
    'shoulder_oldham_R': (R_axis((0, 1, 0), 90), 'Oldham middle disc: ON ITS RIM (same print as _L)'),
    'upper_arm_spacer': (np.eye(3), 'as modelled'),
    'elbow_cradle': (np.eye(3), 'floor down'),
    'forearm_plate_L': (R_axis((1, 0, 0), 90), 'flat on its inner face'),
    'forearm_plate_R': (R_axis((1, 0, 0), -90), 'flat on its inner face'),
    'forearm_spacer': (np.eye(3), 'as modelled'),
    'wrist_cradle': (np.eye(3), 'floor down'),
    'wrist_bracket': (np.eye(3), 'standing on the bottom edges of its plates and cross plate'),
    'gripper_frame': (R_axis((0, 1, 0), -90), 'on its back plate, floor and side wall standing up'),
    'gripper_cover': (np.eye(3), 'cover plate down, tray walls up'),
    'finger_L': (np.eye(3), 'flat, gear side down, pad standing up'),
    'finger_R': (np.eye(3), 'flat, gear side down, pad standing up, pivot pin up'),
    'mast_corner': (R_axis((1, 0, 0), 135), 'on its chamfered edge (the 10 mm flat on the boom\'s top / -y edge): the boom tunnel stands as a diamond and the mast socket leans 45 deg, so nothing needs support'),
    'a010_holder': (R_axis((1, 0, 0), 135), 'on its chamfered edge (the 10 mm flat on the sleeve\'s top / -y edge), like the mast corner: boom tunnel a diamond, A010 pocket opening up at 45 deg; no supports'),
    'fit_coupon': (np.eye(3), 'flat'),
}


def _mass(name, shp):
    from assembly import shape_to_mesh
    m = shape_to_mesh(shp)
    g30, f = MS.print_mass_g(name, m, 0.30); g50, _ = MS.print_mass_g(name, m, 0.50)
    return dict(est_mass_g_30pct=round(g30, 1), est_mass_g_50pct=round(g50, 1), solid_fraction=round(f, 2))


def export_all():
    info = {}
    items = dict(P.PARTS); items['fit_coupon'] = (P.fit_coupon, 'none', 1)
    for name, (fn, link, qty) in items.items():
        shp = fn()
        cq.exporters.export(cq.Workplane().add(shp), os.path.join(STEP, name + '.step'))
        R, note = PRINT_ROT[name]
        s2 = transform(shp, R, (0, 0, 0))
        bb = s2.BoundingBox()
        s2 = transform(s2, np.eye(3), (-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))
        cq.exporters.export(cq.Workplane().add(s2), os.path.join(STL, name + '.stl'), tolerance=0.02, angularTolerance=0.15)
        bb = s2.BoundingBox()
        vol = shp.Volume()
        info[name] = dict(link=link, qty=qty, print=note, bbox_mm=[round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
                          solid_cc=round(vol / 1000, 2), **_mass(name, shp))
        print(name, info[name], flush=True)
    # full assembly STEP at the home pose (parts + servo dummies)
    import assembly as A
    T = A.fk([0, math.radians(90), math.radians(-90), 0, 0, 0])
    asm = cq.Assembly(name='robot_arm_home')
    for name, (fn, link, qty) in P.PARTS.items():
        shp = transform(fn(), T[link][:3, :3], T[link][:3, 3])
        asm.add(shp, name=name, color=cq.Color(0.85, 0.55, 0.15, 1.0))

    for name, (fr, link) in P.SERVOS.items():
        shp = transform(servo_dummy(fr), T[link][:3, :3], T[link][:3, 3])
        asm.add(shp, name='servo_' + name, color=cq.Color(0.15, 0.15, 0.18, 1.0))
    asm.save(os.path.join(STEP, 'assembly_home_pose.step'))
    json.dump(info, open(os.path.join(OUT, 'parts_info.json'), 'w'), indent=1)
    return info


if __name__ == '__main__':
    export_all()
