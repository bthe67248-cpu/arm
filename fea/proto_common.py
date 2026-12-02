"""Helpers for prototype variants: cut windows / add ribs on the existing CAD shapes (cad/ itself is never edited),
and the mass / shoulder-torque bookkeeping.  A proto module defines VARIANTS = {model: {name: fn}}; fn() returns
(builder_kwargs, {part_name: proto_shape}).  Run:  python run_models.py <model> --proto proto_links:v1
"""
import numpy as np
import fe  # puts cad/ and sim/ on sys.path
import cadquery as cq
import fe
import parts as P
from lib import box, cyl, build
from build import _mass

PART_LINK = {'upper_arm_plate_L': 'upper', 'upper_arm_plate_R': 'upper', 'upper_arm_spacer': 'upper', 'elbow_cradle': 'upper',
             'forearm_plate_L': 'fore', 'forearm_plate_R': 'fore', 'forearm_spacer': 'fore', 'wrist_cradle': 'fore',
             'wrist_bracket': 'wrist', 'gripper_frame': 'roll', 'gripper_cover': 'roll', 'finger_L': 'roll', 'finger_R': 'roll'}


def rbox(lo, hi, r=1.5, axis='Z'):
    """Box with its edges parallel to `axis` rounded (r mm): a window cutter that does not make sharp internal corners."""
    lo = np.asarray(lo, float); hi = np.asarray(hi, float)
    b = box(lo, hi)
    if r > 0:
        b = cq.Workplane('XY').add(b).edges(f'|{axis}').fillet(r).val()
    return b


def cut(shape, cutters):
    for c in cutters:
        shape = shape.cut(c)
    return shape


def fuse(shape, adds):
    return shape.fuse(*adds).clean() if adds else shape


def delta(name, shape):
    """grams (50 % infill) removed from the baseline part and where (centroid of the removed material, link frame mm)."""
    base = P.PARTS[name][0]()
    m0 = _mass(name, base)['est_mass_g_50pct']; m1 = _mass(name, shape)['est_mass_g_50pct']
    v0, v1 = base.Volume(), shape.Volume()
    c0 = np.array(base.Center().toTuple()); c1 = np.array(shape.Center().toTuple())
    dv = v0 - v1
    cpos = (v0 * c0 - v1 * c1) / dv if abs(dv) > 1e-6 else c0
    return dict(part=name, g0=m0, g1=m1, d_g=round(m1 - m0, 2), vol0=v0, vol1=v1, at=[round(float(x), 1) for x in cpos])


def torque_saving(deltas):
    """Static shoulder / elbow / wrist-pitch torque (N m, arm straight and level, 50 g payload) before and after."""
    import torque_effect as TE
    base = TE.torque_with()
    ch = {}
    for d in deltas:
        if d['part'] not in PART_LINK:        # yaw-link parts (turntable): no static shoulder torque
            continue
        ch.setdefault(PART_LINK[d['part']], []).append((d['d_g'], tuple(d['at'])))
    new = TE.torque_with(ch)
    return dict(base=base, new=new, saved_mNm={k: round(1000 * (base[k] - new[k]), 2) for k in ('shoulder', 'elbow', 'wrist')},
                grams=round(sum(d['d_g'] for d in deltas), 2))
