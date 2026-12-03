"""Angular lash of the two Oldham couplings, measured on the actual CAD solids (not from the clearance formula).

Each stage is two printed parts with a tongue in a slot (nominal clearance 0.10 mm per side).  One part is held, the other is turned about the common axis until the
solids first overlap (> 0.0005 mm3) on each side; the free angle is the sum of the two.  Shoulder: hub -> disc (hub stage) and disc -> pinion (pinion stage), two stages in
series, referred to the joint through the 2:1 gear (/ 2).  Yaw: hub -> cross and cross -> shaft, 1:1.  Also the formula value 2 c / r_contact used in params / misalign.py.
    python lash.py        -> results/lash.json
"""
import json, math, os, sys, tempfile
import numpy as np
import trimesh
import fe
import cadquery as cq
import parts as P
from params import *
from trimesh.boolean import intersection

TOOL = 335.0                      # mm, yaw/shoulder axis to the tool centre point (same lever as misalign.py / v2 reports)
TH = 0.0005                       # mm3 overlap that counts as contact (a 0.01 mm3 threshold adds about 0.06 deg: the overlap grows with the penetration squared)


def mesh(name):
    f = tempfile.mktemp(suffix='.stl'); cq.exporters.export(cq.Workplane(obj=P.PARTS[name][0]()), f, tolerance=0.005, angularTolerance=0.02)
    m = trimesh.load(f); os.remove(f); return m


def ov(a, b):
    return float(intersection([a, b], engine='manifold').volume)


def turned(m, deg, point, axis):
    m = m.copy(); m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(deg), axis, point=point)); return m


def free_angle(fixed, moving, point, axis, hi=6.0):
    """angle (deg) the moving part can turn each way before overlapping the fixed one; returns (plus, minus)"""
    out = []
    for sg in (1, -1):
        lo_, hi_ = 0.0, hi
        if ov(fixed, turned(moving, sg * hi_, point, axis)) <= TH:
            out.append(float('nan')); continue
        for _ in range(22):
            mid = 0.5 * (lo_ + hi_)
            if ov(fixed, turned(moving, sg * mid, point, axis)) > TH: hi_ = mid
            else: lo_ = mid
        out.append(0.5 * (lo_ + hi_))
    return out


def stage(name, fixed, moving, point, axis):
    p, m = free_angle(fixed, moving, point, axis)
    return dict(stage=name, plus_deg=round(p, 3), minus_deg=round(m, 3), free_deg=round(p + m, 3))


if __name__ == '__main__':
    O = SH_OLD
    res = {}
    # ---- shoulder (left side, pinion frame: axis along y through (SH_PINION_X?) -> parts are in the 'pinion' frame, axis through the origin)
    hub, disc, pin = mesh('shoulder_coupler_L'), mesh('shoulder_oldham_L'), mesh('pinion_L')
    ax = (0, 1, 0); pt = (0, 0, 0)
    s1 = stage('hub tongue in disc groove', hub, disc, pt, ax)
    # the same stage with the 1.0 mm groove-floor fillet taken out (gfil 0.05): the straight walls alone, to separate the fillet corner (see the 'note' below)
    SH_OLD['gfil'] = 0.05; disc_nf = mesh('shoulder_oldham_L'); SH_OLD['gfil'] = O['gfil'] if False else 1.0
    s1_nf = stage('hub tongue in disc groove, no floor fillet', hub, disc_nf, pt, ax)
    s2 = stage('disc tongue in pinion channel', pin, disc, pt, ax)
    tot_pin = s1['free_deg'] + s2['free_deg']
    c = O['clear']
    rch = O['hub_rout'] - 0.5 * O['contact_len']; rcp = O['r_out'] - 0.5 * O['contact_len']
    formula = math.degrees(2 * c / rch + 2 * c / rcp)
    res['shoulder'] = dict(hub_stage=s1, hub_stage_without_floor_fillet=s1_nf,
                           note='first touch of the real solids; the hub stage touches earlier than 2c/r because the 1.0 mm groove-floor fillet of the disc passes within 0.037 mm of the hub tongue top edge (y 34.4); without the fillet the straight walls give the stage value in hub_stage_without_floor_fillet', pinion_stage=s2, total_at_pinion_deg=round(tot_pin, 3), at_joint_deg=round(tot_pin / SH_RATIO, 3),
                           at_tool_mm=round(math.radians(tot_pin / SH_RATIO) * TOOL, 2),
                           formula_at_pinion_deg=round(formula, 3), formula_at_joint_deg=round(formula / SH_RATIO, 3), formula_at_tool_mm=round(math.radians(formula / SH_RATIO) * TOOL, 2),
                           mesh_backlash_at_joint_deg=round(math.degrees(SH_GEAR['backlash'] / (SH_GEAR['m'] * SH_GEAR['z_pinion'] / 2) / SH_RATIO), 3))
    # ---- yaw (frame: yaw axis = z through the origin)
    H, C, S = mesh('horn_coupler'), mesh('yaw_cross'), mesh('yaw_shaft')
    ax = (0, 0, 1)
    y1 = stage('cross stubs in hub tooth pairs', H, C, pt, ax)
    y2 = stage('cross stubs in shaft tooth pairs', S, C, pt, ax)
    tot = y1['free_deg'] + y2['free_deg']
    xc = 0.5 * (COUPLER['tooth_x'][0] + YAWO['stub_r'] - YAWO['stroke'])
    fy = math.degrees(2 * YAWO['clear'] / xc * 2)
    res['yaw'] = dict(hub_stage=y1, shaft_stage=y2, total_deg=round(tot, 3), at_tool_mm=round(math.radians(tot) * TOOL, 2),
                      formula_total_deg=round(fy, 3), formula_at_tool_mm=round(math.radians(fy) * TOOL, 2),
                      v2_two_dog_total_deg=round(math.degrees(2 * 0.1413716694115407 / 8.1), 3), v2_two_dog_at_tool_mm=round(math.radians(math.degrees(2 * 0.1413716694115407 / 8.1)) * TOOL, 2))
    print(json.dumps(res, indent=1))
    json.dump(res, open(os.path.join(fe.HERE, 'results', 'lash.json'), 'w'), indent=1)
