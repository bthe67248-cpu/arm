"""Prototypes for the distal / yaw parts.
 wrist_bracket v1 : 4 mm x 6 mm flanges on the outer edge of the cross plate (a T-section instead of a flat plate) for the lateral push,
                    plus a window in the low-stress lower part of the cross plate.  Prints standing as before, no supports.
 roll_link v1     : two windows in the gripper-frame floor and the camera-tray walls (low-stress), nothing near screws/axle/horn.
 turntable v1     : hub boss and rear outside gussets to stiffen the twist about the yaw axis (adds mass; stiffness only).
"""
import numpy as np
import fe
import parts as P
from params import *
from lib import box, cyl, build
import proto_common as PC
from proto_common import rbox


def wrist_v1(flange=True, window=True):
    base = P.wrist_bracket()
    cx0, cx1 = WB_CROSS_X
    zlo, zhi = -27.0, 12.0
    adds, cuts = [], []
    if flange:
        for s in (1, -1):
            y0, y1 = (WB_OUT, WB_OUT + 4.0) if s > 0 else (-WB_OUT - 4.0, -WB_OUT)
            adds.append(box((cx1 - 6.0, y0, zlo), (cx1, y1, zhi)))
    if window:   # between the roll-servo screw rows (z +7 / -22, y +-8) and below the horn clearance circle
        cuts.append(rbox((cx0 - 1, -5.0, -20.0), (cx1 + 1, 5.0, -12.5), 1.5, 'X'))
    shp = PC.fuse(base, adds)
    shp = PC.cut(shp, cuts)
    return dict(shape=shp), {'wrist_bracket': shp}


def roll_v1():
    fr = P.gripper_frame(); cv = P.gripper_cover()
    f0, f1 = FLOOR_Z; c0, c1 = COVER_Z
    fcuts = [rbox((10.0, -2.0, f0 - 1), (24.0, 9.0, f1 + 1), 2.0, 'Z'),
             rbox((36.5, 3.0, f0 - 1), (42.0, 19.0, f1 + 1), 2.0, 'Z')]
    fr2 = PC.cut(fr, fcuts)
    ccuts = [rbox((17.5, -14.5, c1 + 3.0), (28.5, 14.5, c1 + 19.0), 2.0, 'Y')]
    cv2 = PC.cut(cv, ccuts)
    return dict(frame=fr2, cover=cv2), {'gripper_frame': fr2, 'gripper_cover': cv2}


def turntable_v1():
    base = P.turntable()
    p0, p1 = TURNTABLE['plate']
    adds = [cyl((0, 0, p1 - 0.01), (0, 0, 1), 14.5, PAD_H + 0.01)]
    import cadquery as cq
    for s in (1, -1):
        y0, y1 = (PAIR_CASE_OUT + WALL_T - 0.01, PAIR_CASE_OUT + WALL_T + 3.0) if s > 0 else (-(PAIR_CASE_OUT + WALL_T + 3.0), -(PAIR_CASE_OUT + WALL_T - 0.01))
        adds.append(P.prism_xz([(-27.5, p1 - 0.01), (-12.0, p1 - 0.01), (-27.5, p1 + 30.0)], y0, y1) if hasattr(P, 'prism_xz') else None)
    adds = [a for a in adds if a is not None]
    shp = PC.fuse(base, adds)
    return dict(shape=shp), {'turntable': shp}


VARIANTS = {'wrist_bracket': {'v1': wrist_v1, 'flange': lambda: wrist_v1(True, False), 'window': lambda: wrist_v1(False, True)},
            'roll_link': {'v1': roll_v1}, 'turntable': {'v1': turntable_v1}}
