"""Prototype v1 for the two links: larger plate slots (3.5 mm rails), pockets through the cradles' rear block, windows in the
cradle walls.  Screw / nut positions, horn patterns, servo faces and the spacer are untouched; everything still prints on the
same face without supports (slots and windows go through the print direction of the plates; the pockets are open along x)."""
import numpy as np
import fe  # puts cad/ and sim/ on sys.path
import parts as P
from params import *
from lib import *
from parts import slot_plate_xz, horn_pattern, m3_cb
import proto_common as PC
from proto_common import rbox


def plate_v1(side, L, fr_horn, spacer_x, hw=7.5):
    y0, y1 = (YOKE_IN, YOKE_OUT) if side > 0 else (-YOKE_OUT, -YOKE_IN)
    xe = L + BLOCK_SCREW_X
    adds = [slot_plate_xz([(0, 0, HUB_R), (xe, 0, LINK_H / 2)], y0, y1)]
    yo = y1 if side > 0 else y0
    n = (0, side, 0)
    cuts = horn_pattern(fr_horn, +1, YOKE_T, cb=1.0)
    for xx in (xe, spacer_x + 5.0):
        for zz in (5.0, -5.0):
            cuts += m3_cb((xx, yo, zz), n, YOKE_T, cb=0)
    # same slot extents as the baseline (a-4.5 .. b+4.5), but 15 mm tall (3.5 mm rails) instead of 9 mm
    for (a, b) in ((HUB_R + 6, spacer_x - 6), (spacer_x + 16, xe - 9)):
        if b - a > 10:
            d = hw - 4.5
            if b - a - 2 * d > 0:
                cuts.append(slot_plate_xz([(a + d, 0, hw), (b - d, 0, hw)], y0 - 1, y1 + 1))
    return build(adds, cuts)


def cradle_v1(base, L, wall_win=True, block_pockets=True):
    """base: the baseline cradle shape (elbow_cradle or wrist_cradle); L: its servo axis x in the link frame."""
    cuts = []
    if block_pockets:
        # rear block x L-35..L-25.5, screws/nuts at y = +-29.5 and z = +-5; leave the screw / nut zone |y| > 18 and a 4 mm bridge in the middle
        for s in (1, -1):
            lo, hi = sorted((s * 11.0, s * 18.0))
            cuts.append(rbox((L + BLOCK_X[0] - 1, lo, -7.5), (L + BLOCK_X[1] + 1, hi, 6.5), 1.5, 'X'))
    if wall_win:
        for s in (1, -1):
            # wall between the servo's horn clearance (r 8.5) and its rear case screws (x L-22.5): window 7 x 11
            lo, hi = sorted((s * 9.0, s * 40.0))
            cuts.append(rbox((L - 18.0, lo, -5.5), (L - 11.5, hi, 5.5), 1.5, 'Y'))
    return PC.cut(base, cuts)


def v1_upper():
    pl = (plate_v1(+1, L2, P.FR_SH_U[0], SPACER_X0), plate_v1(-1, L2, P.FR_SH_U[1], SPACER_X0))
    cr = cradle_v1(P.elbow_cradle(), L2)
    return dict(plates=pl, cradle=cr), {'upper_arm_plate_L': pl[0], 'upper_arm_plate_R': pl[1], 'elbow_cradle': cr}


def v1_fore():
    pl = (plate_v1(+1, L3, P.FR_EL_F[0], SPACER_X0_FOREARM), plate_v1(-1, L3, P.FR_EL_F[1], SPACER_X0_FOREARM))
    cr = cradle_v1(P.wrist_cradle(), L3)
    return dict(plates=pl, cradle=cr), {'forearm_plate_L': pl[0], 'forearm_plate_R': pl[1], 'wrist_cradle': cr}


def fore_cradle_only():
    cr = cradle_v1(P.wrist_cradle(), L3)
    return dict(cradle=cr), {'wrist_cradle': cr}


def fore_plates_only():
    pl = (plate_v1(+1, L3, P.FR_EL_F[0], SPACER_X0_FOREARM), plate_v1(-1, L3, P.FR_EL_F[1], SPACER_X0_FOREARM))
    return dict(plates=pl), {'forearm_plate_L': pl[0], 'forearm_plate_R': pl[1]}


VARIANTS = {'upper_arm': {'v1': v1_upper}, 'forearm': {'v1': v1_fore, 'cradle': fore_cradle_only, 'plates': fore_plates_only}}
