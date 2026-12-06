"""v4 concept: direct-drive shoulder (no gears), every link one central beam, servos outermost with their horns
pointing inward, shorter links. Reuses the v3 base, yaw stack, wrist bracket, gripper and mast.

Run:  python cad_v4/v4.py  (from the repo root, with the arm venv)
Writes cad_v4/out/: step/, stl_home/ (posed at home, mm), kinds.json, report.json
"""
import json, math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))

import numpy as np
import cadquery as cq
from params import *
from lib import *
import parts as P

X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
NX = (-1, 0, 0)

# ---------------- v4 numbers ----------------
# Every link is ONE central beam. The shoulder and elbow pairs sit on the OUTSIDE of the joint, one servo each side,
# bodies outermost, horns pointing INWARD into the child link's hub. The parent holds each servo body from the
# inside with a short post screwed to the case's horn face (the two far case screws). Nothing wraps around the
# outside of a servo. The wrist works the same way with one servo; its other side turns on a printed pin.
L2_4 = 90.0                      # shoulder axis -> elbow axis (v3: 110; 70 until 2026-12-05: too short for straight-down grabs)
L3_4 = 90.0                      # elbow axis -> wrist axis   (v3: 100)
TT_TOP = TURNTABLE['plate'][1]   # 73, turntable plate top
H4 = 90.0                        # shoulder axis: the upper arm's hub (r 12) clears the yaw bolt head (on the plate top, z 73..76) by 2 mm
HUB_HALF = 10.0                  # hubs |y| <= 10
SLOT_HALF = 7.0                  # slot inside each hub (|y| < 7), open to the back: room for an L-key to the horn screws
BOSS, BOSS_R = 1.0, 9.0          # boss under each horn, so cheek + boss = 4 mm (the arm's M2x6 countersunk horn screws)
HORN_SEAT = HUB_HALF + BOSS      # 11
CASE_IN = HORN_SEAT + SERVO['horn_t']      # 14 case inner (horn) face
SVC = CASE_IN + HALF_T                     # 25.5 case mid-plane
CASE_OUT = CASE_IN + SERVO['T']            # 37 outermost face
POST_IN = HUB_HALF + 0.3                   # 10.3 posts from here to the case face
POST_R = 13.0                              # posts stay this far from the joint axis (horn r 8, boss r 9)
BEAM_HALF = 8.0                            # beams |y| <= 8, 22 high
BEAM_H = HUB_R                            # 12: beams as tall as the hubs and posts, so a link lies flat on the bed (layers along the beam)


def fr_in(o, s, Y=X):
    """Servo frame with the horn pointing INWARD (toward y = 0) from side s."""
    return Frame(o, Y=Y, Z=(0, -s, 0))


FR_SH4 = [fr_in((0, s * SVC, H4), s) for s in (1, -1)]          # yaw frame, cases extend backward
FR_SH4_U = [fr_in((0, s * SVC, 0), s) for s in (1, -1)]         # the same horns in the upper-arm frame
FR_EL4 = [fr_in((L2_4, s * SVC, 0), s) for s in (1, -1)]        # upper-arm frame, cases extend back along the arm
FR_EL4_F = [fr_in((0, s * SVC, 0), s) for s in (1, -1)]         # forearm frame
FR_WR4 = fr_in((L3_4, SVC, 0), 1)                               # forearm frame, wrist servo on +y
FR_WR4_W = fr_in((0, SVC, 0), 1)                                # wrist frame
# roll servo turned half a turn about the tool axis (v3: P.FR_ROLL): its case now stands ABOVE the tool axis (z -9.5 .. +24.5),
# so the wrist can fold the gripper down and back under the forearm (to about -125 deg) without the case hitting it
FR_ROLL4 = Frame((ROLL_MID_X, 0, 0), Y=(0, 0, -1), Z=X)


def hub(frs, pin_side=0):
    """Hub on a joint axis (link frame: axis = y through the origin). Bosses and horn screws for each servo frame in frs;
    pin_side = -1 adds a printed pivot pin on -y instead of a second horn."""
    adds = [cyl((0, -HUB_HALF, 0), Y, HUB_R, 2 * HUB_HALF)]
    cuts = []
    for fr in frs:
        s = 1 if fr.o[1] > 0 else -1
        adds.append(cyl((0, s * HUB_HALF - (BOSS if s < 0 else 0), 0), Y, BOSS_R, BOSS))
        cuts += horn_pattern_csk(fr, +1, HUB_HALF - SLOT_HALF + BOSS)
    if pin_side:
        L = POST_IN + (CASE_IN - POST_IN) - 0.3 - HUB_HALF           # pin reaches 0.3 short of the post's outer face
        adds.append(cyl((0, pin_side * HUB_HALF, 0), (0, pin_side, 0), PIVOT_PIN['d'] / 2, L))
    cuts.append(cyl((0, -SLOT_HALF, 0), Y, 10.0, 2 * SLOT_HALF))
    cuts.append(box((-HUB_R - 1, -SLOT_HALF, -10.0), (0, SLOT_HALF, 10.0)))   # slot opens to the back
    return adds, cuts


def beam(x1):
    """Central beam from the hub to x1, lightened by a row of diamond holes (45 deg roofs: no supports when the link is
    printed lying flat, which keeps the layers along the beam)."""
    adds = [slot_plate_xz([(0, 0, HUB_R), (x1, 0, BEAM_H)], -BEAM_HALF, BEAM_HALF)]
    cuts = []
    a, b, r, pitch = HUB_R + 4, x1 - 4, 6.0, 15.0          # diamonds 12 mm across, webs 3 mm
    n = int((b - a - 2 * r) // pitch) + 1 if b - a >= 2 * r else 0
    x0 = (a + b) / 2 - (n - 1) * pitch / 2
    for k in range(n):
        c = x0 + k * pitch
        cuts.append(prism_xz([(c - r, 0), (c, r), (c + r, 0), (c, -r)], -BEAM_HALF - 1, BEAM_HALF + 1))
    return adds, cuts


def posts(ax_x, ax_z, frs, x0, x1, z0, z1):
    """Posts between the child's hub and each servo's horn face (|y| 10.3 .. 14), kept POST_R off the axis,
    holding the case with its two far screws (heads on the inner face)."""
    adds, cuts = [], []
    for fr in frs:
        s = 1 if fr.o[1] > 0 else -1
        ys = sorted((s * POST_IN, s * CASE_IN))
        p = box((x0, ys[0], z0), (x1, ys[1], z1)).cut(cyl((ax_x, ys[0] - 1, ax_z), Y, POST_R, ys[1] - ys[0] + 2))
        adds.append(p)
        cuts += case_screws(fr, +1, CASE_IN - POST_IN, which=(2, 3))
    return adds, cuts


# =====================================================================================
def turntable4():
    """v3 hub socket on the yaw shaft + a flat plate + two posts holding the shoulder servos, which sit outermost."""
    p0, p1 = TURNTABLE['plate']
    adds = [rrect_xy(-31.0, 16.0, -CASE_OUT, CASE_OUT, p0, p1, 4.0)]
    a, c = posts(0.0, H4, FR_SH4, -30.0, -8.0, p1 - 0.01, H4 + 12.0)
    adds += a; cuts = c
    adds.append(box((-31.0, -CASE_IN, p0), (-26.5, CASE_IN, H4 + 2.0)))                   # back wall joining the posts
    for s in (1, -1):                                                                      # pads under the cases
        ys = sorted((s * (CASE_IN + 0.5), s * (CASE_OUT - 0.5)))
        for x0, x1 in ((-24.0, -12.0), (-2.0, 8.0)):
            adds.append(box((x0, ys[0], p1 - 0.01), (x1, ys[1], H4 - 10.0)))
    tt = TURNTABLE
    dsock = cyl((0, 0, p0 - 0.1), Z, 8.25 / 2, tt['socket_top'] - p0 + 0.1)
    dsock = dsock.intersect(box((-SHAFT['d_flat'] / 2 - 0.1, -6, tt['ring'][0] - 1), (SHAFT['d_flat'] / 2 + 0.1, 6, tt['socket_top'] + 1)))
    cuts.append(dsock)
    fl = SHAFT['d_flat'] / 2 + 0.1
    cuts += [P.d_prism(8.25 / 2, fl, p0 - 0.1, p0 + 0.2, 0.3), P.d_prism(8.25 / 2, fl, p0 + 0.19, p0 + 0.4, 0.15)]
    cuts.append(cyl((0, 0, tt['ring'][0] - 1), Z, M3_CLEAR / 2, 20))
    cuts.append(box((-32.0, -6.0, p1 + 3.0), (-26.0, 6.0, H4 - 6.0)))                    # cable window in the back wall
    return build(adds, cuts)


def upper_arm4():
    """One beam: hub on the two shoulder horns, then at the elbow a cross block and two posts holding the elbow servos."""
    L = L2_4
    a1, c1 = hub(FR_SH4_U)
    a2, c2 = beam(L - 30.0)
    a3, c3 = posts(L, 0.0, FR_EL4, L - 35.0, L - 8.0, -12.0, 12.0)
    block = box((L - 35.0, -CASE_IN, -BEAM_H), (L - 27.0, CASE_IN, BEAM_H))
    cuts = c1 + c2 + c3 + [box((L - 46.0, -4.0, -4.0), (L - 26.0, 4.0, 4.0))]               # cable tunnel through the block
    return build(a1 + a2 + a3 + [block], cuts)


def forearm4():
    """One beam: hub on the two elbow horns, then at the wrist a cross block, a post for the wrist servo (+y)
    and a post with the bore for the wrist bracket's pivot pin (-y)."""
    L = L3_4
    a1, c1 = hub(FR_EL4_F)
    a2, c2 = beam(L - 30.0)
    a3, c3 = posts(L, 0.0, [FR_WR4], L - 35.0, L - 8.0, -12.0, 12.0)
    block = box((L - 35.0, -CASE_IN, -BEAM_H), (L - 27.0, CASE_IN, BEAM_H))
    piv = box((L - 35.0, -CASE_IN, -12.0), (L, -POST_IN, 12.0)).fuse(cyl((L, -CASE_IN, 0), Y, 11.0, CASE_IN - POST_IN))
    cuts = c1 + c2 + c3
    cuts.append(cyl((L, -CASE_IN - 1, 0), Y, PIVOT_PIN['bore'] / 2, CASE_IN - POST_IN + 2))
    cuts.append(box((L - 46.0, -4.0, -4.0), (L - 26.0, 4.0, 4.0)))
    return build(a1 + a2 + a3 + [block, piv], cuts)


def wrist_bracket4():
    """Hub between the forearm's two wrist posts (wrist horn on +y, printed pivot pin on -y), side walls
    and the v3 cross plate + rails that hold the roll servo."""
    cx0, cx1 = WB_CROSS_X
    zlo, zhi = -12.0, 27.0                     # the roll servo case is above the tool axis (FR_ROLL4)
    a1, c1 = hub([FR_WR4_W], pin_side=-1)
    adds = list(a1)
    for s in (1, -1):
        y0, y1 = sorted((s * SLOT_HALF, s * HUB_HALF))
        adds.append(prism_xz([(0, -HUB_R), (cx1, zlo), (cx1, zhi), (cx0 - 3, zhi), (0, HUB_R)], y0, y1))
        r0, r1 = sorted((s * 10.2, s * 12.7))
        adds.append(box((cx1 - 0.01, r0, 2.0), (cx1 + 12.0, r1, zhi)))     # rails only above z 2: below, the forearm posts pass when the wrist folds
    adds.append(box((cx0, -10.2, zlo), (cx1, 10.2, zhi)))                                 # cross plate (roll case screws at |y| 8)
    adds.append(box((cx0, -12.7, 2.0), (cx1, 12.7, zhi)))                                 # wide enough to carry the rails, above z 2 only
    cuts = list(c1)
    cuts += horn_clear(FR_ROLL4, -1, cx1 - cx0)
    cuts += case_screws(FR_ROLL4, -1, cx1 - cx0)
    return build(adds, cuts)


PARTS4 = {
    'base_block': (P.base_block, 'base'),
    'tower_upper': (P.tower_upper, 'base'),
    'horn_coupler': (P.horn_coupler, 'yaw'),
    'yaw_cross': (P.yaw_cross, 'yaw'),
    'yaw_shaft': (P.yaw_shaft, 'yaw'),
    'bearing_spacer': (P.bearing_spacer, 'yaw'),
    'top_washer': (P.top_washer, 'yaw'),
    'turntable': (turntable4, 'yaw'),
    'upper_arm': (upper_arm4, 'upper'),
    'forearm': (forearm4, 'fore'),
    'wrist_bracket': (wrist_bracket4, 'wrist'),
    'gripper_frame': (P.gripper_frame, 'roll'),
    'gripper_cover': (P.gripper_cover, 'roll'),
    'finger_L': (lambda: P.finger(-1), 'jaw'),
    'finger_R': (lambda: P.finger(+1), 'jaw2'),
    'mast_corner': (P.mast_corner, 'base'),
    'a010_holder': (P.a010_holder, 'base'),
}
SERVOS4 = {
    'yaw': (P.FR_YAW, 'base'),
    'shoulder_A': (FR_SH4[0], 'yaw'), 'shoulder_B': (FR_SH4[1], 'yaw'),
    'elbow_A': (FR_EL4[0], 'upper'), 'elbow_B': (FR_EL4[1], 'upper'),
    'wrist_pitch': (FR_WR4, 'fore'),
    'wrist_roll': (FR_ROLL4, 'wrist'),
    'gripper': (P.FR_GRIP, 'roll'),
}

# ---------------- kinematics ----------------
LINKS = ['base', 'yaw', 'upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2']
PARENT = {'yaw': 'base', 'upper': 'yaw', 'fore': 'upper', 'wrist': 'fore', 'roll': 'wrist', 'jaw': 'roll', 'jaw2': 'roll'}
JOINTS = {
    'yaw': ((0, 0, 0), (0, 0, 1)),
    'upper': ((0, 0, H4), (0, -1, 0)),
    'fore': ((L2_4, 0, 0), (0, -1, 0)),
    'wrist': ((L3_4, 0, 0), (0, -1, 0)),
    'roll': ((ROLL_FACE_X, 0, 0), (1, 0, 0)),
    'jaw': ((PIVOT_L[0], PIVOT_L[1], 0), (0, 0, -1)),
    'jaw2': ((PIVOT_R[0], PIVOT_R[1], 0), (0, 0, 1)),
}
NAMES = ['yaw', 'upper', 'fore', 'wrist', 'roll', 'jaw']
HOME = [0, math.radians(90), math.radians(-90), 0, 0, 0]


def rot(axis, a):
    axis = np.asarray(axis, float); axis = axis / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def fk(q):
    q = dict(zip(NAMES, q)); q['jaw2'] = q['jaw']
    T = {'base': np.eye(4)}
    for link in LINKS[1:]:
        o, ax = JOINTS[link]
        A = np.eye(4); A[:3, 3] = o; A[:3, :3] = rot(ax, q[link])
        T[link] = T[PARENT[link]] @ A
    return T


def bought_shapes():
    """Tubes and bearings that the STEP never had (same numbers as cad/assembly.py)."""
    out = {}
    mx, my = MAST_XY; h = TUBE / 2
    out['tube_mast'] = (box((mx - h, my - h, Z0), (mx + h, my + h, Z0 + MAST_LEN)), 'base', 'tube')
    bx0 = mx - TUBE_FIT / 2
    out['tube_boom'] = (box((bx0, my - h, BOOM_Z - h), (bx0 + BOOM_LEN, my + h, BOOM_Z + h)), 'base', 'tube')
    for nm, (z0, z1) in (('bearing_low', TOWER['lower_bearing']), ('bearing_up', TOWER['upper_bearing'])):
        ring = cyl((0, 0, rel(z0)), Z, 11, z1 - z0).cut(cyl((0, 0, rel(z0) - 1), Z, 4, 9))
        out[nm] = (ring, 'base', 'bearing')
    return out


if __name__ == '__main__':
    OUT = os.path.join(HERE, 'out'); os.makedirs(os.path.join(OUT, 'step'), exist_ok=True)
    os.makedirs(os.path.join(OUT, 'stl_home'), exist_ok=True)
    shapes = {}
    for name, (fn, link) in PARTS4.items():
        shapes[name] = (fn(), link, 'part'); print('built', name, flush=True)
    for name, (fr, link) in SERVOS4.items():
        shapes['servo_' + name] = (servo_dummy(fr), link, 'servo')
    shapes.update(bought_shapes())
    os.makedirs(os.path.join(OUT, 'stl_link'), exist_ok=True)       # unposed, in link frames, for the checks
    for name, (shp, link, kind) in shapes.items():
        cq.exporters.export(cq.Workplane().add(shp), os.path.join(OUT, 'stl_link', name + '.stl'), tolerance=0.05, angularTolerance=0.2)
    json.dump({k: [v[1], v[2]] for k, v in shapes.items()}, open(os.path.join(OUT, 'stl_link', 'links.json'), 'w'), indent=1)
    T = fk(HOME)
    asm = cq.Assembly(name='robot_arm_v4_home')
    kinds = {}
    for name, (shp, link, kind) in shapes.items():
        posed = transform(shp, T[link][:3, :3], T[link][:3, 3])
        if kind == 'part':
            cq.exporters.export(cq.Workplane().add(shp), os.path.join(OUT, 'step', name + '.step'))
        cq.exporters.export(cq.Workplane().add(posed), os.path.join(OUT, 'stl_home', name + '.stl'), tolerance=0.01, angularTolerance=0.08)
        kinds[name] = kind
        col = {'part': (0.85, 0.55, 0.15), 'servo': (0.12, 0.12, 0.14), 'tube': (0.75, 0.77, 0.8), 'bearing': (0.55, 0.57, 0.6)}[kind]
        asm.add(posed, name=name, color=cq.Color(*col, 1.0))
    asm.save(os.path.join(OUT, 'step', 'assembly_v4_home.step'))
    json.dump(kinds, open(os.path.join(OUT, 'stl_home', 'kinds.json'), 'w'), indent=1)
    print('exported', len(kinds))
