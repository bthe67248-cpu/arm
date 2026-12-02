"""Builds the data for the 3D build guide (index.html):
  parts.bin   every mesh (float32 xyz in mm, then uint16 triangle indices), in its link's frame
  parts.json  the same bytes as base64, which is what index.html loads (the page host serves .json but not .bin)
  guide.json  kinematics, items (parts, servos, bought parts, every screw and nut), and the steps

Every screw sits in a hole and every M3 nut in a captive-nut slot the CAD actually cuts (holes.json, from holes.py),
and each slot's nut and screw share its axis. Final positions come
from the same link frames and joint chain as cad/assembly.py, so the finished guide is the CAD assembly.
Run:  python holes.py && python make_assets.py && python verify_guide.py
"""
import base64, json, math, os, sys
from collections import OrderedDict, defaultdict
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
import numpy as np
import trimesh
from params import *
import assembly as A
import parts as P
from lib import box, cyl, transform

D = math.radians
HOLES = json.load(open(os.path.join(HERE, 'holes.json')))
CACHE = A.load_meshes()
MESHES = OrderedDict()          # name -> trimesh (link frame, mm)

# ---------------------------------------------------------------- meshes
for n, (link, m, kind) in CACHE.items():
    if not n.startswith('servo_'):
        MESHES[n] = m


def tm(shape, tol=0.1):
    return A.shape_to_mesh(shape, tol)


def servo_mesh(fr, horn=True, idler=True):
    W = SERVO['W']
    s = box((-W / 2, SERVO['y_bot'], -HALF_T), (W / 2, SERVO['y_top'], HALF_T))
    add = []
    if horn:
        add.append(cyl((0, 0, HALF_T - 0.01), (0, 0, 1), SERVO['horn_d'] / 2, SERVO['horn_t'] + 0.01))
    if idler:
        add.append(cyl((0, 0, -HALF_T + 0.01), (0, 0, -1), SERVO['idler_d'] / 2, SERVO['idler_t'] + 0.01))
    if add:
        s = s.fuse(*add).clean()
    return tm(transform(s, fr.R, fr.o))


def horn_mesh(fr, side):
    z0 = side * HALF_T
    c = cyl((0, 0, z0), (0, 0, side), SERVO['horn_d'] / 2, SERVO['horn_t'])
    return tm(transform(c, fr.R, fr.o))


SERVO_MESH = {   # pairs: no back (idler) horns, they face each other and nothing fixes to them
    'servo_yaw': (P.FR_YAW, 'base', True, True),
    'servo_shoulder_A': (P.FR_SH[0], 'yaw', True, False), 'servo_shoulder_B': (P.FR_SH[1], 'yaw', True, False),
    'servo_elbow_A': (P.FR_EL[0], 'upper', True, False), 'servo_elbow_B': (P.FR_EL[1], 'upper', True, False),
    'servo_wrist_pitch': (P.FR_WR, 'fore', False, False),        # goes in bare, horns pressed on afterwards
    'servo_wrist_roll': (P.FR_ROLL, 'wrist', True, True),
    'servo_gripper': (P.FR_GRIP, 'roll', True, True),
}
for n, (fr, link, h, i) in SERVO_MESH.items():
    MESHES[n] = servo_mesh(fr, h, i)
MESHES['horn_wrist_out'] = horn_mesh(P.FR_WR, +1)
MESHES['horn_wrist_idler'] = horn_mesh(P.FR_WR, -1)


def T_of(R=np.eye(3), t=(0, 0, 0)):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t
    return T


def frame_z(z):
    """Rotation whose third column is z."""
    z = np.array(z, float); z /= np.linalg.norm(z)
    a = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
    x = np.cross(a, z); x /= np.linalg.norm(x); y = np.cross(z, x)
    return np.column_stack([x, y, z])


def cyl_z(r, z0, z1, sec=20):
    c = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=sec)
    c.apply_translation((0, 0, (z0 + z1) / 2)); return c


def cone_z(r0, r1, z0, z1, sec=20):
    """Frustum from radius r0 at z0 to r1 at z1."""
    a = np.linspace(0, 2 * math.pi, sec, endpoint=False)
    bot = np.column_stack([r0 * np.cos(a), r0 * np.sin(a), np.full(sec, z0)])
    top = np.column_stack([r1 * np.cos(a), r1 * np.sin(a), np.full(sec, z1)])
    v = np.vstack([bot, top, [[0, 0, z0], [0, 0, z1]]])
    f = []
    for i in range(sec):
        j = (i + 1) % sec
        f += [[i, j, sec + j], [i, sec + j, sec + i], [2 * sec, j, i], [2 * sec + 1, sec + i, sec + j]]
    return trimesh.Trimesh(v, np.array(f), process=True)


def hex_z(af, z0, z1, hole=0.0):
    r = af / math.sqrt(3)
    h = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=6)
    h.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 6, (0, 0, 1)))
    h.apply_translation((0, 0, (z0 + z1) / 2)); return h


def union(*ms):
    return trimesh.util.concatenate(ms)


def box_m(lo, hi):
    lo = np.array(lo, float); hi = np.array(hi, float)
    b = trimesh.creation.box(hi - lo); b.apply_translation((lo + hi) / 2); return b


# fastener prototypes: local z runs from the head into the work; origin = head top (flat heads) or the
# head's bearing face (pan / socket heads). Nuts: local z along the screw (from its head), origin on the face
# toward the head, corners along local y (the way a slot nut slides out), flats across local x.
PROTO = {
    'm2x6_flat': union(cone_z(1.9, 1.0, 0, 1.2), cyl_z(1.0, 1.19, 6.0, 12)),
    'm2x5_flat': union(cone_z(1.9, 1.0, 0, 1.2), cyl_z(1.0, 1.19, 5.0, 12)),
    'm2x5_pan': union(cyl_z(1.9, -1.3, 0, 16), cyl_z(1.0, -0.01, 5.0, 12)),
    'm3x8_socket': union(cyl_z(2.75, -3.0, 0, 16), cyl_z(1.5, -0.01, 8.0, 12)),
    'm3x12_socket': union(cyl_z(2.75, -3.0, 0, 16), cyl_z(1.5, -0.01, 12.0, 12)),
    'm3x16_socket': union(cyl_z(2.75, -3.0, 0, 16), cyl_z(1.5, -0.01, 16.0, 12)),
    'm3x30_socket': union(cyl_z(2.75, -3.0, 0, 16), cyl_z(1.5, -0.01, 30.0, 12)),
    'm3x16_flat': union(cone_z(3.0, 1.5, 0, 1.6), cyl_z(1.5, 1.59, 16.0, 12)),
    'm3_nut': hex_z(5.5, 0, 2.4),             # DIN 934: 5.5 across flats, 2.4 thick; in the printed slots
    'm3_shaft_nut': hex_z(5.5, 0, 2.4),       # the same nut, in the yaw shaft's hex pocket (its own BOM row)
    'm3_nyloc': hex_z(5.5, 0, 4.0),
    'foot': cyl_z(10.0, 0, 5.0, 28),
}
SCREW_LEN = {'m3x8_socket': 8.0, 'm3x12_socket': 12.0, 'm3x16_socket': 16.0}
for k, m in PROTO.items():
    MESHES['proto_' + k] = m

# bought / electronic parts drawn as simple shapes (link frame)
c1 = COVER_Z[1]
MESHES['vai_board'] = box_m((-2.0, -10.0, 10.1), (38.0, 10.0, 11.3))         # Grove Vision AI V2, 40 x 20
MESHES['xiao'] = box_m((8.0, -8.9, 6.4), (29.0, 8.9, 10.1))                 # XIAO ESP32 on its back
cc, cu, cv, cw = P.cam_frame()
Rc = np.column_stack([cu, cv, cw])
cam = union(box_m((-12.5, -12.0, 3.0), (12.5, 12.0, 4.0)),
            cyl_z(4.0, 4.0, 8.5, 20).apply_translation((0, -12 + CAMBOARD['lens_from_ribbon'], 0)))
cam.apply_transform(T_of(Rc, cc))
MESHES['ov5647'] = cam
a010 = box_m((A010_X - A010['h'] / 2, A010_Y - A010['w'] / 2, A010_LENS_Z), (A010_X + A010['h'] / 2, A010_Y + A010['w'] / 2, A010_LENS_Z + A010['t']))
MESHES['a010'] = a010

# ---------------------------------------------------------------- items
LINK_OF = {n: CACHE[n][0] for n in CACHE}
LINK_OF.update({n: v[1] for n, v in SERVO_MESH.items()})
LINK_OF.update(horn_wrist_out='fore', horn_wrist_idler='fore', vai_board='roll', xiao='roll', ov5647='roll', a010='base')
KIND = {}
for n in MESHES:
    k = CACHE[n][2] if n in CACHE else None
    KIND[n] = {'part': 'pla', 'servo': 'servo', 'bought': 'metal'}.get(k, 'metal')
KIND.update({n: 'servo' for n in SERVO_MESH}); KIND.update(horn_wrist_out='horn', horn_wrist_idler='horn',
            vai_board='pcb', xiao='pcb2', ov5647='pcb', a010='dark')
NAMES = {
    'base_block': 'Base block', 'tower_upper': 'Bearing tower', 'horn_coupler': 'Horn coupler', 'yaw_shaft': 'Yaw shaft',
    'bearing_spacer': 'Bearing spacer', 'top_washer': 'Top washer', 'turntable': 'Turntable',
    'upper_arm_plate_L': 'Upper-arm plate, left', 'upper_arm_plate_R': 'Upper-arm plate, right', 'upper_arm_spacer': 'Upper-arm spacer',
    'elbow_cradle': 'Elbow cradle', 'forearm_plate_L': 'Forearm plate, left', 'forearm_plate_R': 'Forearm plate, right',
    'forearm_spacer': 'Forearm spacer', 'wrist_cradle': 'Wrist cradle', 'wrist_bracket': 'Wrist bracket',
    'gripper_frame': 'Gripper frame', 'gripper_cover': 'Gripper cover', 'finger_bushing': 'Finger bushing',
    'finger_L': 'Finger, left (on the servo)', 'finger_R': 'Finger, right', 'mast_corner': 'Mast corner', 'a010_holder': 'A010 holder',
    'servo_yaw': 'Servo 11, yaw', 'servo_shoulder_A': 'Servo 21, shoulder left', 'servo_shoulder_B': 'Servo 22, shoulder right',
    'servo_elbow_A': 'Servo 31, elbow left', 'servo_elbow_B': 'Servo 32, elbow right', 'servo_wrist_pitch': 'Servo 41, wrist pitch',
    'servo_wrist_roll': 'Servo 51, wrist roll', 'servo_gripper': 'Servo 61, gripper',
    'horn_wrist_out': 'Servo 41 horn', 'horn_wrist_idler': 'Servo 41 back horn',
    'tube_mast': '20 x 20 tube, 436 mm (mast)', 'tube_boom': '20 x 20 tube, 250 mm (boom)', 'bearing_low': '608 bearing', 'bearing_up': '608 bearing',
    'vai_board': 'Grove Vision AI V2', 'xiao': 'XIAO ESP32', 'ov5647': 'OV5647-62 camera', 'a010': 'MaixSense A010',
}
PROTO_NAME = {'m2x6_flat': 'M2x6 countersunk', 'm2x5_flat': 'M2x5 countersunk',
              'm2x5_pan': 'M2x5 pan head', 'm3x8_socket': 'M3x8 socket head', 'm3x12_socket': 'M3x12 socket head, aluminium',
              'm3x16_socket': 'M3x16 socket head', 'm3x30_socket': 'M3x30 socket head',
              'm3x16_flat': 'M3x16 countersunk', 'm3_nut': 'M3 hex nut', 'm3_shaft_nut': 'M3 nut (shaft bolt)',
              'm3_nyloc': 'M3 nyloc nut', 'foot': 'Rubber foot 20 x 5'}
PROTO_KIND = {'foot': 'rubber', 'm3x12_socket': 'metal'}   # the arm plate screws are 7075 aluminium

ITEMS = OrderedDict()


def add_item(iid, mesh, link, name=None, kind=None, M=None, group=None, proto=None):
    ITEMS[iid] = dict(id=iid, mesh=mesh, link=link, name=name or NAMES.get(mesh, mesh), kind=kind or KIND.get(mesh, 'pla'),
                      M=(np.eye(4) if M is None else M), group=group, proto=proto, step=None)
    return iid


GROUP_OF = {}
for g, members in {'tower_sub': ['tower_upper', 'bearing_low', 'bearing_up', 'bearing_spacer'],
                   'shaft_sub': ['yaw_shaft'],
                   'upper_sub': ['elbow_cradle', 'servo_elbow_A', 'servo_elbow_B', 'upper_arm_spacer', 'upper_arm_plate_L'],
                   'fore_sub': ['wrist_cradle', 'servo_wrist_pitch', 'horn_wrist_out', 'horn_wrist_idler', 'forearm_spacer', 'forearm_plate_L'],
                   'wrist_sub': ['wrist_bracket', 'servo_wrist_roll'],
                   'grip_sub': ['gripper_frame'],
                   'cover_sub': ['gripper_cover', 'ov5647'],
                   'corner_sub': ['mast_corner'], 'holder_sub': ['a010_holder']}.items():
    for m in members:
        GROUP_OF[m] = g
for n in MESHES:
    if n.startswith('proto_'):
        continue
    add_item(n, n, LINK_OF[n], group=GROUP_OF.get(n))

SCREW_FOR = {('horn_coupler', 'm2_csk'): 'm2x5_flat',
             ('tower_upper', 'm3_cb'): 'm3x16_socket',          # through the 4 mm flange into the block's nuts
             ('upper_arm_plate_L', 'm3_cb'): 'm3x12_socket', ('upper_arm_plate_R', 'm3_cb'): 'm3x12_socket',
             ('forearm_plate_L', 'm3_cb'): 'm3x12_socket', ('forearm_plate_R', 'm3_cb'): 'm3x12_socket',
             ('base_block', 'm3_clear'): 'm3x16_socket'}         # mast clamp, from the back face


def proto_for(part, kind):
    if (part, kind) in SCREW_FOR:
        return SCREW_FOR[(part, kind)]
    return {'m2_csk': 'm2x6_flat', 'm2_pan': 'm2x5_pan', 'm3_cb': 'm3x8_socket', 'm3_clear': 'm3x8_socket',
            'm3_nut_slot': 'm3_nut'}[kind]


def holes(part, kind, where=lambda p, n: True):
    return [h for h in HOLES[part] if h['kind'] == kind and where(np.array(h['p']), np.array(h['n']))]


FCOUNT = defaultdict(int)


def fasteners(part, kind, where=lambda p, n: True, proto=None, link=None, group='same', origin=None):
    """One item per matching hole. Returns their ids."""
    out = []
    for h in holes(part, kind, where):
        p = np.array(h['p']); n = np.array(h['n'])
        pr = proto or proto_for(part, kind)
        if kind == 'm3_nut_slot':                # the nut, pulled by its screw onto the slot face toward the screw head
            d = np.array(h['d_open'])
            R = np.column_stack([np.cross(d, n), d, n]); o = p - n * h['t'] / 2
        elif kind in ('m2_csk', 'm3_clear'):
            R = frame_z(-n); o = p
        else:                                    # pan / socket heads sit at the counterbore floor
            R = frame_z(-n); o = p - n * h['cb']
        if origin is not None:
            o, R = origin(p, n)
        FCOUNT[pr] += 1
        iid = f'{pr}_{FCOUNT[pr]}'
        g = ITEMS[part]['group'] if group == 'same' else group
        add_item(iid, 'proto_' + pr, link or ITEMS[part]['link'], name=PROTO_NAME[pr],
                 kind=PROTO_KIND.get(pr, 'steel'), M=T_of(R, o), group=g, proto=pr)
        if kind == 'm3_nut_slot':
            ITEMS[iid]['slot'] = dict(open_len=h['open_len'], t=h['t'], part=part)
        out.append(iid)
    return out


def extra(pr, link, R, o, group=None, host=None):
    """A fastener placed here rather than from holes.json; host = the part whose pilot hole it threads into."""
    FCOUNT[pr] += 1
    iid = f'{pr}_{FCOUNT[pr]}'
    add_item(iid, 'proto_' + pr, link, name=PROTO_NAME[pr], kind=PROTO_KIND.get(pr, 'steel'), M=T_of(R, o), group=group, proto=pr)
    if host:
        ITEMS[iid]['host'] = host
    return iid


I3 = np.eye(3)
FLIP = np.diag([1.0, -1.0, -1.0])                # local z pointing down

# ---- screws, nuts and the other small bought parts, by where they go
F = {}
F['tower_nuts_rear'] = fasteners('base_block', 'm3_nut_slot', lambda p, n: n[2] < -0.5 and p[0] < 0)   # from the servo pocket
F['tower_nuts_front'] = fasteners('base_block', 'm3_nut_slot', lambda p, n: n[2] < -0.5 and p[0] > 0)  # from the front face
F['yaw_case'] = fasteners('base_block', 'm2_csk')
F['feet'] = [extra('foot', 'base', I3, (x, y, -FOOT_LIFT)) for (x, y) in FOOT_XY]
F['coupler'] = fasteners('horn_coupler', 'm2_csk')
F['nut'] = [extra('m3_shaft_nut', 'yaw', I3, (0, 0, SHAFT['nut'][0]), group='shaft_sub')]
F['tower'] = fasteners('tower_upper', 'm3_cb', group=None)
F['bolt'] = [extra('m3x30_socket', 'yaw', FLIP, (0, 0, TURNTABLE['plate'][1]))]
F['shoulder_case'] = fasteners('turntable', 'm2_csk')
F['up_spacer_nuts'] = fasteners('upper_arm_spacer', 'm3_nut_slot')
F['elbow_nuts'] = fasteners('elbow_cradle', 'm3_nut_slot')
F['elbow_case'] = fasteners('elbow_cradle', 'm2_csk')
F['upL_m3'] = fasteners('upper_arm_plate_L', 'm3_cb')
F['upL_horn'] = fasteners('upper_arm_plate_L', 'm2_pan', group=None)
F['upR_m3'] = fasteners('upper_arm_plate_R', 'm3_cb')
F['upR_horn'] = fasteners('upper_arm_plate_R', 'm2_pan')
F['fo_spacer_nuts'] = fasteners('forearm_spacer', 'm3_nut_slot')
F['wrist_nuts'] = fasteners('wrist_cradle', 'm3_nut_slot')
F['wrist_case'] = fasteners('wrist_cradle', 'm2_csk')
F['foL_m3'] = fasteners('forearm_plate_L', 'm3_cb')
F['foL_horn'] = fasteners('forearm_plate_L', 'm2_pan', group=None)
F['foR_m3'] = fasteners('forearm_plate_R', 'm3_cb')
F['foR_horn'] = fasteners('forearm_plate_R', 'm2_pan')
F['roll_case'] = fasteners('wrist_bracket', 'm2_csk')
F['bracket_horns'] = fasteners('wrist_bracket', 'm2_pan', group=None)
F['grip_nuts'] = fasteners('gripper_frame', 'm3_nut_slot')
F['roll_horn'] = fasteners('gripper_frame', 'm2_pan', group=None)
F['grip_case'] = fasteners('gripper_frame', 'm2_csk', group=None)
F['finger'] = fasteners('finger_L', 'm2_pan')
F['cover'] = fasteners('gripper_cover', 'm3_cb', group=None)
F['axle'] = [extra('m3x16_flat', 'roll', FLIP, (PIVOT_R[0], PIVOT_R[1], COVER_Z[1]))]
F['nyloc'] = [extra('m3_nyloc', 'roll', FLIP, (PIVOT_R[0], PIVOT_R[1], FLOOR_Z[0]))]
hv = -CAMBOARD['h'] / 2 + CAMBOARD['lens_from_ribbon']
F['cam_screws'] = [extra('m2x5_pan', 'roll', np.column_stack([cu, -cv, -cw]), cc + Rc @ np.array([sx * CAMBOARD['hole_dx'] / 2, hv + dv, 4.0]), group='cover_sub', host='gripper_cover')
                   for sx in (1, -1) for dv in (0.0, CAMBOARD['hole_dz'])]


def jack_to_face(face_coord, axis, L):
    """Socket head screw through a captive nut that presses on a tube: its tip stops 0.2 mm short of the tube face
    (axis = index of the coordinate along the screw), so its head stands a little proud of the part."""
    def f(p, n):
        z = -n; o = p.copy()
        o[axis] = face_coord - z[axis] * (L + 0.2)
        return o, frame_z(z)
    return f


mx, my = MAST_XY
F['mast_nuts'] = fasteners('base_block', 'm3_nut_slot', lambda p, n: n[0] > 0.5)          # dropped in from the top face
F['mast_screws'] = fasteners('base_block', 'm3_clear', origin=jack_to_face(mx - TUBE / 2, 0, SCREW_LEN['m3x16_socket']))
F['corner_nuts'] = fasteners('mast_corner', 'm3_nut_slot')
F['corner_screws_mast'] = fasteners('mast_corner', 'm3_clear', lambda p, n: n[0] < -0.5, group=None,
                                    origin=jack_to_face(mx - TUBE / 2, 0, SCREW_LEN['m3x8_socket']))
F['corner_screws_boom'] = fasteners('mast_corner', 'm3_clear', lambda p, n: n[2] > 0.5, group=None,
                                    origin=jack_to_face(BOOM_Z + TUBE / 2, 2, SCREW_LEN['m3x8_socket']))
F['holder_nuts'] = fasteners('a010_holder', 'm3_nut_slot')
F['holder_screws'] = fasteners('a010_holder', 'm3_clear', group=None, origin=jack_to_face(BOOM_Z + TUBE / 2, 2, SCREW_LEN['m3x8_socket']))

# ---------------------------------------------------------------- kinematics
JOINTS = {k: dict(o=list(map(float, v[0])), axis=list(map(float, v[1])), parent=A.PARENT[k]) for k, v in A.JOINTS.items()}
QN = ['yaw', 'upper', 'fore', 'wrist', 'roll', 'jaw']


def pose(**kw):
    q = dict(yaw=0, upper=90, fore=-90, wrist=0, roll=0, jaw=0); q.update(kw); return q


HOME = pose()
HOME_OPEN = pose(jaw=25)
ZERO = pose(fore=0)


def fk_deg(q):
    return A.fk({k: D(v) for k, v in q.items()})


# ---------------------------------------------------------------- groups (sub-assemblies built beside the arm)
def quat_of(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    if w < 1e-6:
        q = trimesh.transformations.quaternion_from_matrix(T_of(R)); return [q[1], q[2], q[3], q[0]]
    return [(R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w]


def group_world_bbox(g, q):
    T = fk_deg(q); pts = []
    for it in ITEMS.values():
        if it['group'] == g and not it['proto']:
            v = MESHES[it['mesh']].vertices
            pts.append((T[it['link']] @ it['M'] @ np.c_[v, np.ones(len(v))].T).T[:, :3])
    pts = np.vstack(pts); return pts.min(0), pts.max(0)


GROUPS = {}


def stage(g, R=I3, at=None, zmin=None, shift=(0, 0, 0), q=HOME):
    """Place group g beside the arm: rotate it by R about its own centre, then move it so its centre is at `at`
    (x, y) with its lowest point at zmin, or just shift it."""
    lo, hi = group_world_bbox(g, q); c = (lo + hi) / 2
    p = np.array(shift, float)
    if at is not None:
        corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        rc = (R @ (corners - c).T).T + c
        p = np.array([at[0] - c[0], at[1] - c[1], (zmin - rc[:, 2].min()) if zmin is not None else 0.0])
    GROUPS[g] = dict(c=c.round(3).tolist(), S=dict(p=p.round(3).tolist(), q=[round(v, 6) for v in quat_of(R)]), keys=None, step=None)
    return p


TABLE_Z = -FOOT_LIFT
stage('tower_sub', shift=(0, -175, 0))          # held in the hand: the first bearing goes in from below
stage('shaft_sub', shift=(0, 0, 70))
stage('upper_sub', R=A.rot((0, -1, 0), D(-90)), at=(70, 200), zmin=TABLE_Z)
stage('fore_sub', at=(80, 205), zmin=TABLE_Z)
stage('wrist_sub', at=(150, 160), zmin=TABLE_Z)
stage('grip_sub', shift=(110, 0, 0))
stage('cover_sub', at=(240, 150), zmin=TABLE_Z)
stage('corner_sub', at=(-70, -175), zmin=TABLE_Z)
stage('holder_sub', at=(70, -175), zmin=TABLE_Z)


def block_tip(R):
    """Pose of the base (block and everything on it) turned by R about the block's centre and set on the table."""
    v = MESHES['base_block'].vertices; lo, hi = v.min(0), v.max(0); c = (lo + hi) / 2
    corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    rz_ = (R @ (corners - c).T).T + c
    return c, dict(p=[0.0, 0.0, round(float(TABLE_Z - rz_[:, 2].min()), 3)], q=[round(x, 6) for x in quat_of(R)])


ON_FRONT = A.rot((0, 1, 0), D(90))      # stood on its front face, bottom toward the back: the servo rests on the
TIP_C, TIP_POSE = block_tip(ON_FRONT)   # front wall of its pocket (its 8 mm spare is at the back), so the holes line up
IDENT = dict(p=[0.0, 0.0, 0.0], q=[0.0, 0.0, 0.0, 1.0])


# ---------------------------------------------------------------- steps
STEPS = []


class Step:
    def __init__(self, title, text, q=HOME, q_from=None, cam=None, labels=(), overview=False, tip=None):
        self.d = dict(title=title, text=text, q=q, q_from=q_from, acts=[], mounts=[], labels=list(labels), overview=overview, tip=tip)
        self.hold = None
        self.cam = cam or {}
        self.t = 0.4
        STEPS.append(self)

    def put(self, ids, path, frame='world', dur=1.0, spin=0, stagger=0.0, gap=0.25, wait=True):
        ids = list(ids)
        for i in ids:
            assert ITEMS[i]['step'] is None, f'{i} placed twice'
            ITEMS[i]['step'] = len(STEPS) - 1
        act = dict(ids=ids, path=[list(map(float, p)) for p in path], frame=frame, t0=round(self.t, 3), dur=dur, spin=spin, stagger=stagger)
        self.d['acts'].append(act)
        if wait:
            self.t += dur + stagger * max(0, len(ids) - 1) + gap
        return self

    def screws(self, ids, back=18.0, dur=0.7, stagger=0.22, spin=3):
        return self.put(ids, [(0, 0, -back), (0, 0, 0)], frame='local', dur=dur, spin=spin, stagger=stagger)

    def nuts(self, ids, extra=6.0, approach=None, dur=0.8, stagger=0.2):
        """Slide nuts into their slots, flats first: in along the slot (local y is the way out of it) from `extra` mm
        past the point where the nut is clear of the part. approach: a local offset of a first waypoint before that."""
        s_out = max(ITEMS[i]['slot']['open_len'] for i in ids) + 5.5 / math.sqrt(3) + extra
        path = [(0, s_out, 0), (0, 0, 0)]
        if approach is not None:
            path = [tuple(np.add(path[0], approach))] + path
        return self.put(ids, path, frame='local', dur=dur * (len(path) - 1), stagger=stagger)

    def hold_at(self, pose):
        """The base (block and everything on its link) starts this step in `pose`."""
        self.hold = [dict(t=0.0, **pose)]
        return self

    def turn_base(self, pose, lift=40.0, up_s=0.5, turn_s=1.4, down_s=0.5):
        """Turn the base from where it is to `pose` the way hands do it: lift it clear of the table, turn it
        in the air, set it down. (Turning about its centre on the table would push a corner through the table.)"""
        if self.hold is None:
            self.hold = [dict(t=0.0, **IDENT)]
        last = self.hold[-1]
        z_air = max(last['p'][2], pose['p'][2]) + lift
        air = lambda P: [P['p'][0], P['p'][1], round(z_air, 3)]
        t = self.t
        self.hold.append(dict(t=round(t, 3), p=last['p'], q=last['q']))
        self.hold.append(dict(t=round(t + up_s, 3), p=air(last), q=last['q']))
        self.hold.append(dict(t=round(t + up_s + turn_s, 3), p=air(pose), q=pose['q']))
        self.hold.append(dict(t=round(t + up_s + turn_s + down_s, 3), **pose))
        self.t += up_s + turn_s + down_s + 0.3
        return self

    def mount(self, g, via, dur=2.0):
        """via: list of (shift, keep_stage_rotation) waypoints between the staged place and the final one."""
        G = GROUPS[g]; assert G['step'] is None
        G['step'] = len(STEPS) - 1
        keys = [G['S']] + [dict(p=list(map(float, s)), q=(G['S']['q'] if rot else [0, 0, 0, 1])) for s, rot in via] + [dict(p=[0, 0, 0], q=[0, 0, 0, 1])]
        G['keys'] = keys; G['t0'] = round(self.t, 3); G['dur'] = dur
        self.t += dur + 0.3
        return self


def SP(g):
    """Where group g is staged (shift from its home)."""
    return GROUPS[g]['S']['p']


def up(dz=60):
    return [(0, 0, dz), (0, 0, 0)]


def along(v):
    return [tuple(v), (0, 0, 0)]


S = Step
# 0 ------------------------------------------------------------------------------------------------
S('What you are building',
  ['Print every part in out/stl first, the fit coupon before the rest: an M3 nut should slide into both slots of its piece E by hand and stop over the hole. Print settings and each part\'s orientation are in NOTES.md and out/parts_info.json.',
   'The block is the big print: about 1.8 kg of PLA at 100 % infill, so start it on a full 2 kg spool or plan a spool change. It takes about 1.5 to 2 days on a 0.4 mm nozzle.',
   'Set each servo\'s ID before it goes in (one servo on the bus at a time) and write it on the case: 11 yaw, 21 and 22 shoulder, 31 and 32 elbow, 41 wrist pitch, 51 wrist roll, 61 gripper.',
   'Tools: a 2.5 mm hex key (M3 socket heads), a 2 mm hex key (the M3 countersunk finger axle), small screwdrivers or hex keys for the M2 screws, tweezers or small pliers for the nuts, zip ties and a square. No soldering iron: there are no heat-set inserts.'],
  q=HOME_OPEN, overview=True, cam=dict(az=-48, el=22, dist=900, target=(0, -10, 210)))

# 1 ------------------------------------------------------------------------------------------------
s = S('Rear tower nuts into the block',
      ['Every M3 nut in this build sits in a slot printed into the part. Push it in flat side first, with tweezers or small pliers, until it sits over the screw hole: it stops there by itself, and the screw from the other side pulls it home.',
       'The first 2 go in the block. Their slots are in the two side walls at the back of the servo pocket, about 8 mm below the top. Lower each nut into the pocket and push it sideways into its slot.',
       'Do these before the servo goes in: its plug and lead take up the space you push them through.'],
      cam=dict(az=-150, el=50, dist=430), labels=[('base_block', (40, 0, 46), 'Front'), ('base_block', (-100, -60, 46), 'Mast socket')])
s.put(['base_block'], up(80), dur=0.9)
s.nuts(F['tower_nuts_rear'], extra=0.8, approach=(0, 0, -45))

# 2
s = S('Yaw servo into the pocket',
      ['Servo 11 drops in horn up.',
       'Its long end goes to the back, where the pocket has 8 mm spare for the plug. Run the lead out through one of the two side channels.'],
      cam=dict(az=-55, el=40, dist=330), labels=[('servo_yaw', (-26, 0, 32), 'Plug end to the back'), ('servo_yaw', (0, 0, 36), 'Horn up')])
s.put(['servo_yaw'], up(70), dur=1.0)

# 3
s = S('Screw the yaw servo in from below',
      ['Stand the block on its front face (the long side away from the mast socket), with the bottom toward you. Keep a hand over the servo as you tip it.',
       'Standing this way, the servo rests against the front wall of its pocket, which is where its screw holes line up with the 4 holes in the floor. The spare 8 mm is now at the top.',
       'Drive 4 M2x6 countersunk screws up through the floor into the case. Each goes in through a 4 mm bore in the bottom face, and its head seats about 7 mm up inside it.'],
      cam=dict(az=165, el=14, dist=260))
s.turn_base(TIP_POSE).screws(F['yaw_case'], back=22)

# 4
s = S('Rubber feet',
      ['While it is standing on its front: stick the 4 rubber feet into the round recesses in the bottom, then set the block back down on them.',
       'The feet are what keeps the arm still on the table, so use real rubber or silicone feet and clean the bottom first.'],
      cam=dict(az=155, el=16, dist=560))
s.hold_at(TIP_POSE).put(F['feet'], [(0, 0, -40), (0, 0, 0)], frame='local', dur=0.7, stagger=0.2).turn_base(IDENT)

# 5
s = S('Horn coupler',
      ['Dogs up. Turn it until its 4 holes line up with 4 of the horn\'s 8, then 4 M2x5 countersunk screws into the horn.'],
      cam=dict(az=-55, el=48, dist=200, target=(0, 0, 38)))
s.put(['horn_coupler'], up(50), dur=0.8).screws(F['coupler'])

# 6
s = S('Nut and shaft',
      ['Push an M3 nut into the hex pocket in the bottom of the shaft. A dab of glue or a strip of tape stops it dropping out.',
       'Set the shaft on the coupler so its two notches drop over the two dogs.'],
      cam=dict(az=-50, el=20, dist=260, target=(0, 0, 70)), labels=[('yaw_shaft', (0, 0, 70), 'Flats at the top')])
s.put(['yaw_shaft'], up(40), dur=0.8).put(F['nut'], [(0, 0, -45), (0, 0, 0)], dur=0.8)
s.mount('shaft_sub', [], dur=1.2)

# 7
s = S('Bearings into the tower',
      ['On the bench: press one 608 bearing into the tower from the flange side, up to the lip.',
       'Turn it over, drop the 4 mm spacer onto that bearing\'s inner ring, then press the second bearing in from the top.'],
      cam=dict(az=-50, el=25, dist=300), labels=[('tower_upper', (-33, 0, 50), 'Zip-tie slot to the back')])
s.put(['tower_upper'], up(40), dur=0.8).put(['bearing_low'], [(0, 0, -45), (0, 0, 0)], dur=0.9)
s.put(['bearing_spacer'], up(45), dur=0.8).put(['bearing_up'], up(45), dur=0.9)

# 8
s = S('Tower over the shaft',
      ['With the block on its feet, push the 2 front tower nuts into the slots in its front face. The slots are 26 mm long: push each nut the last bit with a 2.5 mm hex key or a spare M3 screw until it sits over the hole. They go in only now, because with the block on its front face they would slide back out.',
       'Lower the tower over the shaft until the flange sits flat on the block. The shaft goes through both bearings and the spacer.',
       '4 M3x16 socket heads through the flange into the nuts. Turn the shaft by hand: it should spin freely.'],
      cam=dict(az=-50, el=30, dist=380, target=(-8, -60, 50)), labels=[('base_block', (40, 0, 37.6), 'Front slots')])
s.nuts(F['tower_nuts_front'])
s.mount('tower_sub', [((0, -175, 48), True), ((0, 0, 48), True)], dur=2.2).screws(F['tower'])

# 9
s = S('Turntable and bolt',
      ['Washer onto the shaft, then the turntable onto the flats, long end to the back.',
       'M3x30 socket head down through the turntable into the nut. Snug it, then stop: it clamps the bearings\' inner rings and the turntable must still turn freely.'],
      cam=dict(az=-50, el=35, dist=330, target=(-8, 0, 75)), labels=[('turntable', (14, 0, 73), 'Front')])
s.put(['top_washer'], up(40), dur=0.7).put(['turntable'], up(55), dur=0.9).screws(F['bolt'], back=45, dur=1.0, spin=6)

# 10
s = S('Shoulder servos',
      ['Take the small back horn off servos 21 and 22 if they have one: their backs face each other and nothing fixes there.',
       'Horns outward, long ends to the back. Lower each one in a little toward the middle, then slide it outward so its horn goes through the wall hole. 21 is on the left, 22 on the right.',
       '4 M2x6 countersunk per side, through the wall into the case. Fit them now: the arm plates cover some of them later.'],
      cam=dict(az=-35, el=28, dist=360, target=(-8, 0, 86)),
      labels=[('servo_shoulder_A', (0, 30, 86.5), '21'), ('servo_shoulder_B', (0, -30, 86.5), '22')])
for sid, sg in (('servo_shoulder_A', 1), ('servo_shoulder_B', -1)):
    s.put([sid], [(0, -3.5 * sg, 60), (0, -3.5 * sg, 0), (0, 0, 0)], dur=1.3)
s.screws(F['shoulder_case'], stagger=0.16)

# 11
s = S('Upper arm: nuts',
      ['On the bench, the upper arm lying flat: 4 M3 nuts into the spacer and 4 into the back block of the elbow cradle. Their slots open on the faces toward the shoulder; push each nut in until it sits over the hole in the side face.',
       'Put a strip of tape over the slot mouths. Once the arm stands on the shoulder they face down, and the right-hand nuts have no screws in them until the right plate goes on.'],
      cam=dict(az=-60, el=40, dist=380))
s.put(['elbow_cradle'], up(40), dur=0.7).put(['upper_arm_spacer'], up(40), dur=0.7)
s.nuts(F['elbow_nuts'] + F['up_spacer_nuts'], stagger=0.15)

# 12
s = S('Elbow servos into the cradle',
      ['Servos 31 (left) and 32 (right), back horns off, horns outward, long ends toward the spacer.',
       'Same as the shoulder: in toward the middle, then out so each horn goes through its wall. 4 M2x6 countersunk per side.'],
      cam=dict(az=-50, el=42, dist=330),
      labels=[('servo_elbow_A', (110, 30, 0), '31'), ('servo_elbow_B', (110, -30, 0), '32')])
for sid, sg in (('servo_elbow_A', 1), ('servo_elbow_B', -1)):
    s.put([sid], [(0, -3.5 * sg, 55), (0, -3.5 * sg, 0), (0, 0, 0)], frame='link', dur=1.2)
s.screws(F['elbow_case'], stagger=0.16)

# 13
s = S('Left upper-arm plate',
      ['Plate on from the left side: its small end goes over the elbow cradle\'s back block, the round hub end over nothing yet.',
       '4 aluminium M3x12 socket heads into the nuts in the cradle and spacer. Snug them by hand on a short key: aluminium threads strip if you lean on them.'],
      cam=dict(az=60, el=35, dist=360))
s.put(['upper_arm_plate_L'], [(0, 45, 0), (0, 0, 0)], frame='link', dur=0.9).screws(F['upL_m3'])

# 14
s = S('Upper arm onto the shoulder',
      ['Stand the upper arm up beside the shoulder, plate on the left, elbow at the top.',
       'Slide the plate\'s hub onto the left shoulder horn (servo 21), line up 4 of its holes with the horn\'s, and drive 4 M2x5 pan heads into the horn.'],
      cam=dict(az=55, el=18, dist=480, target=(0, 20, 140)))
s.mount('upper_sub', [((0, 150, 150), True), ((0, 140, 0), False)], dur=2.6).screws(F['upL_horn'])

# 15
s = S('Right upper-arm plate',
      ['Right plate on from the right side, over the right shoulder horn, the spacer and the cradle.',
       '4 M2x5 pan heads into the horn (servo 22) and 4 aluminium M3x12 socket heads into the nuts. The tape can come off now.'],
      cam=dict(az=-55, el=18, dist=480, target=(0, -20, 140)))
s.put(['upper_arm_plate_R'], [(0, -45, 0), (0, 0, 0)], dur=0.9).screws(F['upR_horn']).screws(F['upR_m3'])

# 16
s = S('Forearm: nuts',
      ['On the bench: 4 M3 nuts into the forearm spacer and 4 into the back block of the wrist cradle, from the faces toward the elbow, each until it sits over its hole.'],
      cam=dict(az=-60, el=40, dist=360))
s.put(['wrist_cradle'], up(40), dur=0.7).put(['forearm_spacer'], up(40), dur=0.7)
s.nuts(F['wrist_nuts'] + F['fo_spacer_nuts'], stagger=0.15)

# 17
s = S('Wrist pitch servo',
      ['This one goes in bare. Take both horns off servo 41 (keep their screws): the slot has a wall on each side.',
       'Drop the case in, output side to the left, long end toward the spacer. 4 M2x6 countersunk through each wall.',
       'Then press the horns back on through the wall holes and refit their screws.'],
      cam=dict(az=-40, el=35, dist=300), labels=[('servo_wrist_pitch', (100, 18, 0), 'Output horn left')])
s.put(['servo_wrist_pitch'], [(0, 0, 55), (0, 0, 0)], frame='link', dur=1.0).screws(F['wrist_case'], stagger=0.16)
s.put(['horn_wrist_out'], [(0, 30, 0), (0, 0, 0)], frame='link', dur=0.7).put(['horn_wrist_idler'], [(0, -30, 0), (0, 0, 0)], frame='link', dur=0.7)

# 18
s = S('Left forearm plate',
      ['Same as the upper arm: left plate on, 4 aluminium M3x12 socket heads into the nuts in the wrist cradle and spacer.'],
      cam=dict(az=60, el=35, dist=340))
s.put(['forearm_plate_L'], [(0, 45, 0), (0, 0, 0)], frame='link', dur=0.9).screws(F['foL_m3'])

# 19
s = S('Forearm onto the elbow',
      ['Forearm pointing forward, plate on the left. Slide the hub onto the left elbow horn (servo 31).',
       '4 M2x5 pan heads into the horn.'],
      cam=dict(az=60, el=22, dist=480, target=(50, 20, 196)))
s.mount('fore_sub', [((0, 140, 0), True)], dur=2.0).screws(F['foL_horn'])

# 20
s = S('Right forearm plate',
      ['Right plate on: 4 M2x5 pan heads into the right elbow horn (servo 32), 4 aluminium M3x12 socket heads into the nuts.'],
      cam=dict(az=-60, el=22, dist=480, target=(50, -20, 196)))
s.put(['forearm_plate_R'], [(0, -45, 0), (0, 0, 0)], dur=0.9).screws(F['foR_horn']).screws(F['foR_m3'])

# 21
s = S('Roll servo into the wrist bracket',
      ['On the bench: servo 51 slides in from the front between the two rails, horn forward, long end down.',
       '4 M2x6 countersunk from the back of the cross plate. Do it now: once the bracket is on the arm you cannot reach them.'],
      cam=dict(az=105, el=30, dist=300), labels=[('servo_wrist_roll', (46, 0, 0), 'Horn forward')])
s.put(['wrist_bracket'], up(40), dur=0.7).put(['servo_wrist_roll'], [(45, 0, 0), (0, 0, 0)], frame='link', dur=1.0)
s.screws(F['roll_case'])

# 22
s = S('Bracket onto the wrist servo',
      ['Slide the bracket on from the front so its two side plates go over servo 41\'s two horns.',
       '4 M2x5 pan heads into each horn.'],
      cam=dict(az=-50, el=25, dist=330, target=(115, 0, 196)))
s.mount('wrist_sub', [((75, 0, 0), False)], dur=2.0).screws(F['bracket_horns'], stagger=0.15)

# 23
s = S('Gripper frame onto the roll horn',
      ['2 M3 nuts into the frame\'s two posts first, each from the front face of its post. Push both all the way home, over the holes. Do it now: once the fingers are on, the slot in the left-hand post (as you look out along the arm from behind) is closed off by the gear of finger_R, and that nut can neither go in nor come out.',
       'Then the frame onto the roll horn: back plate on the horn, floor below the tool axis, side wall on the right (left and right in these gripper steps are as you look out along the arm from behind it). 4 M2x5 pan heads, driven from the front, through the back plate into the horn.'],
      cam=dict(az=-40, el=28, dist=300, target=(180, 0, 190)))
s.put(['gripper_frame'], up(40), dur=0.7).nuts(F['grip_nuts'])
s.mount('grip_sub', [], dur=1.3).screws(F['roll_horn'])

# 24
s = S('Gripper servo',
      ['Servo 61 goes up under the floor, horn first through the floor hole, case against the side wall, long end toward the back plate. The lead leaves through the window in the side wall.',
       '4 M2x6 countersunk from the top of the floor down into the case. The fingers cover these, so they go in now.'],
      cam=dict(az=-45, el=-20, dist=300, target=(190, -10, 180)))
s.put(['servo_gripper'], [(0, 0, -55), (0, 0, 0)], frame='link', dur=1.0).screws(F['grip_case'])

# 25
s = S('Fingers',
      ['Looking out along the arm from behind: the bushing goes on the left-hand hole in the floor, and finger_R over it.',
       'finger_L goes on servo 61\'s horn, on the right, with the gears meshed and the fingertips touching on the centre line. (The file names count left and right facing the gripper, so they read the other way round from here.) Turn the horn by hand until 4 of its holes line up, then 4 M2x5 pan heads.',
       'Open them by hand: the pads should come square to each other at about 30 mm apart.'],
      q=HOME, cam=dict(az=-30, el=55, dist=260, target=(225, 0, 190)))
s.put(['finger_bushing'], up(35), dur=0.6).put(['finger_R'], up(40), dur=0.8).put(['finger_L'], up(40), dur=0.8)
s.screws(F['finger'])

# 26
s = S('Camera onto the cover',
      ['On the bench, with the cover flat: OV5647 board on the tilted plate at the front, ribbon edge down through the notch.',
       '4 M2x5 pan heads (or self-tappers) into the pilot holes. Doing this off the arm keeps the fingers out of the screwdriver\'s way.'],
      cam=dict(az=-30, el=30, dist=260))
s.put(['gripper_cover'], up(40), dur=0.7)
s.put(['ov5647'], [tuple(cv * 45 + cw * 3), tuple(cw * 3), (0, 0, 0)], frame='link', dur=1.1).screws(F['cam_screws'], back=14)

# 27
s = S('Cover and finger axle',
      ['Cover, camera and all, down over the fingers. 2 M3x8 socket heads into the post nuts (pushed home before the fingers went on).',
       'M3x16 countersunk down through the cover, the bushing and the floor, nyloc nut underneath. Tighten until the right finger has no play but still turns freely.',
       'Then plug the camera\'s ribbon into the Vision AI V2, set it in the tray on top of the cover with the XIAO on its back, and put two zip ties through the slots.'],
      cam=dict(az=-35, el=40, dist=320, target=(205, 0, 200)))
s.mount('cover_sub', [((SP('cover_sub')[0], SP('cover_sub')[1], 60), False), ((0, 0, 60), False)], dur=2.4)
s.screws(F['cover']).screws(F['axle'], back=30, dur=0.9)
s.put(F['nyloc'], [(0, 0, 30), (0, 0, 0)], frame='local', dur=0.7, spin=-3)
s.put(['xiao'], up(50), dur=0.7, wait=False).put(['vai_board'], up(50), dur=0.8)

# 28
s = S('Mast',
      ['Drop the 2 clamp nuts into the two slots in the block\'s top face, just behind the mast socket. Each falls to the bottom of its slot, over a hole in the back face.',
       'Push the 436 mm tube to the bottom of the socket in the block.',
       '2 M3x16 socket heads through the holes in the back face and through the nuts until they press on the tube, just tight enough to hold it. Their heads stay a little proud of the back face.'],
      cam=dict(az=-150, el=18, dist=900, target=(-100, -60, 200)))
s.nuts(F['mast_nuts']).put(['tube_mast'], up(140), dur=1.2).screws(F['mast_screws'], back=25)

# 29
s = S('Mast corner and boom',
      ['On the bench: 4 M3 nuts into the mast corner, all from its right-hand side face (the -y side, on your right as you look forward along the arm), each until it sits over its hole. Then push the corner down onto the top of the mast, the boom tunnel pointing forward.',
       'Slide the 250 mm boom into the tunnel from the front, all the way in. 2 M3x8 socket heads through the back of the corner for the mast and 2 on top for the boom. They press on the tubes, so only just tight enough to hold.'],
      cam=dict(az=-120, el=20, dist=700, target=(-40, -60, 430)))
s.put(['mast_corner'], up(40), dur=0.7).nuts(F['corner_nuts'], stagger=0.15)
s.mount('corner_sub', [((SP('corner_sub')[0], SP('corner_sub')[1], 70), False), ((0, 0, 70), False)], dur=2.6).put(['tube_boom'], [(160, 0, 0), (0, 0, 0)], dur=1.2)
s.screws(F['corner_screws_mast'] + F['corner_screws_boom'], back=25, stagger=0.2)

# 30
s = S('A010 on the boom',
      ['2 M3 nuts into the holder from its right-hand side face. Slide it onto the free end of the boom, arm toward the robot, and set the middle of the A010 pocket 120 mm in front of the yaw axis. 2 M3x8 socket heads on top, just tight enough to hold it.',
       'Slide the A010 into the pocket from the open end, lens down, USB-C at the open end. Zip-tie it in. The small plate with 4 holes beside the pocket is a spare mount; leave it empty.'],
      cam=dict(az=-60, el=12, dist=600, target=(100, -30, 440)))
s.put(['a010_holder'], up(40), dur=0.7).nuts(F['holder_nuts'])
s.mount('holder_sub', [((SP('holder_sub')[0], SP('holder_sub')[1], 0), False), ((90, SP('holder_sub')[1], 0), False),
                        ((90, 0, 0), False)], dur=3.0)
s.screws(F['holder_screws'], back=25, stagger=0.2)
s.put(['a010'], [(0, 60, 0), (0, 0, 0)], dur=1.0)

# 31
S('Wiring',
  ['12 V adapter, 5 A fuse, e-stop, 7.2 V buck converter (8 A peak), 2200 uF capacitor, then a servo hub on the block.',
   'Feed the yaw servo from the hub, and the rest of the bus through a 20 AWG pair to a hub on the turntable and a 22 AWG pair to a hub at the elbow. Don\'t push all the current through the servos\' own daisy chain.',
   'Leave a slack loop through the tower\'s zip-tie slot so the arm can turn 115 degrees each way. The camera takes 5 V from the gripper lead (polyfuse and small buck), the A010 goes to the PC by USB-C. Details in NOTES.md.'],
  q=HOME_OPEN, cam=dict(az=-50, el=22, dist=820, target=(0, -10, 200)))

# 32
S('Check directions',
  ['Torque off, run  python pairing.py PORT watch  and move each joint by hand.',
   'Each one should read + going the + way: yaw counter-clockwise from above, shoulder and elbow up, wrist tipping up, roll clockwise seen from behind, gripper opening. Flip a wrong sign in arm_config.json.'],
  q=pose(upper=60, fore=-60, wrist=20, jaw=20), q_from=HOME, cam=dict(az=-60, el=18, dist=700, target=(40, 0, 200)))

# 33
S('Zero each joint',
  ['Hold the joint in its zero pose with the torque off and run  python pairing.py PORT zero --joint NAME , where NAME is yaw, shoulder, elbow, wrist_pitch, wrist_roll or gripper.',
   'yaw: arm plates square to the block\'s front. shoulder: upper arm straight up (a square standing on the block). elbow: forearm in line with the upper arm, and wrist_pitch: gripper in line with the forearm (a straight edge along the plates). wrist_roll: camera facing back toward the mast, cover square across the forearm plates. gripper: fingertips touching.',
   'For the two pairs, run  check --joint shoulder  and  check --joint elbow  at the zero pose and again moved by hand: 0 or 1 count both times. For the others, run  watch : each reads its zero angle (shoulder 90, the rest 0).'],
  q=ZERO, q_from=HOME, cam=dict(az=-60, el=12, dist=760, target=(0, 0, 230)))

# 34
S('Home, then watch it work',
  ['python pairing.py PORT home  reads every servo, turns torque on and ramps to the home pose.',
   'Press "Watch it work" to see the simulated pick: the arm takes a 30 mm cube, carries it 160 mm across and sets it down.'],
  q=HOME_OPEN, q_from=ZERO, cam=dict(az=-48, el=22, dist=820, target=(30, 0, 200)))

# ---------------------------------------------------------------- checks and camera targets
unplaced = [i for i, it in ITEMS.items() if it['step'] is None]
assert not unplaced, unplaced
for g, G in GROUPS.items():
    assert G['step'] is not None, g


def pose_T(pose, c):
    R = trimesh.transformations.quaternion_matrix([pose['q'][3]] + list(pose['q'][:3]))[:3, :3]
    W = np.eye(4); W[:3, :3] = R; W[:3, 3] = np.array(c) + np.array(pose['p']) - R @ np.array(c)
    return W


def item_world_final(it, q, staged=True, hold=None):
    T = fk_deg(q)[it['link']] @ it['M']
    g = it['group']
    if hold is not None and it['link'] == 'base' and not g:
        T = pose_T(hold, TIP_C) @ T
    if staged and g:
        G = GROUPS[g]
        R = trimesh.transformations.quaternion_matrix([G['S']['q'][3]] + G['S']['q'][:3])[:3, :3]
        c = np.array(G['c']); p = np.array(G['S']['p'])
        W = np.eye(4); W[:3, :3] = R; W[:3, 3] = c + p - R @ c
        T = W @ T
    return T


out_steps = []
listed = set()          # items already in an earlier step's parts list
for k, st in enumerate(STEPS):
    d = st.d
    new = [i for a in d['acts'] for i in a['ids']]
    for g, G in GROUPS.items():
        if G['step'] == k:
            new += [i for i, it in ITEMS.items() if it['group'] == g]
    new = list(dict.fromkeys(new))
    fresh_list = [i for i in new if i not in listed]
    listed.update(fresh_list)
    staged_now = lambda it: (not d['overview']) and bool(it['group']) and GROUPS[it['group']]['step'] > k
    hold_end = st.hold[-1] if st.hold else None
    pts = []
    for i in (new or ([i for i in ITEMS] if d['overview'] else [i for i, it in ITEMS.items() if it['step'] <= k])):
        it = ITEMS[i]
        v = MESHES[it['mesh']].vertices
        T = item_world_final(it, d['q'], staged=staged_now(it), hold=hold_end)
        pts.append((T @ np.c_[v, np.ones(len(v))].T).T[:, :3])
    pts = np.vstack(pts); lo, hi = pts.min(0), pts.max(0)
    cam = dict(az=-50, el=30, dist=None, target=None); cam.update(st.cam)
    if cam['target'] is None:
        cam['target'] = ((lo + hi) / 2).round(1).tolist()
    if cam['dist'] is None:
        cam['dist'] = float(max(220, 2.4 * np.linalg.norm(hi - lo)))
    cam['target'] = [float(v) for v in cam['target']]
    labels = []
    for (iid, pt, txt) in d['labels']:
        T = item_world_final(ITEMS[iid], d['q'], staged=staged_now(ITEMS[iid]), hold=hold_end)
        labels.append(dict(p=(T @ np.r_[pt, 1])[:3].round(1).tolist(), text=txt))
    used = OrderedDict()
    for i in fresh_list:
        nm = ITEMS[i]['name']; used[nm] = used.get(nm, 0) + 1
    end = max([a['t0'] + a['dur'] + a['stagger'] * max(0, len(a['ids']) - 1) for a in d['acts']] +
              [h['t'] for h in (st.hold or [])] +
              [G['t0'] + G['dur'] for G in GROUPS.values() if G['step'] == k] + [0.0])
    qd = [d['q'][n] for n in QN]
    out_steps.append(dict(title=d['title'], text=d['text'], q=qd, q_from=[d['q_from'][n] for n in QN] if d['q_from'] else None,
                          q_t0=0.3, q_dur=2.2, acts=d['acts'], labels=labels, cam=cam, overview=d['overview'],
                          hold=(dict(c=[float(x) for x in TIP_C], keys=st.hold) if st.hold else None),
                          parts=[dict(name=n, n=c) for n, c in used.items()],
                          dur=round(max(end, 2.6 if d['q_from'] else 0.0) + 0.3, 3)))

# ---------------------------------------------------------------- write
blob = bytearray(); mesh_index = {}
for name in sorted({it['mesh'] for it in ITEMS.values()}):
    m = MESHES[name]
    v = np.asarray(m.vertices, np.float32); f = np.asarray(m.faces, np.uint32)
    assert len(v) < 65536, name
    while len(blob) % 4:
        blob += b'\0'
    vo = len(blob); blob += v.tobytes()
    fo = len(blob); blob += f.astype(np.uint16).tobytes()
    mesh_index[name] = dict(v=vo, nv=len(v), f=fo, nf=len(f))
open(os.path.join(HERE, 'parts.bin'), 'wb').write(bytes(blob))
json.dump(dict(note='parts.bin as base64: float32 xyz (mm) then uint16 triangle indices per mesh, offsets in guide.json meshes',
               b64=base64.b64encode(bytes(blob)).decode('ascii')), open(os.path.join(HERE, 'parts.json'), 'w'))


def m34(M):
    return [round(float(x), 4) for x in M[:3, :].reshape(-1)]


guide = dict(
    note='Generated by make_assets.py from the CAD. mm, z up, x forward, y left. M = row-major 3x4 transform in the link frame.',
    links=A.LINKS, joints=JOINTS, qnames=QN, table_z=TABLE_Z, meshes=mesh_index,
    items=[dict(id=it['id'], mesh=it['mesh'], link=it['link'], name=it['name'], kind=it['kind'], M=m34(it['M']),
                group=it['group'], step=it['step'], proto=it['proto'], **({'host': it['host']} if it.get('host') else {}))
           for it in ITEMS.values()],
    groups=GROUPS, steps=out_steps,
    grasp=dict(src='grasp_anim.json', cube_mm=30.0))
json.dump(guide, open(os.path.join(HERE, 'guide.json'), 'w'), separators=(',', ':'))
tot = defaultdict(int)
for it in ITEMS.values():
    if it['proto']:
        tot[PROTO_NAME[it['proto']]] += 1
print('items', len(ITEMS), 'steps', len(STEPS), 'parts.bin', len(blob) // 1024, 'KB', 'guide.json',
      os.path.getsize(os.path.join(HERE, 'guide.json')) // 1024, 'KB')
for k, v in sorted(tot.items()):
    print(f'  {v:3d} x {k}')
