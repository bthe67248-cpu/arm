"""Builds the data for the 3D build guide (index.html):
  parts.bin   every mesh (float32 xyz in mm, then uint16 triangle indices), in its link's frame
  parts.json  the same bytes as base64, which is what index.html loads (the page host serves .json but not .bin)
  guide.json  kinematics, items (parts, servos, bought parts, every screw and nut), and the steps

Every screw sits in a hole and every M3 nut in a captive-nut slot the CAD actually cuts (holes.json, from holes.py),
and each slot's nut and screw share its axis. Final positions come
from the same link frames and joint chain as cad/assembly.py, so the finished guide is the CAD assembly.
v3: the shoulder is the 2:1 spur reduction (cheek, pinion, Oldham hub and disc, plate with a gear sector); there is no spring.
The pinion is a 'pinion' link in the CAD (driven by the shoulder angle: -SH_RATIO * (q_upper - SH_Q2_TIMING)); guide.json carries that rule in joints.pinion.drive.
Run:  python holes.py && python make_assets.py && python verify_guide.py   (or ../regen_all.sh, which does the whole chain)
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
import timing_rest as TR
from lib import box, cyl, transform

D = math.radians
HOLES = json.load(open(os.path.join(HERE, 'holes.json')))
CACHE = A.load_meshes()
MESHES = OrderedDict()          # name -> trimesh (link frame, mm)

# ---------------------------------------------------------------- meshes
for n, (link, m, kind) in CACHE.items():
    if not n.startswith('servo_') and not n.startswith('bearing_sh_'):     # the cache's shoulder bearings are 14 mm collision stand-ins (two 608 in one): the guide draws each 608 itself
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
    'm2x6_flat': union(cone_z(1.9, 1.0, 0, 1.2), cyl_z(1.0, 1.19, 6.0, 12)),      # the one M2 screw: countersunk, 6 mm
    'm3x12_socket': union(cyl_z(2.75, -3.0, 0, 16), cyl_z(1.5, -0.01, 12.0, 12)),   # 7075 aluminium (moving arm, gripper cover)
    'm3x12_steel': union(cyl_z(2.75, -3.0, 0, 16), cyl_z(1.5, -0.01, 12.0, 12)),    # the same screw in steel (base, mast, shoulder cheeks)
    'm3x30_socket': union(cyl_z(2.75, -3.0, 0, 16), cyl_z(1.5, -0.01, 30.0, 12)),
    'm3_nut': hex_z(5.5, 0, 2.4),             # DIN 934: 5.5 across flats, 2.4 thick; in the printed slots
    'm3_shaft_nut': hex_z(5.5, 0, 2.4),       # the same nut, in the yaw shaft's hex pocket (its own BOM row)
}
SCREW_LEN = {'m3x12_socket': 12.0, 'm3x12_steel': 12.0}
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

# foam tape pads under the base: the TAPE_PADS rectangles, 1 mm thick, on the plate's bottom face (z -TAPE_T .. 0)
for _n, (_x0, _x1, _y0, _y1) in enumerate(TAPE_PADS):
    MESHES[f'tape_pad_{_n}'] = box_m((_x0, _y0, -TAPE_T), (_x1, _y1, 0.0))


# the timing rest (cad/timing_rest.py): two clips in the yaw frame, an assembly aid that comes off again; not an arm part, not in parts_info.json
MESHES['timing_rest_L'] = tm(TR.clip(+1), 0.05)
MESHES['timing_rest_R'] = tm(TR.clip(-1), 0.05)


def ring_y(x, z, y0, y1, ro=11.0, ri=4.0, sec=48):
    """A 608 bearing as a closed ring around the y axis through (x, z), from y0 to y1 (link frame, mm)."""
    r = trimesh.creation.annulus(r_min=ri, r_max=ro, height=y1 - y0, sections=sec)
    r.apply_transform(trimesh.transformations.rotation_matrix(-math.pi / 2, (1, 0, 0)))      # z axis -> y axis
    r.apply_translation((x, (y0 + y1) / 2, z))
    return r


# the shoulder's 608s, each 7 mm wide: two in each cheek's pinion pocket (|y| 49.05 .. 63.05, as the CAD's bearing stand-ins) and one in each plate hub (|y| 39.8 .. 46.8)
for _sg, _sd in ((1, 'L'), (-1, 'R')):
    _a = SH_Y['cheek_in'] + 0.05
    MESHES[f'bearing_pin_in_{_sd}'] = ring_y(SH_PINION_X, H_SHOULDER, *sorted((_sg * _a, _sg * (_a + 7.0))))
    MESHES[f'bearing_pin_out_{_sd}'] = ring_y(SH_PINION_X, H_SHOULDER, *sorted((_sg * (_a + 7.0), _sg * (_a + 14.0))))
    MESHES[f'bearing_arm_{_sd}'] = ring_y(0.0, 0.0, *sorted((_sg * (SH_Y['pl_floor'] + 0.2), _sg * (SH_Y['pl_floor'] + 7.2))))


# ---------------------------------------------------------------- items
LINK_OF = {n: CACHE[n][0] for n in CACHE}
LINK_OF.update({n: v[1] for n, v in SERVO_MESH.items()})
LINK_OF.update(timing_rest_L='yaw', timing_rest_R='yaw')
LINK_OF.update(horn_wrist_out='fore', horn_wrist_idler='fore', vai_board='roll', xiao='roll', ov5647='roll', a010='base')
LINK_OF.update({f'tape_pad_{_n}': 'base' for _n in range(len(TAPE_PADS))})
for _sd in 'LR':
    LINK_OF.update({f'bearing_pin_in_{_sd}': 'yaw', f'bearing_pin_out_{_sd}': 'yaw', f'bearing_arm_{_sd}': 'upper'})
KIND = {}
for n in MESHES:
    k = CACHE[n][2] if n in CACHE else None
    KIND[n] = {'part': 'pla', 'servo': 'servo', 'bought': 'metal'}.get(k, 'metal')
KIND.update({n: 'servo' for n in SERVO_MESH}); KIND.update(horn_wrist_out='horn', horn_wrist_idler='horn',
            vai_board='pcb', xiao='pcb2', ov5647='pcb', a010='dark')
KIND.update({f'tape_pad_{_n}': 'tape' for _n in range(len(TAPE_PADS))})
KIND.update(timing_rest_L='aid', timing_rest_R='aid')
for _sd in 'LR':
    KIND.update({f'bearing_pin_in_{_sd}': 'metal', f'bearing_pin_out_{_sd}': 'metal', f'bearing_arm_{_sd}': 'metal'})
NAMES = {
    'base_block': 'Base', 'tower_upper': 'Bearing tower', 'horn_coupler': 'Yaw hub', 'yaw_cross': 'Yaw cross disc', 'yaw_shaft': 'Yaw shaft',
    'bearing_spacer': 'Bearing spacer', 'top_washer': 'Top washer', 'turntable': 'Turntable',
    'upper_arm_plate_L': 'Upper-arm plate, left', 'upper_arm_plate_R': 'Upper-arm plate, right', 'upper_arm_spacer': 'Upper-arm spacer',
    'elbow_cradle': 'Elbow cradle', 'forearm_plate_L': 'Forearm plate, left', 'forearm_plate_R': 'Forearm plate, right',
    'forearm_spacer': 'Forearm spacer', 'wrist_cradle': 'Wrist cradle', 'wrist_bracket': 'Wrist bracket',
    'gripper_frame': 'Gripper frame', 'gripper_cover': 'Gripper cover',
    'finger_L': 'Finger, left (on the servo)', 'finger_R': 'Finger, right', 'mast_corner': 'Mast corner', 'a010_holder': 'A010 holder',
    'servo_yaw': 'Servo 11, yaw', 'servo_shoulder_A': 'Servo 21, shoulder left', 'servo_shoulder_B': 'Servo 22, shoulder right',
    'servo_elbow_A': 'Servo 31, elbow left', 'servo_elbow_B': 'Servo 32, elbow right', 'servo_wrist_pitch': 'Servo 41, wrist pitch',
    'servo_wrist_roll': 'Servo 51, wrist roll', 'servo_gripper': 'Servo 61, gripper',
    'horn_wrist_out': 'Servo 41 horn', 'horn_wrist_idler': 'Servo 41 back horn',
    'tube_mast': '20 x 20 tube, 436 mm (mast)', 'tube_boom': '20 x 20 tube, 250 mm (boom)', 'bearing_low': '608 bearing', 'bearing_up': '608 bearing',
    'vai_board': 'Grove Vision AI V2', 'xiao': 'XIAO ESP32', 'ov5647': 'OV5647-62 camera', 'a010': 'MaixSense A010',
}
NAMES.update({f'tape_pad_{_n}': 'Foam tape pad' for _n in range(len(TAPE_PADS))})
NAMES.update(timing_rest_L='Timing rest (left)', timing_rest_R='Timing rest (right)')
NAMES.update({'shoulder_cheek_L': 'Shoulder cheek, left', 'shoulder_cheek_R': 'Shoulder cheek, right', 'pinion_L': 'Pinion, left', 'pinion_R': 'Pinion, right',
              'shoulder_coupler_L': 'Oldham hub, left', 'shoulder_coupler_R': 'Oldham hub, right',
              'shoulder_oldham_L': 'Oldham disc, left', 'shoulder_oldham_R': 'Oldham disc, right'})
for _sd in 'LR':
    NAMES.update({f'bearing_pin_in_{_sd}': '608 bearing', f'bearing_pin_out_{_sd}': '608 bearing', f'bearing_arm_{_sd}': '608 bearing'})
PROTO_NAME = {'m2x6_flat': 'M2x6 countersunk', 'm3x12_socket': 'M3x12 socket head, aluminium',
              'm3x12_steel': 'M3x12 socket head, steel', 'm3x30_socket': 'M3x30 socket head',
              'm3_nut': 'M3 hex nut', 'm3_shaft_nut': 'M3 nut (shaft bolt)'}
PROTO_KIND = {'m3x12_socket': 'metal'}   # the moving-arm screws are 7075 aluminium (light grey); the steel ones are darker

ITEMS = OrderedDict()


def add_item(iid, mesh, link, name=None, kind=None, M=None, group=None, proto=None):
    ITEMS[iid] = dict(id=iid, mesh=mesh, link=link, name=name or NAMES.get(mesh, mesh), kind=kind or KIND.get(mesh, 'pla'),
                      M=(np.eye(4) if M is None else M), group=group, proto=proto, step=None, gone=None)
    return iid


GROUP_OF = {}
for g, members in {'tower_sub': ['tower_upper', 'bearing_low', 'bearing_up', 'bearing_spacer'],
                   'shaft_sub': ['yaw_shaft'],
                   'upper_sub': ['elbow_cradle', 'servo_elbow_A', 'servo_elbow_B', 'upper_arm_spacer', 'upper_arm_plate_L', 'upper_arm_plate_R',
                                 'bearing_arm_L', 'bearing_arm_R'],
                   'cheekL_sub': ['shoulder_cheek_L', 'bearing_pin_in_L', 'bearing_pin_out_L', 'pinion_L'],
                   'cheekR_sub': ['shoulder_cheek_R', 'bearing_pin_in_R', 'bearing_pin_out_R', 'pinion_R'],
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

SCREW_FOR = {('tower_upper', 'm3_cb'): 'm3x12_steel',            # through the 4 mm flange into the block's nuts
             ('shoulder_cheek_L', 'm3_cb'): 'm3x12_steel',        # the two foot screws of each cheek: steel, into the nuts in the turntable's rear beam
             ('shoulder_cheek_R', 'm3_cb'): 'm3x12_steel'}


def proto_for(part, kind):
    if (part, kind) in SCREW_FOR:
        return SCREW_FOR[(part, kind)]
    # arm plates and the gripper cover (m3_cb) are 7075 aluminium; everything that clamps a tube (m3_clear) is steel
    return {'m2_csk': 'm2x6_flat', 'm3_cb': 'm3x12_socket', 'm3_clear': 'm3x12_steel', 'm3_nut_slot': 'm3_nut'}[kind]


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
# the nut of a pinion's M3x30 sits on the ceiling of the hex pocket cut below the Oldham channel floor (|y| chan_floor-0.5 .. chan_floor + nut_t); its face toward the screw head is the ceiling
OLD_NUT_Y = SH_OLD['chan_floor'] + SH_SCREW['nut_t']
F = {}
F['tower_nuts_rear'] = fasteners('base_block', 'm3_nut_slot', lambda p, n: n[2] < -0.5 and p[0] < 0)   # from the servo pocket
F['tower_nuts_front'] = fasteners('base_block', 'm3_nut_slot', lambda p, n: n[2] < -0.5 and p[0] > 0)  # from the front face
F['yaw_case'] = fasteners('base_block', 'm2_csk')
F['tape'] = [f'tape_pad_{_n}' for _n in range(len(TAPE_PADS))]
F['coupler'] = fasteners('horn_coupler', 'm2_csk')
F['nut'] = [extra('m3_shaft_nut', 'yaw', I3, (0, 0, SHAFT['nut'][0]), group='shaft_sub')]
F['tower'] = fasteners('tower_upper', 'm3_cb', group=None)
F['bolt'] = [extra('m3x30_socket', 'yaw', FLIP, (0, 0, TURNTABLE['plate'][1]))]
F['shoulder_case'] = fasteners('turntable', 'm2_csk')
# the cheek nuts: 4 slots in the turntable's rear beam (2 per cheek), their screws are the cheeks' foot screws
F['cheek_nuts'] = fasteners('turntable', 'm3_nut_slot')
for _sd in 'LR':
    F['hub_' + _sd] = fasteners('shoulder_coupler_' + _sd, 'm2_csk', group=None)           # 2 M2x6 per Oldham hub, into the servo horn
    F['cheek_screws_' + _sd] = fasteners('shoulder_cheek_' + _sd, 'm3_cb', group=None)       # 2 M3x12 steel per cheek, vertical, into the beam nuts
    # the M3x30 core of each pinion (head on the journal end, tip |y| 33.1) and its nut in the pinion's hex pocket (CAD: cad/shoulder.py pinion_screw_cuts), 'pinion' frame, y absolute
    _sg = 1 if _sd == 'L' else -1
    _Rz = np.column_stack([(1.0, 0.0, 0.0), (0.0, 0.0, _sg), (0.0, -_sg, 0.0)])           # local z along the screw, from its head toward the servo; nut corners along world z (flats across x)
    F['core_nut_' + _sd] = [extra('m3_nut', 'pinion', _Rz, (0.0, _sg * (OLD_NUT_Y), 0.0), group='cheek%s_sub' % _sd, host='pinion_' + _sd)]
    F['core_screw_' + _sd] = [extra('m3x30_socket', 'pinion', frame_z((0.0, -_sg, 0.0)), (0.0, _sg * (SH_Y['pocket_end'] - 0.1), 0.0), group='cheek%s_sub' % _sd, host='pinion_' + _sd)]
F['up_spacer_nuts'] = fasteners('upper_arm_spacer', 'm3_nut_slot')
F['elbow_nuts'] = fasteners('elbow_cradle', 'm3_nut_slot')
F['elbow_case'] = fasteners('elbow_cradle', 'm2_csk')
F['upL_m3'] = fasteners('upper_arm_plate_L', 'm3_cb')
F['upR_m3'] = fasteners('upper_arm_plate_R', 'm3_cb')
F['fo_spacer_nuts'] = fasteners('forearm_spacer', 'm3_nut_slot')
F['wrist_nuts'] = fasteners('wrist_cradle', 'm3_nut_slot')
F['wrist_case'] = fasteners('wrist_cradle', 'm2_csk')
F['foL_m3'] = fasteners('forearm_plate_L', 'm3_cb')
F['foL_horn'] = fasteners('forearm_plate_L', 'm2_csk', group=None)
F['foR_m3'] = fasteners('forearm_plate_R', 'm3_cb')
F['foR_horn'] = fasteners('forearm_plate_R', 'm2_csk')
F['roll_case'] = fasteners('wrist_bracket', 'm2_csk', lambda p, n: abs(n[0]) > 0.5)       # 4 into the roll servo (3 mm deep holes, from the back)
F['bracket_horns'] = fasteners('wrist_bracket', 'm2_csk', lambda p, n: abs(n[1]) > 0.5, group=None)   # 4 into each wrist-pitch horn
F['grip_nuts'] = fasteners('gripper_frame', 'm3_nut_slot')
F['roll_horn'] = fasteners('gripper_frame', 'm2_csk', lambda p, n: n[0] > 0.5, group=None)
F['grip_case'] = fasteners('gripper_frame', 'm2_csk', lambda p, n: n[2] > 0.5, group=None)
F['finger'] = fasteners('finger_L', 'm2_csk')
F['cover'] = fasteners('gripper_cover', 'm3_cb', group=None)
hv = -CAMBOARD['h'] / 2 + CAMBOARD['lens_from_ribbon']
# OV5647 board: M2x6 countersunk with the head on the board; the cone seats where it fills the board's 2.2 mm hole
# (head top CAM_SCREW head_above over the board face), the tip cuts its own thread in the printed boss
_head_above = 1.2 * (1.9 - CAM_SCREW['board_hole_d'] / 2) / 0.9
F['cam_screws'] = [extra('m2x6_flat', 'roll', np.column_stack([cu, -cv, -cw]), cc + Rc @ np.array([sx * CAMBOARD['hole_dx'] / 2, hv + dv, 4.0 + _head_above]), group='cover_sub', host='gripper_cover')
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
F['mast_screws'] = fasteners('base_block', 'm3_clear', origin=jack_to_face(mx - TUBE / 2, 0, SCREW_LEN['m3x12_steel']))
F['corner_nuts'] = fasteners('mast_corner', 'm3_nut_slot')
F['corner_screws_mast'] = fasteners('mast_corner', 'm3_clear', lambda p, n: n[0] < -0.5, group=None,
                                    origin=jack_to_face(mx - TUBE / 2, 0, SCREW_LEN['m3x12_steel']))
F['corner_screws_boom'] = fasteners('mast_corner', 'm3_clear', lambda p, n: n[2] > 0.5, group=None,
                                    origin=jack_to_face(BOOM_Z + TUBE / 2, 2, SCREW_LEN['m3x12_steel']))
F['holder_nuts'] = fasteners('a010_holder', 'm3_nut_slot')
F['holder_screws'] = fasteners('a010_holder', 'm3_clear', group=None, origin=jack_to_face(BOOM_Z + TUBE / 2, 2, SCREW_LEN['m3x12_steel']))

# ---------------------------------------------------------------- kinematics
JOINTS = {k: dict(o=list(map(float, v[0])), axis=list(map(float, v[1])), parent=A.PARENT[k]) for k, v in A.JOINTS.items()}
JOINTS['pinion']['drive'] = dict(src='upper', k=-SH_RATIO, q0=SH_Q2_TIMING)     # the pinion angle follows the shoulder: -SH_RATIO * (q_upper - SH_Q2_TIMING), as cad/assembly.fk
QN = ['yaw', 'upper', 'fore', 'wrist', 'roll', 'jaw']


def pose(**kw):
    q = dict(yaw=0, upper=90, fore=-90, wrist=0, roll=0, jaw=0); q.update(kw); return q


HOME = pose()
QT = pose(upper=SH_Q2_TIMING)                    # the shoulder at its timing pose (the pinions at their zero): every step from the turntable to the gear check is built in it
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
stage('upper_sub', R=A.rot((0, -1, 0), D(-SH_Q2_TIMING)), at=(70, 200), zmin=TABLE_Z, q=QT)      # lying flat on the bench, pointing forward (the arm at the timing pose is tilted up by SH_Q2_TIMING)
stage('cheekL_sub', at=(-45, 175), zmin=TABLE_Z, q=QT)                # standing on its edge as it will be on the turntable: the pinion axis is level, so the bearings, pinion and screw go in along y
stage('cheekR_sub', at=(-45, -175), zmin=TABLE_Z, q=QT)
stage('fore_sub', at=(80, 205), zmin=TABLE_Z)
stage('wrist_sub', at=(150, 160), zmin=TABLE_Z)
stage('grip_sub', shift=(110, 0, 0))
stage('cover_sub', at=(240, 150), zmin=TABLE_Z)
stage('corner_sub', at=(-130, -190), zmin=TABLE_Z)
stage('holder_sub', at=(70, -200), zmin=TABLE_Z)


_v = MESHES['base_block'].vertices
TIP_C = (_v.min(0) + _v.max(0)) / 2                 # the base is lifted and set down about this point
LIFT_H = 70.0                                       # the base rests on two stacks of books this high for the screws from below
LIFT_POSE = dict(p=[0.0, 0.0, LIFT_H], q=[0.0, 0.0, 0.0, 1.0])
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

    def remove(self, ids, path, dur=1.2, stagger=0.0, wait=True):
        """Take assembly aids off again: each item slides along `path` (world offsets, from its place) and is gone from the next step on."""
        k = len(STEPS) - 1
        for j, i in enumerate(ids):
            assert ITEMS[i]['step'] is not None and ITEMS[i]['step'] < k and ITEMS[i]['gone'] is None, i
            ITEMS[i]['gone'] = dict(step=k, t0=round(self.t + stagger * j, 3), dur=dur, path=[list(map(float, p)) for p in path])
        if wait:
            self.t += dur + stagger * max(0, len(ids) - 1) + 0.3
        return self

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

    def move_base(self, pose, dur=1.0):
        """Lift (or lower) the whole base straight to `pose`, e.g. onto two stacks of books and back."""
        if self.hold is None:
            self.hold = [dict(t=0.0, **IDENT)]
        last = self.hold[-1]
        t = self.t
        self.hold.append(dict(t=round(t, 3), p=last['p'], q=last['q']))
        self.hold.append(dict(t=round(t + dur, 3), **pose))
        self.t += dur + 0.3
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


_info = json.load(open(os.path.join(HERE, '..', 'out', 'parts_info.json')))
PRINT_G = int(round(sum(v['est_mass_g_50pct'] * v.get('qty', 1) for v in _info.values()), -1))   # whole print incl. the fit coupon, 50 % infill
TAPE_STEP = 43                                   # index of the "Tape the base to the desk" step (asserted below)
N_PRINTED = sum(v.get('qty', 1) for v in _info.values())            # parts to print, the fit coupon included

S = Step
# 0 ------------------------------------------------------------------------------------------------
S('What you are building',
  ['Print every part in out/stl first, the fit coupon before the rest: an M3 nut should slide into both slots of its piece E by hand and stop over the hole, a 608 bearing should press into its ring C with your thumb, and the Oldham tongue (piece I) should slide along its groove with no play you can feel across it. Print settings and each part\'s orientation are in NOTES.md and out/parts_info.json. Two things to know: the yaw shaft stands on its wide end, so the ceiling of its flange is a 20 mm bridge about 3 mm above the bed (no supports: print that one slowly with the fan on full, bridging settings); and print the two timing rests (timing_rest.stl, 3 g each, no supports): they are a build aid that comes off again, not part of the arm. Test your servos on the printed test stand before you start (the next step).',
   'The whole arm is about %d g of PLA at 50 %% infill (the two timing rests are 7 g more and are not counted), so one 1 kg spool is enough. The base is 510 g of that, printed flat with no supports at 100 %% infill. It is a thin plate with a core for the yaw servo and a column for the mast, and it is stuck to the desk with foam tape in step %d (or screwed or clamped down).' % (PRINT_G, TAPE_STEP),
   'There is no spring: the shoulder is a printed 2:1 gear reduction. Each of the two shoulder servos turns its own 16-tooth pinion, and the pinion turns a 32-tooth gear sector that is part of an upper-arm plate. Buy the foam tape before you start (BOM.md has the list). Set each servo\'s ID before it goes in (one servo on the bus at a time) and write it on the case: 11 yaw, 21 and 22 shoulder, 31 and 32 elbow, 41 wrist pitch, 51 wrist roll, 61 gripper.',
   'Tools: a 2.5 mm hex key (M3 socket heads), small screwdrivers or hex keys for the M2 screws, tweezers or small pliers for the nuts, zip ties and a square. No soldering iron: there are no heat-set inserts.'],
  q=HOME_OPEN, overview=True, cam=dict(az=-48, el=22, dist=900, target=(0, -10, 210)))

# 1 ------------------------------------------------------------------------------------------------
S('Test your servos first',
  ['Before you print the rest or build anything, test all 8 servos (11, 21, 22, 31, 32, 41, 51, 61) on the one-servo test stand. It takes three small prints (stand_base, stand_lever, stand_gauge, 35 g in all), 8 to 12 of the spare M2x6 screws and a kitchen scale. The whole procedure is in practice/SERVO_TEST_STAND.md: read that page first and follow it step by step.',
   'For every servo, in this order: (1) the gauge: lay stand_gauge on the servo\'s horn; it must drop on with a little play and sit flat. If it jams, stop: the horn axis is not where the drawings say, and every link length depends on it. (2) python bench.py PORT ID dims, with a caliper: every size inside its tolerance, so the printed parts will fit (it tells you which parts are affected if one is off). (3) zero, speed, stall, hold, backlash and report. The report says in plain words whether the servo is good enough for each joint.',
   'Pairs (shoulder 21 and 22, elbow 31 and 32) work best with servos that behave alike, so compare the two numbers. If the report says NOT ENOUGH for a joint, or the stall torque is far under the maker\'s 1.18 N m, stop and think again before you print 890 g of arm. When all 8 pass, write each servo\'s ID on its case and start with step 2.'],
  q=HOME_OPEN, overview=True, cam=dict(az=-48, el=22, dist=900, target=(0, -10, 210)))

# 2
s = S('Tower nuts into the base',
      ['Every M3 nut in this build sits in a slot printed into the part. Push it in flat side first, with tweezers or small pliers, until it sits over the screw hole: it stops there by itself, and the screw from the other side pulls it home.',
       'The base is one flat print: a thin plate, a core around the yaw servo pocket, and the mast column at the back right. The bearing tower needs 4 nuts in the core, 6 mm under its top face. Rear pair: lower each nut into the servo pocket and push it sideways into its slot in the pocket wall. Front pair: push each nut in at the front face of the core, along its 26 mm slot, with a 2.5 mm hex key or a spare M3 screw for the last bit.',
       'Do these before the servo goes in: its plug and lead take up the space you push the rear nuts through.'],
      cam=dict(az=-150, el=50, dist=430), labels=[('base_block', (40, 0, 46), 'Front'), ('base_block', (-100, -60, 46), 'Mast socket')])
s.put(['base_block'], up(80), dur=0.9)
s.nuts(F['tower_nuts_rear'], extra=0.8, approach=(0, 0, -45))
s.nuts(F['tower_nuts_front'])

# 2
s = S('Yaw servo into the pocket',
      ['Servo 11 drops in horn up.',
       'Its long end goes to the back, where the pocket has 8 mm spare for the plug. Run the lead out through one of the two side channels.'],
      cam=dict(az=-55, el=40, dist=330), labels=[('servo_yaw', (-26, 0, 32), 'Plug end to the back'), ('servo_yaw', (0, 0, 36), 'Horn up')])
s.put(['servo_yaw'], up(70), dur=1.0)

# 3
s = S('Screw the yaw servo in from below',
      ['Rest the base on two stacks of books or two boxes about 70 mm high, one under the rear bar and one under the nose plate, so the underside is open. Keep a hand on the servo as you lift the base, and push the servo to the front of its pocket: that is where its screw holes line up with the 4 holes in the floor, and the spare 8 mm is at the back.',
       'Drive 4 M2x6 countersunk screws up through the floor into the case. Each goes in through a 4 mm bore in the bottom face, and its head seats about 7 mm up inside it. Leave the servo\'s own back horn on: it sits in the round recess in the floor.'],
      cam=dict(az=165, el=-30, dist=330, target=(-10, 0, 60)))
s.move_base(LIFT_POSE).screws(F['yaw_case'], back=22)

# 4
s = S('Foam tape pads on the base',
      ['While the base is still on its stands, stick the 6 foam tape pads to the underside. Cut them from 1 mm double-sided foam tape (BOM.md has the spec). Sizes, with x forward and y left of the yaw axis: 2 rear pads 40 x 39 mm at the rear corners (x -122 to -82, y 58 to 97 and -97 to -58); 1 pad 46 x 68 mm under the core (x -38 to 8, y -34 to 34); 2 nose pads 38 x 36 mm (x 8 to 46, y 8 to 44 and -44 to -8); 1 pad 43 x 20 mm under the mast column (x -121 to -78, y -58 to -38). Together 98 cm2.',
       'Peel the liner from one face of each pad and press it on. Leave the other liner on: the base only sticks to the desk in step %d, once the arm is finished. The core pad covers the 4 servo screw bores, which is why the servo screws came first.' % TAPE_STEP,
       'No tape? Skip this step. Screw the base down through its 6 holes (wood screws, M4 or No. 6) or clamp the rear bar and the nose rim. Do not leave it free-standing for fast moves: NOTES.md has the numbers.'],
      cam=dict(az=165, el=-35, dist=520))
s.hold_at(LIFT_POSE).put(F['tape'], [(0, 0, -40), (0, 0, 0)], frame='world', dur=0.7, stagger=0.15).move_base(IDENT)

# 5
s = S('Yaw hub on the horn',
      ['The yaw drive is a three-piece Oldham coupling: this hub on the servo horn, a loose cross disc in the middle, and the yaw shaft on top. The hub is the round piece with two low U-shaped pockets, one on each side of the centre (each is a pair of short walls, closed at the outer end).',
       'Flat face on the horn, the pockets up. Turn the hub until its 4 screw holes line up with 4 of the horn\'s 8 holes, then drive 4 M2x6 countersunk screws into the horn.'],
      cam=dict(az=-55, el=48, dist=200, target=(0, 0, 38)))
s.put(['horn_coupler'], up(50), dur=0.8).screws(F['coupler'])

_ZC = float(MESHES['yaw_cross'].bounds[1][2]) + 1.0

# 6
s = S('Cross disc into the hub',
      ['The cross disc is a round disc with four short arms, like a plus sign, and it is loose: no screw, no glue. Drop it into the hub so that two opposite arms lie in the hub\'s two U pockets and the other two arms point sideways, across them. It is the same all four ways round, so you cannot put it in wrong.',
       'It should sit flat on the hub and slide a little when you push it with a fingertip, without climbing out of the pockets.'],
      cam=dict(az=-55, el=48, dist=170, target=(0, 0, 36)), labels=[('yaw_cross', (11, 0, _ZC), 'Arm in a pocket'), ('yaw_cross', (0, 11, _ZC), 'Arm across')])
s.put(['yaw_cross'], up(45), dur=0.9)

# 7
s = S('Nut and shaft',
      ['Push an M3 nut into the hex pocket in the bottom of the shaft. A dab of glue or a strip of tape stops it dropping out.',
       'The shaft has two U pockets on its underside too, like the hub\'s, on opposite sides of the centre. Turn the shaft so its pockets lie across the disc\'s two free arms, a quarter turn from the hub\'s pockets, and lower it: the free arms go into its pockets and the shaft sits down flat on the hub.',
       'If the shaft stops about 3 mm above the hub, its pockets are over the hub\'s walls: it is a quarter turn out. Lift it, turn it 90 degrees and it drops down. Never push it.'],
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
      ['Lower the tower over the shaft until the flange sits flat on the top of the core. The shaft goes through both bearings and the spacer.',
       '4 M3x12 steel socket heads through the flange into the 4 nuts you put in the core earlier ("Tower nuts into the base"). Turn the shaft by hand: it should spin freely.'],
      cam=dict(az=-50, el=30, dist=380, target=(-8, -60, 50)), labels=[('base_block', (40, 0, 37.6), 'Front nuts')])
s.mount('tower_sub', [((0, -175, 48), True), ((0, 0, 48), True)], dur=2.2).screws(F['tower'])

# 9
s = S('Turntable and bolt',
      ['Washer onto the shaft, then the turntable onto the flats, long end to the back. The long bar across the back is the rear beam: the shoulder cheeks screw to it later.',
       'M3x30 socket head down through the turntable into the nut. Snug it, then stop: it clamps the bearings\' inner rings and the turntable must still turn freely.'],
      cam=dict(az=-50, el=35, dist=330, target=(-8, 0, 75)), labels=[('turntable', (14, 0, 73), 'Front'), ('turntable', (-64, 0, 78), 'Rear beam')], q=QT)
s.put(['top_washer'], up(40), dur=0.7).put(['turntable'], up(55), dur=0.9).screws(F['bolt'], back=45, dur=1.0, spin=6)

# 10
s = S('Cheek nuts into the rear beam',
      ['Four M3 nuts, two for each shoulder cheek. Each goes into a slot cut in the rear beam, from the outer end of the beam: push it in flat side first, with tweezers, until it sits over the screw hole (it stops there by itself). The left pair go in from the left end, the right pair from the right end.',
       'Do it now, while the beam is clear. The slots stay open at the beam\'s ends, so a nut can still be fished out later if one is wrong.'],
      cam=dict(az=-120, el=30, dist=330, target=(-60, 0, 78)), q=QT)
s.nuts(F['cheek_nuts'], stagger=0.2)

# 11
s = S('Shoulder servos',
      ['Take the small back horn off servos 21 and 22 if they have one: their backs face each other and nothing fixes there.',
       'Horns outward, the horn at the back end of each case and the case running forward from it. Lower each one straight down between the walls, then slide it outward until its horn goes through the wall hole. 21 is on the left, 22 on the right.',
       '4 M2x6 countersunk per side, through the wall into the case. Fit them now: the arm plates cover some of them later.'],
      cam=dict(az=-35, el=28, dist=360, target=(-30, 0, 86)),
      labels=[('servo_shoulder_A', (-36, 30, 86.5), '21'), ('servo_shoulder_B', (-36, -30, 86.5), '22')], q=QT)
for sid, sg in (('servo_shoulder_A', 1), ('servo_shoulder_B', -1)):
    s.put([sid], [(0, -3.5 * sg, 60), (0, -3.5 * sg, 0), (0, 0, 0)], dur=2.0)
s.screws(F['shoulder_case'], stagger=0.16)

# 12
s = S('Oldham hubs on the horns',
      ['Each shoulder servo drives its pinion through a three-piece Oldham coupling: a hub on the horn, a loose disc in the middle, and the pinion. The hub is the small round piece with two raised blocks (the tongue) on one face and a round hole in the middle that goes over the horn\'s screw head.',
       'Hub flat face on the horn, the tongue pointing outward. Turn it until the line through its two raised blocks runs level, front to back: its two screw holes are then straight above and below the horn centre. Drive 2 M2x6 countersunk screws through the hub into the horn, from the outside.',
       'The horn only sits on the servo\'s spline in steps of 14.4 degrees, and it has 8 holes, so the hub can be put within about 1 degree of level if you pick the right tooth: pull the horn off and press it back one tooth at a time until a pair of its holes is straight above and below the centre. Do not worry about the last degree: the coupling and the gear timing step take it up.'],
      cam=dict(az=-30, el=20, dist=240, target=(-36, 0, 86.5)), q=QT)
for sd in 'LR':
    s.put(['shoulder_coupler_' + sd], [(0, (1 if sd == 'L' else -1) * 30, 0), (0, 0, 0)], dur=0.9, wait=(sd == 'R'))
s.screws(F['hub_L'] + F['hub_R'], back=14, stagger=0.2)

# 13
s = S('Oldham discs onto the hubs',
      ['The disc is loose: it is not screwed to anything. Its face toward the horn has a thin wider rim (the flange) and a groove across the whole face; the groove slides over the hub\'s tongue. The disc\'s own two raised blocks (on the other face) point outward and run up and down, a quarter turn from the hub\'s.',
       'Drop each disc on with the groove toward the horn, the groove running front to back like the tongue. It should sit flat on the hub, the flange just clear of the horn, and slide a little along the tongue when you push it with a finger. It stays there by itself until the pinion covers it.'],
      cam=dict(az=-30, el=20, dist=240, target=(-36, 0, 86.5)), q=QT)
for sd in 'LR':
    s.put(['shoulder_oldham_' + sd], [(0, (1 if sd == 'L' else -1) * 25, 0), (0, 0, 0)], dur=0.9, wait=(sd == 'R'))

# 14
s = S('Upper arm: nuts',
      ['On the bench, the upper arm lying flat: 4 M3 nuts into the spacer and 4 into the back block of the elbow cradle. Their slots open on the faces toward the shoulder; push each nut in until it sits over the hole in the side face.',
       'Put a strip of tape over the slot mouths. Once the arm stands on the shoulder they face down.'],
      cam=dict(az=-60, el=40, dist=380), q=QT)
s.put(['elbow_cradle'], up(40), dur=0.7).put(['upper_arm_spacer'], up(40), dur=0.7)
s.nuts(F['elbow_nuts'] + F['up_spacer_nuts'], stagger=0.15)

# 15
s = S('Elbow servos into the cradle',
      ['Servos 31 (left) and 32 (right), back horns off, horns outward, long ends toward the spacer.',
       'Lower each one into the cradle and slide it outward so its horn goes through its wall. 4 M2x6 countersunk per side.'],
      cam=dict(az=-50, el=42, dist=330),
      labels=[('servo_elbow_A', (110, 30, 0), '31'), ('servo_elbow_B', (110, -30, 0), '32')], q=QT)
for sid, sg in (('servo_elbow_A', 1), ('servo_elbow_B', -1)):
    s.put([sid], [(0, -3.5 * sg, 55), (0, -3.5 * sg, 0), (0, 0, 0)], frame='link', dur=2.0)
s.screws(F['elbow_case'], stagger=0.16)

# 16
s = S('Shoulder bearings into the plates',
      ['On the bench: press one 608 bearing into the round pocket in the hub of each upper-arm plate. The pocket is on the face with the gear teeth (the outer face, away from the cradle). Thumb pressure is enough; if it is tight, warm the plate with your hands. It goes in until it sits on the floor of the pocket.'],
      cam=dict(az=-50, el=30, dist=260), q=QT)
s.put(['upper_arm_plate_L'], [(0, 45, 0), (0, 0, 0)], frame='link', dur=0.7, wait=False)
s.put(['upper_arm_plate_R'], [(0, -45, 0), (0, 0, 0)], frame='link', dur=0.7)
s.put(['bearing_arm_L'], [(0, 25, 0), (0, 0, 0)], frame='link', dur=0.8, wait=False).put(['bearing_arm_R'], [(0, -25, 0), (0, 0, 0)], frame='link', dur=0.8)

# 17
s = S('Upper-arm plates',
      ['Both plates go on the upper arm now, on the bench. Plate on from the side, its small end over the elbow cradle\'s back block and the spacer, the hub with the gear teeth at the shoulder end. The gear sector faces outward (away from the cradle).',
       '4 aluminium M3x12 socket heads per plate into the nuts in the cradle and the spacer. Snug them by hand on a short key: aluminium threads strip if you lean on them.'],
      cam=dict(az=60, el=35, dist=380), q=QT)
s.screws(F['upL_m3'] + F['upR_m3'], stagger=0.2)

# 17b
s = S('Timing rest on the turntable',
      ['The upper arm has to stand tilted up 42.5 degrees, the timing pose, while the cheeks go on, and until then it rests on nothing. These two small printed clips (the two timing rests, printed at the start) hold it there on their own, so you do not need a third hand. They are only a build aid: they come off again when you raise the arm, and they are not part of the arm.',
       'Each clip is a C that slips over the front edge of the turntable, with the lip under the plate and the arm over it, and a leaning post that ends in a V-shaped notch. Slide one on from the front on each side of the yaw shaft, about a finger\'s width (10 to 15 mm) from the centre line, the C open toward the back and the notch at the top. Push each back until its leg touches the plate\'s front edge. They only fit that way round. Put them the same distance from the centre line on both sides, so the arm sits square.',
       'Do not glue or tape them: they must come off again.'],
      cam=dict(az=-35, el=28, dist=260, target=(10, 0, 85)), labels=[('timing_rest_L', (30.0, 12.5, 100.0), 'V-notch'), ('timing_rest_L', (21.0, 12.5, 69.0), 'C over the front edge')], q=QT)
s.put(['timing_rest_L'], [(55, 0, 0), (0, 0, 0)], dur=1.0, wait=False).put(['timing_rest_R'], [(55, 0, 0), (0, 0, 0)], dur=1.0)

# 18
s = S('Upper arm onto the turntable',
      ['Hold the upper arm at the shoulder with the plates outside the two cradle walls, plate hubs at the shoulder axis, the gear sectors pointing backward and down. Lower it straight down until the plates sit just outside the servo horns and the lower rear corner of the spacer (the block between the plates, in front of the plate hubs) drops into the V-notch of each timing rest.',
       'The two notches take the arm\'s weight: once the corner is in them the arm stays tilted up about 42 degrees by itself, which is the timing pose (the line through the groove on each gear sector and the shoulder axis runs level, straight back). Let go slowly and check that it does not move. If it tips, lift it out and set it down again, and check that both clips are pushed back to the plate\'s front edge.'],
      cam=dict(az=55, el=18, dist=480, target=(0, 20, 140)), labels=[('upper_arm_plate_L', (-15.4, 47, 16.6), 'Timing groove'), ('upper_arm_spacer', (50.0, 0, -9.0), 'Spacer corner in the notches')], q=QT)
s.mount('upper_sub', [((0, 0, 140), True), ((0, 0, 70), False)], dur=2.6)

CAMS_CORE = dict(L=dict(az=70, el=35, dist=260, target=(-45, 175, 10)), R=dict(az=-70, el=35, dist=260, target=(-45, -175, 10)))

# 19
s = S('Pinions into the cheeks',
      ['On the bench, for each side, with the cheek standing on its edge and its short pin pointing toward the middle of the arm: press two 608 bearings into the big round pocket in the cheek (the pocket opens on the same face as the pin), the first one to the closed end of the pocket and the second one against it.',
       'Then slide the pinion\'s round journal through both bearings, the toothed part toward the cheek, until the pinion\'s boss touches the inner bearing. The pinion should turn freely in the cheek.',
       'The short groove on the pinion\'s toothed face is the timing mark. Turn the pinion until the groove points straight forward (toward the pin, level).'],
      cam=dict(az=-50, el=20, dist=360), q=QT)
for sd in 'LR':
    s.put(['shoulder_cheek_' + sd], up(40), dur=0.7, wait=False)
s.t += 0.9
for sd in 'LR':
    sg = 1 if sd == 'L' else -1
    s.put(['bearing_pin_out_' + sd], [(0, -sg * 35, 0), (0, 0, 0)], dur=0.8, wait=False)
s.t += 1.0
for sd in 'LR':
    sg = 1 if sd == 'L' else -1
    s.put(['bearing_pin_in_' + sd], [(0, -sg * 30, 0), (0, 0, 0)], dur=0.8, wait=False)
s.t += 1.0
for sd in 'LR':
    sg = 1 if sd == 'L' else -1
    s.put(['pinion_' + sd], [(0, -sg * 50, 0), (0, 0, 0)], dur=1.1, wait=False)
s.t += 1.3

# 20
for sd, word in (('L', 'left'), ('R', 'right')):
    sg = 1 if sd == 'L' else -1
    s = S('Pinion screw and nut, ' + word + ' cheek',
          ['The pinion has a steel M3x30 screw along its axis. It stiffens the journal, which is the thin part. First the nut: put an M3 nut into the pinion from its toothed face. Across the floor of the round slot runs a narrow channel, and in the middle of the channel is a round hole wider than the nut: drop the nut through that hole into the hex pocket behind it. It only goes down flat, with its flats against the pocket walls: turn it with tweezers or the tip of a small screwdriver until it drops in and sits on the pocket ceiling.',
           'Then the screw, from the outside of the cheek: through the hole in the cheek\'s end wall, along the journal, into the nut. Use the 2.5 mm hex key through the hole. Snug, not tight (about 0.15 N m): it only clamps the printed layers of the journal.' + (' Do the other cheek the same way in the next step.' if sd == 'L' else '')],
          cam=CAMS_CORE[sd], q=QT)
    s.put(F['core_nut_' + sd], [(0, -sg * 45, 0), (0, 0, 0)], dur=0.9)
    s.screws(F['core_screw_' + sd], back=18, dur=0.9)

# 21
s = S('Cheeks onto the turntable: gear timing',
      ['One cheek at a time, with the arm held at its timing pose. Check the marks first: the groove on the pinion and the groove on the gear sector must point at each other along one level line through both axes.',
       'The arm stays on the timing rests meanwhile. Slide the cheek in from the side, along the beam: the foot slides on top of the beam and the tongue under the cheek drops in the beam\'s groove; the pin on the cheek goes into the bearing in the plate hub; the two raised blocks of the Oldham disc go into the channel across the floor of the pinion\'s round slot; and the pinion teeth drop into the gear sector\'s teeth at the marked gap. If the teeth stop on each other, or a pin does not find its bearing, lift the arm by a hair at the elbow end and let it settle back into the notches until they drop in: the clips leave about a millimetre of slack, and the teeth are a single mesh.',
       'Do the other side the same way. Both cheeks in, the arm now sits square, held by its two pins.'],
      cam=dict(az=-65, el=18, dist=420, target=(-25, 0, 90)), labels=[('shoulder_cheek_L', (-36.4, 60, 100), 'Cheek')], q=QT)
for sd in 'LR':
    sg = 1 if sd == 'L' else -1
    s.mount('cheek%s_sub' % sd, [((0, sg * 80, 40), False), ((0, sg * 28, 0), False)], dur=2.4)

# 22
s = S('Cheek screws',
      ['2 M3x12 steel screws per cheek, straight down through the foot flange into the nuts you put in the rear beam earlier ("Cheek nuts into the rear beam"). Hand-snug with the 2.5 mm key: do not crush the plastic.',
       'Move the upper arm through its whole range by hand (the screws are only the cheek\'s anchor; the tongue takes the twist). It must move smoothly with no tight spot, and it will have a little free play (the gear lash). Servo torque is off.'],
      cam=dict(az=-120, el=40, dist=380, target=(-50, 0, 90)), q=QT)
s.screws(F['cheek_screws_L'] + F['cheek_screws_R'], back=16, stagger=0.2)

# 23
s = S('Raise the arm',
      ['Swing the upper arm up to the upright pose by hand. The pinions turn the opposite way and twice as far as the arm: that is the 2:1 gear. Watch both pinions turn together; if one pinion lags or the teeth skip, stop and look at the timing marks again.',
       'Then take the two timing rests off: slide each one straight forward off the front edge of the turntable and put them away. They are not part of the arm, and the arm never goes back into them (the timing pose is only for building: if you ever take a cheek off, set the arm in the rests again first).'],
      q=HOME, q_from=QT, cam=dict(az=-65, el=18, dist=500, target=(-20, 0, 110)))
s.t = 2.7
s.remove(['timing_rest_L', 'timing_rest_R'], [(0, 0, 0), (80, 0, 0)], dur=1.2)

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
       '4 M2x6 countersunk into the horn.'],
      cam=dict(az=60, el=22, dist=480, target=(50, 20, 196)))
s.mount('fore_sub', [((0, 140, 0), True)], dur=2.0).screws(F['foL_horn'])

# 20
s = S('Right forearm plate',
      ['Right plate on: 4 M2x6 countersunk into the right elbow horn (servo 32), 4 aluminium M3x12 socket heads into the nuts.'],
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
       '4 M2x6 countersunk into each horn.'],
      cam=dict(az=-50, el=25, dist=330, target=(115, 0, 196)))
s.mount('wrist_sub', [((75, 0, 0), False)], dur=2.0).screws(F['bracket_horns'], stagger=0.15)

# 23
s = S('Gripper frame onto the roll horn',
      ['2 M3 nuts into the frame\'s two posts first, each from the front face of its post. Push both all the way home, over the holes. Do it now: once the fingers are on, the slot in the left-hand post (as you look out along the arm from behind) is closed off by the gear of finger_R, and that nut can neither go in nor come out.',
       'Then the frame onto the roll horn: back plate on the horn, floor below the tool axis, side wall on the right (left and right in these gripper steps are as you look out along the arm from behind it). 4 M2x6 countersunk screws, driven from the front, through the back plate into the horn.'],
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
      ['Looking out along the arm from behind: finger_R goes on the left-hand side of the floor, its printed pin down into the floor hole (no separate bushing).',
       'finger_L goes on servo 61\'s horn, on the right, with the gears meshed and the fingertips touching on the centre line. (The file names count left and right facing the gripper, so they read the other way round from here.) Turn the horn by hand until 4 of its holes line up, then 4 M2x6 countersunk screws (the recess in the finger takes the heads).',
       'Open them by hand: the pads should come square to each other at about 30 mm apart.'],
      q=HOME, cam=dict(az=-30, el=55, dist=260, target=(225, 0, 190)))
s.put(['finger_R'], up(40), dur=0.8).put(['finger_L'], up(40), dur=0.8)
s.screws(F['finger'])

# 26
s = S('Camera onto the cover',
      ['On the bench, with the cover flat: OV5647 board on the tilted plate at the front, ribbon edge down through the notch.',
       '4 M2x6 countersunk screws with their heads on the board: they cut their own thread in the pilot holes of the printed mount. Stop when each cone is seated; do not crush the board. Doing this off the arm keeps the fingers out of the screwdriver\'s way.'],
      cam=dict(az=-30, el=30, dist=260))
s.put(['gripper_cover'], up(40), dur=0.7)
s.put(['ov5647'], [tuple(cv * 45 + cw * 3), tuple(cw * 3), (0, 0, 0)], frame='link', dur=1.1).screws(F['cam_screws'], back=14)

# 27
s = S('Cover',
      ['Cover, camera and all, down over the fingers. 2 M3x12 socket heads down through the cover bosses into the post nuts (pushed home before the fingers went on). The blind pivot bore under the cover closes over the pin on finger_R, so no axle screw is needed.',
       'Then plug the camera\'s ribbon into the Vision AI V2, set it in the tray on top of the cover with the XIAO on its back, and put two zip ties through the slots.'],
      cam=dict(az=-35, el=40, dist=320, target=(205, 0, 200)))
s.mount('cover_sub', [((SP('cover_sub')[0], SP('cover_sub')[1], 60), False), ((0, 0, 60), False)], dur=2.4)
s.screws(F['cover'])
s.put(['xiao'], up(50), dur=0.7, wait=False).put(['vai_board'], up(50), dur=0.8)

# 28
s = S('Mast',
      ['Drop the 2 clamp nuts into the two slots in the top of the mast column, just behind the mast socket. Each falls to the bottom of its slot, over a hole in the back face.',
       'Push the 436 mm tube to the bottom of the socket in the column.',
       '2 M3x12 steel socket heads through the holes in the back face and through the nuts until they press on the tube, just tight enough to hold it. Their heads stay a little proud of the back face.'],
      cam=dict(az=-150, el=18, dist=900, target=(-100, -60, 200)))
s.nuts(F['mast_nuts']).put(['tube_mast'], up(140), dur=1.2).screws(F['mast_screws'], back=25)

# 29
s = S('Mast corner and boom',
      ['On the bench: 4 M3 nuts into the mast corner, all from its right-hand side face (the -y side, on your right as you look forward along the arm), each until it sits over its hole. Then push the corner down onto the top of the mast, the boom tunnel pointing forward.',
       'Slide the 250 mm boom into the tunnel from the front, all the way in. 4 M3x12 socket heads: 2 through the back of the corner for the mast and 2 on top for the boom. They press on the tubes, so only just tight enough to hold.'],
      cam=dict(az=-120, el=20, dist=700, target=(-40, -60, 430)))
s.put(['mast_corner'], up(40), dur=0.7).nuts(F['corner_nuts'], stagger=0.15)
s.mount('corner_sub', [((SP('corner_sub')[0], SP('corner_sub')[1], 70), False), ((0, 0, 70), False)], dur=2.6).put(['tube_boom'], [(160, 0, 0), (0, 0, 0)], dur=1.2)
s.screws(F['corner_screws_mast'] + F['corner_screws_boom'], back=25, stagger=0.2)

# 30
s = S('A010 on the boom',
      ['2 M3 nuts into the holder from its right-hand side face. Slide it onto the free end of the boom, arm toward the robot, and set the middle of the A010 pocket 120 mm in front of the yaw axis. 2 M3x12 socket heads on top, just tight enough to hold it.',
       'Slide the A010 into the pocket from the open end, lens down, USB-C at the open end. Zip-tie it in.'],
      cam=dict(az=-60, el=12, dist=600, target=(100, -30, 440)))
s.put(['a010_holder'], up(40), dur=0.7).nuts(F['holder_nuts'])
s.mount('holder_sub', [((SP('holder_sub')[0], SP('holder_sub')[1], 0), False), ((90, SP('holder_sub')[1], 0), False),
                        ((90, 0, 0), False)], dur=3.0)
s.screws(F['holder_screws'], back=25, stagger=0.2)
s.put(['a010'], [(0, 60, 0), (0, 0, 0)], dur=1.0)

# tape
S('Tape the base to the desk',
  ['Pick the spot: the arm picks 80 to 320 mm in front of the yaw axis and the mast stands behind it, so leave room for both and for the A010\'s view. Clean the desk with alcohol and let it dry.',
   'Tilt the base up on its nose, peel the liner from the rear pads, then from the core and mast pads, and set it down; then tilt it back and do the nose pads. Press each pad hard for 60 seconds before the first fast move. A carpet or a cloth on the desk will not hold: foam tape needs a smooth hard surface.',
   'If you chose screws instead, put 6 wood screws through the holes in the plate (the heads sink into it). Never run fast swings with the base free-standing: it slides and turns (NOTES.md, "Staying on the desk").'],
  q=HOME_OPEN, cam=dict(az=-50, el=22, dist=820, target=(0, -10, 200)))

# 31
S('Wiring',
  ['12 V adapter, 5 A fuse, e-stop, 7.2 V buck converter (8 A peak), 2200 uF capacitor, then a servo hub on the base.',
   'Feed the yaw servo from the hub, and the rest of the bus through a 20 AWG pair to a hub on the turntable and a 22 AWG pair to a hub at the elbow. Don\'t push all the current through the servos\' own daisy chain.',
   'Leave a slack loop through the tower\'s zip-tie slot so the arm can turn 115 degrees each way. The camera takes 5 V from the gripper lead (polyfuse and small buck), the A010 goes to the PC by USB-C. Details in NOTES.md.'],
  q=HOME_OPEN, cam=dict(az=-50, el=22, dist=820, target=(0, -10, 200)))

# 32
S('Check directions',
  ['Torque off, run  python pairing.py PORT watch  and move each joint by hand. There is no spring: with the torque off the upper arm falls from anywhere below upright, so hold it with one hand and move the other joints with the other. Keep fingers out of the gears. The shoulder has a little free play (the gear lash), about a degree: that is normal.',
   'Each one should read + going the + way: yaw counter-clockwise from above, shoulder and elbow up, wrist tipping up, roll clockwise seen from behind, gripper opening. Flip a wrong sign in arm_config.json.'],
  q=pose(yaw=20, fore=-60, wrist=20, jaw=20), q_from=HOME, cam=dict(az=-60, el=18, dist=700, target=(40, 0, 200)))

# 33
S('Zero each joint',
  ['Hold the joint in its zero pose with the torque off and run  python pairing.py PORT zero --joint NAME , where NAME is yaw, shoulder, elbow, wrist_pitch, wrist_roll or gripper.',
   'yaw: arm plates square to the base\'s front. shoulder: upper arm straight up (a square standing on the base); press it gently up against that pose before you run the command, so both gear meshes sit on the same side of their teeth. At the geared shoulder one degree of setting error is two degrees at the servos. elbow: forearm in line with the upper arm, and wrist_pitch: gripper in line with the forearm (a straight edge along the plates). wrist_roll: camera facing back toward the mast, cover square across the forearm plates. gripper: fingertips touching.',
   'For the two pairs, run  check --joint shoulder  and  check --joint elbow  at the zero pose and again moved by hand: 0 or 1 count both times. For the others, run  watch : each reads its zero angle (shoulder 90, the rest 0).'],
  q=ZERO, q_from=HOME, cam=dict(az=-60, el=12, dist=760, target=(0, 0, 230)))

# 34
S('Home, then watch it work',
  ['python pairing.py PORT home  reads every servo, turns torque on and ramps to the home pose. Keep your hands clear: the shoulder carries the whole arm now, with no spring to help it.',
   'Press "Watch it work" to see the simulated pick: the arm takes a 30 mm cube, carries it 160 mm across and sets it down.'],
  q=HOME_OPEN, q_from=ZERO, cam=dict(az=-48, el=22, dist=820, target=(30, 0, 200)))

# 35
S('Trim the shoulder pair, then park',
  ['With the arm at home and the torque on, run  python pairing.py PORT trim . It nudges servo 22 by a count or two against servo 21 until both carry about the same load. The two shoulder servos are tied together through the arm, so the small difference preloads both gear meshes against each other and takes some of the free play out. It never moves more than 2 counts. It helps most near the upright pose and does little at full reach.',
   'Check the result by gently pushing the gripper up and down by hand: the play at the tool should be small and the same on both sides. If it is not, run  python pairing.py PORT check --joint shoulder : the two servos should differ by no more than a few counts.',
   'To stop for the day run  python pairing.py PORT park : the arm ramps to the park pose (shoulder 100, elbow -10, wrist 0, standing up and leaning back) and then every servo goes off. Do not cut the power with the arm lowered: there is no spring to hold it, it drops onto the desk and folds. For the first power-off tests keep a hand under the upper arm.'],
  q=HOME_OPEN, cam=dict(az=-48, el=22, dist=820, target=(30, 0, 200)))

assert STEPS[TAPE_STEP].d['title'].startswith('Tape the base'), STEPS[TAPE_STEP].d['title']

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
              [G['t0'] + G['dur'] for G in GROUPS.values() if G['step'] == k] +
              [it['gone']['t0'] + it['gone']['dur'] for it in ITEMS.values() if it['gone'] and it['gone']['step'] == k] + [0.0])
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
                group=it['group'], step=it['step'], proto=it['proto'], **({'host': it['host']} if it.get('host') else {}), **({'gone': it['gone']} if it.get('gone') else {}))
           for it in ITEMS.values()],
    groups=GROUPS, steps=out_steps, spare=[],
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
