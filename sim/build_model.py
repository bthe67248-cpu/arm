"""Build MuJoCo MJCF (+URDF) from the CAD: meshes per link, masses from part volumes + bought parts."""
import math, os, sys, json
import numpy as np
import trimesh
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
from params import *
import assembly as A
import parts as P

MESH_DIR = os.path.join(HERE, 'meshes')
S = 0.001   # mm -> m

# ---- bought / extra masses (kg) per link: (name, mass, position mm in link frame, half-size mm for inertia)
# weights from cad/mass.py BOUGHT (online figures, sources listed there); fastener counts from the CAD holes
import mass as MS
_g = lambda k: MS.BOUGHT[k][0]
_M2, _M3, _LEAD = _g('m2x6_screw'), _g('m3_screw') + _g('m3_nut'), _g('servo_lead_150mm')
_M3L = _g('m3x12_16_screw') + _g('m3_nut')   # steel M3x16 tower screws, each with its captive nut
_M3A = _g('m3x12_alu_screw') + _g('m3_nut')  # 7075 aluminium M3x12 arm plate screws, each with a steel captive nut
_CAB = _g('cam_power_pair_per_m') / 1000.0   # g per mm of the camera power pair
CAM_STACK_G = _g('grove_vision_ai_v2') + _g('xiao_esp32s3') + _g('xiao_antenna') + _g('ov5647_62') + _g('ov5647_ffc_mount')
EXTRA = {   # grams
    'yaw':   [('screws_leads', 12 * _M2 + _g('m3x30_screw_nut') + 2 * _LEAD + 1.0, (0, 0, 80), (15, 15, 10))],
    'upper': [('screws_leads', 16 * _M2 + 8 * _M3A + 2 * _LEAD + 1.0, (60, 0, 0), (40, 25, 8)),
              ('cam_power_pair', 160 * _CAB, (55, 0, 0), (55, 5, 5))],
    'fore':  [('screws_leads', 16 * _M2 + 8 * _M3A + 1 * _LEAD + 1.0, (55, 0, 0), (35, 25, 8)),
              ('cam_power_pair', 140 * _CAB, (50, 0, 0), (50, 5, 5))],
    'wrist': [('screws_lead', 12 * _M2 + _LEAD, (18, 0, 0), (8, 15, 10)),
              ('cam_power_pair', 60 * _CAB, (20, 0, 0), (15, 5, 5))],
    # roll: 3 x M2 roll horn + 4 x M2 gripper case screws + 4 x M2 finger horn screws (on jaw) ; 2 x M3x12 cover screws
    # into captive nuts (M3x12 aluminium); the finger axle is now a printed pin on finger_R; gripper servo lead; camera stack in the tray on the cover
    'roll':  [('screws_lead', 7 * _M2 + 2 * _M3A + _LEAD, (22, 0, -14), (12, 15, 12)),
              ('vision_ai_v2_xiao_ov5647', CAM_STACK_G, (24, 0, 9), (18, 12, 8)),
              ('cam_power_pair_5v_buck', 60 * _CAB + 2.0, (15, 0, 15), (15, 5, 5))],
    'jaw':   [('horn_screws', 5 * _M2, (0, 0, -6), (8, 8, 2))],
    'base':  [('bearings_608x2', 2 * _g('bearing_608zz'), (0, 0, rel(51)), (11, 11, 9)),
              ('base_screws_nuts_leads', 10 * _M3L + 4 * _M2 + 2 * _LEAD, (-10, 0, 20), (30, 20, 10)),
              ('a010', _g('maixsense_a010'), (A010_X, A010_Y, A010_LENS_Z + 5), (12, 20, 5)),
              ('mast_tube_20x20x1.5_alu', _g('tube_20x20x1.5_per_mm') * MAST_LEN, (MAST_XY[0], MAST_XY[1], Z0 + MAST_LEN / 2), (10, 10, MAST_LEN / 2)),
              ('boom_tube_20x20x1.5_alu', _g('tube_20x20x1.5_per_mm') * BOOM_LEN, (MAST_XY[0] - 10.25 + BOOM_LEN / 2, MAST_XY[1], BOOM_Z), (BOOM_LEN / 2, 10, 10)),
              ('mast_clamp_screws_nuts', 6 * _M3, (MAST_XY[0], MAST_XY[1], 250), (10, 10, 100))],
}
SCREWS = {l: [(n, gr / 1000.0, p, hs) for (n, gr, p, hs) in v] for l, v in EXTRA.items()}


def box_inertia(m, hs):
    a, b, c = [2 * h * S for h in hs]
    return np.diag([m / 12 * (b * b + c * c), m / 12 * (a * a + c * c), m / 12 * (a * a + b * b)])


PART_MASS = {}   # filled by link_components: name -> (g, solid fraction)


def link_components(meshes, infill=0.5):
    comps = {l: [] for l in A.LINKS}
    for name, (link, m, kind) in meshes.items():
        if kind == 'part':
            g, f = MS.print_mass_g(name, m, infill)
            PART_MASS[name] = (round(g, 1), round(f, 2))
            mass = g / 1000.0
            mm = m.copy(); mm.apply_scale(S)
            I = mm.moment_inertia / mm.volume * mass
            comps[link].append((name, mass, mm.center_mass, I))
        elif kind == 'servo':
            fr = P.SERVOS[name[6:]][0]
            c = fr.p(0, (SERVO['y_top'] + SERVO['y_bot']) / 2, 0) * S
            Il = box_inertia(MS.SERVO_G / 1000.0, (SERVO['W'] / 2, (SERVO['y_top'] - SERVO['y_bot']) / 2, HALF_T))
            comps[link].append((name, MS.SERVO_G / 1000.0, c, fr.R @ Il @ fr.R.T))
    for link, items in SCREWS.items():
        for (nm, mass, pos, hs) in items:
            comps[link].append((nm, mass, np.array(pos) * S, box_inertia(mass, hs)))
    return comps


def combine(items):
    M = sum(i[1] for i in items)
    c = sum(i[1] * np.asarray(i[2]) for i in items) / M
    I = np.zeros((3, 3))
    for (_, m, p, Ic) in items:
        d = np.asarray(p) - c
        I += Ic + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return M, c, I


def write_meshes(meshes):
    os.makedirs(MESH_DIR, exist_ok=True)
    groups = {}
    for name, (link, m, kind) in meshes.items():
        groups.setdefault((link, kind), []).append(m)
    files = {}
    for (link, kind), ms in groups.items():
        mm = trimesh.util.concatenate(ms); mm.apply_scale(S)
        fn = f'{link}_{kind}.stl'
        mm.export(os.path.join(MESH_DIR, fn))
        files[(link, kind)] = fn
    return files


RGBA = {'part': '0.93 0.55 0.16 1', 'servo': '0.15 0.15 0.18 1', 'bought': '0.7 0.72 0.75 1'}
LIMITS = JOINT_LIMITS   # cad/params.py
JNAME = {'yaw': 'j1_yaw', 'upper': 'j2_shoulder', 'fore': 'j3_elbow', 'wrist': 'j4_wrist_pitch',
         'roll': 'j5_wrist_roll', 'jaw': 'j6_gripper', 'jaw2': 'j6_gripper_mirror'}
NSERVO = {'yaw': 1, 'upper': 2, 'fore': 2, 'wrist': 1, 'roll': 1, 'jaw': 1, 'jaw2': 0}   # jaw2 is geared to jaw
ARMATURE = 0.0018      # per servo, reflected at the output (bench fit)
FRICTION = 0.02        # N m per servo (bench fit)


PAD_MU = 0.35          # PLA pad on a PLA part (grasp sim); a strip of TPU or rubber tape on the pads roughly doubles it


def pad_geom(link):
    """Collision box on a finger's pad (only the pad grabs things; the rest of the arm has no collision).
    Left finger (jaw): pad in its pivot frame as in parts.finger(); right finger (jaw2): mirrored in y."""
    b = P.pad_beta(); px, py = PIVOT_L
    u = np.array([math.cos(b), math.sin(b)]); n = np.array([math.sin(b), -math.cos(b)])
    T = np.array([PAD['tip_x'] - px, -py]); B = T - PAD['len'] * u
    c = (T + B) / 2 + n * PAD['t'] / 2; ang = b
    if link == 'jaw2':
        c = np.array([c[0], -c[1]]); ang = -b
    zc = (PAD['z'][0] + PAD['z'][1]) / 2
    return (f'<geom name="pad_{link}" type="box" size="{PAD["len"]/2*S:.4f} {PAD["t"]/2*S:.4f} {(PAD["z"][1]-PAD["z"][0])/2*S:.4f}" '
            f'pos="{c[0]*S:.5f} {c[1]*S:.5f} {zc*S:.5f}" euler="0 0 {math.degrees(ang):.4f}" contype="2" conaffinity="0" '
            f'condim="4" friction="{PAD_MU} 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.0005" rgba="0.2 0.6 1 0" mass="0"/>')


def base_contact(contact, mu):
    """How the printed block meets the table. 'feet': 4 stick-on rubber feet (the block stands FOOT_LIFT mm up);
    'grid': bare PLA bottom, as a grid of contact points so the pressure spreads like a flat face; 'box': one box."""
    bx, by = BLOCK['x'], BLOCK['y']
    box = (f'<geom name="base_block_col" type="box" size="{(bx[1]-bx[0])/2*S:.4f} {(by[1]-by[0])/2*S:.4f} {BLOCK["top"]/2*S:.4f}" '
           f'pos="{(bx[1]+bx[0])/2*S:.4f} {(by[1]+by[0])/2*S:.4f} {BLOCK["top"]/2*S:.4f}" rgba="0 0 0 0" mass="0" friction="{mu}"'
           + ('' if contact == 'box' else ' contype="0" conaffinity="0"') + '/>')
    out = [box]
    if contact == 'feet':
        h = FOOT_LIFT
        for k, (x, y) in enumerate(FOOT_XY):
            out.append(f'<geom name="foot{k}" type="cylinder" size="{FEET["d"]/2*S:.4f} {h/2*S:.4f}" pos="{x*S:.4f} {y*S:.4f} {-h/2*S:.4f}" '
                       f'friction="{mu} 0.005 0.0001" condim="4" rgba="0.1 0.1 0.1 1" mass="0"/>')
    elif contact == 'grid':
        r = 1.0; k = 0
        for x in np.linspace(bx[0] + 8, bx[1] - 8, 7):
            for y in np.linspace(by[0] + 8, by[1] - 8, 7):
                out.append(f'<geom name="pla{k}" type="sphere" size="{r*S:.4f}" pos="{x*S:.4f} {y*S:.4f} {r*S:.4f}" '
                           f'friction="{mu} 0.005 0.0001" rgba="0 0 0 0" mass="0"/>'); k += 1
    return '\n'.join(out)


def mjcf(free_base=False, payload_kg=0.05, infill=0.5, contact='feet', mu=None):
    mu = mu if mu is not None else (0.6 if contact == 'feet' else 0.3)
    meshes = A.load_meshes()
    files = write_meshes(meshes)
    comps = link_components(meshes, infill)
    inert = {l: combine(comps[l]) for l in A.LINKS}
    info = {l: dict(mass_g=round(inert[l][0] * 1000, 1), com_mm=[round(v * 1000, 1) for v in inert[l][1]]) for l in A.LINKS}

    def inertial(l):
        Mx, c, I = inert[l]
        return (f'<inertial pos="{c[0]:.6f} {c[1]:.6f} {c[2]:.6f}" mass="{Mx:.6f}" '
                f'fullinertia="{I[0,0]:.3e} {I[1,1]:.3e} {I[2,2]:.3e} {I[0,1]:.3e} {I[0,2]:.3e} {I[1,2]:.3e}"/>')

    def geoms(l):
        out = []
        for kind in ('part', 'servo', 'bought'):
            if (l, kind) in files:
                out.append(f'<geom type="mesh" mesh="{l}_{kind}" rgba="{RGBA[kind]}" contype="0" conaffinity="0" group="1" mass="0"/>')
        return '\n'.join(out)

    assets = '\n'.join(f'<mesh name="{fn[:-4]}" file="{fn}"/>' for fn in files.values())
    b = []
    # fixed base: the base frame is the block's bottom face on z = 0 (on feet the real arm stands FOOT_LIFT mm
    # higher, so table clearances in the checks are slightly pessimistic); free base: it rests on its contact
    z0 = FOOT_LIFT * S if (free_base and contact == 'feet') else 0.0
    base_open = (f'<body name="base" pos="0 0 {z0:.4f}">' + ('<freejoint name="base_free"/>' if free_base else '') +
                 inertial('base') + geoms('base') + base_contact(contact, mu))
    b.append(base_open)
    def body(link):
        o, ax = A.JOINTS[link]
        lo, hi = LIMITS.get(link, LIMITS['jaw'])
        n = NSERVO[link]
        arm = ARMATURE * max(n, 0.15); fr = FRICTION * max(n, 0.15)   # the geared finger: just its own gear friction
        out = [f'<body name="{link}" pos="{o[0]*S:.5f} {o[1]*S:.5f} {o[2]*S:.5f}">',
               f'<joint name="{JNAME[link]}" type="hinge" axis="{ax[0]} {ax[1]} {ax[2]}" range="{lo} {hi}" '
               f'armature="{arm:.5f}" frictionloss="{fr:.4f}" damping="0.002"/>',
               inertial(link), geoms(link)]
        if link in ('jaw', 'jaw2'):
            out.append(pad_geom(link))
        if link == 'roll':
            out.append(f'<body name="payload" pos="{TCP_X*S} 0 0"><inertial pos="0 0 0" mass="{max(payload_kg,1e-6)}" diaginertia="1e-6 1e-6 1e-6"/>'
                       f'<site name="tcp" size="0.004" rgba="1 0 0 1"/></body>')
            a = math.radians(CAM_TILT_DEG)
            # OV5647 lens: centre of the board plate (gripper cover) + forward; camera looks along the plate normal
            c = np.array(P.CAM_C, float); w = np.array([math.cos(a), 0, -math.sin(a)]); v = np.array([math.sin(a), 0, math.cos(a)])
            lens = c + v * (-CAMBOARD['h'] / 2 + CAMBOARD['lens_from_ribbon']) + w * 10.0
            # MuJoCo cameras look along -z, with +y up: xyaxes = x_img, y_img
            ximg = np.array([0, -1, 0]); yimg = v
            out.append(f'<camera name="wrist_cam" pos="{lens[0]*S:.4f} {lens[1]*S:.4f} {lens[2]*S:.4f}" '
                       f'xyaxes="{ximg[0]} {ximg[1]} {ximg[2]} {yimg[0]:.4f} {yimg[1]} {yimg[2]:.4f}" fovy="39"/>')
        for ch in [l for l in A.LINKS if A.PARENT.get(l) == link]:
            out += body(ch)
        out.append('</body>')
        return out
    b += body('yaw')
    b.append('</body>')
    tendon = ''
    acts = []
    for link in A.LINKS[1:]:
        names = {0: [], 1: [''], 2: ['_A', '_B']}[NSERVO[link]]
        for sfx in names:
            acts.append(f'<motor name="{JNAME[link]}{sfx}" joint="{JNAME[link]}" gear="1" ctrllimited="true" ctrlrange="-3 3"/>')
    xml = f'''<mujoco model="hd1910m_arm">
  <compiler angle="degree" meshdir="meshes" autolimits="true"/>
  <option timestep="0.0005" gravity="0 0 -9.81" integrator="implicitfast"/>
  <asset>{assets}
    <texture name="grid" type="2d" builtin="checker" rgb1=".85 .84 .8" rgb2=".78 .77 .73" width="300" height="300"/>
    <material name="grid" texture="grid" texrepeat="8 8"/>
  </asset>
  <worldbody>
    <light pos="0.3 -0.5 1.2" dir="-0.2 0.4 -1"/>
    <geom name="table" type="plane" size="1 1 0.01" material="grid" friction="0.6"/>
    <camera name="a010" pos="{A010_X*S} {A010_Y*S} {A010_LENS_Z*S}" xyaxes="0 -1 0 1 0 0" fovy="60"/>
    {''.join(b)}
  </worldbody>
  <equality>
    <joint name="finger_gears" joint1="j6_gripper_mirror" joint2="j6_gripper" polycoef="0 1 0 0 0" solref="0.002 1"/>
  </equality>
  <actuator>
    {chr(10).join(acts)}
  </actuator>
</mujoco>'''
    return xml, info


def urdf(info_only=False):
    meshes = A.load_meshes()
    comps = link_components(meshes, 0.5)
    out = ['<?xml version="1.0"?>', '<robot name="hd1910m_arm">']
    for l in A.LINKS:
        Mx, c, I = combine(comps[l])
        out.append(f'<link name="{l}"><inertial><origin xyz="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}"/><mass value="{Mx:.5f}"/>'
                   f'<inertia ixx="{I[0,0]:.3e}" iyy="{I[1,1]:.3e}" izz="{I[2,2]:.3e}" ixy="{I[0,1]:.3e}" ixz="{I[0,2]:.3e}" iyz="{I[1,2]:.3e}"/></inertial>')
        for kind in ('part', 'servo', 'bought'):
            fn = os.path.join(MESH_DIR, f'{l}_{kind}.stl')
            if os.path.exists(fn):
                out.append(f'<visual><geometry><mesh filename="meshes/{l}_{kind}.stl"/></geometry></visual>')
        out.append('</link>')
    for l in A.LINKS[1:]:
        o, ax = A.JOINTS[l]; lo, hi = LIMITS.get(l, LIMITS['jaw'])
        out.append(f'<joint name="{JNAME[l]}" type="revolute"><parent link="{A.PARENT[l]}"/><child link="{l}"/>'
                   f'<origin xyz="{o[0]*S:.5f} {o[1]*S:.5f} {o[2]*S:.5f}"/><axis xyz="{ax[0]} {ax[1]} {ax[2]}"/>'
                   f'<limit lower="{math.radians(lo):.4f}" upper="{math.radians(hi):.4f}" effort="{0.74*max(NSERVO[l],1):.2f}" velocity="9.6"/>'
                   + ('<mimic joint="j6_gripper" multiplier="1" offset="0"/>' if l == 'jaw2' else '') + '</joint>')
    out.append('</robot>')
    return '\n'.join(out)


def weights_table(meshes):
    """Per-item weight list at both infills (grams), for NOTES/BOM."""
    rows = []
    for name, (link, m, kind) in meshes.items():
        if kind == 'part':
            g30, f = MS.print_mass_g(name, m, 0.30)
            g50, _ = MS.print_mass_g(name, m, 0.50)
            rows.append(dict(item=name, link=link, kind='printed PLA', g30=round(g30, 1), g50=round(g50, 1),
                             solid_frac=round(f, 2), volume_cc=round(m.volume / 1000, 2)))
        elif kind == 'servo':
            rows.append(dict(item=name, link=link, kind='HD1910M', g30=MS.SERVO_G, g50=MS.SERVO_G))
    for link, items in EXTRA.items():
        for (nm, gr, _, _) in items:
            rows.append(dict(item=nm, link=link, kind='bought', g30=round(gr, 1), g50=round(gr, 1)))
    return rows


if __name__ == '__main__':
    import mujoco
    out = {}
    for infill, suf in ((0.50, ''), (0.30, '_i30')):
        xml, info = mjcf(False, infill=infill)
        open(os.path.join(HERE, f'arm{suf}.xml'), 'w').write(xml)
        xml2, _ = mjcf(True, infill=infill)                       # on 4 rubber feet
        open(os.path.join(HERE, f'arm_free_base{suf}.xml'), 'w').write(xml2)
        xml3, _ = mjcf(True, infill=infill, contact='grid')       # bare PLA bottom face
        open(os.path.join(HERE, f'arm_free_base_pla{suf}.xml'), 'w').write(xml3)
        m = mujoco.MjModel.from_xml_path(os.path.join(HERE, f'arm{suf}.xml'))
        moving = sum(v['mass_g'] for l, v in info.items() if l != 'base')
        info['moving_arm_g'] = round(moving, 1)
        info['total_g'] = round(moving + info['base']['mass_g'], 1)
        out[f'infill_{int(infill*100)}'] = info
        print(f'infill {infill:.0%}: nq', m.nq, 'nu', m.nu, {l: v['mass_g'] for l, v in info.items() if isinstance(v, dict)},
              'moving', info['moving_arm_g'], 'total', info['total_g'])
    open(os.path.join(HERE, 'arm.urdf'), 'w').write(urdf())
    out['note'] = ('printed parts: 3 walls (1.2 mm) + 4 top/bottom layers (0.8 mm) solid, rest at the infill; '
                   'arm.xml / arm_free_base.xml / arm.urdf use 50% (heavy case), *_i30.xml use 30%')
    out['items'] = weights_table(A.load_meshes())
    json.dump(out, open(os.path.join(HERE, 'link_masses.json'), 'w'), indent=1)
