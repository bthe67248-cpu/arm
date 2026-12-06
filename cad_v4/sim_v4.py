"""MuJoCo simulations of the v4 beam arm (direct drive, servos outermost, 90 / 90 mm links, wrist folds to -125), at 7.2 V.

Model: built from cad_v4/out/stl_link (run v4.py first). Masses: printed parts at 50 % infill (the heavy case, as v3's arm.xml),
servos 21 g, screws / leads / camera stack from sim/build_model.py EXTRA (positions scaled to the v4 link lengths).
Servo model: sim/servo.py (bench-fit KP 8 N m/rad, KV 0.13, KT 0.624 N m/A, R 4.91 ohm, back-EMF and supply limits), direct drive,
pairs at the shoulder and elbow. No gear, no lash.

Checks:
  1. holding  : gravity torque per servo over the whole joint range with 50 g, against the 7.2 V rating
  2. motion   : pick-and-place at 1.2 / 0.8 / 0.5 s per move with gravity feed-forward: tracking, torque, bus current, table clearance
  3. poweroff : all servos limp from 4 poses: time and speed of the first table touch (friction 1x and 3x)
  4. tipping  : base resting on the desk with nothing holding it (PLA on a desk, mu 0.3), fast yaw swings stretched out with 50 g
Writes cad_v4/out/sim_results.json and prints a summary.
"""
import json, math, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(ROOT, 'cad')); sys.path.insert(0, os.path.join(ROOT, 'sim'))
import numpy as np
import trimesh
import mujoco
import v4
from params import *
import mass as MS
import build_model as BM
from servo import KP, KV, KT, RW, RATED, servo_torque, supply_current

V = 7.2
RATED_72 = RATED[6.0] + (RATED[7.4] - RATED[6.0]) * (V - 6.0) / 1.4      # 0.353 N m, interpolated
STALL_72 = KT / RW * V                                                    # 0.915 N m (bench-fit motor model)
S = 0.001
OUT = os.path.join(HERE, 'out'); SIMD = os.path.join(OUT, 'sim'); MESHD = os.path.join(SIMD, 'meshes')
os.makedirs(MESHD, exist_ok=True)
D = os.path.join(OUT, 'stl_link')
LINKS_KIND = json.load(open(os.path.join(D, 'links.json')))
MESH = {n: trimesh.load(os.path.join(D, n + '.stl')) for n in LINKS_KIND}
LIMITS = {'yaw': (-115, 115), 'upper': (-15, 100), 'fore': (-125, 20), 'wrist': (-125, 90), 'roll': (-95, 95), 'jaw': (0, 32), 'jaw2': (0, 32)}
JNAME = {'yaw': 'j1_yaw', 'upper': 'j2_shoulder', 'fore': 'j3_elbow', 'wrist': 'j4_wrist_pitch', 'roll': 'j5_wrist_roll',
         'jaw': 'j6_gripper', 'jaw2': 'j6_gripper_mirror'}
NSERVO = {'yaw': 1, 'upper': 2, 'fore': 2, 'wrist': 1, 'roll': 1, 'jaw': 1, 'jaw2': 0}
JOINTS = ['j1_yaw', 'j2_shoulder', 'j3_elbow', 'j4_wrist_pitch', 'j5_wrist_roll', 'j6_gripper']
NPAIR = np.array([1, 2, 2, 1, 1, 1])
KJ = KP * NPAIR                       # N m/rad at each joint
ARMATURE, FRICTION = 0.0018, 0.02     # per servo (bench fit, as sim/build_model.py)
MOVING = ('upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2')
d2r = math.radians

# ---------------- extras (g) per link: v3 list, positions scaled to the v4 links ----------------
SC = {'upper': v4.L2_4 / 110.0, 'fore': v4.L3_4 / 100.0}
EXTRA = {}
for l, items in BM.EXTRA.items():
    out = []
    for (n, g, p, hs) in items:
        p = list(p)
        if l in SC:
            p[0] *= SC[l]; hs = (hs[0] * SC[l], hs[1], hs[2])
            if 'cam_power' in n:
                g *= SC[l]
        out.append((n, g / 1000.0, np.array(p) * S, hs))
    EXTRA[l] = out
# the shoulder servos are in the yaw link now (no pinion link): nothing to move


def components(infill=0.5):
    comps = {l: [] for l in v4.LINKS}
    for n, (link, kind) in LINKS_KIND.items():
        m = MESH[n]
        if kind == 'part':
            g, _ = MS.print_mass_g(n, m, infill)
            mm = m.copy(); mm.apply_scale(S)
            comps[link].append((n, g / 1000.0, mm.center_mass, mm.moment_inertia / mm.volume * g / 1000.0))
        elif kind == 'servo':
            fr = v4.SERVOS4[n[6:]][0]
            c = fr.p(0, (SERVO['y_top'] + SERVO['y_bot']) / 2, 0) * S
            Il = BM.box_inertia(MS.SERVO_G / 1000.0, (SERVO['W'] / 2, (SERVO['y_top'] - SERVO['y_bot']) / 2, HALF_T))
            comps[link].append((n, MS.SERVO_G / 1000.0, c, fr.R @ Il @ fr.R.T))
    for l, items in EXTRA.items():
        for (n, mass, p, hs) in items:
            comps[l].append((n, mass, p, BM.box_inertia(mass, hs)))
    return comps


def base_spheres(mu):
    """Grid of 1 mm spheres under the base plate (outline from the base_block mesh), as sim/build_model.base_contact."""
    from scipy.spatial import ConvexHull
    m = MESH['base_block']
    v = m.vertices[m.vertices[:, 2] < 0.01][:, :2]
    hull = v[ConvexHull(v).vertices]
    out = []; k = 0
    lo, hi = hull.min(0), hull.max(0)
    for x in np.arange(lo[0] + 2, hi[0] - 1.9, 8.0):
        for y in np.arange(lo[1] + 2, hi[1] - 1.9, 8.0):
            if BM._in_poly((x, y), [tuple(p) for p in hull]):
                out.append(f'<geom name="pla{k}" type="sphere" size="0.001" pos="{x*S:.4f} {y*S:.4f} 0.001" friction="{mu} 0.005 0.0001" rgba="0 0 0 0" mass="0"/>'); k += 1
    c = hull.mean(0)
    for (x, y) in hull:
        u = c - np.array([x, y]); u /= np.linalg.norm(u); x, y = np.array([x, y]) + u
        out.append(f'<geom name="pla{k}" type="sphere" size="0.001" pos="{x*S:.4f} {y*S:.4f} 0.001" friction="{mu} 0.005 0.0001" rgba="0 0 0 0" mass="0"/>'); k += 1
    return '\n'.join(out), hull


def mjcf(free_base=False, mu=0.3, infill=0.5):
    comps = components(infill)
    inert = {l: BM.combine(comps[l]) for l in v4.LINKS}
    groups = {}
    for n, (link, kind) in LINKS_KIND.items():
        groups.setdefault((link, kind), []).append(MESH[n])
    files = {}
    for (link, kind), ms in groups.items():
        mm = trimesh.util.concatenate(ms); mm.apply_scale(S)
        fn = f'{link}_{kind}.stl'; mm.export(os.path.join(MESHD, fn)); files[(link, kind)] = fn
    rgba = {'part': '0.93 0.55 0.16 1', 'servo': '0.15 0.15 0.18 1', 'tube': '0.7 0.72 0.75 1', 'bearing': '0.6 0.6 0.62 1'}

    def inertial(l):
        M, c, I = inert[l]
        return (f'<inertial pos="{c[0]:.6f} {c[1]:.6f} {c[2]:.6f}" mass="{M:.6f}" '
                f'fullinertia="{I[0,0]:.3e} {I[1,1]:.3e} {I[2,2]:.3e} {I[0,1]:.3e} {I[0,2]:.3e} {I[1,2]:.3e}"/>')

    def geoms(l):
        return ''.join(f'<geom type="mesh" mesh="{l}_{k}" rgba="{rgba[k]}" contype="0" conaffinity="0" mass="0"/>' for k in rgba if (l, k) in files)

    def body(l):
        o, ax = v4.JOINTS[l]; lo, hi = LIMITS[l]; n = NSERVO[l]
        out = [f'<body name="{l}" pos="{o[0]*S:.5f} {o[1]*S:.5f} {o[2]*S:.5f}">',
               f'<joint name="{JNAME[l]}" type="hinge" axis="{ax[0]} {ax[1]} {ax[2]}" range="{lo} {hi}" '
               f'armature="{ARMATURE*max(n,0.15):.5f}" frictionloss="{FRICTION*max(n,0.15):.4f}" damping="0.002"/>', inertial(l), geoms(l)]
        if l == 'roll':
            out.append(f'<body name="payload" pos="{TCP_X*S} 0 0"><inertial pos="0 0 0" mass="1e-6" diaginertia="1e-7 1e-7 1e-7"/><site name="tcp" size="0.004"/></body>')
        for ch in [c for c in v4.LINKS if v4.PARENT.get(c) == l]:
            out += body(ch)
        out.append('</body>')
        return out
    spheres = base_spheres(mu)[0] if free_base else ''
    b = ['<body name="base" pos="0 0 0">' + ('<freejoint name="base_free"/>' if free_base else '') + inertial('base') + geoms('base') + spheres]
    b += body('yaw'); b.append('</body>')
    acts = []
    for l in v4.LINKS[1:]:
        for sfx in {0: [], 1: [''], 2: ['_A', '_B']}[NSERVO[l]]:
            acts.append(f'<motor name="{JNAME[l]}{sfx}" joint="{JNAME[l]}" gear="1" ctrllimited="true" ctrlrange="-3 3"/>')
    assets = ''.join(f'<mesh name="{fn[:-4]}" file="{fn}"/>' for fn in files.values())
    xml = f'''<mujoco model="arm_v4_beam">
  <compiler angle="degree" meshdir="meshes" autolimits="true"/>
  <option timestep="0.0005" gravity="0 0 -9.81" integrator="implicitfast"/>
  <asset>{assets}</asset>
  <worldbody><light pos="0.3 -0.5 1.2" dir="-0.2 0.4 -1"/><geom name="table" type="plane" size="1 1 0.01" friction="0.6"/>
  {''.join(b)}</worldbody>
  <equality><joint name="finger_gears" joint1="j6_gripper_mirror" joint2="j6_gripper" polycoef="0 1 0 0 0" solref="0.002 1"/></equality>
  <actuator>{''.join(acts)}</actuator>
</mujoco>'''
    info = {l: dict(mass_g=round(inert[l][0] * 1000, 1)) for l in v4.LINKS}
    return xml, info


def load(xml):
    path = os.path.join(SIMD, '_tmp.xml'); open(path, 'w').write(xml)
    return mujoco.MjModel.from_xml_path(path)


def adr(m):
    qa = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in JOINTS]
    da = [m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in JOINTS]
    mir = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'j6_gripper_mirror')]
    return qa, da, mir


def set_payload(m, kg):
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'payload')
    m.body_mass[bid] = max(kg, 1e-6); mujoco.mj_setConst(m, mujoco.MjData(m))


def set_q(m, d, q):
    qa, _, mir = adr(m)
    for k, a in enumerate(qa):
        d.qpos[a] = q[k]
    d.qpos[mir] = q[5]


def gravity(m, d, q):
    d.qpos[:] = 0; set_q(m, d, q); d.qvel[:] = 0; d.qacc[:] = 0
    mujoco.mj_inverse(m, d)
    _, da, _ = adr(m)
    return np.array([d.qfrc_inverse[a] for a in da])


# lowest point of the moving parts (the sim has no arm collision)
VERTS = {}
for n, (l, k) in LINKS_KIND.items():
    if l in MOVING:
        v = MESH[n].vertices
        VERTS[n] = (l, v[:: max(1, len(v) // 1500)])


def lowest_mm(q):
    T = v4.fk(list(q)); z = 1e9
    for n, (l, v) in VERTS.items():
        z = min(z, float((v @ T[l][:3, :3].T + T[l][:3, 3])[:, 2].min()))
    return z


# ---------------- analytic IK (planar after yaw) ----------------
H_SH, L2_, L3_ = v4.H4 / 1000, v4.L2_4 / 1000, v4.L3_4 / 1000
L_TOOL = (ROLL_FACE_X + TCP_X) / 1000.0


def ik(x, y, z, pitch_deg):
    yaw = math.atan2(y, x); r = math.hypot(x, y); a3 = -d2r(pitch_deg)
    wr_ = r - L_TOOL * math.cos(a3); wz = z - L_TOOL * math.sin(a3) - H_SH
    c3 = (wr_ ** 2 + wz ** 2 - L2_ ** 2 - L3_ ** 2) / (2 * L2_ * L3_)
    if abs(c3) > 1:
        return None, 'out of reach'
    q3 = -math.acos(c3)
    q2 = math.atan2(wz, wr_) - math.atan2(L3_ * math.sin(q3), L2_ + L3_ * math.cos(q3))
    q4 = a3 - q2 - q3
    a = (yaw + math.pi / 2) % math.pi - math.pi / 2
    q = [yaw, q2, q3, q4, a, 0.0]
    for v, k in zip(q[:4], ('yaw', 'upper', 'fore', 'wrist')):
        if not LIMITS[k][0] - 1e-6 <= math.degrees(v) <= LIMITS[k][1] + 1e-6:
            return None, f'{k} limit ({math.degrees(v):.0f})'
    if lowest_mm(q) < 0:
        return None, 'part below the table'
    return np.array(q), 'ok'


# =====================================================================================
def check_holding(m):
    d = mujoco.MjData(m); set_payload(m, 0.05)
    worst = np.zeros(6); wpose = [None] * 6; n = 0
    for sh in range(-15, 101, 5):
        for el in range(-125, 21, 5):
            for wr in range(LIMITS['wrist'][0], LIMITS['wrist'][1] + 1, 15):
                q = [0, d2r(sh), d2r(el), d2r(wr), 0, 0]
                g = np.abs(gravity(m, d, q)) / NPAIR
                n += 1
                for j in range(4):
                    if g[j] > worst[j]:
                        worst[j] = g[j]; wpose[j] = (sh, el, wr)
    straight = np.abs(gravity(m, d, [0, 0, 0, 0, 0, 0])) / NPAIR
    names = ['yaw', 'shoulder', 'elbow', 'wrist']
    res = {}
    for j in (1, 2, 3):
        res[names[j]] = dict(worst_per_servo_Nm=round(worst[j], 3), at_pose_sh_el_wr=wpose[j], straight_out_Nm=round(straight[j], 3),
                             pct_of_rated_7V2=round(100 * worst[j] / RATED_72), pct_of_stall_7V2=round(100 * worst[j] / STALL_72),
                             motor_current_A=round(worst[j] / KT, 2), supply_current_A=round(supply_current(worst[j], 0.0, V), 2),
                             sag_without_ff_deg=round(math.degrees(worst[j] / KP), 2))
    res['poses'] = n
    return res


def min_jerk(q0, q1, T, t):
    s = np.clip(t / T, 0, 1)
    return q0 + (q1 - q0) * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)


def waypoints():
    home = np.radians([0, 90, -90, 0, 0, 25])
    wp = [('home', home, None)]
    def tcp(name, x, y, z, pitch, jaw, pay):
        q, why = ik(x, y, z, pitch)
        assert q is not None, (name, why)
        q[5] = d2r(jaw); wp.append((name, q, pay))
    # straight-down grabs, as the vision skills do them: start 72 mm up, grip at 21 mm (the 90 / 90 arm with the folding wrist)
    tcp('above pick', 0.12, 0.08, 0.072, 90, 25, None)
    tcp('pick', 0.12, 0.08, 0.021, 90, 25, None)
    tcp('grip', 0.12, 0.08, 0.021, 90, 13, 0.05)
    tcp('lift', 0.12, 0.08, 0.072, 90, 13, None)
    tcp('above place (far)', 0.10, -0.09, 0.08, 90, 13, None)
    tcp('place', 0.10, -0.09, 0.045, 90, 13, None)
    tcp('release', 0.10, -0.09, 0.045, 90, 25, 0.0)
    tcp('retreat', 0.10, -0.09, 0.08, 90, 25, None)
    wp.append(('home', home, None))
    return wp


def check_motion(m, seg_T, ff=True):
    d = mujoco.MjData(m); dg = mujoco.MjData(m); set_payload(m, 0.0)
    qa, da, mir = adr(m)
    wp = waypoints()
    set_q(m, d, wp[0][1]); mujoco.mj_forward(m, d)
    dt = m.opt.timestep; n_hold = int(round(1 / (100 * dt)))         # 100 Hz SYNC WRITE
    act_j = [0, 1, 1, 2, 2, 3, 4, 5]
    st = dict(max_err_deg=np.zeros(6), peak_tau=np.zeros(8), sat=np.zeros(8), peak_I=0.0, lowest_mm=1e9)
    Is = []; steps_all = 0; cmd = wp[0][1].copy(); target = cmd.copy()
    sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, 'tcp'); tcp_err = 0.0
    for i in range(1, len(wp)):
        name, q1, pay = wp[i]; q0 = wp[i - 1][1]
        T = seg_T if np.max(np.abs(q1 - q0)) > 1e-6 else 0.3
        if pay is not None:
            set_payload(m, pay)
        for s in range(int((T + 0.25) / dt)):
            if s % n_hold == 0:
                target = min_jerk(q0, q1, T, s * dt)
                cmd = target + (gravity(m, dg, target) / KJ if ff else 0.0)
                # TCP error vs the planned TCP
                dg.qpos[:] = 0; set_q(m, dg, target); mujoco.mj_kinematics(m, dg); p_plan = dg.site_xpos[sid].copy()
                mujoco.mj_kinematics(m, d)
                tcp_err = max(tcp_err, float(np.linalg.norm(d.site_xpos[sid] - p_plan)) * 1000)
            if s % 40 == 0:
                st['lowest_mm'] = min(st['lowest_mm'], lowest_mm([d.qpos[a] for a in qa]))
            q = np.array([d.qpos[a] for a in qa]); qd = np.array([d.qvel[a] for a in da])
            I = 0.0
            for k in range(8):
                j = act_j[k]
                t = servo_torque(cmd[j], q[j], qd[j], V)
                cap = min(abs(KT / RW * (V - KT * qd[j]) if t > 0 else KT / RW * (V + KT * qd[j])), STALL_72)
                st['sat'][k] += abs(abs(t) - cap) < 1e-9
                st['peak_tau'][k] = max(st['peak_tau'][k], abs(t))
                d.ctrl[k] = t; I += supply_current(abs(t), abs(qd[j]), V)
            Is.append(I); st['peak_I'] = max(st['peak_I'], I)
            mujoco.mj_step(m, d); steps_all += 1
            st['max_err_deg'] = np.maximum(st['max_err_deg'], np.degrees(np.abs(target - q)))
    q = np.array([d.qpos[a] for a in qa])
    return dict(move_s=seg_T, max_track_err_deg=[round(x, 1) for x in st['max_err_deg'][:4]], max_tcp_err_mm=round(tcp_err, 1),
                final_err_deg=[round(x, 2) for x in np.degrees(np.abs(q - wp[-1][1]))[:4]],
                peak_torque_Nm=dict(yaw=round(st['peak_tau'][0], 3), shoulder=round(max(st['peak_tau'][1:3]), 3),
                                    elbow=round(max(st['peak_tau'][3:5]), 3), wrist=round(st['peak_tau'][5], 3)),
                time_at_limit_pct=dict(shoulder=round(100 * max(st['sat'][1:3]) / steps_all, 1), elbow=round(100 * max(st['sat'][3:5]) / steps_all, 1)),
                peak_bus_A=round(st['peak_I'], 2), mean_bus_A=round(float(np.mean(Is)), 2), lowest_part_mm=round(st['lowest_mm'], 1))


def check_poweroff(m, q0, fric=1.0, T=3.0):
    d = mujoco.MjData(m); set_payload(m, 0.0)
    qa, da, _ = adr(m)
    f0 = m.dof_frictionloss.copy(); m.dof_frictionloss[:] = f0 * fric
    set_q(m, d, q0); mujoco.mj_forward(m, d)
    dt = m.opt.timestep; low_prev = lowest_mm(q0); res = None
    for i in range(int(T / dt)):
        d.ctrl[:] = 0; mujoco.mj_step(m, d)
        if i % 10 == 0:
            low = lowest_mm([d.qpos[a] for a in qa])
            if low <= 0 and res is None:
                v = (low_prev - low) / (10 * dt) / 1000
                res = dict(touches_table_after_s=round(i * dt, 3), speed_m_s=round(v, 2))
                break
            low_prev = low
    m.dof_frictionloss[:] = f0
    if res is None:
        q = np.degrees([d.qpos[a] for a in qa])
        res = dict(touches_table_after_s=None, settles_at_deg=[round(x) for x in q[:4]])
    return res


def check_tipping(mu=0.3, T_swing=0.8, reach_q=(0, 0, 0, 0), pay=0.05):
    """Free base on the desk; the arm stretched out swings yaw -90 -> +90 -> -90 in T_swing each way."""
    xml, _ = mjcf(True, mu); m = load(xml); d = mujoco.MjData(m)
    xf, _ = mjcf(False); mf = load(xf); dg = mujoco.MjData(mf); set_payload(mf, pay)
    set_payload(m, pay)
    qa, da, _ = adr(m)
    q0 = np.array([d2r(-90), d2r(reach_q[1]), d2r(reach_q[2]), d2r(reach_q[3]), 0, 0])
    d.qpos[2] = 0.0005
    set_q(m, d, q0); mujoco.mj_forward(m, d)
    act_j = [0, 1, 1, 2, 2, 3, 4, 5]
    ff = gravity(mf, dg, q0) / KJ
    dt = m.opt.timestep
    # settle
    seq = [(q0, q0, 0.5)]
    q1 = q0.copy(); q1[0] = d2r(90)
    seq += [(q0, q1, T_swing), (q1, q1, 0.3), (q1, q0, T_swing), (q0, q0, 0.5)]
    base_z0 = None; max_lift = 0.0; max_tilt = 0.0; xy0 = None
    for (a, b, T) in seq:
        for s in range(int(T / dt)):
            tgt = min_jerk(a, b, T, s * dt); cmd = tgt + ff
            q = np.array([d.qpos[x] for x in qa]); qd = np.array([d.qvel[x] for x in da])
            for k in range(8):
                j = act_j[k]; d.ctrl[k] = servo_torque(cmd[j], q[j], qd[j], V)
            mujoco.mj_step(m, d)
            if base_z0 is None and s == int(0.4 / dt):
                base_z0 = d.qpos[2]; xy0 = d.qpos[:2].copy()
            if base_z0 is not None:
                R = np.zeros(9); mujoco.mju_quat2Mat(R, d.qpos[3:7]); R = R.reshape(3, 3)
                tilt = math.degrees(math.acos(min(1.0, R[2, 2])))
                max_tilt = max(max_tilt, tilt)
                # lift of the plate's far edge: tilt x half the base length (about 100 mm lever)
                max_lift = max(max_lift, d.qpos[2] - base_z0 + 0.1 * math.sin(math.radians(tilt)))
    slide = float(np.linalg.norm(d.qpos[:2] - xy0)) * 1000
    rz = 2 * math.degrees(math.atan2(d.qpos[6], d.qpos[3]))
    return dict(mu=mu, swing_s=T_swing, payload_g=int(pay * 1000), max_tilt_deg=round(max_tilt, 2), edge_lift_mm=round(max_lift * 1000, 2),
                slide_mm=round(slide, 1), base_turned_deg=round(rz, 2))


if __name__ == '__main__':
    t0 = time.time()
    xml, info = mjcf(False)
    open(os.path.join(SIMD, 'arm_v4.xml'), 'w').write(xml)
    m = load(xml)
    R = dict(voltage=V, rated_7V2_Nm=round(RATED_72, 3), stall_7V2_Nm=round(STALL_72, 3),
             link_mass_g=info, moving_arm_g=round(sum(v['mass_g'] for l, v in info.items() if l != 'base'), 1))
    print('model: moving arm %.0f g (50 %% infill), links %s' % (R['moving_arm_g'], {l: v['mass_g'] for l, v in info.items()}), flush=True)
    R['holding'] = check_holding(m); print('holding', json.dumps(R['holding']), flush=True)
    R['motion'] = []
    for T in (1.2, 0.8, 0.5):
        r = check_motion(m, T); R['motion'].append(r); print('motion', json.dumps(r), flush=True)
    R['motion_no_feedforward_0.8s'] = check_motion(m, 0.8, ff=False); print('motion no ff', json.dumps(R['motion_no_feedforward_0.8s']), flush=True)
    q_pick, _ = ik(0.12, 0.0, 0.03, 90)
    poses = {'home (90, -90)': [0, d2r(90), d2r(-90), 0, 0, 0], 'straight out': [0, 0, 0, 0, 0, 0],
             'raised (45, -45)': [0, d2r(45), d2r(-45), 0, 0, 0], 'pick 120 mm, z 30, straight down': list(q_pick)}
    R['poweroff'] = {}
    for name, q in poses.items():
        R['poweroff'][name] = {f'friction_{f}x': check_poweroff(m, q, f) for f in (1, 3)}
        print('poweroff', name, R['poweroff'][name], flush=True)
    R['tipping'] = []
    for T in (1.0, 0.8, 0.5):
        r = check_tipping(0.3, T); R['tipping'].append(r); print('tipping', r, flush=True)
    R['pair_fight'] = {f'{c}_counts': round(KP * c * 2 * math.pi / 4096 / 2, 4) for c in (2, 8)}
    R['runtime_s'] = round(time.time() - t0)
    json.dump(R, open(os.path.join(OUT, 'sim_results.json'), 'w'), indent=1, default=float)
    print('done in %d s' % R['runtime_s'])
