"""The arm picks up a 30 mm solid PLA cube and puts it down somewhere else, with real contact: the cube is a
free body and only friction at the two finger pads holds it up (nothing attaches it to the gripper).
Servos: the same P-D / voltage / back-EMF model as check_motion, gravity feed-forward from a separate
arm-only model that only knows about the cube once the gripper has closed on it.

Writes results_grasp.json (what happened) and ../build-guide/grasp_anim.json (frames for the 3D page)."""
import math, json, os, sys
import numpy as np
import mujoco
from servo import *
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
from params import FOOT_LIFT, PLA_DENSITY, PIVOT_L, PAD, TCP_X
import assembly as A
import parts as P
import check_motion as CM

CUBE = 0.030                                   # m, edge
CUBE_G = PLA_DENSITY * 27000.0                 # solid PLA, 27 cc (density in g/mm^3)
PICK = (0.130, 0.075)
PLACE = (0.125, -0.085)
MID = (0.150, -0.005)                          # carried over this point, higher up
LIFT = FOOT_LIFT / 1000.0                       # the base stands on the 1 mm foam tape pads; the table is z = 0
BETA = math.degrees(P.pad_beta())               # pads square to each other (30 mm apart)
SQUEEZE_DEG = 3.0                               # gripper told to close this far past touching the cube
TIP_ABOVE_TABLE = 0.006                         # fingertips this far above the table when gripping
OPEN = 25.0
FPS = 30
NPAIR = np.array([1, 2, 2, 1, 1, 1])
MESH = A.load_meshes()


def tip_minus_tcp():
    """How far the fingertip sticks out past the TCP along the tool axis at the gripping angle (m)."""
    px, py = PIVOT_L
    b = math.radians(BETA)
    tx, ty = PAD['tip_x'] - px, -py
    return (px + tx * math.cos(b) + ty * math.sin(b) - TCP_X) / 1000.0


def model_xml(pad_mu):
    xml = open(os.path.join(HERE, 'arm.xml')).read()
    xml = xml.replace('<body name="base" pos="0 0 0">', f'<body name="base" pos="0 0 {LIFT:.4f}">', 1)
    xml = xml.replace('integrator="implicitfast"/>', 'integrator="implicitfast" cone="elliptic" impratio="10"/>', 1)
    xml = xml.replace(f'friction="{0.35} 0.005 0.0001"', f'friction="{pad_mu} 0.005 0.0001"')
    h = CUBE / 2
    cube = (f'<body name="cube" pos="{PICK[0]} {PICK[1]} {h + 0.0002:.4f}"><freejoint name="cube_free"/>'
            f'<geom name="cube" type="box" size="{h} {h} {h}" mass="{CUBE_G / 1000:.4f}" rgba="0.2 0.5 0.95 1" '
            f'friction="{pad_mu} 0.005 0.0001" condim="4" contype="1" conaffinity="3" solref="0.004 1" solimp="0.95 0.99 0.0005"/></body>')
    # MuJoCo uses the larger friction of the two geoms in a contact: the cube carries the pad value too
    # (cube on the table then still gets the table's 0.6)
    xml = xml.replace('</worldbody>', cube + '\n  </worldbody>', 1)
    return xml


def lowest_point_mm(q):
    return CM.lowest_point_mm(q) + FOOT_LIFT


def waypoints():
    """(name, q[6] rad, seconds, held cube?) in order. TCP heights are table heights."""
    home = np.radians([0, 90, -90, 0, 0, OPEN])
    z_grip = TIP_ABOVE_TABLE + tip_minus_tcp()
    wp = [('home', home, 0.6, False)]
    def at(name, xy, z, jaw, T, held, pitch=90):
        q, ok, why = ik_planar(xy[0], xy[1], z - LIFT, pitch)
        assert ok, (name, why)
        q = np.array(q); q[5] = math.radians(jaw)
        wp.append((name, q, T, held))
    G = BETA - SQUEEZE_DEG
    at('above the cube', PICK, 0.060, OPEN, 1.2, False)
    at('down to the cube', PICK, z_grip, OPEN, 0.8, False)
    at('close the fingers', PICK, z_grip, G, 0.6, True)
    at('lift', PICK, 0.060, G, 0.7, True)
    at('carry', MID, 0.085, G, 0.8, True, pitch=78)
    at('over the drop spot', PLACE, 0.055, G, 0.8, True)
    at('set it down', PLACE, z_grip + 0.001, G, 0.8, True)
    at('open the fingers', PLACE, z_grip + 0.001, OPEN, 0.5, False)
    at('back off', PLACE, 0.055, OPEN, 0.6, False)
    wp.append(('home', home, 1.2, False))
    return wp


def run(pad_mu=0.35, speed=1.0, record=True):
    m = mujoco.MjModel.from_xml_string(model_xml(pad_mu).replace('meshdir="meshes"', f'meshdir="{os.path.join(HERE, "meshes")}"'))
    set_payload(m, 0.0)                         # the cube is a real body here, not a lumped payload
    d = mujoco.MjData(m)
    mff = load(False, 0.0, 0.5); dff = mujoco.MjData(mff)   # what the controller believes it carries
    qa, da = qadr(m), dadr(m)
    sid = site_id(m)
    cb = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'cube')
    cq = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'cube_free')]
    gcube = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'cube')
    pads = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n) for n in ('pad_jaw', 'pad_jaw2')}
    wp = waypoints()
    # square the cube to the pads: read the closing direction (roll y axis) at the gripping pose
    for k, a in enumerate(qa):
        d.qpos[a] = wp[2][1][k]
    mirror_fingers(m, d); mujoco.mj_forward(m, d)
    ydir = d.site_xmat[sid].reshape(3, 3)[:, 1]
    cyaw = math.atan2(ydir[1], ydir[0])
    d.qpos[cq + 3:cq + 7] = [math.cos(cyaw / 2), 0, 0, math.sin(cyaw / 2)]
    for k, a in enumerate(qa):
        d.qpos[a] = wp[0][1][k]
    mirror_fingers(m, d); mujoco.mj_forward(m, d)
    dt = m.opt.timestep; n_hold = int(round(1 / (CM.CTRL_HZ * dt))); n_frame = int(round(1 / (FPS * dt)))
    frames, events = [], []
    st = dict(peak_grip_N=0.0, hold_grip_N=[], slip_mm=0.0, lowest_part_mm=1e9, peak_I=0.0, max_lift_mm=0.0,
              tilt_deg=0.0, rel0=None)
    target = wp[0][1].copy(); cmd = target.copy(); t_all = 0.0
    q_names = ['yaw', 'shoulder', 'elbow', 'wrist_pitch', 'wrist_roll', 'gripper']

    def grip_force():
        f6 = np.zeros(6); tot = 0.0; n = 0
        for i in range(d.ncon):
            c = d.contact[i]
            if {c.geom1, c.geom2} & pads and gcube in (c.geom1, c.geom2):
                mujoco.mj_contactForce(m, d, i, f6); tot += abs(f6[0]); n += 1
        return tot / 2.0, n                      # per pad (two pads squeeze from opposite sides)

    for i in range(1, len(wp)):
        name, q1, T, held = wp[i]; q0 = wp[i - 1][1]; T = T / speed
        set_payload(mff, CUBE_G / 1000 if held else 0.0)
        steps = int((T + 0.15 / speed) / dt)
        events.append(dict(t=round(t_all, 3), step=name))
        for s in range(steps):
            t = s * dt
            if s % n_hold == 0:
                target = CM.min_jerk(q0, q1, T, t)
                cmd = target + gravity_torques(mff, dff, target) / (KP * NPAIR)
            q = np.array([d.qpos[a] for a in qa]); qd = np.array([d.qvel[a] for a in da])
            I = 0.0
            for k in range(8):
                j = ACT_JOINT[k]
                tau = servo_torque(cmd[j], q[j], qd[j], CM.V)
                d.ctrl[k] = tau
                I += supply_current(abs(tau), abs(qd[j]), CM.V)
            st['peak_I'] = max(st['peak_I'], I)
            mujoco.mj_step(m, d); t_all += dt
            if s % 20 == 0:
                st['lowest_part_mm'] = min(st['lowest_part_mm'], lowest_point_mm([d.qpos[a] for a in qa]))
            if s % n_frame == 0 and record:
                fN, _ = grip_force()
                frames.append(dict(t=round(t_all, 3), q=[round(float(d.qpos[a]), 5) for a in qa],
                                   cube=[round(float(v), 5) for v in d.qpos[cq:cq + 7]], grip_N=round(fN, 2)))
            # cube relative to the TCP while it is carried
            if name in ('lift', 'carry', 'over the drop spot'):
                R = d.site_xmat[sid].reshape(3, 3)
                rel = R.T @ (d.xpos[cb] - d.site_xpos[sid])
                if st['rel0'] is None:
                    st['rel0'] = rel.copy()
                st['slip_mm'] = max(st['slip_mm'], float(np.linalg.norm(rel - st['rel0'])) * 1000)
                fN, n = grip_force()
                st['hold_grip_N'].append(fN)
                st['max_lift_mm'] = max(st['max_lift_mm'], (float(d.xpos[cb][2]) - CUBE / 2) * 1000)
                zc = d.xmat[cb].reshape(3, 3)[:, 2]
                st['tilt_deg'] = max(st['tilt_deg'], math.degrees(math.acos(min(1.0, abs(zc[2])))))
            st['peak_grip_N'] = max(st['peak_grip_N'], grip_force()[0])
        if name == 'close the fingers':
            st['jaw_at_grip_deg'] = round(math.degrees(d.qpos[qa[5]]), 2)
        if name == 'set it down':
            st['cube_bottom_before_release_mm'] = round((float(d.xpos[cb][2]) - CUBE / 2) * 1000, 2)
    # settle
    for _ in range(int(0.3 / dt)):
        mujoco.mj_step(m, d)
    pc = d.xpos[cb]
    zc = d.xmat[cb].reshape(3, 3)[:, 2]
    res = dict(pad_friction=pad_mu, speed=speed, cube_g=round(CUBE_G, 1), pick_xy_mm=[v * 1000 for v in PICK],
               place_xy_mm=[v * 1000 for v in PLACE],
               jaw_at_grip_deg=st.get('jaw_at_grip_deg'), jaw_touching_deg=round(BETA, 2),
               grip_force_per_pad_N_while_carried=dict(min=round(min(st['hold_grip_N']), 2), mean=round(float(np.mean(st['hold_grip_N'])), 2)),
               friction_needed_per_pad_N=round(CUBE_G / 1000 * 9.81 / 2 / pad_mu, 2),
               peak_grip_N=round(st['peak_grip_N'], 2), cube_lifted_mm=round(st['max_lift_mm'], 1),
               cube_slip_in_gripper_mm=round(st['slip_mm'], 2), cube_tilt_while_carried_deg=round(st['tilt_deg'], 2),
               cube_bottom_before_release_mm=st.get('cube_bottom_before_release_mm'),
               cube_final_xy_mm=[round(float(v) * 1000, 1) for v in pc[:2]],
               cube_final_error_mm=round(float(np.linalg.norm(pc[:2] - np.array(PLACE))) * 1000, 1),
               cube_final_upright=bool(zc[2] > 0.999 or abs(zc[0]) > 0.999 or abs(zc[1]) > 0.999),
               cube_on_table=bool(abs(pc[2] - CUBE / 2) < 0.002),
               lowest_arm_part_above_table_mm=round(st['lowest_part_mm'], 1), peak_bus_current_A=round(st['peak_I'], 2))
    res['ok'] = bool(res['cube_lifted_mm'] > 60 and res['cube_slip_in_gripper_mm'] < 2 and res['cube_final_error_mm'] < 5
                     and res['cube_on_table'] and res['lowest_arm_part_above_table_mm'] > 2)
    return res, frames, events, cyaw


def interference(frames, every=3, skin=0.3):
    """Does any printed part, servo or screw of the gripper go into the cube (only the pads have collision in the sim)?
    Volume of overlap between the cube and each moving part, worst frame. The cube is shrunk by `skin` mm per side
    so the pads pressing 0.1 mm or so into it (soft contact in the sim) doesn't count."""
    import trimesh
    box = trimesh.creation.box(extents=[CUBE * 1000 - 2 * skin] * 3)
    worst = {}
    for f in frames[::every]:
        T = A.fk(f['q'][:6])
        w, x, y, z = f['cube'][3:]
        Rc = np.zeros(9); mujoco.mju_quat2Mat(Rc, np.array([w, x, y, z])); Rc = Rc.reshape(3, 3)
        Tc = np.eye(4); Tc[:3, :3] = Rc; Tc[:3, 3] = np.array(f['cube'][:3]) * 1000 - [0, 0, FOOT_LIFT]   # into the base frame
        cbox = box.copy(); cbox.apply_transform(Tc)
        lo, hi = cbox.bounds
        for n, (l, mm, k) in MESH.items():
            if l not in ('wrist', 'roll', 'jaw', 'jaw2'):
                continue
            v = mm.vertices @ T[l][:3, :3].T + T[l][:3, 3]
            if (v.max(0) < lo).any() or (v.min(0) > hi).any():
                continue
            pm = trimesh.Trimesh(v, mm.faces, process=False)
            try:
                inter = trimesh.boolean.intersection([pm, cbox], engine='manifold')
                vol = float(inter.volume) if inter is not None and not inter.is_empty else 0.0
            except Exception:
                vol = float('nan')
            if vol > worst.get(n, (0, None))[0]:
                worst[n] = (round(vol, 1), f['t'])
    return {n: dict(overlap_mm3=v, at_s=t) for n, (v, t) in worst.items()}


if __name__ == '__main__':
    out = {}
    res, frames, events, cyaw = run(0.35, 1.0)
    out['nominal'] = res
    print(json.dumps(res, indent=1), flush=True)
    out['parts_into_cube'] = interference(frames)
    print('parts into cube:', out['parts_into_cube'], flush=True)
    out['parts_into_cube_no_skin'] = interference(frames, skin=0.0)
    for mu, sp in ((0.25, 1.0), (0.35, 1.6), (0.15, 1.0), (0.08, 1.0), (0.04, 1.0)):
        r, _, _, _ = run(mu, sp, record=False)
        out[f'pad_friction_{mu}_speed_x{sp}'] = r
        print(mu, sp, json.dumps(r), flush=True)
    json.dump(out, open(os.path.join(HERE, 'results_grasp.json'), 'w'), indent=1)
    gd = os.path.join(HERE, '..', 'build-guide'); os.makedirs(gd, exist_ok=True)
    anim = dict(fps=FPS, joints=['j1_yaw', 'j2_shoulder', 'j3_elbow', 'j4_wrist_pitch', 'j5_wrist_roll', 'j6_gripper'],
                units='rad; cube = [x, y, z (m, table at 0), qw, qx, qy, qz]; the arm base stands %.0f mm up on the tape pads' % FOOT_LIFT,
                base_lift_m=LIFT, cube_edge_m=CUBE, cube_g=round(CUBE_G, 1), events=events, frames=frames,
                summary=dict(grip_force_per_pad_N=res['grip_force_per_pad_N_while_carried']['mean'], lifted_mm=res['cube_lifted_mm'],
                             slip_mm=res['cube_slip_in_gripper_mm'], placed_within_mm=res['cube_final_error_mm']))
    json.dump(anim, open(os.path.join(gd, 'grasp_anim.json'), 'w'), separators=(',', ':'))
    print('frames', len(frames))
