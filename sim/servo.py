"""HD1910M servo + arm helpers for the MuJoCo model."""
import math, os
import numpy as np
import mujoco
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'cad'))
from params import JOINT_LIMITS, TCP_X, ROLL_FACE_X, spring_setup, H_SHOULDER

HERE = os.path.dirname(os.path.abspath(__file__))
# bench fit at 6.0 V (duck-servos/sim-6-20): kp, kv, friction, armature; BAM motor constants
KP, KV = 8.0, 0.13
KT, RW = 0.624, 4.91          # N m/A (output side), ohm
RATED = {6.0: 0.294, 7.4: 0.363}          # supplier "rated" (continuous) torque, N m
STALL_SUPPLIER = {6.0: 1.18, 7.4: 1.47}
STALL_BAM = {6.0: 0.74, 7.4: 0.91}
IDLE_A = 0.03
COUNTS = 4096
JOINTS = ['j1_yaw', 'j2_shoulder', 'j3_elbow', 'j4_wrist_pitch', 'j5_wrist_roll', 'j6_gripper']
ACTS = ['j1_yaw', 'j2_shoulder_A', 'j2_shoulder_B', 'j3_elbow_A', 'j3_elbow_B', 'j4_wrist_pitch', 'j5_wrist_roll', 'j6_gripper']
ACT_JOINT = [0, 1, 1, 2, 2, 3, 4, 5]


def set_spring(m, on=True):
    """Switch the shoulder counterbalance spring (tendon 'shoulder_spring', in every model) on or off at run time.
    Off = stiffness 0, so it contributes no force at all; used for the before/after comparisons."""
    t = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TENDON, 'shoulder_spring')
    m.tendon_stiffness[t] = spring_setup()['k'] * 1e3 if on else 0.0
    return m


def load(free_base=False, payload=0.05, infill=0.5, contact='plate', spring=True):
    """infill 0.5 = heavy case (arm.xml), 0.3 = light case (arm_i30.xml).
    free_base: the printed base resting on the desk with nothing holding it (contact geoms = a grid of points under the plate;
    set the friction with check_tipping.set_friction). Default fixed base = taped / clamped down hard.
    contact is kept for old callers and ignored: there is only the plate now (the rubber feet are gone).
    spring: the shoulder counterbalance spring is part of every model (spatial tendon, F = F_base + k L, see cad/params.py SPRING);
    spring=False switches it off (stiffness 0) for before/after comparisons. gravity_torques() includes it (mj_inverse counts the passive tendon force)."""
    suf = '' if infill >= 0.4 else '_i30'
    name = 'arm_free_base' if free_base else 'arm'
    m = mujoco.MjModel.from_xml_path(os.path.join(HERE, name + suf + '.xml'))
    set_payload(m, payload)
    if not spring:
        set_spring(m, False)
    return m


def set_payload(m, kg):
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'payload')
    if abs(m.body_mass[bid] - max(kg, 1e-6)) > 1e-9:
        m.body_mass[bid] = max(kg, 1e-6)
        mujoco.mj_setConst(m, mujoco.MjData(m))   # MuJoCo derives constraint scaling from the masses


def qadr(m):
    return [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in JOINTS]


def dadr(m):
    return [m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in JOINTS]


def servo_torque(target, q, qd, V=6.0, tmax_frac=1.0):
    """Position servo: P-D on its own target, limited by supply voltage and back-EMF."""
    tau = KP * (target - q) - KV * qd
    hi = KT / RW * (V - KT * qd)
    lo = KT / RW * (-V - KT * qd)
    lim = KT / RW * V * tmax_frac
    return float(np.clip(tau, max(lo, -lim), min(hi, lim)))


def supply_current(tau, qd, V=6.0):
    i_m = tau / KT
    p = tau * qd + i_m * i_m * RW
    return max(p, 0.0) / V + IDLE_A


def gravity_torques(m, d, q):
    qa = qadr(m); da = dadr(m)
    d.qpos[:] = 0
    for k, a in enumerate(qa):
        d.qpos[a] = q[k]
    mirror_fingers(m, d)
    d.qvel[:] = 0; d.qacc[:] = 0
    mujoco.mj_inverse(m, d)
    return np.array([d.qfrc_inverse[a] for a in da])


def mirror_fingers(m, d):
    """The right finger is geared to the left one (same angle): copy it so static poses satisfy the gear constraint."""
    a = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'j6_gripper')]
    b = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'j6_gripper_mirror')]
    d.qpos[b] = d.qpos[a]


def site_id(m, name='tcp'):
    return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, name)


def ik_topdown(m, d, p_target, q0=None, iters=300, roll_align=True):
    """Damped least squares: TCP to p_target (m), tool x-axis pointing straight down."""
    qa = qadr(m); da = dadr(m)
    q = np.array(q0 if q0 is not None else [0, math.radians(60), math.radians(-90), math.radians(-60), 0, 0], float)
    sid = site_id(m)
    lo = np.array([m.jnt_range[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)][0] for j in JOINTS])
    hi = np.array([m.jnt_range[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)][1] for j in JOINTS])
    jp = np.zeros((3, m.nv)); jr = np.zeros((3, m.nv))
    for it in range(iters):
        for k, a in enumerate(qa):
            d.qpos[a] = q[k]
        mirror_fingers(m, d)
        mujoco.mj_forward(m, d)
        p = d.site_xpos[sid].copy(); R = d.site_xmat[sid].reshape(3, 3)
        ax = R[:, 0]
        e_p = np.asarray(p_target) - p
        e_r = np.cross(ax, np.array([0, 0, -1.0]))
        mujoco.mj_jacSite(m, d, jp, jr, sid)
        J = np.vstack([jp[:, da[:5]], 0.05 * jr[:, da[:5]]])
        e = np.concatenate([e_p, 0.05 * e_r])
        lam = 1e-4
        dq = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), e)
        q[:5] = np.clip(q[:5] + np.clip(dq, -0.2, 0.2), lo[:5], hi[:5])
        if np.linalg.norm(e_p) < 2e-4 and np.linalg.norm(e_r) < 2e-3:
            break
    if roll_align:
        q[4] = float(np.clip(roll_for_yaw(q[0]), lo[4], hi[4]))   # keep the jaws' closing direction square to the table x axis
    for k, a in enumerate(qa):
        d.qpos[a] = q[k]
    mirror_fingers(m, d)
    mujoco.mj_forward(m, d)
    ok = np.linalg.norm(np.asarray(p_target) - d.site_xpos[sid]) < 1e-3 and np.linalg.norm(np.cross(d.site_xmat[sid].reshape(3, 3)[:, 0], [0, 0, -1])) < 0.02
    return q, ok


# ---- analytic IK (the arm is planar after yaw) ----
H_SH, L2_, L3_ = 0.0865, 0.110, 0.100                   # shoulder height, links (m)
L_TOOL = (ROLL_FACE_X + TCP_X) / 1000.0                 # wrist-pitch axis -> roll horn face -> TCP (m)
LIM = {'yaw': JOINT_LIMITS['yaw'], 'sh': JOINT_LIMITS['upper'], 'el': JOINT_LIMITS['fore'], 'wr': JOINT_LIMITS['wrist']}


def roll_for_yaw(yaw, extra=0.0):
    """Roll that keeps the jaws square to the table x axis: +yaw (checked in MuJoCo), plus any extra
    object yaw, wrapped to +-90 deg because the parallel gripper is symmetric under a half turn."""
    a = yaw + extra
    return (a + math.pi / 2) % math.pi - math.pi / 2


def ik_planar(x, y, z, pitch_deg, elbow_up=True):
    """TCP at (x, y, z) m, tool axis pitched pitch_deg below horizontal (90 = straight down).
    Joint zero = arm straight out along +x; positive shoulder/elbow/wrist = tip up.
    Returns (q[6] rad, ok, reason). Roll is set by roll_for_yaw so the jaws close square to the table axes."""
    yaw = math.atan2(y, x); r = math.hypot(x, y)
    a3 = -math.radians(pitch_deg)
    wr_ = r - L_TOOL * math.cos(a3); wz = z - L_TOOL * math.sin(a3) - H_SH
    dd = math.hypot(wr_, wz)
    c3 = (dd * dd - L2_ * L2_ - L3_ * L3_) / (2 * L2_ * L3_)
    if abs(c3) > 1:
        return None, False, 'out of reach'
    q3 = -math.acos(c3) if elbow_up else math.acos(c3)
    q2 = math.atan2(wz, wr_) - math.atan2(L3_ * math.sin(q3), L2_ + L3_ * math.cos(q3))
    q4 = a3 - q2 - q3
    q = [yaw, q2, q3, q4, roll_for_yaw(yaw), 0.0]
    deg = [math.degrees(v) for v in q]
    for v, k in zip(deg[:4], ('yaw', 'sh', 'el', 'wr')):
        if not (LIM[k][0] - 1e-6 <= v <= LIM[k][1] + 1e-6):
            return q, False, f'{k} limit ({v:.0f} deg)'
    return q, True, 'ok'
