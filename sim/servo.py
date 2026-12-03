"""HD1910M servo + arm helpers for the MuJoCo model."""
import math, os
import numpy as np
import mujoco
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'cad'))
from params import JOINT_LIMITS, TCP_X, ROLL_FACE_X, H_SHOULDER, SH_RATIO, SH_EFF, SH_Q2_TIMING, SH_SERVO_MID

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


# ---- shoulder reduction (cad/params.py: SH_RATIO, SH_EFF, SH_Q2_TIMING, SH_SERVO_MID; read there, never hard-code)
# The shoulder servos turn their own pinion: pinion (= servo) angle theta = -SH_RATIO * (q2 - SH_Q2_TIMING). In MuJoCo the pinion is a driven
# body (joint 'j2_pinion', tied to 'j2_shoulder' by an equality constraint, see build_model.py); the servo motors act on the pinion joint
# (gear = SH_EFF, so joint torque = SH_RATIO * SH_EFF * servo torque), the servo's armature / friction sit on the pinion joint and
# are reflected to the shoulder by the constraint (armature x R^2, friction x R).  All servo position loops run on the SERVO angle.
R_SH = SH_RATIO
T_SH = math.radians(SH_Q2_TIMING)
LASH_DEG = 0.97                 # mesh + Oldham coupler lash, deg at the shoulder, per side (about 1.9 deg total at the joint: tooth backlash 0.35 + two Oldham interfaces at 0.10 mm clearance 1.58; fea/results/sh_misalign.json, v3_reports/fea.md)
TORQUE_LIMIT_SHOULDER_NM = 0.7  # firmware limit per shoulder servo (about 60 % of the 1.18 N m supplier stall; shoulder.md section 5); same number as control/pairing.py SHOULDER_TORQUE_LIMIT_NM
ACT_RATIO = np.array([1, R_SH, R_SH, 1, 1, 1, 1, 1], float)    # servo turns per joint turn, per motor
# joint stiffness (N m/rad of joint error) per KP, for gravity feed-forward: servos in the joint x (ratio^2 x eff at the shoulder), see control/pairing.py gravity_ff


KJ = KP * np.array([1, 2 * R_SH ** 2 * SH_EFF, 2, 1, 1, 1])      # N m/rad at the joint per rad of joint error, per joint (servos in it x ratio^2 x eff at the shoulder)


def pinion_angle(q2):
    """Servo (pinion) angle, rad, for shoulder angle q2 (rad), zero at the timing pose."""
    return -R_SH * (q2 - T_SH)


def shoulder_counts(q2_deg):
    """Nominal servo count for a shoulder angle (both servos mirrored, see control/pairing.py for the per-servo sign)."""
    return SH_SERVO_MID - R_SH * (q2_deg - SH_Q2_TIMING) * COUNTS / 360.0


def load(free_base=False, payload=0.05, infill=0.5, contact='plate'):
    """infill 0.5 = heavy case (arm.xml), 0.3 = light case (arm_i30.xml).
    free_base: the printed base resting on the desk with nothing holding it (contact geoms = a grid of points under the plate;
    set the friction with check_tipping.set_friction). Default fixed base = taped / clamped down hard.
    contact is kept for old callers and ignored: there is only the plate now (no feet).
    The shoulder is geared 2:1 (driven pinion body + motors on the pinion joint); there is no counterbalance spring in v3."""
    suf = '' if infill >= 0.4 else '_i30'
    name = 'arm_free_base' if free_base else 'arm'
    m = mujoco.MjModel.from_xml_path(os.path.join(HERE, name + suf + '.xml'))
    set_payload(m, payload)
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


def servo_torque(target, q, qd, V=6.0, tmax_frac=1.0, limit_Nm=None):
    """Position servo: P-D on its own target, limited by supply voltage and back-EMF. target, q, qd are SERVO-side angle / speed
    (for the shoulder: the pinion angle, rad and rad/s; for every other joint the joint itself). Returns the servo's output torque (N m, servo shaft).
    limit_Nm: firmware torque limit (e.g. TORQUE_LIMIT_SHOULDER_NM)."""
    tau = KP * (target - q) - KV * qd
    hi = KT / RW * (V - KT * qd)
    lo = KT / RW * (-V - KT * qd)
    lim = KT / RW * V * tmax_frac
    if limit_Nm is not None:
        lim = min(lim, limit_Nm)
    return float(np.clip(tau, max(lo, -lim), min(hi, lim)))


def supply_current(tau, qd, V=6.0):
    """Supply current of one servo (A) from its torque and SERVO shaft speed."""
    i_m = tau / KT
    p = tau * qd + i_m * i_m * RW
    return max(p, 0.0) / V + IDLE_A


def joint_torque(j, goal, q, qd, V=6.0, kp_scale=1.0, limit=TORQUE_LIMIT_SHOULDER_NM):
    """One servo's contribution (N m AT THE JOINT) when it is told to aim at joint angle `goal` and the joint is at q (rad) moving at qd (rad/s).
    For code that applies torques with qfrc_applied on the joint (the practice buses) instead of the motors: the shoulder servo (j == 1) sees
    SH_RATIO x the error, is limited at the servo's shaft, and delivers SH_RATIO x SH_EFF x its torque at the arm. kp_scale scales the P gain."""
    if j != 1:
        t = KP * kp_scale * (goal - q) - KV * qd
        return float(np.clip(t, max(KT / RW * (-V - KT * qd), -KT / RW * V), min(KT / RW * (V - KT * qd), KT / RW * V)))
    e, w = R_SH * (goal - q), R_SH * qd
    t = KP * kp_scale * e - KV * w
    lim = min(KT / RW * V, limit if limit else 1e9)
    t = float(np.clip(t, max(KT / RW * (-V - KT * w), -lim), min(KT / RW * (V - KT * w), lim)))
    return R_SH * SH_EFF * t


def pinion_adr(m):
    return (m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'j2_pinion')],
            m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'j2_pinion')])


class ServoBank:
    """The 8 servos of the arm on the MuJoCo model: position loops on the servo angle, supply and back-EMF limits, the firmware torque limit
    of the shoulder servos, optional gear lash, optional per-servo count offsets (pair trim).
      lash_deg > 0: mesh lash as a dead band (backlash operator) of +-lash_deg at the shoulder per side on what each shoulder servo's encoder
        sees: the pinion lags the arm by up to the lash on the side it last drove, so the servo loop sees the arm's angle shifted by up to +-lash.
        It does not model the arm freewheeling inside the gap (the torque is still transmitted), so it is a position-sensing dead band, not an impact model.
      off_counts: 8 values (servo counts, in the joint-positive direction of each motor, as before: the B servo of a pair carries the trim).
    ctrl(m, d, cmd) writes d.ctrl, returns (tau[8] servo N m, I_supply A, saturated[8])."""
    def __init__(self, V=6.0, lash_deg=0.0, off_counts=None, limit_shoulder=TORQUE_LIMIT_SHOULDER_NM):
        self.V = V; self.lash = math.radians(lash_deg)
        self.off = np.zeros(8) if off_counts is None else np.asarray(off_counts, float) * 2 * math.pi / COUNTS
        self.limit = [None, limit_shoulder, limit_shoulder, None, None, None, None, None]
        self.s = None

    def ctrl(self, m, d, cmd, qa=None, da=None):
        qa = qa if qa is not None else qadr(m); da = da if da is not None else dadr(m)
        qp, dp = pinion_adr(m)
        q = np.array([d.qpos[a] for a in qa]); qd = np.array([d.qvel[a] for a in da])
        tau = np.zeros(8); sat = np.zeros(8, bool); I = 0.0
        if self.s is None:
            self.s = [q[1], q[1]]
        for k in range(8):
            j = ACT_JOINT[k]
            if j == 1:
                qq = q[1]
                if self.lash > 0:                       # backlash operator on the arm angle seen by the pinion (joint rad)
                    s = self.s[k - 1]
                    if qq - s > self.lash: s = qq - self.lash
                    elif qq - s < -self.lash: s = qq + self.lash
                    self.s[k - 1] = s; qq = s
                th = pinion_angle(qq); w = d.qvel[dp]
                tgt = pinion_angle(cmd[1]) + self.off[k]       # trim = counts of the servo itself (half the joint angle)
                lim = self.limit[k]
            else:
                th, w, tgt, lim = q[j], qd[j], cmd[j] + self.off[k], self.limit[k]
            t = servo_torque(tgt, th, w, self.V, 1.0, lim)
            cap = KT / RW * (self.V - KT * w) if t > 0 else -KT / RW * (self.V + KT * w)
            cap = min(abs(cap), KT / RW * self.V, lim if lim else 1e9)
            sat[k] = abs(abs(t) - cap) < 1e-9
            tau[k] = t
            d.ctrl[k] = t
            I += supply_current(abs(t), abs(w), self.V)
        return tau, I, sat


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
    """Make a posed qpos satisfy the model's gear constraints: the right finger copies the left one, and the shoulder pinion
    follows the arm (theta = -SH_RATIO (q2 - SH_Q2_TIMING)). Call it after setting qpos."""
    qp, _ = pinion_adr(m)
    d.qpos[qp] = pinion_angle(d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'j2_shoulder')]])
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
