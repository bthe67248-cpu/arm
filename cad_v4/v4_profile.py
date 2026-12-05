"""Makes the v3 practice code (practice/vision_sim, practice/mujoco_lesson) drive the v4 beam arm in simulation.

It changes, in memory only, the modules that describe the arm:
  sim/servo.py      (S)  model file, no pinion, direct-drive shoulder (2 servos, ratio 1), v4 lengths and limits
  control/pairing.py (P) shoulder ratio 1, elbow limits, link lengths and masses for the gravity feed-forward
  arm_math.py            the lessons' IK: shoulder height 90 + 1 mm, links 90 / 90 mm, elbow down to -125, wrist -125 .. 90
Nothing on disk is changed. practice/mujoco_lesson/common.py applies it (set ARM_MODEL=v3 to get v3 back).
"""
import json, math, os
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
XML = os.path.join(HERE, 'out', 'vision', 'arm.xml')
MASSES = os.path.join(HERE, 'out', 'vision', 'link_masses.json')
H4, L2, L3 = 90.0, 90.0, 90.0          # mm, shoulder axis above the base's bottom face, link lengths (cad_v4/v4.py)
LIM = {'yaw': (-115, 115), 'shoulder': (-15, 100), 'elbow': (-125, 20), 'wrist': (-125, 90)}   # wrist: parts touch at -135 and +95 (cad_v4/wrist_range.py)


def apply(S):
    import pairing as P
    import arm_math as AM
    if not os.path.exists(XML):
        raise SystemExit('No v4 vision model yet. Run: python cad_v4/vision_model.py')

    def load(free_base=False, payload=0.05, infill=0.5, contact='plate'):
        if free_base:
            raise NotImplementedError('the v4 vision model has a fixed base only')
        m = mujoco.MjModel.from_xml_path(XML)
        S.set_payload(m, payload)
        return m

    def mirror_fingers(m, d):
        a = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'j6_gripper')]
        b = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'j6_gripper_mirror')]
        d.qpos[b] = d.qpos[a]

    def no_pinion(m):
        raise RuntimeError('v4 has no shoulder pinion (direct drive)')
    S.load, S.mirror_fingers, S.pinion_adr = load, mirror_fingers, no_pinion
    S.R_SH, S.SH_EFF = 1.0, 1.0
    S.ACT_RATIO = np.ones(8)
    S.KJ = S.KP*np.array([1, 2, 2, 1, 1, 1], float)
    S.H_SH, S.L2_, S.L3_ = H4/1000, L2/1000, L3/1000
    S.LIM = {'yaw': LIM['yaw'], 'sh': LIM['shoulder'], 'el': LIM['elbow'], 'wr': LIM['wrist']}
    S.MODEL = 'v4'

    P.SHOULDER_RATIO, P.SHOULDER_EFF, P.SHOULDER_REF_DEG = 1.0, 1.0, 42.5
    P.DEFAULT['shoulder'].update(ratio=1.0, ref_deg=42.5)
    P.DEFAULT['elbow']['limits_deg'] = list(LIM['elbow'])
    P.DEFAULT['wrist_pitch']['limits_deg'] = list(LIM['wrist'])       # the folding wrist (v3: -90 .. 105)
    P.L2, P.L3, P.H_SH = L2/1000, L3/1000, H4/1000
    masses = json.load(open(MASSES))['infill_50']
    g0 = P.gravity_ff
    if not getattr(g0, 'v4', False):
        def gravity_ff(q_deg, payload_kg=0.0, masses=masses, k_servo=8.0, ratio=1.0, eff=1.0):
            return g0(q_deg, payload_kg, masses, k_servo, ratio, eff)
        gravity_ff.v4 = True
        P.gravity_ff = gravity_ff

    AM.H, AM.L2, AM.L3 = H4 + 1.0, L2, L3          # + 1 mm of foam tape under the base: heights are from the table
    AM.LIMITS.update(LIM)
    return S
