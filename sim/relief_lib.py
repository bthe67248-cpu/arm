"""Shared helpers for the servo-relief study (sensitivity, shoulder spring, elbow spring).

Everything is static (gravity only, yaw = 0, the planar arm).  Spring = MuJoCo spatial tendon built with MjSpec on top of
the unchanged arm.xml, so build_model.py and the default outputs are untouched.

Spring law used everywhere:  F(L) = F_base + k * L   (N, L in mm between the two pin centres or, for a cord over a pulley,
the cord path length from the pulley tangent to the arm pin).  A real extension spring with free length (hook to hook, inner)
Lf, rate k and initial tension F0 follows  F = F0 + k (L - Lf)  for L >= Lf, so  F_base = F0 - k Lf  for a direct spring.
A cord/pulley mount adds a free constant c:  F = F0 + k (L + c - Lf),  F_base = F0 - k (Lf - c).
"""
import math, os, sys
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from servo import *          # noqa  (load, set_payload, gravity_torques, qadr, dadr, ...)
from servo import H_SH
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
from params import H_SHOULDER, L2, L3, JOINT_LIMITS

G = 9.81
NS = np.array([1, 2, 2, 1, 1, 1])
LIM_6V, LIM_72V, LIM_74V = 0.294, 0.294 + (0.363 - 0.294) * 1.2 / 1.4, 0.363   # rated torque per servo (N m); 7.2 V interpolated

# whole-range grid, same as check_torque.py
Q2 = np.radians(np.arange(-15, 101, 5))
Q3 = np.radians(np.arange(JOINT_LIMITS['fore'][0], JOINT_LIMITS['fore'][1] + 1, 4))
Q4 = np.radians(np.arange(-90, 106, 15))


class Arm:
    """MuJoCo arm, optionally with the shoulder spring.  spring = dict(A=(x, z) mm in the shoulder frame (x forward, z up from
    the shoulder axis, fixed to the turntable), B=(x, z) mm in the upper-arm frame, k=N/mm, F_base=N, y=0.0 mm)."""

    def __init__(self, spring=None, payload=0.0, infill=0.5, extra_mass=None):
        suf = '' if infill >= 0.4 else '_i30'
        spec = mujoco.MjSpec.from_file(os.path.join(HERE, 'arm' + suf + '.xml'))      # the model already carries the default spring (sites spA, spB, tendon)
        self.spring = spring
        self.m = spec.compile()
        tid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_TENDON, 'shoulder_spring')
        if spring is None:
            self.m.tendon_stiffness[tid] = 0.0                 # no spring: stiffness 0
        else:                                                  # another spring: move the two sites and rewrite the law
            y = spring.get('y', 0.0) * 1e-3
            sa = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, 'spA'); sb = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, 'spB')
            self.m.site_pos[sa] = [spring['A'][0] * 1e-3, y, H_SHOULDER * 1e-3 + spring['A'][1] * 1e-3]
            self.m.site_pos[sb] = [spring['B'][0] * 1e-3, y, spring['B'][1] * 1e-3]
            self.m.tendon_stiffness[tid] = spring['k'] * 1e3
            self.m.tendon_lengthspring[tid] = [-spring['F_base'] / (spring['k'] * 1e3)] * 2
        for (body, g, x_mm, z_mm) in (extra_mass or []):      # point masses (g) at (x, z) mm of a body frame: tab, spring share
            b = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, body)
            M0, c0 = self.m.body_mass[b], self.m.body_ipos[b].copy()
            dm = g * 1e-3
            self.m.body_ipos[b] = (M0 * c0 + dm * np.array([x_mm * 1e-3, 0.0, z_mm * 1e-3])) / (M0 + dm)
            self.m.body_mass[b] = M0 + dm
        self.d = mujoco.MjData(self.m)
        self.d2 = mujoco.MjData(self.m)
        self.qa, self.da = qadr(self.m), dadr(self.m)
        self.set_payload(payload)
        self.bodies = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, n) for n in ('upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2', 'payload')]

    def set_payload(self, kg):
        set_payload(self.m, kg)
        self.payload = kg

    def tau(self, q):
        """Servo demand (N m, signed, TOTAL per joint) for pose q = [yaw, sh, el, wr, roll, jaw] (rad)."""
        return gravity_torques(self.m, self.d, q)

    def per_servo(self, q):
        return self.tau(q) / NS

    def spring_state(self, q):
        """Pose -> (length mm, force N, force vector on the arm pin (N, x, z), pin position (mm, x, z from shoulder axis), anchor)."""
        d = self.d
        d.qpos[:] = 0
        for k, a in enumerate(self.qa):
            d.qpos[a] = q[k]
        mirror_fingers(self.m, d)
        mujoco.mj_forward(self.m, d)
        sA = d.site_xpos[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, 'spA')] * 1e3
        sB = d.site_xpos[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, 'spB')] * 1e3
        v = sA - sB
        L = float(np.linalg.norm(v))
        F = self.spring['F_base'] + self.spring['k'] * L
        Fv = F * v / L
        o = np.array([0, 0, H_SHOULDER])
        return L, F, np.array([Fv[0], Fv[2]]), np.array([sB[0] - o[0], sB[2] - o[2]]), np.array([sA[0], sA[2] - H_SHOULDER])

    def shoulder_reaction(self, q):
        """Radial force (N) the two shoulder servo shafts together carry: static equilibrium of everything distal to the shoulder
        (weights + spring force on the arm pin).  Returns |F|, (Fx, Fz)."""
        m, d = self.m, self.d
        d.qpos[:] = 0
        for k, a in enumerate(self.qa):
            d.qpos[a] = q[k]
        mirror_fingers(m, d)
        mujoco.mj_forward(m, d)
        M = sum(m.body_mass[b] for b in self.bodies)
        Fz = M * G                       # joint pushes the arm up with the weight of everything distal
        Fx = 0.0
        if self.spring:
            _, _, Fv, _, _ = self.spring_state(q)
            Fx -= Fv[0]; Fz -= Fv[1]
        return math.hypot(Fx, Fz), (Fx, Fz)

    def grid(self, payload, qs=None):
        """per-servo signed demand over the whole grid: array [n2, n3, n4, 4] (yaw, shoulder, elbow, wrist)."""
        self.set_payload(payload)
        out = np.zeros((len(Q2), len(Q3), len(Q4), 4))
        for i, a in enumerate(Q2):
            for j, b in enumerate(Q3):
                for k, c in enumerate(Q4):
                    out[i, j, k] = self.per_servo([0, a, b, c, 0, 0])[:4]
        return out


def spring_from_hw(A, B, k, F0, Lf, c=0.0):
    """Direct (c=0) or cord/pulley (c>0) mount of a real spring -> dict for Arm."""
    return dict(A=A, B=B, k=k, F_base=F0 - k * (Lf - c))


def pick_points():
    """check_torque.py table picks (50 % infill) as (name, q[4] deg) - the 25 mm and 60 mm TCP height rows."""
    import json
    t = json.load(open(os.path.join(HERE, 'results_torque.json')))['infill_50']['table_picking']
    return [(f"z{r['tcp_height_mm']}_r{r['reach_mm']}", r['q_deg']) for r in t if r.get('q_deg')]
