"""Shared helpers for the servo-relief study (sensitivity, measures; the v2 spring studies are gone with the spring).

Everything is static (gravity only, yaw = 0, the planar arm).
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
    """MuJoCo arm (v3: geared shoulder, no counterbalance spring).  tau() is the TOTAL joint torque, per_servo() divides by NS
    (servo.py: 2 servos x ratio x efficiency at the shoulder)."""

    def __init__(self, spring=None, payload=0.0, infill=0.5, extra_mass=None):
        assert spring is None, 'v3 has no shoulder spring'
        suf = '' if infill >= 0.4 else '_i30'
        spec = mujoco.MjSpec.from_file(os.path.join(HERE, 'arm' + suf + '.xml'))
        self.m = spec.compile()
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

    def grid(self, payload, qs=None):
        """per-servo signed demand over the whole grid: array [n2, n3, n4, 4] (yaw, shoulder, elbow, wrist)."""
        self.set_payload(payload)
        out = np.zeros((len(Q2), len(Q3), len(Q4), 4))
        for i, a in enumerate(Q2):
            for j, b in enumerate(Q3):
                for k, c in enumerate(Q4):
                    out[i, j, k] = self.per_servo([0, a, b, c, 0, 0])[:4]
        return out


def pick_points():
    """check_torque.py table picks (50 % infill) as (name, q[4] deg) - the 25 mm and 60 mm TCP height rows."""
    import json
    t = json.load(open(os.path.join(HERE, 'results_torque.json')))['infill_50']['table_picking']
    return [(f"z{r['tcp_height_mm']}_r{r['reach_mm']}", r['q_deg']) for r in t if r.get('q_deg')]
