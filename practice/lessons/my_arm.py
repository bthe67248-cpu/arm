"""The software guide's snippets, set up for YOUR arm instead of the example arm. The snippets are not changed:
import this first and the numbers are replaced.

    from my_arm import ak, jm, a010_to_mm, A010_SETUP
"""
import math
import os
import sys

sys.dont_write_bytecode = True
SNIPPETS = r"C:\dev\arm_check\software-guide\snippets"
sys.path.insert(0, SNIPPETS)
sys.path.insert(0, r"C:\dev\arm_check\control")
import arm_kinematics as ak
import joint_map as jm
import pairing as P

# lengths in meters, heights from the real table (the base stands 1 mm up on the foam tape)
ak.D1, ak.L1, ak.L2, ak.L3 = 0.0875, 0.110, 0.100, 0.125

# servo numbers, directions and limits, taken from pairing.py so they cannot disagree
NAMES = {"yaw": "base_yaw"}


def build_joints():
    joints = {}
    for j, c in P.DEFAULT.items():
        lo, hi = c["limits_deg"]
        servos = []
        geared = j == "shoulder"
        R = P.SHOULDER_RATIO if geared else 1.0         # servo turns per joint turn
        ref = P.SHOULDER_REF_DEG if geared else 0.0     # joint angle at which the servo reads 2048
        for sid, sign in c["motors"]:
            zero = round(2048 - sign*R*ref*4096/360)
            ends = [zero + sign*R*v*4096/360 for v in (lo, hi)]
            servos.append(jm.ServoCfg(sid, sign, zero, max(0, math.ceil(min(ends))), min(4095, math.floor(max(ends))), ratio=R))
        joints[NAMES.get(j, j)] = servos
    return joints


jm.JOINTS.clear()
jm.JOINTS.update(build_joints())

LIMITS = {NAMES.get(j, j): tuple(math.radians(v) for v in c["limits_deg"]) for j, c in P.DEFAULT.items()}


def solve(x, y, z, pitch_down_deg):
    """Table position in mm and how far the gripper points down, to the four joint angles in degrees.
    None if it cannot reach or a joint limit is in the way. (The guide's own ik() does not check limits.)"""
    q = ak.ik(x/1000, y/1000, z/1000, -math.radians(pitch_down_deg))
    if q is None:
        return None
    for v, name in zip(q, ("base_yaw", "shoulder", "elbow", "wrist_pitch")):
        lo, hi = LIMITS[name]
        if not lo - 1e-9 <= v <= hi + 1e-9:
            return None
    return [math.degrees(v) for v in q]


# the A010 must be told UNIT=2, or it cannot see the table 429 mm away in useful steps
A010_SETUP = ("AT+BINN=1", "AT+UNIT=2", "AT+FPS=10", "AT+DISP=3")


def a010_to_mm(raw):
    return raw.astype(float)*2
