"""Finds Duet's files in Desktop/arm. Only reads them: nothing is written there."""
import math
import os
import sys

sys.dont_write_bytecode = True                  # leave no __pycache__ folders in Desktop/arm
HERE = os.path.dirname(os.path.abspath(__file__))
ARM = os.path.abspath(os.path.join(HERE, "..", "..", "arm"))
if os.path.isdir(os.path.join(HERE, "..", "..", "sim")):     # inside the repo itself (practice/ next to sim/)
    ARM = os.path.abspath(os.path.join(HERE, "..", ".."))
V4 = os.path.join(ARM, "cad_v4")
MODEL = "v4" if os.path.isdir(V4) and os.environ.get("ARM_MODEL", "v4") != "v3" else "v3"
for sub in ("cad", "sim", "control"):
    sys.path.insert(0, os.path.join(ARM, sub))

import numpy as np
import mujoco
import servo as S                               # Duet's servo model and IK
SIM_XML, SIM_MESHES = os.path.join(ARM, "sim", "arm.xml"), os.path.join(ARM, "sim", "meshes")
if MODEL == "v4":                               # the v4 beam arm (cad_v4/v4_profile.py): same names, v4 links
    sys.path.insert(0, V4)
    import v4_profile
    v4_profile.apply(S)
    SIM_XML, SIM_MESHES = v4_profile.XML, os.path.join(os.path.dirname(v4_profile.XML), "meshes")

LIFT = 1.0                                      # mm, foam tape under the base: Duet's model measures from under the base


def set_pose(m, d, q):
    """Put all six joints at q (radians), then let MuJoCo work out where everything is."""
    d.qpos[:] = 0
    d.qvel[:] = 0
    for a, v in zip(S.qadr(m), q):
        d.qpos[a] = v
    S.mirror_fingers(m, d)
    mujoco.mj_forward(m, d)


def tcp_mm(m, d):
    """Grip point in mm above the real table."""
    return d.site_xpos[S.site_id(m)]*1000 + [0, 0, LIFT]
