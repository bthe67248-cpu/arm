"""Step 1: a three-link arm in MuJoCo's own language (MJCF), checked against your FK."""
import math
import random

import mujoco
from arm_math import fk, LIMITS

XML = """
<mujoco>
  <worldbody>
    <body name="yaw">
      <joint name="yaw" axis="0 0 1"/>
      <geom type="cylinder" size="0.02 0.04" pos="0 0 0.04" mass="0.1"/>
      <body name="upper" pos="0 0 0.0905">
        <joint name="shoulder" axis="0 -1 0"/>
        <geom type="capsule" fromto="0 0 0 0.110 0 0" size="0.01" mass="0.1002"/>
        <body name="fore" pos="0.110 0 0">
          <joint name="elbow" axis="0 -1 0"/>
          <geom type="capsule" fromto="0 0 0 0.100 0 0" size="0.01" mass="0.0734"/>
          <body name="tool" pos="0.100 0 0">
            <joint name="wrist" axis="0 -1 0"/>
            <geom type="capsule" fromto="0 0 0 0.125 0 0" size="0.01" mass="0.1349"/>
            <site name="tcp" pos="0.125 0 0"/>
          </body>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>
"""
m = mujoco.MjModel.from_xml_string(XML)      # the model: things that never change
d = mujoco.MjData(m)                         # the data: the arm's state right now
random.seed(1)
worst = 0
for i in range(2000):
    q = [random.uniform(*LIMITS[n]) for n in LIMITS]
    d.qpos[:] = [math.radians(a) for a in q]
    mujoco.mj_forward(m, d)
    worst = max(worst, math.dist(d.site("tcp").xpos*1000, fk(*q)))
print(f"2000 random poses, worst difference from your fk: {worst:.1e} mm")

d.qpos[:] = 0
mujoco.mj_forward(m, d)
print("straight out:", (d.site("tcp").xpos*1000).round(3))
