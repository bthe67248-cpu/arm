"""mujoco_demo.py - send IK targets to the simulated arm and see how close it gets.

pip install mujoco numpy
python mujoco_demo.py            # prints errors
python mujoco_demo.py --view     # also opens the 3D viewer (needs a display)
"""
import sys
import time
import numpy as np
import mujoco
from arm_kinematics import ik

model = mujoco.MjModel.from_xml_path("arm_mjcf.xml")
data = mujoco.MjData(model)
tip = model.site("tip").id
targets = [(0.20, 0.05, 0.05), (0.15, -0.10, 0.12), (0.22, 0.0, 0.15), (0.35, 0.0, 0.05)]

viewer = None
if "--view" in sys.argv:
    import mujoco.viewer
    viewer = mujoco.viewer.launch_passive(model, data)

for xyz in targets:
    q = ik(*xyz, phi=-np.pi / 2)                 # gripper pointing down
    if q is None:
        print(f"target {xyz}: out of reach, skipped")
        continue
    data.ctrl[:] = np.append(q, 0.0)             # 4 IK joints + wrist roll
    for _ in range(1000):                        # 1000 x 2 ms = 2 s of sim time
        mujoco.mj_step(model, data)
        if viewer is not None:
            viewer.sync()
            time.sleep(model.opt.timestep)
    err_mm = 1000 * np.linalg.norm(data.site_xpos[tip] - xyz)
    sag_deg = np.degrees(data.ctrl[:4] - data.qpos[:4])
    print(f"target {xyz}: tip error {err_mm:.1f} mm, joint lag (deg) {np.round(sag_deg, 2)}")
