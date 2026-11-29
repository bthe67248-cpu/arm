import sys, math
sys.path.insert(0, '/home/user/guide/snippets')
import numpy as np, yourdfpy
import arm_kinematics as ak
u = yourdfpy.URDF.load('/home/user/guide/build/arm_mock.urdf')
print('actuated:', u.actuated_joint_names)
rng = np.random.default_rng(1)
for _ in range(300):
    q = rng.uniform(-1.5, 1.5, 6)
    cfg = dict(zip(['base_yaw','shoulder','elbow','wrist_pitch','wrist_roll','gripper'], q))
    u.update_cfg(cfg)
    T = u.get_transform('tool0', 'world')
    p, phi = ak.fk(q[:5])
    assert np.allclose(T[:3,3], p, atol=1e-9), (T[:3,3], p, q)
print('URDF tool0 FK == arm_kinematics.fk')
import mujoco
m = mujoco.MjModel.from_xml_path('/home/user/guide/build/arm_mock.urdf')
print('mujoco loaded: nq', m.nq, 'nbody', m.nbody, [m.joint(i).name for i in range(m.njnt)])
