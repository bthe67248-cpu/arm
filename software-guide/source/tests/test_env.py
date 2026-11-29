import sys, os
sys.path.insert(0, '/home/user/guide/snippets'); os.chdir('/home/user/guide/snippets')
import numpy as np, mujoco
import arm_kinematics as ak
from reach_env import ReachEnv
from gymnasium.utils.env_checker import check_env
env = ReachEnv()
check_env(env, skip_render_check=True)
print('check_env OK')
# MJCF tip matches FK
m, d = env.model, env.data
rng = np.random.default_rng(0)
for _ in range(100):
    q = rng.uniform(-1.5, 1.5, 5); d.qpos[:5] = q; mujoco.mj_kinematics(m, d)
    assert np.allclose(d.site_xpos[env.tip], ak.fk(q)[0], atol=1e-9)
print('MJCF tip == FK')
# Scripted policy: steer joint targets toward analytic IK solution -> should reach
succ = []
env2 = ReachEnv(randomize=True)
for ep in range(20):
    obs, _ = env2.reset(seed=ep)
    qstar = ak.ik(*env2.target, phi=-np.pi/2)
    for _ in range(100):
        a = np.clip((qstar - env2.cmd) / 0.05, -1, 1)
        obs, r, term, trunc, info = env2.step(a)
    succ.append(info['distance'])
print('scripted reach final dist mean %.4f max %.4f' % (np.mean(succ), np.max(succ)))
assert np.max(succ) < 0.03   # some gravity sag with soft servos is expected
