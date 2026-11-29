"""reach_env.py - a Gymnasium reaching task in MuJoCo, for learning RL.

The policy nudges joint targets; reward is minus the distance from the gripper
tip to a red target. Randomizing servo stiffness and delay each episode is the
"domain randomization" that helps a policy survive the jump to the real arm.
"""
from collections import deque
import numpy as np
import mujoco
import gymnasium as gym
from gymnasium import spaces

from arm_kinematics import ik


class ReachEnv(gym.Env):
    def __init__(self, xml="arm_mjcf.xml", randomize=True):
        self.model = mujoco.MjModel.from_xml_path(xml)
        self.data = mujoco.MjData(self.model)
        self.randomize = randomize
        self.kp0 = self.model.actuator_gainprm[:, 0].copy()
        self.kv0 = -self.model.actuator_biasprm[:, 2].copy()
        self.lo, self.hi = self.model.actuator_ctrlrange.T
        self.tip = self.model.site("tip").id
        self.target_site = self.model.site("target").id
        self.frame_skip = 20                    # 20 x 2 ms = 25 Hz policy
        self.max_steps = 100                    # 4 s episodes
        self.action_space = spaces.Box(-1.0, 1.0, (4,), np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf, (18,), np.float32)

    def _obs(self):
        tip = self.data.site_xpos[self.tip]
        # cmd = the joint targets the policy has sent so far. Without it the policy
        # can't tell where its commands are, only where the joints are. (On the real
        # arm your code knows what it sent, even if the servos haven't got it yet.)
        return np.concatenate([self.data.qpos[:4], self.data.qvel[:4], self.cmd,
                               tip, self.target - tip]).astype(np.float32)

    def _sample_target(self):
        while True:                             # keep only points the arm can reach
            r = self.np_random.uniform(0.12, 0.30)
            a = self.np_random.uniform(-1.0, 1.0)
            z = self.np_random.uniform(0.02, 0.20)
            x, y = r * np.cos(a), r * np.sin(a)
            if ik(x, y, z, phi=-np.pi / 2) is not None:
                return np.array([x, y, z])

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[1] = 1.2                 # start bent, not lying flat
        self.data.qpos[2] = -1.8
        self.data.ctrl[:] = self.data.qpos[:5]
        self.cmd = self.data.ctrl[:4].copy()
        mujoco.mj_forward(self.model, self.data)
        self.target = self._sample_target()
        self.model.site_pos[self.target_site] = self.target
        s = self.np_random.uniform(0.7, 1.3) if self.randomize else 1.0
        self.model.actuator_gainprm[:, 0] = self.kp0 * s      # position actuator:
        self.model.actuator_biasprm[:, 1] = -self.kp0 * s     #   force = kp*(ctrl-q) - kv*qdot
        self.model.actuator_biasprm[:, 2] = -self.kv0 * s
        delay = int(self.np_random.integers(0, 3)) if self.randomize else 0
        self.pending = deque([self.cmd.copy()] * delay)
        self.steps = 0
        return self._obs(), {}

    def step(self, action):
        action = np.clip(action, -1, 1)
        self.cmd = np.clip(self.cmd + 0.05 * action, self.lo[:4], self.hi[:4])
        self.pending.append(self.cmd.copy())     # the servos get it 0-2 steps late
        self.data.ctrl[:4] = self.pending.popleft()
        mujoco.mj_step(self.model, self.data, nstep=self.frame_skip)
        self.steps += 1
        dist = float(np.linalg.norm(self.target - self.data.site_xpos[self.tip]))
        reward = -dist - 0.01 * float(np.sum(action**2)) + (1.0 if dist < 0.01 else 0.0)
        truncated = self.steps >= self.max_steps
        return self._obs(), reward, False, truncated, {"distance": dist}
