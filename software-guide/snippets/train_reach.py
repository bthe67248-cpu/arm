"""train_reach.py - train a reaching policy with PPO on the CPU.
pip install stable-baselines3 mujoco gymnasium
"""
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from reach_env import ReachEnv

env = make_vec_env(ReachEnv, n_envs=8)
model = PPO("MlpPolicy", env, verbose=1)
model.learn(total_timesteps=1_000_000)    # about 10 minutes on a 4-core CPU
model.save("reach_ppo")

# Try it:
test = ReachEnv(randomize=False)
obs, _ = test.reset(seed=1)
for _ in range(100):
    action, _ = model.predict(obs, deterministic=True)
    obs, reward, terminated, truncated, info = test.step(action)
print("final distance (m):", info["distance"])
