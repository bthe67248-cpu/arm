"""The policy in numpy. On the UNO Q:  python3 policy.py   (needs only numpy)"""
import os
import time

import numpy as np

z = np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "policy.npz"))
L = [(z[f"net_{k}_weight"].astype(np.float32), z[f"net_{k}_bias"].astype(np.float32)) for k in (0, 2, 4)]


def policy(x):
    for k, (W, b) in enumerate(L):
        x = W @ x + b
        x = np.where(x > 0, x, np.expm1(np.minimum(x, 0))) if k < 2 else np.tanh(x)
    return x


if __name__ == "__main__":
    x = np.sin(np.arange(L[0][0].shape[1])*0.7).astype(np.float32)
    print(*[f"{v:.6f}" for v in policy(x)])
    t = time.perf_counter()
    for _ in range(2000):
        policy(x)
    print(f"{(time.perf_counter() - t)/2000*1e6:.1f} microseconds per decision")
