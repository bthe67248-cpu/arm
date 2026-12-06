"""Keep improving on the GPU, starting from the policies that work. New names: the old policies are never overwritten.

    python -B train_more.py grab3 55 seed=41 name=grab3_a
    python -B train_more.py place2 12 seed=42 name=place2_a
"""
import os
import sys
import threading
import time

import numpy as np
import torch

import ppo
import skills2
import skills3

START = dict(grab3="grab2", place2="place", grab4="grab3_a", grab5="grab4_a")


def widen(name, env):
    """The old policy with room for new inputs (weight 0, so at first it acts exactly as before)."""
    z = dict(np.load(os.path.join(ppo.OUT, name + ".npz")))
    old = z["net_0_weight"]
    one = old.shape[1]//env.STACK
    new = np.zeros((old.shape[0], env.OBS), np.float32)
    for k in range(env.STACK):
        new[:, k*env.ONE:k*env.ONE + one] = old[:, k*one:(k + 1)*one]
    z["net_0_weight"] = new
    np.savez(os.path.join(ppo.OUT, f"_start_{env.__name__}.npz"), **z)
    return f"_start_{env.__name__}"


@torch.no_grad()
def score(pi, env_cls, dev, n=4000, seed=99):
    """Same numbers as ppo.score, with sums only: picking rows out (a[k]) makes the GPU stop and wait."""
    env = env_cls(n, dev, seed, easy=0.0)
    alive = torch.ones(n, device=dev)
    res = torch.zeros(5, device=dev)
    for _ in range(env.STEPS + 2):
        _, d, (won, hit, late, a, b) = env.step(pi(env.obs()))
        w = won.float()*alive
        res += torch.stack([w.sum(), (hit.float()*alive).sum(), (late.float()*alive).sum(), (a*w).sum(), (b*w).sum()])
        alive = alive*(1 - d.float())
    w, h, l, a, b = res.tolist()
    return dict(won=w/n, hit=h/n, late=l/n, a=a/max(w, 1), b=b/max(w, 1))


ppo.score = score
beat = [time.time()]


def watchdog():
    """If nothing is logged for 4 minutes the GPU is stuck: stop, rather than burn at 100 % for hours."""
    while True:
        time.sleep(10)
        if time.time() - beat[0] > 240:
            print("STUCK: the GPU has not answered for 4 minutes. Stopping. The best policy so far is saved.", flush=True)
            os._exit(3)


if __name__ == "__main__":
    skill, minutes, kw = sys.argv[1], float(sys.argv[2]), dict(name=sys.argv[1] + "_a", seed=1, lr=0.0005)
    for a in sys.argv[3:]:
        k, v = a.split("=")
        kw[k] = v if k in ("name", "resume", "start") else int(v) if k in ("seed", "n", "horizon") else float(v)
    if kw["name"] in ("grab2", "place", "g12", "grab3_a", "grab4_a"):
        sys.exit("Choose another name: that one is in use.")
    if not torch.cuda.is_available():
        sys.exit("This Python cannot see the GPU. Use the Unsloth Studio one at the top of this file.")
    env = {**skills2.ALL, **skills3.ALL}[skill]
    start = kw.pop("resume", "") or widen(kw.pop("start", START[skill]), env)     # start=grab2_640 to begin from another policy
    pi = ppo.Policy(env.OBS, env.ACT).to("cuda")
    z = np.load(os.path.join(ppo.OUT, start + ".npz"))
    pi.load_state_dict({k: torch.tensor(z[k.replace(".", "_")]) for k in pi.state_dict()})

    def say(s):
        beat[0] = time.time()
        print(s, flush=True)
    threading.Thread(target=watchdog, daemon=True).start()
    s = ppo.score(pi, env, "cuda", n=8000)
    say(f"before: the old policy in the harder world: {100*s['won']:.1f} % (hit {100*s['hit']:.1f} %, {env.NUMS[0]} {s['a']:.2f}, {env.NUMS[1]} {s['b']:.2f})")
    best = ppo.train(env, "cuda", minutes, resume=start, log=say, **kw)
    z = np.load(os.path.join(ppo.OUT, kw["name"] + ".npz"))      # the kept one was the best of many tries on the same tables: score it on new ones
    pi.load_state_dict({k: torch.tensor(z[k.replace(".", "_")]) for k in pi.state_dict()})
    f = [ppo.score(pi, env, "cuda", n=20000, seed=s) for s in (1001, 1002, 1003)]
    say(f"[{kw['name']}] on 60000 NEW tables: {100*np.mean([s['won'] for s in f]):.2f} %, {env.NUMS[0]} {np.mean([s['a'] for s in f]):.2f}")
    say(f"[{kw['name']}] best {100*best:.1f} %")
