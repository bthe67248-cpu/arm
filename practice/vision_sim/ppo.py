"""PPO on the GPU for any skill in skills.py.

    python -B ppo.py grab2 25 seed=1 name=grab2_a
    skills: grab2 (grab with neighbors), insert (put the screw in the hole by feel), turn (turn it, regripping)
"""
import json
import os
import sys
import time

import numpy as np
import torch
from torch import nn

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "policies")


class Policy(nn.Module):
    def __init__(self, n_in, n_out, width=192, bias=None):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(n_in, width), nn.ELU(), nn.Linear(width, 128), nn.ELU(), nn.Linear(128, n_out))
        nn.init.orthogonal_(self.net[-1].weight, 0.01)
        nn.init.zeros_(self.net[-1].bias)
        for k, v in (bias or {}).items():
            with torch.no_grad():
                self.net[-1].bias[k] = v

    def forward(self, x):
        return torch.tanh(self.net(x))


@torch.no_grad()
def score(pi, env_cls, dev, n=4000, seed=99):
    env = env_cls(n, dev, seed, easy=0.0)
    alive = torch.ones(n, dtype=torch.bool, device=dev)
    res, nums = torch.zeros(3, device=dev), []
    for _ in range(env.STEPS + 2):
        _, d, (won, hit, late, a, b) = env.step(pi(env.obs()))
        res += torch.stack([(x & alive & d).sum() for x in (won, hit, late)])
        k = won & alive
        nums.append(torch.stack([a[k], b[k]], 1))
        alive &= ~d
    nums = torch.cat(nums)
    w, h, l = (res/n).tolist()
    a, b = nums.mean(0).tolist() if len(nums) else (99.0, 99.0)
    return dict(won=w, hit=h, late=l, a=a, b=b)


def save(pi, name, s, steps):
    os.makedirs(OUT, exist_ok=True)
    tmp = os.path.join(OUT, f"_{name}.npz")
    np.savez(tmp, **{k.replace(".", "_"): v.detach().cpu().numpy() for k, v in pi.state_dict().items()})
    os.replace(tmp, os.path.join(OUT, name + ".npz"))
    json.dump(dict(s, decisions=steps), open(os.path.join(OUT, name + ".json"), "w"))


def train(env_cls, dev, minutes, n=16384, seed=0, name="p", horizon=32, lr=0.001, width=192, ent=0.001, epochs=4, parts=8, gamma=0.99, resume="", log=print, **kw):
    torch.manual_seed(seed)
    easy0 = kw.pop("easy", 0.6)                             # (a policy that already works needs less help at the start: easy=0.1)
    env = env_cls(n, dev, seed, easy=easy0, **kw)
    pi = Policy(env.OBS, env.ACT, width, env.BIAS).to(dev)
    if resume:
        z = np.load(os.path.join(OUT, resume + ".npz"))
        pi.load_state_dict({k: torch.tensor(z[k.replace(".", "_")]) for k in pi.state_dict()})
        pi.to(dev)
    vf = nn.Sequential(nn.Linear(env.OBS + env.PRIV, 256), nn.ELU(), nn.Linear(256, 128), nn.ELU(), nn.Linear(128, 1)).to(dev)
    logstd = nn.Parameter(torch.full((env.ACT,), -0.6 if not resume else -1.5, device=dev))
    params = [*pi.parameters(), *vf.parameters(), logstd]
    opt = torch.optim.Adam(params, lr=lr, eps=1e-5)
    start, steps, best, last_log, it = time.time(), 0, -1.0, 0.0, 0
    batch = max(8192, n*horizon//parts)
    while time.time() - start < minutes*60:
        f = (time.time() - start)/(minutes*60)
        for g in opt.param_groups:
            g["lr"] = lr*(1 - 0.9*f)
        env.easy = max(0.05, easy0 - 0.9*f)
        O, T, A, L, R, D, V = [], [], [], [], [], [], []
        with torch.no_grad():
            for _ in range(horizon):
                x, t = env.obs(), env.truth()
                mu, std = pi(x), logstd.exp()
                a = mu + std*torch.randn_like(mu)
                O.append(x); T.append(t); A.append(a)
                L.append((-((a - mu)/std)**2/2 - logstd).sum(1)); V.append(vf(torch.cat([x, t], 1))[:, 0])
                r, d, _ = env.step(a)
                R.append(r); D.append(d.float())
            last, adv, g = vf(torch.cat([env.obs(), env.truth()], 1))[:, 0], [], 0
            for k in reversed(range(horizon)):
                nxt = last if k == horizon - 1 else V[k + 1]
                g = R[k] + gamma*nxt*(1 - D[k]) - V[k] + gamma*0.95*(1 - D[k])*g
                adv.insert(0, g)
            O, T, A, L, V, adv = (torch.cat(z) for z in (O, T, A, L, V, adv))
            ret = adv + V
            adv = (adv - adv.mean())/(adv.std() + 1e-6)
        for _ in range(epochs):
            for idx in torch.randperm(len(O), device=dev).split(batch):
                mu, std = pi(O[idx]), logstd.exp()
                lp = (-((A[idx] - mu)/std)**2/2 - logstd).sum(1)
                ratio = (lp - L[idx]).exp()
                loss = -torch.min(ratio*adv[idx], ratio.clamp(0.8, 1.2)*adv[idx]).mean() \
                    + 0.1*((vf(torch.cat([O[idx], T[idx]], 1))[:, 0] - ret[idx])**2).mean() - ent*logstd.sum()
                opt.zero_grad(set_to_none=True)
                loss.backward()
                nn.utils.clip_grad_norm_([*pi.parameters(), logstd], 1.0)
                nn.utils.clip_grad_norm_(vf.parameters(), 1.0)
                opt.step()
        with torch.no_grad():
            logstd.clamp_(-2.3, 0.0)
        if dev == "cuda":
            torch.cuda.synchronize()                       # wait for the GPU, or minutes of work queue up and the log looks stuck
        it, steps = it + 1, steps + n*horizon
        if time.time() - last_log > 40:
            s = score(pi, env_cls, dev)
            last_log = time.time()
            q = s["won"] - getattr(env_cls, "OFF_COST", 0.0)*s["a"]      # winning a bit more often is not worth a much worse grip
            if q > best:
                best = q
                save(pi, name, s, steps)
            log(f"[{name}] {(time.time() - start)/60:5.1f} min {steps/1e6:7.1f} M ({steps/(time.time() - start)/1e6:.2f} M/s)  tested {100*s['won']:5.1f} %  "
                f"(hit {100*s['hit']:.1f} %, slow {100*s['late']:.1f} %, {env.NUMS[0]} {s['a']:.2f}, {env.NUMS[1]} {s['b']:.2f})  noise {logstd.exp().mean().item():.2f}")
    return best


if __name__ == "__main__":
    import skills
    skill, minutes, dev, kw = sys.argv[1], float(sys.argv[2]), "cuda", {}
    for a in sys.argv[3:]:
        k, v = a.split("=")
        if k == "dev":
            dev = v
        else:
            kw[k] = v if k in ("name", "resume") else int(v) if k in ("seed", "horizon", "width", "epochs", "parts", "n") else float(v)
    if dev == "cuda" and not torch.cuda.is_available():
        sys.exit("This Python cannot see the GPU. Use the Unsloth Studio one at the top of this file.")
    print("running on", torch.cuda.get_device_name(0) if dev == "cuda" else "the processor", flush=True)
    print(f"[{kw.get('name', 'p')}] best {100*train(skills.ALL[skill], dev, minutes, log=lambda s: print(s, flush=True), **kw):.1f} %", flush=True)
