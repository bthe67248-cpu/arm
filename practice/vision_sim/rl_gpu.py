"""The training world and PPO as one piece of math, so thousands of grippers practice at once on the GPU.

    python -B rl_gpu.py 20 seed=1 name=mine

Trains for 20 minutes on the GPU (the default). Add dev=cpu only if you really want the processor.

Same geometry as rl_env.py. The "judge" (critic) may see the truth, but only during training: the policy never does.
"""
import json
import math
import os
import sys
import time

import numpy as np
import torch
from torch import nn

from rl_env import ACT, CAM, CAM_R, CX, CY, F, K, VAI_H, VAI_W, ONE, STACK, STEP_TURN, STEP_XY, STEP_Z, STEPS, Z_GRIP, Z_TOP

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "policies")
OBS, PRIV = ONE*STACK, 8
OPEN, SKEW = 23.0, 16.0


class EnvT:
    def __init__(self, n, dev, seed=0, easy=0.0, fail=6.0, smooth=0.0, along=9.0, aligned=0.0, turn_cap=1.0, center=0.0, lag_hi=0.35,
                 lag_lo=0.0, wrong=0.0, skewk=0.0, widen=1.0, blind=0.0):
        self.widen, self.blind = widen, blind             # camera mount and tool-point errors x this; share of starts with no box yet
        self.n, self.dev, self.easy, self.fail, self.smooth = n, dev, easy, fail, smooth   # smooth: cost of changing the action from one step to the next
        self.along = along                                # how far off center along the pads still counts as a good grab (mm)
        self.center, self.lag_hi = center, lag_hi         # extra reward lost per mm off the block's centre at a good grab; slowest servo response
        self.aligned, self.turn_cap = aligned, turn_cap   # share of starts already turned to the block (from its outline, about 2 deg off),
                                                          # and the most each step may then turn (1 = STEP_TURN)
        self.lag_lo, self.wrong, self.skewk = lag_lo, wrong, skewk   # slowest... fastest servo response; share of starts turned
        # 15-40 deg off the block (a wrong first estimate: it must correct); extra reward lost per degree of twist at a good grab
        # (the demo's tool-point ramp moves the hand 0.77 of a new step + 0.27 of the last move per decision: lag about 0.25)
        self.g = torch.Generator(device=dev)
        self.g.manual_seed(seed)
        z = lambda *s: torch.zeros(n, *s, device=dev)
        self.b, self.byaw, self.w, self.h, self.hest = z(2), z(), z(), z(), z()
        self.tip, self.turn, self.bias, self.camoff, self.camrot = z(3), z(), z(3), z(3), z(3)
        self.guess, self.kxy, self.kturn, self.lag, self.miss, self.jit = z(2), z(), z(), z(), z(), z()
        self.t, self.age, self.seen, self.box, self.delayed = z(), z(), z(), z(4), z(5)
        self.last, self.vel, self.frames, self.phi = z(ACT), z(4), z(STACK, ONE), z()
        self.cam, self.R = torch.tensor(CAM, dtype=torch.float32, device=dev), torch.tensor(CAM_R, dtype=torch.float32, device=dev)
        self.mid = torch.tensor([CX, CY, CX, CY], device=dev)
        self.corner = torch.tensor([[a, b, c] for a in (-0.5, 0.5) for b in (-0.5, 0.5) for c in (0.0, 1.0)], device=dev)
        self.reset(torch.ones(n, dtype=torch.bool, device=dev))

    def u(self, lo, hi, *s):
        return lo + (hi - lo)*torch.rand(self.n, *s, device=self.dev, generator=self.g)

    def nrm(self, sd, *s):
        return sd*torch.randn(self.n, *s, device=self.dev, generator=self.g)

    def reset(self, m):
        M = m[:, None]
        rad, az = self.u(118, 160), torch.deg2rad(self.u(-75, 75))
        b = torch.stack([rad*torch.cos(az), rad*torch.sin(az)], 1)
        h = self.u(22, 38)
        guess = b + self.nrm(6, 2)
        tip = torch.cat([guess + self.nrm(4, 2), (Z_TOP - self.u(0, 4))[:, None]], 1)
        easy = torch.rand(self.n, device=self.dev, generator=self.g) < self.easy
        low = torch.cat([b + self.nrm(3, 2), self.u(Z_GRIP, Z_TOP - 5)[:, None]], 1)
        tip = torch.where(easy[:, None], low, tip)
        yaw, byaw = torch.rad2deg(torch.atan2(tip[:, 1], tip[:, 0])), self.u(-45, 45)
        turn = torch.where(easy, yaw + (byaw - yaw + 45) % 90 - 45 + self.nrm(6), yaw)
        lined = torch.rand(self.n, device=self.dev, generator=self.g) < self.aligned
        turn = torch.where(lined & ~easy, yaw + (byaw - yaw + 45) % 90 - 45 + self.nrm(2.0), turn)
        bad = (torch.rand(self.n, device=self.dev, generator=self.g) < self.wrong) & ~easy & ~lined
        off = self.u(15, 40)*torch.where(torch.rand(self.n, device=self.dev, generator=self.g) < 0.5, -1.0, 1.0)
        turn = torch.where(bad, yaw + (byaw - yaw + 45) % 90 - 45 + off, turn)
        self.kind = torch.where(m, torch.where(bad, 2, torch.where(lined & ~easy, 1, 0)), getattr(self, "kind", torch.zeros(self.n, dtype=torch.long, device=self.dev)))
        put = lambda old, new: torch.where(M if old.dim() == 2 else m, new, old)
        self.b, self.byaw, self.w, self.h = put(self.b, b), put(self.byaw, byaw), put(self.w, self.u(21, 34)), put(self.h, h)
        self.hest, self.guess, self.tip, self.turn = put(self.hest, h + self.nrm(1.5)), put(self.guess, guess), put(self.tip, tip), put(self.turn, turn)
        self.bias, self.camoff = put(self.bias, self.nrm(1.8*self.widen, 3)), put(self.camoff, self.nrm(1.0*self.widen, 3))
        self.camrot = put(self.camrot, self.nrm(1.0*self.widen, 3))
        self.kxy, self.kturn, self.lag = put(self.kxy, self.u(0.85, 1.12)), put(self.kturn, self.u(0.9, 1.1)), put(self.lag, self.u(self.lag_lo, self.lag_hi))
        self.miss, self.jit = put(self.miss, self.u(0, 0.15)), put(self.jit, self.u(0.3, 2.0*self.widen))
        zero = torch.zeros_like
        self.t, self.age, self.seen = put(self.t, zero(self.t)), put(self.age, zero(self.age)), put(self.seen, zero(self.seen))
        self.box, self.delayed = put(self.box, zero(self.box) + self.mid), put(self.delayed, zero(self.delayed))
        self.last, self.vel = put(self.last, zero(self.last)), put(self.vel, zero(self.vel))
        self.look(m)
        self.look(m)
        if self.blind:                                    # the physics world's skill used to make its first decision with no box
            nb = m & (torch.rand(self.n, device=self.dev, generator=self.g) < self.blind)
            self.seen = torch.where(nb, torch.zeros_like(self.seen), self.seen)
            self.age = torch.where(nb, torch.ones_like(self.age), self.age)
            self.box = torch.where(nb[:, None], torch.zeros_like(self.box) + self.mid, self.box)
        o = self.one()
        self.frames = torch.where(m[:, None, None], o[:, None, :].expand(-1, STACK, -1), self.frames)
        self.phi = put(self.phi, self.potential())

    def axes(self):
        a = torch.deg2rad(self.turn)
        return torch.cos(a), torch.sin(a)

    def look(self, m):
        real, (c, s) = self.tip + self.bias, self.axes()
        o = torch.zeros_like(c)
        x_ax = torch.stack([o, o, o - 1], 1)
        y_ax, z_ax = torch.stack([-s, c, o], 1), torch.stack([c, s, o], 1)
        cam = self.cam + self.camoff
        pos = real + x_ax*cam[:, :1] + y_ax*cam[:, 1:2] + z_ax*cam[:, 2:3]
        by = torch.deg2rad(self.byaw)[:, None]
        ka, kb, kz = self.corner[:, 0], self.corner[:, 1], self.corner[:, 2]
        px = self.b[:, :1] + self.w[:, None]*(ka*torch.cos(by) - kb*torch.sin(by)) - pos[:, :1]
        py = self.b[:, 1:2] + self.w[:, None]*(ka*torch.sin(by) + kb*torch.cos(by)) - pos[:, 1:2]
        pz = kz*self.h[:, None] - pos[:, 2:3]
        tool = torch.stack([-pz, px*y_ax[:, :1] + py*y_ax[:, 1:2], px*z_ax[:, :1] + py*z_ax[:, 1:2]], 2) @ self.R
        r = torch.deg2rad(self.camrot)
        x = tool[..., 0] - r[:, 2:3]*tool[..., 1] + r[:, 1:2]*tool[..., 2]
        y = tool[..., 1] + r[:, 2:3]*tool[..., 0] - r[:, 0:1]*tool[..., 2]
        q = tool[..., 2] + r[:, 0:1]*tool[..., 1] - r[:, 1:2]*tool[..., 0]
        dist = torch.clamp(-q, min=3.0)
        us, vs = CX + F*x/dist, CY - F*y/dist
        box = torch.stack([us.amin(1), vs.amin(1), us.amax(1), vs.amax(1)], 1) + self.nrm(K, 4)*self.jit[:, None]
        box = torch.minimum(box.clamp(min=0), 2*self.mid)
        ok = ((box[:, 2] - box[:, 0])*(box[:, 3] - box[:, 1]) > 80*K**2) & (-q > 3).any(1) & (torch.rand(self.n, device=self.dev, generator=self.g) > self.miss)
        new, old = torch.cat([box, ok[:, None].float()], 1), self.delayed
        got = old[:, 4] > 0.5
        self.seen = torch.where(m, got.float(), self.seen)
        self.age = torch.where(m, torch.where(got, torch.zeros_like(self.age), self.age + 1), self.age)
        self.box = torch.where((m & got)[:, None], old[:, :4], self.box)
        self.delayed = torch.where(m[:, None], new, self.delayed)

    def one(self):
        c, s = self.axes()
        d = self.guess - self.tip[:, :2]
        b = self.box
        yaw = torch.rad2deg(torch.atan2(self.tip[:, 1], self.tip[:, 0]))
        return torch.cat([torch.stack([(b[:, 0] + b[:, 2])/VAI_W - 1, (b[:, 1] + b[:, 3])/VAI_H - 1, (b[:, 2] - b[:, 0])/CX, (b[:, 3] - b[:, 1])/CY,
                                       self.seen, self.age.clamp(max=10)/10, (c*d[:, 0] + s*d[:, 1])/40, (-s*d[:, 0] + c*d[:, 1])/40,
                                       (self.tip[:, 2] - Z_GRIP)/50, self.hest/40, (yaw - self.turn)/90], 1), self.last], 1)

    def offsets(self):
        real, (c, s) = self.tip + self.bias, self.axes()
        d = self.b - real[:, :2]
        return c*d[:, 0] + s*d[:, 1], -s*d[:, 0] + c*d[:, 1], (self.byaw - self.turn + 45) % 90 - 45, real[:, 2]

    def potential(self):
        fwd, side, skew, z = self.offsets()
        lat = torch.hypot(fwd, side)
        good = torch.exp(-(lat/7)**2)*torch.exp(-(skew/12)**2)
        return -lat/12 - skew.abs()/15 - (z - Z_GRIP).abs()/25*good - 2.5*(1 - good)

    def truth(self):
        """For the judge only."""
        fwd, side, skew, z = self.offsets()
        a = torch.deg2rad(skew*4)
        return torch.stack([fwd/20, side/20, skew/45, torch.sin(a), torch.cos(a), (z - Z_GRIP)/50, self.w/30, self.t/STEPS], 1)

    def step(self, a):
        a = a.clamp(-1, 1)
        want = torch.stack([a[:, 0]*STEP_XY, a[:, 1]*STEP_XY, a[:, 2]*STEP_Z, a[:, 3].clamp(-self.turn_cap, self.turn_cap)*STEP_TURN], 1)
        self.vel = self.lag[:, None]*self.vel + (1 - self.lag[:, None])*want
        c, s = self.axes()
        x = self.tip[:, 0] + self.kxy*(c*self.vel[:, 0] - s*self.vel[:, 1])
        y = self.tip[:, 1] + self.kxy*(s*self.vel[:, 0] + c*self.vel[:, 1])
        self.tip = torch.stack([x, y, (self.tip[:, 2] + self.vel[:, 2]).clamp(max=Z_TOP)], 1)
        yaw = torch.rad2deg(torch.atan2(y, x))
        self.turn = yaw - (yaw - (self.turn + self.kturn*self.vel[:, 3])).clamp(-90, 90)
        self.change = ((a[:, :4] - self.last[:, :4])**2).sum(1)*(self.t > 0)   # a jerky hand: back and forth from one step to the next
        self.turned = a[:, 3].clamp(-self.turn_cap, self.turn_cap).abs()*STEP_TURN       # (not the first step: it starts from nothing)
        self.flip = (a[:, 3]*self.last[:, 3] < -0.04).float()*(self.t > 0)              # the turn command changed direction
        self.last, self.t = a, self.t + 1
        fwd, side, skew, z = self.offsets()
        sk = torch.deg2rad(skew.abs())
        wide = self.w/2*(torch.cos(sk) + torch.sin(sk))
        inside = (side.abs() + wide < OPEN) & (fwd.abs() < self.along)
        hit = (z - 13 < self.h) & ~((side.abs() + wide < OPEN + 0.5) & (fwd.abs() < 40)) & (side.abs() - wide < 34) & (fwd.abs() - wide < 14)
        floor = z < 15.5
        close = (a[:, 4] > 0) & (self.tip[:, 2] < Z_GRIP + 5)
        won = close & inside & (skew.abs() < SKEW) & (z < Z_GRIP + 6) & ~hit & ~floor
        late = self.t >= STEPS
        done = won | hit | floor | late | close
        phi, off = self.potential(), torch.hypot(fwd, side)
        r = phi - self.phi - 0.015 - 0.003*(a[:, :4]**2).sum(1) - self.smooth*self.change
        r = r + won.float()*(8.0 - (0.25 + self.center)*off - (0.06 + self.skewk)*skew.abs()) - (done & ~won).float()*self.fail
        self.phi = phi
        everyone = torch.ones_like(done)
        self.look(everyone)
        info = (won, (hit | floor) & ~won, late & ~won, off, skew.abs())
        self.reset(done)
        o = self.one()
        moved = torch.cat([self.frames[:, 1:], o[:, None, :]], 1)
        self.frames = torch.where(done[:, None, None], self.frames, moved)
        return r, done, info

    def obs(self):
        return self.frames.reshape(self.n, OBS)


class Policy(nn.Module):
    def __init__(self, width=192):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(OBS, width), nn.ELU(), nn.Linear(width, 128), nn.ELU(), nn.Linear(128, ACT))
        nn.init.orthogonal_(self.net[-1].weight, 0.01)
        nn.init.zeros_(self.net[-1].bias)
        with torch.no_grad():
            self.net[-1].bias[4] = -0.8

    def forward(self, x):
        return torch.tanh(self.net(x))


@torch.no_grad()
def score(pi, dev, n=4000, seed=99, along=9.0, aligned=0.0, turn_cap=1.0, lag_hi=0.35, lag_lo=0.0, wrong=0.0, detail=False):
    """detail: also, per kind of start (unaligned, aligned, wrong first estimate), the share won, the wrist's turning (deg per
    pickup), turn-direction changes and steps."""
    env = EnvT(n, dev, seed, along=along, aligned=aligned, turn_cap=turn_cap, lag_hi=lag_hi, lag_lo=lag_lo, wrong=wrong)
    kind = env.kind.clone()
    rot, flips, nsteps, won_k = (torch.zeros(n, device=dev) for _ in range(4))
    alive = torch.ones(n, dtype=torch.bool, device=dev)
    res, off, skew, jerk, used = torch.zeros(3, device=dev), [], [], torch.zeros((), device=dev), torch.zeros((), device=dev)
    for _ in range(STEPS + 2):
        _, d, (won, hit, late, o, k) = env.step(pi(env.obs()))
        res += torch.stack([(x & alive & d).sum() for x in (won, hit, late)])
        off.append(o[won & alive])
        skew.append(k[won & alive])
        jerk, used = jerk + (env.change*alive).sum(), used + alive.sum()
        rot, flips, nsteps = rot + env.turned*alive, flips + env.flip*alive, nsteps + alive.float()
        won_k = won_k + (won & alive & d).float()
        alive &= ~d
    off, skew = torch.cat(off), torch.cat(skew)
    w, h, l = (res/n).tolist()
    out = dict(won=w, hit=h, late=l, off=off.mean().item() if len(off) else 99.0, skew=skew.mean().item() if len(skew) else 99.0,
               jerk=(jerk/used.clamp(min=1)).item(), steps=(used/n).item())
    if detail:
        for k, nm in enumerate(("unaligned", "aligned", "wrong")):
            m = kind == k
            if m.any():
                out[nm] = dict(n=int(m.sum()), won=won_k[m].mean().item(), turn_deg=rot[m].mean().item(), turn_p90=rot[m].quantile(0.9).item(),
                               flips=flips[m].mean().item(), steps=nsteps[m].mean().item())
    return out


def save(pi, name, s, steps):
    os.makedirs(OUT, exist_ok=True)
    tmp = os.path.join(OUT, f"_{name}.npz")
    np.savez(tmp, **{k.replace(".", "_"): v.detach().cpu().numpy() for k, v in pi.state_dict().items()})
    os.replace(tmp, os.path.join(OUT, name + ".npz"))
    json.dump(dict(s, decisions=steps), open(os.path.join(OUT, name + ".json"), "w"))


def train(dev, minutes, n, seed=0, name="p", horizon=32, lr=6e-4, fail=6.0, width=192, ent=0.003, epochs=4, parts=4, log=print,
          smooth=0.0, resume="", noise=0.55, warm=0.0, prefer=0.0, along=9.0, aligned=0.0, turn_cap=1.0, center=0.0, lag_hi=0.35,
          lag_lo=0.0, wrong=0.0, skewk=0.0, widen=1.0, blind=0.0):
    """resume: start from this saved policy (noise: how much it tries things at first; warm: minutes in which only the judge learns,
    because it starts from nothing). smooth: cost of a jerky hand. prefer: the kept policy is the best by won - prefer x jerk."""
    torch.manual_seed(seed)
    if dev == "cpu":
        torch.set_num_threads(4)
    easy0 = 0.1 if resume else 0.6
    env, pi = EnvT(n, dev, seed, easy=easy0, fail=fail, smooth=smooth, along=along, aligned=aligned, turn_cap=turn_cap, center=center, lag_hi=lag_hi,
                   lag_lo=lag_lo, wrong=wrong, skewk=skewk, widen=widen, blind=blind), Policy(width).to(dev)
    if resume:
        z = np.load(os.path.join(OUT, resume + ".npz"))
        pi.load_state_dict({k: torch.tensor(z[k.replace(".", "_")]) for k in pi.state_dict()})
    vf = nn.Sequential(nn.Linear(OBS + PRIV, 256), nn.ELU(), nn.Linear(256, 128), nn.ELU(), nn.Linear(128, 1)).to(dev)
    logstd = nn.Parameter(torch.full((ACT,), math.log(noise), device=dev))
    params = [*pi.parameters(), *vf.parameters(), logstd]
    opt = torch.optim.Adam(params, lr=lr, eps=1e-5)
    start, it, steps, best, last_log = time.time(), 0, 0, -1.0, 0.0
    batch = max(8192, n*horizon//parts)
    while time.time() - start < minutes*60:
        f = (time.time() - start)/(minutes*60)
        for g in opt.param_groups:
            g["lr"] = lr*(1 - 0.9*f)
        env.easy = max(0.05, easy0 - 0.9*f)
        judge_only = time.time() - start < warm*60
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
                g = R[k] + 0.99*nxt*(1 - D[k]) - V[k] + 0.99*0.95*(1 - D[k])*g
                adv.insert(0, g)
            O, T, A, L, V, adv = (torch.cat(z) for z in (O, T, A, L, V, adv))
            ret = adv + V
            adv = (adv - adv.mean())/(adv.std() + 1e-6)
        for _ in range(epochs):
            for idx in torch.randperm(len(O), device=dev).split(batch):
                mu, std = pi(O[idx]), logstd.exp()
                lp = (-((A[idx] - mu)/std)**2/2 - logstd).sum(1)
                ratio = (lp - L[idx]).exp()
                value = 0.1*((vf(torch.cat([O[idx], T[idx]], 1))[:, 0] - ret[idx])**2).mean()
                loss = value if judge_only else \
                    -torch.min(ratio*adv[idx], ratio.clamp(0.8, 1.2)*adv[idx]).mean() + value - ent*logstd.sum()
                opt.zero_grad(set_to_none=True)
                loss.backward()
                nn.utils.clip_grad_norm_(params, 1.0)
                opt.step()
        with torch.no_grad():
            logstd.clamp_(-2.3, 0.0)
        it, steps = it + 1, steps + n*horizon
        if time.time() - last_log > 45:
            last_log = time.time()
            s = score(pi, dev, along=along, aligned=aligned, turn_cap=turn_cap, lag_hi=lag_hi, lag_lo=lag_lo, wrong=wrong)
            if not judge_only and s["won"] - prefer*s["jerk"] > best:
                best = s["won"] - prefer*s["jerk"]
                save(pi, name, s, steps)
            log(f"[{name}] {(time.time() - start)/60:5.1f} min {steps/1e6:7.1f} M decisions ({steps/(time.time() - start)/1e6:.2f} M/s)  tested {100*s['won']:5.1f} %  "
                f"(bumps {100*s['hit']:.1f} %, too slow {100*s['late']:.1f} %, off {s['off']:.1f} mm, turned {s['skew']:.1f} deg, jerk {s['jerk']:.3f}, "
                f"{s['steps']:.1f} steps)  noise {logstd.exp().mean().item():.2f}{'  (judge only)' if judge_only else ''}")
    return best


if __name__ == "__main__":
    minutes, dev, n, kw = float(sys.argv[1]), "cuda", 16384, {}
    for a in sys.argv[2:]:
        k, v = a.split("=")
        if k == "dev":
            dev = v
        elif k == "n":
            n = int(v)
        else:
            kw[k] = v if k in ("name", "resume") else int(v) if k in ("seed", "horizon", "width", "epochs", "parts") else float(v)
    if dev == "cuda" and not torch.cuda.is_available():
        sys.exit("This Python cannot see the GPU. Use the Unsloth Studio one at the top of this file.")
    print("running on", torch.cuda.get_device_name(0) if dev == "cuda" else "the processor", flush=True)
    print(f"[{kw.get('name', 'p')}] best {100*train(dev, minutes, n, log=lambda s: print(s, flush=True), **kw):.1f} %", flush=True)
