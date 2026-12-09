"""Train C, the learned loaded transfer: behaviour cloning from B's planner, then PPO. Runs in the python that has torch
(the RX 9070 through ROCm); the physics runs in worker processes of the MuJoCo python (xfer_learn.py worker).

    <python with ROCm torch> -B xfer_train.py out=run_c hours=3.5 workers=11
    ... the same line again resumes from <out>/latest.pt

Writes into cad_v4/out/transfer/<out>/:
    best.npz     the policy with the best validation score so far (what LearnedBuilder loads)
    latest.npz / latest.pt   the newest policy, and everything needed to resume (networks, optimiser, counters)
    curves.jsonl one line per PPO iteration (and per validation)        train.log  what it did
Validation: the mean action (no noise) on 120 fixed post-grasp states from the validation seeds. Score = placed share first,
then the mean time from the lift check to the end of the placement. It never sees the held-out evaluation seeds.
"""
import json
import os
import subprocess
import sys
import threading
import time

import numpy as np
import torch
import torch.nn as nn

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import xfer_wire as W   # noqa: E402

ARM_PY = r"C:\dev\arm_venv\Scripts\python.exe"
OUT_ROOT = os.path.normpath(os.path.join(HERE, "..", "..", "cad_v4", "out", "transfer"))
H = 128


class Workers:
    def __init__(self, n, log_path):
        self.err = open(log_path, "a")
        self.p = [subprocess.Popen([ARM_PY, "-B", "xfer_learn.py", "worker"], cwd=HERE, stdin=subprocess.PIPE,
                                   stdout=subprocess.PIPE, stderr=self.err) for _ in range(n)]

    steps = (24.0, 16.0)

    def run(self, mode, split, states, seed, weights=None, stop_on_touch=True, scene_of=None):
        """Episodes for every state index, spread over the workers: each scene always goes to the same worker (scene_of:
        state index -> scene number), so its cached world is reused. Returns a list of episode dicts."""
        states = np.asarray(states)
        if scene_of is None:
            parts = np.array_split(states, len(self.p))
        else:
            parts = [states[np.asarray([scene_of[s] % len(self.p) == i for s in states], bool)] for i in range(len(self.p))]
        extra = {"w_" + k: np.asarray(v) for k, v in (weights or {}).items()}
        busy = [i for i, c in enumerate(parts) if len(c)]
        for i in busy:
            W.send(self.p[i].stdin, dict(cmd="run", mode=mode, split=split, states=parts[i].astype(np.int64), seed=int(seed*1000 + i),
                                         stop_on_touch=stop_on_touch, s_step=self.steps[0], z_step=self.steps[1], **extra))
        out = [None]*len(self.p)

        def get(i):
            out[i] = W.recv(self.p[i].stdout)
        th = [threading.Thread(target=get, args=(i,)) for i in busy]
        [t.start() for t in th]
        [t.join() for t in th]
        eps = []
        for i in busy:
            r = out[i]
            if r is None:
                raise RuntimeError("a worker died (see workers.err)")
            for j in range(r["n"]):
                eps.append({k[len(f"e{j}_"):]: v for k, v in r.items() if k.startswith(f"e{j}_")})
        return eps

    def close(self):
        for p in self.p:
            try:
                W.send(p.stdin, dict(cmd="quit"))
            except Exception:
                pass
        for p in self.p:
            p.wait(timeout=30)


class Pi(nn.Module):
    steps = (24.0, 16.0)

    def __init__(self, mu, sd):
        super().__init__()
        self.register_buffer("mu", torch.as_tensor(mu, dtype=torch.float32))
        self.register_buffer("sd", torch.as_tensor(sd, dtype=torch.float32))
        self.l1, self.l2, self.l3 = nn.Linear(W.OBS_N, H), nn.Linear(H, H), nn.Linear(H, 2)
        nn.init.zeros_(self.l3.bias)
        self.l3.weight.data *= 0.1
        self.log_std = nn.Parameter(torch.full((2,), -0.7))

    def forward(self, o):
        x = (o - self.mu)/self.sd
        return self.l3(torch.tanh(self.l2(torch.tanh(self.l1(x)))))

    def logp(self, o, a):
        m = self(o)
        sd = self.log_std.exp()
        return (-0.5*((a - m)/sd)**2 - self.log_std - 0.5*np.log(2*np.pi)).sum(-1)

    def numpy(self):
        g = lambda t: t.detach().cpu().numpy().astype(np.float64)
        return dict(W1=g(self.l1.weight), b1=g(self.l1.bias), W2=g(self.l2.weight), b2=g(self.l2.bias), W3=g(self.l3.weight),
                    b3=g(self.l3.bias), mu=g(self.mu), sd=g(self.sd), log_std=g(self.log_std),
                    s_step=np.array(self.steps[0]), z_step=np.array(self.steps[1]))


class V(nn.Module):
    def __init__(self, mu, sd):
        super().__init__()
        self.register_buffer("mu", torch.as_tensor(mu, dtype=torch.float32))
        self.register_buffer("sd", torch.as_tensor(sd, dtype=torch.float32))
        self.net = nn.Sequential(nn.Linear(W.OBS_N, H), nn.Tanh(), nn.Linear(H, H), nn.Tanh(), nn.Linear(H, 1))

    def forward(self, o):
        return self.net((o - self.mu)/self.sd).squeeze(-1)


def stats(eps):
    ok = [e for e in eps if e["success"]]
    out = dict(n=len(eps), placed=len(ok)/max(1, len(eps)),
               t_total=float(np.mean([e["t_total"] for e in ok])) if ok else None,
               t_transfer=float(np.mean([e["t_transfer"] for e in ok])) if ok else None,
               ret=float(np.mean([e["rew"].sum() for e in eps])) if eps else None,
               steps=float(np.mean([e["steps"] for e in eps])) if eps else None)
    why = {}
    for e in eps:
        if not e["success"]:
            k = str(e["outcome"]).split(":")[0]
            why[k] = why.get(k, 0) + 1
    out["failures"] = why
    return out


def score(s):
    return (round(s["placed"], 3), -(s["t_total"] or 99))


def main():
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    out = os.path.join(OUT_ROOT, opts.get("out", "run_c"))
    os.makedirs(out, exist_ok=True)
    hours = float(opts.get("hours", 5))
    nw = int(opts.get("workers", 11))
    per_iter = int(opts.get("episodes", 264))
    dev = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    logf = open(os.path.join(out, "train.log"), "a")

    def log(*a):
        line = time.strftime("%H:%M:%S ") + " ".join(str(x) for x in a)
        print(line, flush=True)
        logf.write(line + "\n")
        logf.flush()

    curves = open(os.path.join(out, "curves.jsonl"), "a")
    import pickle
    sdir = os.path.join(OUT_ROOT, opts.get("states", "states"))
    os.environ["XFER_STATES"] = sdir                         # the workers read the same states
    def scenes(split):                                        # state index -> scene number, and scene -> its states
        st = pickle.load(open(os.path.join(sdir, f"{split}.pkl"), "rb"))
        keys = sorted({(x["kind"], x["seed"]) for x in st})
        num = {k: i for i, k in enumerate(keys)}
        of = [num[(x["kind"], x["seed"])] for x in st]
        by = [[i for i, s in enumerate(of) if s == k] for k in range(len(keys))]
        return len(st), of, by
    n_train, tr_scene, tr_by = scenes("train")
    n_val, va_scene, _ = scenes("val")
    per_scene = int(opts.get("per_scene", 4))
    rng = np.random.default_rng(int(opts.get("seed", 0)))
    bc_epochs = int(opts.get("bc_epochs", 400))
    val_idx = np.random.default_rng(12345).choice(n_val, size=min(120, n_val), replace=False)
    log(f"device {dev} ({torch.cuda.get_device_name(0) if dev.type == 'cuda' else 'cpu'}); {n_train} train states, {n_val} val states, "
        f"{nw} workers, {per_iter} episodes per iteration, {hours} h, steps {opts.get('s_step', 24)}/{opts.get('z_step', 16)} mm")
    ws = Workers(nw, os.path.join(out, "workers.err"))
    ws.steps = (float(opts.get("s_step", 24)), float(opts.get("z_step", 16)))   # mm per 0.12 s decision: along, up
    Pi.steps = ws.steps
    t_start = time.time()
    latest = os.path.join(out, "latest.pt")
    try:
        if os.path.exists(latest):
            ck = torch.load(latest, map_location=dev, weights_only=False)
            pi, vf = Pi(ck["mu"], ck["sd"]).to(dev), V(ck["mu"], ck["sd"]).to(dev)
            pi.load_state_dict(ck["pi"])
            vf.load_state_dict(ck["vf"])
            demo = ck["demo"]
            it, best, n_eps, spent = ck["it"], tuple(ck["best"]), ck["n_eps"], ck["spent"]
            log(f"resumed at iteration {it}, {n_eps} episodes, {spent/3600:.2f} h already spent, best {best}")
        else:
            # ---------------------------------------------------------- behaviour cloning from B's planner
            t0 = time.time()
            demo_eps = ws.run("demo", "train", np.arange(n_train), 1, scene_of=tr_scene)
            ds = stats(demo_eps)
            log(f"demonstrations on {n_train} train states in {time.time() - t0:.0f} s: {ds}")
            dv = stats(ws.run("demo", "val", val_idx, 2, scene_of=va_scene))
            log(f"the demonstration policy on the validation states: {dv}")
            good = [e for e in demo_eps if e["success"] and len(e["act"])]
            O = np.concatenate([e["obs"] for e in good])
            A = np.concatenate([e["act"] for e in good])
            mu, sd = O.mean(0), np.maximum(O.std(0), 0.05)
            demo = dict(O=O, A=A, val=dv, train=ds)
            pi, vf = Pi(mu, sd).to(dev), V(mu, sd).to(dev)
            opt = torch.optim.Adam(pi.parameters(), 1e-3)
            Ot, At = torch.as_tensor(O, device=dev), torch.as_tensor(A, device=dev)
            for ep in range(bc_epochs):
                perm = torch.randperm(len(Ot), device=dev)
                for i in range(0, len(Ot), 256):
                    b = perm[i:i + 256]
                    loss = ((pi(Ot[b]) - At[b])**2).mean()
                    opt.zero_grad()
                    loss.backward()
                    opt.step()
                if ep % 100 == 99:
                    log(f"cloning epoch {ep + 1}: mean squared action error {loss.item():.4f}")
            with torch.no_grad():
                pi.log_std.fill_(-1.4)
            bv = stats(ws.run("mean", "val", val_idx, 3, pi.numpy(), scene_of=va_scene))
            log(f"the cloned policy on the validation states: {bv}")
            np.savez(os.path.join(out, "bc.npz"), **pi.numpy())
            np.savez(os.path.join(out, "best.npz"), **pi.numpy())
            it, best, n_eps, spent = 0, score(bv), 0, time.time() - t_start
            curves.write(json.dumps(dict(it=0, kind="val", episodes=0, hours=spent/3600, demo=dv, **bv)) + "\n")
            curves.flush()
        # -------------------------------------------------------------- PPO
        popt = torch.optim.Adam(pi.parameters(), 1e-4)
        vopt = torch.optim.Adam(vf.parameters(), 1e-3)
        if os.path.exists(latest):
            ck = torch.load(latest, map_location=dev, weights_only=False)
            if "popt" in ck:
                popt.load_state_dict(ck["popt"])
                vopt.load_state_dict(ck["vopt"])
        Od, Ad = torch.as_tensor(demo["O"], device=dev), torch.as_tensor(demo["A"], device=dev)
        t_resume = time.time()
        while spent + (time.time() - t_resume) < hours*3600:
            it += 1
            t0 = time.time()
            pick = rng.choice(len(tr_by), size=max(1, per_iter//per_scene), replace=False)   # a few scenes, a few episodes each
            idx = np.concatenate([rng.choice(tr_by[k], size=per_scene, replace=True) for k in pick])
            eps = [e for e in ws.run("sample", "train", idx, 100 + it, pi.numpy(), scene_of=tr_scene) if len(e["act"])]
            n_eps += len(eps)
            s = stats(eps)
            O = torch.as_tensor(np.concatenate([e["obs"] for e in eps]), device=dev)
            A = torch.as_tensor(np.concatenate([e["act"] for e in eps]), device=dev)
            LP = torch.as_tensor(np.concatenate([e["logp"] for e in eps]), device=dev)
            with torch.no_grad():
                Vs = vf(O).cpu().numpy()
            adv, ret, k = np.zeros(len(Vs), np.float32), np.zeros(len(Vs), np.float32), 0
            for e in eps:                                     # GAE; every episode ends (placed, failed, or out of steps)
                n = len(e["rew"])
                v = Vs[k:k + n]
                g = 0.0
                for i in reversed(range(n)):
                    nv = v[i + 1] if i + 1 < n else 0.0
                    dlt = e["rew"][i] + 0.99*nv - v[i]
                    g = dlt + 0.99*0.95*g
                    adv[k + i] = g
                ret[k:k + n] = adv[k:k + n] + v
                k += n
            ADV = torch.as_tensor((adv - adv.mean())/(adv.std() + 1e-6), device=dev)
            RET = torch.as_tensor(ret, device=dev)
            bc_w = 0.5*0.97**it                                # keep near the demonstrations early on, then let go
            for _ in range(8):
                perm = torch.randperm(len(O), device=dev)
                for i in range(0, len(O), 512):
                    b = perm[i:i + 512]
                    r = (pi.logp(O[b], A[b]) - LP[b]).exp()
                    pl = -torch.min(r*ADV[b], r.clamp(0.8, 1.2)*ADV[b]).mean()
                    db = torch.randint(0, len(Od), (256,), device=dev)
                    bl = ((pi(Od[db]) - Ad[db])**2).mean()
                    loss = pl + bc_w*bl
                    popt.zero_grad()
                    loss.backward()
                    nn.utils.clip_grad_norm_(pi.parameters(), 0.5)
                    popt.step()
                    with torch.no_grad():
                        pi.log_std.clamp_(-2.5, -0.5)
                    vl = ((vf(O[b]) - RET[b])**2).mean()
                    vopt.zero_grad()
                    vl.backward()
                    vopt.step()
            spent_now = spent + (time.time() - t_resume)
            row = dict(it=it, kind="train", episodes=n_eps, hours=spent_now/3600, secs=time.time() - t0, bc_w=bc_w,
                       std=pi.log_std.exp().tolist(), **s)
            curves.write(json.dumps(row) + "\n")
            curves.flush()
            log(f"it {it}: {len(eps)} episodes in {time.time() - t0:.0f} s, placed {s['placed']:.2f}, return {s['ret']:.2f}, "
                f"time {s['t_total']}, steps {s['steps']:.1f}, failures {s['failures']}, std {np.round(pi.log_std.exp().tolist(), 3)}")
            np.savez(os.path.join(out, "latest.npz"), **pi.numpy())
            if it % 5 == 0:
                vs = stats(ws.run("mean", "val", val_idx, 3, pi.numpy(), scene_of=va_scene))
                sc = score(vs)
                tag = ""
                if sc > best:
                    best = sc
                    np.savez(os.path.join(out, "best.npz"), **pi.numpy())
                    np.savez(os.path.join(out, f"best_it{it}.npz"), **pi.numpy())
                    tag = " NEW BEST"
                curves.write(json.dumps(dict(it=it, kind="val", episodes=n_eps, hours=spent_now/3600, **vs)) + "\n")
                curves.flush()
                log(f"validation at it {it}: placed {vs['placed']:.3f}, time {vs['t_total']}, failures {vs['failures']}{tag}")
                torch.save(dict(pi=pi.state_dict(), vf=vf.state_dict(), popt=popt.state_dict(), vopt=vopt.state_dict(),
                                mu=pi.mu.cpu().numpy(), sd=pi.sd.cpu().numpy(), demo=demo, it=it, best=best, n_eps=n_eps,
                                spent=spent_now), latest)
        log(f"done: {it} iterations, {n_eps} episodes, best validation {best}")
    finally:
        ws.close()


if __name__ == "__main__":
    main()
