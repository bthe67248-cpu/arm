"""What the unaligned grab sees in the physics world, against the truth, so the GPU world's box model can be checked and fitted.
    python -B box_fit.py record [policy=g12_640] [n=20]     # logs every decision of every pickup (no alignment first)
    <python with ROCm torch> -B box_fit.py compare           # the GPU world's box for the same geometry, against the physics one
    <python with ROCm torch> -B box_fit.py replay g12_640    # each logged start replayed in the GPU world (box at the start / blind)"""
import json, math, multiprocessing as mp, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "cad_v4", "out", "pickup", "box_fit")


def job(a):
    kind, seed, policy, off = a
    import rl_test, pickup_trace
    rl_test.Skill.trace_obs = L = []
    name = f"_bf_{kind}{seed}_{policy}_{off}"
    pickup_trace.record(kind, seed, "B", name, close=False, frames=False, descent="tool",
                        skill_opts={"unaligned_policy": policy, "use_lined": False, "start_off": off})
    json.dump(L, open(os.path.join(OUT, name + ".json"), "w"))
    rec = os.path.join(OUT, "..", name + ".npz")                          # the recording itself is not needed
    if os.path.exists(rec):
        os.remove(rec)
    return name, len(L)


if __name__ == "__main__":
    opts = dict(a.split("=", 1) for a in sys.argv[2:] if "=" in a)
    os.makedirs(OUT, exist_ok=True)
    if sys.argv[1] == "record":
        n = int(opts.get("n", 20))
        jobs = [(k, s, p, off) for p in opts.get("policy", "g12_640,g12s_mid").split(",") for k in ("open", "pillar")
                for s in range(600, 600 + n//2) for off in (0, 25)]
        with mp.Pool(int(opts.get("cores", 11))) as pool:
            for r in pool.imap_unordered(job, jobs):
                print(*r, flush=True)


def gpu_boxes(D, **model):
    """The GPU world's box (x1, y1, x2, y2), no noise, for each logged decision's true geometry. model: overrides tried in the fit."""
    import torch
    import rl_gpu
    dev = "cpu"
    n = len(D)
    env = rl_gpu.EnvT(n, dev, 0)
    T = lambda v: torch.tensor(np.asarray(v, np.float32))
    env.b = T([[d["block"]["x"], d["block"]["y"]] for d in D])
    env.byaw = T([d["block"]["yaw"] for d in D])
    env.w, env.h = T([d["block"]["w"] for d in D]), T([d["block"]["h"] for d in D])
    env.tip = T([d[model.get("tipkey", "tip")] for d in D])
    env.turn = T([d["turn"] for d in D])
    z = torch.zeros(n, 3)
    env.bias, env.camoff, env.camrot = z.clone(), z.clone() + T(model.get("camoff", [0, 0, 0])), z.clone() + T(model.get("camrot", [0, 0, 0]))
    env.jit, env.miss = torch.zeros(n), torch.zeros(n)
    base = T([d["block"]["z"] - d["block"]["h"]/2 for d in D])            # the block may sit on another
    env.tip = env.tip - torch.stack([z[:, 0], z[:, 0], base], 1)
    m = torch.ones(n, dtype=torch.bool)
    env.look(m); env.look(m)
    return env.box.numpy(), env.seen.numpy()


def load():
    D = []
    for f in sorted(os.listdir(OUT)):
        if f.endswith(".json"):
            for d in json.load(open(os.path.join(OUT, f))):
                d["file"] = f
                D.append(d)
    return D


def compare():
    D = [d for d in load() if d["raw"]]
    for d in D:
        cx, cy, w, h = max(d["raw"], key=lambda k: k[2]*k[3])
        d["mj"] = [cx - w/2, cy - h/2, cx + w/2, cy + h/2]
    G, seen = gpu_boxes(D)
    M = np.array([d["mj"] for d in D])
    tw = np.array([((d["block"]["yaw"] - d["turn"] + 45) % 90 - 45) for d in D])
    zt = np.array([d["tcp"][2] - (d["block"]["z"] - d["block"]["h"]/2) for d in D])
    return D, M, G, tw, zt


if __name__ == "__main__" and sys.argv[1] == "compare":
    D, M, G, tw, zt = compare()
    from rl_env import CX, CY
    wM, hM, wG, hG = M[:, 2] - M[:, 0], M[:, 3] - M[:, 1], G[:, 2] - G[:, 0], G[:, 3] - G[:, 1]
    cxM, cyM, cxG, cyG = (M[:, 0] + M[:, 2])/2, (M[:, 1] + M[:, 3])/2, (G[:, 0] + G[:, 2])/2, (G[:, 1] + G[:, 3])/2
    print(len(D), "decisions with a box")
    for lo, hi in ((0, 25), (25, 40), (40, 60), (60, 200)):
        k = (zt >= lo) & (zt < hi)
        for tl, th in ((0, 8), (8, 20), (20, 46)):
            j = k & (np.abs(tw) >= tl) & (np.abs(tw) < th)
            if j.sum() < 5:
                continue
            print(f"tool {lo:3d}-{hi:3d} mm above the block's base, twist {tl:2d}-{th:2d}: n {j.sum():4d}  width MJ {np.median(wM[j]):6.1f} GPU {np.median(wG[j]):6.1f}"
                  f"  height MJ {np.median(hM[j]):6.1f} GPU {np.median(hG[j]):6.1f}  cx MJ-GPU {np.median(cxM[j] - cxG[j]):+6.1f}  cy {np.median(cyM[j] - cyG[j]):+6.1f}"
                  f"  w/h MJ {np.median(wM[j]/hM[j]):.2f} GPU {np.median(wG[j]/hG[j]):.2f}")


def pickups(D):
    P, cur = [], []
    for d in D:
        if d["n"] == 0 and cur:
            P.append(cur); cur = []
        cur.append(d)
    if cur:
        P.append(cur)
    return P


def replay_gpu(P, policy, lag=0.25, dev="cpu", **over):
    """Each logged pickup's start, run in the GPU world with the same policy (its mean action): its twist when it closes."""
    import torch, rl_gpu
    from rl_env import STEPS
    n = len(P)
    env = rl_gpu.EnvT(n, dev, 0, lag_lo=lag, lag_hi=lag)
    T = lambda v: torch.tensor(np.asarray(v, np.float32))
    s = [p[0] for p in P]
    base = T([d["block"]["z"] - d["block"]["h"]/2 for d in s])
    env.b, env.byaw = T([[d["block"]["x"], d["block"]["y"]] for d in s]), T([d["block"]["yaw"] for d in s])
    env.w, env.h = T([d["block"]["w"] for d in s]), T([d["block"]["h"] for d in s])
    env.hest = env.h.clone()
    tip = T([d["tip"] for d in s]); tip[:, 2] -= base
    env.tip, env.turn = tip, T([d["turn"] for d in s])
    c, sn = torch.cos(torch.deg2rad(env.turn)), torch.sin(torch.deg2rad(env.turn))
    fwd, side = T([d["o"][6]*40 for d in s]), T([d["o"][7]*40 for d in s])
    env.guess = env.tip[:, :2] + torch.stack([c*fwd - sn*side, sn*fwd + c*side], 1)
    z = torch.zeros(n, 3)
    env.bias, env.camoff, env.camrot = z.clone(), z.clone(), z.clone()
    env.kxy, env.kturn, env.lag = torch.ones(n), torch.ones(n), torch.full((n,), lag)
    env.jit, env.miss = torch.full((n,), over.get("jit", 1.0)), torch.zeros(n)
    for k in ("t", "age", "seen"):
        setattr(env, k, torch.zeros(n))
    env.box, env.delayed, env.last, env.vel = torch.zeros(n, 4) + env.mid, torch.zeros(n, 5), torch.zeros(n, 5), torch.zeros(n, 4)
    m = torch.ones(n, dtype=torch.bool)
    env.look(m)
    if over.get("blind"):                                                 # as the physics world did: no box at the first decision
        env.seen, env.age = torch.zeros(n), torch.ones(n)
    else:
        env.look(m)
    env.frames = env.one()[:, None, :].expand(-1, rl_gpu.STACK, -1).clone()
    env.phi = env.potential()
    pi = rl_gpu.Policy()
    zz = np.load(os.path.join(rl_gpu.OUT, policy + ".npz"))
    pi.load_state_dict({k: torch.tensor(zz[k.replace(".", "_")]) for k in pi.state_dict()})
    alive, twist, steps, res = torch.ones(n, dtype=torch.bool), torch.full((n,), float("nan")), torch.zeros(n), torch.zeros(n)
    env.reset = lambda mm: None                                           # keep each one where it ended
    with torch.no_grad():
        for _ in range(STEPS + 1):
            a = pi(env.obs())
            _, sk = None, None
            if over.get("trace") is not None:
                _, _, sk0, z0 = env.offsets()
                over["trace"].append(dict(skew=sk0.numpy().copy(), z=z0.numpy().copy(), turn=env.turn.numpy().copy(), act=a.numpy().copy(),
                                          box=env.box.numpy().copy(), seen=env.seen.numpy().copy(), tip=env.tip.numpy().copy(), alive=alive.numpy().copy()))
            r, d, (won, hit, late, o, k) = env.step(a)
            _, _, skew, _ = env.offsets()
            newly = d & alive
            twist = torch.where(newly, skew, twist)
            res = torch.where(newly, won.float() + 2*(hit & ~won).float(), res)
            steps = steps + alive.float()
            alive &= ~d
    return twist.numpy(), res.numpy(), steps.numpy()


if __name__ == "__main__" and sys.argv[1] == "replay":
    D = load()
    for pol in sys.argv[2:]:
        P = [p for p in pickups([d for d in D if f"_{pol}_" in d["file"]]) if len(p) > 2]
        mj = np.array([(p[-1]["block"]["yaw"] - p[-1]["turn"] + 45) % 90 - 45 for p in P])
        closed = np.array([p[-1]["act"][4] > 0 for p in P])
        for blind in (False, True):
            lag = 0.25
            g, res, st = replay_gpu(P, pol, lag=lag, blind=blind)
            print(f"{pol:9s} {'blind first decision' if blind else 'box at the start':20s}: {len(P)} pickups  |twist| at the end  MuJoCo median {np.median(np.abs(mj)):.1f} p90 {np.percentile(np.abs(mj), 90):.1f}"
                  f" (over 16: {(np.abs(mj) > 16).mean():.0%})   GPU world from the same starts median {np.nanmedian(np.abs(g)):.1f} p90 {np.nanpercentile(np.abs(g), 90):.1f}"
                  f" (over 16: {(np.abs(g) > 16).mean():.0%}, won {(res == 1).mean():.0%})   decisions MuJoCo {np.mean([len(p) for p in P]):.1f} GPU {st.mean():.1f}")
