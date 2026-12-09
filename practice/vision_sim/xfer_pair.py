"""A matched pair: the same pillar scene with a low and a tall pillar (everything else identical), each variant run on both.
The plot shows the carried block's path over the pillar on the obstructed carry (side view: distance along the straight line
from where it was picked up to the stack, against the block's underside height; and the top view), with each loaded time.

    python xfer_pair.py seed=503 low=20 high=60 [variants=A,B,C] [policy=...]
    -> cad_v4/out/transfer/pair/pair_<seed>.png and .json
"""
import json
import math
import multiprocessing as mp
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "cad_v4", "out", "transfer", "pair")
COLORS = {"A": "#257de0", "B": "#f47230", "C": "#00b894"}       # fixed categorical order (A, B, C)


def one(job):
    variant, seed, h, pol = job
    if pol:
        import xfer_learn
        xfer_learn.LearnedBuilder.policy_path = pol
    import xfer_eval
    return xfer_eval.run_one((variant, "pillar", seed, h, {}))


def obstructed(blocks, carries):
    """The carry whose straight line passes closest to the pillar."""
    from tasks import STACK
    p = [b for b in blocks if b["color"] == "grey"][0]
    best = None
    for c in carries:
        if c.get("stage") or not c["path"]:
            continue
        x0, y0 = c["path"][0][1], c["path"][0][2]
        d = np.array([STACK[0] - x0, STACK[1] - y0])
        L = np.hypot(*d)
        u = d/L
        rel = np.array([p["x"] - x0, p["y"] - y0])
        along, side = rel @ u, abs(rel[0]*u[1] - rel[1]*u[0])
        if 0 < along < L and (best is None or side < best[0]):
            best = (side, c, (x0, y0), u, L, along)
    return p, best


def main():
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    seed, lo, hi = int(opts.get("seed", 503)), float(opts.get("low", 20)), float(opts.get("high", 60))
    variants = opts.get("variants", "A,B,C").split(",")
    pol = opts.get("policy")
    os.makedirs(OUT, exist_ok=True)
    jobs = [(v, seed, h, pol) for h in (lo, hi) for v in variants]
    with mp.Pool(min(len(jobs), 6)) as pool:
        res = pool.map(one, jobs)
    import xfer
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig, ax = plt.subplots(2, 2, figsize=(13, 8.5), gridspec_kw=dict(height_ratios=[1, 1.15]))
    summary = []
    for col, h in enumerate((lo, hi)):
        blocks, _, _ = xfer.scene("pillar", seed, h)
        side, top = ax[0, col], ax[1, col]
        for (v, _, hh, _), r in zip(jobs, res):
            if hh != h:
                continue
            p, best = obstructed(blocks, r["carries"])
            if best is None:
                continue
            _, c, (x0, y0), u, L, along_p = best
            P = np.array(c["path"])
            s = (P[:, 1] - x0)*u[0] + (P[:, 2] - y0)*u[1]
            side.plot(s, P[:, 3], color=COLORS[v], lw=2, label=f"{v}: {c['loaded_s']:.2f} s loaded")
            top.plot(P[:, 2], P[:, 1], color=COLORS[v], lw=2, label=v)
            summary.append(dict(variant=v, height=h, loaded_s=c["loaded_s"], max_bottom=float(P[:, 3].max()), travel_mm=c["travel_mm"],
                                touches=c["touches"], good=r["good"], stack_s=r["t"]))
        p = [b for b in blocks if b["color"] == "grey"][0]
        side.add_patch(Rectangle((along_p - 11, 0), 22, p["h"], color="#9c9c9c", alpha=0.6, lw=0))
        side.text(along_p, p["h"] + 3, f"pillar {p['h']:.0f} mm", ha="center", color="#666666", fontsize=9)
        side.set(xlabel="distance along the straight line, pick-up -> stack (mm)", ylabel="carried block underside (mm)",
                 title=f"pillar scene {seed}, pillar {h:.0f} mm: the obstructed carry, side view", ylim=(0, 205))
        side.grid(alpha=0.25)
        side.legend(frameon=False, loc="upper center", ncol=3)
        for b in blocks:
            k = 22/2 if b["color"] == "grey" else b["w"]/2
            top.add_patch(Rectangle((b["y"] - k, b["x"] - k), 2*k, 2*k, color="#9c9c9c" if b["color"] == "grey" else b["color"], alpha=0.35, lw=0))
        from tasks import STACK
        top.plot(STACK[1], STACK[0], marker="x", color="#191919", ms=9)
        top.text(STACK[1] + 6, STACK[0], "stack", color="#666666", fontsize=9)
        top.set(xlabel="y (mm)", ylabel="x (mm, away from the base)", title="top view (start positions; carried block paths)", aspect="equal")
        top.invert_xaxis()
        top.grid(alpha=0.25)
        top.legend(frameon=False, loc="lower left")
    fig.tight_layout()
    path = os.path.join(OUT, f"pair_{seed}.png")
    fig.savefig(path, dpi=110)
    json.dump(summary, open(os.path.join(OUT, f"pair_{seed}.json"), "w"), indent=1, default=float)
    for s in summary:
        print(s)
    print("saved", path)


if __name__ == "__main__":
    main()
