"""Training curves of a learned-transfer run: placed share and time per transfer, on the training episodes (with
exploration noise) and on the fixed validation states (no noise), against episodes run; the demonstration policy (B's
planner, stepped) and the cloned start as reference lines.

    python xfer_curves.py [out=run_c]   ->  cad_v4/out/transfer/<out>/curves.png
"""
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt   # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
C_TRAIN, C_VAL, C_REF = "#257de0", "#f47230", "#666666"


def main():
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    out = os.path.join(HERE, "..", "..", "cad_v4", "out", "transfer", opts.get("out", "run_c"))
    rows = [json.loads(l) for l in open(os.path.join(out, "curves.jsonl"))]
    tr = [r for r in rows if r["kind"] == "train"]
    va = [r for r in rows if r["kind"] == "val"]
    demo = next((r["demo"] for r in va if "demo" in r), None)
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.6))
    x = lambda rs: [r["episodes"]/1000 for r in rs]
    ax[0].plot(x(tr), [r["placed"] for r in tr], color=C_TRAIN, lw=1, alpha=0.6, label="training episodes (with noise)")
    ax[0].plot(x(va), [r["placed"] for r in va], color=C_VAL, lw=2, marker="o", ms=3, label="validation, 120 states (no noise)")
    trt, vat = [r for r in tr if r["t_total"]], [r for r in va if r["t_total"]]
    ax[1].plot(x(trt), [r["t_total"] for r in trt], color=C_TRAIN, lw=1, alpha=0.6)
    ax[1].plot(x(vat), [r["t_total"] for r in vat], color=C_VAL, lw=2, marker="o", ms=3)
    if demo:
        ax[0].axhline(demo["placed"], color=C_REF, ls="--", lw=1, label="B's path, stepped (the demonstrations)")
        ax[1].axhline(demo["t_total"], color=C_REF, ls="--", lw=1)
        ax[1].text(0, demo["t_total"], " B's path, stepped", va="bottom", color=C_REF, fontsize=9)
    ax[0].set(xlabel="thousand episodes", ylabel="placed share", title="placed (stable, on target, nothing touched)", ylim=(0, 1.02))
    ax[1].set(xlabel="thousand episodes", ylabel="seconds", title="lift check -> placed and lifted clear (successful episodes)")
    for a in ax:
        a.grid(alpha=0.25)
    ax[0].legend(frameon=False, loc="lower right")
    fig.tight_layout()
    path = os.path.join(out, "curves.png")
    fig.savefig(path, dpi=110)
    print("saved", path)


if __name__ == "__main__":
    main()
