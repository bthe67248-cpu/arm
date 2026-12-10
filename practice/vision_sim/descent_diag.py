"""Why does a descent hesitate? From a pickup_trace.py recording: the policy's raw z target, the target accepted after the IK
fallback (marked by which fallback was used), the commanded tool z (each bus write) and the gripper's actual z, plus slowed/held
ticks and the alignment outcome.
    python descent_diag.py name=ref0_B_diag pickup=2        ->  cad_v4/out/pickup/<name>_p<k>_z.png"""
import json, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "cad_v4", "out", "pickup")
FB = {0: ("full target", "#257de0"), 4: ("sideways x0.5", "#00b894"), 5: ("sideways x0.25", "#008a17"), 6: ("straight down", "#ee7fac"), 1: ("z frozen", "#ec4647"), 2: ("xyz kept", "#f2a600"), 3: ("all kept", "#6a4ce2"), -1: ("none reachable", "#191919")}


def main():
    o = dict(a.split("=", 1) for a in sys.argv[1:])
    name, k = o.get("name", "ref0_B_diag"), int(o.get("pickup", 2))
    z = np.load(os.path.join(OUT, name + ".npz"))
    t0 = float(z["t_trace0"])
    al = json.loads(str(z["align"]))[k - 1]
    t_a = al["tries"][0]["t"] if al.get("tries") else al["t_grab"] - 8
    t_b = json.loads(str(z["align"]))[k]["tries"][0]["t"] if k < len(json.loads(str(z["align"]))) else 1e9
    S = [s for s in json.loads(str(z["steps"])) if t_a <= s[0] < t_b]
    R = z["rows"]
    cr = [c for c in z["close_req"] if t_a < c < t_b]
    lo, hi = S[0][0] - 0.2, (cr[0] if cr else S[-1][0]) + 0.5
    m = (R[:, 0] >= lo) & (R[:, 0] <= hi)
    C = z["cmd"]
    mc = (C[:, 0] >= lo) & (C[:, 0] <= hi)
    tev = [e for e in json.loads(str(z["tool_events"])) if lo <= e[0] <= hi and e[1] in ("slowed", "held")]
    fig, ax = plt.subplots(2, 1, figsize=(10, 6.4), sharex=True, dpi=100, gridspec_kw=dict(height_ratios=[3, 1.2]))
    st = np.array([s[0] for s in S]) - t0
    ax[0].step(st, [s[1][2] for s in S], where="post", color="#999999", lw=1.2, label="policy's raw z target")
    ax[0].step(st, [s[4][2] for s in S], where="post", color="#191919", lw=1.4, ls="--", label="accepted z target")
    ax[0].plot(C[mc, 0] - t0, C[mc, 3], color="#00b894", lw=1.6, label="commanded tool z (bus)")
    ax[0].plot(R[m, 0] - t0, R[m, 19], color="#257de0", lw=2, label="gripper z (actual)")
    for i, (lab, col) in FB.items():
        pts = [(s[0] - t0, s[4][2]) for s in S if s[3] == i]
        if pts and i:
            ax[0].scatter(*zip(*pts), color=col, s=36, zorder=5, label=f"fallback: {lab}")
    for e in tev:
        ax[0].axvline(e[0] - t0, color="#ec4647" if e[1] == "held" else "#f2a600", lw=0.8, alpha=0.6)
    for c in cr:
        for a in ax:
            a.axvline(c - t0, color="#ec4647", lw=1.2)
    ax[0].set_ylabel("z, mm")
    ax[0].legend(fontsize=8, frameon=False, loc="upper right")
    vz = np.gradient(R[m, 19], R[m, 0])
    ax[1].plot(R[m, 0] - t0, vz, color="#257de0", lw=1.6)
    ax[1].plot(C[mc, 0] - t0, np.gradient(C[mc, 3], C[mc, 0]), color="#00b894", lw=1.1)
    ax[1].axhline(0, color="#999999", lw=0.6)
    ax[1].set_ylabel("vz, mm/s")
    ax[1].set_xlabel("video time, s (red line: the policy asks to close; orange/red ticks: slowed/held samples)")
    for a in ax:
        for s_ in ("top", "right"):
            a.spines[s_].set_visible(False)
        a.grid(axis="y", color="#e6e6e6", lw=0.6)
    tr = al.get("tries") or [{}]
    fig.suptitle(f"{name}, pickup {k}: aligned {al.get('aligned')} ({', '.join(x.get('why', '?') for x in tr)}); "
                 f"fallbacks {dict((FB[i][0], sum(s[3] == i for s in S)) for i in FB if any(s[3] == i for s in S))}; "
                 f"slowed {sum(e[1] == 'slowed' for e in tev)}, held {sum(e[1] == 'held' for e in tev)}", fontsize=9)
    fig.tight_layout()
    p = os.path.join(OUT, f"{name}_p{k}_z.png")
    fig.savefig(p)
    print("saved", p)


if __name__ == "__main__":
    main()
