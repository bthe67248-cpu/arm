"""The learned grab's descent in the normal stack demo (variant B), three ways on identical scenes:
    orig   joint-space ramp as before 12-09 (first step ends at rest)          rl_test.set_descent("orig")
    carry  joint-space ramp, first step carries its speed                       rl_test.set_descent("carry")
    tool   ToolStream: the ramp in tool-point coordinates, IK every 20 ms, a bounded finish at the close, no snap   ("tool")
Everything else is the same: the xfer_video run (stack3, variant B, policy g12_640), the transfer controller, servo limits,
decision rate, slide and jaw sequence.

    python pickup_compare.py                      # ref table 0: record the three modes, clips + y/z plots of pickups 1-3
    python pickup_compare.py record=0 pickup=2    # only the clip/plots of pickup 2 from the saved recordings
    python pickup_compare.py batch [cores=11] [scenes=held|misses]   # every pickup: metrics table (metrics.md/.json)

Output: cad_v4/out/pickup/ (recordings <kind><seed>_B_<mode>.npz from pickup_trace.py; ref0_pickup<k>_modes.mp4, ref0_pickup<k>_yz.png).

Per pickup ("active descent" = from the policy's first decision until it asks to close):
  near-stops     gripper centre below 30 mm/s and back above it
  z stalls       downward speed below 10 mm/s after being above 30, and back above 30, before the close request
  close surge    the highest gripper speed in the 0.3 s after the close request, minus the speed at the request (mm/s)
  first-boundary slowest point from the first speed peak to 0.12 s after the 2nd decision, share of the descent median
  stutter frames 40 ms frames moving < 40 % as far as both neighbours (each the larger of its two frames), > 1 mm there
  close->jaws    seconds from the close request until the jaws start closing (settle + slide + 0.15 s wait)
"""
import json
import math
import os
import sys
import multiprocessing as mp

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "cad_v4", "out", "pickup")
MODES = ("orig", "carry", "tool")
COL = {"orig": "#f47230", "carry": "#257de0", "tool": "#00b894"}
BGR = {k: tuple(int(v[i:i + 2], 16) for i in (5, 3, 1)) for k, v in COL.items()}
NOTE = {"orig": "orig: joint ramp", "carry": "carry: joint ramp, 1st step carries", "tool": "tool: tool-point ramp"}
HELD = [("ref", 0)] + [(k, s) for k in ("open", "pillar") for s in range(500, 560)]
MISSES = [("open", 520), ("open", 538), ("open", 552), ("pillar", 506)]


class Rec:
    def __init__(self, name):
        z = np.load(os.path.join(OUT, name + ".npz"))
        self.name, self.z = name, z
        self.t0 = float(z["t_trace0"])                                  # video clock = simulation time - t0
        R = z["rows"]
        self.t = R[:, 0] - self.t0
        self.phase = np.array(z["phases"])[R[:, 1].astype(int)]
        self.goal, self.q, self.qd, self.tcp = R[:, 2:7], R[:, 7:12], R[:, 12:17], R[:, 17:20]
        self.vel = np.gradient(self.tcp, R[:, 0], axis=0)
        self.speed = np.linalg.norm(self.vel, axis=1)
        self.frame_t = z["frame_t"] - self.t0
        self.pt = z["policy_t"] - self.t0                               # joint modes only
        self.segs = [(a - self.t0, b - self.t0, l) for a, b, l in json.loads(str(z["segs"]))]
        self.events = [(t - self.t0, e) for t, e in json.loads(str(z["events"]))]
        self.result = json.loads(str(z["result"]))
        self.cmd = z["cmd"].copy() if "cmd" in z else np.zeros((0, 6))
        self.cmd[:, 0] -= self.t0
        self.close_req = (z["close_req"] - self.t0) if "close_req" in z else np.zeros(0)
        self.grasp = z["grasp"].copy() if "grasp" in z else np.zeros((0, 8))
        self.grasp[:, 0] -= self.t0
        self.steps = json.loads(str(z["steps"])) if "steps" in z else []
        self.tool_events = [(e[0] - self.t0,) + tuple(e[1:]) for e in json.loads(str(z["tool_events"]))] if "tool_events" in z else []

    def descents(self):
        out = []
        for a, b, l in self.segs:
            if l.endswith("policy descent"):
                if out and abs(out[-1][1] - a) < 1e-6:
                    out[-1] = (out[-1][0], b)
                else:
                    out.append((a, b))
        return out

    def decisions(self, a, b):
        """Decision times in [a, b]: the joint modes log them; for every mode, a decision is a look ending, so take the
        bus-independent clock: every 0.12 s from the first look's end (a + 0.12)."""
        if len(self.pt):
            d = self.pt[(self.pt >= a) & (self.pt <= b)]
            if len(d):
                return d
        return np.arange(a + 0.122, b + 1e-6, 0.12)

    def frame_disp(self):
        idx = np.clip(np.searchsorted(self.t, self.frame_t), 0, len(self.t) - 1)
        return np.r_[0.0, np.linalg.norm(np.diff(self.tcp[idx], axis=0), axis=1)]


def episodes(x, lo_thr, hi_thr):
    """Times x falls below lo_thr after being above hi_thr and comes back above hi_thr."""
    n, armed, low = 0, False, False
    for v in x:
        if v > hi_thr:
            if low:
                n += 1
            armed, low = True, False
        elif v < lo_thr and armed:
            low = True
    return n


def metrics(rec):
    rows = []
    disp = rec.frame_disp()
    for k, (a, b) in enumerate(rec.descents()):
        dec = rec.decisions(a, b)
        cr = [c for c in rec.close_req if a <= c <= b + 0.5]
        hi = cr[0] if cr else b
        lo = dec[0] if len(dec) else a
        m = (rec.t >= lo) & (rec.t <= hi)
        v = rec.speed[m]
        near = episodes(v, 30.0, 30.0)
        zst = episodes(-rec.vel[m, 2], 10.0, 30.0)
        med = float(np.median(v[v > 5])) if (v > 5).any() else 0.0
        first = float("nan")
        if len(dec) >= 2:
            w = np.where((rec.t >= dec[0]) & (rec.t <= dec[1] + 0.04))[0]
            pk = w[np.argmax(rec.speed[w])]
            fb = (rec.t >= rec.t[pk]) & (rec.t <= dec[1] + 0.12)
            first = float(rec.speed[fb].min()/med) if med else float("nan")
        i_cr = min(np.searchsorted(rec.t, hi), len(rec.t) - 1)
        after = (rec.t >= hi) & (rec.t <= hi + 0.3)
        surge = float(rec.speed[after].max() - rec.speed[i_cr]) if after.any() else float("nan")
        stut = []
        for i in np.where((rec.frame_t >= lo + 0.08) & (rec.frame_t <= hi + 0.3))[0]:
            if 2 <= i < len(disp) - 2:
                bef, aft = max(disp[i - 2], disp[i - 1]), max(disp[i + 1], disp[i + 2])
                if disp[i] < 0.4*min(bef, aft) and min(bef, aft) > 1.0:
                    stut.append(round(float(rec.frame_t[i]), 2))
        g = rec.grasp
        jaw = g[(g[:, 1] == 0) & (g[:, 0] > hi)]
        lift = g[(g[:, 1] == 1) & (g[:, 0] > hi)]
        rel = g[(g[:, 1] == 2) & (g[:, 0] > hi)]
        reld = g[(g[:, 1] == 3) & (g[:, 0] > hi)]
        tev = [e for e in rec.tool_events if lo - 0.2 <= e[0] <= hi + 0.6]
        tq = rec.q[:, 0] - rec.q[:, 4]                         # the wrist's turn: how much it turned during the active descent
        turn_act = float(np.abs(np.diff(tq[m])).sum()) if m.sum() > 1 else 0.0
        st = [x for x in rec.steps if lo - 0.15 <= x[0] - rec.t0 <= hi] if rec.steps else []
        dt_ = np.diff([x[5] for x in st]) if len(st) > 1 else np.zeros(0)
        dt_ = dt_[np.abs(dt_) > 0.5]
        turn_req, flips = float(np.abs(dt_).sum()), int((dt_[1:]*dt_[:-1] < 0).sum())
        grasp = next((e for t, e in rec.events if t > b and e in ("grasped", "grab failed")), None)
        gs = [t for t, e in rec.events if e == "grab starts" and t < a]
        gt = next((t for t, e in rec.events if t > b and e in ("grasped", "grab failed")), None)
        rows.append(dict(
            pickup=k + 1, start=round(float(lo), 3), close_req=round(float(hi), 3), near_stops=near, z_stalls=zst,
            turn_act=round(turn_act, 1), turn_req=round(turn_req, 1), turn_flips=flips,
            close_surge=round(surge, 1), first_boundary=round(first, 2), median_mm_s=round(med, 1), stutter_frames=len(stut),
            stutter_at=stut, descent_s=round(float(hi - lo), 2),
            close_to_jaws_s=round(float(jaw[0, 0] - hi), 3) if len(jaw) else None,
            jaw_speed=round(float(jaw[0, 7]), 2) if len(jaw) else None,
            grasp=grasp, grab_to_grasp_s=round(float(gt - gs[-1]), 2) if gt and gs else None,
            hand_close=[round(float(x), 2) for x in jaw[0, 2:5]] if len(jaw) else None,     # along, across, twist
            hand_lift=[round(float(x), 2) for x in lift[0, 2:5]] if len(lift) else None,
            release=[round(float(x), 2) for x in rel[0, [2, 3, 4, 5, 6]]] if len(rel) else None,   # + offset, twist from below
            released=[round(float(x), 2) for x in reld[0, [5, 6]]] if len(reld) else None,
            tool_events={e: sum(1 for x in tev if x[1] == e) for e in ("slowed", "held", "expired")},
            finish=[(round(float(x[2]), 2), x[3]) for x in tev if x[1] == "finish"],
            reg_err=round(float(rec.cmd[(rec.cmd[:, 0] >= lo) & (rec.cmd[:, 0] <= hi + 0.6), 5].max()), 3)
            if len(rec.cmd) else None))
    return rows


# ------------------------------------------------------------------ figures
def yz_figure(recs, lo, hi, path, title):
    """Commanded (dashed) and actual (solid) y and z velocity of the gripper centre, each mode its own column; red line =
    the policy asks to close."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, len(recs), figsize=(4.6*len(recs), 6.2), sharex=True, sharey="row", dpi=100)
    for c, (key, r) in enumerate(recs.items()):
        mk = (r.t >= lo) & (r.t <= hi)
        mc = (r.cmd[:, 0] >= lo) & (r.cmd[:, 0] <= hi)
        cv = np.gradient(r.cmd[:, 1:4], r.cmd[:, 0], axis=0) if len(r.cmd) > 2 else np.zeros((0, 3))
        for row, (k, n) in enumerate(((1, "y"), (2, "z"))):
            a = ax[row, c]
            a.plot(r.cmd[mc, 0], cv[mc, k], ls="--", lw=1.1, color="#666666", label="commanded")
            a.plot(r.t[mk], r.vel[mk, k], lw=2, color=COL[key], label="actual")
            a.axhline(0, color="#999999", lw=0.6)
            for x in r.close_req[(r.close_req > lo) & (r.close_req < hi)]:
                a.axvline(x, color="#ec4647", lw=1)
                if row == 0:
                    a.text(x + 0.01, a.get_ylim()[1]*0.9 if a.get_ylim()[1] > 0 else 5, "close", fontsize=7, color="#ec4647")
            a.grid(axis="y", color="#e6e6e6", lw=0.6)
            for s in ("top", "right"):
                a.spines[s].set_visible(False)
            if c == 0:
                a.set_ylabel(f"gripper centre v{n}, mm/s", fontsize=9)
            a.tick_params(labelsize=8)
        ax[0, c].set_title(NOTE[key], fontsize=10, color="#191919")
        ax[1, c].set_xlabel("video time, s", fontsize=9)
    ax[0, 0].legend(fontsize=8, frameon=False, loc="lower left")
    fig.suptitle(title, fontsize=10)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def strip_plot(recs, lo, hi, width, height):
    """Actual vy and vz of the three modes, stacked, for under the clip; returns image, t->x, (top, bottom)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    dpi = 100
    fig, ax = plt.subplots(2, 1, figsize=(width/dpi, height/dpi), dpi=dpi, sharex=True)
    for key, r in recs.items():
        m = (r.t >= lo) & (r.t <= hi)
        for row, k in enumerate((1, 2)):
            ax[row].plot(r.t[m], r.vel[m, k], color=COL[key], lw=1.8, label=NOTE[key])
        for x in r.close_req[(r.close_req > lo) & (r.close_req < hi)]:
            for a in ax:
                a.axvline(x, color=COL[key], lw=1, ls=":")
    for row, n in enumerate(("y", "z")):
        ax[row].axhline(0, color="#999999", lw=0.6)
        ax[row].set_ylabel(f"v{n} mm/s", fontsize=8)
        ax[row].tick_params(labelsize=7)
        ax[row].grid(axis="y", color="#e6e6e6", lw=0.6)
        for s in ("top", "right"):
            ax[row].spines[s].set_visible(False)
    ax[0].legend(fontsize=7, frameon=False, ncol=3, loc="upper left")
    ax[1].set_xlabel("video time, s (dotted: the policy asks to close)", fontsize=8)
    ax[1].set_xlim(lo, hi)
    fig.tight_layout()
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[..., :3][..., ::-1].copy()
    x0, x1 = ax[1].transData.transform((lo, 0))[0], ax[1].transData.transform((hi, 0))[0]
    top = img.shape[0] - ax[0].get_window_extent().y1
    bot = img.shape[0] - ax[1].get_window_extent().y0
    plt.close(fig)
    return img, (lambda t: int(round(x0 + (t - lo)/(hi - lo)*(x1 - x0)))), (int(top), int(bot))


def clip(recs, lo, hi, path, title, P=400):
    n = len(recs)
    W = P*n
    plot, tx, (yt, yb) = strip_plot(recs, lo, hi, W, 320)
    TOP = 70
    v = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), 25, (W, TOP + P + plot.shape[0]))
    put = lambda img, s, xy, k=0.6, c=(235, 235, 235), th=1: cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, k, c, th, cv2.LINE_AA)
    r0 = next(iter(recs.values()))
    for s in np.arange(lo, hi + 1e-9, 0.04):
        canvas = np.full((TOP + P + plot.shape[0], W, 3), 18, np.uint8)
        put(canvas, title, (12, 24), 0.55)
        for i, (key, r) in enumerate(recs.items()):
            k = int(np.clip(np.searchsorted(r.frame_t, s - 1e-6), 0, len(r.frame_t) - 1))
            img = cv2.imread(os.path.join(OUT, r.name + "_frames", f"c{k:05d}.jpg"))
            img = cv2.resize(img, (P, P), interpolation=cv2.INTER_AREA) if img is not None else np.zeros((P, P, 3), np.uint8)
            j = min(np.searchsorted(r.t, s), len(r.t) - 1)
            put(img, str(r.phase[j]).split(" > ")[-1], (8, P - 10), 0.5, (255, 255, 255))
            if any(abs(s - c) < 0.021 for c in r.close_req):
                cv2.rectangle(img, (2, 2), (P - 3, P - 3), BGR[key], 3)
            cv2.rectangle(img, (0, 0), (P, 26), (18, 18, 18), -1)
            put(img, f"video {s:5.2f} s  sim {s + r.t0:5.2f} s  real time", (6, 18), 0.42)
            canvas[TOP:TOP + P, i*P:(i + 1)*P] = img
            put(canvas, NOTE[key], (i*P + 8, 58), 0.5, BGR[key], 2)
            if i:
                canvas[TOP:TOP + P, i*P - 1:i*P + 1] = 60
        pl = plot.copy()
        x = tx(s)
        cv2.line(pl, (x, yt), (x, yb), (40, 40, 40), 2)
        canvas[TOP + P:, :] = pl
        v.write(canvas)
    v.release()


# ------------------------------------------------------------------ running
def rec_job(a):
    kind, seed, mode, frames = a[:4]
    tag, skill = (a[4], a[5]) if len(a) > 4 else ("", None)
    tool = a[6] if len(a) > 6 else None
    import pickup_trace
    pickup_trace.record(kind, seed, "B", f"{kind}{seed}_B_{mode}{tag}", close=frames, frames=frames, descent=mode, skill_opts=skill,
                        tool_opts=tool)
    return f"{kind}{seed}_B_{mode}{tag}"


def summary_lines(table, scenes):
    lines = []
    for key in dict.fromkeys(r["mode"] for r in table):
        rs = [r for r in table if r["mode"] == key]
        if not rs:
            continue
        stacks = {r["scene"]: (r["good"], r["stack_s"]) for r in rs}
        fin = [f[0] for r in rs for f in r["finish"]]
        tev = {e: sum(r["tool_events"][e] for r in rs) for e in ("slowed", "held", "expired")}
        cj = [r["close_to_jaws_s"] for r in rs if r["close_to_jaws_s"] is not None]
        lines.append(f"\n**{key}**: {len(rs)} pickups, {sum(r['grasp'] == 'grasped' for r in rs)} grasped; near-stops "
                     f"{sum(r['near_stops'] for r in rs)}; z stalls {sum(r['z_stalls'] for r in rs)}; close surge median "
                     f"{np.median([r['close_surge'] for r in rs]):.1f} mm/s (p90 {np.percentile([r['close_surge'] for r in rs], 90):.1f}); "
                     f"pickups with a stutter frame {sum(r['stutter_frames'] > 0 for r in rs)} ({sum(r['stutter_frames'] for r in rs)} frames); "
                     f"first-boundary median {np.nanmedian([r['first_boundary'] for r in rs]):.2f}; close->jaws median {np.median(cj):.3f} s; "
                     f"jaw-close speed max {max(r['jaw_speed'] or 0 for r in rs):.2f} mm/s; median grab->grasp "
                     f"{np.median([r['grab_to_grasp_s'] for r in rs if r['grab_to_grasp_s']]):.2f} s; stacks good "
                     f"{sum(g for g, _ in stacks.values())}/{len(stacks)}, median stack {np.median([t for _, t in stacks.values()]):.2f} s; "
                     f"register error max {max(r['reg_err'] or 0 for r in rs):.3f} deg"
                     + (f"; tool events {tev}, finish {np.median(fin):.2f} s median (max {max(fin):.2f})" if fin else ""))
    return lines


def main():
    args = [a for a in sys.argv[1:] if "=" not in a]
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    if args and args[0] == "batch":
        scenes = MISSES if opts.get("scenes") == "misses" else HELD
        if "only" in opts:                                     # only=open:500,pillar:506
            scenes = [(k, int(s)) for k, s in (x.split(":") for x in opts["only"].split(","))]
        modes = opts["modes"].split(",") if "modes" in opts else MODES
        tag = opts.get("tag", "")                              # e.g. tag=_look skill={"second_look": true}: a labelled variant
        skill = json.loads(opts["skill"]) if "skill" in opts else None
        tool = json.loads(opts["tool"]) if "tool" in opts else None       # e.g. tool={"bus_dt": 0.02}
        jobs = [(k, s, m, False, tag, skill, tool) for k, s in scenes for m in modes]
        jobs = [j for j in jobs if opts.get("fresh") == "1" or not os.path.exists(os.path.join(OUT, f"{j[0]}{j[1]}_B_{j[2]}{tag}.npz"))]
        with mp.Pool(int(opts.get("cores", 11))) as pool:
            for n in pool.imap_unordered(rec_job, jobs):
                print("recorded", n, flush=True)
        table = []
        for k, s in scenes:
            for key in modes:
                r = Rec(f"{k}{s}_B_{key}{tag}")
                al = json.loads(str(r.z["align"])) if "align" in r.z else []
                for i, m in enumerate(metrics(r)):
                    a = al[i] if i < len(al) else {}
                    table.append(dict(scene=f"{k} {s}", mode=key + tag, good=r.result["good"], stack_s=round(r.result["t"], 2),
                                      aligned=a.get("aligned"), align_tries=[x["why"] for x in a.get("tries", [])], **m))
        tag = ("_misses" if opts.get("scenes") == "misses" else "") + tag
        json.dump(table, open(os.path.join(OUT, f"metrics{tag}.json"), "w"), indent=1, default=str)
        txt = "\n".join(summary_lines(table, scenes))
        open(os.path.join(OUT, f"metrics{tag}.md"), "w").write(txt + "\n")
        print(txt)
        return
    kind, seed = opts.get("kind", "ref"), int(opts.get("seed", 0))
    if opts.get("record", "1") == "1":
        with mp.Pool(3) as pool:
            pool.map(rec_job, [(kind, seed, m, True) for m in MODES])
    recs = {m: Rec(f"{kind}{seed}_B_{m}") for m in MODES}
    for m, r in recs.items():
        for row in metrics(r):
            print(m, json.dumps({k: row[k] for k in ("pickup", "close_req", "near_stops", "z_stalls", "close_surge", "first_boundary",
                                                     "stutter_frames", "stutter_at", "close_to_jaws_s", "jaw_speed", "tool_events")}))
    for pk in ([int(opts["pickup"])] if "pickup" in opts else [1, 2, 3]):
        spans = [r.descents()[pk - 1] for r in recs.values()]
        crs = [next((c for c in r.close_req if a <= c <= b + 0.5), b) for r, (a, b) in zip(recs.values(), spans)]
        lo, hi = min(a for a, _ in spans) - 0.1, max(crs) + 0.6
        title = f"{kind} table {seed}, pickup {pk} of the stack demo (variant B): the learned grab's descent, three ramps"
        clip(recs, lo, hi, os.path.join(OUT, f"{kind}{seed}_pickup{pk}_modes.mp4"), title)
        yz_figure(recs, lo + 0.05, hi, os.path.join(OUT, f"{kind}{seed}_pickup{pk}_yz.png"),
                  f"{kind} table {seed}, pickup {pk}: gripper centre velocity, commanded (dashed) and actual")
        print("saved", f"{kind}{seed}_pickup{pk}_modes.mp4", f"{kind}{seed}_pickup{pk}_yz.png")


if __name__ == "__main__":
    main()
