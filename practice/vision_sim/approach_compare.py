"""The learned grab's final approach, recorded and filmed: how the goal ramp between policy decisions shapes the motion.

    python approach_compare.py                    # seed 0 (red cube turned -35 deg): both ramps, plots, side-by-side clips
    python approach_compare.py seeds=0,1,2,3      # also the results table over more pickups (no film)
    python approach_compare.py modes=minjerk      # one ramp only

The pickup is the one rl_test.py runs (near_block(seed + 30000), hidden errors x1) from the same entry points (make,
Arm, Skill.grab). Ramps (Skill.stream_mode): "minjerk" = each new goal reached by a minimum-jerk move in 0.12 s, from
standing; "carry" = each new goal starts from where the sent goal is and how fast it is moving (see rl_test.GoalStream).
Everything else is identical. Truth is read here only to record and score, never by the controller.
Output in cad_v4/out/approach/: approach_<seed>.png (traces), approach_<seed>_realtime.mp4 and _slow4x.mp4 (both ramps
side by side, external view + wrist camera), approach_<seed>.json (all traces), and a table on the console."""
import json
import math
import os
import sys

import cv2
import numpy as np

import world
from rl_test import *            # make, Arm, Skill, Net, near_block, bring, CLASSES, P

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "cad_v4", "out", "approach")
JN = P.JOINT_ORDER                                    # yaw, shoulder, elbow, wrist_pitch, wrist_roll, gripper
STILL_DEG, STILL_MM = 5.0, 10.0                       # settled: pitch speed below 5 deg/s and gripper below 10 mm/s
DIP_DEG, DIP_MM = 15.0, 30.0                          # a hitch while descending: pitch below 15 deg/s, gripper below 30 mm/s
                                                      # (about half and 40 % of their average descent speeds, 30 deg/s and 74 mm/s)
FILM_DT = 0.01                                        # film one frame every 10 ms of simulated time (100 fps)


class Recorder:
    """Wraps mujoco.mj_step for one world: every 2 ms keeps the joint angles (controller frame: hidden zero error off),
    the joint speeds, the gripper centre (tcp site) and the first touch between an arm part and the cube."""
    def __init__(self, mj):
        self.mj, self.w, self.on, self.n, self.film = mj, None, False, 0, None

    def __getattr__(self, k):
        return getattr(self.mj, k)

    def mj_step(self, m, d):
        self.mj.mj_step(m, d)
        self.n += 1
        w = self.w
        if not self.on:
            return
        if self.n % 4 == 0:
            self.t.append(w.t + w.dt)
            self.q.append([math.degrees(d.qpos[w.qa[k]]) - w.err.zero_deg[k] for k in range(6)])
            self.qd.append([math.degrees(d.qvel[w.da[k]]) for k in range(6)])
            self.tcp.append((d.site_xpos[self.site]*1000).tolist())
            if self.contact is None:
                for c in d.contact[:d.ncon]:
                    g = {c.geom1, c.geom2}
                    if self.cube in g and (g - {self.cube}).pop() != self.floor:
                        self.contact = (w.t + w.dt, m.geom((g - {self.cube}).pop()).name)
                        break
        if self.film and self.n % int(round(FILM_DT/w.dt)) == 0:
            self.film(w)


def frame(w, label, t_rel):
    """External view + wrist camera, the same layout as film_realtime.py."""
    import drive
    side = drive.overview(w, 960, 720)
    cam = w.picture("wrist_cam", 640, 480)[..., ::-1]
    panel = np.full((720, 400, 3), 30, np.uint8)
    panel[40:340] = cv2.resize(cam, (400, 300), interpolation=cv2.INTER_AREA)
    put = lambda s, y, k=0.7: cv2.putText(panel, s, (12, y), cv2.FONT_HERSHEY_SIMPLEX, k, (235, 235, 235), 1, cv2.LINE_AA)
    put("wrist camera (Vision AI V2, 640 x 480)", 28, 0.5)
    put(label, 400, 0.75)
    put(f"t = {t_rel:5.2f} s from the start pose", 440, 0.6)
    put(f"simulated time {w.t:6.2f} s", 475, 0.55)
    return np.concatenate([side, panel], 1)


def record(seed, mode, film=False):
    rng = np.random.default_rng(seed + 30000)
    b = near_block(rng)
    w = make([b], seed, 1.0, bool(rng.integers(2)))
    rec = world.mujoco = Recorder(world.mujoco.mj if isinstance(world.mujoco, Recorder) else world.mujoco)
    rec.w, rec.t, rec.q, rec.qd, rec.tcp, rec.contact = w, [], [], [], [], None
    rec.site, rec.cube = w.m.site("tcp").id, w.m.geom("block0").id
    rec.floor = next(i for i in range(w.m.ngeom) if w.m.geom_type[i] == 0)
    frames, ftimes = [], []
    ev = dict(start=None, decisions=[], raw=[], sent=[], close_decision=None, slide=None, close=None, closed=None)
    try:
        arm = Arm(w, lambda s: None)
        arm.start(); arm.learn_table(); bring(w)
        seen, _ = arm.find()
        if not seen:
            return None
        sk = Skill(arm, Net("g12_640"), lined=Net("g12_640_lined"))
        sk.stream_mode = mode
        if film:
            label = {"minjerk": "BEFORE: minimum-jerk ramp", "carry": "AFTER: ramp carries speed"}[mode]
            def shoot(w):
                small = cv2.resize(frame(w, label, w.t - ev["start"]), (816, 432), interpolation=cv2.INTER_AREA)
                frames.append(cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 92])[1]); ftimes.append(w.t - ev["start"])
            rec.film = shoot
        mv = arm.sv.move
        def move(q):                                              # every goal written on the bus
            if rec.on:
                ev["sent"].append([w.t] + [q.get(j, np.nan) for j in JN])
            return mv(q)
        arm.sv.move = move
        jn, gset = Skill.joints, GoalStream.set
        def joints(self, tip, turn):                              # the policy's raw target (first one found per decision)
            p = jn(self, tip, turn)
            if p and rec.on and (not ev["raw"] or ev["raw"][-1][0] != w.t):
                ev["raw"].append([w.t] + [p[j] for j in JN])
            return p
        def set_(self, cmd):
            ev["decisions"].append(w.t); return gset(self, cmd)
        Skill.joints, GoalStream.set = joints, set_
        marks = {}
        for name in ("slide_to", "close"):
            f = getattr(Skill, name)
            def wrap(self, *a, f=f, name=name):
                marks.setdefault(name, w.t); return f(self, *a)
            marks[name + "_f"] = f
            setattr(Skill, name, wrap)
        ov = arm.over
        def over(t):
            r = ov(t); rec.on = True; ev["start"] = w.t; return r
        arm.over = over
        try:
            ok = sk.grab(seen[0], CLASSES.index(b["color"]))
        finally:
            Skill.joints, GoalStream.set = jn, gset
            Skill.slide_to, Skill.close = marks["slide_to_f"], marks["close_f"]
        ev["closed"] = w.t
        z = w.truth()[0]["z"] - b["h"]/2
    finally:
        rec.on, rec.film = False, None
        world.mujoco = rec.mj
    ev["close_decision"], ev["slide"] = marks.get("slide_to"), marks.get("slide_to")
    ev["close"] = marks.get("close")
    r = dict(seed=seed, mode=mode, block=b, ok=bool(ok), lifted=bool(ok and z > 10), lift_mm=float(z),
             t=rec.t, q=rec.q, qd=rec.qd, tcp=rec.tcp, contact=rec.contact, dt=w.dt, **ev)
    r["metrics"] = metrics(r)
    if film:
        r["frames"], r["ftimes"] = frames, ftimes
    return r


def dips(t, v, thr, lo, hi):
    """Times |v| drops below thr inside [lo, hi] (after being above it): count and total time below."""
    m = (t >= lo) & (t <= hi)
    s = np.abs(v[m]) < thr
    n = int(np.sum(s[1:] & ~s[:-1]))
    return n, float(np.sum(s)*np.median(np.diff(t)))


def metrics(r):
    t, q, qd, tcp = (np.array(r[k]) for k in ("t", "q", "qd", "tcp"))
    t0, raw, sent = r["start"], np.array(r["raw"]), np.array(r["sent"])
    dec = np.array(r["decisions"])
    k = JN.index("wrist_pitch")
    stop = r["close_decision"] or r["closed"]
    # the moving part of the descent: from the first decision that steps the pitch target until the last one that still
    # advances it by more than 0.5 deg (later decisions only nudge, then the policy says close)
    rp = raw[np.isin(raw[:, 0], dec) & (raw[:, 0] < stop)]                    # the raw targets of the policy's decisions
    steps = np.abs(np.diff(rp[:, 1 + k]))
    big = np.where(steps > 0.5)[0]
    lo, hi = (rp[big[0], 0], rp[big[-1] + 1, 0] + 0.12) if len(big) else (t0, stop)
    speed = np.linalg.norm(np.gradient(tcp, t, axis=0), axis=1)              # gripper centre speed, mm/s (central differences)
    n_p, s_p = dips(t, qd[:, k], DIP_DEG, lo, hi)
    n_g, s_g = dips(t, speed, DIP_MM, lo, hi)
    m = (t >= lo) & (t <= hi)
    # tracking: actual minus the goal last written on the bus, from the start pose to first contact
    tc = r["contact"][0] if r["contact"] else r["closed"]
    idx = np.searchsorted(sent[:, 0], t, side="right") - 1
    pre = (t < tc) & (idx >= 0)
    err = q[pre, k] - sent[idx[pre], 1 + k]
    # settled: the last time before contact that the pitch moved faster than 5 deg/s or the gripper faster than 10 mm/s
    moving = pre & ((np.abs(qd[:, k]) > STILL_DEG) | (speed > STILL_MM))
    settled = tc - (t[moving][-1] if moving.any() else t0)
    acc = np.gradient(qd[:, k], t)                                          # pitch acceleration, deg/s^2, same method everywhere
    return dict(window=(lo - t0, hi - t0), pitch_dips=n_p, pitch_still_s=s_p, grip_dips=n_g, grip_still_s=s_g,
                pitch_speed_cv=float(np.std(np.abs(qd[m, k]))/max(1e-9, np.mean(np.abs(qd[m, k])))),
                grip_speed_cv=float(np.std(speed[m])/max(1e-9, np.mean(speed[m]))),
                pitch_acc_rms=float(np.sqrt(np.mean(acc[m]**2))),
                approach_s=(stop - t0), contact_s=(tc - t0), worst_pitch_err=float(np.abs(err).max()),
                pitch_err_sd=float(err.std()), settled_s=float(settled), ok=r["ok"], lifted=r["lifted"],
                interval=float(np.median(np.diff(dec[(dec > t0) & (dec < stop)]))) if len(dec) > 2 else None,
                bus_dt=float(np.median(np.diff(sent[(sent[:, 0] > lo) & (sent[:, 0] < hi), 0]))))


def plot(a, b, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "axes.edgecolor": "#9c9c9c",
                         "xtick.color": "#666", "ytick.color": "#666"})
    C = {"raw": "#257de0", "sent": "#f47230", "act": "#00b894"}
    k = JN.index("wrist_pitch")
    rows = [("wrist pitch (deg)", "angle", k), ("wrist pitch speed (deg/s)", "speed", k),
            ("wrist roll (deg)", "angle", JN.index("wrist_roll")), ("gripper centre speed (mm/s)", "grip", None),
            ("shoulder / elbow speed (deg/s)", "upstream", None)]
    fig, ax = plt.subplots(len(rows), 2, figsize=(14, 13), sharex=True, sharey="row")
    for col, r in enumerate((a, b)):
        t0 = r["start"]
        t, q, qd, tcp = (np.array(r[x]) for x in ("t", "q", "qd", "tcp"))
        raw, sent = np.array(r["raw"]), np.array(r["sent"])
        dec = np.array([d for d in r["decisions"] if d < (r["close_decision"] or 1e9)]) - t0
        x = t - t0
        speed = np.linalg.norm(np.gradient(tcp, t, axis=0), axis=1)
        mt = r["metrics"]
        for row, (lab, kind, j) in enumerate(rows):
            g = ax[row, col]
            for d in dec:
                g.axvline(d, color="#d0d0d0", lw=0.6, zorder=0)
            g.axvspan(*mt["window"], color="#f3f3f3", zorder=-1)
            if kind == "angle":
                g.step(sent[:, 0] - t0, sent[:, 1 + j], where="post", color=C["sent"], lw=1.6, label="goal sent on the bus")
                g.step(raw[:, 0] - t0, raw[:, 1 + j], where="post", color=C["raw"], lw=1.6, ls=(0, (4, 2)), label="policy's raw target")
                g.plot(x, q[:, j], color=C["act"], lw=1.8, label="actual joint angle")
            elif kind == "speed":
                st, keep = np.unique(sent[::-1, 0], return_index=True)              # the last write at each instant
                sv = np.gradient(sent[::-1][keep, 1 + j], st)
                g.plot(st - t0, sv, color=C["sent"], lw=1.2, label="sent goal's speed")
                g.plot(x, qd[:, j], color=C["act"], lw=1.8, label="actual (simulator joint velocity)")
                g.axhspan(-DIP_DEG, DIP_DEG, color="#fde7d9", zorder=-1)
            elif kind == "grip":
                g.plot(x, speed, color=C["act"], lw=1.8, label="gripper centre speed")
                g.axhspan(0, DIP_MM, color="#fde7d9", zorder=-1)
            else:
                g.plot(x, qd[:, JN.index("shoulder")], color=C["raw"], lw=1.4, label="shoulder")
                g.plot(x, qd[:, JN.index("elbow")], color=C["sent"], lw=1.4, label="elbow")
            if r["contact"]:
                g.axvline(r["contact"][0] - t0, color="#333", lw=1, ls=":")
            for tt, name in ((r["close_decision"], "policy: close"), (r["close"], "jaws close")):
                if tt and row == 0:
                    g.text(tt - t0, 1.0, name, transform=g.get_xaxis_transform(), fontsize=7, color="#666", rotation=90, va="top", ha="right")
            if row == 0 and r["contact"]:
                g.text(r["contact"][0] - t0, 1.0, " first contact", transform=g.get_xaxis_transform(), fontsize=7, color="#333", va="top")
            if col == 0:
                g.set_ylabel(lab)
                g.legend(loc="best", frameon=False, fontsize=7)
            g.grid(axis="y", color="#ececec", lw=0.6)
        ttl = {"minjerk": "BEFORE: minimum-jerk ramp (current)", "carry": "AFTER: ramp carries speed"}[r["mode"]]
        ax[0, col].set_title(f"{ttl}\npitch speed < {DIP_DEG:g} deg/s {mt['pitch_dips']}x ({mt['pitch_still_s']:.2f} s) in the shaded "
                             f"descent; gripper < {DIP_MM:g} mm/s {mt['grip_dips']}x ({mt['grip_still_s']:.2f} s)", loc="left", fontsize=9)
        ax[-1, col].set_xlabel("seconds from the start pose (grey lines: policy decisions)")
    lo = min(a["metrics"]["window"][0], b["metrics"]["window"][0]) - 0.4
    hi = max(a["metrics"]["contact_s"], b["metrics"]["contact_s"]) + 0.3
    ax[0, 0].set_xlim(lo, hi)
    fig.suptitle(f"Final approach, seed {a['seed']} ({a['block']['color']} cube turned {a['block']['yaw']:.0f} deg): the same "
                 "pickup with each ramp", x=0.01, ha="left", fontsize=12)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def clips(a, b, base):
    """Both runs side by side (top: before, bottom: after), aligned on time from the start pose: real time and 4x slow."""
    lo = min(a["metrics"]["window"][0], b["metrics"]["window"][0]) - 0.5
    hi = max(a["metrics"]["contact_s"], b["metrics"]["contact_s"]) + 1.0
    def at(r, s):
        i = int(np.clip(np.searchsorted(r["ftimes"], s), 0, len(r["frames"]) - 1))
        return cv2.imdecode(r["frames"][i], cv2.IMREAD_COLOR)
    for name, step in (("realtime", 0.04), ("slow4x", 0.01)):
        v = cv2.VideoWriter(f"{base}_{name}.mp4", cv2.VideoWriter_fourcc(*"mp4v"), 25, (816, 864))
        for s in np.arange(lo, hi, step):
            v.write(np.concatenate([at(a, s), at(b, s)], 0))
        v.release()


def row(m, r):
    return (f"seed {r['seed']:2} ({r['block']['color']:5} {r['block']['yaw']:+4.0f} deg) {r['mode']:7}: pitch < {DIP_DEG:g} deg/s "
            f"{m['pitch_dips']:2}x {m['pitch_still_s']:.2f} s | gripper < {DIP_MM:g} mm/s {m['grip_dips']:2}x {m['grip_still_s']:.2f} s | "
            f"speed cv pitch {m['pitch_speed_cv']:.2f} gripper {m['grip_speed_cv']:.2f} | pitch acc rms {m['pitch_acc_rms']:5.0f} | "
            f"approach {m['approach_s']:.2f} s, contact {m['contact_s']:.2f} s, settled {m['settled_s']:.2f} s before | "
            f"worst pitch err {m['worst_pitch_err']:.1f} deg | {'lifted' if m['lifted'] else 'NOT lifted'}")


def main():
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    modes = opts.get("modes", "minjerk,carry").split(",")
    seed = int(opts.get("seed", 0))
    os.makedirs(OUT, exist_ok=True)
    runs = [record(seed, m, film=opts.get("film", "1") == "1") for m in modes]
    for r in runs:
        print(row(r["metrics"], r), f"| decisions every {r['metrics']['interval']:.3f} s, bus writes every "
              f"{r['metrics']['bus_dt']*1000:.0f} ms, physics {r['dt']*1000:.1f} ms", flush=True)
        if "frames" in r:
            d = np.diff(r["ftimes"])
            print(f"   film: {len(r['ftimes'])} frames, spacing {d.min()*1000:.1f}-{d.max()*1000:.1f} ms of simulated time", flush=True)
    base = os.path.join(OUT, f"approach_{seed}")
    json.dump([{k: v for k, v in r.items() if k not in ("frames",)} for r in runs], open(base + ".json", "w"), default=float)
    if len(runs) == 2:
        plot(runs[0], runs[1], base + ".png")
        if "frames" in runs[0]:
            clips(runs[0], runs[1], base)
        print("saved", base + ".png", "and the clips" if "frames" in runs[0] else "", flush=True)
    if "seeds" in opts:
        import multiprocessing as mp
        jobs = [(int(s), m) for s in opts["seeds"].split(",") for m in modes]
        with mp.Pool(int(opts.get("cores", 4))) as pool:
            rs = pool.starmap(record, jobs, 1)
        for r in rs:
            print(row(r["metrics"], r) if r else "(the A010 did not see the cube)", flush=True)


if __name__ == "__main__":
    main()
