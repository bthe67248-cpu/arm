"""Full-stack evaluation of the three controllers on fixed scenes, paired (same scene, same seed, same everything).

    python xfer_eval.py A,B kinds=open,pillar seeds=500-529 out=eval_main cores=10
    python xfer_eval.py A,B,C kinds=ref seeds=0 out=eval_ref
    python xfer_eval.py summary out=eval_main          # the table from saved results

Per run: did the stack stand (tasks.judge), every placement's outcome 0.6 s after the release, loaded and empty intervals,
the carried block's path (length, highest point, closest approach to anything else), contacts and knocks, fallbacks.
All of it is measured from the physics truth, after the fact or alongside; the controllers never see it.
Results: cad_v4/out/transfer/<out>/results.jsonl (one line per run) and summary.md."""
import json
import math
import multiprocessing as mp
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "cad_v4", "out", "transfer")
STABLE_Z, STABLE_OFF, STABLE_TWIST = 2.5, 8.0, 12.0          # placement tolerances (z as tasks.judge; off = half a block)


def run_one(job):
    variant, kind, seed, height, extra = job
    import world
    import xfer
    xfer.PERTURB = dict(extra.get("perturb") or {})
    if extra.get("policy"):
        import xfer_learn
        xfer_learn.LearnedBuilder.policy_path = extra["policy"]
    import xfer_trace as X
    t_wall = time.time()
    st = dict(release=[], checks=[], carry=[], contacts=set(), cur=None, grasp_t=None, at_start=[], knock=0.0, stage_release=[])

    def film_hook(w, tr):
        """Every 40 ms: follow the carried block, check placements 0.6 s after each release, note contacts."""
        tb = w.truth()
        tcp = w.d.site_xpos[w.m.site("tcp").id]*1000
        if st["cur"] is not None:                                   # carrying: where is the block, what does it touch
            k = st["cur"]
            b = tb[k]
            st["carry"][-1]["path"].append((w.t, float(tcp[0]), float(tcp[1]), float(tcp[2]), float(b["x"]), float(b["y"]),
                                            float(b["z"] - b["h"]/2)))
            gid = w.m.geom(f"block{k}").id
            pads = set(w.pads)
            for c in w.d.contact[:w.d.ncon]:
                g = {c.geom1, c.geom2}
                if gid in g:
                    o = (g - {gid}).pop()
                    if o not in pads and w.m.geom_bodyid[o] != 0 and not w.m.body(w.m.geom_bodyid[o]).name.startswith(("jaw",)):
                        nm = w.m.geom(o).name or w.m.body(w.m.geom_bodyid[o]).name
                        from tasks import STACK
                        if nm.startswith("block") and nm[5:].isdigit():          # the block it is being put down on: expected
                            ob = tb[int(nm[5:])]
                            if math.hypot(ob["x"] - STACK[0], ob["y"] - STACK[1]) < 15 and math.hypot(b["x"] - STACK[0], b["y"] - STACK[1]) < 20:
                                continue
                        st["carry"][-1]["touch"].add(nm)
        for r in st["release"]:
            if not r.get("done") and w.t >= r["t"] + 0.6:
                r["done"] = True
                b = tb[r["k"]]
                below = [o for o in tb if o is not b and o["color"] != "grey" and abs(o["x"] - b["x"]) < 20 and abs(o["y"] - b["y"]) < 20
                         and o["z"] < b["z"]]
                base = max((o["z"] + o["h"]/2 for o in below), default=0.0)
                under = max(below, key=lambda o: o["z"]) if below else None
                off = math.hypot(b["x"] - (under["x"] if under else r["dest"][0]), b["y"] - (under["y"] if under else r["dest"][1]))
                twist = abs((b["yaw"] - (under["yaw"] if under else b["yaw"]) + 45) % 90 - 45)
                ok = b["upright"] and abs(b["z"] - (base + b["h"]/2)) < STABLE_Z and off < STABLE_OFF and twist < STABLE_TWIST \
                    and math.hypot(b["x"] - r["dest"][0], b["y"] - r["dest"][1]) < 15
                st["checks"].append(dict(t=r["t"], color=b["color"], level=r["level"], ok=bool(ok), off=off, dz=b["z"] - (base + b["h"]/2),
                                         upright=b["upright"]))

    def hook_events(tr, w_ref):
        pass

    # wrap the controller's events (what it does, not what it sees)
    import rl_test
    if extra.get("descent"):                                   # the learned grab's descent: orig, carry, tool (rl_test.set_descent)
        rl_test.set_descent(extra["descent"])
    for k, v in (extra.get("gs") or {}).items():               # GoalStream switches (pickup_compare: gs=first_carries:0 = before)
        setattr(rl_test.GoalStream, k, v)
    for k, v in (extra.get("skill") or {}).items():            # Skill switches, e.g. skill=second_look:0
        setattr(rl_test.Skill, k, v)
    from brain import Arm
    og, oc, oj, oo = rl_test.Skill.grab, rl_test.Skill.close, Arm.jaw, None
    wref = {}

    def grab(self, *a, **k):
        arm = self.arm
        o_over = arm.over
        def over(t, _o=o_over):
            r = _o(t)
            st["at_start"].append(arm.w.t)
            arm.over = _o
            return r
        arm.over = over
        try:
            return og(self, *a, **k)
        finally:
            arm.over = o_over

    def close(self, b):
        r = oc(self, b)
        w = self.arm.w
        if r:
            tcp = w.d.site_xpos[w.m.site("tcp").id]*1000
            tb = w.truth()
            k = min(range(len(tb)), key=lambda i: math.hypot(tb[i]["x"] - tcp[0], tb[i]["y"] - tcp[1]) if tb[i]["color"] != "grey" else 1e9)
            st["cur"] = k
            st["carry"].append(dict(t0=w.t, k=k, color=tb[k]["color"], path=[], touch=set(), start=[tb[i] for i in range(len(tb))]))
        return r

    def jaw(self, deg, seconds=0.5):
        if self.payload and self.goal and deg > self.goal["gripper"] and st["cur"] is not None:
            w = self.w
            c = st["carry"][-1]
            c["t1"] = w.t
            from tasks import STACK
            tcp = w.d.site_xpos[w.m.site("tcp").id]*1000
            if math.hypot(tcp[0] - STACK[0], tcp[1] - STACK[1]) < 25:     # put on the stack (else set down to be re-gripped: staging)
                lvl = sum(1 for x in st["checks"] if x["ok"])
                st["release"].append(dict(t=w.t, k=st["cur"], dest=STACK, level=lvl))
            else:
                c["stage"] = True
                st["stage_release"].append(w.t)
            st["cur"] = None
        return oj(self, deg, seconds)

    import tasks
    obg = tasks.Builder.grab

    def bgrab(self, b, *a, **k):                                   # the scripted grab (staging, neighbours): a carry starts too
        r = obg(self, b, *a, **k)
        if st["cur"] is None and self.payload:
            w = self.w
            tcp = w.d.site_xpos[w.m.site("tcp").id]*1000
            tb = w.truth()
            kk = min(range(len(tb)), key=lambda i: math.hypot(tb[i]["x"] - tcp[0], tb[i]["y"] - tcp[1]) if tb[i]["color"] != "grey" else 1e9)
            st["cur"] = kk
            st["carry"].append(dict(t0=w.t, k=kk, color=tb[kk]["color"], path=[], touch=set(), scripted_grab=True))
        return r

    rl_test.Skill.grab, rl_test.Skill.close, Arm.jaw, tasks.Builder.grab = grab, close, jaw, bgrab
    try:
        film = extra.get("film")
        def fh(w, tr):
            film_hook(w, tr)
            if film:
                film(w, tr)
        r, w, tr, tot, loaded, empty = X.run("stack3", seed, variant, film=fh, log=lambda *a: None,
                                             kind=kind, height=height, builder_opts=extra.get("builder_opts"))
    finally:
        rl_test.Skill.grab, rl_test.Skill.close, Arm.jaw, tasks.Builder.grab = og, oc, oj, obg
    # intervals: loaded = grasp confirmed -> release; empty = release -> next learned grab at its start pose
    carries = []
    for c in st["carry"]:
        p = np.array(c["path"]) if c["path"] else np.zeros((0, 7))
        t1 = c.get("t1")
        carries.append(dict(color=c["color"], t0=c["t0"], t1=t1, loaded_s=(t1 - c["t0"]) if t1 else None, stage=bool(c.get("stage")),
                            travel_mm=float(np.linalg.norm(np.diff(p[:, 1:4], axis=0), axis=1).sum()) if len(p) > 1 else 0.0,
                            max_tcp_z=float(p[:, 3].max()) if len(p) else None, max_bottom_z=float(p[:, 6].max()) if len(p) else None,
                            touches=sorted(c["touch"]), path=p[:, [0, 4, 5, 6]].round(1).tolist()))
    rel = [x["t"] for x in st["release"]]
    empties = []
    for t in rel:
        nxt = [s for s in st["at_start"] if s > t]
        if nxt:
            empties.append(nxt[0] - t)
    stats = r.get("stats", {})
    out = dict(variant=variant, kind=kind, seed=seed, height=height, good=r["good"], claim=r["claim"], error=r.get("error"),
               t=r["t"], off=r.get("off"), hang=r.get("hang"), tidy=r.get("tidy"), what=r.get("what"),
               placements=st["checks"], carries=carries, empty_s=empties, low=float(r["low"]),
               fallbacks=dict(planner=stats.get("planner_fallback", 0), check=stats.get("check_fallback", 0),
                              recoveries=stats.get("recoveries", 0), learned=stats.get("learned_fallback", 0)),
               learned=stats.get("learned", None), wall=time.time() - t_wall)
    return out


def parse_seeds(s):
    out = []
    for part in s.split(","):
        if "-" in part:
            a, b = part.split("-")
            out += list(range(int(a), int(b) + 1))
        elif part:
            out.append(int(part))
    return out


def summarize(rows, path=None):
    lines = []
    def med(x):
        x = [v for v in x if v is not None]
        return float(np.median(x)) if x else float("nan")
    variants = sorted({r["variant"] for r in rows})
    kinds = sorted({r["kind"] for r in rows})
    head = ("| variant | scenes | stable placements | full stacks | median loaded s | median empty s | median stack s | "
            "failures (timeout/crash/fell) | fallbacks (planner/check/recover/learned) | contacts in carry | median loaded travel mm | "
            "median max carry height mm |")
    for kind in kinds + ["all"]:
        lines.append(f"\n**{kind}**\n")
        lines.append(head)
        lines.append("|" + "---|"*12)
        for v in variants:
            rs = [r for r in rows if r["variant"] == v and (kind == "all" or r["kind"] == kind)]
            if not rs:
                continue
            pl = [p for r in rs for p in r["placements"]]
            ok = sum(p["ok"] for p in pl)
            stacks = sum(r["good"] for r in rs)
            loaded = [c["loaded_s"] for r in rs for c in r["carries"] if c["loaded_s"] and not c.get("stage")]
            empty = [e for r in rs for e in r["empty_s"]]
            tt = [r["t"] for r in rs if r["good"]]
            crash = sum(1 for r in rs if r["error"])
            fell = sum(1 for r in rs if not r["good"] and not r["error"])
            fb = [sum(r["fallbacks"][k] for r in rs) for k in ("planner", "check", "recoveries", "learned")]
            touch = sum(1 for r in rs for c in r["carries"] if c["touches"])
            trav = med([c["travel_mm"] for r in rs for c in r["carries"] if not c.get("stage")])
            mz = med([c["max_bottom_z"] for r in rs for c in r["carries"] if not c.get("stage")])
            lines.append(f"| {v} | {len(rs)} | {ok}/{len(pl)} | {stacks}/{len(rs)} | {med(loaded):.2f} | {med(empty):.2f} | "
                         f"{med(tt):.1f} | 0/{crash}/{fell} | {'/'.join(map(str, fb))} | {touch} | {trav:.0f} | {mz:.0f} |")
    # paired savings
    lines.append("\n**paired (scenes both variants completed)**\n")
    by = {}
    for r in rows:
        by.setdefault((r["kind"], r["seed"], r["height"]), {})[r["variant"]] = r
    import itertools
    for a, b in itertools.combinations(variants, 2):
        d = [s[a]["t"] - s[b]["t"] for s in by.values() if a in s and b in s and s[a]["good"] and s[b]["good"]]
        dl = []
        for s in by.values():
            if a in s and b in s and s[a]["good"] and s[b]["good"]:
                la = [c["loaded_s"] for c in s[a]["carries"] if c["loaded_s"]]
                lb = [c["loaded_s"] for c in s[b]["carries"] if c["loaded_s"]]
                if la and lb:
                    dl.append(sum(la) - sum(lb))
        if d:
            lines.append(f"- {a} - {b}: {len(d)} paired stacks; full stack saves median {np.median(d):.1f} s "
                         f"(IQR {np.percentile(d, 25):.1f} to {np.percentile(d, 75):.1f}); loaded time per stack saves median {np.median(dl):.2f} s; "
                         f"{b} faster in {sum(x > 0 for x in d)}/{len(d)} stacks")
    txt = "\n".join(lines)
    if path:
        open(path, "w", encoding="utf-8").write(txt + "\n")
    return txt


def main():
    args = [a for a in sys.argv[1:] if "=" not in a]
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    out = os.path.join(OUT, opts.get("out", "eval"))
    os.makedirs(out, exist_ok=True)
    res = os.path.join(out, "results.jsonl")
    if args and args[0] == "summary":
        rows = [json.loads(l) for l in open(res)]
        print(summarize(rows, os.path.join(out, "summary.md")))
        return
    variants = args[0].split(",") if args else ["A", "B"]
    kinds = opts.get("kinds", "open,pillar").split(",")
    seeds = parse_seeds(opts.get("seeds", "500-529"))
    heights = [None]
    extra = {}
    if opts.get("perturb"):                                   # e.g. perturb=friction:0.6,mass:1.5 (robustness checks)
        extra["perturb"] = {k: float(v) for k, v in (kv.split(":") for kv in opts["perturb"].split(","))}
    if opts.get("set"):                                       # builder attributes, e.g. set=VMAX:450 (ablations)
        extra["builder_opts"] = {k: float(v) for k, v in (kv.split(":") for kv in opts["set"].split(","))}
    if opts.get("descent"):                                   # descent=orig|carry|tool
        extra["descent"] = opts["descent"]
    if opts.get("gs"):                                        # GoalStream switches, e.g. gs=first_carries:0 (the ramp before 12-09)
        extra["gs"] = {k: bool(int(v)) for k, v in (kv.split(":") for kv in opts["gs"].split(","))}
    if opts.get("skill"):                                     # Skill switches, e.g. skill=second_look:0 (the grab before the second look)
        extra["skill"] = {k: bool(int(v)) for k, v in (kv.split(":") for kv in opts["skill"].split(","))}
    if opts.get("policy"):                                    # C's policy file (default: run_c/best.npz)
        extra["policy"] = os.path.abspath(opts["policy"])
    jobs = [(v, k, s, h, dict(extra)) for k in kinds for s in seeds for h in heights for v in variants]
    done = set()
    if os.path.exists(res) and opts.get("fresh") != "1":
        for l in open(res):
            r = json.loads(l)
            done.add((r["variant"], r["kind"], r["seed"], r["height"]))
    jobs = [j for j in jobs if (opts.get("label") or j[0], j[1], j[2], j[3]) not in done]
    print(f"{len(jobs)} runs to do ({len(done)} already saved) -> {res}", flush=True)
    t0 = time.time()
    with mp.Pool(int(opts.get("cores", 10)), maxtasksperchild=8) as pool, open(res, "a") as f:
        for i, r in enumerate(pool.imap_unordered(run_one, jobs)):
            if opts.get("label"):                             # name the variant in the results (e.g. label=Bfast)
                r["variant"] = opts["label"]
            f.write(json.dumps(r, default=float) + "\n")
            f.flush()
            print(f"[{i + 1}/{len(jobs)} {time.time() - t0:5.0f} s] {r['variant']} {r['kind']} {r['seed']}: "
                  f"{'GOOD' if r['good'] else 'FAILED'} {r['t']:.1f} s, placements {sum(p['ok'] for p in r['placements'])}/{len(r['placements'])}"
                  f"{' ' + r['error'] if r['error'] else ''}", flush=True)
    rows = [json.loads(l) for l in open(res)]
    print(summarize(rows, os.path.join(out, "summary.md")))


if __name__ == "__main__":
    main()
