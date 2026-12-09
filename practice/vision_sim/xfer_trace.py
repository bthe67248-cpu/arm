"""Where a stack's time goes: an instrumented run of the normal stack job (tasks.run_task), changing nothing in the controller.

    python xfer_trace.py stack3 4 [variant=A] [film=path.mp4]

Every controller method of interest is wrapped to label the phase it runs in; each world step is attributed to the innermost
label. A sample every 40 ms keeps: phase, commanded goal (arm.goal), joint angles and gripper centre from the physics,
whether the controller thinks it holds a block (payload > 0), and every block's pose. Truth is read only to record.
Output: <out>/trace_<task>_<seed>_<variant>.json and a printed timeline."""
import json
import math
import os
import sys

import numpy as np

import tasks
import rl_test
from brain import Arm
from tasks import Builder

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "cad_v4", "out", "transfer")

# (class, method, label): the label is the phase; nested calls give a path like stack > put > travel > ramp
WRAP = [(Builder, "survey", "survey"), (Builder, "fetch", "fetch"), (Builder, "put", "put"), (Builder, "height_at", "check stack"),
        (Builder, "stage", "stage"), (Arm, "find", "A010 look"), (Arm, "park", "park (neutral)"), (Arm, "up", "fold up"),
        (Arm, "travel", "travel"), (Arm, "fold_over", "fold over"), (Arm, "jaw", "jaw"), (Arm, "closer_look", "close look"),
        (rl_test.Skill, "grab", "learned grab"), (rl_test.Skill, "_steps", "policy descent"), (rl_test.Skill, "close", "close + lift check"),
        (rl_test.Skill, "slide_to", "slide"), (rl_test.Skill, "settle", "settle")]


class Trace:
    def __init__(self):
        self.stack, self.segs, self.samples, self.events, self.w, self.arm = [], [], [], [], None, None
        self.last_t = 0.0

    def label(self):
        return " > ".join(self.stack) if self.stack else "-"

    def mark(self):
        """Close the running segment at the current time."""
        t = self.w.t if self.w else 0.0
        if self.segs and self.segs[-1][2] == self.label():
            self.segs[-1][1] = t
        elif t > self.last_t:
            self.segs.append([self.last_t, t, self.label()])
        self.last_t = t

    def enter(self, name):
        self.mark(); self.stack.append(name)

    def leave(self):
        self.mark(); self.stack.pop()

    def sample(self, w):
        arm, d = self.arm, w.d
        if arm is None or arm.goal is None:
            return
        q = [math.degrees(d.qpos[w.qa[k]]) - w.err.zero_deg[k] for k in range(6)]
        tcp = (d.site_xpos[w.m.site("tcp").id]*1000).tolist()
        self.samples.append(dict(t=w.t, phase=self.label(), goal=dict(arm.goal), q=q, tcp=tcp, payload=float(arm.payload),
                                 blocks=[(b["color"], round(b["x"], 1), round(b["y"], 1), round(b["z"], 1), round(b["yaw"], 1)) for b in w.truth()]))


def install(tr, extra=()):
    """Wrap the methods; returns a function that undoes it."""
    saved = []
    for cls, name, lab in list(WRAP) + list(extra):
        f = cls.__dict__.get(name)
        if f is None:
            continue
        def wrapped(*a, _f=f, _lab=lab, **k):
            tr.enter(_lab)
            try:
                return _f(*a, **k)
            finally:
                tr.leave()
        saved.append((cls, name, f))
        setattr(cls, name, wrapped)
    def undo():
        for cls, name, f in saved:
            setattr(cls, name, f)
    return undo


def summarize(tr, t_end):
    """Seconds per top-level activity, and the loaded (grasp -> release) and empty (release -> next grab) intervals."""
    tot = {}
    for t0, t1, lab in tr.segs:
        tot[lab] = tot.get(lab, 0.0) + (t1 - t0)
    ev = tr.events
    grasped = [t for t, e in ev if e == "grasped"]
    released = [t for t, e in ev if e == "released"]
    grabs = [t for t, e in ev if e == "grab starts"]
    loaded = [r - g for g, r in zip(grasped, released) if r > g]
    empty = [next((s for s in grabs if s > r), None) for r in released]
    empty = [s - r for s, r in zip(empty, released) if s is not None]
    return tot, loaded, empty


def run(task, seed, variant="A", film=None, policy="g12_640", log=lambda *a: None, kind=None, height=None, builder_opts=None):
    import xfer
    tr = Trace()
    undo = install(tr, [(xfer.DirectBuilder, "put", "put"), (xfer.DirectBuilder, "carry", "carry (loaded transfer)"),
                        (xfer.DirectBuilder, "glide", "glide"), (xfer.DirectBuilder, "settle", "settle"),
                        (xfer.DirectBuilder, "wrist_sees_it", "wrist check"), (xfer.DirectBuilder, "stream", "stream")])
    frames = []
    def hook(w):
        tr.w = w
        def step(world):
            tr.sample(world)
            if film is not None:
                film(world, tr)
        w.on_step = step                           # every 40 ms
    orig_grab, orig_close, orig_jaw = rl_test.Skill.grab, rl_test.Skill.close, Arm.jaw
    def grab(self, *a, **k):
        tr.events.append((self.arm.w.t, "grab starts")); return orig_grab(self, *a, **k)
    def close(self, *a, **k):
        r = orig_close(self, *a, **k)
        tr.events.append((self.arm.w.t, "grasped" if r else "grab failed")); return r
    def jaw(self, deg, seconds=0.5):
        opening = self.payload and self.goal and deg > self.goal["gripper"]
        if opening:
            tr.events.append((self.w.t, "released"))
        return orig_jaw(self, deg, seconds)
    rl_test.Skill.grab, rl_test.Skill.close, Arm.jaw = grab, close, jaw
    try:
        r, w = xfer.run_stack(task, seed, variant, on_world=hook, policy=policy, log=log, on_arm=lambda a: setattr(tr, "arm", a),
                              kind=kind, height=height, builder_opts=builder_opts)
    finally:
        rl_test.Skill.grab, rl_test.Skill.close, Arm.jaw = orig_grab, orig_close, orig_jaw
        undo()
    tr.mark()
    tot, loaded, empty = summarize(tr, w.t)
    return r, w, tr, tot, loaded, empty


def main():
    task = next((a for a in sys.argv[1:] if not a.isdigit() and "=" not in a), "stack3")
    seed = next((int(a) for a in sys.argv[1:] if a.isdigit()), 4)
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    variant = opts.get("variant", "A")
    r, w, tr, tot, loaded, empty = run(task, seed, variant, log=print)
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, f"trace_{task}_{seed}_{variant}.json")
    json.dump(dict(result={k: v for k, v in r.items()}, segs=tr.segs, events=tr.events, samples=tr.samples), open(path, "w"), default=float)
    print(f"\n{task} table {seed} variant {variant}: good {r['good']}, {w.t:.1f} s simulated")
    print("loaded (grasp -> release):", [round(x, 2) for x in loaded], " empty (release -> next grab):", [round(x, 2) for x in empty])
    print("\ntime by phase (s):")
    for lab, s in sorted(tot.items(), key=lambda kv: -kv[1])[:40]:
        print(f"  {s:6.2f}  {lab}")
    print("\ntimeline:")
    for t0, t1, lab in tr.segs:
        if t1 - t0 >= 0.05:
            print(f"  {t0:6.2f}-{t1:6.2f}  {lab}")
    print("saved", path)


if __name__ == "__main__":
    main()
