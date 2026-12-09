"""C: the learned loaded transfer, and everything to train it in the physics simulation.

What the policy controls (8 times a second, the same 0.12 s as the learned grab): two numbers in [-1, 1],
    progress along the straight line from the lift-check point to the pre-place point (x 24 mm, may go back too), and
    the tool point's height (x 16 mm), within 33-140 mm.
Each decision becomes an IK pose (gripper straight down; wrist roll turns with the progress) that the speed-carrying goal
ramp (rl_test.GoalStream "carry") sends 50 times a second. When the commanded point reaches the pre-place point the policy
is done: the scripted part takes over (settle, holding check, the controlled descent, release, lift: DirectBuilder.put).
Everything before (the learned grab and its lift check) and after (the empty return) is scripted, as in B.

What it sees (35 numbers, all available to a real controller: servo angles and the A010's map of what stands on the table):
    progress, distance left and total, commanded height, height relative to the pre-place point, how far the hand (from
    the servo angles) trails the command along and up, the last action, the step count, and at 12 points along the line
    the height the tool point needs there to clear what the A010 saw (DirectBuilder.need) relative to the commanded
    height, and how far ahead of the hand each point is. Nothing from the physics truth.

    python xfer_learn.py collect split=train cores=10     # post-grasp states from B's own stacks (train / val seeds)
    python xfer_learn.py check                            # restore a few states, hold still, show the cube stays put
    python xfer_learn.py worker                           # (started by xfer_train.py) episodes on request
"""
import copy
import io
import json
import math
import os
import pickle
import struct
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "cad_v4", "out", "transfer")
STATES = os.environ.get("XFER_STATES") or os.path.join(OUT, "states")

DT, S_STEP, Z_STEP = 0.12, 24.0, 16.0
Z_MIN, Z_MAX = 33.0, 140.0                 # tool point, loaded (12 mm + the block hanging 21 mm below; Arm.path_clear's floor)
MAX_STEPS = 30                             # 3.6 s: then it has failed (in a full stack, B's planner takes over: a fallback)
K = 12
OBS_N = 11 + 2*K
assert OBS_N == __import__('xfer_wire').OBS_N
TIME_COST, WIN, LOSE, SHAPE = 1.0, 10.0, -10.0, 1/40.0
PLACE_S = 2.4                              # the scripted descent, release and lift take about this long whatever the transfer did   # reward: -1 per second, +10 placed, -10 failed, +1 per 40 mm closer


# ------------------------------------------------------------------ the policy (numpy, for the controller and the workers)
class Policy:
    """Gaussian MLP: obs -> (obs - mu)/sd -> tanh 128 -> tanh 128 -> mean (2); exp(log_std). Weights from an .npz."""
    def __init__(self, path=None, weights=None):
        w = dict(np.load(path)) if path else weights
        self.w = {k: np.asarray(v, np.float64) for k, v in w.items()}
        self.steps = (float(self.w.get("s_step", S_STEP)), float(self.w.get("z_step", Z_STEP)))   # what it was trained with

    def mean(self, o):
        w = self.w
        x = (np.asarray(o, np.float64) - w["mu"])/w["sd"]
        h = np.tanh(w["W1"] @ x + w["b1"])
        h = np.tanh(w["W2"] @ h + w["b2"])
        return w["W3"] @ h + w["b3"]

    def sample(self, o, rng):
        m = self.mean(o)
        sd = np.exp(self.w["log_std"])
        a = m + sd*rng.standard_normal(2)
        logp = float(-0.5*np.sum(((a - m)/sd)**2) - np.sum(np.log(sd)) - math.log(2*math.pi))
        return a, logp


BEST = os.path.join(OUT, "run_c36", "best.npz")   # 36/24 mm steps (300 mm/s). run_c: the 24/16 mm run; run_main: a first try (bad check)


# ------------------------------------------------------------------ one learned transfer
class Ctx:
    """The line from the lift-check point a to the pre-place point b, and the clearance it needs along the way."""
    def __init__(self, arm, q0, above):
        from xfer import DirectBuilder
        self.a, self.b = arm.tip(q0), arm.tip(above)
        d = self.b[:2] - self.a[:2]
        self.D = float(np.hypot(*d))
        self.u = d/self.D if self.D > 1e-6 else np.array([1.0, 0.0])
        self.q0, self.above = dict(q0), dict(above)
        self.sk = np.linspace(0, self.D, K)
        self.req = DirectBuilder.need(arm, self.a[None, :2] + self.sk[:, None]*self.u[None, :], self.a[:2], self.b[:2], True)

    def pose(self, s, z):
        from xfer import ik, in_limits
        p = self.a[:2] + s*self.u
        a = ik(p[0], p[1], z, 90)
        if a is None or not in_limits(a):
            return None
        f = s/self.D if self.D > 1e-6 else 1.0
        return dict(yaw=a[0], shoulder=a[1], elbow=a[2], wrist_pitch=a[3],
                    wrist_roll=self.q0["wrist_roll"] + f*(self.above["wrist_roll"] - self.q0["wrist_roll"]), gripper=self.q0["gripper"])

    def obs(self, s, z, last, meas, n):
        along = float((meas[:2] - self.a[:2]) @ self.u)
        o = [s/max(self.D, 1.0), (self.D - s)/100, self.D/100, z/100, (z - self.b[2])/50, (self.b[2] - self.a[2])/50,
             (along - s)/20, (meas[2] - z)/20, last[0], last[1], n/MAX_STEPS]
        return np.array(o + list((self.req - z)/50) + list((self.sk - s)/100), np.float32)

    def dist(self, s, z):
        return math.hypot(self.D - s, self.b[2] - z)


def transfer(arm, above, act_fn, on_step=None, max_steps=MAX_STEPS, steps=(S_STEP, Z_STEP)):
    """Run the policy from the arm's goal (the lift-check pose) to `above`. act_fn(obs) -> action (2). on_step(n, ctx, s, z)
    may return True to stop (training: it touched something). Returns (arrived, steps, ctx)."""
    from rl_test import GoalStream
    from brain import fk
    from run_one import P
    q0 = dict(arm.goal)
    ctx = Ctx(arm, q0, above)
    ff = lambda q: {j: v + P.gravity_ff(q, arm.payload)[0].get(j, 0.0) for j, v in q.items()}
    gs = GoalStream(arm, DT, "carry")
    gs.start(ff(q0))
    if hasattr(act_fn, "bind"):                             # (the demonstration plans on this line first)
        act_fn.bind(arm, ctx)
    s, z, last = 0.0, float(ctx.a[2]), np.zeros(2)
    arrived, n, stopped = False, 0, False
    try:
        for n in range(max_steps):
            ang = arm.angles()
            meas = np.array(fk(*ang[:4]))
            o = ctx.obs(s, z, last, meas, n)
            act = np.clip(np.asarray(act_fn(o), float), -1, 1)
            s2 = float(np.clip(s + act[0]*steps[0], 0.0, ctx.D))
            z2 = float(np.clip(z + act[1]*steps[1], Z_MIN, Z_MAX))
            q = ctx.pose(s2, z2)
            if q is None:                                   # out of reach: stay where it was told to be
                s2, z2 = s, z
                q = ctx.pose(s, z) or dict(arm.goal)
            s, z, last = s2, z2, act
            gs.set(ff(q))
            arm.goal = q
            arm.w.run(DT)
            if on_step and on_step(n, ctx, s, z):
                stopped = True
                break
            if abs(s - ctx.D) < 4.0 and abs(z - ctx.b[2]) < 4.0:   # close enough: the scripted move below finishes it
                arrived = True
                break
    finally:
        gs.stop()
    if arrived:
        arm.sv.move(ff(dict(above)))
        arm.goal = dict(above)
        arm.settle()
    return arrived and not stopped, n + 1, ctx


class Demo:
    """B's planned path (DirectBuilder.plan) as a policy in the same action space: as far along the path as one step allows,
    slowing over the last stretch. Its episodes start the training (behaviour cloning)."""
    def __init__(self, steps=(S_STEP, Z_STEP)):
        self.ss, self.zs = steps

    def bind(self, arm, ctx):
        pts = arm.plan(ctx.a, ctx.b, loaded=True)
        sp = (pts[:, :2] - ctx.a[None, :2]) @ ctx.u
        zp = pts[:, 2]
        seg = np.r_[0, np.cumsum(np.hypot(np.diff(sp), np.diff(zp)))]
        self.L = seg[-1]
        self.fine = np.linspace(0, seg[-1], 400)
        self.S, self.Z = np.interp(self.fine, seg, sp), np.interp(self.fine, seg, zp)
        self.i, self.s, self.z = 0, self.S[0], self.Z[0]

    def __call__(self, o):
        S, Z, i0 = self.S, self.Z, self.i
        cap = max(3.0, 0.55*(self.L - self.fine[i0]))
        j = i0
        while j + 1 < len(S) and abs(S[j + 1] - self.s) <= min(self.ss*0.95, cap) and abs(Z[j + 1] - self.z) <= min(self.zs*0.95, cap):
            j += 1
        a = np.array([(S[j] - self.s)/self.ss, (Z[j] - self.z)/self.zs])
        self.i, self.s, self.z = j, S[j], Z[j]
        return a


# ------------------------------------------------------------------ C in a full stack
from xfer import DirectBuilder, down, Trouble   # noqa: E402


class LearnedBuilder(DirectBuilder):
    """C: B, with the loaded transfer to the pre-place pose done by the policy."""
    policy_path = BEST
    _pol = {}

    def carry(self, above):
        if not (down(self.goal) and down(above)):               # tilted (staging): B's way
            return super().carry(above)
        if self.policy_path not in self._pol:
            self._pol[self.policy_path] = Policy(self.policy_path)
        pol = self._pol[self.policy_path]
        arrived, n, ctx = transfer(self, above, pol.mean, steps=pol.steps)
        self.stats.setdefault("learned", []).append(dict(steps=n, arrived=bool(arrived)))
        if not arrived:                                         # it did not get there: B's planner finishes the move
            self.stats["learned_fallback"] = self.stats.get("learned_fallback", 0) + 1
            self.over(above)


# ------------------------------------------------------------------ post-grasp states
def snapshot(arm, put_args):
    """Everything needed to start the transfer again: the physics, the servo bus, and what the controller knows."""
    w = arm.w
    d = w.d
    tcp = d.site_xpos[w.m.site("tcp").id]*1000
    tb = w.truth()
    k = min((i for i in range(len(tb)) if tb[i]["color"] != "grey"), key=lambda i: math.hypot(tb[i]["x"] - tcp[0], tb[i]["y"] - tcp[1]))
    return dict(qpos=d.qpos.copy(), qvel=d.qvel.copy(), warm=d.qacc_warmstart.copy(), t=w.t, n=w.n, servos=copy.deepcopy(w.servos),
                rng=copy.deepcopy(w.rng.bit_generator.state), goal=dict(arm.goal), payload=arm.payload, in_hand=arm.in_hand,
                tall=np.array(getattr(arm.depth, "tall", np.zeros((0, 3)))), looks=getattr(arm.depth, "looks", 0),
                placed=list(getattr(arm, "placed", [])), put_args=tuple(put_args), k=k)


def collect_one(job):
    kind, seed, split = job
    import xfer
    caps = []
    class Cap(xfer.DirectBuilder):
        def put(self, x, y, pitch, close, base=0.0, h=30.0):
            if pitch == 90 and down(self.goal) and self.payload:
                s = snapshot(self, (x, y, pitch, close, base, h))
                caps.append(s)
            return super().put(x, y, pitch, close, base, h)
    orig = xfer.builder_class
    xfer.builder_class = lambda v: Cap
    try:
        blocks, colors, radial = xfer.scene(kind, seed)
        r, w = xfer.run_stack("stack3", seed, "B", kind=kind, log=lambda *a: None)
    finally:
        xfer.builder_class = orig
    for i, s in enumerate(caps):
        s.update(kind=kind, seed=seed, height=None, blocks=blocks, colors=colors, radial=radial, level=1.0, split=split, index=i,
                 good_stack=r["good"])
    return caps


def collect(split, cores):
    import multiprocessing as mp
    import xfer
    seeds = {"train": xfer.TRAIN_SEEDS, "val": xfer.VAL_SEEDS}[split]
    jobs = [(k, s, split) for s in seeds for k in ("open", "pillar")]
    os.makedirs(STATES, exist_ok=True)
    out, t0 = [], time.time()
    with mp.Pool(cores, maxtasksperchild=6) as pool:
        for i, caps in enumerate(pool.imap_unordered(collect_one, jobs)):
            out += caps
            if i % 20 == 0:
                print(f"[{i + 1}/{len(jobs)} {time.time() - t0:.0f} s] {len(out)} states", flush=True)
    pickle.dump(out, open(os.path.join(STATES, f"{split}.pkl"), "wb"))
    print(f"saved {len(out)} {split} states from {len(jobs)} stacks in {time.time() - t0:.0f} s")


# ------------------------------------------------------------------ the training environment
class Env:
    """Restores a post-grasp state into a cached world (one per scene) and runs one learned transfer + the scripted placement."""
    def __init__(self):
        self.cache = {}

    def restore(self, st):
        import mujoco
        import xfer
        from run_one import make, P
        from world import Clock
        key = (st["kind"], st["seed"])
        if key not in self.cache:
            if len(self.cache) > 64:
                self.cache.pop(next(iter(self.cache)))
            w = make(st["blocks"], st["seed"], st["level"], st["radial"])
            arm = LearnedBuilder(w, lambda *a: None)
            self.cache[key] = (w, arm)
        w, arm = self.cache[key]
        d = w.d
        d.qpos[:], d.qvel[:], d.qacc_warmstart[:] = st["qpos"], st["qvel"], st["warm"]
        d.qfrc_applied[:] = 0
        w.t, w.n, w.servos = st["t"], st["n"], copy.deepcopy(st["servos"])
        w.rng.bit_generator.state = copy.deepcopy(st["rng"])
        w.tickers, w.on_step, w.out, w.lowest_pad_mm = [], None, b"", 1e9
        mujoco.mj_forward(w.m, d)
        P.time = Clock(w)
        arm.goal, arm.payload, arm.in_hand = dict(st["goal"]), st["payload"], st["in_hand"]
        arm.depth.tall, arm.depth.looks, arm.placed = np.array(st["tall"]), st["looks"], [tuple(p) for p in st["placed"]]
        arm.stats = dict(planned=0, planner_fallback=0, check_fallback=0, transfers=[])
        return w, arm

    def episode(self, st, act_fn, stop_on_touch=True, steps=(S_STEP, Z_STEP)):
        """Returns dict(obs, act, rew, success, outcome, steps, t_transfer, t_total, hits, path)."""
        w, arm = self.restore(st)
        k = st["k"]
        tb0 = w.truth()
        carried = w.m.geom(f"block{k}").id
        others = {w.m.geom(f"block{i}").id: i for i in range(len(tb0)) if i != k}
        arm_bodies = set(range(1, w.m.nbody)) - {w.m.geom_bodyid[g] for g in list(others) + [carried]}
        hits = []
        live = dict(on=True)

        def watch():                                          # every 20 ms during the transfer: touching anything else?
            if not live["on"]:
                return
            for c in w.d.contact[:w.d.ncon]:
                g1, g2 = c.geom1, c.geom2
                for a_, b_ in ((g1, g2), (g2, g1)):
                    if a_ in others and (b_ == carried or w.m.geom_bodyid[b_] in arm_bodies):
                        hits.append((w.t, tb0[others[a_]]["color"]))
        w.tickers.append(watch)
        rec = dict(obs=[], act=[], d=[], path=[])
        t0 = w.t

        class act_rec:                                        # records what it saw and did; passes bind() on
            def __call__(self_, o):
                a = act_fn(o)
                rec["obs"].append(o)
                rec["act"].append(np.asarray(a, np.float32))
                return a
        if hasattr(act_fn, "bind"):
            act_rec.bind = lambda self_, arm_, ctx_: act_fn.bind(arm_, ctx_)
        act_rec = act_rec()

        def on_step(n, ctx, s, z):
            rec["d"].append(ctx.dist(s, z))
            b = w.truth()[k]
            rec["path"].append((w.t - t0, float(b["x"]), float(b["y"]), float(b["z"] - b["h"]/2)))
            if b["z"] - b["h"]/2 < 1.5:                       # dragging it along the table counts as a touch
                hits.append((w.t, "table"))
            return stop_on_touch and bool(hits)

        info = dict(arrived=False)
        orig_carry = LearnedBuilder.carry

        def carry(self_, above):
            a = dict(above)
            info["d0"] = Ctx(self_, self_.goal, a).dist(0.0, float(self_.tip(self_.goal)[2]))
            arrived, n, ctx = transfer(self_, a, act_rec, on_step, steps=steps)
            info.update(arrived=arrived, steps=n, t_transfer=w.t - t0)
            live["on"] = False
            if not arrived:
                raise Trouble("touched something" if hits else "did not get there in time")
        outcome = "placed"
        arm.carry = carry.__get__(arm)
        try:
            arm.put(*st["put_args"])
        except Trouble as e:
            outcome = str(e)
        finally:
            live["on"] = False
            del arm.carry
            w.tickers = []
        success = False
        if outcome == "placed":
            w.run(0.6)
            tb = w.truth()
            b = tb[k]
            dest = st["put_args"][:2]                          # where put() was told to set it down (the stack, or a staging spot)
            moved = max(math.hypot(tb[i]["x"] - tb0[i]["x"], tb[i]["y"] - tb0[i]["y"]) + abs(tb[i]["z"] - tb0[i]["z"])
                        + (99 if tb0[i]["upright"] and not tb[i]["upright"] else 0)        # (the tall pillar never reads upright)
                        for i in range(len(tb)) if i != k)
            below = [o for i, o in enumerate(tb) if i != k and o["color"] != "grey" and abs(o["x"] - b["x"]) < 20 and abs(o["y"] - b["y"]) < 20
                     and o["z"] < b["z"]]
            base = max((o["z"] + o["h"]/2 for o in below), default=0.0)
            under = max(below, key=lambda o: o["z"]) if below else None
            off = math.hypot(b["x"] - (under["x"] if under else dest[0]), b["y"] - (under["y"] if under else dest[1]))
            twist = abs((b["yaw"] - (under["yaw"] if under else b["yaw"]) + 45) % 90 - 45)
            success = bool(b["upright"] and abs(b["z"] - (base + b["h"]/2)) < 2.5 and off < 8.0 and twist < 12.0
                           and math.hypot(b["x"] - dest[0], b["y"] - dest[1]) < 15 and moved < 3.0 and not hits)
            if not success:
                outcome = "misplaced" if moved < 3.0 and not hits else ("knocked something" if moved >= 3.0 else "touched something")
        n = len(rec["act"])
        rew = np.full(n, -TIME_COST*DT, np.float32)
        dprev = info.get("d0", rec["d"][0] if rec["d"] else 0.0)
        for i, dd in enumerate(rec["d"]):
            rew[i] += SHAPE*(dprev - dd)
            dprev = dd
        if n:
            rew[-1] += WIN if success else LOSE
            if success:                                       # the settle + placement it left behind costs time too
                rew[-1] -= TIME_COST*max(0.0, (w.t - t0) - n*DT - PLACE_S)
        return dict(obs=np.array(rec["obs"], np.float32).reshape(n, OBS_N), act=np.array(rec["act"], np.float32).reshape(n, 2),
                    rew=rew, success=success, outcome=outcome, steps=n, t_transfer=info.get("t_transfer", w.t - t0),
                    t_total=w.t - t0, hits=len(hits), hit_what=sorted({c for _, c in hits}), path=rec["path"], kind=st["kind"], seed=st["seed"])


# ------------------------------------------------------------------ the worker process (talks to xfer_train.py)
from xfer_wire import pack, unpack, send, recv   # noqa: E402,F401


def worker():
    chan_in = sys.stdin.buffer
    chan_out = os.fdopen(os.dup(1), "wb")
    os.dup2(2, 1)                                             # anything printed goes to the log, not into the channel
    sys.stdout = sys.stderr
    states = {s: pickle.load(open(os.path.join(STATES, f"{s}.pkl"), "rb")) for s in ("train", "val")
              if os.path.exists(os.path.join(STATES, f"{s}.pkl"))}
    env = Env()
    while True:
        req = recv(chan_in)
        if req is None or req.get("cmd") == "quit":
            break
        rng = np.random.default_rng(int(req["seed"]))
        steps = (float(req.get("s_step", S_STEP)), float(req.get("z_step", Z_STEP)))
        pol = Policy(weights={k[2:]: v for k, v in req.items() if k.startswith("w_")}) if req["mode"] != "demo" else None
        eps = []
        for idx in req["states"]:
            st = states[req["split"]][int(idx)]
            logps = []
            if req["mode"] == "demo":
                fn = Demo(steps)
            elif req["mode"] == "mean":
                fn = pol.mean
            else:
                def fn(o, pol=pol, logps=logps):
                    a, lp = pol.sample(o, rng)
                    logps.append(lp)
                    return a
            try:
                e = env.episode(st, fn, stop_on_touch=bool(req.get("stop_on_touch", True)), steps=steps)
            except Exception as ex:                           # never kill the run: count it as a failed episode
                e = dict(obs=np.zeros((0, OBS_N), np.float32), act=np.zeros((0, 2), np.float32), rew=np.zeros(0, np.float32),
                         success=False, outcome=f"crash {type(ex).__name__}: {ex}", steps=0, t_transfer=0.0, t_total=0.0, hits=0,
                         path=[], kind=st["kind"], seed=st["seed"])
            e["logp"] = np.array(logps, np.float32)
            e["state"] = int(idx)
            eps.append(e)
        out = {}
        for i, e in enumerate(eps):
            for k, v in e.items():
                out[f"e{i}_{k}"] = v if isinstance(v, np.ndarray) else v
        out["n"] = len(eps)
        send(chan_out, out)


def check(n=6):
    """Restore states and hold still for 0.24 s (two decisions with the goal unchanged): the cube must stay in the hand."""
    states = pickle.load(open(os.path.join(STATES, "train.pkl"), "rb"))
    env = Env()
    for st in states[:n]:
        w, arm = env.restore(st)
        k = st["k"]
        tcp0 = w.d.site_xpos[w.m.site("tcp").id]*1000
        b0 = w.truth()[k]
        rel0 = np.array([b0["x"], b0["y"], b0["z"]]) - tcp0
        w.run(0.24)                                           # (the servo goals, gravity help included, came back with the state)
        tcp1 = w.d.site_xpos[w.m.site("tcp").id]*1000
        b1 = w.truth()[k]
        rel1 = np.array([b1["x"], b1["y"], b1["z"]]) - tcp1
        print(f"{st['kind']} {st['seed']} block {st['k']}: tool point moved {np.linalg.norm(tcp1 - tcp0):.2f} mm, cube in the hand moved "
              f"{np.linalg.norm(rel1 - rel0):.2f} mm, holding (servo check) {arm.holding()}")


if __name__ == "__main__":
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd == "collect":
        collect(opts.get("split", "train"), int(opts.get("cores", 10)))
    elif cmd == "worker":
        worker()
    elif cmd == "check":
        check()
    else:
        print(__doc__)
