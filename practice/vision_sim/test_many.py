"""Many random blocks and deliberate trouble. Scored against the truth, which the controller never sees.

    python test_many.py            100 random blocks, with and without the wrist camera (about 6 minutes)
    python test_many.py trouble    things going wrong
    python test_many.py random 20  only 20 random blocks
"""
import multiprocessing as mp
import sys
import traceback

from run_one import *


def job(a):
    kind, seed, opt = a
    try:
        return run(kind, seed, opt)
    except Exception as e:
        return dict(kind=kind, seed=seed, claim=False, good=False, err=999, why=f"CRASH {type(e).__name__}: {e} {traceback.format_exc(limit=-2)[-200:]}", low=0, t=0, tries=0)


def run(kind, seed, opt):
    rng = np.random.default_rng(seed + 10000)
    block = random_block(rng)
    log = []
    blocks, color = [block], block["color"]
    if kind == "three colors":
        while len(blocks) < 3:
            b = random_block(rng, [c for c in CLASSES if c not in [k["color"] for k in blocks]][0])
            if all(math.hypot(b["x"] - k["x"], b["y"] - k["y"]) > 75 for k in blocks):
                blocks.append(b)
        rng.shuffle(blocks)
    if kind == "too wide":
        block["w"], block["h"] = 46.0, 34.0
    if kind == "out of reach":
        block["x"], block["y"] = 305.0, 95.0
    w = make(blocks, seed, opt.get("level", 1.0), bool(rng.integers(2)))
    if kind == "slippery":
        for g in range(w.m.ngeom):
            n = w.m.geom(g).name
            if n.startswith(("block", "pad")):
                w.m.geom_friction[g][0] = 0.03
    if kind == "heavy":
        w.m.body_mass[w.m.body("block0").id] = 0.12
        mujoco.mj_setConst(w.m, mujoco.MjData(w.m))
    arm = Arm(w, log.append)
    arm.start()
    arm.learn_table()
    if kind != "no block":
        bring(w)
    before = [dict(b) for b in w.truth()]
    if kind == "blind wrist camera":
        arm.wrist.cam.ser.port.detect = lambda rgb: []
    if kind == "unplugged wrist camera":
        arm.wrist.cam.ser.port.readline = lambda: b""
    if kind == "unplugged A010":
        arm.depth.cam.ser.port.read = lambda n: b""
    if kind == "dead A010":
        arm.depth.cam.ser.port._frame = lambda: bytes(10020)             # rubbish without a frame in it: must not hang forever
    if opt.get("a010_only"):
        arm.closer_look = lambda b, cls=None: dict(b, yaw=0.0, cls=0, rms=0.0)
    nudge = None
    if kind == "nudged":
        nudge = lambda n: w.nudge(0, *(rng.normal(0, 12, 2))) if n == 1 else None
    if kind == "knocked after looking":
        old = arm.pick

        def pick(b, seen=[0]):
            seen[0] += 1
            if seen[0] == 1:
                w.nudge(0, 45, 0)
            return old(b)
        arm.pick = pick
    if kind == "servo fault":
        def step(world):
            if world.t > 16:
                world.servos[22]["err"] = 1 << 5
        w.on_step = step
    fault = None
    try:
        claim = arm.pick_and_place(color, DROP, tries=opt.get("tries", 4), before_look=nudge)
    except P.ServoError as e:
        claim, fault = False, str(e)
    k = [i for i, b in enumerate(blocks) if b["color"] == color][0]
    t = w.truth()
    err = math.hypot(t[k]["x"] - DROP[0], t[k]["y"] - DROP[1])
    others = max([math.hypot(a["x"] - b["x"], a["y"] - b["y"]) for i, (a, b) in enumerate(zip(t, before)) if i != k], default=0)
    good = err < 10 and t[k]["upright"] and abs(t[k]["z"] - blocks[k]["h"]/2) < 2
    return dict(kind=kind, seed=seed, claim=claim, good=good, err=err, low=w.lowest_pad_mm, t=w.t, others=others,
                tries=sum(l.startswith("try") for l in log), why=fault or (log[-1].strip() if log else ""), r=math.hypot(block["x"], block["y"]), log=log)


def report(name, rs):
    g = [r for r in rs if r["good"]]
    e = np.array([r["err"] for r in g]) if g else np.array([np.nan])
    print(f"{name}: {len(g)} of {len(rs)} placed; error middle {np.median(e):.1f} mm, worst {e.max():.1f}; "
          f"first try {sum(r['tries'] == 1 for r in g)}; lowest pads {min(r['low'] for r in rs):.1f} mm; "
          f"said done but wasn't: {sum(r['claim'] and not r['good'] for r in rs)}; done but didn't know: {sum(r['good'] and not r['claim'] for r in rs)}", flush=True)
    for r in rs:
        if not r["good"]:
            print(f"     seed {r['seed']}: claim {r['claim']}, {r['err']:.0f} mm off, reach {r.get('r', 0):.0f}: {r['why'][:150]}", flush=True)


if __name__ == "__main__":
    n = next((int(a) for a in sys.argv[1:] if a.isdigit()), 100)
    with mp.Pool(4) as pool:
        if "trouble" not in sys.argv:
            report(f"{n} random blocks", pool.map(job, [("random", s, {}) for s in range(n)], 1))
            if "random" not in sys.argv:
                report(f"{n//2} without the wrist camera (A010 only, one try)", pool.map(job, [("random", s, dict(a010_only=True, tries=1)) for s in range(n//2)], 1))
                report(f"{n//2} with it, one try", pool.map(job, [("random", s, dict(tries=1)) for s in range(n//2)], 1))
        else:
            for kind, k, opt in (("nudged", 12, {}), ("knocked after looking", 8, {}), ("three colors", 12, {}), ("no block", 4, {}), ("too wide", 4, dict(tries=2)),
                                 ("out of reach", 4, dict(tries=2)), ("blind wrist camera", 4, dict(tries=2)), ("unplugged wrist camera", 2, dict(tries=2)), ("dead A010", 2, dict(tries=2)), ("unplugged A010", 2, dict(tries=2)), ("slippery", 4, dict(tries=2)), ("heavy", 6, {}),
                                 ("servo fault", 4, {}), ("random", 20, dict(level=2.0))):
                rs = pool.map(job, [(kind, 500 + s, opt) for s in range(k)], 1)
                report(kind + (" with double the errors" if opt.get("level") == 2.0 else ""), rs)
                if kind == "three colors":
                    print(f"     other blocks moved at most {max(r['others'] for r in rs):.1f} mm")
