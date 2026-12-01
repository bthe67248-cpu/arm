"""How good is the calibration? The truth is used here only, for scoring.

    python calib_test.py 12            12 arms, likely errors
    python calib_test.py 12 bad        errors doubled
    python calib_test.py 12 first=100  other arms
"""
import multiprocessing as mp
import sys

import podium
from podium import *
import calib as C
import real_servo as R
import steady as ST

KEEP = os.path.join(HERE, "calib_data")


def prepare(seed, level, more, zero=1.0):
    """An arm with hidden errors, and one trophy on a bare table."""
    P.gravity_ff = ST._gravity
    rng = np.random.default_rng(seed + 5)
    x, y = C.SPOTS[0]
    b = dict(x=x + float(rng.uniform(-8, 8)), y=y + float(rng.uniform(-8, 8)), yaw=float(rng.uniform(-40, 40)), w=24.0, h=30.0, color="gold", kind="trophy")
    w = R.RealWorld([b], seed, level, bool(rng.integers(2)), V=6.0, P=48, amps=R.LIMITS, more=more)
    for g in range(w.m.ngeom):                                 # the podium is not on the table
        if w.m.geom(g).name.startswith("step"):
            w.m.geom_contype[g] = w.m.geom_conaffinity[g] = 0
            w.m.geom_rgba[g][3] = 0
            w.m.geom_pos[g][2] -= 0.2
            w.m.geom_conaffinity[g] = 0
    w.err.zero_deg = [z*zero for z in w.err.zero_deg]           # joints zeroed more carelessly
    logs = []
    arm = Master(w, logs.append)
    arm.bare_table = True
    ST.steady(arm)
    C.attach(arm)
    arm.start()
    return w, arm, b, rng, logs


def place(w, x, y, yaw):
    a = w.m.joint("block0_free").qposadr[0]
    w.d.qpos[a:a+7] = [x/1000, y/1000, 0.0155 + w.table_z(x, y)/1000, math.cos(yaw/2), 0, 0, math.sin(yaw/2)]
    v = w.m.joint("block0_free").dofadr[0]
    w.d.qvel[v:v+6] = 0
    w.run(0.3)


TRY = [(110.0, 75.0), (140.0, 20.0), (95.0, -110.0), (125.0, -60.0), (75.0, 125.0), (150.0, -10.0)]      # none of them is a calibration spot


def exam(w, arm, rng, shape=True):
    """1. see a trophy, go above it: how far is the tip from it?  2. where it thinks the tip is, against where it is.  3. the A010's place."""
    e, tip, dep, tall = [], [], [], []
    for x, y in TRY:
        x, y, yaw = x + rng.uniform(-5, 5), y + rng.uniform(-5, 5), math.radians(rng.uniform(-40, 40))
        place(w, x, y, yaw)
        arm.park()
        bl = arm.depth.blocks(8)[0]
        b = min(bl, key=lambda b: math.hypot(b["x"] - x, b["y"] - y), default=None)
        if not b:
            continue
        dep.append(math.hypot(b["x"] - x, b["y"] - y))
        tall.append(abs(b["h"] - 30))
        t = arm.precise(dict(b, w=26.0, z0=0.0, step=0, cls=0, exact=False))
        p = arm.pose_for(t["x"], t["y"], 45, 90)
        if not p:
            continue
        arm.over(dict(p, gripper=25.0))
        w.run(0.3)
        real, tr = w.d.site_xpos[S.site_id(w.m)]*1000, w.truth()[0]
        e.append(math.hypot(real[0] - tr["x"], real[1] - tr["y"]))
        from arm_math import fk
        tip.append(np.array(fk(*arm.angles()[:4])) - real - [0, 0, arm.cal.plane(real[0], real[1]) - w.table_z(real[0], real[1])])
    tip = np.array(tip)
    return dict(go=e, tip=list(np.linalg.norm(tip[:, :2], axis=1)), z=list(np.abs(tip[:, 2])), dep=dep, tall=tall)


def one(a):
    seed, level, more, zero = a
    try:
        w, arm, b, rng, logs = prepare(seed, level, more, zero)
        w.nudge(0, 600, 0)
        arm.learn_table()
        place(w, b["x"], b["y"], math.radians(b["yaw"]))
        arm.shape = None
        before = exam(w, arm, np.random.default_rng(seed + 77))
        place(w, b["x"], b["y"], math.radians(b["yaw"]))
        t0, r0 = w.t, w.reads
        model, rms = C.full(arm, C.SPOTS[0], 0, log=logs.append)
        took = w.t - t0
        arm.shape = C.TROPHY
        arm.looks, arm.steady['fine'] = 10, True
        after = exam(w, arm, np.random.default_rng(seed + 77))
        os.makedirs(KEEP, exist_ok=True)
        import pickle
        C.save(arm, os.path.join(KEEP, f"{seed}_{level}_{more}.json"))
        pickle.dump(dict(data=arm.cal_data, where=arm.cal_where, seen=arm.cal_seen, zero=w.err.zero_deg, wob=w.wob, lens=w.lens, links=w.links, touches=arm.cal_touches, pad=w.pad_mm, flex=w.flex, tilt=w.tilt, held=arm.cal_heldout,
                         cam=(w.err.wrist_mm, w.err.wrist_deg), p=model.p), open(os.path.join(KEEP, f"{seed}_{level}_{more}.pkl"), "wb"))
        return seed, before, after, rms, took, logs
    except Exception as e:
        import traceback
        return seed, None, None, f"{type(e).__name__}: {e} {traceback.format_exc(limit=-3)[-300:]}", 0, []


def report(seeds, level, more, cores=5, zero=1.0):
    with mp.Pool(cores) as pool:
        rs = pool.map(one, [(s, level, more, zero) for s in seeds], 1)
    for r in rs:
        if r[1] is None:
            print("  ", r[0], r[3], flush=True)
    good = [r for r in rs if r[1]]
    print(f"{len(good)} of {len(rs)} arms calibrated; pictures agree within {np.mean([r[3] for r in good]):.2f} px; it took {np.mean([r[4] for r in good])/60:.1f} min of arm time")
    for k, name in (("go", "look and go above it"), ("tip", "where the tip is, sideways"), ("z", "where the tip is, height"), ("dep", "the A010 alone"), ("tall", "height by the A010")):
        for r in good:
            assert r[1][k] is not None
        a, b = np.concatenate([r[1][k] for r in good]), np.concatenate([r[2][k] for r in good])
        print(f"   {name:28} {a.mean():5.2f} -> {b.mean():5.2f} mm   (19 of 20 under {np.percentile(a, 95):4.1f} -> {np.percentile(b, 95):4.1f}; worst {a.max():4.1f} -> {b.max():4.1f})", flush=True)


if __name__ == "__main__":
    n = next((int(a) for a in sys.argv[1:] if a.isdigit()), 10)
    opts = dict(a.split("=") for a in sys.argv[1:] if "=" in a)
    f = int(opts.get("first", 0))
    report(range(f, f + n), 2.0 if "bad" in sys.argv else 1.0, float(opts.get("more", 2.0 if "bad" in sys.argv else 1.0)), int(opts.get("cores", 5)), float(opts.get("zero", 1.0)))
