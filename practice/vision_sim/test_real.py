"""The podium jobs with XGO's servos, 6.0 V, the current limits, bending parts and a tilted table. Judged by the truth.

    python test_real.py 8                         all four jobs, 8 arms each, calibrated (the calibration of every arm is done once and kept)
    python test_real.py 8 plain                   as it was before lesson 21: no corrections, no calibration
    python test_real.py 8 first=7000 bad          doubled errors, other arms
    python test_real.py 8 hand                    the podium was put down by hand, some millimeters off and a bit turned
    python test_real.py 8 award grab=grab5_b only     only the learned grab (no script)
"""
import multiprocessing as mp
import sys
import traceback

import podium
import real_servo as R
from podium import *

KEEP = os.path.join(HERE, "calib_data")


def job(a):
    name, seed, level, o = a
    log = []
    real = dict(V=6.0, P=o.get("P", 48), amps=R.LIMITS, more=level)
    try:
        skills = (o["grab"], "place" if o["plain"] else None)
        cal = False if o["plain"] else os.path.join(KEEP, f"{seed}_{float(level)}_{float(level)}.json")
        if o["plain"]:                                         # (P.gravity_ff as it was, nothing added)
            podium.Master.FLAT = 4.5
            import steady
            podium.P.gravity_ff = steady._gravity
            steady.steady = lambda arm: setattr(arm, "steady", {})
        else:
            import steady
            podium.P.gravity_ff = steady._gravity
        podium.FALLBACK = o["grab"]
        if o["only"]:
            podium.Master.take_script = False
        h = np.random.default_rng(seed + 333)
        hand = [float(h.normal(0, 2.5)*level), float(h.normal(0, 2.5)*level), float(h.normal(0, 1.5)*level)] if o["hand"] else None
        r, w = run_job(name, seed, level, log.append, skills=skills, cal=cal, real=real, hand=hand)
        off = [math.hypot(t["x"] - getattr(w, "spots", SPOT)[r2][0], t["y"] - getattr(w, "spots", SPOT)[r2][1]) for t, r2 in ((t, set_up(name, seed)[1][t["color"]]) for t in w.truth())] if r["good"] else []
        return dict(r, log=log, offs=off, waits=getattr(w, "x", 0))
    except Exception as e:
        return dict(job=name, seed=seed, claim=False, good=False, what=f"CRASH {type(e).__name__}: {e} {traceback.format_exc(limit=-2)[-260:]}", t=0, low=99, off=0, learned=0,
                    script=0, moves=0, log=log, offs=[])


def ensure(seeds, level, cores):
    need = [s for s in seeds if not os.path.exists(os.path.join(KEEP, f"{s}_{float(level)}_{float(level)}.json"))]
    if need:
        import calib_test
        calib_test.report(need, level, level, cores)


def low95(k, n):
    """The true rate is at least this, 19 times out of 20 (Clopper-Pearson, one side)."""
    if k == 0:
        return 0.0
    lo, hi = 0.0, 1.0
    for _ in range(50):
        p = (lo + hi)/2
        tail = sum(math.comb(n, i)*p**i*(1 - p)**(n - i) for i in range(k, n + 1))
        lo, hi = (p, hi) if tail < 0.05 else (lo, p)
    return lo


if __name__ == "__main__":
    n = next((int(a) for a in sys.argv[1:] if a.isdigit()), 8)
    opts = dict(a.split("=") for a in sys.argv[1:] if "=" in a)
    o = dict(grab=opts.get("grab", "grab3_a" if "plain" in sys.argv else "grab5_b"), plain="plain" in sys.argv, only="only" in sys.argv, hand="hand" in sys.argv)
    first, level, cores = int(opts.get("first", 7000)), 2.0 if "bad" in sys.argv else 1.0, int(opts.get("cores", 6))
    jobs, seeds = [a for a in sys.argv[1:] if a in JOBS] or list(JOBS), range(first, first + n)
    if not o["plain"]:
        ensure(seeds, level, cores)
    allr = []
    with mp.Pool(cores) as pool:
        for name in jobs:
            rs = pool.map(job, [(name, s, level, o) for s in seeds], 1)
            allr += rs
            off = np.concatenate([r["offs"] for r in rs]) if any(r["offs"] for r in rs) else np.array([99.0])
            print(f"{name}{' plain' if o['plain'] else ''}{' bad' if level > 1 else ''}: {sum(r['good'] for r in rs)} of {n}; off {np.median(off):.1f} mm typical, {off.max():.1f} worst; "
                  f"grabs script {sum(r['script'] for r in rs)} learned {sum(r['learned'] for r in rs)}; {np.mean([r['t'] for r in rs]):.0f} s; lowest pads {min(r['low'] for r in rs):.1f}; "
                  f"said done but wasn't {sum(r['claim'] and not r['good'] for r in rs)}; done but didn't know {sum(r['good'] and not r['claim'] for r in rs)}", flush=True)
            for r in rs:
                if not (r["good"] and r["claim"]):
                    print(f"     seed {r['seed']} claim {r['claim']}: {r['what']} | {' / '.join(x.strip() for x in r['log'][-5:])[:330]}", flush=True)
    k, m = sum(r["good"] for r in allr), len(allr)
    off = np.concatenate([r["offs"] for r in allr])
    print(f"TOTAL {k} of {m} (at least {100*low95(k, m):.0f} %, 19 times out of 20); off {np.median(off):.2f} mm typical, 19 of 20 under {np.percentile(off, 95):.1f}, worst {off.max():.1f}; "
          f"false done {sum(r['claim'] and not r['good'] for r in allr)}")
