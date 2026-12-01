"""Every podium job on many random tables, scored against the truth.

    python test_podium.py 24              all four jobs
    python test_podium.py 24 fix script   one job, without the learned skills
"""
import multiprocessing as mp
import sys
import traceback

from podium import *


def job(a):
    name, seed, skills, level = a
    log = []
    try:
        r, _ = run_job(name, seed, level, log.append, skills=skills)
    except Exception as e:
        r = dict(job=name, seed=seed, claim=False, good=False, what=f"CRASH {type(e).__name__}: {e} {traceback.format_exc(limit=-2)[-160:]}", t=0, low=99, off=0, learned=0, script=0, moves=0)
    return dict(r, log=log)


if __name__ == "__main__":
    n = next((int(a) for a in sys.argv[1:] if a.isdigit()), 24)
    opts = dict(a.split("=") for a in sys.argv[1:] if "=" in a)              # grab=grab3_a place=place2_a first=100 cores=5
    skills = None if "script" in sys.argv else (opts.get("grab", "grab3_a"), opts.get("place", "place"))
    first = int(opts.get("first", 0))
    level = 2.0 if "double" in sys.argv else 1.0
    with mp.Pool(int(opts.get("cores", 5))) as pool:
        for name in [a for a in sys.argv[1:] if a in JOBS] or JOBS:
            rs = pool.map(job, [(name, s, skills, level) for s in range(first, first + n)], 1)
            g = [r for r in rs if r["good"]]
            print(f"{name}{' ' + '+'.join(skills) if skills else ' (script)'}{' double errors' if level > 1 else ''}: {len(g)} of {n}; worst {max([float(r['off']) for r in g], default=0):.1f} mm off; {np.mean([r['t'] for r in rs]):.0f} s, "
                  f"{np.mean([r['moves'] for r in rs]):.1f} moves; grabs learned {sum(r['learned'] for r in rs)} script {sum(r['script'] for r in rs)}; lowest pads {min(r['low'] for r in rs):.1f}; "
                  f"said done but wasn't {sum(r['claim'] and not r['good'] for r in rs)}; done but didn't know {sum(r['good'] and not r['claim'] for r in rs)}", flush=True)
            for r in rs:
                if not (r["good"] and r["claim"]):
                    print(f"     seed {r['seed']} claim {r['claim']}: {r['what']} | {' / '.join(x.strip() for x in r['log'][-4:])[:260]}", flush=True)
