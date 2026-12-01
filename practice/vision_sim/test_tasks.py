"""Every block job on many random tables, scored against the truth.

    python test_tasks.py 40                all six jobs, 40 tables each (about 15 minutes)
    python test_tasks.py 10 stack3         one job
    python test_tasks.py 10 stack3 policy=g12      with the learned policy doing the grabbing
"""
import multiprocessing as mp
import sys

from tasks import *


def job(a):
    task, seed, policy = a
    log = []
    try:
        r, _ = run_task(task, seed, log=log.append, policy=policy)
        r["log"] = log
        return r
    except Exception as e:
        return dict(task=task, seed=seed, claim=False, good=False, what=f"CRASH {type(e).__name__}: {e}", t=0, low=99, log=log)


if __name__ == "__main__":
    n = next((int(a) for a in sys.argv[1:] if a.isdigit()), 40)
    only = [a for a in sys.argv[1:] if a in TASKS] or TASKS
    policy = next((a[7:] for a in sys.argv if a.startswith("policy=")), None)
    with mp.Pool(4) as pool:
        for task in only:
            rs = pool.map(job, [(task, s, policy) for s in range(n)], 1)
            g = [r for r in rs if r["good"]]
            off = np.array([r["off"] for r in g]) if g else np.array([np.nan])
            print(f"{task}: {len(g)} of {n}; off center/crooked middle {np.median(off):.1f} mm, worst {off.max():.1f}; time {np.mean([r['t'] for r in rs]):.0f} s; "
                  f"lowest pads {min(r['low'] for r in rs):.1f} mm; said done but wasn't {sum(r['claim'] and not r['good'] for r in rs)}; "
                  f"done but didn't know {sum(r['good'] and not r['claim'] for r in rs)}", flush=True)
            for r in rs:
                if not r["good"]:
                    print(f"     seed {r['seed']} claim {r['claim']}: {r.get('what') or {k: round(float(r[k]), 1) for k in ('off', 'gap', 'turn') if k in r}} | {' / '.join(x.strip() for x in r['log'][-3:])[:220]}", flush=True)
