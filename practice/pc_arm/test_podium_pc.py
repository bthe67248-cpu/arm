"""Podium jobs in real time through the PC link, judged by the truth (about 3.5 minutes each).

    python test_podium_pc.py              six jobs
    python test_podium_pc.py award 5 fix 6
"""
import sys
import time

import run_pc
from test_pc import Fake

if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if "=" not in x]
    more = [x for x in sys.argv[1:] if "=" in x]
    todo = list(zip(a[::2], a[1::2])) or [("award", "5"), ("fix", "6"), ("heights", "7"), ("crowded", "8"), ("award", "9"), ("fix", "10")]
    won = 0
    for job, seed in todo:
        with Fake("podium", job, "hidden", seed) as fake:
            t, lines = time.time(), []
            good, arm = run_pc.main(["fake", "podium", job, "seed=" + seed, *more], log=lines.append, fake=fake)
            time.sleep(0.5)
            j = fake("judge")
            won += j["good"]
            print(f"{job} {seed}: {'GOOD' if j['good'] else 'FAILED'} (the arm says {'done' if good else 'not done'}); {time.time() - t:.0f} s; worst {j['off']:.1f} mm {j['what']}; "
                  f"refused moves {getattr(arm, 'refused', 0)}; {getattr(arm, 'counts', {})}; time the PC could not keep up: {j['skipped']:.1f} s", flush=True)
            if not (j["good"] and good):
                print("      " + "\n      ".join(lines[-14:]), flush=True)
    print(f"{won} of {len(todo)} really good")
