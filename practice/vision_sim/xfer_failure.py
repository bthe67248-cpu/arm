"""Film a learned-transfer failure: search the validation post-grasp states for one where C (the mean action, no noise)
fails, then run that state again twice, C and the demonstration (B's planned path, stepped), and put them side by side.

    python xfer_failure.py [policy=...] [want=touched|misplaced|any]  ->  cad_v4/out/transfer/video/learned_failure.mp4
"""
import os
import pickle
import sys

import cv2
import numpy as np

import xfer_learn as L
from xfer_video import view, PW, PH


def film(env, st, fn, steps):
    w, arm = env.restore(st)
    frames = []
    # episode() resets the tickers after restore; film from on_step instead: wrap World.run for this episode
    run0 = type(w).run

    def run(self, seconds):
        k = max(1, int(round(seconds/0.04)))
        for _ in range(k):
            run0(self, seconds/k)
            frames.append((self.t, view(self)))
    type(w).run = run
    try:
        e = env.episode(st, fn, steps=steps)
    finally:
        type(w).run = run0
    w.run(0.6)
    frames.append((w.t, view(w)))
    t0 = frames[0][0]
    return e, [(t - t0, f) for t, f in frames]


def main():
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    pol = L.Policy(opts.get("policy", L.BEST))
    want = opts.get("want", "any")
    states = pickle.load(open(os.path.join(L.STATES, "val.pkl"), "rb"))
    env = L.Env()
    found = None
    for i, st in enumerate(states):
        e = env.episode(st, pol.mean, steps=pol.steps)
        if not e["success"] and (want == "any" or want in e["outcome"]) and                 (opts.get("only_c") != "1" or env.episode(st, L.Demo(pol.steps), steps=pol.steps)["success"]):
            found = i
            print(f"state {i} ({st['kind']} {st['seed']}, block {st['k']}): {e['outcome']} {e['hit_what']}")
            break
    if found is None:
        print("no failure found")
        return
    st = states[found]
    ec, fc = film(env, st, pol.mean, pol.steps)
    ed, fd = film(env, st, L.Demo(pol.steps), pol.steps)
    T = max(fc[-1][0], fd[-1][0])
    out = os.path.join(L.OUT, "video", opts.get("name", "learned_failure") + ".mp4")
    v = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), 25, (2*PW, PH + 60))
    put = lambda img, s, xy, k=0.6, c=(235, 235, 235), th=1: cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, k, c, th, cv2.LINE_AA)
    times = np.arange(0, T + 1.0, 0.04)
    for s in np.concatenate([times, np.repeat(times[-1:], 25)]):       # play at real time, then hold 1 s
        canvas = np.full((PH + 60, 2*PW, 3), 18, np.uint8)
        for i, (fr, e, name) in enumerate(((fc, ec, "C learned transfer"), (fd, ed, "B's planned path (the demonstration)"))):
            j = int(np.clip(np.searchsorted([t for t, _ in fr], s), 0, len(fr) - 1))
            canvas[60:, i*PW:(i + 1)*PW] = fr[j][1]
            put(canvas, f"{name}: {'placed' if e['success'] else e['outcome'].upper()}", (i*PW + 10, 24), 0.6,
                (255, 255, 255) if e["success"] else (80, 80, 255), 2 if not e["success"] else 1)
            put(canvas, f"t = {min(s, fr[-1][0]):4.2f} s from the lift check", (i*PW + 10, 50), 0.5)
        put(canvas, f"validation state {found}: {st['kind']} scene {st['seed']}", (2*PW - 330, 50), 0.5, (180, 180, 180))
        v.write(canvas)
    v.release()
    print("C:", ec["outcome"], ec["hit_what"], "| demo:", ed["outcome"], "| saved", out)


if __name__ == "__main__":
    main()
