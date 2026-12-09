"""The same stack three ways, side by side on one clock: A (the original), B (direct scripted transfer and return),
C (learned loaded transfer + B's return). Each panel is the outside view at the moment of simulated time shown on top; a
strip under each panel shows where its time went (grab, loaded carry, empty return, looking), with a cursor at "now".
A run that has finished holds its last frame and says when it finished.

    python xfer_video.py kind=pillar seed=503 [variants=A,B,C] [height=60] [name=pillar_503]
    -> cad_v4/out/transfer/video/<name>.mp4 (real time, 25 frames a second) and <name>_timeline.json
"""
import json
import os
import sys
import multiprocessing as mp

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "cad_v4", "out", "transfer", "video")
PW, PH = 640, 480
NAMES = {"A": "A  original sequence", "B": "B  direct scripted transfer + return", "C": "C  learned transfer + B's return"}
COL = {"grab": (200, 140, 40), "loaded": (40, 140, 240), "looking": (150, 90, 170), "empty": (120, 120, 120)}   # BGR


def state_of(s):
    ph = s["phase"]
    if "learned grab" in ph or "close look" in ph or "fetch > grab" in ph:
        return "grab"
    if s["payload"] > 0:
        return "loaded"
    if "A010 look" in ph or "survey" in ph or "check stack" in ph:
        return "looking"
    return "empty"


def view(w):
    """The outside view, closer than drive.overview: the whole work area, the arm large."""
    import mujoco
    key = ("xfer_view", PW, PH)
    if key not in w._r:
        w._r[key] = mujoco.Renderer(w.m, PH, PW)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.10, 0.0, 0.05]
    cam.distance, cam.azimuth, cam.elevation = 0.56, 205, -34
    w._r[key].update_scene(w.d, cam, w.look_option)
    return w._r[key].render()[..., ::-1].copy()


def film_one(job):
    kind, seed, variant, height, policy_path = job
    import xfer_trace
    if policy_path:
        import xfer_learn
        xfer_learn.LearnedBuilder.policy_path = policy_path
    frames, times = [], []
    state = dict(t0=None)

    def film(w, tr):
        if state["t0"] is None:
            state["t0"] = w.t
        img = view(w)
        frames.append(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 88])[1].tobytes())
        times.append(w.t)
    r, w, tr, tot, loaded, empty = xfer_trace.run("stack3", seed, variant, film=film, kind=kind, height=height)
    t0 = tr.samples[0]["t"] if tr.samples else 0.0
    strip = [(s["t"] - t0, state_of(s)) for s in tr.samples]
    released = [t - t0 for t, e in tr.events if e == "released"]
    return dict(variant=variant, frames=frames, times=[t - t0 for t in times], strip=strip, released=released, good=bool(r["good"]),
                end=w.t - t0, loaded=loaded, empty=empty, why=str(r.get("why", "")), stats=r.get("stats", {}))


def compose(runs, path, title):
    T = max(r["end"] for r in runs) + 1.5
    n = len(runs)
    SH = 46
    W, Hh = PW*n, 64 + PH + SH
    v = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), 25, (W, Hh))
    put = lambda img, s, xy, k=0.6, c=(235, 235, 235), th=1: cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, k, c, th, cv2.LINE_AA)
    strips = []
    for r in runs:                                   # the time strip, drawn once: x = elapsed time
        st = np.full((SH, PW, 3), 25, np.uint8)
        ts = r["strip"]
        for (ta, sa), (tb, _) in zip(ts, ts[1:]):
            x0, x1 = int(ta/T*(PW - 20)) + 10, int(tb/T*(PW - 20)) + 10
            st[8:26, x0:max(x1, x0 + 1)] = COL[sa]
        for t in r["released"]:
            x = int(t/T*(PW - 20)) + 10
            st[4:30, x] = (255, 255, 255)
        strips.append(st)
    for k, s in enumerate(np.arange(0, T, 0.04)):
        canvas = np.full((Hh, W, 3), 18, np.uint8)
        put(canvas, title, (12, 24), 0.62)
        put(canvas, f"elapsed {s:5.1f} s", (W - 210, 24), 0.7, (255, 255, 255), 2)
        for i, r in enumerate(runs):
            x0 = i*PW
            j = int(np.clip(np.searchsorted(r["times"], s), 0, len(r["frames"]) - 1))
            img = cv2.imdecode(np.frombuffer(r["frames"][j], np.uint8), cv2.IMREAD_COLOR)
            done = s >= r["end"]
            if done:
                img = (img*0.55).astype(np.uint8)
                msg = f"finished in {r['end']:.1f} s" if r["good"] else f"FAILED at {r['end']:.1f} s"
                put(img, msg, (150, 250), 1.0, (255, 255, 255) if r["good"] else (80, 80, 255), 2)
            placed = sum(1 for t in r["released"] if t <= s)
            cur = next((sa for ta, sa in reversed(r["strip"]) if ta <= s), "empty")
            canvas[64:64 + PH, x0:x0 + PW] = img
            put(canvas, NAMES.get(r["variant"], r["variant"]), (x0 + 10, 52), 0.6, (255, 255, 255))
            put(canvas, f"releases {placed}   now: {cur if not done else '-'}", (x0 + 10, 64 + 24), 0.55, (255, 255, 255))
            st = strips[i].copy()
            cx = int(min(s, r["end"])/T*(PW - 20)) + 10
            st[2:34, cx:cx + 2] = (255, 255, 255)
            put(st, "grab", (10, 42), 0.38, COL["grab"])
            put(st, "loaded", (60, 42), 0.38, COL["loaded"])
            put(st, "looking", (125, 42), 0.38, COL["looking"])
            put(st, "empty move", (200, 42), 0.38, COL["empty"])
            canvas[64 + PH:, x0:x0 + PW] = st
            if i:
                canvas[40:, x0:x0 + 2] = 60
        v.write(canvas)
    v.release()


def main():
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    kind, seed = opts.get("kind", "pillar"), int(opts.get("seed", 503))
    height = float(opts["height"]) if "height" in opts else None
    variants = opts.get("variants", "A,B,C").split(",")
    name = opts.get("name", f"{kind}_{seed}" + (f"_h{height:.0f}" if height is not None else ""))
    pol = opts.get("policy")
    os.makedirs(OUT, exist_ok=True)
    with mp.Pool(len(variants)) as pool:
        runs = pool.map(film_one, [(kind, seed, v, height, pol) for v in variants])
    import xfer
    blocks, _, _ = xfer.scene(kind, seed, height)
    pil = [b for b in blocks if b["color"] == "grey"]
    title = f"{kind} scene {seed}" + (f", grey pillar {pil[0]['h']:.0f} mm tall" if pil else "") + " - same table, same seed, one clock"
    path = os.path.join(OUT, f"{name}.mp4")
    compose(runs, path, title)
    json.dump([{k: v for k, v in r.items() if k not in ("frames", "times")} for r in runs], open(os.path.join(OUT, f"{name}_timeline.json"), "w"),
              default=float)
    for r in runs:
        print(f"{r['variant']}: good {r['good']} in {r['end']:.1f} s, loaded {np.round(r['loaded'], 2).tolist()}, empty "
              f"{np.round(r['empty'], 2).tolist()} {r['why']}")
    print("saved", path)


if __name__ == "__main__":
    main()
