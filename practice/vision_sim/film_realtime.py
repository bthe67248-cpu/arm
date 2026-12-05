"""A real-time film of one job: one frame every 0.04 s of simulated time, played at 25 frames a second.

    python film_realtime.py stack3 4 policy=g12_640 out=C:/path/file.mp4
Left: the arm from the side. Right: what the Vision AI V2 sees (640 x 480, shown smaller) and the clock."""
import os
import sys

import cv2
import numpy as np

import drive
from tasks import run_task, TASKS
PODIUM_JOBS = ("award", "fix", "heights", "crowded")      # podium.py is imported only for these: it changes the block colours

FPS = 25
W, H = 960, 720


def main():
    task = next(a for a in sys.argv[1:] if a in TASKS or a in PODIUM_JOBS)
    seed = next((int(a) for a in sys.argv[1:] if a.isdigit()), 4)
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    out = opts.get("out", os.path.join(os.path.dirname(os.path.abspath(__file__)), f"{task}_realtime.mp4"))
    video = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W + 400, H))
    state = dict(frames=0)

    def frame(w):
        side = drive.overview(w, W, H)
        cam = w.picture("wrist_cam", 640, 480)[..., ::-1]
        panel = np.full((H, 400, 3), 30, np.uint8)
        panel[40:340, 0:400] = cv2.resize(cam, (400, 300), interpolation=cv2.INTER_AREA)
        put = lambda t, y, s=0.7: cv2.putText(panel, t, (12, y), cv2.FONT_HERSHEY_SIMPLEX, s, (235, 235, 235), 1, cv2.LINE_AA)
        put("wrist camera (Vision AI V2, 640 x 480)", 28, 0.5)
        put(f"t = {w.t:6.2f} s   (real time)", 390)
        put(f"job: {task}, table {seed}", 430, 0.6)
        put("v4 arm: 90 / 90 mm links, folding wrist", 470, 0.55)
        put("learned grab: " + opts.get("policy", opts.get("grab", "script")), 505, 0.55)
        put("simulated in MuJoCo, servo model at 7.2 V", 540, 0.55)
        video.write(np.concatenate([side, panel], 1))
        state["frames"] += 1

    def hook(w):
        w.on_step = frame                     # World calls on_step every 80 steps of 0.5 ms = 0.04 s = one frame at 25 fps
    if task in TASKS:
        r, w = run_task(task, seed, on_world=hook, policy=opts.get("policy"))
    else:
        import podium
        r, w = podium.run_job(task, seed, on_world=hook, skills=(opts.get("grab", "grab2_640"), opts.get("place", "place")))
    for _ in range(FPS * 2):
        frame(w)
    video.release()
    print(f"saved {out}: {state['frames']} frames = {state['frames']/FPS:.1f} s; simulated {w.t:.1f} s; result:",
          {k: (round(v, 1) if isinstance(v, float) else v) for k, v in r.items() if k in ("good", "claim", "what", "t", "low")}, flush=True)


if __name__ == "__main__":
    main()
