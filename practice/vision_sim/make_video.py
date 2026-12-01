"""Films a camera-guided pick and place: the arm, what the A010 sees, and what the Vision AI sees.

    python make_video.py 5              random block 5, saved as auto_run.mp4
    python make_video.py drive          what was filmed while driving with drive.py, saved as drive_run.mp4
"""
import glob
import sys

from run_one import *
import drive


def writer(path, size, fps):
    v = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
    if not v.isOpened():
        sys.exit("OpenCV could not open the video file for writing.")
    return v


if "drive" in sys.argv:
    files = sorted(glob.glob(os.path.join(drive.FRAMES, "*.jpg")))
    if not files:
        sys.exit("Nothing has been filmed yet. Use drive.py first.")
    v = writer(os.path.join(HERE, "drive_run.mp4"), (640, 480), 30)
    for f in files:
        v.write(cv2.imread(f))
    v.release()
    print(f"saved drive_run.mp4, {len(files)/30:.0f} seconds (about 2.4 times real speed)")
    sys.exit()

seed = next((int(a) for a in sys.argv[1:] if a.isdigit()), 5)
rng = np.random.default_rng(seed + 10000)
block = random_block(rng)
w = make([block], seed, radial=bool(rng.integers(2)))
text, heights, boxes = ["starting"], [np.zeros((100, 100))], [[]]


def log(s):
    print(s)
    text[0] = s.strip()


arm = Arm(w, log)
real_heights, real_detect = arm.depth.heights, arm.wrist.cam.ser.port.detect


def keep_heights(n=8):
    heights[0] = real_heights(n)
    return heights[0]


def keep_boxes(rgb):
    boxes[0] = real_detect(rgb)
    boxes.append(w.t)
    return boxes[0]


arm.depth.heights, arm.wrist.cam.ser.port.detect = keep_heights, keep_boxes
v = writer(os.path.join(HERE, "auto_run.mp4"), (960, 560), 25)
count = [0]


def film(world):
    if world.n % 160:
        return
    count[0] += 1
    big = drive.overview(world)
    a = cv2.resize(cv2.applyColorMap((np.clip(heights[0]/50, 0, 1)*255).astype(np.uint8), cv2.COLORMAP_VIRIDIS), (320, 240), interpolation=cv2.INTER_NEAREST)
    p = cv2.resize(world.picture("wrist_cam", 240, 240)[..., ::-1], (240, 240)).copy()
    if len(boxes) > 1 and world.t - boxes[-1] < 0.5:
        for cx, cy, bw, bh, s, c in boxes[0]:
            cv2.rectangle(p, (int(cx - bw/2), int(cy - bh/2)), (int(cx + bw/2), int(cy + bh/2)), (0, 255, 255), 2)
            cv2.putText(p, f"{CLASSES[c]} {s}", (int(cx - bw/2), max(12, int(cy - bh/2) - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
    side = np.full((480, 320, 3), 30, np.uint8)
    side[:240] = a
    side[240:, 40:280] = p
    for t, y in (("A010 depth (last look)", 16), ("Vision AI camera (live)", 256)):
        cv2.putText(side, t, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255) if y < 100 else (0, 0, 255), 1)
    bar = np.full((80, 960, 3), 20, np.uint8)
    cv2.putText(bar, f"{world.t:5.1f} s   {text[0][:95]}", (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    cv2.putText(bar, text[0][95:190], (12, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    v.write(np.vstack([np.hstack([big, side]), bar]))


w.on_step = film
arm.start()
arm.learn_table()
bring(w)
arm.pick_and_place(block["color"], DROP)
v.release()
print(f"saved auto_run.mp4, {count[0]/25:.0f} seconds (twice real speed)")
