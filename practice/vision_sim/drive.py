"""Drive the simulated arm yourself (or let Claude do it), one command at a time, from camera input only.

    python drive.py new 42            a new table with three blocks you cannot see yet (42 = which table)
    python drive.py a010              park, and take a depth picture: look_a010.png
    python drive.py wrist             take a Vision AI picture from where the gripper is: look_wrist.png, and print its boxes
    python drive.py where 130 85 30   which table spot is at pixel (130, 85) of the last wrist picture, at height 30 mm?
    python drive.py over 150 60 120 80      go over a spot by way of home: x y height pitch [turn of the jaws]
    python drive.py move 150 60 25 90 [30]  straight from here to: x y height pitch [turn of the jaws]
    python drive.py jaw 25            open or close the gripper: 0 closed, 32 open. Says where it stopped
    python drive.py up                fold up to home height
    python drive.py where_am_i        the angles the servos report, and the tip they work out to
    python drive.py score             ONLY at the end: the truth
"""
import contextlib
import io
import os
import sys

from run_one import *
from arm_math import fk

STATE, NOTES = os.path.join(HERE, "drive_state.json"), os.path.join(HERE, "drive_notes.json")
FRAMES = os.path.join(HERE, "drive_frames")


def save_notes(n):
    json.dump(n, open(NOTES, "w"))


import json


def new(seed):
    rng = np.random.default_rng(seed + 777)
    blocks = []
    while len(blocks) < 3:
        b = random_block(rng, [c for c in CLASSES if c not in [k["color"] for k in blocks]][int(rng.integers(3 - len(blocks)))])
        if all(math.hypot(b["x"] - k["x"], b["y"] - k["y"]) > 75 for k in blocks):
            blocks.append(b)
    w = make(blocks, seed, radial=bool(rng.integers(2)))
    arm = Arm(w)
    arm.start()
    arm.learn_table()
    bring(w)
    np.save(os.path.join(HERE, "drive_table.npy"), arm.depth.ref)
    save_notes(dict(goal=arm.goal, payload=0.0, radial=arm.depth.radial, unit=arm.depth.unit, pose=None))
    w.save(STATE)
    if os.path.isdir(FRAMES):
        for f in os.listdir(FRAMES):
            os.remove(os.path.join(FRAMES, f))
    print("ready: three blocks are on the table, one red, one green, one blue")


def load():
    if not os.path.exists(STATE):
        sys.exit("There is no table yet. Start with: python drive.py new 42")
    w, n = World.load(STATE), json.load(open(NOTES))
    with contextlib.redirect_stdout(io.StringIO()):
        arm = Arm(w)
    arm.goal, arm.payload = n["goal"], n["payload"]
    arm.depth.ref, arm.depth.radial = np.load(os.path.join(HERE, "drive_table.npy")), n["radial"]
    arm.depth.set_unit(n["unit"])
    os.makedirs(FRAMES, exist_ok=True)
    count = [len(os.listdir(FRAMES))]

    def film(world):
        if world.n % 160 == 0:
            cv2.imwrite(os.path.join(FRAMES, f"{count[0]:05d}.jpg"), overview(world))
            count[0] += 1
    w.on_step = film
    return w, arm, n


def overview(w, width=640, height=480):
    key = ("overview", width, height)
    if key not in w._r:
        w._r[key] = mujoco.Renderer(w.m, height, width)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.11, 0, 0.08]
    cam.distance, cam.azimuth, cam.elevation = 0.78, 200, -28
    w._r[key].update_scene(w.d, cam, w.look_option)
    return w._r[key].render()[..., ::-1].copy()


def a010_picture(h, path):
    """The depth picture with table coordinates drawn on it. Up is away from the arm, left is +y."""
    z = 8
    t = np.clip(h/50, 0, 1)
    img = cv2.applyColorMap((t*255).astype(np.uint8), cv2.COLORMAP_VIRIDIS)
    img = cv2.resize(img, (100*z, 100*z), interpolation=cv2.INTER_NEAREST)
    tx, ty = math.tan(math.radians(35)), math.tan(math.radians(30))
    px = lambda x, y: (int((1 - y/(429*tx))/2*100*z), int((1 - (x - 120)/(429*ty))/2*100*z))
    for x in range(-100, 351, 50):
        cv2.line(img, px(x, -300), px(x, 300), (90, 90, 90), 1)
        cv2.putText(img, f"x {x}", (4, px(x, 0)[1] - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
    for y in range(-250, 301, 50):
        cv2.line(img, px(-130, y), px(370, y), (90, 90, 90), 1)
        cv2.putText(img, f"y {y}", (px(0, y)[0] + 3, 100*z - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
    cv2.imwrite(path, img)


def main():
    a = sys.argv[1:]
    if not a or a[0] not in ("new", "a010", "wrist", "where", "over", "move", "jaw", "up", "where_am_i", "score"):
        sys.exit(__doc__)
    try:
        v = [float(x) for x in a[1:]]
    except ValueError:
        sys.exit("Everything after the command must be a number.")
    need = dict(new=(1, 1), a010=(0, 0), wrist=(0, 0), where=(3, 3), over=(4, 5), move=(4, 5), jaw=(1, 1), up=(0, 0), where_am_i=(0, 0), score=(0, 0))[a[0]]
    if not need[0] <= len(v) <= need[1]:
        sys.exit(f"{a[0]} needs {need[0]}" + (f" or {need[1]}" if need[1] != need[0] else "") + " numbers.")
    if a[0] == "new":
        return new(int(v[0]))
    w, arm, n = load()
    try:
        if a[0] == "a010":
            arm.park()
            h = arm.depth.heights()
            a010_picture(h, os.path.join(HERE, "look_a010.png"))
            print("saved look_a010.png. Brighter is taller (50 mm or more is yellow). Grid = table position of something flat on the table;")
            print("the top of a block h mm tall appears pushed outward from the lens at (120, 0): true = 120 + (grid x - 120)*(429 - h)/429, and y*(429 - h)/429")
        elif a[0] == "wrist":
            frames, jpg = arm.wrist.look(3, image=True)
            n["pose"] = arm.angles()
            img = cv2.resize(cv2.imdecode(np.frombuffer(jpg, np.uint8), 1), (480, 480))
            for cx, cy, bw, bh, score, c in frames[-1]:
                cv2.rectangle(img, (int(2*cx - bw), int(2*cy - bh)), (int(2*cx + bw), int(2*cy + bh)), (0, 255, 255), 2)
                cv2.putText(img, f"{CLASSES[c]} {score}", (int(2*cx - bw), int(2*cy - bh) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
            cv2.imwrite(os.path.join(HERE, "look_wrist.png"), img)
            print("saved look_wrist.png. Boxes in the 240 x 240 picture (center, size):")
            for f in frames:
                print("  ", [f"{CLASSES[b[5]]} at ({b[0]}, {b[1]}) size {b[2]} x {b[3]}, {b[4]} %" for b in f] or "nothing")
        elif a[0] == "where":
            if not n["pose"]:
                sys.exit("Take a wrist picture first.")
            c, R = arm.wrist.pose(n["pose"])
            ray = R @ np.array([(v[0] - VAI_N/2)/arm.wrist.F, -(v[1] - VAI_N/2)/arm.wrist.F, -1.0])
            p = c + ray*(v[2] - c[2])/ray[2]
            print(f"pixel ({v[0]:.0f}, {v[1]:.0f}) at height {v[2]:.0f} mm is ({p[0]:.1f}, {p[1]:.1f}) on the table")
        elif a[0] in ("over", "move"):
            if v[2] < 14:
                sys.exit("Refused: below 14 mm the fingertips could hit the table.")
            p = arm.pose_for(*v[:4], v[4] if len(v) > 4 else None)
            if p is None:
                sys.exit("Refused: out of reach, or a joint limit is in the way.")
            (arm.over if a[0] == "over" else arm.move_joints)(dict(p, gripper=arm.goal["gripper"]))
        elif a[0] == "jaw":
            if not 0 <= v[0] <= 32:
                sys.exit("The jaw goes from 0 to 32 degrees.")
            arm.jaw(v[0], 0.6)
            s = arm.sv.read_joints()["gripper"]
            held = s - v[0] > 1.2
            arm.payload = 0.03 if held else 0.0
            print(f"told {v[0]:.1f} deg, stopped at {s:.1f}" + (f": holding something about {gap(s):.0f} mm wide" if held else ""))
        elif a[0] == "up":
            arm.up()
        elif a[0] == "score":
            for t in w.truth():
                print(f"{t['color']:6} at ({t['x']:.1f}, {t['y']:.1f}), bottom {t['z'] - t['h']/2:.1f} mm above the table, upright {t['upright']}, {t['w']:.0f} wide, {t['h']:.0f} tall")
            print(f"lowest the finger pads ever went: {w.lowest_pad_mm:.1f} mm above the table")
        if a[0] in ("over", "move", "up", "jaw", "where_am_i"):
            q = arm.angles()
            x, y, z = fk(*q[:4])
            print(f"the servos say the tip is at ({x:.1f}, {y:.1f}) height {z:.1f}; gripper {q[5]:.1f} deg" + ("; still holding" if arm.payload and arm.holding() else ""))
    except (P.ServoError, CameraDead) as e:
        print("STOPPED:", e)
    n.update(goal=arm.goal, payload=arm.payload)
    save_notes(n)
    w.save(STATE)


if __name__ == "__main__":
    main()
