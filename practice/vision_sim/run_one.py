"""One block, start to finish.

    python run_one.py                 a random block
    python run_one.py 7               random block number 7
    python run_one.py 7 watch         in a window, in real time
"""
import sys
import time

from brain import *


def random_block(rng, color=None):
    while True:
        r, a = rng.uniform(125, 215), rng.uniform(-75, 75)
        x, y = r*math.cos(math.radians(a)), r*math.sin(math.radians(a))
        if x > 70 and math.hypot(x - 140, y + 95) > 60:
            return dict(x=float(x), y=float(y), yaw=float(rng.uniform(-45, 45)), w=float(rng.uniform(22, 34)), h=float(rng.uniform(22, 38)),
                        color=color or str(rng.choice(CLASSES)))


def empty_then(blocks):
    """Blocks far off the table edge until the bare-table picture is taken."""
    return [dict(b, x=b["x"] + 2000) for b in blocks]


def make(blocks, seed, level=1.0, radial=False):
    w = World(blocks, seed, level, radial, start=dict(P.HOME))
    home = [w.d.qpos.copy()]
    for k in range(len(blocks)):
        w.nudge(k, 600, 0)                                # out of the way while the bare table is learned
    return w


def bring(w):
    for k in range(len(w.blocks)):
        w.nudge(k, -600, 0)
    w.run(0.2)


DROP = (140.0, -95.0)
if __name__ == "__main__":
    nums = [a for a in sys.argv[1:] if a.lstrip("-").isdigit()]
    seed = int(nums[0]) if nums else int(time.time()) % 1000
    rng = np.random.default_rng(seed + 10000)
    block = random_block(rng)
    w = make([block], seed, radial=bool(rng.integers(2)))
    if "watch" in sys.argv:
        import mujoco.viewer
        v = mujoco.viewer.launch_passive(w.m, w.d, show_left_ui=False, show_right_ui=False)
        t0 = time.time()

        def step(world):
            if v.is_running():
                v.sync()
                time.sleep(max(0, t0 + world.t - time.time()))
        w.on_step = step
    arm = Arm(w)
    arm.start()
    arm.learn_table()
    bring(w)
    ok = arm.pick_and_place(block["color"], DROP)
    t = w.truth()[0]
    print(f"\nthe truth: block {seed} was {block['color']}, {block['w']:.0f} x {block['h']:.0f} mm at ({block['x']:.1f}, {block['y']:.1f}) turned {block['yaw']:.0f};")
    print(f"now at ({t['x']:.1f}, {t['y']:.1f}), {math.hypot(t['x']-DROP[0], t['y']-DROP[1]):.1f} mm from the target, upright {t['upright']}; "
          f"controller says {'done' if ok else 'FAILED'}; {w.t:.0f} s; lowest the pads went: {w.lowest_pad_mm:.1f} mm above the table")
