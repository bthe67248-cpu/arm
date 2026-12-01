"""The tip stays at one point in the air while the rest of the arm moves smoothly around it.

    python still.py                  one show (feedback: the best way)
    python still.py plain            only the gravity help
    python still.py lead             plus aiming ahead, because servos lag
    add: watch (a window), film (a video), 7 (table number 7: other hidden errors), fast, double (errors doubled)
    python still.py test             every way, many arms, with numbers

Why it is possible: keeping a point still takes 3 joints (left/right, out/in, up/down). The arm has yaw, shoulder, elbow
and wrist pitch: one more than it needs. That spare one lets it swing the whole arm. The wrist roll is free as well, because
the tip is on the roll axis.
"""
import sys
import time

from run_one import *
from arm_math import fk

POINT = (240.0, 0.0, 160.0)                               # mm: out, left, up from the table
LOW, HIGH = -60.0, 32.0                                   # the hand swings between pointing 60 up and 32 down
HZ = 50
LEAD = S.KV/8.0 + 0.5/HZ                                  # s: damping / stiffness (8 until you have measured yours), and half a tick
NAMES = ("yaw", "shoulder", "elbow", "wrist_pitch")


def smooth(s):
    s = min(max(s, 0.0), 1.0)
    return 10*s**3 - 15*s**4 + 6*s**5


class Show:
    """What the arm should do at time t. Everything starts and ends at rest, and the speed never jumps."""
    def __init__(self, point=POINT, slow=1.0, seconds=24.0):
        self.point, self.slow, self.seconds = point, slow, seconds
        self.mid, self.half = (LOW + HIGH)/2, (HIGH - LOW)/2

    def pitch_roll(self, t):
        fade = smooth(t/3)*smooth((self.seconds - t)/3)
        u = t/self.slow
        pitch = self.mid + self.half*fade*(0.72*math.sin(2*math.pi*u/6) + 0.28*math.sin(2*math.pi*u/2.6))
        roll = 70*fade*math.sin(2*math.pi*u/5)
        return pitch, roll

    def joints(self, t):
        pitch, roll = self.pitch_roll(t)
        a = ik(*self.point, pitch)
        if a is None or not in_limits(a):
            raise Trouble(f"the tip cannot stay there at pitch {pitch:.0f}")
        return dict(yaw=a[0], shoulder=a[1], elbow=a[2], wrist_pitch=a[3], wrist_roll=roll, gripper=10.0)


class Keep:
    """Adds small corrections to the goals.
    plain     only the gravity help
    lead      also aims a little ahead, because a moving servo is always a little behind: speed x damping / stiffness
    feedback  also compares with what the servos report, and slowly corrects the rest (sag, mostly)"""
    def __init__(self, arm, how="feedback"):
        self.arm, self.how, self.fix = arm, how, dict.fromkeys(NAMES, 0.0)
        self.past = []

    def goals(self, show, t):
        want, later = show.joints(t), show.joints(t + 1/HZ)
        rate = {j: (later[j] - want[j])*HZ for j in want}
        g = dict(want)
        for j, v in P.gravity_ff(want, 0.0)[0].items():
            g[j] += v
        if self.how == "plain":
            return g
        for j in NAMES:
            g[j] += rate[j]*LEAD
        if self.how == "feedback":
            q = self.arm.sv.read_joints()
            for j in NAMES:
                self.fix[j] = float(np.clip(self.fix[j] + 0.05*(want[j] - rate[j]/HZ - q[j]), -5, 5))
                g[j] += self.fix[j]
        return g


def perform(arm, show, how="feedback"):
    w = arm.w
    w.run(0.2)
    start = show.joints(0.0)
    arm.move_joints(start)
    keep = Keep(arm, how)
    site, tips, pitches = S.site_id(w.m), [], []
    for _ in range(int(0.8*HZ)):                          # settle (and let the corrections learn the sag) before the show starts
        arm.sv.move(keep.goals(show, 0.0))
        w.run(1/HZ)
    for k in range(int(show.seconds*HZ)):
        arm.sv.move(keep.goals(show, k/HZ))
        w.run(1/HZ)
        tips.append(w.d.site_xpos[site]*1000)
        pitches.append(sum(w.d.qpos[w.qa[j]] for j in (1, 2, 3)))
    arm.goal = show.joints(show.seconds)
    tips = np.array(tips)
    off = np.linalg.norm(tips - tips.mean(0), axis=1)
    return dict(worst=float(off.max()), typical=float(np.sqrt((off**2).mean())), swing=float(np.degrees(max(pitches) - min(pitches))),
                away=float(np.linalg.norm(tips.mean(0) - show.point)))


def one(how, seed, slow=1.0, level=1.0, on_world=None, log=print):
    w = make([], seed, level)
    if on_world:
        on_world(w)
    arm = Arm(w, log)
    arm.start()
    r = perform(arm, Show(slow=slow), how)
    arm.up()
    return r, w


def test(hows, seeds=range(8)):
    print(f"{'':10} {'':14} {'typical':>9} {'worst':>9}   (mm the tip moves; average over {len(list(seeds))} arms, and the worst arm)")
    for label, slow, level in (("normal", 1.0, 1.0), ("slow", 2.5, 1.0), ("errors x2", 1.0, 2.0)):
        for how in hows:
            rs = [one(how, 300 + s, slow, level, log=lambda s: None)[0] for s in seeds]
            print(f"{label:10} {how:14} {np.mean([r['typical'] for r in rs]):9.2f} {np.max([r['worst'] for r in rs]):9.2f}   swing {np.mean([r['swing'] for r in rs]):.0f} deg", flush=True)


if __name__ == "__main__":
    how = next((h for h in ("plain", "lead") if h in sys.argv), "feedback")
    if "test" in sys.argv:
        test(["plain", "lead", "feedback"])
        sys.exit()
    seed = next((int(a) for a in sys.argv[1:] if a.isdigit()), 5)
    hook, video = None, None
    if "watch" in sys.argv:
        import mujoco.viewer

        def hook(w):
            v = mujoco.viewer.launch_passive(w.m, w.d, show_left_ui=False, show_right_ui=False)
            t0 = time.time()

            def step(world):
                if v.is_running():
                    v.sync()
                    time.sleep(max(0, t0 + world.t - time.time()))
            w.on_step = step
    if "film" in sys.argv:
        video = cv2.VideoWriter(os.path.join(HERE, "still.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 30, (640, 480))

        def hook(w):
            cam = mujoco.MjvCamera()
            cam.lookat[:] = [0.11, 0, 0.17]
            cam.distance, cam.azimuth, cam.elevation = 0.85, 62, -8
            r, count = mujoco.Renderer(w.m, 480, 640), [0.0]
            path = []

            def step(world):
                if world.t < count[0]:
                    return
                count[0] += 1/30
                r.update_scene(world.d, cam)
                tip = world.d.site_xpos[S.site_id(world.m)]
                path.append(tip.copy())
                g = r.scene.geoms[r.scene.ngeom]
                mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.004, 0, 0]), tip, np.eye(3).ravel(), np.array([1, 0.1, 0.1, 1], np.float32))
                r.scene.ngeom += 1
                video.write(r.render()[..., ::-1].copy())
            w.on_step = step
    r, w = one(how, seed, 2.5 if "slow" in sys.argv else 1.0, 2.0 if "double" in sys.argv else 1.0, hook)
    if video:
        video.release()
        print("saved still.mp4")
    print(f"{how}: the hand swung {r['swing']:.0f} deg; the tip moved {r['typical']:.1f} mm typically, {r['worst']:.1f} mm at worst "
          f"(its middle is {r['away']:.1f} mm from the point it was told)")
