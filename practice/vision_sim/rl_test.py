"""Test a learned policy in the full physics world, which it never trained in: real servo packets, gravity, sag, contact,
rendered pictures and the Vision AI's messages.

    python rl_test.py g11 50            50 random blocks
    python rl_test.py g11 50 double     hidden errors twice as big (or: blind = the wrist camera sees nothing)
    python rl_test.py g11 one 7         one block, with a step-by-step print
    python rl_test.py g11 film 7        one block, saved as policy.mp4
"""
import multiprocessing as mp
import sys

from rl_env import ACT, observe, ONE, STACK, STEP_TURN, STEP_XY, STEP_Z, STEPS, Z_GRIP, Z_TOP
from vai import CX, CY
from run_one import *


class Net:
    """The whole policy in plain numpy: this is all the UNO Q would have to run."""
    def __init__(self, name):
        z = np.load(os.path.join(HERE, "policies", name + ".npz"))
        self.L = [(z[f"net_{k}_weight"].astype(np.float32), z[f"net_{k}_bias"].astype(np.float32)) for k in (0, 2, 4)]

    def __call__(self, x):
        for k, (W, b) in enumerate(self.L):
            x = W @ x + b
            x = np.where(x > 0, x, np.expm1(np.minimum(x, 0))) if k < 2 else np.tanh(x)
        return x


class Skill:
    """Runs the policy on an Arm: look, decide, move a little, 8 times a second."""
    turn_cap = 0.25                                       # once turned to the block's outline: at most 0.25 x 8 = 2 degrees a step

    def __init__(self, arm, net, log=None, lined=None):
        """lined: a policy trained to start already turned to the block (rl_gpu.py aligned=1). Without it, net finds the turn itself."""
        self.arm, self.net, self.log, self.lined = arm, net, log, lined

    def joints(self, tip, turn):
        arm = self.arm
        a = ik(*tip, 90)
        if a is None:
            return None
        roll = a[0] - turn
        if not in_limits(a) or abs(roll) > 95:
            return None
        return dict(yaw=a[0], shoulder=a[1], elbow=a[2], wrist_pitch=a[3], wrist_roll=roll, gripper=arm.goal["gripper"])

    def where(self):
        q = self.arm.angles()
        from arm_math import fk
        x, y, z = fk(*q[:4])
        return np.array([x, y, z]), q[0] - q[4]

    def grab(self, b, cls):
        """b = the A010's rough block. Returns True if the gripper closed on something."""
        arm = self.arm
        r, a = math.hypot(b["x"], b["y"]), math.atan2(b["y"], b["x"])
        start = None
        for z in (Z_TOP - 1, 68, 64, 60, 56):
            for rr in (r, min(r, 156), min(r, 150), max(r, 112)):
                start = start or self.joints((rr*math.cos(a), rr*math.sin(a), z), math.degrees(a))
        if not start:
            raise Trouble("the skill cannot start there")
        arm.over(dict(start, gripper=25))
        net, cap = self.net, 1.0
        if self.lined:                                                         # one picture first: the outline gives the turn, so the
            looks, jpg = arm.wrist.look(1, image=True)                         # policy need not try one way, then the other, to find it
            bs = [k for k in looks[0] if k[5] == cls]
            t = arm.wrist.turn_of(jpg, max(bs, key=lambda k: k[2]*k[3]), (b["x"], b["y"], b["h"]), arm.wrist.pose(arm.angles())) if bs else None
            if t is not None:
                tip, turn = self.where()
                t += 90*round((turn - t)/90)                                   # the same block turned the nearest way
                p = self.joints(tip, t)
                if p:
                    arm.move_joints(p)
                    net, cap = self.lined, self.turn_cap
        box, seen, age, last, frames = np.array([CX, CY, CX, CY]), 0.0, 0.0, np.zeros(ACT), None
        guess = np.array([[b["x"], b["y"]]])
        goal_tip, goal_turn = self.where()
        for n in range(STEPS):
            looks, _ = arm.wrist.look(1)                                       # 0.12 s passes here while the arm keeps moving
            bs = [k for k in looks[0] if k[5] == cls]
            tip, turn = self.where()
            o = observe(box[None], np.array([seen]), np.array([age]), guess, tip[None], np.array([turn]), np.array([b["h"]]),
                        np.array([math.degrees(math.atan2(tip[1], tip[0])) - turn]), last[None])[0]
            frames = np.repeat(o[None], STACK, 0) if frames is None else np.concatenate([frames[1:], o[None]])
            act = np.clip(net(frames.ravel()), -1, 1)
            act[3] = np.clip(act[3], -cap, cap)                                # already turned right: only small corrections
            if bs:                                                           # this picture is used at the next decision, as in training
                k = max(bs, key=lambda k: k[2]*k[3])
                box, seen, age = np.array([k[0] - k[2]/2, k[1] - k[3]/2, k[0] + k[2]/2, k[1] + k[3]/2]), 1.0, 0.0
            else:
                seen, age = 0.0, age + 1
            if self.log:
                self.log(f"{n:2}  tip ({tip[0]:6.1f}, {tip[1]:6.1f}, {tip[2]:5.1f}) turn {turn:6.1f}  sees {'yes' if seen else 'no '}  acts {np.round(act, 2)}")
            if act[4] > 0 and tip[2] < Z_GRIP + 5:
                return self.close(b)
            c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
            new = np.array([goal_tip[0] + c*act[0]*STEP_XY - s*act[1]*STEP_XY, goal_tip[1] + s*act[0]*STEP_XY + c*act[1]*STEP_XY,
                            np.clip(goal_tip[2] + act[2]*STEP_Z, 17.0, Z_TOP)])
            new[:2] = tip[:2] + np.clip(new[:2] - tip[:2], -14, 14)            # never ask for a spot far from where it is
            t2 = goal_turn + act[3]*STEP_TURN
            for tip2, tu in ((new, t2), ((*new[:2], goal_tip[2]), t2), (goal_tip, t2), (goal_tip, goal_turn)):
                p = self.joints(tip2, tu)
                if p:
                    goal_tip, goal_turn, last = np.array(tip2, float), tu, act.copy()
                    ff = P.gravity_ff(p, 0.0)[0]
                    arm.sv.move({j: v + ff.get(j, 0.0) for j, v in p.items()})
                    arm.goal = p
                    break
        raise Trouble("the skill ran out of time")

    def close(self, b):
        arm = self.arm
        arm.w.run(0.15)
        arm.jaw(6.0, 0.6)
        arm.w.run(0.2)
        if not arm.holding():
            return False
        arm.ease_grip()
        w = gap(arm.sv.read_joints()["gripper"])
        arm.payload = (w/10)**2*(b["h"]/10)*1.24/1000
        tip, turn = self.where()
        up = self.joints((tip[0], tip[1], 60), turn) or self.joints((tip[0], tip[1], 50), turn)
        if up:
            arm.move_joints(dict(up, gripper=arm.goal["gripper"]))
        return arm.holding()


def near_block(rng):
    r, a = rng.uniform(110, 150), math.radians(rng.uniform(-70, 70))     # v4 reach
    return dict(x=r*math.cos(a), y=r*math.sin(a), yaw=float(rng.uniform(-45, 45)), w=float(rng.uniform(22, 33)), h=float(rng.uniform(23, 37)), color=str(rng.choice(CLASSES)))


def trial(a):
    name, seed, level = a[:3]
    try:
        rng = np.random.default_rng(seed + 30000)
        b = near_block(rng)
        w = make([b], seed, level, bool(rng.integers(2)))
        arm = Arm(w, lambda s: None)
        arm.start()
        arm.learn_table()
        bring(w)
        seen, _ = arm.find()
        if not seen:
            return dict(seed=seed, good=False, why="the A010 did not see it", low=99, t=0)
        if "blind" in a:
            arm.wrist.cam.ser.port.detect = lambda rgb: []
        t0 = w.t
        if name == "scripted":
            arm.pick(arm.closer_look(seen[0], CLASSES.index(b["color"])))
            ok = arm.holding()
        else:
            ok = Skill(arm, Net(name), next((k for k in a[3:] if callable(k)), None)).grab(seen[0], CLASSES.index(b["color"]))
        z = w.truth()[0]["z"] - b["h"]/2
        return dict(seed=seed, good=bool(ok and z > 10), why=f"says {ok}, lifted {z:.0f} mm", low=w.lowest_pad_mm, t=w.t - t0)
    except (Trouble, CameraDead, P.ServoError) as e:
        return dict(seed=seed, good=False, why=str(e), low=w.lowest_pad_mm, t=w.t)


def many(name, n, level=1.0, pool=None, extra=()):
    rs = pool.map(trial, [(name, s, level, *extra) for s in range(n)], 1)
    g = [r for r in rs if r["good"]]
    print(f"{name}{' BLIND' if extra else ''}, hidden errors x{level:g}: {len(g)} of {n} picked up; {np.mean([r['t'] for r in g]) if g else 0:.0f} s each; lowest pads {min(r['low'] for r in rs):.1f} mm", flush=True)
    for r in rs:
        if not r["good"]:
            print(f"     seed {r['seed']}: {r['why']}", flush=True)


if __name__ == "__main__":
    name = sys.argv[1] if len(sys.argv) > 1 else sys.exit(__doc__)
    nums = [int(a) for a in sys.argv[2:] if a.isdigit()]
    if "one" in sys.argv:
        print(trial((name, nums[0] if nums else 7, 1.0, print)))
    elif "film" in sys.argv:
        import drive
        v = cv2.VideoWriter(os.path.join(HERE, "policy.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 25, (640, 480))
        old = make

        def make(*a, **k):
            w = old(*a, **k)
            w.on_step = lambda world: v.write(drive.overview(world)) if world.n % 80 == 0 else None
            return w
        print(trial((name, nums[0] if nums else 7, 1.0)))
        v.release()
        print("saved policy.mp4")
    else:
        with mp.Pool(4) as pool:
            many(name, nums[0] if nums else 50, 2.0 if "double" in sys.argv else 1.0, pool, ("blind",) if "blind" in sys.argv else ())
