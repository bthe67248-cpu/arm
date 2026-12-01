"""Tests for teach.py on the pretend hardware (about 4 minutes).    python test_teach.py [word]"""
import sys
import tempfile
import time

from test_pc import Fake
from teach import *

quiet = lambda s: None
ARM = P.JOINT_ORDER[:5]


def make(fake, file=None, say=quiet):
    arm = connect("fake", cameras=False, log=quiet)
    arm.start()
    return Teacher(arm, file, say)


def settle(t, seconds=8):
    for _ in range(int(seconds*HZ)):
        t.tick()
        time.sleep(1/HZ)
        if not t.target and not t.hand:
            break


def true_arm(fake):
    return dict(zip(P.JOINT_ORDER, fake()["q"]))


def safe_poses(g, n, seed):
    rng, out = np.random.default_rng(seed), []
    while len(out) < n:
        q = {j: float(rng.uniform(*P.DEFAULT[j]["limits_deg"])) for j in P.JOINT_ORDER}
        if not g.problem(q):
            out.append(q)
    return out


def t_four():
    "four positions, like in the video: record, play, and see where it really went"
    with Fake("perfect", "empty") as fake:
        t = make(fake)
        seen = []
        for q in (dict(yaw=40, shoulder=70), dict(yaw=40, shoulder=70, elbow=-60, gripper=8), dict(yaw=-50, elbow=-80), dict(yaw=0, wrist_roll=60)):
            t.aim(q)
            settle(t)
            assert t.record()
        t.aim(dict(P.HOME))
        settle(t)
        t.play(on_point=lambda n: (time.sleep(0.25), seen.append(true_arm(fake))))
        off = max(abs(a[j] - p[j]) for a, p in zip(seen, t.points) for j in ARM)
        t.arm.w.close()
        assert len(seen) == 4 and off < 1.5, off
    return f"visited all 4 in order; the worst joint was {off:.1f} deg away"


def t_fifty():
    "fifty random positions: the 51st is refused, the file is read back, and all 50 are played"
    with Fake("empty") as fake:
        d = tempfile.mkdtemp()
        t = make(fake, os.path.join(d, "m.json"))
        t.arm.w.run = (lambda run: lambda s: run(s))(t.arm.w.run)
        for q in safe_poses(t.guard, 300, 3):
            if t.arm.too_far(q):
                continue
            if len(t.points) < MOST and t.guard.route(t.points[-1] if t.points else dict(P.HOME), q):
                t.arm.goal, keep = q, t.arm.goal
                assert t.record()
                t.arm.goal = keep
        assert len(t.points) == MOST, len(t.points)
        assert not t.record(), "the 51st was recorded"
        again = Teacher(t.arm, t.file, quiet)
        assert again.points == t.points, "the file does not match"
        seen, around = [], []
        t.say = lambda s: around.append(s) if "around" in str(s) else None
        fake("mark")
        t0 = time.time()
        t.play(speed=70, pause=0.02, on_point=lambda n: seen.append((n, true_arm(fake))))
        off = [max(abs(a[j] - t.points[n - 1][j]) for j in ARM) for n, a in seen]
        low = fake()["low"]
        t.arm.w.close()
        assert len(seen) == MOST and np.percentile(off, 90) < 4, off
    return f"50 visited in {time.time() - t0:.0f} s, {len(around)//2} of the moves had to go around something; typically {np.median(off):.1f} deg away; the pads never came below {low:.0f} mm"


def t_blocked():
    "two safe positions with the mast or table between them, and a position inside the table"
    with Fake("perfect", "empty") as fake:
        t = make(fake)
        g = t.guard
        tried = went = none = pairs = 0
        driven = False
        ps = [q for q in safe_poses(g, 900, 8) if fk_tip(q)[2] < 90]       # low ones: the base and table are in the way more often
        for a in ps:
            for b in ps[:12]:
                if tried >= 40 or a is b:
                    continue
                pairs += 1
                if not g.path(a, b):
                    continue
                tried += 1
                r = g.route(a, b)
                if r is None:
                    none += 1
                else:
                    went += 1
                    legs = [a] + r
                    assert not any(g.path(x, y, step=1.0) for x, y in zip(legs, legs[1:]))
        ok = [q for q in ps if not t.arm.too_far(q)]               # really drive one: between two positions the arm can lift itself out of
        for a, b in ((a, b) for a in ok for b in ok if a is not b):
            if abs(a["yaw"] - b["yaw"]) > 25 and g.path(a, b) and g.route(a, b):
                t.points = [a, b]
                try:
                    t.play(speed=60)
                except Trouble:
                    continue                                      # (refused: on the way it would be stretched too far)
                now = true_arm(fake)
                assert max(abs(now[j] - b[j]) for j in ARM) < 4
                driven = True
                break
        assert driven, "no blocked pair was really driven"
        assert fake()["low"] > 0.5, fake()["low"]
        assert tried >= 10, tried
        t.points = [dict(P.HOME, shoulder=-15.0, elbow=-30.0)]
        fake("mark")
        try:
            t.play()
            raise AssertionError("played a position inside the table")
        except Trouble as e:
            msg = str(e)
        moved = fake()["peak"]
        t.arm.w.close()
        assert moved < 0.3, moved
    return f'of {pairs} pairs {tried} had something in the way: {went} went around it, {none} were refused; inside the table: "{msg}"'


def t_hand():
    "hand mode: push, let go, and leave it alone"
    out = []
    with Fake("empty", "8") as fake:
        t = make(fake)
        t.aim(dict(yaw=0, shoulder=60, elbow=-70, wrist_pitch=10))
        settle(t)
        t.set_hand(True)

        def wait(s):
            for _ in range(int(s*HZ)):
                t.tick()
                time.sleep(1/HZ)
        a = true_arm(fake)
        wait(6)
        b = true_arm(fake)
        out.append(f"left alone for 6 s it moved {max(abs(a[j] - b[j]) for j in ARM):.1f} deg")
        assert max(abs(a[j] - b[j]) for j in ARM) < 1.0
        for name, n in (("sideways", [0, 5, 0]), ("up", [0, 0, 8]), ("down", [0, 0, -8])):
            a = true_arm(fake)
            fake("push", n=n)
            wait(1.2)
            fake("push", n=[0, 0, 0])
            wait(0.8)
            b = true_arm(fake)
            wait(3)
            c = true_arm(fake)
            m, d = max(abs(a[j] - b[j]) for j in ARM), max(abs(b[j] - c[j]) for j in ARM)
            out.append(f"{name}: followed {m:.0f} deg, then drifted {d:.1f} deg in 3 s")
            assert m > 4 and d < 1.0, (name, m, d)
        fake("push", n=[0, 0, -12])                       # push it into the table: it has to push back
        wait(6)
        tr = fake()
        fake("push", n=[0, 0, 0])
        wait(0.5)
        bad = t.guard.problem(t.arm.goal)
        out.append(f"pushed at the table with 12 N its goal stayed {'clear of it' if not bad else 'IN IT'}")
        assert not bad
        t.arm.w.close()
    return "; ".join(out)


def t_pick():
    "teach a pick and place with positions only, then play it three times on a freshly placed block"
    with Fake("perfect") as fake:
        t = make(fake)
        block = next(b for b in fake()["blocks"] if b["color"] == "red")

        def pose(x, y, z, jaw):
            p = t.arm.pose_for(x, y, z, 90, 20.0)
            assert p, (x, y, z)
            t.aim(dict(p, gripper=jaw))
            settle(t)
            assert t.record(), (x, y, z)
        x, y = block["x"], block["y"]
        pose(x, y, 60, 25)
        pose(x, y, 27, 25)
        pose(x, y, 27, 4)
        pose(x, y, 62, 4)
        x2, y2 = 130.0, -60.0
        for z, jaw in ((60, 4), (28, 4), (28, 18), (60, 18)):
            p = t.arm.pose_for(x2, y2, z, 90, 0.0)
            t.aim(dict(p, gripper=jaw))
            settle(t)
            assert t.record()
        t.points.append({j: float(v) for j, v in P.HOME.items()})
        offs = []
        t.aim(dict(P.HOME))
        settle(t)
        for lap in range(3):
            fake("bring")                                 # (teaching already moved the block once)
            time.sleep(0.4)
            t.play(speed=60)
            b = next(b for b in fake()["blocks"] if b["color"] == "red")
            offs.append(math.hypot(b["x"] - x2, b["y"] - y2))
            assert b["upright"], b
        n = len(t.points)
        t.arm.w.close()
        assert max(offs) < 12, offs
    return f"{n} positions; the block ended {', '.join(f'{o:.1f}' for o in offs)} mm from the spot"


def t_stop():
    "stop in the middle of playing, then carry on recording"
    with Fake("perfect", "empty") as fake:
        t = make(fake)
        t.points = [dict(P.HOME, yaw=80.0), dict(P.HOME, yaw=-80.0)]
        import threading
        threading.Timer(1.0, t.arm.w.stop.set).start()
        try:
            t.play()
            raise AssertionError("did not stop")
        except Stopped:
            t.arm.w.stop.clear()
        Window.after_stop(type("W", (), dict(t=t))())
        fake("mark")
        time.sleep(0.5)
        t.send(t.arm.goal)
        time.sleep(0.5)
        moved = fake()["peak"]
        n = len(t.points)
        assert t.record() and len(t.points) == n + 1
        t.arm.w.close()
        assert moved < 2, moved
    return f"stopped; it then moved {moved:.1f} deg; recording goes on"


def t_unplug():
    "the USB cable falls out while playing"
    with Fake("perfect", "empty") as fake:
        t = make(fake)
        t.points = [dict(P.HOME, yaw=80.0), dict(P.HOME, yaw=-80.0)]
        import threading
        threading.Timer(1.0, lambda: fake("unplug", which="servos")).start()
        try:
            t.play()
            raise AssertionError("did not notice")
        except P.ServoError as e:
            msg = str(e)
        fake("mark")
        time.sleep(1)
        b = fake()
        t.arm.w.close()
        assert all(b["torque"]) and b["peak"] < 0.5
    return f'"{msg}"; moved {b["peak"]:.2f} deg afterward'


TESTS = [v for k, v in list(globals().items()) if k.startswith("t_")]

if __name__ == "__main__":
    words, good, total = sys.argv[1:], 0, 0
    for f in TESTS:
        if words and not any(x in f.__name__ for x in words):
            continue
        total += 1
        try:
            r = f()
            good += 1
            print(f"  ok    {f.__doc__}\n           {r}", flush=True)
        except Exception as e:
            import traceback
            print(f"  FAIL  {f.__doc__}\n           {type(e).__name__}: {e}\n           {traceback.format_exc().splitlines()[-3].strip()}", flush=True)
    print(f"\n{good} of {total} passed")
