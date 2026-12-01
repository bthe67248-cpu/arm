"""Everything that can go wrong with a PC and three USB cables, tried on the pretend hardware.

    python test_pc.py             all tests (about 4 minutes, real time)
    python test_pc.py unplug      only the tests with that word in their name
"""
import json
import os
import socket
import subprocess
import sys
import time

PC_ARM = os.path.dirname(os.path.abspath(__file__))
EXE = sys.executable


class Fake:
    """Starts fake_usb.py, and can unplug things and ask for the truth."""
    def __init__(self, *args):
        self.p = subprocess.Popen([EXE, "-B", os.path.join(PC_ARM, "fake_usb.py"), *args], stdout=subprocess.PIPE, text=True)
        line = self.p.stdout.readline()
        if "is on" not in line:
            raise RuntimeError("the pretend hardware did not start (is another one still running?)")
        self.c = socket.create_connection(("127.0.0.1", 7000), timeout=20)
        self.f = self.c.makefile("rb")

    def __call__(self, do="truth", **k):
        self.c.sendall(json.dumps(dict(do=do, **k)).encode() + b"\n")
        return json.loads(self.f.readline())

    def __enter__(self):
        return self

    def __exit__(self, *_):
        try:
            self("quit")
        except (OSError, ValueError):
            pass
        self.c.close()
        try:
            self.p.wait(10)
        except subprocess.TimeoutExpired:
            self.p.kill()
        self.p.stdout.close()


def apart(a, b):
    return max(abs(x - y) for x, y in zip(a["q"], b["q"]))


CRASHER = ("import sys; sys.path.insert(0, r'{here}')\n"
           "from link import *\n"
           "arm = connect('fake', cameras=False, log=lambda s: None); arm.start(); print('moving', flush=True)\n"
           "while True:\n"
           "    arm.move_joints(dict(P.HOME, yaw=60, shoulder=50)); arm.move_joints(dict(P.HOME, yaw=-60, shoulder=85))\n").format(here=PC_ARM)


def after(seconds, f):
    import threading
    t = threading.Timer(seconds, f)
    t.daemon = True
    t.start()


def t_normal():
    "a normal move, on a quick adapter and on a slow one (16 ms, the Windows default for many)"
    out = []
    for kind in ("quick", "slow", "echo"):
        with Fake(kind) as fake:
            arm = connect("fake", log=quiet)
            arm.start()
            t = time.time()
            arm.go(dict(P.HOME, yaw=40, shoulder=70), 2.0)
            t = time.time() - t
            tr = fake()
            off = max(abs(a - b) for a, b in zip(tr["q"][:5], (40, 70, -90, 0, 0)))
            out.append(f"{kind}: a 2.0 s move took {t:.1f} s, ended {off:.1f} deg away")
            assert off < 2.0, off
            arm.w.close()
    return "; ".join(out)


def t_no_hardware():
    "nothing is plugged in"
    try:
        connect("fake", log=quiet)
    except P.ServoError as e:
        return f'"{e}"'
    raise AssertionError("connected to nothing")


def t_two_programs():
    "a second program wants the arm"
    with Fake() as fake:
        arm = connect("fake", cameras=False, log=quiet)
        try:
            connect("fake", cameras=False, log=quiet)
            raise AssertionError("both got it")
        except P.ServoError as e:
            msg = str(e)
        arm.w.close()
    return f'"{msg[:110]}"'


def t_unplug_servos():
    "the servo cable falls out in the middle of a move, then goes back in"
    with Fake() as fake:
        arm = connect("fake", cameras=False, log=quiet)
        arm.start()
        after(0.8, lambda: None)
        t0 = time.time()
        after(0.8, lambda: fake("unplug", which="servos"))
        try:
            arm.go(dict(P.HOME, yaw=80, shoulder=60), 2.5)
            raise AssertionError("did not notice")
        except P.ServoError as e:
            msg, took = str(e), time.time() - t0 - 0.8
        time.sleep(0.3)
        a = fake("mark")
        time.sleep(1.5)
        b = fake("plug", which="servos")
        assert all(b["torque"]), "torque went off"
        assert b["peak"] < 0.5, b["peak"]
        arm2 = connect("fake", cameras=False, log=quiet)
        time.sleep(0.3)
        c = fake()
        assert apart(b, c) < 0.3
        fake("mark")
        q0 = c["q"]
        arm2.sv.home(seconds=2.0)
        d = fake()
        arm2.w.close()
        assert abs(d["q"][0]) < 2
    return f'noticed after {took:.2f} s ("{msg}"); it then moved {b["peak"]:.2f} deg in 1.5 s; plugging in and connecting moved it {apart(b, c):.2f} deg; home still works'


def t_crash():
    "the program is killed in the middle of a move, five times"
    worst = worst_start = 0.0
    with Fake() as fake:
        for k in range(5):
            p = subprocess.Popen([EXE, "-B", "-c", CRASHER], stdout=subprocess.PIPE, text=True)
            p.stdout.readline()
            time.sleep(0.7 + 0.43*k)
            p.kill()
            p.wait()
            p.stdout.close()
            time.sleep(0.4)
            fake("mark")
            time.sleep(1.0)
            b = fake()
            worst = max(worst, b["peak"])
            assert all(b["torque"])
            arm = connect("fake", cameras=False, log=quiet)   # start again: how far does it jump in the first 0.2 s?
            fake("mark")
            arm.move_joints = lambda target: arm.go(dict(arm.goal), 0.5)     # take over, but stay: any movement is a mistake
            arm.start()
            worst_start = max(worst_start, fake()["peak"])
            arm.w.close()
    return f"in the second after the crash it moved {worst:.2f} deg at most; taking over again moved it {worst_start:.2f} deg"


def t_stop_button():
    "you press stop in the middle of a move"
    with Fake() as fake:
        arm = connect("fake", cameras=False, log=quiet)
        arm.start()
        t0 = time.time()
        after(0.9, arm.w.stop.set)
        try:
            arm.go(dict(P.HOME, yaw=80, shoulder=60), 2.5)
            raise AssertionError("did not stop")
        except P.ServoError as e:
            took, msg = time.time() - t0 - 0.9, str(e)
        time.sleep(0.2)
        fake("mark")
        time.sleep(1)
        moved = fake()["peak"]
        arm.w.close()
        assert moved < 0.6, moved
    return f'stopped after {took:.2f} s ("{msg}"), then moved {moved:.2f} deg'


def t_dead_servo():
    "one servo's wire falls out in the middle of a move"
    with Fake() as fake:
        arm = connect("fake", cameras=False, log=quiet)
        arm.start()
        t0 = time.time()
        after(0.8, lambda: fake("dead", ids=[32]))
        try:
            arm.go(dict(P.HOME, yaw=60, shoulder=70), 4.0)
            raise AssertionError("did not notice")
        except P.ServoError as e:
            took, msg = time.time() - t0 - 0.8, str(e)
        arm.w.close()
        try:
            connect("fake", cameras=False, log=quiet)
            raise AssertionError("connected with a dead servo")
        except P.ServoError as e:
            again = str(e)
    return f'noticed after {took:.2f} s ("{msg}"); connecting again is refused ("{again[:60]}...")'


def t_overload():
    "a servo reports overload in the middle of a move"
    with Fake() as fake:
        arm = connect("fake", cameras=False, log=quiet)
        arm.start()
        t0 = time.time()
        after(0.8, lambda: fake("fault", id=21, err=1 << 5))
        try:
            arm.go(dict(P.HOME, yaw=60, shoulder=70), 4.0)
            raise AssertionError("did not notice")
        except P.ServoError as e:
            took, msg = time.time() - t0 - 0.8, str(e)
        b = fake()
        arm.w.close()
        assert all(b["torque"])
    return f'noticed after {took:.2f} s ("{msg}")'


def t_noise():
    "one answer in ten is garbage (a bad cable)"
    with Fake() as fake:
        arm = connect("fake", cameras=False, log=quiet)
        arm.start()
        fake("garbage", part=0.1)
        fake("mark")
        fails = 0
        for k in range(4):
            try:
                arm.go(dict(P.HOME, yaw=30*(-1)**k), 1.2)
            except P.ServoError:
                fails += 1
        fake("garbage", part=0.0)
        tr = fake()
        arm.w.close()
        assert abs(tr["q"][0]) < 45
    return f"4 moves, {fails} stopped by the noise, none went to a wrong place"


def t_old_pictures():
    "does the A010 look at where the block is NOW? (the PC was busy for 3 s while the block moved)"
    out = []
    for fresh in (False, True):
        with Fake("perfect") as fake:
            arm = connect("fake", log=quiet)
            arm.start()
            fake("hide")
            arm.learn_table()
            time.sleep(3)                                  # the camera keeps sending while nobody reads
            fake("bring")
            time.sleep(0.15)
            type(arm.depth).fresh = fresh
            n = len(arm.depth.blocks(2)[0])
            type(arm.depth).fresh = True
            arm.w.close()
            out.append(n)
    assert out[1] == 2, out
    return f"reading straight from the buffer it saw {out[0]} of 2 blocks, starting with a fresh picture {out[1]} of 2"


def t_change_steps():
    "does learning the table survive pictures that are still in the old steps? (both kinds of A010, 3 times each, the PC busy)"
    out = []
    for seed in ("5", "6"):
        with Fake("podium", "fix", "hidden", seed) as fake:
            arm = connect("fake", log=quiet)
            arm.start()
            fake("hide")
            for k in range(3):
                arm.learn_table()
                fake("bring")
                time.sleep(0.4)
                arm.park()
                h = arm.depth.heights()
                out.append(f"{h[35:65, 25:75].max():.0f}")
                assert 15 < h[35:65, 25:75].max() < 50, out
                fake("hide")
                time.sleep(0.4)
            kind = "radial" if arm.depth.radial else "straight"
            out.append(kind)
            arm.w.close()
    return "highest trophy above the empty podium, mm: " + " ".join(out)


def t_unplug_a010():
    "the A010 is unplugged while it looks, and again when it just freezes"
    out = []
    for how in ("unplug", "freeze"):
        with Fake() as fake:
            arm = connect("fake", log=quiet)
            arm.start()
            fake("hide")
            arm.learn_table()
            after(0.3, lambda: fake("unplug", which="a010") if how == "unplug" else fake("camera", which="a010", on=False))
            t0 = time.time()
            try:
                for _ in range(10):
                    arm.depth.blocks()
                raise AssertionError("did not notice")
            except CameraDead as e:
                out.append(f'{how}: after {time.time() - t0 - 0.3:.1f} s "{e}"')
            b = fake()
            assert all(b["torque"])
            arm.w.close()
    return "; ".join(out)


def t_unplug_vai():
    "the Vision AI is unplugged while it looks, and again when it just freezes"
    out = []
    for how in ("unplug", "freeze"):
        with Fake() as fake:
            arm = connect("fake", log=quiet)
            arm.start()
            after(0.4, lambda: fake("unplug", which="vai") if how == "unplug" else fake("camera", which="vai", on=False))
            t0 = time.time()
            try:
                for _ in range(20):
                    arm.wrist.look(3)
                raise AssertionError("did not notice")
            except CameraDead as e:
                out.append(f'{how}: after {time.time() - t0 - 0.4:.1f} s "{e}"')
            arm.w.close()
    return "; ".join(out)


def t_pick():
    "a whole camera-guided pick and place, in real time"
    with Fake("5") as fake:
        arm = connect("fake", log=quiet)
        arm.start()
        fake("hide")
        arm.learn_table()
        fake("bring")
        time.sleep(0.5)
        t0 = time.time()
        ok = arm.pick_and_place("red", (140.0, -5.0))
        b = fake()
        arm.w.close()
        red = next(k for k in b["blocks"] if k["color"] == "red")
        off = ((red["x"] - 140)**2 + (red["y"] + 5)**2)**0.5
        assert ok and off < 12 and red["upright"], (ok, red)
    return f"done in {time.time() - t0:.0f} s, {off:.1f} mm from the target"


def t_in_the_way():
    "something heavy is in the way of the arm (it cannot reach its goal)"
    with Fake("perfect", "empty") as fake:
        arm = connect("fake", cameras=False, log=quiet)
        arm.start()
        fake("push", n=[0, 25, 0])
        t0 = time.time()
        try:
            arm.go(dict(P.HOME, shoulder=40, elbow=-40), 2.0)
            arm.go(dict(P.HOME, yaw=-60, shoulder=40, elbow=-40), 2.0)
            raise AssertionError("did not notice")
        except P.ServoError as e:
            msg = str(e)
        b = fake("push", n=[0, 0, 0])
        arm.w.close()
        assert all(b["torque"])
    return f'"{msg}"'


def t_found_limp():
    "the arm lies limp on the table (power just came on): start it"
    with Fake("limp", "lying", "empty") as fake:
        a = fake("mark")
        for _ in range(40):                               # wait until it has finished falling
            time.sleep(0.25)
            a, old = fake("mark"), a
            if apart(a, old) < 0.02:
                break
        arm = connect("fake", cameras=False, log=quiet)
        time.sleep(0.3)
        b = fake()
        assert not any(b["torque"]), "connecting switched the torque on"
        assert apart(a, b) < 0.5, f"connecting moved it: {a['q']} {b['q']}"
        arm.start()
        time.sleep(0.3)
        c = fake()
        arm.w.close()
        assert all(c["torque"]) and max(abs(x - y) for x, y in zip(c["q"][:5], (0, 90, -90, 0, 0))) < 3, c["q"]
    return f"it lay at shoulder {a['q'][1]:.0f}, elbow {a['q'][2]:.0f}; connecting did not move it; start brought it home"


def t_find_ports():
    "finding which port is which, by unplugging"
    import find_ports
    ports = {"COM1", "COM5", "COM6", "COM7", "COM8"}
    things = iter([{"COM5"}, {"COM6", "COM7"}, {"COM8"}])
    state = dict(now=None)

    def ask(q):
        if "UNPLUG" in q:
            state["now"] = next(things)
            ports.difference_update(state["now"])
        elif "PLUG" in q:
            ports.update(state["now"])
        return ""
    got = find_ports.learn(ask, lambda: {p: None for p in ports}, lambda s: None)
    assert got == dict(servos="COM5", a010="COM6", vai="COM8"), got
    return str(got)


TESTS = [v for k, v in list(globals().items()) if k.startswith("t_")]

if __name__ == "__main__":
    from link import *
    quiet = lambda s: None
    words = [a for a in sys.argv[1:] if not a.startswith("-")]
    good = total = 0
    for f in TESTS:
        if words and not any(x in f.__name__ for x in words):
            continue
        total += 1
        try:
            r = f()
            good += 1
            print(f"  ok    {f.__doc__}\n           {r}", flush=True)
        except Exception as e:
            print(f"  FAIL  {f.__doc__}\n           {type(e).__name__}: {e}", flush=True)
    print(f"\n{good} of {total} passed")
