"""bench.py on the pretend test stand (fake_usb.py bench). TESTED ON PRETEND HARDWARE ONLY: nothing here says how a real HD1910M behaves.

    python test_bench.py              all tests (about 3 minutes, real time)
    python test_bench.py stall        only the tests with that word in their name
"""
import hashlib
import json
import os
import signal
import subprocess
import sys
import tempfile
import time

PC_ARM = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, PC_ARM)
from test_pc import EXE, Fake                                     # the same harness as the PC tests

TRAVEL = (-15.0, 40.0)
WATCHED = ("control/pairing.py", "sim/servo.py", "cad/params.py", "practice/vision_sim/real_servo.py", "sim/results_torque.json")


def result_file():
    d = tempfile.mkdtemp(prefix="bench_test_")
    return os.path.join(d, "results.json")


def run(args, out, timeout=150, fake=None, watch=None):
    """Run bench.py on the pretend stand. With fake, the truth is polled while it runs (the angle and the scale, every 20 ms)."""
    p = subprocess.Popen([EXE, "-B", os.path.join(PC_ARM, "bench.py"), "fake", "11", *args, f"out={out}"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, cwd=PC_ARM)
    trace, end = [], time.time() + timeout
    if watch:
        watch(p)
    while p.poll() is None and time.time() < end:
        if fake:
            t = fake()
            trace.append((time.time(), t["angle_deg"], t["scale_g"], t["goal"], t["zero_deg"]))
        time.sleep(0.02)
    if p.poll() is None:
        p.kill()
        raise AssertionError("bench.py did not finish")
    return p.stdout.read(), trace


def inside(trace, slack=1.5):
    lo, hi = min(t[1] for t in trace), max(t[1] for t in trace)
    assert TRAVEL[0] - slack <= lo and hi <= TRAVEL[1] + slack, f"the lever went to {lo:.1f} .. {hi:.1f} deg, the travel is {TRAVEL}"
    return lo, hi


def goals_inside(trace, zero):
    """Every goal that was ever sent, as the printed scale's angle."""
    deg = [zero + (t[3] - 2048)*360/4096 for t in trace]
    assert TRAVEL[0] - 1e-6 <= min(deg) and max(deg) <= TRAVEL[1] + 1e-6, (min(deg), max(deg))
    return min(deg), max(deg)


def read(out):
    return json.load(open(out))


def t_read_changes_nothing():
    "'read' prints the settings and writes nothing at all to the servo"
    out = result_file()
    with Fake("bench") as fake:
        text, _ = run(["read"], out)
        t = fake()
    assert "servo 11" in text and "P = 32" in text, text
    assert t["writes"] == [] and t["torque"] == 0, t
    return "no register written, torque stayed off"


def t_dims():
    "dimensions: all good, then one off by 0.5 mm names the arm parts"
    out = result_file()
    with Fake("bench") as fake:
        text, _ = run(["dims"], out)
        assert "inside the fit tolerance" in text, text
        text2, _ = run(["dims", "off=case_width:0.5"], out)
        assert "case_width is off by +0.50" in text2 and "elbow_cradle" in text2 and "SERVO['W']" in text2, text2
        d = read(out)["runs"]["dims"]
        assert d[0]["out_of_tolerance"] == [] and d[1]["out_of_tolerance"] == ["case_width"], d
        text3, _ = run(["dims", "off=axis_to_case_end:0.4"], out)
        assert "axis_to_case_end is off by +0.40" in text3 and "ALL links" in text3, text3
    return "good servo passes; width +0.5 and axis +0.4 are named with their parts"


def t_zero_and_travel():
    "zero, then speed: every motion stays inside -15 to +40 degrees, torque is off at the end, nothing permanent is written"
    out = result_file()
    with Fake("bench") as fake:
        text, _ = run(["zero"], out)
        z = read(out)["zero_offset_deg"]
        assert abs(z - fake()["zero_deg"]) < 0.5 and read(out)["sign"] == 1, (z, text)
        text, trace = run(["speed"], out, fake=fake)
        lo, hi = inside(trace)
        glo, ghi = goals_inside(trace, z)
        t = fake()
        assert t["torque"] == 0, t
        assert t["writes"] and min(t["writes"]) >= 40 and 0x37 not in t["writes"], t["writes"]
        r = read(out)["runs"]["speed"][-1]
        assert r["up_dps"] and 250 < r["up_dps"] < 600, r
    return f"lever {lo:.1f} to {hi:.1f} deg (goals {glo:.1f} to {ghi:.1f}), no load {r['up_dps']:.0f} up / {r['down_dps']:.0f} down deg/s, registers written {t['writes']}"


def t_speed_loaded():
    "speed with a weight: only the lift is swept fast, the lever stays inside the travel, and too heavy a weight is refused"
    out = result_file()
    with Fake("bench") as fake:
        run(["zero"], out)
        text, trace = run(["speed", "mass=400", "hole=100"], out, fake=fake)
        r = read(out)["runs"]["speed"][-1]
        inside(trace, 0.5)
        assert r["up_dps"] and r["up_dps"] < 480 and r["down_dps"] is None, r
        text2, _ = run(["speed", "mass=800", "hole=100"], out)
        assert "too much" in text2 and fake()["torque"] == 0, text2
    return f"400 g at 100 mm: lifting {r['up_dps']:.0f} deg/s, lever stayed inside the travel; 800 g refused"


def t_hold():
    "hold: 300 g at 100 mm holds with a small sag and a stiffness; 1 kg does not hold and the program ends cleanly"
    out = result_file()
    with Fake("bench") as fake:
        run(["zero"], out)
        text, trace = run(["hold", "mass=300", "hole=100"], out, fake=fake)
        h = read(out)["runs"]["hold"][-1]
        assert h["holds"] and 0.3 < h["sag_deg"] < 5 and 3 < h["stiffness_Nm_per_rad"] < 15 and h["amp_A"] > 0.1, (h, text)
        assert abs(h["torque_Nm"] - 0.3*9.80665*0.1) < 0.005, h
        text2, trace2 = run(["hold", "mass=1000", "hole=100"], out, fake=fake)
        h2 = read(out)["runs"]["hold"][-1]
        assert not h2["holds"] and ("does NOT hold" in text2 or "LET GO" in text2), (h2, text2)
        assert fake()["torque"] == 0
        text3, _ = run(["hold", "mass=1500", "hole=100"], out)
        assert "more than the lever was checked for" in text3, text3
        text4, _ = run(["hold", "mass=300", "hole=60"], out)
        assert "holes at" in text4, text4
    return f"300 g: sag {h['sag_deg']:.2f} deg, {h['stiffness_Nm_per_rad']} N m/rad; 1 kg: " + ("let go" if h2["fault"] else f"sag {h2['sag_deg']} deg, not held")


def t_stall():
    "stall: pushes last 2 s at most, the cool-down happens, and the torque is grams x arm"
    out = result_file()
    with Fake("bench") as fake:
        run(["zero"], out)
        text, trace = run(["stall", "limit=30", "pushes=2", "cool=3"], out, fake=fake)
        lo, hi = inside(trace, 2.0)
        runs = read(out)["runs"]["stall"]
        assert len(runs) == 2 and all(r["fault"] is None for r in runs), (runs, text)
        # longest unbroken time on the scale (more than 30 g)
        longest, start = 0.0, None
        for t, _, g, *_ in trace + [(trace[-1][0], 0, 0, 0, 0)]:
            if g > 30 and start is None:
                start = t
            elif g <= 30 and start is not None:
                longest, start = max(longest, t - start), None
        assert longest < 3.2, f"on the scale for {longest:.1f} s in one go"
        gap = [t for t, _, g, *_ in trace if g > 30]
        for r in runs:
            assert 0.05 < r["torque_Nm"] < 0.5 and abs(r["torque_Nm"] - r["scale_g"]/1000*9.80665*r["arm_mm"]/1000) < 0.002, r
            assert r["push_s"] <= 2.3 and r["mean_A"] > 0.1, r
        assert "cool-down 3 s" in text, text
        t = fake()
        assert t["torque"] == 0 and t["scale_g"] < 5, t
    return f"two pushes at 30 %: {runs[0]['torque_Nm']:.2f} and {runs[1]['torque_Nm']:.2f} N m, longest on the scale {longest:.1f} s, lever {lo:.1f} to {hi:.1f} deg"


def t_stall_full_and_scale():
    "stall at 100 % reaches the model's stall; no scale under the foot: it stops, not forever"
    out = result_file()
    with Fake("bench") as fake:
        run(["zero"], out)
        text, trace = run(["stall", "limit=100", "pushes=2", "cool=2"], out, fake=fake)
        runs = read(out)["runs"]["stall"]
        med = sorted(r["torque_Nm"] for r in runs)[len(runs)//2]
        assert 0.4 < med < 1.2 and all(0.9 < r["mean_A"] < 1.3 for r in runs), (runs, text)
        assert fake()["temp"] < 40 and fake()["torque"] == 0
    with Fake("bench") as fake2:                                    # nothing under the foot: the approach finds nothing and stops at -12
        run(["zero"], out)
        text2, trace2 = run(["stall", "limit=30", "pushes=1", "noscale=1"], out, fake=fake2, timeout=60)
        assert "found no platform" in text2 and fake2()["torque"] == 0, text2
        inside(trace2, 2.0)
    return f"100 %: {med:.2f} N m, {runs[0]['mean_A']:.2f} A (supplier 1.18, model 0.74)"


def t_backlash():
    "backlash: the servo's own sensor and the pointer both find the free play the pretend servo has"
    out = result_file()
    with Fake("bench") as fake:
        run(["zero"], out)
        play = fake()["play_deg"]
        text, trace = run(["backlash"], out, fake=fake)
        b = read(out)["runs"]["backlash"][-1]
        assert abs(b["encoder_deg"] - play) < 0.2 and abs(b["pointer_deg"] - play) < 0.25, (b, play)
        assert fake()["torque"] == 0 and fake()["hand"] == 0.0
    return f"free play {play:.2f} deg: sensor {b['encoder_deg']:.2f}, pointer {b['pointer_deg']:.2f}"


def t_ctrl_c():
    "Ctrl+C in the middle of a sweep: torque off, the lever inside the travel"
    out = result_file()
    with Fake("bench") as fake:
        run(["zero"], out)
        def stop(p):
            import threading
            threading.Timer(4.0, lambda: p.send_signal(signal.SIGINT)).start()
        text, trace = run(["speed"], out, fake=fake, watch=stop)
        assert "stopped by you" in text and "torque off" in text, text
        assert fake()["torque"] == 0
        inside(trace)
    return "stopped by you, torque off"


def t_unplugged():
    "the USB cable falls out in the middle of a hold: it stops with a message and does not crash"
    out = result_file()
    with Fake("bench") as fake:
        run(["zero"], out)
        def pull(p):
            import threading
            threading.Timer(5.0, lambda: fake("unplug", which="servos")).start()
        text, _ = run(["hold", "mass=200", "hole=100", "seconds=12"], out, fake=None, watch=pull)
        assert "STOPPED" in text and "Traceback" not in text, text
    return "stopped with a message, no crash"


def t_not_zeroed_and_limits():
    "without a zero it asks for one; angles outside the travel are refused; registers below 40 cannot be written"
    sys.path.insert(0, PC_ARM)
    import bench as B
    b = object.__new__(B.Bench)
    b.zero, b.sign = None, 1
    try:
        b.counts(0.0)
        raise AssertionError("no zero, no motion")
    except B.Outside as e:
        assert "zero" in str(e)
    b.zero = 2.0
    for deg in (-15.5, 40.5, 90.0):
        try:
            b.counts(deg)
            raise AssertionError(f"{deg} accepted")
        except B.Outside:
            pass
    assert b.counts(-15.0) < 2048 < b.counts(40.0)
    b.saved_ram = {}
    for addr in (5, 21, 0x37, 39):
        try:
            b.ram(addr, 1)
            raise AssertionError(f"register {addr} accepted")
        except ValueError:
            pass
    return "-15.5, 40.5 and 90 refused; registers 5, 21, 0x37 and 39 refused"


def t_report():
    "report: says good enough or not for each joint, names the files to change, and changes none of them"
    out = result_file()
    root = os.path.abspath(os.path.join(PC_ARM, "..", ".."))
    before = {f: hashlib.sha1(open(os.path.join(root, f), "rb").read()).hexdigest() for f in WATCHED if os.path.exists(os.path.join(root, f))}
    with Fake("bench") as fake:
        for a in (["dims"], ["zero"], ["speed"], ["hold", "mass=300", "hole=100"], ["stall", "limit=100", "pushes=2", "cool=2"], ["backlash"]):
            run(a, out)
        text, _ = run(["report"], out)
        t = fake()
    for must in ("PRETEND HARDWARE", "shoulder", "elbow", "wrist", "stall torque", "speed, no load", "free play", "sim/servo.py", "control/pairing.py", "LASH_DEG", "nothing is changed for you"):
        assert must in text, (must, text)
    assert any(w in text for w in ("GOOD ENOUGH", "THIN", "NOT ENOUGH")), text
    after = {f: hashlib.sha1(open(os.path.join(root, f), "rb").read()).hexdigest() for f in before}
    assert before == after, "a file of the arm changed"
    assert min(t["writes"]) >= 40 and 0x37 not in t["writes"], t["writes"]
    return "every joint judged, files unchanged, registers written: " + str(t["writes"])


TESTS = [v for k, v in list(globals().items()) if k.startswith("t_")]

if __name__ == "__main__":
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
    sys.exit(0 if good == total else 1)
