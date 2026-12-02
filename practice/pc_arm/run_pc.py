"""Runs the arm's jobs from this PC.

    python run_pc.py fake still                        the tip stays at one point, the arm moves around it
    python run_pc.py fake pick red                     find the red block, pick it up, put it at (140, -5)
    python run_pc.py fake podium award                 the podium (also: fix, heights, crowded)
    python run_pc.py fake home        python run_pc.py fake park
    python run_pc.py fake calibrate                    the arm finds its own small errors (about 12 minutes; one trophy, no podium)
    python run_pc.py COM5 still                        the real arm: first read FIRST_POWER_UP.md and run find_ports.py learn
    add: watch (a window, pretend arm only), script (no learned skills), seed=6 (another table)
"""
import os
import subprocess
import sys

import link
from link import *
from guard import Guard as PathGuard

FOLDER = os.path.dirname(os.path.abspath(__file__))


def guarded(arm, log=print):
    """Looks before every move: a path that would touch the table, base, mast, A010 or the arm itself is refused."""
    g, plain = PathGuard(), arm.go
    arm.refused = 0

    def go(target, seconds):
        bad = g.path(arm.goal, target, floor=4.0)
        if bad and not g.problem(arm.goal, floor=4.0):
            arm.refused += 1
            log(f"   refused: {bad} would touch")
            raise Trouble(f"{bad} would touch")
        plain(target, seconds)
    arm.go = go
    return arm


def still(arm, seconds=24.0, log=print):
    from still import Keep, Show
    show = Show(seconds=seconds)
    arm.over(show.joints(0.0))
    keep = Keep(arm, "feedback")
    w, t0, n = arm.w, clock.monotonic() + 1.0, 0
    while True:
        t = clock.monotonic() - t0                        # by the clock: a slow adapter makes it coarser, not slower
        if t >= seconds:
            break
        arm.sv.move(keep.goals(show, max(0.0, t)))
        n += 1
        if n % 2 == 0:
            arm.watch(1)
        w.run(max(0.0, t0 + t + 0.02 - clock.monotonic()))
    arm.goal = show.joints(seconds)
    log(f"done: {n/(seconds + 1):.0f} corrections a second")
    arm.up()


def W_gold():
    import world
    return world.CLASSES.index("gold")


def park(arm):
    """Stand the arm up (brain.PARK, shoulder 100, elbow -10) and switch off. The shoulder spring lifts the arm when torque is off, so the old
    low pose 30 mm above the table does not stay put (the tip dips onto the table, then the arm swings up and folds); upright the spring and the weight balance and
    the arm stays (MuJoCo torque-off test in v2_reports/spring.md)."""
    arm.park()
    arm.sv.torque([m[0] for j in P.JOINT_ORDER for m in arm.sv.cfg[j]["motors"]], False)


def main(argv, log=print, fake=None):
    words = [a for a in argv if not a.startswith("--") and "=" not in a]
    if len(words) < 2:
        sys.exit(__doc__)
    port, job = words[0], words[1]
    if job not in ("still", "pick", "podium", "home", "park", "calibrate", "weigh"):
        sys.exit(__doc__)
    opts = dict(a.split("=") for a in argv if "=" in a and not a.startswith("--"))
    seed, kind = opts.get("seed", "5"), next((a for a in words if a in ("award", "fix", "heights", "crowded")), "award")
    stiff = float(argv[argv.index("--stiffness") + 1]) if "--stiffness" in argv else None
    cams, p = job in ("pick", "podium", "calibrate"), None
    ports = {}
    if port != "fake":
        ports = {k: v for k, v in settings().items() if k != "servos"} if cams else {}
        if cams and len(ports) < 2:
            sys.exit("The camera ports are not known yet. Run: python find_ports.py learn")
        if input("Foam under the arm, hands and face out of its reach, everyone warned? Type yes: ").strip().lower() != "yes":
            sys.exit("Stopped. Nothing was sent.")
    elif fake is None:
        extra = ["calib"] if job == "calibrate" else (["podium", kind, "hidden"] if job == "podium" else []) + (["watch"] if "watch" in words else []) + [seed]
        p = subprocess.Popen([sys.executable, "-B", os.path.join(FOLDER, "fake_usb.py"), *extra], stdout=subprocess.PIPE, text=True)
        if "is on" not in p.stdout.readline():
            sys.exit("The pretend arm did not start. Is another one still open?")
    if port == "fake":
        import socket
        c = None
        if fake is None:
            c = socket.create_connection(("127.0.0.1", 7000), timeout=20)
            f = c.makefile("rb")

        def table(what):
            if fake is not None:                          # (a test already holds the test channel)
                fake(what)
            else:
                c.sendall(json.dumps(dict(do=what)).encode() + b"\n")
                f.readline()
            clock.sleep(0.4)
    else:
        def table(what):
            input("Take everything off the table (the podium stays), then press Enter: " if what == "hide" else "Now put the things on the table, hands away, then press Enter: ")
    good, arm, where = False, None, "holding"
    try:
        if job == "podium":
            import podium
            # a podium is taller than the bare table, so it has to be there when the empty table is learned
            arm = connect(port, stiffness=stiff, arm_class=podium.Master, log=log, calibration=opts.get("cal"), **ports)
            if "script" not in words:
                arm.near, arm.feel = podium.Near(arm, opts.get("grab", "grab3_a")), podium.Feel(arm, opts.get("place", "place"))
        else:
            if job == "calibrate":
                import podium
                arm = connect(port, stiffness=stiff, arm_class=podium.Master, log=log, calibration=False, **ports)
                arm.bare_table = True
            else:
                arm = connect(port, stiffness=stiff, cameras=cams, log=log, calibration=opts.get("cal"), **ports)
        arm.parking = job == "park"                       # (a hot servo stops everything, but it has to be possible to put the arm down)
        if job != "calibrate":                            # (the calibration touches the table on purpose: the guard would refuse it)
            guarded(arm, log)
        arm.start()
        if cams:
            table("hide")
            arm.learn_table()
            if job == "podium" and hasattr(arm, "cal"):
                podium.use_calibrated(arm, kind)
                if not arm.find_podium():
                    raise Trouble("the podium is not in its place")
            table("bring")
        if job == "pick":
            good = arm.pick_and_place(words[2] if len(words) > 2 and words[2] in CLASSES else None, (140.0, -5.0))
        elif job == "podium":
            want = dict(podium.RANK)
            if kind == "heights":
                seen = arm.survey(40)
                order = sorted(seen, key=lambda k: -seen[k]["h"])
                want, arm.tall_of = {k: r + 1 for r, k in enumerate(order)}, {k: seen[k]["h"] for k in order}
            good = len(want) == 3 and arm.arrange(want)
        elif job == "calibrate":
            table("hide")
            arm.learn_table()
            table("bring")
            calib.full(arm, calib.SPOTS[0], W_gold(), log=log)
            where_to = opts.get("save", CALIBRATION if port != "fake" else os.path.join(FOLDER, "calibration_fake.json"))
            calib.save(arm, where_to)
            log(f"saved in {where_to}")
            good = True
        elif job == "weigh":                              # the arm weighs itself: the sag in two poses gives stiffness and friction
            r = arm.self_test()
            for j, v in r.items():
                log(f"   {j}: stiffness {v['k']:.1f} N m per radian per servo, gears hold back {v['friction']:.2f} N m")
            log(f"   (it works with {arm.steady['k']:.1f})")
            good = all(0.6 < v["k"]/arm.steady["k"] < 1.5 and v["friction"] < 0.2 for v in r.values())
            if not good:
                log("   STOP: that is not what this arm was tested with (stiffness 6.5 to 7.5, friction 0.09 to 0.14 in the simulation)")
        elif job == "still":
            still(arm, log=log)
            good = True
        elif job == "park":
            park(arm)
            good, where = True, "parked, torque off"
        else:
            good = True
        if job != "park":
            arm.up()
    except KeyboardInterrupt:
        log("Ctrl+C")
    except (P.ServoError, Trouble, CameraDead) as e:
        log(f"STOPPED: {e}")
    finally:
        if arm:
            refused = getattr(arm, "refused", 0)
            log(f"{'done' if good else 'NOT done'}. The arm is {where}." + (f" {refused} moves were refused by the path guard." if refused else ""))
            arm.w.close()
        if port == "fake" and c:
            c.close()
        if p:
            if "watch" in words:
                input("Press Enter to close the pretend arm: ")
            p.terminate()
            p.wait()
            p.stdout.close()
    return good, arm


if __name__ == "__main__":
    sys.exit(0 if main(sys.argv[1:])[0] else 1)
