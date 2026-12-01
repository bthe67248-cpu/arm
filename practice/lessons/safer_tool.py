"""Drive the real arm through the safer layer. TESTED IN SIMULATION ONLY. Read FIRST_POWER_UP.md first.

    python safer_tool.py COM5 scan                       list the servos (nothing moves)
    python safer_tool.py COM5 watch                      torque OFF, print the joint angles
    python safer_tool.py COM5 zero --joint elbow         torque OFF, store the zero pose
    python safer_tool.py COM5 check --joint elbow        are the two servos of a pair together?
    python safer_tool.py COM5 home                       now in pc_arm: run_pc.py COM5 home
    python safer_tool.py COM5 park                       now in pc_arm: run_pc.py COM5 park
    python safer_tool.py COM5 off                        torque OFF at once: the arm FALLS
"""
import argparse
import os
import sys

from base import *
import pairing as P
from safer_pairing import make_safer

P.CONFIG = os.path.join(os.path.dirname(HERE), "arm_config.json")        # your settings, next to the lessons


def sure(question):
    if input(question + " Type yes: ").strip().lower() != "yes":
        sys.exit("Stopped. Nothing was sent.")


def main(argv=None, make_bus=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("cmd", choices=["scan", "watch", "zero", "check", "home", "park", "off"])
    ap.add_argument("--joint", choices=P.JOINT_ORDER)
    ap.add_argument("--stiffness", type=float, help="not used any more")
    ap.add_argument("--echo", action="store_true", help="your adapter repeats what it sends")
    a = ap.parse_args(argv)
    if a.cmd in ("zero", "check") and not a.joint:
        sys.exit(f"Add --joint and one of: {', '.join(P.JOINT_ORDER)}")
    if a.cmd in ("home", "park"):
        sys.exit("Use the PC program instead: it reads the P of the servos, sets the current limits, and watches heat and current.\n"
                 f"Go to the pc_arm folder:   python run_pc.py {a.port} {a.cmd}")
    if a.cmd == "off":
        sure("The arm will FALL. Is someone holding it, or is it resting on foam?")
    if a.cmd in ("watch", "zero"):
        sure("Torque goes off and the arm can FALL. Is it held or resting on something?")
    bus = make_bus(a) if make_bus else P.Bus(a.port, echo=a.echo)
    sv = make_safer(P)(bus, P.load_config())
    sv.k_servo = a.stiffness or 8.0
    ids = [m[0] for j in P.JOINT_ORDER for m in sv.cfg[j]["motors"]]
    if a.cmd == "scan":
        for j in P.JOINT_ORDER:
            for sid, _ in sv.cfg[j]["motors"]:
                try:
                    p = sv.present(sid)
                    print(f"{j:12} servo {sid}: position {p['pos']}, {p['volts']} V, gains {sv.gains(sid)}")
                except IOError as e:
                    print(f"{j:12} servo {sid}: {e}")
    elif a.cmd == "watch":
        sv.torque(ids, False)
        for j in P.JOINT_ORDER:
            print(f"  {j}: + is {P.POSITIVE[j]}")
        print("Move each joint by hand. Ctrl+C to stop.")
        try:
            while True:
                print("  ".join(f"{j} {v:+7.1f}" for j, v in sv.read_joints().items()), end="\r")
                P.time.sleep(0.2)
        except KeyboardInterrupt:
            print()
    elif a.cmd == "zero":
        if input(f"Put {a.joint} at {P.ZERO_POSE_DEG[a.joint]} deg against a square, then press Enter (n to stop)... ").strip().lower() == "n":
            sys.exit("Stopped. Nothing was stored.")
        print("stored and read back:", sv.calibrate_joint_zero(a.joint))
    elif a.cmd == "check":
        if len(sv.cfg[a.joint]["motors"]) < 2:
            print(f"{a.joint} has one servo, so there is nothing to compare.")
        else:
            print("counts apart:", sv.pair_mismatch_counts(a.joint), "(0 or 1 is good; move the joint by hand and check again)")
    elif a.cmd == "off":
        sv.torque(ids, False)
        print("torque off.")


if __name__ == "__main__":
    try:
        main()
    except IOError as e:
        sys.exit(f"STOPPED: {e}")
