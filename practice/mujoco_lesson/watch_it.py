"""Watch the simulated arm move in a window. Close the window to stop.

    python watch_it.py                     goes to 120, 90, 20 with the gripper straight down
    python watch_it.py 160 -120 40 60      goes to your own target: x y z pitch
    python watch_it.py 300 0 25 30 sag     the same without the gravity help, so you can see it sag
"""
import sys
import time

import mujoco.viewer
from common import *
from arm_math import ik, in_limits
from step4_move import simulate

words = [a for a in sys.argv[1:] if a.lower() != "sag"]
try:
    numbers = [float(a.rstrip(",")) for a in words]
except ValueError:
    sys.exit("Give four numbers: x y z pitch. For example: 300 0 25 30")
if len(numbers) not in (0, 4):
    sys.exit(f"Give four numbers (x y z pitch) or none. You gave {len(numbers)}.")
target = tuple(numbers) if numbers else (120, 90, 20, 90)
angles = ik(*target)
if angles is None:
    sys.exit(f"{target} is out of reach.")
if not in_limits(angles):
    sys.exit(f"{target} breaks a joint limit: yaw, shoulder, elbow, wrist = {np.round(angles, 1)}")

window = {}


def draw(m, d):
    if "v" not in window:
        window["v"] = mujoco.viewer.launch_passive(m, d, show_left_ui=False, show_right_ui=False)
        window["t"] = time.time() - d.time
    if not window["v"].is_running():
        window["closed"] = True
        return False
    window["v"].sync()
    time.sleep(max(0, window["t"] + d.time - time.time()))
    return True


r = simulate(target, feedforward="sag" not in [a.lower() for a in sys.argv], move_s=2.0, hold_s=6.0, draw=draw)
if window.get("closed"):
    print("Window closed before the end, so there is no result to show.")
else:
    print("wanted", target[:3], " got", np.round(r["tip"], 1), f" off by {r['err']:.1f} mm")
    window["v"].close()
