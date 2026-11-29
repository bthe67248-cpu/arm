"""track.py - follow an object on the table with the gripper hovering above it.

camera box -> pixel -> table (x, y) -> smooth -> IK -> servo ticks
The Vision AI V2 gives ~4-8 results per second, so we smooth the target and
cap how fast the arm may move, instead of jumping at every new box.
"""
import math
import threading
import time
import numpy as np
from arm_kinematics import ik
from joint_map import joints_to_targets
from pixel_to_table import pixel_to_table
from vision_ai import boxes

HOVER_Z = 0.08            # m above the table
MAX_STEP = 0.01           # m the target may move per loop (~0.5 m/s at 50 Hz)
ALPHA = 0.3               # smoothing: 0 = frozen, 1 = no smoothing
WANTED_CLASS = 0


class Tracker:
    def __init__(self, start_xy=(0.22, 0.0)):
        self.goal = np.array(start_xy, float)       # filtered target
        self.cmd = np.array(start_xy, float)        # where we're sending the arm

    def update_detection(self, data):
        hits = [b for b in boxes(data) if b[5] == WANTED_CLASS]
        if hits:
            cx, cy, w, h, score, cls = max(hits, key=lambda b: b[4])
            xy = pixel_to_table(cx, cy)
            self.goal = (1 - ALPHA) * self.goal + ALPHA * xy   # exponential smoothing

    def step(self):
        """Call at a steady rate (e.g. 50 Hz). Returns servo targets or None."""
        d = self.goal - self.cmd
        dist = np.linalg.norm(d)
        if dist > MAX_STEP:
            d *= MAX_STEP / dist                    # rate limit: no lunges
        self.cmd = self.cmd + d
        q = ik(self.cmd[0], self.cmd[1], HOVER_Z, phi=-math.pi / 2)
        if q is None:
            return None                             # out of reach: stay put
        names = ["base_yaw", "shoulder", "elbow", "wrist_pitch"]
        return joints_to_targets(dict(zip(names, q)))


def run(bus, cam, rate_hz=50):
    """bus: FeetechBus, cam: VisionAI that has been started.
    A background thread waits for detections, so a slow camera never stalls
    the 50 Hz control loop."""
    tr = Tracker()
    lock = threading.Lock()

    def reader():
        for data in cam.events():                   # blocks until the next result
            with lock:
                tr.update_detection(data)

    threading.Thread(target=reader, daemon=True).start()
    while True:
        t0 = time.monotonic()
        with lock:
            targets = tr.step()
        if targets:
            bus.move_many(targets)
        time.sleep(max(0.0, 1 / rate_hz - (time.monotonic() - t0)))
