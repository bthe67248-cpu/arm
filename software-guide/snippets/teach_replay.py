"""teach_replay.py - the simplest way to "train" an arm: show it, then replay.

teach : torque off, you move the arm by hand, Enter saves a waypoint, q quits.
replay: torque on (no jump), glide through the waypoints with smooth timing.
Usage: python teach_replay.py COM5 teach   |   python teach_replay.py COM5 replay
Support the arm with your hand before torque goes off: it will drop.
"""
import json
import sys
import time
from feetech_bus import FeetechBus, ADDR_PRESENT_POSITION
from joint_map import JOINTS

IDS = [c.id for cfgs in JOINTS.values() for c in cfgs]


def read_all(bus):
    raw = bus.sync_read(ADDR_PRESENT_POSITION, 2, IDS)
    return {sid: b[0] | (b[1] << 8) for sid, b in raw.items()}


def min_jerk(s):
    """0 -> 1 with zero speed and acceleration at both ends (no jolts)."""
    return 10 * s**3 - 15 * s**4 + 6 * s**5


def glide(bus, start, goal, seconds, rate_hz=50):
    steps = max(1, int(seconds * rate_hz))
    for k in range(1, steps + 1):
        s = min_jerk(k / steps)
        bus.move_many({sid: round(start[sid] + s * (goal[sid] - start[sid])) for sid in goal})
        time.sleep(1 / rate_hz)


def teach(bus, path="waypoints.json"):
    for sid in IDS:
        bus.set_torque(sid, False)
    points = []
    while input(f"[{len(points)} saved] Enter = save pose, q = quit: ").strip() != "q":
        points.append(read_all(bus))
    json.dump([{str(k): v for k, v in p.items()} for p in points], open(path, "w"))
    print(f"saved {len(points)} waypoints to {path}")


def replay(bus, path="waypoints.json", seconds_per_move=2.0):
    points = [{int(k): v for k, v in p.items()} for p in json.load(open(path))]
    for sid in IDS:
        bus.hold_here(sid)
    here = read_all(bus)
    for p in points:
        glide(bus, here, p, seconds_per_move)
        here = p


if __name__ == "__main__":
    bus = FeetechBus(sys.argv[1])
    teach(bus) if sys.argv[2] == "teach" else replay(bus)
