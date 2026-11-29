"""joint_map.py - joint angles (radians) <-> servo ticks, including paired servos.

A paired joint has two servos facing each other, so one of them turns the
"wrong" way. Each servo gets its own sign and zero offset, found by calibration.
"""
import math
from dataclasses import dataclass

TICKS_PER_REV = 4096                 # 12-bit encoder: 0.088 deg per tick
RAD_PER_TICK = 2 * math.pi / TICKS_PER_REV


@dataclass
class ServoCfg:
    id: int
    sign: int          # +1 or -1: which way is positive for this servo
    zero_ticks: int    # tick reading when the joint is at 0 rad
    min_ticks: int = 0
    max_ticks: int = 4095


# Example layout: 8 servos, shoulder and elbow are paired.
JOINTS = {
    "base_yaw":    [ServoCfg(1, +1, 2048)],
    "shoulder":    [ServoCfg(2, +1, 2048), ServoCfg(3, -1, 2048)],
    "elbow":       [ServoCfg(4, +1, 2048), ServoCfg(5, -1, 2048)],
    "wrist_pitch": [ServoCfg(6, +1, 2048)],
    "wrist_roll":  [ServoCfg(7, +1, 2048)],
    "gripper":     [ServoCfg(8, +1, 2048)],
}


def rad_to_ticks(cfg: ServoCfg, q: float) -> int:
    t = round(cfg.zero_ticks + cfg.sign * q / RAD_PER_TICK)
    return max(cfg.min_ticks, min(cfg.max_ticks, t))     # never leave the safe range


def ticks_to_rad(cfg: ServoCfg, ticks: int) -> float:
    return cfg.sign * (ticks - cfg.zero_ticks) * RAD_PER_TICK


def joint_range(name: str) -> tuple:
    """The angle range that EVERY servo of a joint can reach (radians)."""
    cfgs = JOINTS[name]
    ends = [(ticks_to_rad(c, c.min_ticks), ticks_to_rad(c, c.max_ticks)) for c in cfgs]
    return max(min(e) for e in ends), min(max(e) for e in ends)


def joints_to_targets(q: dict) -> dict:
    """{'shoulder': 0.5, ...} -> {servo_id: ticks} for FeetechBus.move_many()."""
    targets = {}
    for name, angle in q.items():
        lo, hi = joint_range(name)
        angle = max(lo, min(hi, angle))   # clamp the JOINT, so a pair never splits
        for cfg in JOINTS[name]:
            targets[cfg.id] = rad_to_ticks(cfg, angle)
    return targets


def joint_angle_from_ticks(name: str, ticks_by_id: dict) -> float:
    """Average the servos of a joint. A big disagreement means a bad calibration
    (or a stripped gear), and the pair is fighting itself."""
    angles = [ticks_to_rad(c, ticks_by_id[c.id]) for c in JOINTS[name]]
    if max(angles) - min(angles) > math.radians(2.0):
        print(f"warning: {name} servos disagree by "
              f"{math.degrees(max(angles) - min(angles)):.1f} deg")
    return sum(angles) / len(angles)


if __name__ == "__main__":
    t = joints_to_targets({"shoulder": math.radians(30)})
    print(t)                                    # {2: 2389, 3: 1707}
    print(math.degrees(joint_angle_from_ticks("shoulder", t)))   # ~30
