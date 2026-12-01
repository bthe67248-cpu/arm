"""Lesson 10: the gravity help assumes a servo stiffness of 8 N m per radian. What if the real servo is different?"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "mujoco_lesson"))
sys.dont_write_bytecode = True
from sim_bus import *

LEVEL = dict(yaw=0, shoulder=0, elbow=0, wrist_pitch=0, wrist_roll=0, gripper=25)
OUT45 = dict(LEVEL, shoulder=45, elbow=-45)
HOME_POSE = dict(P.HOME)


def stray(pose, real_kp, help_kp=8.0):
    """Power on at `pose`: how far the shoulder strays from the planned 3 s ramp in the first half second."""
    S.KP = real_kp
    real = P.gravity_ff
    P.gravity_ff = (lambda q, p=0.0: ({}, None)) if help_kp is None else (lambda q, p=0.0: real(q, p, k_servo=help_kp))
    try:
        bus = SimBus(pose, held_until=0.02)
        connect(bus).home(seconds=3.0)
        off = [r[1] - pose["shoulder"] - (90 - pose["shoulder"])*(10*(r[0]/3)**3 - 15*(r[0]/3)**4 + 6*(r[0]/3)**5)
               for r in bus.trace if r[0] < 0.5]
        v = max(abs(r[2]) for r in bus.trace if r[0] < 0.5)
        return min(off), max(off), v
    finally:
        S.KP, P.gravity_ff = 8.0, real


if __name__ == "__main__":
    print("shoulder at power-on: lowest and highest it strays from the plan, and its top speed")
    print("real KP   pose           help set for KP 8 (as written)    help set for the real KP       no help")
    for kp in (5, 6, 8, 12, 20):
        for name, pose in (("home", HOME_POSE), ("reaching out", OUT45), ("level", LEVEL)):
            cells = []
            for h in (8.0, float(kp), None):
                lo, hi, v = stray(pose, float(kp), h)
                cells.append(f"{lo:+.1f} to {hi:+.1f} deg, {v:3.0f} deg/s")
            print(f"  {kp:3}     {name:13}  {cells[0]:30}   {cells[1]:28}   {cells[2]}")
    print("\nthe safer layer, with k_servo set to the real KP:")
    sys.path.insert(0, HERE)
    from safer_pairing import make_safer
    Safer = make_safer(P)
    for kp in (5, 20):
        for name, pose in (("reaching out", OUT45), ("level", LEVEL)):
            S.KP = float(kp)
            bus = SimBus(pose, held_until=0.02)
            connect(bus)
            sv = Safer(bus, bus.cfg)
            sv.k_servo = float(kp)
            sv.home(seconds=3.0)
            S.KP = 8.0
            off = [r[1] - pose["shoulder"] - (90 - pose["shoulder"])*(10*(r[0]/3)**3 - 15*(r[0]/3)**4 + 6*(r[0]/3)**5) for r in bus.trace if r[0] < 0.5]
            print(f"  {kp:3}     {name:13}  {min(off):+.1f} to {max(off):+.1f} deg")
