"""Lesson 3: what breaks if the real servo is not the size the code says? Nothing is saved.

    python lesson03_what_if.py 10.0        pretend F (horn center to the near case end) is 10.0, not 9.5
"""
from base import *
import lib
from params import SERVO, HALF_T, WALL_T

try:
    F = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
except ValueError:
    sys.exit("Give one number in mm, for example 10.0")
fr = lib.Frame((0, 0, 0), Y=(1, 0, 0), Z=(0, 0, 1))
length = SERVO["y_top"] - SERVO["y_bot"]
# the holder as designed: case pocket with 0.15 mm of room, open on top, floor with a hole for the bottom horn
room = 0.15
pocket = lib.box((-SERVO["W"]/2 - room, SERVO["y_bot"] - room, -HALF_T), (SERVO["W"]/2 + room, SERVO["y_top"] + room, HALF_T + 1))
block = lib.box((-14, -30, -HALF_T - WALL_T), (14, 14, HALF_T)).cut(pocket, *lib.horn_clear(
    lib.Frame((0, 0, 0), Y=(0, 1, 0), Z=(0, 0, 1)), -1, WALL_T))
# the real servo: the same case, but its axis is F from the near end. Put its case in the pocket, so its axis shifts.
shift = SERVO["y_top"] - F
case = lib.box((-10, SERVO["y_bot"], -HALF_T), (10, SERVO["y_top"], HALF_T))
horn = lib.cyl((0, shift, -HALF_T), (0, 0, -1), SERVO["idler_d"]/2, SERVO["idler_t"])
print(f"F = {F}: with the case in its pocket, the joint axis is {shift:+.2f} mm from where the design puts it")
print(f"  case against the pocket: {block.intersect(case).Volume():.1f} mm3 overlap")
print(f"  horn against its 17 mm clearance hole: {block.intersect(horn).Volume():.1f} mm3 overlap (0.5 mm of room all round)")
print(f"  on the coupon this shows as a horn {abs(shift):.2f} mm off the middle of its hole")
print(f"  on the arm: every servo held by its case puts its joint axis {abs(shift):.2f} mm off, and IK would not know")
