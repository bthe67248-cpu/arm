"""Lesson 11: the gripper's geometry by hand, checked against Duet's CAD meshes."""
from base import *
import assembly as A
import parts as P
from params import GEAR, PIVOT_L, PAD, TCP_X

print("gears")
r = GEAR["m"]*GEAR["z"]/2
print(f"  pitch radius = module x teeth / 2 = {GEAR['m']} x {GEAR['z']} / 2 = {r} mm, so the pivots are {2*r} mm apart "
      f"(CAD: {2*abs(PIVOT_L[1])})")
print(f"  one tooth is 360 / {GEAR['z']} = {360/GEAR['z']} deg; {GEAR['backlash']} mm of backlash is {math.degrees(GEAR['backlash']/r):.1f} deg of finger wobble")

beta = math.degrees(P.pad_beta())
px, py = PIVOT_L[0], abs(PIVOT_L[1])
print(f"\npads: built {beta:.2f} deg off straight, so they are parallel when the finger has opened {beta:.2f} deg")
mesh = A.load_meshes()
pads = {n: mesh[n][1] for n in ("finger_L", "finger_R")}


def gap_by_hand(deg, along):
    """Distance between the pad faces at `along` mm from the fingertip, jaw opened `deg`."""
    b, a = math.radians(beta), math.radians(deg)
    x = PAD["tip_x"] - px - along*math.cos(b)            # the point on the left pad, measured from the pivot
    y = py - along*math.sin(b)
    return 2*(py - (-x*math.sin(a) + y*math.cos(a)))     # rotate it outward by a, then mirror for the other finger


def gap_in_cad(deg, along):
    """Measured: slide a line between the two posed finger meshes."""
    T = A.fk([0, 0, 0, 0, 0, math.radians(deg)])
    base = np.linalg.inv(T["roll"])
    ys = []
    b, a = math.radians(beta), math.radians(deg)
    x = px + (PAD["tip_x"] - px - along*math.cos(b))*math.cos(a) + (py - along*math.sin(b))*math.sin(a)
    for n, link, sign in (("finger_L", "jaw", -1), ("finger_R", "jaw2", 1)):
        m = pads[n].copy()
        m.apply_transform(base @ T[link])
        hit, *_ = m.ray.intersects_location([[x, 0, 5.0]], [[0, sign, 0]])
        ys.append(abs(hit[:, 1]).min() if len(hit) else float("nan"))
    return sum(ys)


print("  jaw     gap at the tip            gap near the root (27 mm in)")
print("  deg     by hand   in the CAD      by hand   in the CAD")
for deg in (5, 10, round(beta, 2), 20, 25, 32):
    print(f"  {deg:5}   {gap_by_hand(deg, 1.5):7.2f}   {gap_in_cad(deg, 1.5):7.2f}         {gap_by_hand(deg, 27):7.2f}   {gap_in_cad(deg, 27):7.2f}")

print("\ngrip force: the servo pushes because its goal is past where the cube stops it")
lever = math.hypot(PAD["tip_x"] - px - PAD["len"]/2*math.cos(math.radians(beta)), py - PAD["len"]/2*math.sin(math.radians(beta)))
for squeeze in (1, 2, 3, 5):
    torque = 8*math.radians(squeeze)
    print(f"  {squeeze} deg too far: torque 8 x {math.radians(squeeze):.4f} rad = {torque:.3f} N m, shared by two fingers, "
          f"{lever:.0f} mm from the pivot: {torque/2/(lever/1000):.2f} N per pad")
print("  (friction in the servo and gears takes some of it. Lesson 12 measures it.)")
print("\nholding a 33.5 g cube takes: weight / 2 pads / friction")
for mu in (0.6, 0.35, 0.15, 0.08, 0.04):
    print(f"  friction {mu}: {0.0335*9.81/2/mu:.2f} N per pad")
