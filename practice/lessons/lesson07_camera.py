"""Lesson 7c: what can the A010 depth camera see? First by hand, then Duet's simulated camera."""
from base import *
from params import A010_LENS_Z, FOOT_LIFT

print("by hand:")
Z = A010_LENS_Z + FOOT_LIFT                                  # lens above the real table
width, depth = 2*Z*math.tan(math.radians(35)), 2*Z*math.tan(math.radians(30))
print(f"  lens {Z:.0f} mm above the table: it sees {width:.0f} x {depth:.0f} mm, so one pixel is {width/100:.1f} x {depth/100:.1f} mm")
print(f"  a 20 mm cube is about {20/(width/100):.0f} x {20/(depth/100):.0f} pixels")
for unit in (1, 2, 3):
    print(f"  UNIT={unit}: the biggest number it can send is 255 x {unit} = {255*unit} mm: "
          + ("CANNOT see the table" if 255*unit < Z else f"sees the table, in {unit} mm steps"))
print(f"  UNIT=0: d = (p/5.1)^2, so near the table one step is {2*math.sqrt(Z)/5.1:.1f} mm")

print("\nif the sensor measures along each slanted ray instead of straight down:")
for name, tx, ty in (("middle", 0, 0), ("edge of the long side", math.tan(math.radians(35)), 0), ("corner", math.tan(math.radians(35)), math.tan(math.radians(30)))):
    ray = Z*math.sqrt(1 + tx*tx + ty*ty)
    print(f"  bare table, {name:22} reads {ray:.0f} mm, so 'lens height - reading' says {Z - ray:+.0f} mm instead of 0")

print("\nDuet's simulated camera (1 % noise, 2 mm steps, 8 frames averaged):")
import check_cameras as C
park = np.radians([0, 100, -10, 0, 0, 0])
for mode in ("planar", "radial"):
    ref, _, xy_ref, eye = C.a010_capture(C.scene(park, objects=[]), mode, frames=16)
    items = C.scene(park)
    shot, *_ = C.a010_capture(items, mode, frames=8)
    good = C.object_report(C.height_map(shot, ref, mode), items, xy_ref)
    naive = C.object_report(A010_LENS_Z - shot, items, xy_ref)
    print(f"  sensor type: {mode}")
    for g, n in zip(good, naive):
        a = f"{g['measured_height_mm']:5.1f} mm" if g["found"] else "not found"
        b = f"{n['measured_height_mm']:6.1f} mm" if n["found"] else "not found"
        print(f"    {g['object']:20} really {g['true_height_mm']:2} mm   bare-table map: {a:9}   lens height - reading: {b}")
