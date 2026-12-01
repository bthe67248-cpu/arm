"""Checks your part (my_part.py, or the example if you have not written it) against Duet's own CAD functions."""
from base import *
import lib
from params import SERVO, M2_CLEAR, M2_HEAD_CB, HORN_FACE

if os.path.exists(os.path.join(HERE, "my_part.py")):
    from my_part import part
    print("checking YOUR my_part.py")
else:
    from lesson03_my_part import part
    print("my_part.py not found, so checking the example lesson03_my_part.py")

mine = part.val()
fr = lib.Frame((0, 0, -HORN_FACE), Y=(1, 0, 0), Z=(0, 0, 1))
duet = lib.build([lib.cyl((0, 0, 0), (0, 0, 1), 12, 4.0)], lib.horn_pattern(fr, +1, 4.0, cb=1.0))

# by hand: disc, minus the middle hole, minus four screw holes, minus the extra the counterbores take
R, T = 12.0, 4.0
hand = math.pi*R**2*T - math.pi*(SERVO["horn_center_d"]/2)**2*T \
    - 4*math.pi*(M2_CLEAR/2)**2*T - 4*math.pi*((M2_HEAD_CB/2)**2 - (M2_CLEAR/2)**2)*1.0
print(f"volume by hand {hand:.1f}, yours {mine.Volume():.1f}, Duet's {duet.Volume():.1f} mm3")
missing, extra = duet.cut(mine).Volume(), mine.cut(duet).Volume()
print(f"plastic Duet has that you do not: {missing:.2f} mm3;  plastic you have that Duet does not: {extra:.2f} mm3")
print("Same part." if missing + extra < 0.05 else "Different: compare the numbers at the top of your file.")

# does it fit the servo?
servo = lib.servo_dummy(lib.Frame((0, 0, -HORN_FACE), Y=(1, 0, 0), Z=(0, 0, 1)))
print(f"overlap with the servo: {mine.intersect(servo).Volume():.2f} mm3 (0 = it sits flat on the horn)")
print(f"plastic left between a screw head and the middle hole: {6 - 4.2/2 - 7/2:.2f} mm (one 0.4 mm line is the least that prints)")
