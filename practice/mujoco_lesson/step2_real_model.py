"""Step 2: your IK on Duet's real model."""
import random

from common import *
from arm_math import ik, in_limits

m = S.load(payload=0.0)
d = mujoco.MjData(m)


def check(x, y, z, pitch):
    a = ik(x, y, z, pitch)
    if a is None:
        return None
    set_pose(m, d, np.radians(a + [0, 0]))
    p = tcp_mm(m, d).copy()
    tool = d.site_xmat[S.site_id(m)].reshape(3, 3)[:, 0]      # which way the tool points
    got = -math.degrees(math.atan2(tool[2], math.hypot(tool[0], tool[1])))
    return a, p, math.dist(p, (x, y, z)), abs(got - pitch)


for t in [(120, 90, 20, 90), (160, -120, 40, 60), (200, 0, 20, 90), (300, 0, 20, 90), (300, 0, 20, 30)]:
    r = check(*t)
    if r is None:
        print(t, "-> cannot reach")
        continue
    a, p, e, ep = r
    print(t, "->", np.round(a, 2), " MuJoCo tip:", np.round(p, 2), "" if in_limits(a) else " OUTSIDE LIMITS")

random.seed(2)
n, worst, worst_pitch, tried = 0, 0, 0, 20000
for _ in range(tried):
    t = (random.uniform(-330, 330), random.uniform(-330, 330), random.uniform(0, 300), random.uniform(0, 90))
    a = ik(*t)
    if a is None or not in_limits(a):
        continue
    _, _, e, ep = check(*t)
    n += 1
    worst, worst_pitch = max(worst, e), max(worst_pitch, ep)
print(f"{n} usable targets out of {tried}: worst tip error {worst:.1e} mm, worst pitch error {worst_pitch:.1e} deg")
