"""Lesson 15: does the software guide, with your arm's numbers (my_arm.py), agree with everything else?"""
import random

from base import *

# what goes wrong without my_arm: the guide's example arm, asked for a point on your table
sys.path.insert(0, os.path.join(WORK, "software-guide", "snippets"))
import arm_kinematics as ak
import mujoco
import servo as S
import pairing as P

m = S.load(False, 0.0)
d = mujoco.MjData(m)


def tip(q4):
    for a, v in zip(S.qadr(m), list(q4) + [0, 0]):
        d.qpos[a] = v
    S.mirror_fingers(m, d)
    mujoco.mj_forward(m, d)
    return d.site_xpos[S.site_id(m)]*1000 + [0, 0, 4]


target = (120, 90, 20)
q = ak.ik(*[v/1000 for v in target], -math.pi/2)
print(f"the guide as it is, asked for {target}: your arm would go to {np.round(tip(q), 0)}, {math.dist(tip(q), target):.0f} mm away"
      + (", which is UNDER the table" if tip(q)[2] < 0 else ""))

import my_arm
from my_arm import jm
a = my_arm.solve(*target, 90)
print(f"with my_arm: angles {np.round(a, 2)}, arm goes to {np.round(tip(np.radians(a)), 2)}")

random.seed(5)
n, worst = 0, 0
while n < 3000:
    t = [random.uniform(-330, 330), random.uniform(-330, 330), random.uniform(0, 300)]
    a = my_arm.solve(*t, random.uniform(0, 90))
    if a:
        n, worst = n + 1, max(worst, math.dist(tip(np.radians(a)), t))
print(f"{n} random reachable targets: worst miss {worst:.1e} mm on the real arm model")

sv = P.Servos(None, {j: dict(c) for j, c in P.DEFAULT.items()})
worst = 0
for _ in range(3000):
    deg = {j: random.uniform(c["limits_deg"][0] - 20, c["limits_deg"][1] + 20) for j, c in P.DEFAULT.items()}
    duet = dict(sv.motor_goals(deg))
    mine = jm.joints_to_targets({my_arm.NAMES.get(j, j): math.radians(v) for j, v in deg.items()})
    assert set(duet) == set(mine), (duet, mine)
    worst = max(worst, max(abs(duet[i] - mine[i]) for i in duet))
print(f"3000 random poses (some past the limits): the two programs' servo goals differ by at most {worst} count")
print("servo numbers:", {k: [c.id for c in v] for k, v in jm.JOINTS.items()})
raw = np.array([0, 100, 214, 255])
print("A010 readings", raw, "->", my_arm.a010_to_mm(raw), "mm (the table is at 429 mm, so about 214)")
