"""Lesson 7a: how much can it lift, and how far out? First by hand, then MuJoCo."""
from base import *
import mujoco
import servo as S
import pairing as P

NS = np.array([1, 2, 2, 1, 1, 1])                # servos per joint
LIMITS = {"6.0 V": 0.294, "7.4 V": 0.363}        # supplier's rated torque, N m per servo
TRIM = 0.0123                                    # a pair 2 counts apart loads one servo this much extra

m = S.load(False, 0.0, 0.5)
d = mujoco.MjData(m)


def most_grams(q, limit):
    """The heaviest payload no shoulder, elbow or wrist servo minds, at joint angles q."""
    S.set_payload(m, 0.0)
    g0 = S.gravity_torques(m, d, q)/NS
    S.set_payload(m, 0.1)
    per_kg = (S.gravity_torques(m, d, q)/NS - g0)/0.1
    best = 2.0
    for k in (1, 2, 3):
        room = limit - (TRIM if k < 3 else 0)
        if abs(g0[k]) > room:
            return 0
        for sign in (1, -1):
            if abs(per_kg[k]) > 1e-9 and (sign*room - g0[k])/per_kg[k] > 0:
                best = min(best, (sign*room - g0[k])/per_kg[k])
    return 1000*best


print(f"by hand, arm straight out: 0.556 N m from the arm, plus 9.81 x 0.335 x kg from the payload (v3 has no spring), shared by 2 servos and divided by the 2:1 gear (x 0.95 per mesh): each servo carries joint torque / 3.8")
for grams in (0, 25, 50, 100):
    hand = (0.5559 + 9.81*0.335*grams/1000)/(2*P.SHOULDER_RATIO*P.SHOULDER_EFF)
    S.set_payload(m, grams/1000)
    sim = S.gravity_torques(m, d, [0]*6)[1]/(2*P.SHOULDER_RATIO*P.SHOULDER_EFF)
    print(f"  {grams:3} g: hand {hand:.3f}, MuJoCo, per servo {sim:.3f} N m = {100*sim/0.294:.0f} % of the 6 V rating")

print("\nlifting from 25 mm above the base's bottom face, gripper as steep as the arm allows, pairs 2 counts apart:")
print("  reach   pitch   max at 6 V   max at 7.4 V")
for r in range(140, 341, 20):
    for pitch in range(90, -1, -5):
        q, ok, _ = S.ik_planar(r/1000, 0, 0.025, pitch)
        if ok:
            print(f"  {r} mm   {pitch:2} deg   {most_grams(q, LIMITS['6.0 V']):6.0f} g     {most_grams(q, LIMITS['7.4 V']):6.0f} g")
            break
    else:
        print(f"  {r} mm   out of reach")
print("(Duet's own check also makes sure nothing hits the table, so a few of its pitches are flatter.)")
