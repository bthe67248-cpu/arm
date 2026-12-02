"""Step 3: gravity torque three ways: your hand sum, Duet's controller, and MuJoCo."""
from common import *
import pairing as P

parts = [("upper arm", 107.7, 80.5), ("forearm", 70.3, 175.9), ("wrist", 38.8, 233.8),
         ("gripper", 81.0, 277.3), ("left finger", 6.9, 310.5), ("right finger", 6.3, 311.8)]
hand = sum(g/1000*9.81*mm/1000 for _, g, mm in parts)      # v3 has no counterbalance spring: the servos carry all of it

m = S.load(payload=0.0)
d = mujoco.MjData(m)
mj = S.gravity_torques(m, d, [0]*6)
_, (t_sh, t_el, t_wr) = P.gravity_ff(dict(shoulder=0, elbow=0, wrist_pitch=0))
print(f"shoulder, arm level (joint torque):  hand {hand:.4f}   controller {t_sh:.4f}   MuJoCo {mj[1]:.4f} N m")
print(f"elbow                              controller {t_el:.4f}   MuJoCo {mj[2]:.4f} N m")
print(f"wrist                              controller {t_wr:.4f}   MuJoCo {mj[3]:.4f} N m")
print(f"per shoulder servo (2:1 gear, 2 servos, 95 % per mesh): {mj[1]/(2*2*0.95):.3f} N m = {100*mj[1]/(2*2*0.95)/0.294:.0f} % of the 0.294 rating at 6 V")

worst, n = 0, 0
for sh in range(-15, 101, 5):
    for el in range(-128, 21, 4):
        for wr in range(-90, 106, 15):
            g = S.gravity_torques(m, d, np.radians([0, sh, el, wr, 0, 0]))
            t = P.gravity_ff(dict(shoulder=sh, elbow=el, wrist_pitch=wr))[1]
            worst = max(worst, abs(t[0]-g[1]), abs(t[1]-g[2]), abs(t[2]-g[3]))
            n += 1
print(f"controller against MuJoCo, {n} poses (roll 0, gripper shut): worst difference {worst:.5f} N m")

worst = 0
for roll in (-95, -45, 45, 95):
    for grip in (0, 32):
        g = S.gravity_torques(m, d, np.radians([0, 0, 0, 0, roll, grip]))
        worst = max(worst, abs(t_sh - g[1]), abs(t_el - g[2]), abs(t_wr - g[3]))
print(f"arm level, wrist rolled and gripper opened (the controller ignores both): worst {worst:.5f} N m")
