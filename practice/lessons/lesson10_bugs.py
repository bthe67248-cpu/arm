"""Lesson 10: put five bugs the reviewers found back in, one at a time, and look at what they do."""
from base import *
import mujoco
import pairing as P
import servo as S

print("1. The wrist roll sign: the jaws should stay square to the table at every yaw")
m = S.load(False, 0.0)
d = mujoco.MjData(m)
for yaw in (0, 22, 45, 90):
    line = f"   yaw {yaw:2}:"
    for name, roll in (("fixed, roll = +yaw", S.roll_for_yaw(math.radians(yaw))), ("bug, roll = -yaw", -math.radians(yaw))):
        q, ok, _ = S.ik_planar(0.15*math.cos(math.radians(yaw)), 0.15*math.sin(math.radians(yaw)), 0.03, 90)
        q[4] = roll
        for a, v in zip(S.qadr(m), q):
            d.qpos[a] = v
        S.mirror_fingers(m, d)
        mujoco.mj_forward(m, d)
        y = d.site_xmat[S.site_id(m)].reshape(3, 3)[:, 1]             # the direction the jaws close in
        off = math.degrees(math.atan2(y[1], y[0])) % 90
        off = min(off, 90 - off)
        line += f"   {name}: {off:4.1f} deg off square"
    print(line)

print("\n2. A reply taken from an echo: the adapter repeats our own question, then the servo answers 2064")
ask = P.packet(21, P.READ, bytes([P.ADDR_PRESENT, 2]))
body = bytes([21, 4, 0, 0x10, 0x08])
wire = ask + b"\xff\xff" + body + bytes([P.checksum(body)])
for name, sent in (("bug  ", None), ("fixed", ask)):
    _, err, par, _ = P.parse_status(wire, 21, 2, sent)
    print(f"   {name}: position {par[0] | par[1] << 8}, error byte {err} {'(it read our own question: ' + par.hex(' ') + ')' if sent is None else ''}")

print("\n3. Torque on before goal = present: the servo's old goal is still 2048 (worked out, not simulated)")
print("   2048 means 0 deg at most joints, but at the geared shoulder it means 42.5 deg (the pinion is at its timing mark)")
for start in (30, 60, 90):
    print(f"   shoulder at {start} deg: bug jumps {P.SHOULDER_REF_DEG - start:+.1f} deg as fast as it can, fixed jumps 0 deg")

print("\n4. The fast swing: no limit on how hard the yaw is asked to turn")
import check_tipping as T
for sec in (1.5, 1.0, 0.8, 0.6):
    r = T.dynamic_cop(0.5, T.swing_waypoints(0.30, 0.05), sec)
    print(f"   180 degrees in {sec} s: told to stop at 90, reaches {r['peak_yaw_deg']:.1f} deg (limit 115, first design reached 126 and hit the mast)")

print("\n5. Roll that is not wrapped: the gripper is the same after half a turn, so there is no need to wind up the cable")
for yaw in (60, 110):
    print(f"   yaw {yaw}: bug rolls {yaw} deg ({'past' if yaw > 95 else 'inside'} the 95 deg limit), fixed rolls {math.degrees(S.roll_for_yaw(math.radians(yaw))):.0f} deg")
