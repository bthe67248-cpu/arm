"""Step 5: IK by small corrections (the Jacobian method), compared with your formula."""
import random

from common import *
from arm_math import ik, in_limits, fk, LIMITS

m = S.load(payload=0.0)
d = mujoco.MjData(m)
sid, da = S.site_id(m), S.dadr(m)
LO, HI = np.radians(np.array(list(LIMITS.values()))).T


def jacobian(q4):
    """mm of tip movement per radian of each of the four joints."""
    set_pose(m, d, np.append(q4, [0, 0]))
    jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    mujoco.mj_jacSite(m, d, jp, jr, sid)
    return jp[:, da[:4]]*1000


def solve(x, y, z, pitch, damping=20.0, steps=200, show=False):
    """Four things to get right (x, y, z, pitch) and four joints to do it with."""
    q = np.clip(np.radians([math.degrees(math.atan2(y, x)), 60, -90, -60]), LO, HI)      # starting guess
    for n in range(steps):
        J = jacobian(q)
        tip_error = np.array([x, y, z]) - tcp_mm(m, d)
        pitch_error = -math.radians(pitch) - q[1:].sum()
        if show and n < 12:
            print(f"  try {n:2}: tip off by {np.linalg.norm(tip_error):9.4f} mm, pitch off by {math.degrees(abs(pitch_error)):8.4f} deg")
        e = np.append(tip_error, 100*pitch_error)        # x100 so radians count about as much as mm
        if np.linalg.norm(e) < 1e-3:
            return np.degrees(q), n
        A = np.vstack([J, [0, 100, 100, 100]])
        dq = A.T @ np.linalg.solve(A @ A.T + damping*np.eye(4), e)        # damped least squares
        q = np.clip(q + np.clip(dq, -0.2, 0.2), LO, HI)                   # small steps, inside the limits
    return None, steps


if __name__ == "__main__":
    q_deg = [36.87, 58.23, -81.19, -67.04]
    J = jacobian(np.radians(q_deg))
    h, N = 1e-4, np.zeros((3, 4))
    for k in range(4):                                    # nudge each joint of YOUR fk and see how the tip moves
        up, dn = list(q_deg), list(q_deg)
        up[k] += math.degrees(h)
        dn[k] -= math.degrees(h)
        N[:, k] = (np.array(fk(*up)) - np.array(fk(*dn)))/(2*h)
    print("Jacobian, mm per degree (rows x y z; columns yaw shoulder elbow wrist):")
    print(np.round(J*math.pi/180, 3))
    print(f"biggest difference from nudging your fk: {abs(J - N).max():.1e} mm per radian\n")

    print("solving (120, 90, 20) pitch 90:")
    a, n = solve(120, 90, 20, 90, show=True)
    print("  Jacobian answer:", np.round(a, 2), "  your formula:", np.round(ik(120, 90, 20, 90), 2), "\n")

    random.seed(3)
    same = other = total = 0
    tries = []
    while total < 500:
        t = (random.uniform(-330, 330), random.uniform(-330, 330), random.uniform(0, 300), random.uniform(0, 90))
        f = ik(*t)
        if f is None or not in_limits(f):
            continue
        total += 1
        a, n = solve(*t)
        if a is None:
            continue
        if np.abs(a - np.array(f)).max() < 0.1:
            same += 1
            tries.append(n)
        else:
            other += 1
    print(f"{total} reachable targets: {same} got your formula's answer (middle value {int(np.median(tries))} tries), "
          f"{other} found a different answer, {total-same-other} got stuck")
