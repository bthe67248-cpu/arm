"""arm_kinematics.py - forward and inverse kinematics for the example 5-DOF arm.

Joints: q1 base yaw, q2 shoulder pitch, q3 elbow pitch, q4 wrist pitch, q5 wrist roll.
Angles in radians. Pitch angles are measured counter-clockwise in the arm's
vertical plane, so positive q2 lifts the upper arm. Lengths in metres.
"""
import numpy as np

D1 = 0.10   # table to shoulder axis
L1 = 0.15   # shoulder to elbow
L2 = 0.15   # elbow to wrist pitch axis
L3 = 0.10   # wrist pitch axis to gripper tip


def fk(q):
    """Gripper tip position (x, y, z) and pitch phi (radians from horizontal)."""
    q1, q2, q3, q4 = q[:4]
    phi = q2 + q3 + q4
    r = L1 * np.cos(q2) + L2 * np.cos(q2 + q3) + L3 * np.cos(phi)
    z = D1 + L1 * np.sin(q2) + L2 * np.sin(q2 + q3) + L3 * np.sin(phi)
    return np.array([r * np.cos(q1), r * np.sin(q1), z]), phi


def ik(x, y, z, phi, elbow_up=True):
    """Analytic IK. phi = gripper pitch you want (0 = level, -pi/2 = pointing down).
    Returns (q1, q2, q3, q4) or None if the point is out of reach."""
    q1 = np.arctan2(y, x)
    r = np.hypot(x, y)
    # 1) Step back from the tip to the wrist pitch axis.
    rw = r - L3 * np.cos(phi)
    zw = z - D1 - L3 * np.sin(phi)
    # 2) Two-link arm (L1, L2) to reach (rw, zw): law of cosines.
    c3 = (rw**2 + zw**2 - L1**2 - L2**2) / (2 * L1 * L2)
    if abs(c3) > 1.0:
        return None                                 # too far or too close
    s3 = -np.sqrt(1 - c3**2) if elbow_up else np.sqrt(1 - c3**2)
    q3 = np.arctan2(s3, c3)
    q2 = np.arctan2(zw, rw) - np.arctan2(L2 * s3, L1 + L2 * c3)
    # 3) Wrist pitch makes up the rest of the gripper angle.
    q4 = phi - q2 - q3
    return np.array([q1, q2, q3, q4])


def dh(theta, d, a, alpha):
    """Standard Denavit-Hartenberg transform from frame i-1 to frame i."""
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca,  st * sa, a * ct],
                     [st,  ct * ca, -ct * sa, a * st],
                     [0,       sa,       ca,      d],
                     [0,        0,        0,      1]])


def fk_dh(q):
    """Same arm, built from a DH table. Returns the 4x4 tip pose."""
    q1, q2, q3, q4, q5 = q
    table = [  # theta, d,  a,  alpha
        (q1, D1, 0.0, np.pi / 2),
        (q2, 0.0, L1, 0.0),
        (q3, 0.0, L2, 0.0),
        (q4, 0.0, L3, 0.0),
    ]
    T = np.eye(4)
    for row in table:
        T = T @ dh(*row)
    roll = np.array([[1, 0, 0, 0],                  # wrist roll spins about the
                     [0, np.cos(q5), -np.sin(q5), 0],   # gripper's own x axis
                     [0, np.sin(q5), np.cos(q5), 0],
                     [0, 0, 0, 1]])
    return T @ roll


def jacobian(q, eps=1e-6):
    """Numerical Jacobian of tip position w.r.t. q1..q4 (3 x 4)."""
    p0, _ = fk(q)
    J = np.zeros((3, 4))
    for i in range(4):
        dq = np.array(q, dtype=float)
        dq[i] += eps
        J[:, i] = (fk(dq)[0] - p0) / eps
    return J


def ik_numeric(target, q0, lam=0.01, iters=200, tol=1e-5):
    """Damped least squares (Levenberg-Marquardt) IK for position only."""
    q = np.array(q0, dtype=float)
    for _ in range(iters):
        p, _ = fk(q)
        e = target - p
        if np.linalg.norm(e) < tol:
            break
        J = jacobian(q)
        dq = J.T @ np.linalg.solve(J @ J.T + lam**2 * np.eye(3), e)
        q += dq
    return q, np.linalg.norm(target - fk(q)[0])


if __name__ == "__main__":
    q = ik(0.20, 0.05, 0.05, phi=-np.pi / 2)        # gripper pointing straight down
    print("joint angles (deg):", np.degrees(q).round(1))
    print("check with FK:", fk(q)[0].round(4))
    qn, err = ik_numeric(np.array([0.20, 0.05, 0.05]), q0=[0, 0.5, -1.0, -0.5])
    print("numeric IK error (m):", err)
