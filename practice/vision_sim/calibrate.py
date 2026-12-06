"""The arm finds its own small errors with the wrist camera: no ruler, no weights.

It looks at ONE thing that does not move, from about 30 different poses. Every picture says where the thing is, through a chain of
guesses: the joint zeros (set by eye), and how the camera was screwed on. Only one set of small corrections makes all the pictures agree.
Works on a trophy or a block. What it finds is used by arm.sv (joint zeros) and arm.wrist (camera).

    python calibrate.py          before and after, on 12 arms with different hidden errors
"""
import math

from scipy.optimize import least_squares

from brain import CLASSES, CX, CY, P, S, VAI_H, VAI_W, Trouble, math, np, set_pose
from eyes import LIFT_M
from world import small_rotation
from vai import K
import mujoco

ZERO = ("shoulder", "elbow", "wrist_pitch", "wrist_roll")
PRIOR = np.array([1.0]*3 + [1.0]*3 + [0.35]*4)            # how big the errors usually are: mm, degrees, degrees
PIX = 0.8


def apply_zeros(arm, zero):
    """zero = {joint: degrees}: what the joint really is = what the servo says + zero."""
    sv = arm.sv
    if not hasattr(sv, "_cal"):
        sv._cal = {}
        plain_move, plain_read = sv.move, sv.read_joints
        sv.move = lambda q, *a, **k: plain_move({j: v - sv._cal.get(j, 0.0) for j, v in q.items()}, *a, **k)
        sv.read_joints = lambda: {j: v + sv._cal.get(j, 0.0) for j, v in plain_read().items()}
    sv._cal.clear()
    sv._cal.update(zero)


class Camera:
    """Where the wrist camera is, for given joints and corrections."""
    def __init__(self, wrist):
        self.w, m = wrist, wrist.m
        self.cid = wrist.cid
        self.pos0, self.quat0 = m.cam_pos[self.cid].copy(), m.cam_quat[self.cid].copy()

    def set(self, mm, deg):
        m = self.w.m
        m.cam_pos[self.cid] = self.pos0 + np.array(mm)/1000
        q = np.zeros(4)
        mujoco.mju_mulQuat(q, self.quat0, small_rotation(deg))
        m.cam_quat[self.cid] = q

    def see(self, q, shape, x, y, yaw):
        set_pose(self.w.m, self.w.d, np.radians(q))
        c, R = self.w.d.cam_xpos[self.cid]*1000 + [0, 0, LIFT_M*1000], self.w.d.cam_xmat[self.cid].reshape(3, 3)
        a = math.radians(yaw)
        co, si = math.cos(a), math.sin(a)
        pts = [(x + co*i*w/2 - si*j*w/2, y + si*i*w/2 + co*j*w/2, z) for w, z0, z1 in shape for i in (-1, 1) for j in (-1, 1) for z in (z0, z1)]
        p = (np.array(pts) - c) @ R
        z = np.maximum(-p[:, 2], 1.0)
        u, v = CX + self.w.F*p[:, 0]/z, CY - self.w.F*p[:, 1]/z
        return np.array([u.min(), v.min(), u.max(), v.max()])


def poses(arm, t, h, want=32):
    """Different ways to look at it: near and far, steep and flat, from both sides, wrist turned."""
    r, az = math.hypot(t[0], t[1]), math.atan2(t[1], t[0])
    cam, good = Camera(arm.wrist), []
    for pitch in range(90, 54, -5):
        for up in (40, 50, 60, 70, 85):
            for back in range(-20, 51, 10):
                for swing in (-7, 0, 7):
                    x, y = (r - back)*math.cos(az + math.radians(swing)), (r - back)*math.sin(az + math.radians(swing))
                    p = arm.pose_for(x, y, h + up, pitch)
                    if not p:
                        continue
                    for roll in (-60, -25, 0, 25, 60):
                        q = [p[j] for j in P.JOINT_ORDER[:4]] + [roll, 25.0]
                        b = cam.see(q, [(30.0, 0.0, h)], t[0], t[1], 0.0)
                        if b[0] > 10 and b[1] > 10 and b[2] < VAI_W - 10 and b[3] < VAI_H - 10 and b[2] - b[0] > 34*K:
                            good.append(dict(p, wrist_roll=roll, gripper=25.0))
    if len(good) < 12:
        raise Trouble("it cannot be seen from enough different poses there")
    f = np.array([[g["shoulder"]/40, g["elbow"]/40, g["wrist_pitch"]/40, g["wrist_roll"]/40, g["yaw"]/15] for g in good])
    pick = [int(np.argmin(((f - f.mean(0))**2).sum(1)))]
    far = np.linalg.norm(f - f[pick[0]], axis=1)
    while len(pick) < min(want, len(good)):                        # always take the pose that differs most from those already taken
        k = int(np.argmax(far))
        pick.append(k)
        far = np.minimum(far, np.linalg.norm(f - f[k], axis=1))
    out = [good[k] for k in pick]
    return sorted(out, key=lambda g: (g["shoulder"], g["wrist_pitch"], g["wrist_roll"]))


def calibrate(arm, t, cls, shape, log=print):
    """t = rough (x, y, turn), shape = [(width, from height, to height)]. Returns the corrections, and turns them on."""
    cam, views = Camera(arm.wrist), []
    apply_zeros(arm, {})
    top = max(s[2] for s in shape)
    ps = poses(arm, t, top)
    arm.over(dict(ps[0], gripper=25.0))
    for p in ps:
        arm.move_joints(p)
        arm.w.run(0.1)
        frames, _ = arm.wrist.look(6)
        got = [b for f in frames for b in f if b[5] == cls]
        if len(got) < 3:
            continue
        b = np.median(np.array(got, float), axis=0)
        box = np.array([b[0] - b[2]/2, b[1] - b[3]/2, b[0] + b[2]/2, b[1] + b[3]/2])
        if box.min() > 4 and box[2] < VAI_W - 4 and box[3] < VAI_H - 4:
            views.append((arm.angles(), box))
    arm.up()
    if len(views) < 12:
        raise Trouble(f"only {len(views)} good pictures")

    def parts(p):
        zero = np.concatenate([[0.0], p[6:10], [0.0]])
        return p[:3], p[3:6], zero

    def residual(p):
        mm, deg, zero = parts(p)
        cam.set(mm, deg)
        out = [(cam.see(np.array(q) + zero, shape, p[10], p[11], p[12]) - box)/PIX for q, box in views]
        return np.concatenate([np.concatenate(out), p[:10]/PRIOR])
    best = None
    for yaw in (t[2], t[2] + 22, t[2] - 22, t[2] + 44):
        r = least_squares(residual, np.concatenate([np.zeros(10), [t[0], t[1], yaw]]), x_scale=np.concatenate([PRIOR, [3, 3, 8]]), loss="soft_l1")
        if best is None or r.cost < best.cost:
            best = r
    p = best.x
    rms = float(np.sqrt(np.mean((residual(p)[:-10]*PIX)**2)))
    before = float(np.sqrt(np.mean((residual(np.concatenate([np.zeros(10), p[10:]]))[:-10]*PIX)**2)))
    if rms > 2.5:
        cam.set([0]*3, [0]*3)
        raise Trouble(f"the pictures do not agree (off by {rms:.1f} pixels): nothing was changed")
    mm, deg, zero = parts(p)
    cam.set(mm, deg)
    apply_zeros(arm, dict(zip(ZERO, [float(v) for v in p[6:10]])))
    log(f"   calibrated from {len(views)} pictures: off by {before:.1f} pixels before, {rms:.1f} after; joint zeros "
        + ", ".join(f"{j} {v:+.2f}" for j, v in zip(ZERO, p[6:10])) + f"; camera {np.round(mm, 1)} mm {np.round(deg, 1)} deg")
    return dict(mm=list(map(float, mm)), deg=list(map(float, deg)), zero=dict(zip(ZERO, map(float, p[6:10]))), rms=rms, n=len(views), at=tuple(map(float, p[10:])))


def fit_shape(wrist, views, guess, shape, z0=0.0):
    """Like wrist.fit, for a thing whose shape is known (a trophy is a wide foot with a thinner body): x, y and turn."""
    pts = {}

    def box(v, x, y, yaw):
        c, R = v["pose"]
        a = math.radians(yaw)
        co, si = math.cos(a), math.sin(a)
        if "k" not in pts:
            pts["k"] = np.array([(i*w/2, j*w/2, z) for w, lo, hi in shape for i in (-1, 1) for j in (-1, 1) for z in (z0 + lo, z0 + hi)])
        k = pts["k"]
        q = (np.stack([x + co*k[:, 0] - si*k[:, 1], y + si*k[:, 0] + co*k[:, 1], k[:, 2]], 1) - c) @ R
        d = np.maximum(-q[:, 2], 1.0)
        u, w_ = CX + wrist.F*q[:, 0]/d, CY - wrist.F*q[:, 1]/d
        return np.array([u.min(), w_.min(), u.max(), w_.max()])

    def residual(p):
        out = []
        for v in views:
            seen = v["box"]
            d = box(v, *p) - seen
            cut = np.array([seen[0] < 3, seen[1] < 3, seen[2] > VAI_W - 3, seen[3] > VAI_H - 3])
            out.append(np.where(cut, 0.0, d))
        return np.concatenate(out)
    best = None
    for yaw in (-40, -25, -10, 5, 20, 35):
        r = least_squares(residual, [guess["x"], guess["y"], yaw], x_scale=[5, 5, 10], loss="soft_l1", f_scale=2.0)
        if best is None or r.cost < best.cost:
            best = r
    x, y, yaw = best.x
    return dict(x=float(x), y=float(y), yaw=float((yaw + 45) % 90 - 45), w=shape[-1][0], rms=float(np.sqrt(np.mean(residual(best.x)**2))))


TROPHY = [(30.0, 0.0, 5.0), (24.0, 5.0, 30.0)]
if __name__ == "__main__":
    import multiprocessing as mp
    import sys
    from cal_test import report
    report(int(sys.argv[1]) if len(sys.argv) > 1 else 12)
