"""Calibration, all of it: the arm, the wrist camera and the A010, from one trophy that the arm moves to several spots by itself.

What it finds (and how big it usually is)
  joint zeros      shoulder, elbow, wrist, roll          0.3 degrees
  sensor wobble    once per turn, yaw to roll            0.1 degrees
  bending          shoulder, elbow, wrist: degrees per N m  0.4 (no sensor sees the printed parts bend)
  table            tilt against the arm's base           0.3 degrees
  wrist camera     where it sits and points, focal length, center, bending
  A010             shift, turn and scale of its map of the table
Every spot is looked at from about 24 poses. Nothing is measured by hand. The podium must not be on the table yet.

    python calib_test.py         before and after, on arms with different hidden errors
"""
import json
import math

import mujoco
from scipy.optimize import least_squares

from brain import CX, CY, P, S, VAI_H, VAI_W, Trouble, np
from vai import K
from eyes import LIFT_M
from world import VAI_FOVY, small_rotation

JOINTS = ("yaw", "shoulder", "elbow", "wrist_pitch", "wrist_roll")
TROPHY = [(30.0, 0.0, 5.0), (24.0, 5.0, 30.0)]
SPOTS = [(98.0, 101.0), (133.0, 45.0), (128.0, -8.0), (133.0, -50.0), (98.0, -101.0)]
F0 = VAI_H/2/math.tan(math.radians(VAI_FOVY/2))
TABLE = ([("cam_mm", 1.0)]*3 + [("cam_deg", 1.0)]*3 + [("zero", 0.5)]*4 + [("focal", 0.02), ("cx", 3.0), ("cy", 3.0), ("bend", 0.04)]
         + [("wob", 0.10)]*10 + [("pad", 0.2)] + [("flex", 0.4)]*3 + [("tilt", 0.3)]*2)
MASSES = json.load(open(P.os.path.join(P.HERE, "..", "sim", "link_masses.json")))["infill_50"]
_gravity = P.gravity_ff
PRIOR = np.array([t[1] for t in TABLE])
N = len(TABLE)
VERSION = 1


class Model:
    """Joint angles the servos report -> where a point of the world appears in the wrist camera's picture."""
    def __init__(self):
        self.m = S.load(payload=0.0)
        self.d = mujoco.MjData(self.m)
        self.cid, self.qa, self.sid = self.m.camera("wrist_cam").id, S.qadr(self.m), S.site_id(self.m)
        self.pads = [self.m.geom(n).id for n in ("pad_jaw", "pad_jaw2")]
        self.pos0, self.quat0 = self.m.cam_pos[self.cid].copy(), self.m.cam_quat[self.cid].copy()
        self.use(np.zeros(N))

    def use(self, p):
        self.p = np.concatenate([np.array(p, float), np.zeros(max(0, N - len(p)))])
        self.t0, self.t1 = math.tan(math.radians(self.p[28])), math.tan(math.radians(self.p[29]))
        self.m.cam_pos[self.cid] = self.pos0 + self.p[:3]/1000
        q = np.zeros(4)
        mujoco.mju_mulQuat(q, self.quat0, small_rotation(self.p[3:6]))
        self.m.cam_quat[self.cid] = q
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, small_rotation(self.p[3:6]))
        self.rot = R.reshape(3, 3)

    def true(self, q):
        """What the five joints really are (degrees), when the servos report q."""
        q = np.asarray(q[:5], float)
        a, w = np.radians(q), self.p[14:24]
        out = q + np.concatenate([[0.0], self.p[6:10]]) + w[:5]*np.sin(a) + w[5:]*(np.cos(a) - 1)
        if self.p[25] or self.p[26] or self.p[27]:
            t = _gravity(dict(shoulder=out[1], elbow=out[2], wrist_pitch=out[3]), 0.0, MASSES, 8.0)[1]
            out[1:4] -= self.p[25:28]*np.array(t)
        return out

    def plane(self, x, y):
        """How high the table is at (x, y)."""
        return x*self.t0 + y*self.t1

    def corners(self, shape, x, y, yaw, z0=0.0):
        c = corners(shape, x, y, yaw, z0)
        if self.t0 or self.t1:                                    # it stands on the tilted table: a bit higher, and leaning
            h = c[:, 2].copy()
            c[:, 2] += self.plane(c[:, 0], c[:, 1])
            c[:, 0] -= self.t0*h
            c[:, 1] -= self.t1*h
        return c

    def told(self, want):
        """What the servos must report, so that the joints are really at `want`."""
        want = np.array(want[:5], float)
        q = want.copy()
        for _ in range(4):
            q = q + (want - self.true(q))
        return q

    def pose(self, q):
        t = np.radians(self.true(q))
        for k in range(5):
            self.d.qpos[self.qa[k]] = t[k]
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        mujoco.mj_camlight(self.m, self.d)
        return self.d.cam_xpos[self.cid]*1000 + [0, 0, LIFT_M*1000], self.d.cam_xmat[self.cid].reshape(3, 3).copy()

    def tip(self, q):
        self.pose(q)
        return self.d.site_xpos[self.sid]*1000 + [0, 0, LIFT_M*1000]

    def pad_height(self, q):
        """How high the closed fingertips are above the table, when the servos report q (five joints and the jaw)."""
        self.d.qpos[self.qa[5]] = math.radians(max(0.0, q[5]))
        S.mirror_fingers(self.m, self.d)
        self.pose(q)
        z = []
        for g in self.pads:
            c = self.d.geom_xpos[g]*1000
            z.append(c[2] - 1000*(np.abs(self.d.geom_xmat[g].reshape(3, 3)[2])*self.m.geom_size[g]).sum() - self.plane(c[0], c[1]))
        return float(np.mean(z)) + LIFT_M*1000 - self.p[24]

    def pixels(self, pts, pose):
        c, R = pose
        q = (pts - c) @ R
        z = np.maximum(-q[:, 2], 1.0)
        a, b = q[:, 0]/z, -q[:, 1]/z
        k = F0*(1 + self.p[10])*(1 + self.p[13]*(a*a + b*b))
        return np.stack([CX + self.p[11] + k*a, CY + self.p[12] + k*b], 1)

    def flat(self, u, v):
        """A pixel of the real camera -> the pixel where an ideal, straight camera would see the same thing."""
        f = F0*(1 + self.p[10])
        x, y = (u - CX - self.p[11])/f, (v - CY - self.p[12])/f
        a, b = x, y
        for _ in range(5):
            k = 1 + self.p[13]*(a*a + b*b)
            a, b = x/k, y/k
        d = self.rot @ np.array([a, -b, -1.0])
        return CX + F0*d[0]/-d[2], CY - F0*d[1]/-d[2]


def corners(shape, x, y, yaw, z0=0.0):
    a = math.radians(yaw)
    co, si = math.cos(a), math.sin(a)
    return np.array([(x + co*i*w/2 - si*j*w/2, y + si*i*w/2 + co*j*w/2, z0 + z) for w, lo, hi in shape for i in (-1, 1) for j in (-1, 1) for z in (lo, hi)])


def box_of(uv):
    return np.array([uv[:, 0].min(), uv[:, 1].min(), uv[:, 0].max(), uv[:, 1].max()])


def box_size(b):
    return np.array([b[0] - b[2]/2, b[1] - b[3]/2, b[0] + b[2]/2, b[1] + b[3]/2])


def locate(model, views, guess, shape, z0=0.0):
    """Where is it? views = [(joints the servos reported, box)]."""
    ps = [model.pose(q) for q, _ in views]

    def residual(p):
        pts, out = model.corners(shape, *p, z0), []
        for pose, (_, seen) in zip(ps, views):
            d = box_of(model.pixels(pts, pose)) - seen
            cut = np.array([seen[0] < 4, seen[1] < 4, seen[2] > VAI_W - 4, seen[3] > VAI_H - 4])
            out.append(np.where(cut, 0.0, d))
        return np.concatenate(out)
    best = None
    for yaw in (-40, -25, -10, 5, 20, 35):
        r = least_squares(residual, [guess[0], guess[1], yaw], x_scale=[5, 5, 10], loss="soft_l1", f_scale=2.0)
        if best is None or r.cost < best.cost:
            best = r
    x, y, yaw = best.x
    return dict(x=float(x), y=float(y), yaw=float((yaw + 45) % 90 - 45), w=shape[-1][0], rms=float(np.sqrt(np.mean(residual(best.x)**2))))


def solve(data, shape, px=0.8, touches=(), mm=0.08):
    """data = [dict(at=(x, y, turn), views=[(joints, box)])]. Everything at once. A square thing looks almost the same turned a bit,
    so the search can lock onto a wrong turn: after each round every spot is looked at again from scratch, with what is known by then."""
    model, K = Model(), len(data)
    views = [list(d["views"]) for d in data]

    def residual(v):
        model.use(v[:N])
        out = []
        for k in range(K):
            pts = model.corners(shape, *v[N + 3*k:N + 3*k + 3])
            for q, seen in views[k]:
                out.append(np.clip((box_of(model.pixels(pts, model.pose(q))) - seen)/px, -60, 60))
        felt = np.array([model.pad_height(q)/mm for q in touches])
        return np.concatenate([np.concatenate(out), felt, v[:N]/PRIOR])

    def errors(v):
        model.use(v[:N])
        return [[float(np.abs(box_of(model.pixels(model.corners(shape, *v[N + 3*k:N + 3*k + 3]), model.pose(q))) - seen).max()) for q, seen in views[k]] for k in range(K)]
    v = np.zeros(N + 3*K)
    for k, d in enumerate(data):
        g = locate(model, views[k], d["at"], shape)
        v[N + 3*k:N + 3*k + 3] = g["x"], g["y"], g["yaw"]
    scale = np.concatenate([PRIOR] + [[3, 3, 8]]*K)
    best, best_cost = None, 1e18
    for again in range(4):
        r = least_squares(residual, v, x_scale=scale, loss="soft_l1", f_scale=3.0, max_nfev=40)
        e = errors(r.x)
        if r.cost < best_cost:
            best, best_cost = r.x.copy(), r.cost
        bad = [k for k in range(K) if np.median(e[k]) > 2.6]
        wild = sum(x > 7 for k in range(K) for x in e[k])
        if not bad and not wild:
            break
        v = best.copy()
        model.use(v[:N])
        for k in range(K):
            g = locate(model, views[k], v[N + 3*k:N + 3*k + 2], shape)
            v[N + 3*k:N + 3*k + 3] = g["x"], g["y"], g["yaw"]
        if 1 <= again < 3 and not bad and wild:                       # single pictures that fit nothing else (the thing or the arm moved)
            views = [[p for p, x in zip(views[k], e[k]) if x <= 7] for k in range(K)]
            best_cost = 1e18
    model.use(best[:N])
    e = [x for k in range(K) for q, seen in views[k] for x in (box_of(model.pixels(model.corners(shape, *best[N + 3*k:N + 3*k + 3]), model.pose(q))) - seen)]
    return model, float(np.sqrt(np.mean(np.square(e)))), [tuple(map(float, best[N + 3*k:N + 3*k + 3])) for k in range(K)]


def look_poses(arm, model, t, shape, want=24, margin=9):
    """Poses that see the whole thing. Every new one is the one that tells the most that the others did not."""
    h = shape[-1][2]
    r, az = math.hypot(t[0], t[1]), math.atan2(t[1], t[0])
    good, J, pts = [], [], model.corners(shape, t[0], t[1], 0.0)
    for pitch in range(90, 50, -5):
        for up in (36, 45, 55, 65, 80, 95):
            for back in range(-25, 61, 10):
                for swing in (-9, -3, 3, 9):
                    a = az + math.radians(swing)
                    p = arm.pose_for((r - back)*math.cos(a), (r - back)*math.sin(a), h + up, pitch)
                    if not p:
                        continue
                    for roll in (-75, -45, -15, 15, 45, 75):
                        b = box_of(model.pixels(pts, model.pose([p[j] for j in P.JOINT_ORDER[:4]] + [roll])))
                        if b.min() > margin and b[2] < VAI_W - margin and b[3] < VAI_H - margin and b[2] - b[0] > 30*K:
                            good.append(dict(p, wrist_roll=float(roll), gripper=25.0))
    if len(good) < 12 and margin > 9:
        return look_poses(arm, model, t, shape, want, 9)
    if len(good) < 12:
        raise Trouble("it cannot be seen from enough different poses there")
    if len(good) > 260:
        good = [good[k] for k in np.random.default_rng(1).choice(len(good), 260, replace=False)]
    base = model.p.copy()
    for g in good:                                                # how each number moves the box (and the thing itself: x, y, turn)
        q = [g[j] for j in JOINTS]
        f = lambda: box_of(model.pixels(pts, model.pose(q)))
        b0, cols = f(), []
        for k in range(N):
            model.use(base + np.eye(N)[k]*PRIOR[k]*0.2)
            cols.append((f() - b0)/0.2)
        model.use(base)
        ps = model.pose(q)
        for d in ((2, 0, 0), (0, 2, 0), (0, 0, 4)):
            cols.append((box_of(model.pixels(model.corners(shape, t[0] + d[0], t[1] + d[1], d[2]), ps)) - b0)*2)
        J.append(np.array(cols).T)
    A, pick = np.eye(N + 3), []
    for _ in range(min(want, len(good))):
        inv = np.linalg.inv(A)
        gain = [np.linalg.slogdet(np.eye(4) + j @ inv @ j.T)[1] if k not in pick else -1 for k, j in enumerate(J)]
        k = int(np.argmax(gain))
        pick.append(k)
        A = A + J[k].T @ J[k]
    return sorted([good[k] for k in pick], key=lambda g: (round(g["shoulder"]/8), round(g["wrist_pitch"]/15), g["wrist_roll"]))


def collect(arm, poses, cls, frames=10, wait=0.15, whole=True):
    views = []
    arm.over(dict(poses[0], gripper=25.0))
    for p in poses:
        arm.move_joints(dict(p, gripper=25.0))
        arm.w.run(wait)
        if hasattr(arm, "calm"):
            arm.calm()
        before = np.array(arm.servo_angles())
        got = [b for f in arm.raw_look(frames) for b in f if b[5] == cls]
        after = np.array(arm.servo_angles())
        if len(got) < frames//2 or np.abs(before - after).max() > 0.3:
            continue
        e = np.array([box_size(b) for b in np.array(got, float)])
        cut = len(e)//5
        box = np.array([np.mean(np.sort(c)[cut:len(c) - cut]) for c in e.T])               # mean without the outermost fifth
        if not whole or (box.min() > 4 and box[2] < VAI_W - 4 and box[3] < VAI_H - 4):
            views.append(((before + after)/2, box))
    arm.up()
    return views


def attach(arm, p=None):
    """Put a calibration to work in an arm (None: as built)."""
    sv = arm.sv
    if not hasattr(arm, "cal"):
        arm.cal, arm.map2 = Model(), Map2()
        plain_move, plain_read, plain_look = sv.move, sv.read_joints, getattr(arm.wrist, "look", None)

        def move(q, *a, **k):
            full = [q.get(j, arm.goal[j] if arm.goal else P.HOME[j]) for j in JOINTS]
            t = arm.cal.told(full)
            return plain_move({j: (float(t[JOINTS.index(j)]) if j in JOINTS else v) for j, v in q.items()}, *a, **k)

        def read():
            q = plain_read()
            t = arm.cal.true([q[j] for j in JOINTS])
            return dict(q, **{j: float(v) for j, v in zip(JOINTS, t)})

        def look(n=3, image=False):
            """What an ideal camera would have seen: the learned skills were trained with that."""
            frames, jpg = plain_look(n, image)
            out = []
            for f in frames:
                g = []
                for b in f:
                    x1, y1, x2, y2 = box_size(b)
                    l = 0.0 if x1 < 2 else arm.cal.flat(x1, b[1])[0]
                    r = VAI_W if x2 > VAI_W - 2 else arm.cal.flat(x2, b[1])[0]
                    u = 0.0 if y1 < 2 else arm.cal.flat(b[0], y1)[1]
                    d = VAI_H if y2 > VAI_H - 2 else arm.cal.flat(b[0], y2)[1]
                    l, r = (float(np.clip(v, 0, VAI_W)) for v in (l, r))
                    u, d = (float(np.clip(v, 0, VAI_H)) for v in (u, d))
                    g.append(((l + r)/2, (u + d)/2, r - l, d - u, *b[4:]))
                out.append(g)
            return out, jpg
        sv.move, sv.read_joints = move, read
        plain_pose_for = arm.pose_for
        arm.pose_for = lambda x, y, z, *a, **k: plain_pose_for(x, y, z + arm.cal.plane(x, y), *a, **k)       # heights are above the table, wherever that is
        arm.servo_angles = lambda: [plain_read()[j] for j in JOINTS]
        arm.raw_look = lambda n: plain_look(n)[0]
        if plain_look is None:                                    # no camera connected: only the joints are corrected
            arm.cal.use(np.zeros(N) if p is None else p)
            return arm
        arm.wrist.look = look
        plain_pose = arm.wrist.pose

        def pose(joints):                                         # (the joints are already corrected by read)
            c, R = plain_pose(joints)
            B = arm.wrist.d.xmat[arm.wrist.m.cam_bodyid[arm.wrist.cid]].reshape(3, 3)
            return c + B @ arm.cal.p[:3], R
        arm.wrist.pose = pose
        if arm.depth:
            plain_blocks = arm.depth.blocks

            def blocks(*a, **k):
                found, h = plain_blocks(*a, **k)
                for b in found:
                    b["x"], b["y"] = arm.map2(b["x"], b["y"])
                return found, h
            arm.depth.blocks = blocks

        def exact(t, cls, shape, z0=0.0, n=6, frames=8):
            """The best look: a few poses that tell the most, and the whole camera model."""
            ps = look_poses(arm, arm.cal, (t["x"], t["y"]), shape, n)
            v = collect(arm, ps, cls, frames)
            if len(v) < 3:
                raise Trouble("the wrist camera does not see it")
            return locate(arm.cal, v, (t["x"], t["y"]), shape, z0)
        arm.exact = exact
    arm.cal.use(np.zeros(N) if p is None else p)
    return arm


def fit_flat(views, guess, shape, z0, arm=None):
    """Boxes are already straightened: an ideal camera at the corrected place."""
    ideal = Model()
    if arm is not None:
        ideal.use(np.concatenate([np.zeros(28), arm.cal.p[28:30]]))

    def residual(p):
        pts, out = ideal.corners(shape, *p, z0), []
        for v in views:
            seen = v["box"]
            d = box_of(ideal.pixels(pts, v["pose"])) - seen
            cut = np.array([seen[0] < 4, seen[1] < 4, seen[2] > VAI_W - 4, seen[3] > VAI_H - 4])
            out.append(np.where(cut, 0.0, d))
        return np.concatenate(out)
    best = None
    for yaw in (-40, -25, -10, 5, 20, 35):
        r = least_squares(residual, [guess["x"], guess["y"], yaw], x_scale=[5, 5, 10], loss="soft_l1", f_scale=2.0)
        if best is None or r.cost < best.cost:
            best = r
    x, y, yaw = best.x
    return dict(x=float(x), y=float(y), yaw=float((yaw + 45) % 90 - 45), w=shape[-1][0], rms=float(np.sqrt(np.mean(residual(best.x)**2))))


class Map2:
    """The A010's map of the table -> the arm's: shift, turn, stretch (as much as the spots can show)."""
    def __init__(self, a=None):
        self.a = np.eye(3)[:2] if a is None else np.array(a)

    def fit(self, seen, real):
        s, r, c = np.array(seen, float), np.array(real, float), np.array([120.0, 0.0])
        A, b = [], []
        for (x, y), (dx, dy) in zip(s - c, r - s):
            A += [[1, 0, x, y, 0, 0], [0, 1, 0, 0, x, y]]
            b += [dx, dy]
        pri = np.diag(0.8/np.array([3.0, 3.0, 0.015, 0.015, 0.015, 0.015]))
        v = np.linalg.lstsq(np.vstack([A, pri]), np.concatenate([b, np.zeros(6)]), rcond=None)[0]
        L = np.eye(2) + np.array([[v[2], v[3]], [v[4], v[5]]])
        self.a = np.hstack([L, (c + v[:2] - L @ c)[:, None]])
        return self

    def __call__(self, x, y):
        return tuple(float(k) for k in self.a @ [x, y, 1.0])


TOUCH = [(r, a) for a in (-50, 0, 50) for r in (112, 135, 158)]


def touch(arm, r, az, log=print):
    """Lower the closed fingers until the table stops them. The joint sensors then say where the table is: how sticky the gears are
    does not matter. Returns what the servos report, or None."""
    a, jaw = math.radians(az), 0.0
    at = lambda z: arm.pose_for(r*math.cos(a), r*math.sin(a), z, 90)
    if not at(30) or not at(10):
        return None
    arm.over(dict(at(34), gripper=jaw))
    z, seen = 24.0, []
    arm.go(dict(at(z), gripper=jaw), 0.8)
    while z > 6.0:
        z -= 0.5
        p = dict(at(z), gripper=jaw)
        ff = P.gravity_ff(p, 0.0)[0]
        arm.goal = p
        arm.sv.move({j: v + ff.get(j, 0.0) for j, v in p.items()})
        if hasattr(arm, "watch"):
            arm.watch()
        arm.w.run(0.12)
        q = np.array(arm.servo_angles())
        seen.append(arm.cal.pad_height([*q, jaw]))
        if len(seen) > 7 and seen[-6] - seen[-1] < 0.7 and seen[-1] < 6:    # told 2.5 mm down, came down less than 0.7
            break
    else:
        arm.up()
        return None
    reads = []
    for _ in range(5):
        arm.w.run(0.03)
        reads.append(arm.servo_angles())
    arm.go(dict(at(34), gripper=jaw), 0.8)
    return [*np.mean(reads, axis=0), jaw]


def feel_table(arm, log=print, avoid=()):
    arm.up()
    arm.jaw(0.0)
    out = []
    for r, a in TOUCH:
        x, y = r*math.cos(math.radians(a)), r*math.sin(math.radians(a))
        if any(math.hypot(x - p[0], y - p[1]) < 75 for p in avoid):
            continue                                              # (the hand would knock it over)
        q = touch(arm, r, a, log)
        if q:
            out.append(q)
    arm.up()
    arm.jaw(25.0)
    return out


def carry(arm, at, to, shape):
    """The arm takes the thing to the next spot, with what it knows so far."""
    skill, arm.skill, arm.seen_blocks = arm.skill, None, []
    try:
        arm.grab(dict(x=at[0], y=at[1], yaw=at[2], w=shape[-1][0], h=shape[-1][2], cls=0), pitches=(90,))
        arm.put(*to, 90, None, h=shape[-1][2])
    finally:
        arm.skill = skill
        arm.up()


def full(arm, t, cls, shape=TROPHY, spots=SPOTS, n=11, frames=10, log=print, feel=True):
    """t = rough (x, y) of the thing (the A010 is used if it has learned the table). Returns (model, pixels off).
    If anything goes wrong, nothing of it is kept."""
    attach(arm)
    before = arm.cal.p.copy(), arm.map2
    arm.cal.use(np.zeros(N))                                      # start from the arm as built: a second calibration must not build on the first
    arm.map2 = Map2()
    try:
        return _full(arm, t, cls, shape, spots, n, frames, log, feel)
    except BaseException:
        arm.cal.use(before[0])
        arm.map2 = before[1]
        raise


def _full(arm, t, cls, shape, spots, n, frames, log, feel):
    touches = []
    data, seen, at = [], [], (t[0], t[1], 0.0)
    for k in range(len(spots)):
        if arm.depth and arm.depth.ref is not None:
            arm.park()
            bl = arm.depth.blocks(48)[0]
            b = min(bl, key=lambda b: math.hypot(b["x"] - at[0], b["y"] - at[1]), default=None)
            if b and math.hypot(b["x"] - at[0], b["y"] - at[1]) < 60:
                seen.append((k, b["x"], b["y"], b["h"]))
                if k == 0:
                    at = (b["x"], b["y"], 0.0)
        v = []
        for again in range(4):                                    # find it first, then look at it properly
            f = collect(arm, look_poses(arm, arm.cal, at, shape, 5, 34 + 6*again), cls, 6, whole=False)
            if len(f) >= 2:
                f = locate(arm.cal, f, at, shape)
                at = (f["x"], f["y"], f["yaw"])
            v += collect(arm, look_poses(arm, arm.cal, at, shape, n, (20 if k == 0 else 13) + 6*again), cls, frames)
            if len(v) >= 8:
                break
            if len(v) >= 4:                                       # few whole pictures: the arm is far from what was built. Learn from these first
                m, _, w = solve(data + [dict(at=at, views=v)], shape)
                arm.cal.use(m.p)
                at = w[-1]
        if len(v) < 6:
            raise Trouble(f"only {len(v)} good pictures")
        data.append(dict(at=at, views=v))
        model, rms, where = solve(data, shape)
        arm.cal.use(model.p)
        at = where[-1]
        log(f"   spot {k + 1}: {len(v)} pictures, all of them agree within {rms:.2f} pixels")
        if feel and k == 0:                                       # touch the table where the thing is not: the other side comes at the end
            touches += feel_table(arm, log, [at[:2]])
        if k + 1 < len(spots):
            carry(arm, at, spots[k + 1], shape)
            at = (*spots[k + 1], 0.0)
    arm.cal_touches = []
    if feel:                                                      # the camera is weak at height: touch the table as well
        arm.up()
        touches += feel_table(arm, log, [p[:2] for p in where[-1:]])
        arm.cal_touches = touches
        before = [arm.cal.pad_height(q) for q in touches]
        left_out = []                                             # an honest test: solve without some touches, then predict them
        for part in range(3):
            test = touches[part::3]
            m, _, _ = solve(data, shape, touches=[q for i, q in enumerate(touches) if i % 3 != part])
            left_out += [m.pad_height(q) for q in test]
        arm.cal_heldout = float(np.sqrt(np.mean(np.square(left_out)))) if left_out else 9.0
        model, rms, where = solve(data, shape, touches=arm.cal_touches)
        arm.cal.use(model.p)
        after = [model.pad_height(q) for q in arm.cal_touches]
        if before:
            log(f"   {len(before)} touches: the table seemed to be at {np.mean(before):+.2f} mm (spread {np.std(before):.2f}), now {np.mean(after):+.2f} ({np.std(after):.2f}); touches it was not told about were predicted to {arm.cal_heldout:.2f} mm")
        if arm.cal_heldout > 1.0:
            raise Trouble(f"it predicts touches it was not told about only to {arm.cal_heldout:.1f} mm: nothing was changed")
    if rms > 2.0:
        raise Trouble(f"the pictures do not agree (off by {rms:.1f} pixels): nothing was changed")
    arm.cal_data, arm.cal_where, arm.cal_seen = data, where, seen
    if len(seen) >= 3:
        arm.map2 = Map2().fit([s[1:3] for s in seen], [where[s[0]][:2] for s in seen])
    return model, rms


def save(arm, path):
    json.dump(dict(version=VERSION, p=[float(v) for v in arm.cal.p], map2=arm.map2.a.tolist()), open(path, "w"))


def load(arm, path):
    s = json.load(open(path))
    if s.get("version", VERSION) != VERSION or len(s["p"]) != N:
        raise Trouble(f"{path} is from another version of this program: calibrate again")
    attach(arm, s["p"])
    arm.map2 = Map2(s["map2"])
