"""Carrying a block to the stack: three ways, one evaluator.

    A  the original stack job (tasks.Builder). Loaded: Arm.travel, which falls back to Arm.fold_over (fold upright, turn,
       come down) when its joint-space checks fail. Empty: after each release Builder.stack -> height_at -> Arm.find ->
       Arm.park sends the arm to PARK (upright) so the A010 can look at the stack, then it travels to the next grab.
    B  DirectBuilder: direct scripted transfer + direct scripted return (planned Cartesian paths, streamed at 50 Hz).
    C  LearnedBuilder: the loaded transfer by a learned policy (xfer_learn.py) + the same scripted return as B.

Scenes: "open" = tasks.random_table (only the growing stack and the other blocks can be in the way);
"pillar" = the same kind of table plus a grey pillar standing near the line from one block to the stack.
Everything the controllers use comes from servo readings and the cameras (the A010's obstacle map, the wrist camera).
"""
import math
import os

import numpy as np

import tasks
from tasks import Builder, COLORS3, STACK, judge, random_table, CLASSES, Trouble, CameraDead
from run_one import make, bring, P
from brain import ik, in_limits, fk                # arm_math, as brain.py imports it

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "cad_v4", "out", "transfer")

# ------------------------------------------------------------------ scenes
# Seed ranges are fixed before any tuning: training and validation never use the evaluation seeds.
TRAIN_SEEDS, VAL_SEEDS, EVAL_SEEDS = range(100, 400), range(400, 450), range(500, 530)


def quick_table(rng):
    """The same kind of table as tasks.random_table (r 115-152 mm, 38-74 deg either side, 72 mm apart, |y| > 78, x > 58,
    24-31 mm blocks, colours shuffled), drawn without its slow retry loop."""
    while True:
        out = []
        for color in rng.permutation(list(COLORS3)):
            for _ in range(200):
                r, a = rng.uniform(115, 152), rng.choice([-1, 1])*rng.uniform(38, 74)
                b = dict(x=float(r*math.cos(math.radians(a))), y=float(r*math.sin(math.radians(a))), yaw=float(rng.uniform(-45, 45)),
                         w=float(rng.uniform(24, 31)), h=float(rng.uniform(24, 31)), color=str(color))
                if all(math.hypot(b["x"] - k["x"], b["y"] - k["y"]) > 72 for k in out) and abs(b["y"]) > 78 and b["x"] > 58:
                    out.append(b)
                    break
        if len(out) == 3:
            return out


def pillar_table(rng, height=None):
    """A table plus a grey pillar 22 mm square near the straight line from one of the two farther blocks to the stack: the
    carry has to rise over it, unless it is low enough to pass. Kept 74 mm from every block (the learned grab needs no
    neighbours; a tall pillar right beside a block also hides it from the survey) and 46 mm from the stack spot."""
    for _ in range(4000):
        blocks = quick_table(rng)
        far = sorted(blocks, key=lambda k: -math.hypot(k["x"] - STACK[0], k["y"] - STACK[1]))[:2]
        spots = []
        for b in far:
            dx, dy = STACK[0] - b["x"], STACK[1] - b["y"]
            n = math.hypot(dx, dy)
            for f in np.linspace(0.40, 0.75, 15):
                for side in (-10, -5, 0, 5, 10):
                    x, y = b["x"] + f*dx - side*dy/n, b["y"] + f*dy + side*dx/n
                    if math.hypot(x - STACK[0], y - STACK[1]) > 46 and all(math.hypot(x - k["x"], y - k["y"]) > 74 for k in blocks)                             and math.hypot(x, y) > 75:
                        spots.append((x, y))
        if spots:
            x, y = spots[int(rng.integers(len(spots)))]
            h = float(rng.uniform(18, 65)) if height is None else float(height)
            return blocks + [dict(x=float(x), y=float(y), yaw=float(rng.uniform(-45, 45)), w=22.0, h=h, color="grey")]
    raise RuntimeError("no pillar table")


def scene(kind, seed, height=None):
    """(blocks, colors, radial) for a scene. kind: open, pillar, ref."""
    rng = np.random.default_rng(seed + 20000)
    if kind == "open":                                     # exactly tasks.run_task's table for this seed
        blocks = random_table(rng)
        colors = [str(c) for c in rng.permutation(list(COLORS3))]
        return blocks, colors, bool(rng.integers(2))
    elif kind == "pillar":
        blocks = pillar_table(np.random.default_rng(seed + 70000), height)
    elif kind == "ref":                                    # the red cube of the shake study (rl_test seed 0: -35 deg) goes first
        red = dict(x=117.2, y=34.0, yaw=-34.6, w=26.3, h=25.4, color="red")
        blocks = [red] + [b for b in random_table(rng) if b["color"] != "red"
                          and math.hypot(b["x"] - red["x"], b["y"] - red["y"]) > 72]
        blocks = blocks[:3]
        colors = ["red", "green", "blue"]
        return blocks, colors, False
    else:
        raise ValueError(kind)
    colors = [str(c) for c in np.random.default_rng(seed + 20000).permutation(list(COLORS3))]
    return blocks, colors, bool(rng.integers(2))


# ------------------------------------------------------------------ B: direct scripted moves
def down(q):
    return abs(q["shoulder"] + q["elbow"] + q["wrist_pitch"] + 90) < 3


class DirectBuilder(Builder):
    """B. Same grab, descent, release and checks as Builder; the moves between them are planned and streamed."""
    VMAX = 300.0                       # mm/s along the path at most (the joints' 110 deg/s usually decides)
    MARGIN = 10.0                      # mm above anything near the path (Arm.CLEAR); 3 mm right over the start and the goal
    FOOT_LOADED, FOOT_EMPTY = 30.0, 40.0   # mm: how far from the tool point the held block / the open fingers reach sideways
    wrist_check = True                 # after a release: the wrist camera looks at the placed block instead of parking for the A010

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.stats = dict(planned=0, planner_fallback=0, check_fallback=0, transfers=[])

    # ---- planning
    def need(self, xy, start, goal, loaded):
        """How high the tool point must be at each xy (N, 2) to clear what the A010 saw (and what was put down since)."""
        ob = self.obstacles(start if loaded else None)
        if len(ob):                                        # not the arm's own base, nor the parked arm and the mast (DepthEye.blocks
            ob = ob[(ob[:, 2] < 120) & ~((-130 < ob[:, 0]) & (ob[:, 0] < 45) & (np.abs(ob[:, 1]) < 105))]   # skips those too)
        below = 21.0 if loaded else 0.0
        foot = self.FOOT_LOADED if loaded else self.FOOT_EMPTY
        z = np.full(len(xy), 12.0 + below)                 # (Arm.path_clear: never lower than 12 mm + what hangs below)
        if len(ob):
            under = np.zeros(len(ob), bool)
            for e in (start, goal):
                under |= np.hypot(ob[:, 0] - e[0], ob[:, 1] - e[1]) < 12
            top = ob[:, 2] + below + np.where(under, 3.0, self.MARGIN)
            d = np.hypot(xy[:, None, 0] - ob[None, :, 0], xy[:, None, 1] - ob[None, :, 1])
            z = np.maximum(z, np.where(d < foot, top[None, :], -1e9).max(1))
        return z

    def plan(self, a, b, loaded, n=81):
        """Tool-point path from a to b (mm): straight across, as low as the obstacle map allows, never dipping on the way."""
        s = np.linspace(0, 1, n)
        xy = a[None, :2] + s[:, None]*(b[:2] - a[:2])[None, :]
        req = self.need(xy, a[:2], b[:2], loaded)
        zl = a[2] + s*(b[2] - a[2])
        zc = np.maximum(zl, req)
        z = np.minimum(np.maximum.accumulate(zc), np.maximum.accumulate(zc[::-1])[::-1])   # fill the valleys
        k = 5                                                # round the corners a little, never lower than needed
        zs = np.convolve(np.pad(z, k, mode="edge"), np.ones(2*k + 1)/(2*k + 1), mode="valid")
        z = np.maximum(z, zs)
        z[0], z[-1] = max(a[2], z[0]), max(b[2], z[-1])
        pts = np.c_[xy, z]
        if z[0] > a[2] + 0.5:                                # the start itself is too low: straight up first
            pts = np.vstack([a, pts])
        else:
            pts[0] = a
        if z[-1] > b[2] + 0.5:
            pts = np.vstack([pts, b])
        else:
            pts[-1] = b
        return pts

    LOADED_SPEED = None      # deg/s cap for streamed moves with a block in hand; None = Arm.speed (ablation: set=LOADED_SPEED:280)

    def cap(self):
        return self.LOADED_SPEED if (self.LOADED_SPEED and self.payload) else self.speed

    def stream(self, pts, q0, q1, extra_dz=None):
        """Move the tool point along pts with the gripper straight down: one minimum-jerk timing over the whole path
        (speed only stops at the ends), roll and jaw interpolated, IK every 20 ms. False (nothing moved) if any point
        cannot be reached."""
        seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        L = np.r_[0, np.cumsum(seg)]
        if L[-1] < 0.5:
            return True
        def at(u):
            p = np.array([np.interp(u*L[-1], L, pts[:, i]) for i in range(3)])
            return p
        def joints(u):
            p = at(u)
            a = ik(p[0], p[1], p[2], 90)
            if a is None or not in_limits(a):
                return None
            return dict(yaw=a[0], shoulder=a[1], elbow=a[2], wrist_pitch=a[3],
                        wrist_roll=q0["wrist_roll"] + u*(q1["wrist_roll"] - q0["wrist_roll"]),
                        gripper=q0["gripper"] + u*(q1["gripper"] - q0["gripper"]))
        us = np.linspace(0, 1, 121)
        qs = [joints(u) for u in us]
        if any(q is None for q in qs):
            return False
        js = ("yaw", "shoulder", "elbow", "wrist_pitch", "wrist_roll")
        Q = np.array([[q[j] for j in js] for q in qs])
        # Two timings; the shorter one is used. (1) Minimum-jerk in path length, T from the fastest joint turn along that
        # profile. (2) Each stretch timed by what limits it there (the tool point's speed or the fastest joint's), one
        # minimum-jerk timing over that cost: a steep rise at the pillar then slows only that stretch, not the whole carry.
        dqdu = np.abs(np.gradient(Q, us, axis=0)).max(1)
        tau = np.linspace(0, 1, 201)
        mj = tau**3*(10 - 15*tau + 6*tau*tau)
        peak_joint = (np.interp(mj, us, dqdu)*30*tau**2*(1 - tau)**2).max()
        T1 = max(0.45, 1.875*L[-1]/self.VMAX, peak_joint/self.cap())
        cost = np.maximum(np.diff(us*L[-1])/self.VMAX, np.abs(np.diff(Q, axis=0)).max(1)/self.cap())
        C = np.r_[0, np.cumsum(cost)]
        T2 = max(0.45, 1.875*C[-1])                                  # (min-jerk peak speed = 1.875 x the average)
        grid = us if T1 <= T2 else C/C[-1]
        T = min(T1, T2)
        steps = max(2, int(math.ceil(T/0.02)))
        for k in range(1, steps + 1):
            tau = k/steps
            u = float(np.interp(tau**3*(10 - 15*tau + 6*tau*tau), grid, us))
            q = joints(u)
            if q is None:                # only the 121 poses above were checked: between two of them a joint can be just past
                q = qs[int(np.argmin(np.abs(us - u)))]   # its limit (pillar 527, 3rd carry): the nearest checked pose instead
            ff = P.gravity_ff(q, self.payload)[0]
            self.sv.move({j: v + ff.get(j, 0.0) for j, v in q.items()})
            self.w.run(0.02)
        self.goal = dict(q1)
        return True

    def settle(self, limit=0.3):
        prev = self.angles()
        for _ in range(int(round(limit/0.02))):
            self.w.run(0.02)
            q = self.angles()
            if max(abs(a - b) for a, b in zip(q[:5], prev[:5])) < 0.1:
                return
            prev = q

    def glide(self, target):
        """Planned, streamed move to a gripper-down pose; False if it does not apply (then the caller uses Arm.travel)."""
        q0 = dict(self.goal)
        if not (down(q0) and down(target)):
            self.why = f"not gripper-down: {q0['shoulder'] + q0['elbow'] + q0['wrist_pitch'] + 90:.1f}, "                        f"{target['shoulder'] + target['elbow'] + target['wrist_pitch'] + 90:.1f}"
            return False
        a, b = self.tip(q0), self.tip(target)
        pts = self.plan(a, b, loaded=self.payload > 0)
        if not self.stream(pts, q0, dict(target)):
            self.why = f"out of reach on the way: {a.round(0)} -> {b.round(0)}, highest {pts[:, 2].max():.0f}"
            return False
        self.stats["planned"] += 1
        self.settle()
        return True

    def over(self, target):
        """Every move to a gripper-down pose over the table: the learned grab's start, the pre-place pose."""
        if not self.glide(target):
            self.stats["planner_fallback"] += 1
            self.log(f"   (planner: {self.why}; the original travel instead)")
            Builder.over(self, target)

    # ---- loaded transfer (C replaces carry())
    def carry(self, above):
        self.over(above)

    def put(self, x, y, pitch, close, base=0.0, h=30.0):
        """Builder.put with the move to the pre-place pose done by carry(), and the lift after the release streamed."""
        g = self.grasp_height(pitch) + base + 1.5
        down_ = self.square_pose(x, y, g, pitch, close)
        if down_ and self.in_hand:
            from world import set_pose, S
            set_pose(self.wrist.m, self.wrist.d, np.radians([down_[j] for j in P.JOINT_ORDER[:5]] + [0]))
            f = self.wrist.d.site_xmat[S.site_id(self.wrist.m)].reshape(3, 3)[:, 2]
            x, y = x - f[0]*self.in_hand, y - f[1]*self.in_hand
            down_ = self.square_pose(x, y, g, pitch, close)
        above = None
        for up in (26, 20, 14):
            above = above or self.square_pose(x, y, g + up, pitch, close)
        if not down_ or not above:
            raise Trouble(f"cannot put it at ({x:.0f}, {y:.0f}) height {base:.0f} with the gripper at {pitch} deg")
        above["wrist_roll"] = down_["wrist_roll"]
        keep = self.goal["gripper"]
        t0 = self.w.t
        self.carry(dict(above, gripper=keep))
        self.stats["transfers"].append(dict(t0=t0, t1=self.w.t, base=base))
        if not self.holding():
            raise Trouble("dropped it on the way")
        self.move_joints(dict(down_, gripper=keep))       # the controlled descent and release: as Builder.put
        self.w.run(0.2)
        self.jaw(min(32.0, keep + 12), 0.7)
        self.payload = 0.0
        self.move_joints(dict(above, gripper=self.goal["gripper"]))
        self.last_place = (x, y, base, h)

    def wrist_sees_it(self, color):
        """From the pose right above the stack after letting go: does the wrist camera see this colour where it was put?"""
        x, y, base, h = self.last_place
        cam = self.wrist.pose(self.angles())
        u, v = self.wrist.project([(x, y, base + h)], cam)[0]
        looks, _ = self.wrist.look(1)
        cls = CLASSES.index(color)
        return any(k[5] == cls and abs(k[0] - u) < 0.3*640 and abs(k[1] - v) < 0.3*480 and k[2]*k[3] > 0.15*640*480
                   for k in looks[0])

    def stack(self, colors):
        """Builder.stack, but between blocks the wrist camera checks the placed block (no park); the A010 checks the last
        one, and any block the wrist camera does not confirm (counted as check_fallback)."""
        from tasks import STACK as where_
        where, top, az = where_, 0.0, math.degrees(math.atan2(where_[1], where_[0]))
        self.survey()
        for n, color in enumerate(colors):
            for attempt in range(3):
                try:
                    b = self.fetch(color, skip=[where] if n else [])
                    if self.straight_onto(where, top + 6):
                        self.grab(b, pitches=(90,))
                        pitch = 90
                    else:
                        if "yaw" not in b:
                            b = dict(self.closer_look(b, CLASSES.index(color)), color=color)
                        # (Builder.stack looks with the A010 right here, where its arm is always parked by then; B does not park
                        #  after a release, so it parks for this look: find() = park + look. Else the A010 maps the arm as an obstacle.)
                        others = [(o["x"], o["y"]) for o in self.find()[0] if math.hypot(o["x"] - b["x"], o["y"] - b["y"]) > 25]
                        spot, _ = self.stage(b, color, [where] + others)
                        b2 = self.look_at(color, spot, b["h"], b["w"])
                        pitch = self.grab(dict(b2, h=b["h"], w=b["w"]), pitches=(75, 70, 65), level=True)
                    self.put(*where, pitch, (az + 90) if pitch == 90 else None, base=top, h=b["h"])
                    last = n == len(colors) - 1
                    if self.wrist_check and not last and self.wrist_sees_it(color):
                        self.log(f"   {color} is on (the wrist camera sees it)")
                        top += b["h"]
                    else:
                        if self.wrist_check and not last:
                            self.stats["check_fallback"] += 1
                        t = self.height_at(*where)
                        if t is None or t["h"] < top + 0.6*b["h"]:
                            raise Trouble("the A010 does not see it on the stack")
                        self.log(f"   {color} is on: the stack is {t['h']:.0f} mm tall")
                        top = 0.5*(top + b["h"]) + 0.5*t["h"]
                    break
                except (Trouble, CameraDead) as e:
                    self.log(f"   {color}: {e}")
                    self.stats.setdefault("recoveries", 0)
                    self.stats["recoveries"] += 1
                    self.payload = 0.0
                    self.up()
                    self.jaw(25)
            else:
                return False
        return True


# ------------------------------------------------------------------ the evaluator
def builder_class(variant):
    if variant == "A":
        return Builder
    if variant == "B":
        return DirectBuilder
    if variant == "C":
        from xfer_learn import LearnedBuilder
        return LearnedBuilder
    raise ValueError(variant)


PERTURB = {}     # robustness checks only (xfer_eval perturb=...): friction, mass, kp scale factors; level multiplies the hidden errors


def perturb(w):
    """Change the world the controller does not know about: block friction and mass, servo stiffness."""
    import mujoco
    if not PERTURB:
        return
    for i in range(w.m.ngeom):
        nm = w.m.geom(i).name
        if nm.startswith("block") and nm[5:].isdigit():
            w.m.geom_friction[i, 0] *= PERTURB.get("friction", 1.0)
            b = w.m.geom_bodyid[i]
            w.m.body_mass[b] *= PERTURB.get("mass", 1.0)
            w.m.body_inertia[b] *= PERTURB.get("mass", 1.0)
    for g in w.pads:                                          # contact friction is the larger of the two: scale the pads too
        w.m.geom_friction[g, 0] *= PERTURB.get("friction", 1.0)
    w.err.kp *= PERTURB.get("kp", 1.0)
    mujoco.mj_setConst(w.m, mujoco.MjData(w.m))           # (a scratch data: it resets the one it gets to qpos0, blocks and all)


def run_stack(task, seed, variant="A", on_world=None, policy="g12_640", log=print, on_arm=None, kind=None, height=None,
              level=1.0, builder_opts=None):
    """tasks.run_task with a chosen controller. kind None: tasks.run_task's own table for this seed (identical to it)."""
    if kind is None:
        rng = np.random.default_rng(seed + 20000)
        blocks = random_table(rng)
        colors = [str(c) for c in rng.permutation(list(COLORS3))]
        radial = bool(rng.integers(2))
    else:
        blocks, colors, radial = scene(kind, seed, height)
    w = make(blocks, seed, level*PERTURB.get("level", 1.0), radial)
    perturb(w)
    if on_world:
        on_world(w)
    arm = builder_class(variant)(w, log)
    for k, v in (builder_opts or {}).items():
        setattr(arm, k, v)
    if on_arm:
        on_arm(arm)
    if policy:
        from rl_test import Net, Skill, UNALIGNED
        lined = os.path.join(HERE, "policies", policy + "_lined.npz")
        arm.skill = Skill(arm, Net(UNALIGNED.get(policy, policy)), lined=Net(policy + "_lined") if os.path.exists(lined) else None)
    arm.start()
    arm.learn_table()
    bring(w)
    log(f"job: {task}, in the order {', '.join(colors[:int(task[-1])])}")
    try:
        claim = arm.do(task, colors)
        err = None
    except Exception as e:                                 # a crash counts as a failed stack
        claim, err = False, f"{type(e).__name__}: {e}"
    arm.up()
    w.run(0.5)
    good, info = judge(task, w, colors)
    return dict(task=task, seed=seed, kind=kind or "table", variant=variant, claim=bool(claim), good=bool(good), t=w.t,
                low=w.lowest_pad_mm, colors=colors, error=err, stats=getattr(arm, "stats", {}), **info), w
