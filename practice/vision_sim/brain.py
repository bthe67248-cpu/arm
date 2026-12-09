"""The controller: look with the A010, look closer with the Vision AI, grip, check, place, check.

Everything goes through the safer servo layer and the two camera readers. It never touches the simulation's insides.
"""
import os
import sys

from eyes import *
from world import A010Port, Clock, HERE, P, VisionAIPort, World, math, np, S
sys.path.insert(0, os.path.join(HERE, "..", "lessons"))
from safer_pairing import make_safer
from arm_math import fk, ik, in_limits
from params import PAD, PIVOT_L

PARK = dict(yaw=0, shoulder=100, elbow=-10, wrist_pitch=0, wrist_roll=0, gripper=25)
PX, PY = PIVOT_L[0], abs(PIVOT_L[1])
BETA = math.radians(13.68)


def gap(jaw_deg, along=15.0):
    """Distance between the pad faces, `along` mm from the tips (lesson 11)."""
    a = math.radians(jaw_deg)
    x, y = PAD["tip_x"] - PX - along*math.cos(BETA), PY - along*math.sin(BETA)
    return 2*(PY - (-x*math.sin(a) + y*math.cos(a)))


def jaw_for(width):
    return float(np.interp(width, [gap(a) for a in range(0, 33)], list(range(0, 33))))


class Trouble(Exception):
    pass


class Arm:
    def __init__(self, world, log=print):
        self.w, self.log = world, log
        P.time = Clock(world)
        P.CONFIG = os.path.join(os.environ.get("TEMP", HERE), "arm_config_vision.json")
        self.sv = make_safer(P)(world, world.cfg)
        self.depth = DepthEye(A010Port(world), log)
        self.wrist = WristEye(VisionAIPort(world), log)
        self.payload = 0.0
        self.goal = None

    # ------------------------------------------------ moving
    def start(self):
        self.sv.home(seconds=2.0)
        self.goal = dict(P.HOME)

    def angles(self):
        q = self.sv.read_joints()
        return [q[j] for j in P.JOINT_ORDER]

    def go(self, target, seconds):
        q0 = dict(self.goal)
        self.sv.ramp(q0, target, seconds, lambda q: P.gravity_ff(q, self.payload)[0])
        self.goal = dict(target)
        self.w.run(0.15)

    speed, shortest = 110.0, 0.4                          # deg/s (the slowest joint sets the pace), and the shortest move (was 70, 0.5)

    def seconds(self, target, speed=None):
        return max(self.shortest, 1.9*max(abs(target[j] - self.goal[j]) for j in ("yaw", "shoulder", "elbow", "wrist_pitch", "wrist_roll"))/(speed or self.speed))

    def move_joints(self, target):
        self.go(target, self.seconds(target))

    def pose_for(self, x, y, z, pitch, turn=None):
        """Joint angles for a tip position (mm, table heights), gripper pitch, and the direction the jaws should close in."""
        a = ik(x, y, z, pitch)
        if a is None or not in_limits(a):
            return None
        roll = 0.0
        if turn is not None:                              # closing direction square to the block's sides (turn, modulo 90)
            best = None
            for r in np.arange(-92, 92.1, 2):
                set_pose(self.wrist.m, self.wrist.d, np.radians(a + [r, 0]))
                c = self.wrist.d.site_xmat[S.site_id(self.wrist.m)].reshape(3, 3)[:, 1]
                off = (math.degrees(math.atan2(c[1], c[0])) - turn + 45) % 90 - 45
                cost = abs(off) + 0.06*abs(r) + 200*abs(c[2])
                if best is None or cost < best[0]:
                    best = (cost, r)
            roll = float(best[1])
        return dict(yaw=a[0], shoulder=a[1], elbow=a[2], wrist_pitch=a[3], wrist_roll=roll, gripper=self.goal["gripper"])

    def steep(self, x, y, zs, turn=None):
        """The steepest pitch that reaches every height in zs."""
        for pitch in range(90, 44, -5):
            if all(self.pose_for(x, y, z, pitch) for z in zs):
                return pitch
        return None

    def up(self):
        """Fold up to home height without changing direction: never drags anything across the table."""
        self.move_joints(dict(self.goal, shoulder=90, elbow=-90, wrist_pitch=0, wrist_roll=0))

    def over(self, target):
        """Go to a pose over the table: straight there if nothing is in the way, else up, across and down."""
        self.travel(target)

    def fold_over(self, target):
        """The slow safe way: fold up to home height, turn, then come down."""
        self.up()
        self.move_joints(dict(self.goal, yaw=target["yaw"]))
        self.move_joints(target)

    def park(self):
        if self.glide:
            return self.travel(dict(PARK, gripper=self.goal["gripper"]))
        self.up()
        self.move_joints(dict(PARK, gripper=self.goal["gripper"]))

    # ------------------------------------------------ moving without hitting what stands on the table
    CLEAR, REACH = 10.0, 55.0                             # mm above anything on the table; the open fingers reach this far to the side

    glide = True                                          # False: always the old fold-up way (when the A010 cannot see everything)

    def tip(self, q):
        return np.array(fk(q["yaw"], q["shoulder"], q["elbow"], q["wrist_pitch"]))

    def below(self):
        """How far the hand reaches below the tool point: a held block hangs about 21 mm lower."""
        return 21.0 if self.payload else 0.0

    def obstacles(self, start=None):
        """(x, y, height) of everything standing up at the A010's last look (the podium too), plus what was put down since.
        A block just picked up at `start` is in the hand, not on the table."""
        ob = getattr(self.depth, "tall", None)
        ob = np.zeros((0, 3)) if ob is None else ob
        new = [p[:3] for p in getattr(self, "placed", []) if p[3] == getattr(self.depth, "looks", 0)]
        if new:
            ob = np.vstack([ob, np.array(new)])
        if self.payload and start is not None:
            ob = ob[np.hypot(ob[:, 0] - start[0], ob[:, 1] - start[1]) > 22]
        return ob

    def path_clear(self, q0, q1, ends):
        """Does a straight move in joint angles keep the hand above everything on the table?
        Right over the start and the goal (ends) a smaller margin is enough for the thing right underneath (12 mm around):
        those poses were planned for it. Its neighbors get the full margin."""
        ob = self.obstacles(ends[0])
        under = np.zeros(len(ob), bool)
        for e in ends:
            under |= np.hypot(ob[:, 0] - e[0], ob[:, 1] - e[1]) < 12
        need = ob[:, 2] + self.below() + np.where(under, 3.0, self.CLEAR)
        for s in np.linspace(0, 1, 17):
            t = self.tip({j: q0[j] + s*(q1[j] - q0[j]) for j in ("yaw", "shoulder", "elbow", "wrist_pitch")})
            if t[2] < 12 + self.below():
                return False
            near = np.hypot(ob[:, 0] - t[0], ob[:, 1] - t[1]) < self.REACH
            if near.any() and t[2] < need[near].max():
                return False
        return True

    def travel(self, target):
        """Straight there if the way is clear; else lift, cross high enough, come down; the old fold-up only as a last resort."""
        q0 = dict(self.goal)
        down = lambda q: abs(q["shoulder"] + q["elbow"] + q["wrist_pitch"] + 90) < 3
        if not self.glide or (self.payload and not (down(q0) and down(target))):
            return self.fold_over(target)                 # held at a tilt: how far it hangs below the tool point is not known
        a, b = self.tip(q0), self.tip(target)
        skip = [a[:2], b[:2]]
        if self.path_clear(q0, target, skip):
            return self.move_joints(target)
        ob = self.obstacles(a[:2])                        # the tallest thing near the straight line across
        d, u = b[:2] - a[:2], ob[:, :2] - a[:2]
        k = np.clip(u @ d/max(d @ d, 1e-9), 0, 1)
        near = np.hypot(*(u - k[:, None]*d).T) < self.REACH
        tall = ob[near, 2].max() if near.any() else 0.0
        z = max(a[2], b[2], tall + self.below() + self.CLEAR + 4)
        for pitch in ((90,) if self.payload else (90, 75, 60, 45)):
            up, across = self.pose_for(a[0], a[1], z, pitch), self.pose_for(b[0], b[1], z, pitch)
            if not (up and across):
                continue
            up = dict(up, wrist_roll=q0["wrist_roll"], gripper=q0["gripper"])
            across = dict(across, wrist_roll=target["wrist_roll"], gripper=target["gripper"])
            legs = [(q0, up), (up, across), (across, target)]
            if all(self.path_clear(x, y, skip) for x, y in legs):
                for _, y in legs:
                    self.move_joints(y)
                return
        self.fold_over(target)

    SQUEEZE = 5.0                                         # degrees past where the jaws stopped on a block: holds it, without a stall (3 dropped one)

    def ease_grip(self):
        """The jaws are told to close further than the block lets them. Once they have stopped on it, ask for only a little past
        that, so the gripper servo does not push at stall current for the whole carry (it heats up, and a finger on a misplaced block
        keeps shoving it)."""
        at = self.sv.read_joints()["gripper"]
        if at - self.goal["gripper"] > self.SQUEEZE:
            self.go(dict(self.goal, gripper=at - self.SQUEEZE), 0.1)

    def jaw(self, deg, seconds=0.5):
        if self.payload and self.goal and deg > self.goal["gripper"]:     # letting go: it stands there now (until the A010 looks again)
            t = self.tip(self.goal)
            self.placed = getattr(self, "placed", []) + [(t[0], t[1], t[2] + 10.0, getattr(self.depth, "looks", 0))]
        self.go(dict(self.goal, gripper=deg), seconds)

    # ------------------------------------------------ seeing
    def learn_table(self):
        self.park()
        self.depth.learn_table()

    def find(self):
        self.park()
        found, h = self.depth.blocks()
        self.seen_blocks = found                          # what stood where at the last look from above
        return found, h

    def aim(self, b, wide=False):
        """A pose that puts the block in the middle of the wrist camera's picture."""
        r, a = math.hypot(b["x"], b["y"]), math.atan2(b["y"], b["x"])
        best = None
        for up in ((100, 85, 70, 55, 40) if wide else (85, 70, 55)):
            for pitch in ((90, 80, 70, 60, 50, 40) if wide else (90, 80, 70, 60)):
                for back in range(-10 if wide else 0, 91 if wide else 71, 5):
                    p = self.pose_for((r - back)*math.cos(a), (r - back)*math.sin(a), b["h"] + up, pitch)
                    if not p:
                        continue
                    cam = self.wrist.pose([p[j] for j in P.JOINT_ORDER])
                    u, v = self.wrist.project([(b["x"], b["y"], b["h"]/2)], cam)[0]
                    seen = self.wrist.box_of(b["x"], b["y"], 45, b["w"], b["h"], cam)
                    cut = max(0, 10 - seen[0], 10 - seen[1], seen[2] - VAI_W + 10, seen[3] - VAI_H + 10)
                    cost = math.hypot(u - CX, v - CY) + 8*cut + 0.5*(90 - pitch) + 0.3*(85 - up)
                    if best is None or cost < best[0]:
                        best = (cost, p)
        return best and best[1]

    def closer_look(self, b, cls=None):
        """Three looks from above with the wrist turned differently, then one fit that explains all of them."""
        pose = self.aim(b)
        if not pose:
            raise Trouble("cannot get above it to look")
        self.over(dict(pose, gripper=25))
        views = []
        for roll in (0, 25, -25):
            self.move_joints(dict(pose, gripper=25, wrist_roll=roll))
            v = self.wrist.one_view(cls, self.wrist.pose(self.angles()), (b["x"], b["y"]), b["h"])
            if v and cls is None:
                cls = v["cls"]
            if v:
                views.append(v)
        if len(views) < 2:
            raise Trouble("the wrist camera does not see it")
        got = self.wrist.fit(views, b, b["h"])
        got["cls"] = views[0]["cls"]
        if got["rms"] > 6:
            raise Trouble(f"what it sees does not fit one block (off by {got['rms']:.0f} pixels)")
        return got

    # ------------------------------------------------ doing
    def grasp_height(self, pitch):
        p = math.radians(pitch)
        return 8 + 13*math.sin(p) + 9*math.cos(p)

    def pick(self, b):
        if b["w"] > 40:
            raise Trouble(f"too wide for the gripper ({b['w']:.0f} mm)")
        open_to = min(32.0, jaw_for(b["w"] + 16))
        zs = lambda p: (self.grasp_height(p), b["h"] + 22)
        pitch = next((p for p in range(90, 44, -5) if all(self.pose_for(b["x"], b["y"], z, p) for z in zs(p))), None)
        if pitch is None:
            raise Trouble("out of reach")
        above = self.pose_for(b["x"], b["y"], b["h"] + 22, pitch, b["yaw"])
        down = self.pose_for(b["x"], b["y"], self.grasp_height(pitch), pitch, b["yaw"])
        down["wrist_roll"] = above["wrist_roll"]
        self.move_joints(dict(above, gripper=open_to))
        self.move_joints(dict(down, gripper=open_to))
        close_to = max(0.0, jaw_for(b["w"]) - 4.0)
        self.jaw(close_to, 0.6)
        self.w.run(0.2)
        self.ease_grip()
        self.payload = (b["w"]/10)**2*(b["h"]/10)*1.24/1000
        self.move_joints(dict(above, gripper=self.goal["gripper"]))
        stopped = self.sv.read_joints()["gripper"]
        held = stopped - self.goal["gripper"] > 1.2       # a held block stops the jaws before their goal
        self.log(f"   gripper told {self.goal['gripper']:.1f} deg, stopped at {stopped:.1f}: {'holding something' if held else 'EMPTY'}")
        if not held:
            self.payload = 0.0
            raise Trouble("the gripper closed on nothing")
        return pitch

    def holding(self):
        return self.sv.read_joints()["gripper"] - self.goal["gripper"] > 1.2

    def place(self, x, y, turn=0.0, on_top=0.0, height=30.0):
        pitch = next((p for p in range(90, 44, -5) if all(self.pose_for(x, y, z, p) for z in (self.grasp_height(p) + on_top + 1, height + on_top + 25))), None)
        if pitch is None:
            raise Trouble("the drop spot is out of reach")
        above = self.pose_for(x, y, height + on_top + 25, pitch, turn)
        down = self.pose_for(x, y, self.grasp_height(pitch) + on_top + 1, pitch, turn)
        down["wrist_roll"] = above["wrist_roll"]
        keep = self.goal["gripper"]
        self.over(dict(above, gripper=keep))
        if not self.holding():
            raise Trouble("dropped it on the way")
        self.move_joints(dict(down, gripper=keep))
        self.jaw(min(32.0, keep + 14), 0.5)
        self.payload = 0.0
        self.move_joints(dict(above, gripper=self.goal["gripper"]))

    def pick_and_place(self, color, drop, tries=4, before_look=None):
        try:
            return self._pick_and_place(color, drop, tries, before_look)
        except CameraDead as e:                           # stop, let go of nothing, hold still
            self.log(f"   STOPPED: {e}. Holding still.")
            return False

    def _pick_and_place(self, color, drop, tries, before_look):
        """The whole job. Returns True only if the A010 sees a block at the drop spot afterward."""
        cls = CLASSES.index(color) if color else None
        for attempt in range(1, tries + 1):
            seen, _ = self.find()
            todo = [b for b in seen if math.hypot(b["x"] - drop[0], b["y"] - drop[1]) > 25]
            self.log(f"try {attempt}: the A010 sees " + (", ".join(f"({b['x']:.0f}, {b['y']:.0f}) {b['h']:.0f} mm tall" for b in seen) or "nothing"))
            if not todo:
                self.log("   nothing to pick up")
                continue
            if before_look:
                before_look(attempt)
            for b in todo:
                try:
                    got = self.closer_look(b, cls)
                    self.log(f"   Vision AI: {CLASSES[got['cls']]} block at ({got['x']:.1f}, {got['y']:.1f}), turned {got['yaw']:.0f} deg, "
                             f"{got['w']:.0f} mm wide (fit {got['rms']:.1f} px; moved {math.hypot(got['x']-b['x'], got['y']-b['y']):.1f} mm from the A010's guess)")
                    if math.hypot(got["x"] - b["x"], got["y"] - b["y"]) > 12:      # far from where it was expected: look again, centered
                        got = self.closer_look(dict(b, x=got["x"], y=got["y"]), cls)
                        self.log(f"   looked again: ({got['x']:.1f}, {got['y']:.1f}), turned {got['yaw']:.0f} deg")
                    self.pick(got)
                    self.place(*drop, height=got["h"])
                    seen, _ = self.find()
                    near = [s for s in seen if math.hypot(s["x"] - drop[0], s["y"] - drop[1]) < 15]
                    if near:
                        self.log(f"   the A010 confirms it: a block at ({near[0]['x']:.0f}, {near[0]['y']:.0f})")
                        return True
                    self.log("   the A010 does not see it at the drop spot")
                    break
                except (Trouble, CameraDead) as e:
                    self.log(f"   {e}")
                    self.payload = 0.0
                    self.up()
                    self.jaw(25)
        return False
