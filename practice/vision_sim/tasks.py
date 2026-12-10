"""Stacking and lining up blocks, from camera input only.

    python tasks.py stack2 5          stack 2 blocks (random table 5)
    python tasks.py stack3 5          stack 3 blocks
    python tasks.py across3 5         a row of 3, left to right
    python tasks.py away3 5           a row of 3, going away from the arm
    python tasks.py across2 5 watch   in a window (also: away2)
    python tasks.py stack3 5 film     saves a video
    python tasks.py stack3 5 policy=g12      grabs with the learned policy instead of the script
"""
import sys
import time

from run_one import *

COLORS3 = ("red", "green", "blue")
STACK = (105.0, 0.0)                                       # close enough that all three go on with the gripper straight down
ROWS = {"across": [(128.0, 46.0), (128.0, 0.0), (128.0, -46.0)], "away": [(80.0, 0.0), (118.0, 0.0), (156.0, 0.0)]}   # v4: in reach from the carrying height (v3: 84, 127, 168)
STAGE = [(115.0, 62.0), (115.0, -62.0), (122.0, 88.0), (122.0, -88.0)]
TASKS = ("stack2", "stack3", "across2", "across3", "away2", "away3")


class Builder(Arm):
    """Adds placing with a chosen closing direction, gripping at a chosen tilt, and checking with the cameras."""

    def clear_of_base(self, p, z):
        """The open fingers reach about 40 mm to each side. Would they touch the arm's own base block (top 50 mm, front edge x = 40)?"""
        if z > 68:
            return True
        set_pose(self.wrist.m, self.wrist.d, np.radians([p[j] for j in P.JOINT_ORDER[:5]] + [0]))
        sid = S.site_id(self.wrist.m)
        t, R = self.wrist.d.site_xpos[sid]*1000, self.wrist.d.site_xmat[sid].reshape(3, 3)
        for s in np.linspace(-42, 42, 13):
            for q in (-11, 0, 11):
                e = t + R[:, 1]*s + R[:, 2]*q
                if -129 < e[0] < 45 and abs(e[1]) < 105:
                    return False
        return True

    def square_pose(self, x, y, z, pitch, close):
        p = self._square_pose(x, y, z, pitch, close)
        return p if p and self.clear_of_base(p, z) else None

    def _square_pose(self, x, y, z, pitch, close):
        """close = direction the jaws close in, degrees, modulo 180 (None: whatever roll 0 gives)."""
        p = self.pose_for(x, y, z, pitch)
        if p is None or close is None:
            return p
        best = None
        for r in np.arange(-95, 95.1, 1):
            set_pose(self.wrist.m, self.wrist.d, np.radians([p["yaw"], p["shoulder"], p["elbow"], p["wrist_pitch"], r, 0]))
            c = self.wrist.d.site_xmat[S.site_id(self.wrist.m)].reshape(3, 3)[:, 1]
            off = (math.degrees(math.atan2(c[1], c[0])) - close + 90) % 180 - 90
            cost = abs(off) + 0.01*abs(r)
            if best is None or cost < best[0]:
                best = (cost, float(r), abs(off))
        if best[2] > 3:
            return None
        return dict(p, wrist_roll=best[1])

    def look_at(self, color, near, h, w=28.0, z0=0.0):
        b = dict(x=near[0], y=near[1], h=h, w=w)
        self.wrist.z0 = z0
        try:
            return self.closer_look(b, CLASSES.index(color))
        finally:
            self.wrist.z0 = 0.0

    def choose_close(self, yaw, prefer=None):
        """The two ways to take hold of a square block, best first."""
        a, b = yaw % 180, (yaw + 90) % 180
        if prefer is None:
            return [a, b]
        return sorted([a, b], key=lambda c: abs((c - prefer + 90) % 180 - 90))

    in_hand = 0.0
    lifted = 0.0                                           # gripping this much higher than usual (something low is beside it)
    room, skews = 16.0, ()                                 # how much wider than the block the jaws open (9 is enough when calibrated)
    skill = None                                           # set to a rl_test.Skill to grab with the learned policy

    def grab(self, b, pitches=(90, 85, 80, 75, 70, 65, 60), close=None, level=False):
        """Take hold of a block that was seen. level: only roll 0, so that it can be put down level at the same tilt."""
        near = [o for o in getattr(self, "seen_blocks", []) if 18 < math.hypot(o["x"] - b["x"], o["y"] - b["y"]) < 65]
        if self.skill and tuple(pitches) == (90,) and not near:      # the policy never trained with neighbors
            if not self.skill.grab(b, CLASSES.index(b["color"]) if "color" in b else b["cls"]):
                raise Trouble("the learned skill closed on nothing")
            tip, turn = self.skill.where()                 # how does the block sit in the hand? (along the pads: the jaws center it the other way)
            c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
            if "yaw" in b:                                 # a close look measured it well enough to tell
                self.in_hand = float(np.clip(c*(b["x"] - tip[0]) + s*(b["y"] - tip[1]), -9, 9))
            else:                                          # only the A010's rough guess (off by up to 9 mm): the policy centers it, mostly to 1-2 mm
                self.in_hand = 0.0
            return 90
        self.in_hand = 0.0
        if "yaw" not in b:                                 # only the A010's guess (the learned grab needs no more): the scripted grab
            b = dict(b, **self.closer_look(b, CLASSES.index(b["color"]) if "color" in b else b.get("cls")))   # needs the turn
        open_to = min(32.0, jaw_for(b["w"] + self.room))
        top = b["h"] + 22
        ways = self.choose_close(b["yaw"])
        for skew in self.skews:                            # a calibrated arm may also close a little askew: the block turns into the jaws
            ways = ways + [w + skew for w in self.choose_close(b["yaw"])]
        for pitch in pitches:
            g = self.grasp_height(pitch) + self.lifted
            for c in ([None] if level else [close] if close is not None else ways):
                down, above = self.square_pose(b["x"], b["y"], g, pitch, c), self.square_pose(b["x"], b["y"], top, pitch, c)
                if down and above:
                    break
            else:
                continue
            break
        else:
            raise Trouble("cannot reach it to grab it")
        above["wrist_roll"] = down["wrist_roll"]
        self.over(dict(above, gripper=open_to)) if level else self.move_joints(dict(above, gripper=open_to))
        self.move_joints(dict(down, gripper=open_to))
        if hasattr(self, "exactly") and self.steady.get("fine"):
            self.exactly()
        keep = max(0.0, jaw_for(b["w"]) - 4.0)
        self.jaw(keep, 0.6)
        self.w.run(0.2)
        self.ease_grip()
        self.payload = (b["w"]/10)**2*(b["h"]/10)*1.24/1000
        self.move_joints(dict(above, gripper=self.goal["gripper"]))
        if not self.holding():
            self.payload = 0.0
            raise Trouble("the gripper closed on nothing")
        return pitch

    def put(self, x, y, pitch, close, base=0.0, h=30.0):
        """Set the held block down at (x, y) on something `base` mm tall, at the same tilt it was grabbed with."""
        g = self.grasp_height(pitch) + base + 1.5
        down = self.square_pose(x, y, g, pitch, close)
        if down and self.in_hand:                          # shift, so that the BLOCK lands on the spot and not the gripper
            set_pose(self.wrist.m, self.wrist.d, np.radians([down[j] for j in P.JOINT_ORDER[:5]] + [0]))
            f = self.wrist.d.site_xmat[S.site_id(self.wrist.m)].reshape(3, 3)[:, 2]
            x, y = x - f[0]*self.in_hand, y - f[1]*self.in_hand
            down = self.square_pose(x, y, g, pitch, close)
        above = None
        for up in (26, 20, 14):
            above = above or self.square_pose(x, y, g + up, pitch, close)
        if not down or not above:
            raise Trouble(f"cannot put it at ({x:.0f}, {y:.0f}) height {base:.0f} with the gripper at {pitch} deg")
        above["wrist_roll"] = down["wrist_roll"]
        keep = self.goal["gripper"]
        self.over(dict(above, gripper=keep))
        if not self.holding():
            raise Trouble("dropped it on the way")
        self.move_joints(dict(down, gripper=keep))
        self.w.run(0.2)
        self.jaw(min(32.0, keep + 12), 0.7)
        self.payload = 0.0
        self.move_joints(dict(above, gripper=self.goal["gripper"]))

    # ------------------------------------------------ finding all the blocks by color
    def sort_by_color(self, wanted, skip=()):
        """Look at everything on the table until every wanted color is found. {color: block}"""
        found = {}
        for _ in range(3):
            seen, _ = self.find()
            for b in seen:
                if any(math.hypot(b["x"] - s[0], b["y"] - s[1]) < 22 for s in skip) or \
                        any(math.hypot(b["x"] - f["x"], b["y"] - f["y"]) < 20 for f in found.values()):
                    continue
                try:
                    got = self.closer_look(b, None)
                except Trouble as e:
                    self.log(f"   at ({b['x']:.0f}, {b['y']:.0f}): {e}")
                    continue
                c = CLASSES[got["cls"]]
                if c in wanted and c not in found:
                    found[c] = got
                    self.log(f"   {c} is at ({got['x']:.0f}, {got['y']:.0f}), {got['w']:.0f} mm wide, {got['h']:.0f} tall, turned {got['yaw']:.0f}")
                if len(found) == len(wanted):
                    return found
        return found

    def survey(self):
        """One A010 look, then name every block's color from as few wide wrist pictures as possible. {color: block}"""
        seen, _ = self.find()
        named = {}
        for side in ([b for b in seen if b["y"] >= 0], [b for b in seen if b["y"] < 0]):
            todo = list(side)
            while todo:
                pose, group = self.view_of(todo)
                if not pose:
                    break
                todo = [b for b in todo if b not in group]
                self.travel(dict(pose, gripper=25))
                cam = self.wrist.pose(self.angles())
                frames, _ = self.wrist.look(4)
                for b in group:
                    want = self.wrist.project([(b["x"], b["y"], b["h"]/2)], cam)[0]
                    votes = []
                    for bs in frames:
                        near = [k for k in bs if math.hypot(k[0] - want[0], k[1] - want[1]) < 0.5*max(k[2], k[3]) + 20]
                        if near:
                            votes.append(int(min(near, key=lambda k: math.hypot(k[0] - want[0], k[1] - want[1]))[5]))
                    if len(votes) >= 2:
                        c = CLASSES[max(set(votes), key=votes.count)]
                        if c not in named:
                            named[c] = dict(b, color=c)
                            self.log(f"   {c} is at ({b['x']:.0f}, {b['y']:.0f}), {b['h']:.0f} mm tall")
        self.named = named
        return named

    def view_of(self, blocks):
        """A wrist camera pose that sees all of these blocks whole (else as many as it can, nearest first). (pose, [blocks])"""
        for group in [blocks] + [blocks[:k] for k in range(len(blocks) - 1, 0, -1)]:
            cx, cy = np.mean([b["x"] for b in group]), np.mean([b["y"] for b in group])
            r, a, tall = math.hypot(cx, cy), math.atan2(cy, cx), max(b["h"] for b in group)
            best = None
            for up in (150, 125, 100, 80):
                for pitch in (90, 75, 60, 45):
                    for back in range(-20, 91, 10):
                        p = self.pose_for((r - back)*math.cos(a), (r - back)*math.sin(a), tall + up, pitch)
                        if not p:
                            continue
                        cam = self.wrist.pose([p[j] for j in P.JOINT_ORDER])
                        boxes = [self.wrist.box_of(b["x"], b["y"], 45, b["w"], b["h"], cam) for b in group]
                        if any(k[0] < 8 or k[1] < 8 or k[2] > VAI_W - 8 or k[3] > VAI_H - 8 for k in boxes):
                            continue
                        u, v = self.wrist.project([(cx, cy, tall/2)], cam)[0]
                        cost = math.hypot(u - CX, v - CY) + 0.5*up + 0.5*(90 - pitch)
                        if best is None or cost < best[0]:
                            best = (cost, p)
            if best:
                return best[1], group
        return None, []

    named = {}

    def fetch(self, color, skip=()):
        """Where the survey saw this color, matched to the A010's latest look. The learned grab needs nothing more:
        it finds the block with the wrist camera on the way down. The scripted grab needs a close look for the turn."""
        k = self.named.get(color)
        if k:
            near = [b for b in getattr(self, "seen_blocks", []) if math.hypot(b["x"] - k["x"], b["y"] - k["y"]) < 15
                    and all(math.hypot(b["x"] - s[0], b["y"] - s[1]) > 22 for s in skip)]
            if near:
                b = dict(near[0], color=color)
                if self.skill:
                    return b
                try:
                    return dict(self.closer_look(b, CLASSES.index(color)), color=color)
                except Trouble as e:
                    self.log(f"   {color}: {e}")
        got = self.sort_by_color([color], skip)
        if color not in got:
            raise Trouble(f"cannot find the {color} block")
        return got[color]

    def height_at(self, x, y):
        seen, h = self.find()
        near = [b for b in seen if math.hypot(b["x"] - x, b["y"] - y) < 18]
        return near[0] if near else None

    # ------------------------------------------------ the jobs
    def row(self, colors, spots, along):
        """Build the row, then look it all over. Anything disturbed is done again (twice at most)."""
        spots = [tuple(p) for p in spots]                 # the row is spaced by the widths the gripper measures (see even_spot)
        self.even = dict(base=list(spots), width={}, fixed=set())
        for again in range(3):
            if not self._row(colors, spots, along):
                return False
            bad = []
            for color, spot in zip(colors, spots):
                t = self.height_at(*spot)
                if t is None:
                    bad.append(f"{color} is missing")
                elif self.aim(dict(x=spot[0], y=spot[1], h=t["h"], w=28.0)):
                    try:
                        k = self.look_at(color, spot, t["h"])
                        if math.hypot(k["x"] - spot[0], k["y"] - spot[1]) > 7.5 or abs(k["yaw"]) > 11 or abs(t["h"] - self.tall.get(color, t["h"])) > 5:
                            bad.append(f"{color} was disturbed")
                    except Trouble as e:
                        bad.append(f"{color}: {e}")
            if not bad:
                self.log("   the whole row checked: good")
                return True
            self.log("   the last look found: " + "; ".join(bad) + ". Doing it again.")
        return False

    tall = {}

    def _row(self, colors, spots, along):
        """Put each color on its spot, jaws closing across the row so the neighbors are not touched."""
        done = []
        for k, color in enumerate(colors):
            spot = spots[k]
            for attempt in range(3):
                try:
                    b = self.fetch(color, skip=done)
                    if attempt == 0 and color not in self.tall:
                        self.tall = dict(self.tall, **{color: b["h"]})
                    if math.hypot(b["x"] - spot[0], b["y"] - spot[1]) < 4 and abs(b["yaw"]) < 6:
                        done.append(spot)
                        break
                    ok = False
                    for c in self.choose_close(b["yaw"]):
                        roll_ok = self.square_pose(b["x"], b["y"], self.grasp_height(90), 90, c) and self.square_pose(*spot, self.grasp_height(90), 90, along + 90)
                        if roll_ok:
                            self.grab(b, pitches=(90,), close=c)
                            ok = True
                            break
                    if not ok:
                        raise Trouble("cannot grab it straight from above")
                    if self.even_rows:
                        spot = spots[k] = self.even_spot(k, len(colors), spots)
                    self.put(*spot, 90, along + 90, h=b["h"])
                    self.up()
                    there = self.height_at(*spot)
                    if not there:
                        raise Trouble("the A010 does not see it on its spot")
                    if abs(there["h"] - b["h"]) > 5:
                        raise Trouble(f"it is {there['h']:.0f} mm tall there instead of {b['h']:.0f}: fallen over?")
                    if not self.aim(dict(b, x=spot[0], y=spot[1])):        # too near the base for the wrist camera
                        self.log(f"   {color} placed (only the A010 could check it)")
                        done.append(spot)
                        break
                    t = self.look_at(color, spot, b["h"], b["w"])          # the A010 is too coarse to judge a row: look closely
                    miss, turned = math.hypot(t["x"] - spot[0], t["y"] - spot[1]), abs(t["yaw"])
                    if miss > 7 or turned > 11:
                        raise Trouble(f"not good enough: {miss:.0f} mm off, turned {turned:.0f} deg")
                    self.log(f"   {color} placed, {miss:.1f} mm off")
                    done.append(spot)
                    break
                except (Trouble, CameraDead) as e:
                    self.log(f"   {color}: {e}")
                    self.payload = 0.0
                    self.up()
                    self.jaw(25)
            else:
                return False
        return True

    GAP_W = 28.0                                          # the row spots are right for blocks this wide
    even_rows = True                                      # False: every block on its fixed spot, whatever its width

    def even_spot(self, k, n, spots):
        """Where block k of the row goes so that the space between neighbours is the same, edge to edge, whatever their widths.
        Its width comes from the gripper holding it; the block before it is where it was put. The first block is placed so
        that the row stays centred on its spots, guessing the blocks not yet held to be GAP_W wide."""
        ev = self.even
        if k in ev["fixed"]:
            return spots[k]
        base = [np.array(p) for p in ev["base"][:n]]
        u = (base[1] - base[0])/np.linalg.norm(base[1] - base[0])
        g = float(np.linalg.norm(base[1] - base[0])) - self.GAP_W     # edge-to-edge space the spots give GAP_W blocks
        w = ev["width"][k] = gap(self.sv.read_joints()["gripper"])
        if k == 0 or (k - 1) not in ev["fixed"]:
            ws = [ev["width"].get(i, self.GAP_W) for i in range(n)]
            first = sum(base)/n - u*(sum(ws) + (n - 1)*g)/2 + u*ws[0]/2
            p = first + u*sum(ws[i]/2 + g + ws[i + 1]/2 for i in range(k))
        else:
            p = np.array(spots[k - 1]) + u*(ev["width"][k - 1]/2 + g + w/2)
        ev["fixed"].add(k)
        self.log(f"   held {w:.1f} mm wide: its spot moves {float(np.linalg.norm(p - base[k])):.1f} mm so the gaps stay equal")
        return (float(p[0]), float(p[1]))

    def stage(self, b, color, taken):
        """Set a block down squared to the arm, so it can be gripped again at any tilt with the wrist straight."""
        for spot in STAGE:
            if all(math.hypot(spot[0] - t[0], spot[1] - t[1]) > 60 for t in taken):
                break
        az = math.degrees(math.atan2(spot[1], spot[0]))
        if math.hypot(b["x"] - spot[0], b["y"] - spot[1]) > 3 or abs((b["yaw"] - az + 45) % 90 - 45) > 4:
            self.grab(b, pitches=(90,))
            self.put(*spot, 90, az + 90, h=b["h"])
            self.up()
        return spot, az

    def straight_onto(self, where, base):
        """Can a block be put down at `where` on something `base` mm tall with the gripper straight down?"""
        g = self.grasp_height(90) + base + 1.5
        az = math.degrees(math.atan2(where[1], where[0]))
        return bool(self.square_pose(*where, g, 90, az + 90) and any(self.square_pose(*where, g + up, 90, az + 90) for up in (26, 20, 14)))

    def stack(self, colors):
        """colors from the bottom up. Names every color once, then grabs and stacks; the A010 checks each block."""
        where, top, az = STACK, 0.0, math.degrees(math.atan2(STACK[1], STACK[0]))
        self.survey()
        for n, color in enumerate(colors):
            for attempt in range(3):
                try:
                    b = self.fetch(color, skip=[where] if n else [])
                    if self.straight_onto(where, top + 6):  # (6 mm to spare: the stack may stand a little taller than thought)
                        self.grab(b, pitches=(90,))
                        pitch = 90
                    else:
                        if "yaw" not in b:                         # staging squares it to the arm: that needs its turn
                            b = dict(self.closer_look(b, CLASSES.index(color)), color=color)
                        others = [(o["x"], o["y"]) for o in self.depth.blocks()[0] if math.hypot(o["x"] - b["x"], o["y"] - b["y"]) > 25]
                        spot, _ = self.stage(b, color, [where] + others)
                        b2 = self.look_at(color, spot, b["h"], b["w"])
                        pitch = self.grab(dict(b2, h=b["h"], w=b["w"]), pitches=(75, 70, 65), level=True)
                    self.put(*where, pitch, az + 90 if pitch == 90 else None, base=top, h=b["h"])
                    t = self.height_at(*where)
                    if t is None or t["h"] < top + 0.6*b["h"]:
                        raise Trouble("the A010 does not see it on the stack")
                    seen_top = t["h"]
                    self.log(f"   {color} is on: the stack is {seen_top:.0f} mm tall")
                    top += b["h"]
                    top = 0.5*top + 0.5*seen_top
                    break
                except (Trouble, CameraDead) as e:
                    self.log(f"   {color}: {e}")
                    self.payload = 0.0
                    self.up()
                    self.jaw(25)
            else:
                return False
        return True

    def do(self, task, colors):
        n = int(task[-1])
        if task.startswith("stack"):
            return self.stack(colors[:n])
        kind = task[:-1]
        spots = ROWS[kind] if n == 3 else ROWS[kind][:2]
        return self.row(colors[:n], spots, 90 if kind == "across" else 0)


def random_table(rng):
    """Three blocks on the two sides of the table, clear of the building area."""
    out = []
    for color in rng.permutation(list(COLORS3)):
        for _ in range(2000):
            r, a = rng.uniform(115, 152), rng.choice([-1, 1])*rng.uniform(38, 74)     # v4 reach
            b = dict(x=float(r*math.cos(math.radians(a))), y=float(r*math.sin(math.radians(a))), yaw=float(rng.uniform(-45, 45)),
                     w=float(rng.uniform(24, 31)), h=float(rng.uniform(24, 31)), color=str(color))
            if all(math.hypot(b["x"] - k["x"], b["y"] - k["y"]) > 72 for k in out) and abs(b["y"]) > 78 and b["x"] > 58:
                out.append(b)
                break
    return out if len(out) == 3 else random_table(rng)


def judge(task, w, colors):
    """The truth. Returns (good, numbers)."""
    n = int(task[-1])
    t = {b["color"]: b for b in w.truth()}
    bs = [t[c] for c in colors[:n]]
    if task.startswith("stack"):
        base, off, twist, hang = 0.0, 0.0, 0.0, 0.0
        for k, b in enumerate(bs):
            if abs(b["z"] - (base + b["h"]/2)) > 2.5 or not b["upright"]:
                return False, dict(what=f"block {k + 1} is not on the stack", tidy=0.0)
            if k:
                d = math.hypot(b["x"] - bs[k-1]["x"], b["y"] - bs[k-1]["y"])
                off = max(off, d)
                twist = max(twist, abs((b["yaw"] - bs[k-1]["yaw"] + 45) % 90 - 45))
                hang = max(hang, d + (b["w"] - bs[k-1]["w"])/2)        # how far its edge sticks out past the block under it
            base += b["h"]
        return True, dict(off=off, tall=base, twist=twist, hang=hang, tidy=max(0.0, 100 - 5*off - 1*twist))
    across = task.startswith("across")
    for b in bs:
        if not b["upright"] or abs(b["z"] - b["h"]/2) > 2:
            return False, dict(what=f"{b['color']} has fallen over or is not on the table")
    side = [b["x"] if across else b["y"] for b in bs]
    along = [b["y"] if across else b["x"] for b in bs]
    spots = [(s[1] if across else s[0]) for s in ROWS[task[:-1]][:n]]
    crooked = max(side) - min(side)
    gap_err = max(abs(a - s) for a, s in zip(along, spots))
    turn = max(abs(b["yaw"]) for b in bs)
    o = sorted(range(n), key=lambda k: along[k])                       # the space between neighbours, edge to edge
    half = [b["w"]/2*(abs(math.cos(math.radians(b["yaw"]))) + abs(math.sin(math.radians(b["yaw"])))) for b in bs]   # a turned block reaches further
    gaps = [along[o[k+1]] - along[o[k]] - half[o[k]] - half[o[k+1]] for k in range(n - 1)]
    uneven = max(gaps) - min(gaps) if n > 2 else None                  # (two blocks have one gap: nothing to compare)
    good = crooked < 8 and gap_err < 8 and turn < 12
    tidy = max(0.0, 100 - 3*(uneven or 0.0) - 3*crooked - 1*turn) if good else 0.0
    return good, dict(off=crooked, gap=gap_err, turn=turn, uneven=uneven, tidy=tidy)


def run_task(task, seed, level=1.0, log=print, on_world=None, policy=None):
    rng = np.random.default_rng(seed + 20000)
    blocks = random_table(rng)
    colors = [str(c) for c in rng.permutation(list(COLORS3))]
    w = make(blocks, seed, level, bool(rng.integers(2)))
    if on_world:
        on_world(w)
    arm = Builder(w, log)
    if policy:
        from rl_test import Net, Skill, UNALIGNED
        lined = os.path.join(HERE, "policies", policy + "_lined.npz")      # the same grab for a hand already turned to the block, if there is one
        arm.skill = Skill(arm, Net(UNALIGNED.get(policy, policy)), lined=Net(policy + "_lined") if os.path.exists(lined) else None)
    arm.start()
    arm.learn_table()
    bring(w)
    log(f"job: {task}, in the order {', '.join(colors[:int(task[-1])])}")
    claim = arm.do(task, colors)
    arm.up()
    w.run(0.5)
    good, info = judge(task, w, colors)
    return dict(task=task, seed=seed, claim=bool(claim), good=bool(good), t=w.t, low=w.lowest_pad_mm, colors=colors, **info), w


if __name__ == "__main__":
    task = next((a for a in sys.argv[1:] if a in TASKS), None)
    if not task:
        sys.exit(__doc__)
    seed = next((int(a) for a in sys.argv[1:] if a.isdigit()), 5)
    hook = None
    if "watch" in sys.argv:
        import mujoco.viewer

        def hook(w):
            v = mujoco.viewer.launch_passive(w.m, w.d, show_left_ui=False, show_right_ui=False)
            t0 = time.time()

            def step(world):
                if v.is_running():
                    v.sync()
                    time.sleep(max(0, t0 + world.t - time.time()))
            w.on_step = step
    if "film" in sys.argv:
        import drive
        video = cv2.VideoWriter(os.path.join(HERE, f"{task}.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 30, (640, 480))

        def hook(w):
            w.on_step = lambda world: video.write(drive.overview(world)) if world.n % 320 == 0 else None
    r, w = run_task(task, seed, on_world=hook, policy=next((a[7:] for a in sys.argv if a.startswith("policy=")), None))
    if "film" in sys.argv:
        for _ in range(45):
            video.write(drive.overview(w))
        video.release()
        cv2.imwrite(os.path.join(HERE, f"{task}.png"), drive.overview(w, 960, 720))
        print(f"saved {task}.mp4 and {task}.png")
    print("\nthe truth:", "GOOD" if r["good"] else "FAILED", {k: round(v, 1) if isinstance(v, float) else v for k, v in r.items() if k not in ("task", "seed", "good", "colors")})
