"""The podium: 1st, 2nd and 3rd place at different heights, and gold, silver and bronze trophies.

    python podium.py award 5              trophies lie around the table: put each on its step
    python podium.py fix 5                they stand on the WRONG steps: work out the moves and put them right
    python podium.py heights 5            three blocks of one color: the tallest goes on 1st
    python podium.py crowded 5            award, but the trophies stand close together
    add: watch (a window), film (a video), script (without the learned skills)
"""
import sys
import time

import world as W

# ------------------------------------------------ this world's colors, instead of red, green and blue
W.COLORS.clear()
W.COLORS.update(gold=(0.95, 0.80, 0.05), silver=(0.22, 0.38, 0.88), bronze=(0.50, 0.16, 0.06))
W.CLASSES[:] = list(W.COLORS)
HUES = dict(gold=(22, 36), silver=(100, 128), bronze=(-4, 12))

from tasks import *
from skill_run import Feel, Near

STEP_MM = {1: 24.0, 2: 16.0, 3: 8.0}
SPOT = {1: (120.0, 0.0), 2: (120.0, 46.0), 3: (120.0, -46.0)}         # 2nd on the arm's left, 3rd on its right
RANK = dict(gold=1, silver=2, bronze=3)
FOOT, BODY, FOOT_H, TALL = 30.0, 24.0, 5.0, 30.0
JOBS = ("award", "fix", "heights", "crowded")

_old_detect, _old_xml = W.VisionAIPort.detect, W.model_xml


def detect(self, rgb):
    w, out = self.w, []
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    hue = hsv[..., 0].astype(int)
    hue = np.where(hue > 150, hue - 180, hue)
    for c, name in enumerate(W.CLASSES):
        lo, hi = HUES[name]
        mask = ((hue >= lo) & (hue <= hi) & (hsv[..., 1] > 95) & (hsv[..., 2] > 22)).astype(np.uint8)
        n, _, st, _ = cv2.connectedComponentsWithStats(mask)
        for k in range(1, n):
            x, y, bw, bh, area = st[k]
            if area < 60*W.VAI_K**2 or w.rng.random() < w.err.miss:
                continue
            x1, y1, x2, y2 = np.clip(np.array([x, y, x + bw, y + bh]) + w.rng.normal(0, w.err.jitter, 4), 0, [W.VAI_W, W.VAI_H, W.VAI_W, W.VAI_H])
            out.append([round((x1 + x2)/2), round((y1 + y2)/2), round(x2 - x1), round(y2 - y1), int(np.clip(88 + w.rng.normal(0, 4), 50, 99)), c])
    return out


def xml(blocks, err):
    s = _old_xml(blocks, err)
    for k, b in enumerate(blocks):                                         # a block becomes a trophy: foot, square body, and a cup for looks
        if b.get("kind") != "trophy":
            continue
        i = s.index(f'<geom name="block{k}" ')
        j = s.index("/>", i) + 2
        r, g, bl = W.COLORS[b["color"]]
        mat = f'rgba="{r} {g} {bl} 1" friction="{err.friction:.3f} 0.005 0.0001" condim="4" contype="1" conaffinity="3" solref="0.004 1" solimp="0.95 0.99 0.0005"'
        h, f, fh, bd = TALL/2000, FOOT/2000, FOOT_H/2000, BODY/2000
        body_h = (TALL - FOOT_H)/2000
        s = s[:i] + (f'<geom name="block{k}" type="box" size="{f} {f} {fh}" pos="0 0 {fh - h:.5f}" mass="0.0056" {mat}/>'
                     f'<geom name="block{k}body" type="box" size="{bd} {bd} {body_h}" pos="0 0 {h - body_h:.5f}" mass="0.0221" {mat}/>'
                     f'<geom type="cylinder" size="0.0085 0.0008" pos="0 0 {h + 0.0004:.5f}" rgba="{r*0.75} {g*0.75} {bl*0.75} 1" contype="0" conaffinity="0" mass="0"/>') + s[j:]
    steps = "".join(f'<geom name="step{r}" type="box" size="0.022 0.023 {STEP_MM[r]/2000}" pos="{SPOT[r][0]/1000} {SPOT[r][1]/1000} {STEP_MM[r]/2000}" '
                    f'rgba="0.88 0.88 0.86 1" friction="0.4 0.005 0.0001" contype="1" conaffinity="1"/>' for r in STEP_MM)
    return s.replace("</worldbody>", steps + "\n  </worldbody>", 1)


W.VisionAIPort.detect, W.model_xml = detect, xml


class Master(Builder):
    """Adds the podium: known steps, gripping on a step, and placing by feel."""
    script_first, take_script = False, True
    glide = False                                                          # the A010 learned the bare table WITH the podium on it: it cannot
                                                                           # see the steps, so moves keep the old way (fold up, turn, come down)
    feel = near = shape = None                                             # shape: set it when all the things have this one
    looks = 4                                                              # pictures from each side (10 when calibrated)
    FLAT = 2.2                                                             # a fallen trophy is 27 mm tall instead of 30 (lesson 21; it was 4.5)
    spot = dict(SPOT)                                                      # where the steps are believed to be (find_podium measures it)
    bare_table = False

    @property
    def solid(self):
        return [] if self.bare_table else [(x - 23, x + 23, y - 24, y + 24, STEP_MM[r] + 1) for r, (x, y) in self.spot.items()]

    def clear_of_base(self, p, z):
        """Scripted grabs obey the same shield: not into the base, not into the podium."""
        turn = p["yaw"] - p["wrist_roll"]
        set_pose(self.wrist.m, self.wrist.d, np.radians([p[j] for j in P.JOINT_ORDER[:5]] + [0]))
        t = self.wrist.d.site_xpos[S.site_id(self.wrist.m)]*1000
        from skill_run import BASE, fingers_hit
        return not fingers_hit((t[0], t[1], z), turn, jaw_for(BODY + self.room), [BASE] + self.solid)

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.stuck, self.tall_of = {}, {}
        self.script_missed = {}
        self.learned_missed, self.known, self.counts = {}, {}, dict(learned=0, script=0, moves=0)

    def step_of(self, x, y):
        for r, (sx, sy) in self.spot.items():
            if abs(x - sx) < 24 and abs(y - sy) < 24:
                return r
        return 0

    def find_podium(self):
        """Where did the hand that put it there leave the podium? Measured in the A010's picture of the empty podium: three steps of known
        size. The A010's map is in the arm's own frame (calibration), so even a wrong yaw zero does not matter."""
        e = self.depth
        z = e.ref*e.cos if e.radial else e.ref
        n = len(z)
        v, u = np.mgrid[0:n, 0:n]
        ok = np.isfinite(z) & (u > 8) & (u < n - 9) & (v > 8) & (v < n - 9)
        for _ in range(12):                                                # the table: a plane through most of the picture
            A = np.stack([np.ones(ok.sum()), u[ok], v[ok]], 1)
            k = np.linalg.lstsq(A, z[ok], rcond=None)[0]
            h = k[0] + k[1]*u + k[2]*v - z
            ok = np.isfinite(z) & (np.abs(h) < 4) & (u > 8) & (u < n - 9) & (v > 8) & (v < n - 9)
        h = np.where(np.isfinite(h), h, 0.0)
        t = 429.0 - np.clip(h, 0, 30)
        x, y = 120 + e.ray[..., 0]*t, e.ray[..., 1]*t
        if hasattr(self, "map2"):
            a = self.map2.a
            x, y = a[0, 0]*x + a[0, 1]*y + a[0, 2], a[1, 0]*x + a[1, 1]*y + a[1, 2]
        box = (np.abs(x - 120) < 48) & (np.abs(y) < 95)
        x, y, h = x[box], y[box], h[box]
        soft = lambda d: 1/(1 + np.exp(-np.clip(d/1.3, -30, 30)))

        def model(p):
            c, s_ = math.cos(math.radians(p[2])), math.sin(math.radians(p[2]))
            X, Y = x - 120 - p[0], y - p[1]
            X, Y = c*X + s_*Y, -s_*X + c*Y
            out = np.zeros(len(x))
            for r, (sx, sy) in SPOT.items():
                out = np.maximum(out, STEP_MM[r]*soft(22 - np.abs(X - sx + 120))*soft(23 - np.abs(Y - sy)))
            return out
        from scipy.optimize import least_squares
        best = None
        for dx in (-7, 0, 7):
            for dy in (-7, 0, 7):
                q = least_squares(lambda p: model(p) - h, [dx, dy, 0.0], x_scale=[3, 3, 3], loss="soft_l1", f_scale=3.0)
                if best is None or q.cost < best.cost:
                    best = q
        dx, dy, turn = best.x
        off = float(np.sqrt(np.mean((model(best.x) - h)**2)))
        if off > 4.5 or math.hypot(dx, dy) > 16 or abs(turn) > 12:
            self.log(f"   the podium is not where it should be ({dx:.0f}, {dy:.0f} mm, {turn:.0f} degrees): put it in its place again")
            return False
        c, s_ = math.cos(math.radians(turn)), math.sin(math.radians(turn))
        self.spot = {r: (120 + dx + c*(sx - 120) - s_*sy, dy + s_*(sx - 120) + c*sy) for r, (sx, sy) in SPOT.items()}
        self.log(f"   the podium stands {dx:+.1f}, {dy:+.1f} mm off and {turn:+.1f} degrees turned: using that")
        return True

    def lies(self, c, h):
        """Lying down, a trophy is 27 mm tall instead of 30. (Leaning on something it is taller.)"""
        d = h - self.tall_of.get(c, TALL)
        return d < -self.FLAT or d > self.FLAT + 1.8

    def scan(self, n=8):
        """Everything the A010 sees now: on the table, and on each step (position corrected for the step's height)."""
        self.park()
        found = self.depth.blocks(n)[0]
        table, steps = [], {}
        for b in found:
            x = 120 + (b["x"] - 120)
            for r, (sx, sy) in self.spot.items():
                f = (429 - b["h"] - STEP_MM[r])/(429 - b["h"])
                px, py = 120 + (b["x"] - 120)*f, b["y"]*f
                if abs(px - sx) < 22 and abs(py - sy) < 22:
                    steps[r] = dict(b, x=px, y=py, z0=STEP_MM[r])
                    break
            else:
                table.append(dict(b, z0=0.0))
        self.seen_blocks = table
        return table, steps

    def identify(self, b, cls=None):
        """Color and exact place of something, on the table or on a step. If the exact place cannot be worked out, the A010's place is kept."""
        pose = self.aim(dict(b, h=b["z0"] + b["h"], w=min(b["w"], 30.0)), wide=True)
        if not pose:
            raise Trouble("cannot get above it to look")
        self.over(dict(pose, gripper=25))
        views, near = [], (b["x"], b["y"])
        for roll in (0, 25, -25):
            self.move_joints(dict(pose, gripper=25, wrist_roll=roll))
            v = self.wrist.one_view(cls, self.wrist.pose(self.angles()), near, b["z0"] + b["h"], self.looks)
            if v:
                cls = v["cls"]
                views.append(v)
        if not views:
            raise Trouble("the wrist camera does not see it")
        out = dict(b, cls=views[0]["cls"], color=W.CLASSES[views[0]["cls"]], yaw=0.0, exact=False)
        if len(views) >= 2:
            self.wrist.z0 = b["z0"]
            if self.shape:
                from calib import fit_flat
                got = fit_flat(views, b, self.shape, b["z0"], self if hasattr(self, "cal") else None)
            else:
                got = self.wrist.fit(views, dict(b, w=min(b["w"], 30.0)), b["z0"] + b["h"])
            self.wrist.z0 = 0.0
            if got["rms"] < 6 and math.hypot(got["x"] - b["x"], got["y"] - b["y"]) < 16:
                out.update(x=got["x"], y=got["y"], yaw=got["yaw"], w=got["w"], exact=True)
        return out

    known = {}

    def survey(self, n=8):
        """{color: thing}. Things that stand where they stood before are not looked at again."""
        table, steps = self.scan(n)
        items = [dict(b, step=r) for r, b in steps.items()] + [dict(b, step=0) for b in table]
        out, strange = {}, []
        for b in items:
            c = next((c for c, k in self.known.items() if c not in out and math.hypot(k["x"] - b["x"], k["y"] - b["y"]) < 15 and k["step"] == b["step"]), None)
            if c:
                out[c] = dict(b, color=c, cls=W.CLASSES.index(c), yaw=self.known[c].get("yaw", 0.0), exact=False)
            else:
                strange.append(b)
        left = [c for c in W.CLASSES if c not in out]
        if len(strange) == 1 and len(left) == 1 and len(out) == 2:          # only one thing and one color are left over
            out[left[0]] = dict(strange[0], color=left[0], cls=W.CLASSES.index(left[0]), yaw=0.0, exact=False)
        else:
            for b in strange:
                try:
                    t = self.identify(b)
                except Trouble as e:
                    self.log(f"   at ({b['x']:.0f}, {b['y']:.0f}): {e}")
                    continue
                if t["color"] in out:                                        # two things of one color cannot be: forget both and look again
                    self.log(f"   two things look {t['color']}")
                    self.known = {c: k for c, k in self.known.items() if c != t["color"]}
                out[t["color"]] = t
            left = [c for c in W.CLASSES if c not in out]
            rest = [b for b in strange if all(math.hypot(b["x"] - t["x"], b["y"] - t["y"]) > 16 for t in out.values())]
            if len(left) == 1 and len(rest) == 1:
                out[left[0]] = dict(rest[0], color=left[0], cls=W.CLASSES.index(left[0]), yaw=0.0, exact=False)
        self.known = {c: dict(x=t["x"], y=t["y"], step=t["step"], yaw=t["yaw"]) for c, t in out.items()}
        self.log("   sees: " + ", ".join(f"{c} on {'step ' + str(t['step']) if t['step'] else 'the table'}" for c, t in out.items()))
        return out

    # ------------------------------------------------ taking and putting
    def side_pose(self, x, y, z, outward):
        """Straight down, jaws closing along x, with the camera facing `outward` (+1 = +y, -1 = -y, 0 = whichever the roll allows)."""
        p = self.pose_for(x, y, z, 90)
        if p is None:
            return None
        best = None
        for face in ((90, -90) if outward == 0 else (90*outward,)):
            roll = p["yaw"] - face
            if abs(roll) <= 95 and (best is None or abs(roll) < abs(best)):
                best = roll
        if best is None:
            return None
        p["wrist_roll"] = best
        return p

    def straight(self, x, y, z0, z1, outward, jaw):
        """Straight up or down in small pieces, so that nothing is dragged sideways."""
        n = max(1, int(abs(z1 - z0)/7))
        for k in range(1, n + 1):
            p = self.side_pose(x, y, z0 + (z1 - z0)*k/n, outward)
            if not p:
                raise Trouble("the straight path is out of reach")
            self.go(dict(p, gripper=jaw), 0.45)

    def clear_height(self, x, y, low, outward):
        """As high as the wrist allows there, up to what clears the trophy (tips 13 mm below the tip point)."""
        for z in np.arange(low + 38, low + 6, -1.0):
            if self.side_pose(x, y, z, outward):
                return float(z)
        raise Trouble("cannot get above it")

    def precise(self, t):
        """A close look just before grabbing. Keeps the rough place if that is the best there is."""
        if t.get("exact"):
            return t
        try:
            k = self.identify(t, t["cls"])
            return dict(t, x=k["x"], y=k["y"], yaw=k["yaw"], exact=k["exact"])
        except Trouble:
            return t

    def take(self, t):
        """Pick it up from the table (learned, if allowed) or from a step (by its known place)."""
        if t["step"]:
            g = t["z0"] + 22.0
            out = {1: 0, 2: 1, 3: -1}[t["step"]]
            top = self.clear_height(t["x"], t["y"], g, out)
            above, jaw = self.side_pose(t["x"], t["y"], top, out), min(32.0, jaw_for(BODY + 14))
            if not self.side_pose(t["x"], t["y"], g, out):
                raise Trouble("cannot reach it on the step")
            self.over(dict(above, gripper=jaw))
            self.straight(t["x"], t["y"], top, g, out, jaw)
            self.jaw(max(0.0, jaw_for(BODY) - 4.0), 0.6)
            self.w.run(0.2)
            self.ease_grip()
            self.payload = 0.028
            self.straight(t["x"], t["y"], g, top, out, self.goal["gripper"])
            self.in_hand = 0.0
            if not self.holding():
                self.payload = 0.0
                raise Trouble("the gripper closed on nothing on the step")
            return
        others = [(o["x"], o["y"]) for o in getattr(self, "seen_blocks", []) if math.hypot(o["x"] - t["x"], o["y"] - t["y"]) > 17]
        others += [self.spot[2], self.spot[3]]                                       # the podium is a neighbor too
        others = sorted(others, key=lambda o: math.hypot(o[0] - t["x"], o[1] - t["y"]))[:2]
        others = [o for o in others if math.hypot(o[0] - t["x"], o[1] - t["y"]) < 90]
        learned = self.near and not (self.learned_missed.get(t["color"], 0) and t.get("exact"))
        if self.near and self.script_first:                                # calibrated: the script is more exact. The skill is for what it cannot do
            learned = not self.take_script or not t.get("exact") or self.script_missed.get(t["color"], 0) % 2 == 1
            if not learned:
                try:
                    self.lifted = 0.0
                    self.grab(dict(t, w=t.get("w", BODY) if 20 < t.get("w", BODY) < 34 else BODY), pitches=(90,))
                    self.counts["script"] += 1
                    self.script_missed[t["color"]] = 0
                    return
                except Trouble as e:
                    if "cannot reach" not in str(e):
                        self.counts["script"] += 1
                        self.script_missed[t["color"]] = self.script_missed.get(t["color"], 0) + 1
                        raise
                    learned = True
                    if t["h"] > 23.5:                                          # so close to the podium that the fingers would hit it: grip it higher
                        self.lifted = min(11.0, t["h"] - 14.0)
                        try:
                            self.grab(dict(t, w=t.get("w", BODY) if 20 < t.get("w", BODY) < 34 else BODY), pitches=(90,))
                            self.counts["script"] += 1
                            self.log("   gripped higher than usual, to clear the podium")
                            return
                        except Trouble as e2:
                            self.lifted = 0.0
                            if "cannot reach" not in str(e2):
                                raise
                    self.log("   the script cannot reach it: the learned skill tries")
            else:
                self.script_missed[t["color"]] = 0
        if learned:
            self.counts["learned"] += 1
            try:
                got = self.near.grab(t, W.CLASSES.index(t["color"]), others)
            except Trouble:
                got = False
                self.up()
            if not got:
                self.learned_missed[t["color"]] = self.learned_missed.get(t["color"], 0) + 1
                raise Trouble("the learned grab did not get it")
            tip, turn = self.near.where()
            c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
            self.in_hand = float(np.clip(c*(t["x"] - tip[0]) + s*(t["y"] - tip[1]), -9, 9)) if t.get("exact") else 0.0
        else:
            self.counts["script"] += 1
            self.learned_missed[t["color"]] = 0
            self.seen_blocks = [o for o in self.seen_blocks]
            self.grab(dict(t, w=t.get("w", BODY) if 20 < t.get("w", BODY) < 34 else BODY), pitches=(90,))

    def set_on(self, x, y, base, outward):
        """Put what is held down at (x, y) on a surface about `base` mm high. With the learned skill, the last bit is by feel."""
        keep = self.goal["gripper"]
        p0 = self.side_pose(x, y, base + 30, outward) or self.side_pose(x, y, base + 24, outward)
        if p0 and self.in_hand:
            face = math.radians(p0["yaw"] - p0["wrist_roll"])
            x, y = x - math.cos(face)*self.in_hand, y - math.sin(face)*self.in_hand
        touch = base + 21.0 + 0.5 + self.lifted                                          # where the tip should be when it touches
        top = self.clear_height(x, y, touch, outward)
        above = self.side_pose(x, y, top, outward)
        if not self.side_pose(x, y, touch - 3, outward):
            raise Trouble(f"cannot put it at ({x:.0f}, {y:.0f}) height {base:.0f}")
        self.over(dict(above, gripper=keep))
        if not self.holding():
            raise Trouble("dropped it on the way")
        if self.feel:
            self.straight(x, y, top, min(top, touch + 13), outward, keep)
            told = self.feel.lower(lambda z: self.side_pose(x, y, z, outward), touch)
            self.log(f"   felt the surface after {told:.1f} mm more than expected" if abs(told) > 0.05 else "   felt the surface where expected")
        else:
            self.straight(x, y, top, touch + 1.0, outward, keep)
            if hasattr(self, "exactly") and self.steady.get("fine"):
                self.exactly()
        self.w.run(0.2)
        self.jaw(min(32.0, keep + 13), 0.7)
        self.payload = 0.0
        self.straight(x, y, touch + 1.0, top, outward, self.goal["gripper"])
        self.lifted = 0.0
        self.up()
        self.in_hand = 0.0

    def reset_hand(self):
        self.payload = self.in_hand = self.lifted = 0.0
        self.up()
        self.jaw(25)

    def spare(self, taken):
        """A free place on the table to park a trophy for a moment."""
        for s in ((100.0, 104.0), (100.0, -104.0), (74.0, 126.0), (74.0, -126.0), (126.0, 96.0), (126.0, -96.0)):
            if all(math.hypot(s[0] - t[0], s[1] - t[1]) > 62 for t in taken):
                return s
        raise Trouble("no free place on the table")

    def arrange(self, want, rounds=12):
        """want = {color: step}. Looks, makes one useful move, looks again, until everything is where it belongs."""
        for _ in range(rounds):
            doing = None
            try:
                at = self.survey()
                missing = [c for c in want if c not in at]
                if missing:
                    self.log(f"   cannot find {', '.join(missing)}; looking again")
                    continue
                wrong = [c for c in want if at[c]["step"] != want[c] or
                         math.hypot(at[c]["x"] - self.spot[want[c]][0], at[c]["y"] - self.spot[want[c]][1]) > 11]
                for c in list(wrong):                                      # only "off center" to the coarse A010? look properly first
                    if at[c]["step"] == want[c]:
                        at[c] = self.precise(dict(at[c], exact=False))
                        if at[c]["exact"] and math.hypot(at[c]["x"] - self.spot[want[c]][0], at[c]["y"] - self.spot[want[c]][1]) < 8.5:
                            wrong.remove(c)
                if not wrong:
                    flat = [c for c in want if self.lies(c, at[c]["h"])]
                    if flat and self.FLAT < 4:                             # measure it again, with many more pictures, before saying so
                        at = self.survey(40)
                        flat = [c for c in flat if c in at and self.lies(c, at[c]["h"])]
                    if flat:                                               # right place, wrong height: it is lying down, and this arm cannot stand it up
                        self.log("   lying down? " + ", ".join(f"{c} is {at[c]['h']:.0f} mm tall" for c in flat))
                        return False
                    self.log("   everything is where it belongs")
                    return True
                held = {t["step"]: c for c, t in at.items() if t["step"]}
                self.counts["moves"] += 1
                # lowest step first, so the gripper clears what already stands there; only onto a step that is free or its own
                ready = [c for c in sorted(wrong, key=lambda c: -want[c]) if held.get(want[c]) in (None, c)]
                if ready:
                    c = min(ready, key=lambda k: (self.stuck.get(k, 0)//2, ready.index(k)))      # one is wedged? move a different one first
                    doing = c
                    self.log(f"move {c} to step {want[c]}")
                    r = want[c]
                    self.take(self.precise(at[c]))
                    self.set_on(*self.spot[r], STEP_MM[r], {1: 0, 2: 1, 3: -1}[r])
                    self.known[c] = dict(x=self.spot[r][0], y=self.spot[r][1], step=r)
                else:                                                      # everyone is in someone else's place: park one first
                    c = max(wrong, key=lambda c: STEP_MM.get(at[c]["step"], 0))
                    doing = c
                    s = self.spare([(t["x"], t["y"]) for t in at.values()])
                    self.log(f"all blocked: park {c} at ({s[0]:.0f}, {s[1]:.0f}) for now")
                    self.take(self.precise(at[c]))
                    self.set_on(*s, 0.0, 1 if s[1] > 0 else -1)
                    self.known[c] = dict(x=s[0], y=s[1], step=0)
            except (Trouble, CameraDead) as e:
                self.log(f"   {e}")
                if doing:
                    self.stuck[doing] = self.stuck.get(doing, 0) + 1
                self.reset_hand()
        return False


# ==================================================================== tables to practice on
def scatter(rng, n=3, far=62.0, close=None):
    """Places on the two sides of the table. close: the first two stand this far apart."""
    for _ in range(5000):
        out = []
        for k in range(n):
            if close and k == 1:
                a = rng.uniform(-math.pi, math.pi)
                x, y = out[0][0] + close*math.cos(a), out[0][1] + close*math.sin(a)
            else:
                r, a = rng.uniform(115, 152), rng.choice([-1, 1])*math.radians(rng.uniform(36, 68))   # v4 reach
                x, y = r*math.cos(a), r*math.sin(a)
            out.append((x, y))
        ok = all(113 < math.hypot(x, y) < 154 and x > 58 and abs(y) > 90 for x, y in out)
        for i in range(n):
            for j in range(i):
                d = math.hypot(out[i][0] - out[j][0], out[i][1] - out[j][1])
                ok &= d > (close - 1 if close and (j, i) == (0, 1) else far)
        if ok:
            return out
    raise RuntimeError("no room")


def set_up(job, seed):
    rng = np.random.default_rng(seed + 50000)
    colors = list(W.CLASSES)
    if job == "heights":
        hs = rng.permutation([22.5, 26.5, 30.5]) + rng.uniform(-0.6, 0.6, 3)
        bl = [dict(x=x, y=y, yaw=float(rng.uniform(-45, 45)), w=float(rng.uniform(24, 28)), h=float(h), color=c)
              for (x, y), h, c in zip(scatter(rng), hs, rng.permutation(colors))]
        order = sorted(bl, key=lambda b: -b["h"])
        return bl, {b["color"]: r + 1 for r, b in enumerate(order)}
    if job == "fix":
        perms = [(2, 1, 3), (3, 2, 1), (1, 3, 2), (2, 3, 1), (3, 1, 2)]
        p = perms[int(rng.integers(5))]
        bl = [dict(x=SPOT[s][0] + rng.uniform(-3, 3), y=SPOT[s][1] + rng.uniform(-3, 3), yaw=float(rng.uniform(-8, 8)), w=BODY, h=TALL, color=c, kind="trophy", on=s)
              for c, s in zip(colors, p)]
    else:
        places = scatter(rng, close=float(rng.uniform(46, 58)) if job == "crowded" else None)
        bl = [dict(x=x, y=y, yaw=float(rng.uniform(-45, 45)), w=BODY, h=TALL, color=c, kind="trophy") for (x, y), c in zip(places, rng.permutation(colors))]
    return bl, dict(RANK)


def put_podium(w, dx, dy, deg):
    """A hand puts the podium down, not quite where it should be."""
    c, s_ = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    w.spots = {r: (120 + dx + c*(x - 120) - s_*y, dy + s_*(x - 120) + c*y) for r, (x, y) in SPOT.items()}
    for r, (x, y) in w.spots.items():
        g = w.m.geom(f"step{r}").id
        q = np.zeros(4)
        W.mujoco.mju_mulQuat(q, np.array([math.cos(math.radians(deg)/2), 0, 0, math.sin(math.radians(deg)/2)]), w.m.geom_quat[g].copy())
        w.m.geom_quat[g], w.m.geom_sameframe[g] = q, 0
        z = STEP_MM[r]/2 + (w.table_z(x, y) if hasattr(w, "table_z") else 0.0)
        w.m.geom_pos[g] = [x/1000, y/1000, z/1000]
    W.mujoco.mj_forward(w.m, w.d)


def on_podium(w, x, y):
    """Where something that should stand at (x, y) on the podium really stands."""
    s = getattr(w, "spots", SPOT)
    c, s_ = (s[2][1] - s[3][1])/92, -(s[2][0] - s[3][0])/92
    return s[1][0] + c*(x - 120) - s_*y, s[1][1] + s_*(x - 120) + c*y


def judge_podium(w, want):
    worst, why = 0.0, ""
    SPOT = getattr(w, "spots", globals()["SPOT"])
    for t in w.truth():
        r = want[t["color"]]
        d = math.hypot(t["x"] - SPOT[r][0], t["y"] - SPOT[r][1])
        worst = max(worst, d)
        if not t["upright"]:
            why = f"{t['color']} has fallen over"
        elif abs(t["z"] - t["h"]/2 - STEP_MM[r]) > 2:
            why = f"{t['color']} is not standing on step {r}"
        elif d > 11:
            why = f"{t['color']} is {d:.0f} mm from the middle of its step"
    return not why, dict(off=worst, what=why)


FALLBACK = "grab5_b"                                                      # the learned grab for a calibrated arm


def use_calibrated(arm, job):
    """What a calibrated arm does differently (lesson 21): the script grabs first, the learned grab is for what it cannot reach or missed."""
    import calib
    arm.shape = calib.TROPHY if job != "heights" else None
    arm.steady["fine"], arm.looks, arm.room, arm.skews, arm.script_first = True, 10, 9.0, (6, -6, 12, -12), True
    if arm.near:
        arm.near, arm.feel = Near(arm, FALLBACK), None


def run_job(job, seed, level=1.0, log=print, on_world=None, skills=("grab3_a", "place"), cal=False, real=None, hand=None):
    """real = dict(V=6.0, P=5, amps=real_servo.LIMITS, more=1.0): XGO's servos instead of ideal ones. cal = True, or a saved calibration."""
    blocks, want = set_up(job, seed)
    rng = np.random.default_rng(seed + 60000)
    if real is not None:
        import real_servo
        w = real_servo.RealWorld(blocks, seed, level, bool(rng.integers(2)), **real)
        for k in range(len(blocks)):
            w.nudge(k, 600, 0)
    else:
        w = make(blocks, seed, level, bool(rng.integers(2)))
    if hand:                                                               # (mm, mm, degrees): the podium was put there by hand
        put_podium(w, *hand)
        for b in blocks:
            if b.get("on"):
                b["x"], b["y"] = on_podium(w, b["x"], b["y"])
    for k, b in enumerate(blocks):
        if b.get("on"):
            w.d.qpos[w.m.joint(f"block{k}_free").qposadr[0] + 2] += STEP_MM[b["on"]]/1000
    if on_world:
        on_world(w)
    arm = Master(w, log)
    if (real is not None or cal) and not hasattr(arm, "steady"):
        import steady
        steady.steady(arm)
    if skills:
        arm.near, arm.feel = skills[0] and Near(arm, skills[0]), skills[1] and Feel(arm, skills[1])
    arm.start()
    if isinstance(cal, str):                                               # this arm was calibrated before: use what was saved
        import calib
        calib.load(arm, cal)
        use_calibrated(arm, job)
    elif cal:                                                              # bare table, one trophy: the arm calibrates itself (lesson 21)
        import calib
        calib.attach(arm)
        high, okay = (lambda x, y: getattr(w, "table_z", lambda x, y: 0.0)(x, y) + 0.4), False
        steps = [g for g in range(w.m.ngeom) if w.m.geom(g).name.startswith("step")]
        for g in steps:
            w.m.geom_pos[g][2] -= 0.2
        arm.bare_table = True
        b, a, v = blocks[0], w.m.joint("block0_free").qposadr[0], w.m.joint("block0_free").dofadr[0]
        keep, at = w.d.qpos[a:a+7].copy(), calib.SPOTS[0]
        shape = calib.TROPHY if b.get("kind") == "trophy" else [(b["w"], 0.0, b["h"])]
        arm.learn_table()
        turn = float(rng.uniform(-0.3, 0.3))
        w.d.qpos[a:a+7] = [(at[0] + rng.uniform(-6, 6))/1000, (at[1] + rng.uniform(-6, 6))/1000, (b["h"]/2 + 0.2 + high(*at))/1000, math.cos(turn), 0, 0, math.sin(turn)]
        w.d.qvel[v:v+6] = 0
        w.run(0.4)
        try:
            calib.full(arm, at, W.CLASSES.index(b["color"]), shape, log=log)
            okay = True
        except (Trouble, CameraDead) as e:
            log(f"   NOT calibrated: {e}")
            arm.reset_hand()
        w.d.qpos[a:a+7] = keep
        w.d.qvel[v:v+6] = 0
        for g in steps:
            w.m.geom_pos[g][2] += 0.2
        arm.bare_table = False
        w.run(0.1)
        if okay:                                                           # (if it failed, the arm stays as it was: careful and wide)
            use_calibrated(arm, job)
    for k, b in enumerate(blocks):                                         # the blocks wait in the air beside the table while it learns the empty podium
        w.d.qvel[w.m.joint(f"block{k}_free").dofadr[0]:w.m.joint(f"block{k}_free").dofadr[0] + 6] = 0
    arm.learn_table()
    if arm.script_first and not arm.find_podium():
        return dict(job=job, seed=seed, claim=False, good=False, t=w.t, low=w.lowest_pad_mm, off=0.0, what="the podium was not in its place", **arm.counts), w
    for k, b in enumerate(blocks):
        a = w.m.joint(f"block{k}_free").qposadr[0]
        z = b["h"]/2 + STEP_MM.get(b.get("on"), 0) + 0.3 + getattr(w, "table_z", lambda x, y: 0.0)(b["x"], b["y"])
        yaw = math.radians(b["yaw"])/2
        w.d.qpos[a:a+7] = [b["x"]/1000, b["y"]/1000, z/1000, math.cos(yaw), 0, 0, math.sin(yaw)]
        w.d.qvel[w.m.joint(f"block{k}_free").dofadr[0]:w.m.joint(f"block{k}_free").dofadr[0] + 6] = 0
    w.run(0.4)
    log(f"job: {job}. The goal: " + ", ".join(f"{c} on step {r}" for c, r in sorted(want.items(), key=lambda k: k[1])))
    if job == "heights":                                                   # nobody tells it the order: it has to measure
        seen = arm.survey(40)                                              # 4 seconds of pictures: the order hangs on 4 mm
        order = sorted(seen, key=lambda c: -seen[c]["h"])
        log("   measured: " + ", ".join(f"{c} {seen[c]['h']:.0f} mm" for c in order))
        goal = {c: r + 1 for r, c in enumerate(order)}
        arm.tall_of = {c: seen[c]["h"] for c in order}
        claim = len(order) == 3 and arm.arrange(goal)
    else:
        claim = arm.arrange(want)
    arm.up()
    w.run(0.4)
    good, info = judge_podium(w, want)
    return dict(job=job, seed=seed, claim=bool(claim), good=good, t=w.t, low=w.lowest_pad_mm, **arm.counts, **info), w


if __name__ == "__main__":
    job = next((a for a in sys.argv[1:] if a in JOBS), None) or sys.exit(__doc__)
    seed = next((int(a) for a in sys.argv[1:] if a.isdigit()), 5)
    hook, video = None, None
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
        video = cv2.VideoWriter(os.path.join(HERE, f"podium_{job}.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 30, (640, 480))

        def hook(w):
            w.on_step = lambda world: video.write(drive.overview(world)) if world.n % 320 == 0 else None
    r, w = run_job(job, seed, on_world=hook, skills=None if "script" in sys.argv else ("grab3_a", "place"))
    if video:
        for _ in range(45):
            video.write(drive.overview(w))
        video.release()
        cv2.imwrite(os.path.join(HERE, f"podium_{job}.png"), drive.overview(w, 960, 720))
        print(f"saved podium_{job}.mp4 and .png")
    print("\nthe truth:", "GOOD" if r["good"] else "FAILED", {k: round(float(v), 1) if isinstance(v, float) else v for k, v in r.items() if k not in ("job", "seed", "good")})
