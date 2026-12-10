"""The controller's eyes: turns A010 frames and Vision AI boxes into block positions.

Uses the software guide's own readers (a010.py and vision_ai.py), and only what a real controller knows:
where the cameras are SUPPOSED to be, and the angles the servos report.
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "arm", "software-guide", "snippets"))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "software-guide", "snippets"))   # inside the repo
from world import (A010_FOV, A010_N, CLASSES, LIFT_M, VAI_FOVY, VAI_W, VAI_H, CX, CY, S, mujoco, np, set_pose)
import warnings

import a010 as a010_reader
import cv2
import vision_ai
from scipy.optimize import least_squares

LENS = np.array([120.0, 0.0, 429.0])                      # A010 lens, mm from the arm's axis and the table


class CameraDead(Exception):
    pass


class Guard:
    """The guide's readers wait forever for a camera that says nothing or sends rubbish. This gives up instead."""
    def __init__(self, port, name, most):
        self.port, self.name, self.most, self.used = port, name, most, 0

    def fresh(self):
        self.used = 0

    def _count(self, n):
        self.used += n
        if self.used > self.most:
            raise CameraDead(f"the {self.name} sends nothing usable")

    def read(self, n):
        out = self.port.read(n)
        self._count(len(out) or 10_000)                   # an empty read (nothing came for a second) counts for a lot
        return out

    def readline(self):
        self._count(1)
        return self.port.readline()

    def write(self, data):
        self.port.write(data)

    def reset_input_buffer(self):
        self.port.reset_input_buffer()

    def __getattr__(self, name):
        return getattr(self.port, name)


class DepthEye:
    def __init__(self, port, log=print):
        self.cam = a010_reader.A010(None, ser=Guard(port, "A010", 60_000))
        self.port, self.unit = port, 3
        self.set_unit(3)                                  # the guide's reader asks for UNIT=0, which is too coarse here
        self.ref, self.radial, self.log = None, False, log
        n, (fh, fv) = A010_N, A010_FOV
        u = ((np.arange(n) + 0.5)/n*2 - 1)*math.tan(math.radians(fh/2))
        v = ((np.arange(n) + 0.5)/n*2 - 1)*math.tan(math.radians(fv/2))
        self.ray = np.stack([np.broadcast_to(-v[:, None], (n, n)), np.broadcast_to(-u[None, :], (n, n)), -np.ones((n, n))], -1)
        self.cos = 1/np.linalg.norm(self.ray, axis=2)

    def set_unit(self, u):
        self.unit = u
        self.port.write(f"AT+UNIT={u}\r".encode())
        self.cam.ser.reset_input_buffer()

    def frames(self, n):
        got = []
        for _ in range(n):
            self.cam.ser.fresh()
            got.append(self.cam.read_frame())
        f = np.array(got).astype(float)
        f[f == 255] = np.nan
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")               # pixels with no reading at all stay empty
            return np.nanmean(f, axis=0)*self.unit

    def learn_table(self, n=16):
        """Picture of the bare table. Also finds out whether this sensor measures straight down or along each ray."""
        self.set_unit(3)                                  # 3 mm steps reach 765 mm: enough even for slanted rays to the corners
        self.ref = self.frames(n)
        c = np.nanmedian(self.ref[45:55, 45:55])
        corner = np.nanmedian(np.concatenate([self.ref[:8, :8].ravel(), self.ref[:8, -8:].ravel(),
                                              self.ref[-8:, :8].ravel(), self.ref[-8:, -8:].ravel()]))
        self.radial = bool(corner - c > 70)
        if not self.radial:                               # straight down: 510 mm is enough, so use the finer 2 mm steps
            self.set_unit(2)
            self.ref = self.frames(n)
        self.log(f"A010: bare table {c:.0f} mm away, corners {corner - c:+.0f} mm: it measures {'along each ray' if self.radial else 'straight down'}, so UNIT={self.unit}")

    def heights(self, n=8):
        h = self.ref - self.frames(n)
        return np.nan_to_num(h*self.cos if self.radial else h, nan=0.0)

    def blocks(self, n=8, floor=8.0):
        """[(x, y, height, rough width, pixels)] of everything standing on the table, mm."""
        h = self.heights(n)
        smooth = cv2.GaussianBlur(h.astype(np.float32), (3, 3), 0)
        mask = (smooth > floor).astype(np.uint8)
        t = LENS[2] - h[mask > 0]                         # everything standing up, big or small (the arm keeps clear of it when it moves)
        self.tall = np.c_[LENS[:2] + self.ray[..., :2][mask > 0]*t[:, None], h[mask > 0]]
        self.looks = getattr(self, "looks", 0) + 1
        count, lab, st, _ = cv2.connectedComponentsWithStats(mask)
        out = []
        blobs = []
        for k in range(1, count):                         # two blocks close together can look like one: cut again at half height
            whole = lab == k
            n2, lab2, st2, _ = cv2.connectedComponentsWithStats((whole & (h > 0.55*np.percentile(h[whole], 85))).astype(np.uint8), connectivity=4)
            parts = [j for j in range(1, n2) if st2[j][4] >= 6]
            blobs += [(lab2 == j, st2[j]) for j in parts] if len(parts) > 1 else [(whole, st[k])]
        for m, (x0, y0, w, hh, area) in blobs:
            if area < 6 or area > 260 or x0 == 0 or y0 == 0 or x0 + w == A010_N or y0 + hh == A010_N:
                continue                                  # specks, the mast, the arm, or cut off by the edge
            vals = np.sort(h[m])
            top = float(np.median(vals[len(vals)//2:]))
            sel = m & (h >= 0.5*top)
            t = LENS[2] - top
            pts = LENS[:2] + self.ray[..., :2][sel]*t
            xy = pts.mean(axis=0)
            size = math.sqrt(sel.sum()*(2*t*math.tan(math.radians(35))/A010_N)*(2*t*math.tan(math.radians(30))/A010_N))
            r = math.hypot(*xy)
            if not 70 < r < 330 or (-130 < xy[0] < 45 and abs(xy[1]) < 105):
                continue                                  # out of reach, or on the arm's own base
            out.append(dict(x=float(xy[0]), y=float(xy[1]), h=top, w=size, pixels=int(m.sum())))
        return out, h


class WristEye:
    F = VAI_H/2/math.tan(math.radians(VAI_FOVY/2))

    def __init__(self, port, log=print):
        self.cam, self.log = vision_ai.VisionAI(None, ser=Guard(port, "Vision AI", 40)), log
        self.m = S.load(payload=0.0)
        self.d = mujoco.MjData(self.m)
        self.cid = self.m.camera("wrist_cam").id
        self.z0 = 0.0                                     # bottom of the block being looked at (above 0 when it is on a stack)

    def pose(self, joints_deg):
        """Where the camera should be, from the angles the servos report."""
        set_pose(self.m, self.d, np.radians(joints_deg))
        return self.d.cam_xpos[self.cid]*1000 + [0, 0, LIFT_M*1000], self.d.cam_xmat[self.cid].reshape(3, 3).copy()

    def look(self, n=3, image=False):
        """n pictures. Returns [[(cx, cy, w, h, score, class)...]...] and the last JPEG."""
        self.cam.ser.fresh()
        self.cam.start(with_image=image)
        out, jpg = [], None
        for data in self.cam.events():
            out.append(vision_ai.boxes(data))
            jpg = vision_ai.jpeg(data) or jpg
            if len(out) >= n:
                break
        self.cam.stop()
        return out, jpg

    def project(self, pts, pose):
        c, R = pose
        p = (np.atleast_2d(pts) - c) @ R
        z = np.maximum(-p[:, 2], 1.0)
        return np.stack([CX + self.F*p[:, 0]/z, CY - self.F*p[:, 1]/z], 1)

    def turn_of(self, jpg, box, at, pose):
        """The block's turn on the table (degrees, -45..45) from its outline in one picture, or None.
        A box alone cannot tell a block turned +20 from one turned -20 (both give the same box); the outline can.
        jpg: the frame (look(image=True)); box: (cx, cy, w, h, ...) of the block; at: (x, y, top) of the block, mm."""
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR) if jpg else None
        cx, cy, w, h = box[:4]
        self.why = "edge"                                 # why the last turn_of gave None (Skill.grab logs it)
        if img is None or cx - w/2 < 2 or cy - h/2 < 2 or cx + w/2 > VAI_W - 2 or cy + h/2 > VAI_H - 2:
            return None                                   # cut off by the edge of the picture: the outline is not all there
        x0, y0 = max(int(cx - w/2 - 6), 0), max(int(cy - h/2 - 6), 0)
        hsv = cv2.cvtColor(img[y0:int(cy + h/2 + 6), x0:int(cx + w/2 + 6)], cv2.COLOR_BGR2HSV)
        m = ((hsv[..., 1] > 110) & (hsv[..., 2] > 40)).astype(np.uint8)    # the blocks are strongly coloured, the table is not
        n, lab, st, _ = cv2.connectedComponentsWithStats(m)
        self.why = "no outline"
        if n < 2 or st[1:, 4].max() < 30:
            return None
        self.why = None
        ys, xs = np.nonzero(lab == 1 + np.argmax(st[1:, 4]))
        ang = cv2.minAreaRect(np.c_[xs + x0, ys + y0].astype(np.float32))[2]
        ts = np.arange(-45, 45, 0.5)                      # which turn on the table shows its edges at that angle in the picture?
        c = np.asarray(at, float)
        uv0 = self.project(c[None], pose)[0]
        uv = self.project(c + 10*np.c_[np.cos(np.radians(ts)), np.sin(np.radians(ts)), np.zeros_like(ts)], pose)
        a = np.degrees(np.arctan2(uv[:, 1] - uv0[1], uv[:, 0] - uv0[0]))
        return float(ts[np.argmin(np.abs((a - ang + 45) % 90 - 45))])

    def blob(self, jpg, box):
        """Pixels (x, y) of the strongly coloured patch inside the box, or None (same test as turn_of)."""
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR) if jpg else None
        cx, cy, w, h = box[:4]
        if img is None or cx - w/2 < 2 or cy - h/2 < 2 or cx + w/2 > VAI_W - 2 or cy + h/2 > VAI_H - 2:
            return None
        x0, y0 = max(int(cx - w/2 - 6), 0), max(int(cy - h/2 - 6), 0)
        hsv = cv2.cvtColor(img[y0:int(cy + h/2 + 6), x0:int(cx + w/2 + 6)], cv2.COLOR_BGR2HSV)
        m = ((hsv[..., 1] > 110) & (hsv[..., 2] > 40)).astype(np.uint8)
        n, lab, st, _ = cv2.connectedComponentsWithStats(m)
        if n < 2 or st[1:, 4].max() < 30:
            return None
        ys, xs = np.nonzero(lab == 1 + np.argmax(st[1:, 4]))
        return np.c_[xs + x0, ys + y0]

    def center_of(self, jpg, box, at, yaw, pose):
        """Where the block stands (x, y, mm) and how wide it is, from its outline in one picture: the block (a square of
        side w turned yaw, from the floor z0 up to at[2]) is moved until its projected silhouette covers the coloured patch best.
        The box's centre is not the block's centre: the camera looks at it from one side, and sees one side face more."""
        pts = self.blob(jpg, box)
        if pts is None:
            return None
        lo = pts.min(0) - 8
        size = tuple(int(v) for v in pts.max(0) - lo + 9)
        seen = np.zeros(size[::-1], np.uint8)
        seen[pts[:, 1] - lo[1], pts[:, 0] - lo[0]] = 1
        a = math.radians(yaw)
        c, s = math.cos(a), math.sin(a)

        def miss(p):
            x, y, w = p
            corners = [(x + c*i*w/2 - s*j*w/2, y + s*i*w/2 + c*j*w/2, z) for i in (-1, 1) for j in (-1, 1) for z in (self.z0, at[2])]
            uv = self.project(corners, pose) - lo
            hull = cv2.convexHull(np.round(uv*4).astype(np.int32))
            pred = np.zeros_like(seen)
            cv2.fillConvexPoly(pred, hull, 1, lineType=cv2.LINE_8, shift=2)
            both = (pred & seen).sum()
            return 1.0 - both/max((pred | seen).sum(), 1)

        from scipy.optimize import minimize
        best = None
        for w0 in (24.0, 30.0):
            r = minimize(miss, [at[0], at[1], w0], method="Nelder-Mead", options=dict(xatol=0.1, fatol=1e-4, initial_simplex=[
                [at[0] - 3, at[1] - 3, w0 - 3], [at[0] + 3, at[1] - 3, w0], [at[0], at[1] + 3, w0], [at[0], at[1], w0 + 3]]))
            if best is None or r.fun < best.fun:
                best = r
        if best.fun > 0.25:
            return None                                   # the outline does not look like one block
        return dict(x=float(best.x[0]), y=float(best.x[1]), w=float(best.x[2]), fit=float(1 - best.fun))

    def box_of(self, x, y, yaw, w, h, pose):
        """The box a block at (x, y) should show: the corners of the block, projected."""
        a = math.radians(yaw)
        c, s = math.cos(a), math.sin(a)
        pts = [(x + c*i*w/2 - s*j*w/2, y + s*i*w/2 + c*j*w/2, z) for i in (-1, 1) for j in (-1, 1) for z in (self.z0, h)]
        uv = self.project(pts, pose)
        return np.array([uv[:, 0].min(), uv[:, 1].min(), uv[:, 0].max(), uv[:, 1].max()])

    def one_view(self, cls, pose, near, h, n=4, reach=60):
        """The median box of class cls (any class if None) closest to where the block should appear."""
        frames, _ = self.look(n)
        want = self.project([(near[0], near[1], h/2)], pose)[0]
        got = []
        for bs in frames:
            bs = [b for b in bs if cls is None or b[5] == cls]
            if bs:
                got.append(min(bs, key=lambda b: math.hypot(b[0] - want[0], b[1] - want[1])))
        if len(got) < 2:
            return None
        cls = max(set(b[5] for b in got), key=[b[5] for b in got].count)
        b = np.median(np.array([g for g in got if g[5] == cls], float), axis=0)
        return dict(box=np.array([b[0] - b[2]/2, b[1] - b[3]/2, b[0] + b[2]/2, b[1] + b[3]/2]), pose=pose, cls=int(cls),
                    score=float(b[4]))

    def fit(self, views, guess, h):
        """Find x, y, turn and width so that the block explains every box seen. Edges cut off by the picture do not count."""
        def residual(p):
            out = []
            for v in views:
                pred, seen = self.box_of(*p, h, v["pose"]), v["box"]
                for k in range(4):
                    cut = seen[k] < 3 if k < 2 else seen[k] > (VAI_W, VAI_H)[k - 2] - 3
                    out.append(0.0 if cut else pred[k] - seen[k])
            out.append((p[3] - guess["w"])*0.15)          # weak hint from the A010's rough width
            return np.array(out)
        best = None
        for yaw in (-40, -25, -10, 5, 20, 35):
            r = least_squares(residual, [guess["x"], guess["y"], yaw, guess["w"]], x_scale=[5, 5, 10, 3])
            if best is None or r.cost < best.cost:
                best = r
        x, y, yaw, w = best.x
        rms = math.sqrt(np.mean(residual(best.x)[:-1]**2))
        return dict(x=float(x), y=float(y), yaw=float((yaw + 45) % 90 - 45), w=float(w), h=h, rms=rms)
