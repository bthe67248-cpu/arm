"""Would the arm hit the table, its base, the mast, the A010 or itself? Uses points all over the real printed shapes.

The physics only collides the finger pads, and a real arm has no collision check at all, so this looks before every move.
"""
import os
import sys

PC_ARM = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(PC_ARM, "..", "vision_sim"))
from run_one import *
import trimesh

MOVING = ("upper", "fore", "wrist", "roll", "jaw", "jaw2")
LIFT = LIFT_M*1000
TABLE_MM, NEAR_MM = 3.0, 2.0                              # stay this far above the table, and away from everything else


class Guard:
    def __init__(self, spacing=4.0):
        self.m = S.load(payload=0.0)
        self.d = mujoco.MjData(self.m)
        self.points, self.solid, self.own = {}, [], {}
        m = self.m
        set_pose(m, self.d, np.zeros(6))
        for g in range(m.ngeom):
            if m.geom_dataid[g] < 0:
                continue
            k = m.geom_dataid[g]
            v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]]*1000
            f = m.mesh_face[m.mesh_faceadr[k]:m.mesh_faceadr[k] + m.mesh_facenum[k]]
            t = trimesh.Trimesh(v, f, process=True)
            body = m.body(m.geom_bodyid[g]).name
            pieces = [p for p in t.split(only_watertight=False) if len(p.faces) > 3] or [t]
            if body in MOVING:
                p, _ = trimesh.sample.sample_surface_even(t, max(200, int(t.area/spacing**2)), seed=1)
                self.points.setdefault(body, []).append((g, np.vstack([p, v[::5]])))
            if body == "base":                            # these never move: boxes around slices of each piece
                R, c = self.d.geom_xmat[g].reshape(3, 3), self.d.geom_xpos[g]*1000
                for p in pieces:
                    w = p.copy()
                    w.vertices = p.vertices @ R.T + c
                    self.solid += self.slices(w)
            if body in ("yaw", "upper"):
                self.own.setdefault(body, []).extend((g, b) for p in pieces for b in self.slices(p))
        self.solid = np.array(self.solid)

    @staticmethod
    def slices(t, step=12.0):
        """A shape as a pile of boxes, cut along its longest side, so a bent or hollow part is not one fat box."""
        lo, hi = t.bounds
        axis = int(np.argmax(hi - lo))
        n = max(1, int((hi - lo)[axis]/step))
        p, _ = trimesh.sample.sample_surface(t, max(300, int(t.area/4)), seed=1)
        p = np.vstack([p, t.vertices])
        out = []
        for k in range(n):
            a, b = lo[axis] + (hi - lo)[axis]*k/n, lo[axis] + (hi - lo)[axis]*(k + 1)/n
            q = p[(p[:, axis] >= a - 0.5) & (p[:, axis] <= b + 0.5)]
            if len(q):
                out.append(np.concatenate([q.min(0), q.max(0)]))
        return out

    @staticmethod
    def deepest(p, boxes, margin):
        """How far (mm) the worst of the points is inside one of the boxes (grown by margin). 0 = clear."""
        if not len(boxes):
            return 0.0
        lo, hi = boxes[:, :3] - margin, boxes[:, 3:] + margin
        near = ((hi >= p.min(0)) & (lo <= p.max(0))).all(1)
        worst = 0.0
        for a, b in zip(lo[near], hi[near]):
            worst = max(worst, float(np.minimum(p - a, b - p).min(1).max()))
        return worst

    def problem(self, q, floor=TABLE_MM):
        """What this pose would hit, or None. q = joint angles in degrees."""
        for j in P.JOINT_ORDER:
            lo, hi = P.DEFAULT[j]["limits_deg"]
            if not lo - 1.0 <= q[j] <= hi + 1.0:
                return f"{j} past its limit"
        set_pose(self.m, self.d, np.radians([q[j] for j in P.JOINT_ORDER]))
        for body, shapes in self.points.items():
            for g, local in shapes:
                p = local @ self.d.geom_xmat[g].reshape(3, 3).T + self.d.geom_xpos[g]*1000
                low = p[:, 2].min() + LIFT
                if low < floor:
                    return f"the {body} and the table ({low:.0f} mm)"
                if body != "upper" and self.deepest(p, self.solid, NEAR_MM) > 0:
                    return f"the {body} and the base, mast or A010"
                if body in ("wrist", "roll", "jaw", "jaw2"):
                    for other, parts in self.own.items():
                        for h in sorted({h for h, _ in parts}):
                            loc = (p - self.d.geom_xpos[h]*1000) @ self.d.geom_xmat[h].reshape(3, 3)
                            if self.deepest(loc, np.array([b for k, b in parts if k == h]), 1.0) > 0:
                                return f"the {body} and the arm's own {other}"
        return None

    def path(self, a, b, step=3.0, floor=TABLE_MM):
        """Checks the straight joint move from a to b. Returns None, or what it would hit."""
        n = max(2, int(max(abs(a[j] - b[j]) for j in P.JOINT_ORDER)/step) + 1)
        for k in range(n + 1):
            bad = self.problem({j: a[j] + (b[j] - a[j])*k/n for j in P.JOINT_ORDER}, floor)
            if bad:
                return bad
        return None

    def route(self, a, b, floor=TABLE_MM):
        """Poses to go through from a to b without hitting anything: straight if possible, else by way of the folded-up pose."""
        if not self.path(a, b, floor=floor):
            return [b]
        fold = dict(shoulder=90.0, elbow=-90.0, wrist_pitch=0.0)
        up_a, up_b = dict(a, **fold), dict(b, **fold)
        for roll in (None, 0.0):
            ua = dict(up_a, wrist_roll=a["wrist_roll"] if roll is None else roll)
            ub = dict(up_b, wrist_roll=b["wrist_roll"] if roll is None else roll)
            if not any(self.path(*leg, floor=floor) for leg in ((a, ua), (ua, ub), (ub, b))):
                return [ua, ub, b]
        return None


if __name__ == "__main__":
    import time
    from brain import PARK
    g = Guard()
    print(sum(len(p) for s in g.points.values() for _, p in s), "points,", len(g.solid), "boxes that never move,", {k: len(v) for k, v in g.own.items()}, "on the arm itself")
    t = time.time()
    for name, q in (("home", P.HOME), ("park", PARK), ("straight up", dict(P.HOME, elbow=0)), ("straight out", dict(P.HOME, shoulder=0, elbow=0)),
                    ("into the table", dict(P.HOME, shoulder=-15, elbow=-20)), ("behind", dict(P.HOME, yaw=115, shoulder=100, elbow=0)),
                    ("into the A010", dict(P.HOME, shoulder=72, elbow=-5)), ("folded onto itself", dict(P.HOME, elbow=-128, wrist_pitch=-90)),
                    ("pick pose", dict(zip(P.JOINT_ORDER, ik(150, 0, 24, 90) + [0, 25])))):
        print(f"{name:20} {g.problem(dict(q)) or 'clear'}")
    print(f"{(time.time()-t)/9*1000:.0f} ms each")
