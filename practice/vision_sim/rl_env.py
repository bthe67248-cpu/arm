"""A fast, simple world for learning one skill: guide the gripper onto a block and close at the right moment.

2048 grippers at once, no physics and no pictures: only geometry. The errors are randomized on purpose, so the policy
cannot rely on anything being exact. It is tested in the full physics world (rl_test.py), which it never trains in.
The gripper points straight down. turn = direction of the camera side of the gripper, in table coordinates.
"""
import math

import numpy as np

CAM = np.array([-23.7, 0.0, 13.7])                                    # camera in the tool frame (tool x = down), mm
CAM_R = np.array([[0.0, 0.2079, -0.9781], [-1.0, 0.0, 0.0], [0.0, 0.9781, 0.2079]])
from vai import CX, CY, F, K, VAI_H, VAI_W           # the Vision AI picture: 640 x 480
STEP_XY, STEP_Z, STEP_TURN = 10.0, 10.0, 8.0                          # most it may move per decision (mm, mm, degrees)
ONE, STACK, ACT, STEPS = 16, 8, 5, 70
OBS = ONE*STACK
Z_GRIP, Z_TOP = 21.0, 72.0


def rot(deg):
    a = np.radians(deg)
    return np.cos(a), np.sin(a)


def observe(box, seen, age, guess, tip, turn, h, roll, last):
    """The 16 numbers the policy sees. The same function is used in training, in the physics world and on the real arm.
    box = [x1, y1, x2, y2] pixels, guess = A010's (x, y), tip = where the servos say it is. All arrays are per gripper."""
    c, s = rot(turn)
    dx, dy = guess[:, 0] - tip[:, 0], guess[:, 1] - tip[:, 1]
    fwd, side = c*dx + s*dy, -s*dx + c*dy
    cx, cy, w, hh = (box[:, 0] + box[:, 2])/2, (box[:, 1] + box[:, 3])/2, box[:, 2] - box[:, 0], box[:, 3] - box[:, 1]
    return np.stack([cx/CX - 1, cy/CY - 1, w/CX, hh/CY, seen, np.minimum(age, 10)/10, fwd/40, side/40,
                     (tip[:, 2] - Z_GRIP)/50, h/40, roll/90, *(last[:, k] for k in range(5))], 1).astype(np.float32)


class Env:
    def __init__(self, n, seed=0, easy=0.0):
        self.easy = easy
        self.n, self.rng = n, np.random.default_rng(seed)
        for k in ("bx", "by", "byaw", "w", "h", "hest", "kxy", "kturn", "lag", "miss", "jit", "t", "age", "yaw0"):
            setattr(self, k, np.zeros(n))
        self.tip, self.turn = np.zeros((n, 3)), np.zeros(n)
        self.bias, self.camoff, self.camrot = np.zeros((n, 3)), np.zeros((n, 3)), np.zeros((n, 3))
        self.guess, self.box, self.seen = np.zeros((n, 2)), np.zeros((n, 4)), np.zeros(n)
        self.last, self.vel, self.frames = np.zeros((n, ACT)), np.zeros((n, 4)), np.zeros((n, STACK, ONE), np.float32)
        self.delayed = np.zeros((n, 5))
        self.reset(np.arange(n))

    def reset(self, i):
        r, m = self.rng, len(i)
        rad, az = r.uniform(118, 160, m), np.radians(r.uniform(-75, 75, m))
        self.bx[i], self.by[i] = rad*np.cos(az), rad*np.sin(az)
        self.byaw[i], self.w[i], self.h[i] = r.uniform(-45, 45, m), r.uniform(21, 34, m), r.uniform(22, 38, m)
        self.hest[i] = self.h[i] + r.normal(0, 1.5, m)
        e = r.normal(0, 6, (m, 2))
        self.guess[i] = np.stack([self.bx[i], self.by[i]], 1) + e
        self.tip[i] = np.concatenate([self.guess[i] + r.normal(0, 4, (m, 2)), np.full((m, 1), Z_TOP) - r.uniform(0, 4, (m, 1))], 1)
        easy = r.random(m) < self.easy                                 # some practice runs start partway down, nearly in place
        k = np.nonzero(easy)[0]
        if len(k):
            j = i[k]
            self.tip[j, 2] = r.uniform(Z_GRIP, Z_TOP - 5, len(k))
            self.tip[j, :2] = np.stack([self.bx[j], self.by[j]], 1) + r.normal(0, 3, (len(k), 2))
        self.yaw0[i] = np.degrees(np.arctan2(self.tip[i, 1], self.tip[i, 0]))
        self.turn[i] = self.yaw0[i]
        if len(k):
            near = (self.byaw[j] - self.yaw0[j] + 45) % 90 - 45
            self.turn[j] = self.yaw0[j] + near + r.normal(0, 6, len(k))
        self.bias[i] = r.normal(0, 1.8, (m, 3))
        self.camoff[i], self.camrot[i] = r.normal(0, 1.0, (m, 3)), r.normal(0, 1.0, (m, 3))
        self.kxy[i], self.kturn[i], self.lag[i] = r.uniform(0.85, 1.12, m), r.uniform(0.9, 1.1, m), r.uniform(0, 0.35, m)
        self.miss[i], self.jit[i] = r.uniform(0.0, 0.15, m), r.uniform(0.3, 2.0, m)
        self.t[i] = self.age[i] = 0
        self.last[i], self.vel[i] = 0, 0
        self.delayed[i] = 0
        self.box[i], self.seen[i] = [CX, CY, CX, CY], 0
        self.look(i)
        self.look(i)
        o = self._one(i)
        for k in range(STACK):
            self.frames[i, k] = o
        self.phi = getattr(self, "phi", np.zeros(self.n))
        self.phi[i] = self.potential(i)

    # ------------------------------------------------ what the camera shows
    def look(self, i):
        """The block's corners through the (slightly wrong) camera, one decision late, with jitter and misses."""
        r, m = self.rng, len(i)
        real = self.tip[i] + self.bias[i]
        c, s = rot(self.turn[i])
        o = np.zeros(m)
        z_ax, y_ax = np.stack([c, s, o], 1), np.stack([-s, c, o], 1)
        x_ax = np.broadcast_to([0.0, 0.0, -1.0], (m, 3))
        cam = CAM + self.camoff[i]
        pos = real + x_ax*cam[:, :1] + y_ax*cam[:, 1:2] + z_ax*cam[:, 2:3]
        bc, bs = rot(self.byaw[i])
        us, vs, front = [], [], []
        rx, ry, rz = np.radians(self.camrot[i]).T
        for a in (-0.5, 0.5):
            for b in (-0.5, 0.5):
                for z in (0.0, 1.0):
                    d = np.stack([self.bx[i] + self.w[i]*(a*bc - b*bs), self.by[i] + self.w[i]*(a*bs + b*bc), z*self.h[i]], 1) - pos
                    t = np.stack([(d*x_ax).sum(1), (d*y_ax).sum(1), (d*z_ax).sum(1)], 1) @ CAM_R
                    x, y, q = t[:, 0] - rz*t[:, 1] + ry*t[:, 2], t[:, 1] + rz*t[:, 0] - rx*t[:, 2], t[:, 2] + rx*t[:, 1] - ry*t[:, 0]
                    dist = np.maximum(-q, 3.0)
                    us.append(CX + F*x/dist)
                    vs.append(CY - F*y/dist)
                    front.append(-q > 3)
        us, vs = np.array(us), np.array(vs)
        b = np.stack([us.min(0), vs.min(0), us.max(0), vs.max(0)], 1) + r.normal(0, 1, (m, 4))*self.jit[i, None]
        b = np.clip(b, 0, [VAI_W, VAI_H, VAI_W, VAI_H])
        ok = ((b[:, 2] - b[:, 0])*(b[:, 3] - b[:, 1]) > 80*K**2) & np.array(front).any(0) & (r.random(m) > self.miss[i])
        new = np.concatenate([b, ok[:, None].astype(float)], 1)
        old = self.delayed[i].copy()
        self.delayed[i] = new
        got = old[:, 4] > 0.5
        self.seen[i] = got
        self.age[i] = np.where(got, 0, self.age[i] + 1)
        self.box[i] = np.where(got[:, None], old[:, :4], self.box[i])

    def _one(self, i):
        yaw = np.degrees(np.arctan2(self.tip[i, 1], self.tip[i, 0]))
        return observe(self.box[i], self.seen[i], self.age[i], self.guess[i], self.tip[i], self.turn[i], self.hest[i], yaw - self.turn[i], self.last[i])

    # ------------------------------------------------ how good is this position?
    def offsets(self, i):
        real = self.tip[i] + self.bias[i]
        c, s = rot(self.turn[i])
        dx, dy = self.bx[i] - real[:, 0], self.by[i] - real[:, 1]
        fwd, side = c*dx + s*dy, -s*dx + c*dy
        skew = (self.byaw[i] - self.turn[i] + 45) % 90 - 45
        return fwd, side, skew, real[:, 2]

    def potential(self, i):
        fwd, side, skew, z = self.offsets(i)
        lat = np.hypot(fwd, side)
        good = np.exp(-(lat/7)**2)*np.exp(-(skew/14)**2)
        return -lat/12 - np.abs(skew)/25 - np.abs(z - Z_GRIP)/25*good - 2.2*(1 - good)

    def step(self, a):
        a = np.clip(a, -1, 1)
        i = np.arange(self.n)
        want = np.stack([a[:, 0]*STEP_XY, a[:, 1]*STEP_XY, a[:, 2]*STEP_Z, a[:, 3]*STEP_TURN], 1)
        self.vel = self.lag[:, None]*self.vel + (1 - self.lag[:, None])*want
        c, s = rot(self.turn)
        self.tip[:, 0] += self.kxy*(c*self.vel[:, 0] - s*self.vel[:, 1])
        self.tip[:, 1] += self.kxy*(s*self.vel[:, 0] + c*self.vel[:, 1])
        self.tip[:, 2] = np.minimum(self.tip[:, 2] + self.vel[:, 2], Z_TOP)
        yaw = np.degrees(np.arctan2(self.tip[:, 1], self.tip[:, 0]))
        self.turn = yaw - np.clip(yaw - (self.turn + self.kturn*self.vel[:, 3]), -90, 90)
        self.last = a.copy()
        self.t += 1
        fwd, side, skew, z = self.offsets(i)
        sk = np.radians(np.abs(skew))
        wide = self.w/2*(np.cos(sk) + np.sin(sk))
        inside = (np.abs(side) + wide < 23.0) & (np.abs(fwd) < 9)
        hit = (z - 13 < self.h) & ~((np.abs(side) + wide < 23.5) & (np.abs(fwd) < 40))          # a fingertip comes down on the block
        hit &= (np.abs(side) - wide < 34) & (np.abs(fwd) - wide < 14)
        floor = z < 15.5
        close = (a[:, 4] > 0) & (self.tip[:, 2] < Z_GRIP + 5)          # the gripper ignores "close" until it is low
        won = close & inside & (np.abs(skew) < 16) & (z < Z_GRIP + 4) & ~hit & ~floor
        late = self.t >= STEPS
        done = won | hit | floor | late | close
        phi = self.potential(i)
        r = phi - self.phi - 0.03 - 0.004*(a[:, :4]**2).sum(1)          # only PROGRESS pays; 0.99*phi - phi would pay for staying far away
        r = r + np.where(won, 8.0 - 0.25*np.hypot(fwd, side) - 0.06*np.abs(skew), 0) - np.where(done & ~won, 3.0, 0)
        self.phi = phi
        self.look(i)
        info = dict(won=won, hit=hit | floor, late=late & ~won, off=np.hypot(fwd, side))
        if done.any():
            self.reset(np.nonzero(done)[0])
        o = self._one(i)
        keep = ~done
        self.frames[keep] = np.concatenate([self.frames[keep, 1:], o[keep, None]], 1)
        return self.frames.reshape(self.n, OBS).copy(), r.astype(np.float32), done, info

    def obs(self):
        return self.frames.reshape(self.n, OBS).copy()
