"""Harder practice worlds, made from what went wrong in lesson 18. They continue from the old policies.

Grab3: knows where it is over the table, the arm's base and the podium are solid, and the hidden errors are up to 1.7 times bigger.
Place2: the height reading comes late, and stiffness, sag and friction vary more.
"""
import math

import torch

from skills import FINGER, Grab2, Place, half_gap

BASE = (-130.0, 43.0, -104.0, 104.0, 52.0)               # same box as the shield in skill_run.py
SPOT2, SPOT3 = (120.0, 46.0, 16.0), (120.0, -46.0, 8.0)


def put(env, m, k, v):
    old = getattr(env, k)
    setattr(env, k, torch.where(m.view(-1, *([1]*(old.dim() - 1))), v, old))


class Grab3(Grab2):
    ONE = 26
    OBS = ONE*Grab2.STACK

    def reset(self, m):
        # the parts of the world that are drawn in super().reset are changed afterward, only for the tables in m
        super().reset(m)
        dev = self.dev
        pod = self.u(0, 1) < 0.5                          # half of the tables look like the podium table
        rad, az = self.u(115, 152), torch.deg2rad(self.u(36, 68))      # v4 reaches straight down from 72 mm out to 145, from 56 mm to 155*torch.sign(self.u(-1, 1))
        there = torch.stack([rad*torch.cos(az), rad*torch.sin(az)], 1)
        b = torch.where(pod[:, None], there, self.b)
        shift = b - self.b
        err = self.u(0.6, 1.7)[:, None]
        left = b[:, 1] > 0
        spot = torch.where(left[:, None], torch.tensor(SPOT2[:2], device=dev), torch.tensor(SPOT3[:2], device=dev))
        top = torch.where(left, torch.full_like(rad, SPOT2[2] + 1), torch.full_like(rad, SPOT3[2] + 1))
        nb = self.nb + shift[:, None, :]
        near = pod & ((spot - b).norm(dim=1) < 90)
        one, zero = torch.ones_like(rad), torch.zeros_like(rad)
        inside = pod & ((nb[:, 0, 0] - 120).abs() < 42) & (nb[:, 0, 1].abs() < 88)      # no block stands in the podium
        see0 = self.nsee[:, 0] + shift
        put(self, m, "nsee", torch.stack([see0, torch.where(near[:, None], spot, self.nsee[:, 1] + shift)], 1))
        put(self, m, "nb", torch.stack([nb[:, 0], torch.where(near[:, None], spot, nb[:, 1])], 1))
        put(self, m, "nw", torch.stack([self.nw[:, 0], torch.where(near, 47*one, self.nw[:, 1])], 1))
        put(self, m, "nh", torch.stack([self.nh[:, 0], torch.where(near, top, self.nh[:, 1])], 1))
        put(self, m, "nyaw", torch.stack([self.nyaw[:, 0], torch.where(near, zero, self.nyaw[:, 1])], 1))
        put(self, m, "non", torch.stack([torch.where(inside, zero, self.non[:, 0]),
                                         torch.where(near, one, torch.where(pod, zero, self.non[:, 1]))], 1))
        put(self, m, "b", b)
        put(self, m, "tip", torch.cat([self.tip[:, :2] + shift, self.tip[:, 2:3]], 1))
        put(self, m, "guess", self.guess + shift)
        for k in ("bias", "camoff", "camrot"):
            put(self, m, k, getattr(self, k)*err)
        yaw = torch.rad2deg(torch.atan2(self.tip[:, 1], self.tip[:, 0]))
        put(self, m, "turn", torch.where(pod, yaw, yaw - (yaw - self.turn).clamp(-90, 90)))
        for k in ("age", "seen", "delayed"):
            put(self, m, k, torch.zeros_like(getattr(self, k)))
        self.look(m)
        self.look(m)
        o = self.one()
        put(self, m, "frames", o[:, None, :].expand(-1, self.STACK, -1))
        put(self, m, "phi", self.potential())

    def one(self):
        return torch.cat([super().one(), (self.tip[:, :1] - 100)/60, self.tip[:, 1:2]/120], 1)

    def clash(self, low_only=True):
        deep = super().clash(low_only)
        real, (c, s) = self.tip + self.bias, self.axes()
        side = self.fsign*(half_gap(self.jaw)[:, None] + self.fs*(FINGER + 3))
        px = real[:, :1] + c[:, None]*self.fq*1.2 - s[:, None]*side
        py = real[:, 1:2] + s[:, None]*self.fq*1.2 + c[:, None]*side
        into = torch.minimum(BASE[1] + 1.5 - px, BASE[3] + 1.5 - py.abs()).amax(1).clamp(min=0)
        if low_only:
            into = torch.where(real[:, 2] - 15 < BASE[4], into, torch.zeros_like(into))
        return torch.maximum(deep, into)


class Place2(Place):
    def __init__(self, n, dev, *a, **k):
        self.old, self.late = torch.zeros(n, device=dev), torch.zeros(n, device=dev)
        super().__init__(n, dev, *a, **k)

    def reset(self, m):
        super().reset(m)
        put(self, m, "k", torch.exp(self.u(math.log(0.4), math.log(4.0))))
        put(self, m, "fric", self.u(0.0, 0.7))
        put(self, m, "tau", self.u(0.3, 0.95))
        put(self, m, "sag", self.sag*1.5)
        put(self, m, "real", torch.maximum(self.cmd - self.sag, self.H))
        put(self, m, "late", self.u(0.0, 1.0))
        put(self, m, "old", self.real)
        o = self.one()
        put(self, m, "frames", o[:, None, :].expand(-1, self.STACK, -1))
        put(self, m, "phi", self.potential())

    def one(self):
        seen = self.late*self.old + (1 - self.late)*self.real
        meas = torch.round((seen + self.off + self.nrm(0.12))/0.15)*0.15
        return torch.stack([(self.cmd - meas)/3, self.cmd/10, meas/10, self.last[:, 0], self.last[:, 1], self.t/self.STEPS], 1)

    def step(self, a):
        self.old = self.real.clone()
        return super().step(a)


ALL = {"grab3": Grab3, "place2": Place2}
