"""Practice worlds with XGO's servo numbers in them: gears that stick, and play.

Grab4: a small command may move nothing, and the next one moves too much. The hidden errors are up to 2.2 times bigger,
and the camera picture can be older.
"""
import torch

from skills2 import Grab3, put


class Grab4(Grab3):
    def __init__(self, n, dev, *a, **k):
        z = lambda *s: torch.zeros(n, *s, device=dev)
        self.cmd, self.stick, self.cturn, self.sturn, self.shake, self.ready = z(3), z(3), z(), z(), z(), False
        super().__init__(n, dev, *a, **k)

    def reset(self, m):
        super().reset(m)
        more = self.u(0.8, 2.2)[:, None]
        for k in ("bias", "camoff", "camrot"):
            put(self, m, k, getattr(self, k)/1.15*more)
        put(self, m, "guess", self.guess + self.nrm(2.5, 2))
        put(self, m, "stick", self.u(0.0, 1.8, 3))
        put(self, m, "sturn", self.u(0.0, 1.0))
        put(self, m, "shake", self.u(0.0, 0.35))
        put(self, m, "cmd", self.tip + self.nrm(0.4, 3))
        put(self, m, "cturn", self.turn)
        self.look(m)
        self.look(m)
        o = self.one()
        put(self, m, "frames", o[:, None, :].expand(-1, self.STACK, -1))
        put(self, m, "phi", self.potential())
        self.ready = True

    def step(self, a):
        # the parent moves tip and turn as if nothing stuck: take that move, and put the gears in between
        self.before = self.tip.clone(), self.turn.clone()
        return super().step(a)

    def offsets(self):
        # called right after the parent has moved the tip: the first call of a step applies the gears
        if self.ready and getattr(self, "before", None) is not None:
            tip0, turn0 = self.before
            self.before = None
            soft = lambda d, w: torch.sign(d)*(d.abs() - w).clamp(min=0)
            self.cmd = self.cmd + (self.tip - tip0)
            self.cmd = torch.cat([tip0[:, :2] + (self.cmd[:, :2] - tip0[:, :2]).clamp(-14, 14), self.cmd[:, 2:3].clamp(max=73.0)], 1)
            go = soft(self.cmd - tip0, self.stick)
            self.tip = tip0 + go + (go.abs() > 0)*self.nrm(1.0, 3)*self.shake[:, None]
            self.cturn = self.cturn + (self.turn - turn0)
            yaw = torch.rad2deg(torch.atan2(self.tip[:, 1], self.tip[:, 0]))
            self.turn = yaw - (yaw - (turn0 + soft(self.cturn - turn0, self.sturn))).clamp(-90, 90)
        return super().offsets()


class Grab5(Grab4):
    """For a calibrated arm: the hidden errors are small, so what counts is a centered grip. The offset ALONG the pads stays in the hand
    (the jaws only center the block the other way), and the old reward hardly noticed it."""
    OFF_COST = 0.03

    def reset(self, m):
        super().reset(m)
        less = self.u(0.1, 0.6)[:, None]
        for k in ("bias", "camoff", "camrot"):
            put(self, m, k, getattr(self, k)*less)
        put(self, m, "guess", self.b + (self.guess - self.b)*0.35)
        put(self, m, "nsee", self.nb + (self.nsee - self.nb)*0.4)
        self.look(m)
        self.look(m)
        o = self.one()
        put(self, m, "frames", o[:, None, :].expand(-1, self.STACK, -1))
        put(self, m, "phi", self.potential())

    def step(self, a):
        r, done, info = super().step(a)
        # info: won, hit, late, off, skew. The bonus is paid at the moment of a good grip
        won, hit, late, off, skew = info
        r = r + won.float()*(3.0*torch.exp(-(off/1.2)**2) - 0.5*off.clamp(max=8))
        return r, done, info


ALL = {"grab4": Grab4, "grab5": Grab5}
