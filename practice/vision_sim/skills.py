"""The practice worlds for the new skills, as GPU math. See ppo.py for training and skill_run.py for the physics tests."""
import math

import torch

from rl_env import CAM, CAM_R, CX, CY, F, K, VAI_H, VAI_W, STEP_TURN, STEP_XY, STEP_Z, Z_GRIP, Z_TOP

FINGER = 13.0                       # a finger and its arm, outward from the pad face (mm)
PADW = 10.0                         # half the pad's width
JAW_LO, JAW_HI = 12.0, 28.0         # jaw opening the policy may choose (degrees)


def half_gap(jaw):
    """Half the distance between the pads, at their middle (lesson 11, straight-line fit; within 0.3 mm)."""
    return 3.72 + 0.826*jaw


class Grab2:
    """Grab one block with up to two others near it. New: it knows where the A010 saw the others, and chooses how wide to open."""
    ONE, STACK, ACT, STEPS, PRIV = 24, 8, 6, 80, 14
    OBS = ONE*STACK
    BIAS = {4: -0.8}
    NUMS = ("mm off", "deg turned")

    def __init__(self, n, dev, seed=0, easy=0.0, fail=8.0):
        self.n, self.dev, self.easy, self.fail = n, dev, easy, fail
        self.g = torch.Generator(device=dev)
        self.g.manual_seed(seed)
        z = lambda *s: torch.zeros(n, *s, device=dev)
        self.b, self.byaw, self.w, self.h, self.hest = z(2), z(), z(), z(), z()
        self.nb, self.nyaw, self.nw, self.nh, self.non, self.nsee = z(2, 2), z(2), z(2), z(2), z(2), z(2, 2)
        self.tip, self.turn, self.jaw = z(3), z(), z()
        self.bias, self.camoff, self.camrot = z(3), z(3), z(3)
        self.guess, self.kxy, self.kturn, self.lag, self.miss, self.jit, self.zb = z(2), z(), z(), z(), z(), z(), z()
        self.t, self.age, self.seen, self.box, self.delayed = z(), z(), z(), z(4), z(5)
        self.last, self.vel, self.frames, self.phi = z(self.ACT), z(4), z(self.STACK, self.ONE), z()
        self.cam, self.R = torch.tensor(CAM, dtype=torch.float32, device=dev), torch.tensor(CAM_R, dtype=torch.float32, device=dev)
        self.corner = torch.tensor([[a, b, c] for a in (-0.5, 0.5) for b in (-0.5, 0.5) for c in (0.0, 1.0)], device=dev)
        s = torch.tensor([0.0, 0.5, 1.0], device=dev)
        q = torch.tensor([-1.0, -0.33, 0.33, 1.0], device=dev)*PADW
        self.fs, self.fq = s.repeat_interleave(4).repeat(2), q.repeat(3).repeat(2)
        self.fsign = torch.cat([torch.ones(12, device=dev), -torch.ones(12, device=dev)])
        self.reset(torch.ones(n, dtype=torch.bool, device=dev))

    def u(self, lo, hi, *s):
        return lo + (hi - lo)*torch.rand(self.n, *s, device=self.dev, generator=self.g)

    def nrm(self, sd, *s):
        return sd*torch.randn(self.n, *s, device=self.dev, generator=self.g)

    def reset(self, m):
        def put(old, new):
            return torch.where(m.view(-1, *([1]*(old.dim() - 1))), new, old)
        rad, az = self.u(118, 160), torch.deg2rad(self.u(-75, 75))
        b = torch.stack([rad*torch.cos(az), rad*torch.sin(az)], 1)
        byaw, w, h = self.u(-45, 45), self.u(21, 34), self.u(22, 38)
        # neighbors: each on one side of the block (in the block's own directions), the two never on facing-and-crossing sides
        side = torch.floor(self.u(0, 4))
        second = torch.where(self.u(0, 1) < 0.7, side + 2, side + 1)            # mostly opposite sides, so one closing direction stays free
        nyaw, nw, nh = self.u(-45, 45, 2), self.u(21, 33, 2), self.u(20, 38, 2)
        ang = torch.deg2rad(byaw[:, None] + 90*torch.stack([side, second], 1) + self.nrm(14, 2))
        far = w[:, None]/2 + nw/2*1.25 + self.u(6, 34, 2)
        nb = b[:, None, :] + far[:, :, None]*torch.stack([torch.cos(ang), torch.sin(ang)], 2)
        non = torch.stack([(self.u(0, 1) < 0.8).float(), (self.u(0, 1) < 0.5).float()], 1)
        across = ((second - side).abs() % 2 == 1)                               # two neighbors around a corner: keep the second one farther out
        nb = torch.where((across[:, None, None] & torch.tensor([[False], [True]], device=self.dev)[None]), b[:, None, :] + (far[:, :, None] + 24)*torch.stack([torch.cos(ang), torch.sin(ang)], 2), nb)
        guess = b + self.nrm(5, 2)
        tip = torch.cat([guess + self.nrm(4, 2), self.u(44, Z_TOP)[:, None]], 1)
        easy = self.u(0, 1) < self.easy
        low = torch.cat([b + self.nrm(3, 2), self.u(Z_GRIP, Z_TOP - 8)[:, None]], 1)
        tip = torch.where(easy[:, None], low, tip)
        yaw = torch.rad2deg(torch.atan2(tip[:, 1], tip[:, 0]))
        free = byaw + 90*((side + 0) % 2)                                        # camera side along the neighbor = jaws close away from it
        base = (free - yaw + 90) % 180 - 90
        turn = torch.where(easy, yaw + base + self.nrm(5), yaw)
        for k, v in dict(b=b, byaw=byaw, w=w, h=h, hest=h + self.nrm(1.5), nb=nb, nyaw=nyaw, nw=nw, nh=nh, non=non, nsee=nb + self.nrm(4, 2, 2),
                         tip=tip, turn=turn, guess=guess, bias=self.nrm(1.6, 3), camoff=self.nrm(1.0, 3), camrot=self.nrm(1.0, 3),
                         kxy=self.u(0.85, 1.12), kturn=self.u(0.9, 1.1), lag=self.u(0, 0.35), miss=self.u(0, 0.25), jit=self.u(0.3, 3.0),
                         jaw=torch.full_like(yaw, 25.0), box=torch.zeros_like(self.box) + torch.tensor([CX, CY, CX, CY], device=self.dev)).items():
            setattr(self, k, put(getattr(self, k), v))
        for k in ("t", "age", "seen", "delayed", "last", "vel"):
            setattr(self, k, put(getattr(self, k), torch.zeros_like(getattr(self, k))))
        self.look(m)
        self.look(m)
        o = self.one()
        self.frames = put(self.frames, o[:, None, :].expand(-1, self.STACK, -1))
        self.phi = put(self.phi, self.potential())

    def axes(self):
        a = torch.deg2rad(self.turn)
        return torch.cos(a), torch.sin(a)

    def look(self, m):
        real, (c, s) = self.tip + self.bias, self.axes()
        o = torch.zeros_like(c)
        y_ax, z_ax, x_ax = torch.stack([-s, c, o], 1), torch.stack([c, s, o], 1), torch.stack([o, o, o - 1], 1)
        cam = self.cam + self.camoff
        pos = real + x_ax*cam[:, :1] + y_ax*cam[:, 1:2] + z_ax*cam[:, 2:3]
        by = torch.deg2rad(self.byaw)[:, None]
        ka, kb, kz = self.corner[:, 0], self.corner[:, 1], self.corner[:, 2]
        px = self.b[:, :1] + self.w[:, None]*(ka*torch.cos(by) - kb*torch.sin(by)) - pos[:, :1]
        py = self.b[:, 1:2] + self.w[:, None]*(ka*torch.sin(by) + kb*torch.cos(by)) - pos[:, 1:2]
        pz = kz*self.h[:, None] - pos[:, 2:3]
        tool = torch.stack([-pz, px*y_ax[:, :1] + py*y_ax[:, 1:2], px*z_ax[:, :1] + py*z_ax[:, 1:2]], 2) @ self.R
        r = torch.deg2rad(self.camrot)
        x = tool[..., 0] - r[:, 2:3]*tool[..., 1] + r[:, 1:2]*tool[..., 2]
        y = tool[..., 1] + r[:, 2:3]*tool[..., 0] - r[:, 0:1]*tool[..., 2]
        q = tool[..., 2] + r[:, 0:1]*tool[..., 1] - r[:, 1:2]*tool[..., 0]
        dist = torch.clamp(-q, min=3.0)
        us, vs = CX + F*x/dist, CY - F*y/dist
        box = (torch.stack([us.amin(1), vs.amin(1), us.amax(1), vs.amax(1)], 1) + self.nrm(K, 4)*self.jit[:, None]).clamp(min=0)
        box = torch.minimum(box, torch.tensor([VAI_W, VAI_H, VAI_W, VAI_H], device=self.dev))
        ok = ((box[:, 2] - box[:, 0])*(box[:, 3] - box[:, 1]) > 80*K**2) & (-q > 3).any(1) & (self.u(0, 1) > self.miss)
        new, old = torch.cat([box, ok[:, None].float()], 1), self.delayed
        got = old[:, 4] > 0.5
        self.seen = torch.where(m, got.float(), self.seen)
        self.age = torch.where(m, torch.where(got, torch.zeros_like(self.age), self.age + 1), self.age)
        self.box = torch.where((m & got)[:, None], old[:, :4], self.box)
        self.delayed = torch.where(m[:, None], new, self.delayed)

    def one(self):
        c, s = self.axes()
        d, b = self.guess - self.tip[:, :2], self.box
        yaw = torch.rad2deg(torch.atan2(self.tip[:, 1], self.tip[:, 0]))
        e = self.nsee - self.tip[:, None, :2]
        nf = (c[:, None]*e[..., 0] + s[:, None]*e[..., 1])/60*self.non
        ns = (-s[:, None]*e[..., 0] + c[:, None]*e[..., 1])/60*self.non
        return torch.cat([torch.stack([(b[:, 0] + b[:, 2])/VAI_W - 1, (b[:, 1] + b[:, 3])/VAI_H - 1, (b[:, 2] - b[:, 0])/CX, (b[:, 3] - b[:, 1])/CY,
                                       self.seen, self.age.clamp(max=10)/10, (c*d[:, 0] + s*d[:, 1])/40, (-s*d[:, 0] + c*d[:, 1])/40,
                                       (self.tip[:, 2] - Z_GRIP)/50, self.hest/40, (yaw - self.turn)/90, (self.jaw - 20)/8,
                                       nf[:, 0].clamp(-1.5, 1.5), ns[:, 0].clamp(-1.5, 1.5), self.non[:, 0],
                                       nf[:, 1].clamp(-1.5, 1.5), ns[:, 1].clamp(-1.5, 1.5), self.non[:, 1]], 1), self.last], 1)

    def offsets(self):
        real, (c, s) = self.tip + self.bias, self.axes()
        d = self.b - real[:, :2]
        return c*d[:, 0] + s*d[:, 1], -s*d[:, 0] + c*d[:, 1], (self.byaw - self.turn + 45) % 90 - 45, real[:, 2]

    def clash(self, low_only=True):
        """Deepest a finger point is inside a neighbor (mm, 0 = clear), seen from above."""
        real, (c, s) = self.tip + self.bias, self.axes()
        side = self.fsign*(half_gap(self.jaw)[:, None] + self.fs*FINGER)
        px = real[:, :1] + c[:, None]*self.fq - s[:, None]*side
        py = real[:, 1:2] + s[:, None]*self.fq + c[:, None]*side
        dx, dy = px[:, None, :] - self.nb[:, :, 0:1], py[:, None, :] - self.nb[:, :, 1:2]
        a = torch.deg2rad(self.nyaw)[:, :, None]
        u, v = (torch.cos(a)*dx + torch.sin(a)*dy).abs(), (-torch.sin(a)*dx + torch.cos(a)*dy).abs()
        deep = (self.nw[:, :, None]/2 + 1.0 - torch.maximum(u, v)).amax(2)*self.non
        if low_only:
            deep = torch.where(real[:, 2:3] - 13 < self.nh, deep, torch.zeros_like(deep))
        return deep.amax(1).clamp(min=0)

    def potential(self):
        fwd, side, skew, z = self.offsets()
        lat = torch.hypot(fwd, side)
        good = torch.exp(-(lat/7)**2)*torch.exp(-(skew/12)**2)
        free = torch.exp(-self.clash(False)/4)
        return -lat/12 - skew.abs()/15 - (z - Z_GRIP).abs()/25*good*free - 2.5*(1 - good*free)

    def truth(self):
        fwd, side, skew, z = self.offsets()
        a = torch.deg2rad(skew*4)
        c, s = self.axes()
        e = self.nb - (self.tip + self.bias)[:, None, :2]
        nf, ns = (c[:, None]*e[..., 0] + s[:, None]*e[..., 1])/60*self.non, (-s[:, None]*e[..., 0] + c[:, None]*e[..., 1])/60*self.non
        return torch.cat([torch.stack([fwd/20, side/20, skew/45, torch.sin(a), torch.cos(a), (z - Z_GRIP)/50, self.w/30, self.t/self.STEPS, self.clash(False)/10], 1),
                          nf, ns, (self.h/30)[:, None]], 1)

    def step(self, a):
        a = a.clamp(-1, 1)
        want = torch.stack([a[:, 0]*STEP_XY, a[:, 1]*STEP_XY, a[:, 2]*STEP_Z, a[:, 3]*STEP_TURN], 1)
        self.vel = self.lag[:, None]*self.vel + (1 - self.lag[:, None])*want
        c, s = self.axes()
        x = self.tip[:, 0] + self.kxy*(c*self.vel[:, 0] - s*self.vel[:, 1])
        y = self.tip[:, 1] + self.kxy*(s*self.vel[:, 0] + c*self.vel[:, 1])
        self.tip = torch.stack([x, y, (self.tip[:, 2] + self.vel[:, 2]).clamp(max=Z_TOP)], 1)
        yaw = torch.rad2deg(torch.atan2(y, x))
        self.turn = yaw - (yaw - (self.turn + self.kturn*self.vel[:, 3])).clamp(-90, 90)
        goal = JAW_LO + (a[:, 5] + 1)/2*(JAW_HI - JAW_LO)
        self.jaw = self.jaw + (goal - self.jaw).clamp(-5, 5)
        self.last, self.t = a, self.t + 1
        fwd, side, skew, z = self.offsets()
        sk, g = torch.deg2rad(skew.abs()), half_gap(self.jaw)
        wide = self.w/2*(torch.cos(sk) + torch.sin(sk))
        inside = (side.abs() + wide < g - 0.5) & (fwd.abs() < 8)
        down = z - 13 < self.h
        hit = down & ~((side.abs() + wide < g) & (fwd.abs() < 40)) & (side.abs() - wide < g + FINGER) & (fwd.abs() - wide < 14)
        bump = self.clash() > 0.3
        floor = z < 15.5
        close = (a[:, 4] > 0) & (self.tip[:, 2] < Z_GRIP + 5)
        won = close & inside & (skew.abs() < 14) & (z < Z_GRIP + 6) & ~hit & ~floor & ~bump
        late = self.t >= self.STEPS
        done = won | hit | floor | late | close | bump
        phi, off = self.potential(), torch.hypot(fwd, side)
        r = phi - self.phi - 0.012 - 0.003*(a[:, :4]**2).sum(1)
        r = r + won.float()*(9.0 - 0.3*off - 0.06*skew.abs()) - (done & ~won).float()*self.fail
        self.phi = phi
        self.look(torch.ones_like(done))
        info = (won, (hit | floor | bump) & ~won, late & ~won, off, skew.abs())
        self.reset(done)
        o = self.one()
        self.frames = torch.where(done[:, None, None], self.frames, torch.cat([self.frames[:, 1:], o[:, None, :]], 1))
        return r, done, info

    def obs(self):
        return self.frames.reshape(self.n, self.OBS)


class Place:
    """Set a held thing down by feel. The height of the surface is only roughly known. The only touch sense is the difference
    between the height the arm was told and the height its servos report, hidden under sag, friction and noise."""
    ONE, STACK, ACT, STEPS, PRIV = 6, 10, 2, 45, 4
    OBS = ONE*STACK
    BIAS = {1: -0.8}
    NUMS = ("drop mm", "push N")
    STEP = 3.0                                              # most it may move per decision, mm

    def __init__(self, n, dev, seed=0, easy=0.0, fail=6.0):
        self.n, self.dev, self.easy, self.fail = n, dev, easy, fail
        self.g = torch.Generator(device=dev)
        self.g.manual_seed(seed)
        z = lambda *s: torch.zeros(n, *s, device=dev)
        self.H, self.k, self.sag, self.drift, self.fric, self.tau, self.off = z(), z(), z(), z(), z(), z(), z()
        self.cmd, self.real, self.vel, self.t, self.last, self.frames, self.phi, self.lag0 = z(), z(), z(), z(), z(2), z(self.STACK, self.ONE), z(), z()
        self.reset(torch.ones(n, dtype=torch.bool, device=dev))

    def u(self, lo, hi, *s):
        return lo + (hi - lo)*torch.rand(self.n, *s, device=self.dev, generator=self.g)

    def nrm(self, sd, *s):
        return sd*torch.randn(self.n, *s, device=self.dev, generator=self.g)

    def reset(self, m):
        def put(old, new):
            return torch.where(m.view(-1, *([1]*(old.dim() - 1))), new, old)
        H = self.nrm(2.2).clamp(-6, 6)
        start = torch.where(self.u(0, 1) < self.easy, H + self.u(0.5, 6), self.u(9, 15))
        sag = self.nrm(1.0)
        for k, v in dict(H=H, k=torch.exp(self.u(math.log(0.45), math.log(2.2))), sag=sag, drift=self.nrm(0.05), fric=self.u(0.0, 0.45),
                         tau=self.u(0.45, 0.95), off=self.nrm(1.0), cmd=start, real=start - sag).items():
            setattr(self, k, put(getattr(self, k), v))
        for k in ("vel", "t", "last"):
            setattr(self, k, put(getattr(self, k), torch.zeros_like(getattr(self, k))))
        o = self.one()
        self.frames = put(self.frames, o[:, None, :].expand(-1, self.STACK, -1))
        self.phi = put(self.phi, self.potential())

    def free(self):
        return self.cmd - self.sag - self.drift*(12 - self.cmd)                # where it would be with nothing in the way

    def force(self):
        return (self.k*(self.H - self.free())).clamp(min=0)

    def one(self):
        meas = torch.round((self.real + self.off + self.nrm(0.12))/0.15)*0.15  # the servos' steps
        return torch.stack([(self.cmd - meas)/3, self.cmd/10, meas/10, self.last[:, 0], self.last[:, 1], self.t/self.STEPS], 1)

    def potential(self):
        return -(self.real - self.H).clamp(min=0)/4 - (self.force() - 1.0).clamp(min=0)/4

    def truth(self):
        return torch.stack([(self.real - self.H)/5, self.force()/5, self.H/5, self.k], 1)

    def step(self, a):
        a = a.clamp(-1, 1)
        before = self.real
        self.cmd = self.cmd + a[:, 0]*self.STEP
        want = torch.maximum(self.free(), self.H)
        gap = want - self.real
        moved = torch.where(gap.abs() > self.fric, gap - torch.sign(gap)*self.fric*0.7, gap*0.1)
        self.real = torch.maximum(self.real + self.tau*moved, self.H)
        self.last, self.t = a, self.t + 1
        drop, push = self.real - self.H, self.force()
        let_go = a[:, 1] > 0
        won = let_go & (drop < 1.0) & (push < 4.5)
        crush = push > 10
        late = self.t >= self.STEPS
        done = let_go | crush | late
        phi = self.potential()
        r = phi - self.phi - 0.02 + won.float()*(7.0 - 2.0*drop - 0.5*(push - 1).clamp(min=0)) - (done & ~won).float()*self.fail
        self.phi = phi
        info = (won, (crush | (let_go & ~won)), late & ~won & ~let_go, drop, push)
        self.reset(done)
        o = self.one()
        self.frames = torch.where(done[:, None, None], self.frames, torch.cat([self.frames[:, 1:], o[:, None, :]], 1))
        return r, done, info

    def obs(self):
        return self.frames.reshape(self.n, self.OBS)


ALL = {"grab2": Grab2, "place": Place}
