"""The servo as XGO measured it, instead of the ideal spring used until lesson 20.

Numbers: Luwu Dynamics, xgoduck_rl, robot/xgoduck/params/1910_m6.json and params/roulade/1910_m6.json: two fits of the HD1910 ("HLS1910").
Model: BAM M6 (Rhoban, Apache-2.0), the one those numbers belong to. Maker's page: 1:320 gears, play 0.5 degrees or less, 4096 steps.

What is new compared with world.py:
  friction   the gears stick, and they stick more when they carry weight
  stiffness  comes from the servo's P setting and the voltage (XGO's duck uses P = 5: about 1 N m per radian, not 8)
  play       the motor can turn a little before the arm does. The sensor sits on the arm's side of it
  delay      a command arrives a few milliseconds late
"""
import math

import world as W
S = W.S

FITS = (dict(kt=0.6237611235, R=4.9101915642, ratio=1.3217387017, J=0.0017819050, delay=0.0060052660, base=0.0158033653, strib=0.0095900589,
             lm=0.0685134446, le=0.1582218602, lms=0.1220253940, les=0.0786254294, lmq=0.0019679821, leq=0.0008854092, ws=0.9464656925,
             alpha=1.5220506665, visc=0.0003101648),
        dict(kt=0.5902751281, R=3.8734167301, ratio=1.0940879935, J=0.0016061152, delay=0.0015342181, base=0.0136508292, strib=0.0,
             lm=0.2248649001, le=0.1243008906, lms=0.0000019764, les=0.2899395727, lmq=0.0033279821, leq=0.0017900965, ws=0.9999969765,
             alpha=1.0000066808, visc=0.0077575970))
ERROR_GAIN, MAX_PWM = 0.166, 0.97                         # BAM: P x radians x this = part of full voltage
K_GEAR, C_GEAR = 60.0, 0.05                               # how stiff the gears are once the play is used up (not measured: just stiff)
COUNT = 2*math.pi/4096
P_JOINTS = W.P.JOINT_ORDER


def stiffness(P, volts=7.2, fit=0):
    """N m per radian that a P setting gives."""
    f = FITS[fit]
    return f["kt"]/f["R"]*volts*P*ERROR_GAIN*f["ratio"]


# v3: the shoulder servos (21, 22) are limited to SHOULDER_TORQUE_LIMIT_NM (0.7 N m, about 60 % of the supplier's 1.18 N m stall: the printed pinion journal is the weak point,
# v3_reports/shoulder.md), as a motor current through the torque constant. The constant lives in control/pairing.py; it is NOT written to a real servo by the arm programs yet
# (pc_arm/bench.py writes register 48 for one bare servo only, with a number you give it): TODO write it for ids 21 and 22 once bench.py has shown how the HD1910 obeys register 48.
SHOULDER_LIMIT_A = W.P.SHOULDER_TORQUE_LIMIT_NM/0.6237611235                  # N m / (N m per A, the fit's kt) = 1.12 A
LIMITS = {21: SHOULDER_LIMIT_A, 22: SHOULDER_LIMIT_A, 31: 0.75, 32: 0.75, 0: 0.6}      # A, motor current. 0 = all the others (lesson 21)


class Servo:
    def __init__(self, rng, level, play=None):
        u = lambda a, b: float(rng.uniform(a, b))
        mix = u(0, 1)
        f = {k: FITS[0][k]*(1 - mix) + FITS[1][k]*mix for k in FITS[0]}
        wide = max(level, 0.0)
        self.f = f
        self.fric = u(0.9, 1.3) if wide <= 1 else u(0.8, 1.6)         # XGO trains with 0.9 to 1.3
        self.gain = math.exp(float(rng.normal(0, 0.05))*wide)
        self.play = math.radians((u(0.1, 0.5) if wide <= 1 else u(0.2, 1.0)) if play is None else play)/2
        self.delay = u(0.0, 0.010)
        self.th = self.w = self.tau = self.motor = 0.0
        self.line, self.target, self.sample, self.want, self.duty = [], None, 0.0, 0.0, 0.0


class RealWorld(W.World):
    """World, with XGO's servos. P = the P setting all servos have at the start."""
    def __init__(self, blocks, seed=0, level=1.0, radial=False, start=None, V=7.2, P=32, play=None, ideal=(), more=0.0, amps=None, cap=None, supply=5.0):
        super().__init__(blocks, seed, level, radial, start, V)
        import numpy as np
        rng = np.random.default_rng(seed + 900001)
        self.ratio = [self.cfg[j].get("ratio", 1.0) for j in P_JOINTS]      # servo turns per joint turn (shoulder 2)
        self.ref = [math.radians(self.cfg[j].get("ref_deg", 0.0)) for j in P_JOINTS]
        self.motors = {sid: Servo(rng, level, play) for sid in self.servos}
        self.V = V*(1 + float(rng.normal(0, 0.015))*min(level, 1))
        # limits (chat of 28 November): DPS-150 at 6.0 V and 5.0 A, 0.6 A per servo. amps = motor current limit (register 44, or the servo's own
        # current loop), cap = the torque limit register 48 as a part of full voltage. Which of the two the HD1910 obeys is not known yet.
        self.cap, self.supply = (MAX_PWM if cap is None else min(cap, MAX_PWM)), supply
        self.amps = {sid: (amps.get(sid, amps.get(0)) if isinstance(amps, dict) else amps) for sid in self.servos}
        self.most = dict.fromkeys(self.servos, 0.0)                    # biggest motor current seen, A
        self.full = dict.fromkeys(self.servos, 0.0)                    # seconds spent at the limit
        self.most_total = self.total_now = 0.0                         # biggest current out of the supply
        self.sag = float(rng.uniform(0.0, 0.2))*min(level, 1)          # volts lost per N m of total torque (XGO's range)
        self.load = 0.0
        for sid, s in self.servos.items():
            m, q = self.motors[sid], self.d.qpos[self.qa[s["j"]]]
            m.th = self.ratio[s["j"]]*q                                # the rotor angle, on the SERVO's shaft (shoulder: 2x the arm)
            s["P"], s["cap"] = P, self.cap
            m.target = s["goal"]
            if "friction" in ideal:
                m.fric = 0.0
            if "play" in ideal:
                m.play = 0.0
            if "spread" in ideal:
                m.gain = 1.0
        pq, pv = S.pinion_adr(self.m)                                  # the shoulder's servo side: Servo (below) carries the rotors' inertia and friction itself
        self.m.dof_armature[pv] = self.m.dof_frictionloss[pv] = self.m.dof_damping[pv] = 0.0
        for k in range(6):                                             # the motors' own inertia is in Servo now
            self.m.dof_armature[self.da[k]] = 0.0002
            # the bearing on the arm's side of the play: nobody publishes it. With none at all, yaw swings in its play forever
            self.m.dof_frictionloss[self.da[k]] = float(rng.uniform(0.0005, 0.006))
        self.first = True
        # errors nobody publishes (more = 0: none, 1: likely, 2: bad). Wrist lens: focal length, center, bending. Servo sensors: a wobble
        # once per turn. Printed parts: link lengths.
        r2 = np.random.default_rng(seed + 910001)
        self.more = more
        self.lens = dict(f=1 + float(r2.normal(0, 0.02))*more, cx=float(r2.normal(0, 3))*more, cy=float(r2.normal(0, 3))*more, k1=float(r2.normal(0, 0.04))*more)
        self.wob = [(math.radians(float(r2.uniform(0, 0.25))*more), float(r2.uniform(0, 2*math.pi))) for _ in range(5)] + [(0.0, 0.0)]
        self.links = [float(r2.normal(0, 0.15))*more for _ in range(3)]
        self.pad_mm = float(r2.normal(0, 0.15))*more
        self.flex = [0.0] + [float(r2.uniform(0, 0.5))*more for _ in range(3)] + [0.0, 0.0]      # degrees per N m: printed arms bend, and no sensor sees it
        self.tilt = [math.radians(float(r2.normal(0, 0.15))*more) for _ in range(2)]             # the table against the arm's base
        for g in range(self.m.ngeom):                                  # in world.py the fingers pass through the table. Here they do not
            if self.m.geom(g).name == "table" or self.m.geom(g).name.startswith("step"):
                self.m.geom_conaffinity[g] |= 2
                self.m.body_conaffinity[self.m.geom_bodyid[g]] |= 2
                x, y, z = self.m.geom_pos[g]
                self.m.geom_pos[g][2] += self.table_z(1000*x, 1000*y)/1000
                a, b = -math.atan(self.tilt[0])/2, math.atan(self.tilt[1])/2
                q = np.zeros(4)
                W.mujoco.mju_mulQuat(q, np.array([math.cos(a), 0, math.sin(a), 0]), np.array([math.cos(b), math.sin(b), 0, 0]))
                self.m.geom_quat[g] = q
                self.m.geom_sameframe[g] = 0                           # or MuJoCo ignores the turn
                self.m.geom_solref[g] = [0.004, 1]
        if more:
            for name, mm in zip(("fore", "wrist", "roll"), self.links):
                self.m.body_pos[self.m.body(name).id][0] += mm/1000
            for g in self.pads:
                self.m.geom_pos[g][0] += self.pad_mm/1000
            W.mujoco.mj_forward(self.m, self.d)

    def pin(self):
        """MuJoCo lets things creep down a slope of 0.1 degrees. Real friction holds them: whatever stands still untouched stays there."""
        d, np = self.d, W.np
        if not hasattr(self, "_free"):
            self._free = [(self.m.joint(f"block{k}_free").qposadr[0], self.m.joint(f"block{k}_free").dofadr[0], self.m.body(f"block{k}").id) for k in range(len(self.blocks))]
            self._spot, self._last = [None]*len(self._free), [None]*len(self._free)
        touched = set()
        for c in range(d.ncon):
            g1, g2 = d.contact.geom1[c], d.contact.geom2[c]
            b1, b2 = self.m.geom_bodyid[g1], self.m.geom_bodyid[g2]
            if b1 and b2:                                              # (two moving things: a finger and a block, or two blocks)
                touched |= {b1, b2}
        for k, (a, v, body) in enumerate(self._free):
            here = d.qpos[a:a+7].copy()
            # still = in the last 10 ms it moved less than 0.05 mm sideways, 0.3 mm up or down, and hardly turned (its speed says little: it may vibrate)
            old, last = self._spot[k], self._last[k]
            still = body not in touched and last is not None and abs(here[:2] - last[:2]).max() < 5e-5 and abs(here[2] - last[2]) < 3e-4                 and abs(here[3:] - last[3:]).max() < 0.0015
            self._last[k] = here
            if still and old is not None and abs(here[:3] - old[:3]).max() < 0.0004:
                d.qpos[a:a+7] = old
                d.qvel[v:v+6] = 0
                self._last[k] = old
            else:
                self._spot[k] = here if still else None

    def table_z(self, x, y):
        """How high the table is at (x, y) mm, seen from the arm's base."""
        return x*self.tilt[0] + y*self.tilt[1] if hasattr(self, "tilt") else 0.0

    def wobble(self, j, q):
        a, ph = self.wob[j]                                            # (zeroed by eye, so the wobble is 0 at the zero pose)
        out = a*(math.sin(q + ph) - math.sin(ph))
        if self.flex[j]:
            out -= math.radians(self.flex[j])*float(self.d.qfrc_bias[self.da[j]])   # servo torque = gravity (there is no shoulder spring in v3)
        return out

    def _pos(self, s):
        q = float(self.d.qpos[self.qa[s["j"]]])
        j = s["j"]
        return int(round(2048 + s["sgn"]*self.ratio[j]*(q - self.zero(j) - self.ref[j] - (self.wobble(j, q) if hasattr(self, "wob") else 0.0))/COUNT)) % 4096

    def picture(self, cam, w, h, depth=False):
        img = super().picture(cam, w, h, depth)
        if cam != "wrist_cam" or depth or not self.more:
            return img
        if not hasattr(self, "_map"):                                  # every pixel of the real picture: where is it in the ideal one?
            np, L = W.np, self.lens
            F = h/2/math.tan(math.radians(W.VAI_FOVY/2))            # VAI_FOVY is the vertical view
            u, v = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
            x, y = (u - w/2 - L["cx"])/(F*L["f"]), (v - h/2 - L["cy"])/(F*L["f"])
            a, b = x.copy(), y.copy()
            for _ in range(8):                                         # x = a (1 + k1 r^2), turned around
                k = 1 + L["k1"]*(a*a + b*b)
                a, b = x/k, y/k
            self._map = ((a*F + w/2 - 0.5).astype(np.float32), (b*F + h/2 - 0.5).astype(np.float32))
        return W.cv2.remap(img, *self._map, W.cv2.INTER_LINEAR, borderMode=W.cv2.BORDER_REPLICATE)

    def run(self, seconds):
        m, d, dt, exp = self.m, self.d, self.dt, math.exp
        servos = [(s, self.motors[sid], self.qa[s["j"]], self.da[s["j"]], self.zero(s["j"])) for sid, s in self.servos.items()]
        applied, qpos, qvel, mj_step = d.qfrc_applied, d.qpos, d.qvel, W.mujoco.mj_step
        sid_of = {id(s): sid for sid, s in self.servos.items()}
        if self.first:
            for s, mo, a, v, z in servos:
                mo.th = self.ratio[s["j"]]*float(qpos[a])
            self.first = False
        for _ in range(max(1, int(round(seconds/dt)))):
            tau = [0.0]*6
            volts, total = self.V - self.sag*min(self.load, 2.0), 0.0
            if self.total_now > self.supply:                           # the supply holds its current, so the voltage falls
                volts *= max(0.5, self.supply/self.total_now)
            drawn = 0.0
            fresh = self.n % 2 == 0                                    # the servo looks at its sensor 1000 times a second
            for s, mo, a, v, z in servos:
                r = self.ratio[s["j"]]
                f, qj, q, qd = mo.f, float(qpos[a]), r*float(qpos[a]), r*float(qvel[v])      # q, qd: on the servo's own shaft (the shoulder turns twice per arm turn)
                if s["goal"] != (mo.line[-1][1] if mo.line else mo.target):
                    mo.line.append((self.t + mo.delay, s["goal"]))
                while mo.line and mo.line[0][0] <= self.t:
                    mo.target = mo.line.pop(0)[1]
                if fresh:
                    pos = round(2048 + s["sgn"]*r*(qj - z - self.ref[s["j"]] - self.wobble(s["j"], qj))/COUNT)
                    e = mo.target - pos
                    if abs(e) <= 1:
                        e = 0
                    duty = s["P"]*ERROR_GAIN*f["ratio"]*mo.gain*e*COUNT*s["sgn"]
                    mo.want, lim = duty, self.amps[sid_of[id(s)]]
                    if lim:                                            # the servo's current loop: it can only change the duty
                        mid, room = f["kt"]*mo.w/volts, f["R"]*lim/volts
                        duty = min(max(duty, mid - room), mid + room)
                    mo.duty = min(max(duty, -s["cap"]), s["cap"])
                amp = (volts*mo.duty - f["kt"]*mo.w)/f["R"] if s["torque"] else 0.0
                motor = f["kt"]*amp
                if abs(amp) > self.most[sid_of[id(s)]]:
                    self.most[sid_of[id(s)]] = abs(amp)
                if s["torque"] and abs(mo.want) > abs(mo.duty) + 0.02:
                    self.full[sid_of[id(s)]] += dt
                drawn += max(0.0, amp*mo.duty) + (0.02 if s["torque"] else 0.0)
                gap = mo.th - q
                wind = gap - mo.play if gap > mo.play else gap + mo.play if gap < -mo.play else 0.0
                if wind:
                    push = K_GEAR*wind + C_GEAR*(mo.w - qd)
                    if push*wind < 0:
                        push = 0.0
                else:
                    push = 0.01*(mo.w - qd)                            # oil in the play (XGO's number)
                ext, w = -push, mo.w
                # BAM M6: how much the gears can hold back right now
                g = abs(ext*f["le"] - motor*f["lm"])
                st = exp(-(abs(w)/f["ws"])**f["alpha"])
                hold = f["base"] + g + st*(f["strib"] + abs(ext*f["les"] - motor*f["lms"]))
                if ext*motor < 0:
                    hold += st*(f["leq"]*ext*ext if abs(ext) < abs(motor) else f["lmq"]*motor*motor)
                hold *= mo.fric
                free = motor + ext - f["visc"]*w
                stop = -w*f["J"]/dt - free
                mo.w = w + dt/f["J"]*(free + min(max(stop, -hold), hold))
                mo.th += dt*mo.w
                mo.motor = motor
                tau[s["j"]] += push*r*(S.SH_EFF if r > 1 else 1.0)           # the arm gets r x eff x the shaft torque
                total += abs(motor)
            self.load = total
            self.total_now = drawn
            if drawn > self.most_total:
                self.most_total = drawn
            for k in range(6):
                applied[self.da[k]] = tau[k]
            mj_step(m, d)
            self.t += dt
            self.n += 1
            if self.n % 20 == 0:
                if self.more:
                    self.pin()
                for g in self.pads:
                    R, c, sz = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g], m.geom_size[g]
                    self.lowest_pad_mm = min(self.lowest_pad_mm, 1000*(c[2] - W.np.abs(R[2]*sz).sum()))
            if self.on_step and self.n % 80 == 0:
                self.on_step(self)

    # ------------------------------------------------ the settings pairing.py can read, and the temporary gains XGO writes (50, 51)
    def _regs(self, sid, addr, n):
        if addr in (21, 50):
            return bytes([self.servos[sid]["P"], 10, 0, 0])[:n]
        if addr == W.P.ADDR_GOAL:
            return self.servos[sid]["goal"].to_bytes(2, "little")[:n]
        if addr == 48:
            return int(self.servos[sid]["cap"]*1000).to_bytes(2, "little")[:n]
        if addr == W.P.ADDR_PRESENT:                                   # 56 position ... 62 volts ... 69 current (6.5 mA steps)
            mo = self.motors[sid]
            amp = (self.V*mo.duty - mo.f["kt"]*mo.w)/mo.f["R"] if self.servos[sid]["torque"] else 0.0
            c = min(2047, int(abs(amp)/0.0065)) | (0x8000 if amp < 0 else 0)
            return (super()._regs(sid, addr, 7) + bytes([30, 0, 0, 0, 0, 0]) + c.to_bytes(2, "little"))[:n]
        return super()._regs(sid, addr, n)

    def write(self, data):
        raw = data.lstrip(b"\xff")
        P = W.P
        if raw[2] == P.SYNC_WRITE and raw[3] == 48:
            p = raw[4:-1]
            for k in range(1, len(p), 3):
                self.servos[p[k]]["cap"] = min(MAX_PWM, (p[k + 1] | p[k + 2] << 8)/1000)
            self.out = b""
            return
        if raw[2] in (P.WRITE, P.SYNC_WRITE) and raw[3] == 50:
            p = raw[4:-1]
            if raw[2] == P.WRITE:
                self.servos[raw[0]]["P"] = p[0]
            else:
                for k in range(1, len(p), p[0] + 1):
                    self.servos[p[k]]["P"] = p[k + 1]
            self.out = b""
            return
        super().write(data)
