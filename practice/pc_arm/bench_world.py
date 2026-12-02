"""One pretend servo on the test stand: for bench.py and test_bench.py. PRETEND: nothing here has been compared with a real HD1910M.

It uses the same servo model as the arm's pretend hardware (real_servo.py: BAM M6, the numbers XGO measured), but with one servo, a lever on its horn,
a weight on a string, a kitchen scale under the foot, a hand that pushes, and a heat model. The physics is plain Python (no MuJoCo), so it starts fast.

What it knows:
  the lever     7.5 g, level = 0 degrees on the printed scale, the horn can sit up to 3.6 degrees off the servo's own centre (the spline step is 7.2 degrees)
  a weight      hang(grams, hole_mm): a string at the hole pulls straight down
  a scale       scale(height_mm): the foot lands on a platform that high; it gives a little (about 0.1 mm per newton)
  a hand        hand(N m): a steady twist on the lever
  heat          I x I x R warms it, it cools with a time constant of about 100 s. 2 s of stall: about +2 C
  protection    more than 1 A for 3 s in a row: the servo reports overload and lets go (torque off), like the real one is said to
  its own size  dims(): what a caliper would read (nominal, plus whatever deviation a test sets with set_dims)
"""
import collections
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "vision_sim"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "control"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "cad"))
import pairing as P
import params
import real_servo as RS

STAND, SERVO = params.STAND, params.SERVO
G = 9.80665
COUNT = RS.COUNT
DEG = 360.0/4096
TRAVEL_HARD = (-25.0, 60.0)                    # the lever's real stops in this model (the stand's scale ends; the programs stay far inside them)


def foot_arm_m(th_deg):
    """Horizontal distance from the axis to where the foot touches a platform, metres (same formula as cad/check_test_stand.py)."""
    th = math.radians(th_deg)
    return (STAND["FOOT_R"]*math.cos(th) + STAND["FOOT_D"]*math.sin(th))/1000.0


def contact_angle_deg(height_mm):
    """Lever angle at which the foot's bottom touches a platform height_mm above the table."""
    lo, hi = -40.0, 40.0
    f = lambda d: STAND["H_AX"] + STAND["FOOT_R"]*math.sin(math.radians(d)) - STAND["FOOT_D"]*math.cos(math.radians(d)) - height_mm
    for _ in range(60):
        mid = (lo + hi)/2
        lo, hi = (mid, hi) if f(mid) < 0 else (lo, mid)
    return (lo + hi)/2


class BenchWorld:
    dt = 0.0005

    def __init__(self, sid=11, seed=3, V=6.0, P_=32, mount_deg=2.5, lever_g=7.5, play_deg=None):
        rng = np.random.default_rng(seed)
        self.sid, self.V0, self.rng = sid, V, rng
        self.mo = RS.Servo(rng, 1.0, play_deg)
        self.mo.th = 0.0
        self.mount = math.radians(mount_deg)             # lever angle when the servo reads 2048
        self.th = self.mount                              # the lever's true angle, rad, 0 = level, + = up
        self.qd = 0.0
        self.mo.th = self.th
        self.m_lever, self.cg = lever_g/1000.0, 0.040
        self.J0 = 1.0e-4                                  # lever + horn + screws about the axis, kg m2 (a floor: keeps the gears' spring stable)
        self.mass, self.hole = 0.0, 0.1
        self.scale_th = None                              # lever angle where the foot lands, rad
        self.scale_N = 0.0
        self.hand_tau = 0.0
        self.temp, self.over = 27.0, 0.0
        self.t, self.n, self.out = 0.0, 0, b""
        c0 = self.count()
        self.servos = {sid: dict(err=0, torque=0, goal=c0, P=P_, cap=RS.MAX_PWM)}
        self.line = collections.deque()
        self.target = c0
        self.amp = self.duty = 0.0
        self.volts = V
        self.dims_extra = {}
        self.most_amp = 0.0
        self.reg_writes = []                              # every (addr) written, so a test can prove nothing below 40 was touched

    # ------------------------------------------------ what a test or the pretend user does
    def hang(self, grams, hole_mm):
        self.mass, self.hole = grams/1000.0, hole_mm/1000.0

    def scale(self, height_mm):
        self.scale_th = None if height_mm is None else math.radians(contact_angle_deg(height_mm))

    def hand(self, tau):
        self.hand_tau = tau

    def set_dims(self, **k):
        self.dims_extra.update(k)

    def dims(self):
        """What a caliper reads, mm: nominal plus a deviation from set_dims (a pretend servo is a little off by itself)."""
        d = dict(case_width=SERVO["W"], case_thickness=SERVO["T"], case_length=SERVO["y_top"] - SERVO["y_bot"], horn_diameter=SERVO["horn_d"], horn_height=SERVO["horn_t"],
                 idler_diameter=SERVO["idler_d"], idler_height=SERVO["idler_t"], axis_to_case_end=SERVO["y_top"],
                 hole_spacing_across=2*abs(SERVO["holes"][0][0]), hole_spacing_along=SERVO["holes"][0][1] - SERVO["holes"][2][1], hole_diameter=2.2)
        return {k: round(v + self.dims_extra.get(k, 0.0), 2) for k, v in d.items()}

    def truth(self):
        th = math.degrees(self.th)
        return dict(angle_deg=th, pointer_deg=th, scale_g=1000*self.scale_N/G, temp=self.temp, t=self.t, amp=self.amp, torque=self.servos[self.sid]["torque"],
                    err=self.servos[self.sid]["err"], q=[th], mass_g=1000*self.mass, hole_mm=1000*self.hole, hand=self.hand_tau, dims=self.dims(), writes=sorted(set(self.reg_writes)),
                    goal=self.servos[self.sid]["goal"], play_deg=math.degrees(2*self.mo.play), zero_deg=math.degrees(self.mount))

    # ------------------------------------------------ the physics
    def count(self):
        return int(round(2048 + (self.th - self.mount)/COUNT))

    def run(self, seconds):
        s, mo, f = self.servos[self.sid], self.mo, self.mo.f
        dt, exp = self.dt, math.exp
        for _ in range(max(1, int(round(seconds/dt)))):
            if s["goal"] != (self.line[-1][1] if self.line else self.target):
                self.line.append((self.t + mo.delay, s["goal"]))
            while self.line and self.line[0][0] <= self.t:
                self.target = self.line.popleft()[1]
            volts = self.V0 - 0.15*abs(self.amp)
            if self.n % 2 == 0:                                         # the servo looks at its sensor 1000 times a second
                e = self.target - self.count()
                if abs(e) <= 1:
                    e = 0
                duty = s["P"]*RS.ERROR_GAIN*f["ratio"]*mo.gain*e*COUNT
                mo.want = duty
                mo.duty = min(max(duty, -s["cap"]), s["cap"])
            self.volts = volts
            amp = (volts*mo.duty - f["kt"]*mo.w)/f["R"] if s["torque"] else 0.0
            motor = f["kt"]*amp
            self.amp = amp
            self.most_amp = max(self.most_amp, abs(amp))
            gap = mo.th - self.th
            wind = gap - mo.play if gap > mo.play else gap + mo.play if gap < -mo.play else 0.0
            if wind:
                push = RS.K_GEAR*wind + RS.C_GEAR*(mo.w - self.qd)
                if push*wind < 0:
                    push = 0.0
            else:
                push = 0.01*(mo.w - self.qd)
            ext, w = -push, mo.w
            g_ = abs(ext*f["le"] - motor*f["lm"])
            st = exp(-(abs(w)/f["ws"])**f["alpha"])
            hold = f["base"] + g_ + st*(f["strib"] + abs(ext*f["les"] - motor*f["lms"]))
            if ext*motor < 0:
                hold += st*(f["leq"]*ext*ext if abs(ext) < abs(motor) else f["lmq"]*motor*motor)
            hold *= mo.fric
            free = motor + ext - f["visc"]*w
            stop = -w*f["J"]/dt - free
            mo.w = w + dt/f["J"]*(free + min(max(stop, -hold), hold))
            mo.th += dt*mo.w
            # the lever side
            c = math.cos(self.th)
            tau = push - (self.m_lever*self.cg + self.mass*self.hole)*G*c + self.hand_tau
            now_N = 0.0
            if self.scale_th is not None and self.th < self.scale_th:
                tc = max(0.0, 120.0*(self.scale_th - self.th) - 0.4*self.qd)      # a spring of about 0.1 mm per newton, with damping (a scale does not bounce)
                tau += tc
                now_N = tc/foot_arm_m(math.degrees(self.th))
            self.scale_N += 0.01*(now_N - self.scale_N)                    # the display averages
            lo, hi = (math.radians(a) for a in TRAVEL_HARD)
            if self.th < lo:
                tau += 200.0*(lo - self.th)
            elif self.th > hi:
                tau -= 200.0*(self.th - hi)
            tau -= 0.0005*math.tanh(self.qd/0.02)
            self.qd += dt*tau/(self.J0 + self.mass*self.hole**2)
            self.th += dt*self.qd
            # heat and protection
            self.temp += dt*((amp*amp*f["R"] - (self.temp - 25.0)*0.25)/25.0)
            if s["torque"] and abs(amp) > 1.0:
                self.over += dt
                if self.over > 3.0:
                    s["err"] |= 0x20
                    s["torque"] = 0
            else:
                self.over = 0.0
            if self.temp > 70.0:
                s["err"] |= 0x04
                s["torque"] = 0
            self.t += dt
            self.n += 1

    # ------------------------------------------------ the bus
    def _reply(self, sid, params):
        body = bytes([sid, len(params) + 2, self.servos[sid]["err"]]) + params
        self.out += b"\xff\xff" + body + bytes([P.checksum(body)])

    def _regs(self, sid, addr, n):
        s = self.servos[sid]
        if addr == P.ADDR_PRESENT:
            c = self.count()
            sp = int(round(self.qd/COUNT))
            speed = min(abs(sp), 0x7FFF) | (0x8000 if sp < 0 else 0)
            duty = self.mo.duty if s["torque"] else 0.0
            ld = int(min(1000, abs(duty)*1000)) | (0x400 if duty < 0 else 0)
            cur = min(2047, int(abs(self.amp)/0.0065)) | (0x8000 if self.amp < 0 else 0)
            body = bytes([c & 255, c >> 8, speed & 255, speed >> 8, ld & 255, ld >> 8, int(self.volts*10), int(self.temp), 0, 0, 0, 0, 0]) + cur.to_bytes(2, "little")
            return body[:n]
        if addr in (21, 50):
            return bytes([s["P"], 10, 0, 0])[:n]
        if addr == P.ADDR_GOAL:
            return s["goal"].to_bytes(2, "little")[:n]
        if addr == 48:
            return int(s["cap"]*1000).to_bytes(2, "little")[:n]
        if addr == P.ADDR_TORQUE:
            return bytes([s["torque"]])[:n]
        if addr == 63:
            return bytes([int(self.temp)])[:n]
        if addr == 19:
            return bytes([37])[:n]
        if addr == 28:
            return int(1000/6.5).to_bytes(2, "little")[:n]
        if addr == 38:
            return bytes([200])[:n]
        return bytes(n)

    def write(self, data):
        raw = data.lstrip(b"\xff")
        self.out = b""
        sid, ln, ins = raw[0], raw[1], raw[2]
        p = raw[3:1 + ln]
        if len(raw) < 2 + ln or P.checksum(raw[:1 + ln]) != raw[1 + ln]:
            return
        s = self.servos[self.sid]
        if ins == P.SYNC_WRITE:
            addr, n = p[0], p[1]
            for k in range(2, len(p), n + 1):
                if p[k] != self.sid:
                    continue
                self.reg_writes.append(addr)
                v = p[k + 1:k + 1 + n]
                if addr == P.ADDR_GOAL:
                    s["goal"] = v[0] | v[1] << 8
                elif addr == P.ADDR_TORQUE:
                    s["torque"] = v[0]
                    if v[0]:
                        s["err"] = 0
                elif addr == 48:
                    s["cap"] = min(RS.MAX_PWM, (v[0] | v[1] << 8)/1000)
                elif addr == 50:
                    s["P"] = v[0]
        elif ins == P.WRITE and sid == self.sid:
            self.reg_writes.append(p[0])
            if p[0] == 50:
                s["P"] = p[1]
            elif p[0] == P.ADDR_TORQUE:
                s["torque"] = p[1]
            self._reply(sid, b"")
        elif ins == P.READ and sid == self.sid:
            self._reply(sid, self._regs(sid, p[0], p[1]))
        elif ins == P.SYNC_READ:
            for i in p[2:]:
                if i == self.sid:
                    self._reply(i, self._regs(i, p[0], p[1]))
