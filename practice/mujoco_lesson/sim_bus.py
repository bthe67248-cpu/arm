"""A pretend USB adapter. Duet's pairing.py sends it real servo packets, and it moves the MuJoCo arm.
pairing.py is not changed: only its bus and its clock (time.sleep) are swapped, and its config path."""
import json
import tempfile

from common import *
import pairing as P


class SimBus:
    def __init__(self, start_deg, V=7.2, held_until=0.0, ignore_limits=False, reply_delay=0.0):
        self.m = S.load(payload=0.0)
        if ignore_limits:
            self.m.jnt_limited[:] = 0
        self.d = mujoco.MjData(self.m)
        self.V, self.t, self.held_until, self.reply_delay = V, 0.0, held_until, reply_delay
        self.q0 = np.radians([start_deg[j] for j in P.JOINT_ORDER])
        set_pose(self.m, self.d, self.q0)
        self.qa, self.da = S.qadr(self.m), S.dadr(self.m)
        self.cfg = json.loads(json.dumps(P.DEFAULT))
        self.servos = {}                                  # id -> joint, direction, register values
        for k, j in enumerate(P.JOINT_ORDER):
            for sid, sgn in self.cfg[j]["motors"]:
                self.servos[sid] = dict(j=k, sgn=sgn, goal=2048, torque=0, err=0)
        self.out, self.reads, self.trace, self.goals = b"", 0, [], []

    # ---------------------------------------------------------------- physics
    def run(self, seconds):
        for _ in range(int(round(seconds/self.m.opt.timestep))):
            tau_j = np.zeros(6)
            peak = 0.0
            for s in self.servos.values():
                q, qd = self.d.qpos[self.qa[s["j"]]], self.d.qvel[self.da[s["j"]]]
                if s["torque"]:
                    c = self.cfg[P.JOINT_ORDER[s["j"]]]
                    goal = math.radians(P.counts_to_deg(s["goal"], s["sgn"], 0, c.get("ratio", 1.0), c.get("ref_deg", 0.0)))   # the joint angle this servo aims at
                    tau = S.joint_torque(s["j"], goal, q, qd, self.V)        # shoulder: the servo sees 2x the error and delivers 2x x 0.95 at the arm
                    tau_j[s["j"]] += tau
                    if s["j"] == 1:
                        peak = max(peak, abs(tau)/(S.R_SH*S.SH_EFF))         # reported as the servo's own torque
            self.d.qfrc_applied[:] = 0
            for k in range(6):
                self.d.qfrc_applied[self.da[k]] = tau_j[k]
            mujoco.mj_step(self.m, self.d)
            self.t += self.m.opt.timestep
            if self.t < self.held_until:                  # a hand (or a stand) holds the arm still
                set_pose(self.m, self.d, self.q0)
            sh = math.degrees(self.d.qpos[self.qa[1]])
            self.trace.append((self.t, sh, math.degrees(self.d.qvel[self.da[1]]), peak,
                               *(tcp_mm(self.m, self.d))))

    def deg(self, joint):
        return math.degrees(self.d.qpos[self.qa[P.JOINT_ORDER.index(joint)]])

    # ---------------------------------------------------------------- the servo's side of the wire
    def _pos(self, s):
        c = self.cfg[P.JOINT_ORDER[s["j"]]]
        return int(round(P.deg_to_counts(math.degrees(self.d.qpos[self.qa[s["j"]]]), s["sgn"], 0, c.get("ratio", 1.0), c.get("ref_deg", 0.0)))) % 4096

    def _reply(self, sid, params):
        body = bytes([sid, len(params) + 2, self.servos[sid]["err"]]) + params
        self.out += b"\xff\xff" + body + bytes([P.checksum(body)])

    def _regs(self, sid, addr, n):
        s = self.servos[sid]
        if addr == P.ADDR_PRESENT:
            p = self._pos(s)
            return bytes([p & 255, p >> 8, 0, 0, 0, 0, int(self.V*10)])[:n]
        if addr == P.ADDR_TORQUE:
            return bytes([s["torque"]])
        return bytes([32, 0])[:n]

    def write(self, data):
        self.out = b""
        data = b"\xff\xff" + data.lstrip(b"\xff")
        sid, ln, ins = data[2], data[3], data[4]
        p = data[5:5 + ln - 2]
        assert P.checksum(data[2:3 + ln]) == data[3 + ln], "bad checksum"
        if ins == P.SYNC_WRITE:
            for k in range(2, len(p), p[1] + 1):
                s = self.servos[p[k]]
                if p[0] == P.ADDR_GOAL:
                    s["goal"] = p[k+1] | (p[k+2] << 8)
                elif p[0] == P.ADDR_TORQUE:
                    s["torque"] = p[k+1]
            if p[0] == P.ADDR_GOAL:
                self.goals.append((self.t, {i: s["goal"] for i, s in self.servos.items()}))
        elif ins == P.READ:
            self.reads += 1
            self._reply(sid, self._regs(sid, p[0], p[1]))
        elif ins == P.SYNC_READ:
            for i in p[2:]:
                self.reads += 1
                self._reply(i, self._regs(i, p[0], p[1]))

    def read(self, n):
        if self.reply_delay:
            self.run(self.reply_delay)                    # a slow adapter: the arm keeps moving while we wait
        r, self.out = self.out[:n], self.out[n:]
        return r


class SimClock:
    """Stands in for the time module inside pairing.py: sleeping runs the physics instead."""
    def __init__(self, bus, on_tick=None):
        self.bus, self.on_tick = bus, on_tick

    def sleep(self, seconds):
        if self.on_tick:
            self.on_tick(self.bus)
        self.bus.run(seconds)


def connect(bus, on_tick=None):
    P.CONFIG = os.path.join(tempfile.gettempdir(), "arm_config_simulation.json")
    P.time = SimClock(bus, on_tick)
    return P.Servos(bus, bus.cfg)
