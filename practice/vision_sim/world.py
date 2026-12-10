"""The simulated world: the arm, blocks, the table, the A010 and the Grove Vision AI V2.

The controller (eyes.py, brain.py) may only use what a real one has: servo messages, A010 byte packets and
Vision AI text lines. It never reads the block positions. This file also adds errors nobody tells it about.
"""
import base64
import json
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(HERE, "..", "mujoco_lesson"))
from common import *                                  # Duet's model and servo model (read only)
HERE = os.path.dirname(os.path.abspath(__file__))     # (common has its own HERE)
import cv2
import pairing as P

LIFT_M = LIFT/1000
COLORS = {"red": (0.80, 0.08, 0.08), "green": (0.10, 0.60, 0.15), "blue": (0.10, 0.25, 0.85),
          "grey": (0.42, 0.42, 0.44)}                   # grey: a pillar to carry over (xfer.py); the Vision AI ignores it
CLASSES = ["red", "green", "blue"]                       # what the Vision AI model knows (not the grey pillar)
A010_N, A010_FOV = 100, (70.0, 60.0)                  # pixels, degrees (long side along the table's y)
from vai import CX, CY, K as VAI_K, VAI_FOVY, VAI_H, VAI_W   # the Vision AI picture: 640 x 480


class Errors:
    """What is wrong with the real thing. Drawn from the seed; the controller does not see this."""
    def __init__(self, rng, level=1.0):
        n = lambda s: float(rng.normal(0, s))*level
        self.a010_mm, self.a010_deg = [n(1.5) for _ in range(3)], [n(0.4) for _ in range(3)]
        self.wrist_mm, self.wrist_deg = [n(0.7) for _ in range(3)], [n(0.7) for _ in range(3)]
        self.kp = float(np.clip(8.0*math.exp(n(0.15)), 5.5, 12))       # servo stiffness (controller thinks 8)
        self.zero_deg = [n(0.25) for _ in range(5)] + [0.0]            # joints zeroed by eye
        self.friction = float(np.clip(0.35 + n(0.06), 0.2, 0.5))
        self.depth_noise, self.miss, self.jitter = 0.01*level, 0.05*level, 1.0*VAI_K*level


def model_xml(blocks, err):
    xml = open(SIM_XML).read()

    def swap(a, b):
        nonlocal xml
        assert a in xml, a
        xml = xml.replace(a, b, 1)
    swap('<body name="base" pos="0 0 0.0000">', f'<body name="base" pos="0 0 {LIFT_M:.4f}">')
    swap('integrator="implicitfast"/>', 'integrator="implicitfast" cone="elliptic" impratio="10"/>')
    swap('meshdir="meshes"', 'meshdir="' + SIM_MESHES.replace("\\", "/") + '"')
    swap('pos="0.12 0.0 0.425"', f'pos="0.12 0.0 {0.425 + LIFT_M}"')
    swap("<worldbody>", '<visual><global offwidth="1280" offheight="960"/><quality shadowsize="2048"/>'
         '<headlight ambient="0.35 0.35 0.35" diffuse="0.35 0.35 0.35" specular="0 0 0"/></visual>\n  <worldbody>')
    xml = xml.replace('friction="0.35 0.005 0.0001"', f'friction="{err.friction:.3f} 0.005 0.0001"')
    out = ""
    for k, b in enumerate(blocks):
        w, h = b["w"]/2000, b["h"]/2000
        a = math.radians(b["yaw"])/2
        r, g, bl = COLORS[b["color"]]
        out += (f'<body name="block{k}" pos="{b["x"]/1000:.5f} {b["y"]/1000:.5f} {h + 0.0002:.5f}" quat="{math.cos(a):.6f} 0 0 {math.sin(a):.6f}">'
                f'<freejoint name="block{k}_free"/><geom name="block{k}" type="box" size="{w} {w} {h}" mass="{8*w*w*h*1240:.5f}" '
                f'rgba="{r} {g} {bl} 1" friction="{err.friction:.3f} 0.005 0.0001" condim="4" contype="1" conaffinity="3" '
                f'solref="0.004 1" solimp="0.95 0.99 0.0005"/></body>')
    swap("</worldbody>", out + "\n  </worldbody>")
    return xml


def small_rotation(deg):
    q = np.zeros(4)
    mujoco.mju_euler2Quat(q, np.radians(deg), "xyz")
    return q


class World:
    """Also the servo bus: pairing.py writes packets to it, and time.sleep runs the physics."""
    def __init__(self, blocks, seed=0, level=1.0, radial=False, start=None, V=7.2):
        self.rng = np.random.default_rng(seed)
        self.blocks, self.seed, self.level, self.radial, self.V = blocks, seed, level, radial, V
        self.err = Errors(self.rng, level)
        self.m = mujoco.MjModel.from_xml_string(model_xml(blocks, self.err))
        S.set_payload(self.m, 0.0)
        self.d = mujoco.MjData(self.m)
        self.qa, self.da = S.qadr(self.m), S.dadr(self.m)
        m = self.m
        for cam, mm, deg in (("a010", self.err.a010_mm, self.err.a010_deg), ("wrist_cam", self.err.wrist_mm, self.err.wrist_deg)):
            c = m.camera(cam).id
            m.cam_pos[c] += np.array(mm)/1000
            q = np.zeros(4)
            mujoco.mju_mulQuat(q, m.cam_quat[c].copy(), small_rotation(deg))
            m.cam_quat[c] = q
        m.cam_fovy[m.camera("wrist_cam").id] = VAI_FOVY            # the 640 x 480 view (the model file may still say 39)
        self.cfg = json.loads(json.dumps(P.DEFAULT))
        self.servos = {sid: dict(j=k, sgn=sgn, goal=2048, torque=0, err=0)
                       for k, j in enumerate(P.JOINT_ORDER) for sid, sgn in self.cfg[j]["motors"]}
        start = start or dict(P.HOME)
        set_pose_keep(self, [start[j] for j in P.JOINT_ORDER])
        self.t, self.out, self.reads = 0.0, b"", 0
        self.lowest_pad_mm, self.on_frame, self.on_step = 1e9, None, None
        self.tickers = []                                     # called every 20 ms: what a background thread on the PC would do
        self.tick_steps = 40                                  # steps between ticker calls (40 x 0.5 ms = 20 ms; ToolStream may ask for 10 ms)
        self.pads = [m.geom(n).id for n in ("pad_jaw", "pad_jaw2")]
        self._r = {}
        self.look_option = mujoco.MjvOption()
        self.look_option.sitegroup[:] = 0                     # do not draw the grip point marker: a camera cannot see it
        self.dt, self.n = m.opt.timestep, 0

    # ---------------------------------------------------------------- physics
    def zero(self, j):
        return math.radians(self.err.zero_deg[j])

    def run(self, seconds):
        m, d = self.m, self.d
        lim = S.KT/S.RW*self.V
        for _ in range(max(1, int(round(seconds/self.dt)))):
            tau = np.zeros(6)
            for s in self.servos.values():
                if s["torque"]:
                    q, qd = d.qpos[self.qa[s["j"]]], d.qvel[self.da[s["j"]]]
                    c = self.cfg[P.JOINT_ORDER[s["j"]]]
                    goal = math.radians(P.counts_to_deg(s["goal"], s["sgn"], 0, c.get("ratio", 1.0), c.get("ref_deg", 0.0))) + self.zero(s["j"])
                    r = c.get("ratio", 1.0)                       # shoulder: the servo sees 2x the error and 2x the speed, and its torque is 2 x 0.95 at the arm
                    e, w = r*(goal - q), r*qd
                    t = self.err.kp*e - S.KV*w
                    hi, lo = S.KT/S.RW*(self.V - S.KT*w), S.KT/S.RW*(-self.V - S.KT*w)
                    cap = min(lim, S.TORQUE_LIMIT_SHOULDER_NM) if r > 1 else lim
                    tau[s["j"]] += min(max(t, lo, -cap), hi, cap)*r*(S.SH_EFF if r > 1 else 1.0)
            for k in range(6):
                d.qfrc_applied[self.da[k]] = tau[k]
            mujoco.mj_step(m, d)
            self.t += self.dt
            self.n += 1
            if self.n % 20 == 0:
                for g in self.pads:
                    R, c, sz = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g], m.geom_size[g]
                    self.lowest_pad_mm = min(self.lowest_pad_mm, 1000*(c[2] - np.abs(R[2] * sz).sum()))
            if self.on_step and self.n % 80 == 0:
                self.on_step(self)
            if self.tickers and self.n % self.tick_steps == 0:
                for f in list(self.tickers):
                    f()

    # ---------------------------------------------------------------- servo bus (what pairing.py talks to)
    def _pos(self, s):
        q = self.d.qpos[self.qa[s["j"]]] - self.zero(s["j"])
        c = self.cfg[P.JOINT_ORDER[s["j"]]]
        return int(round(P.deg_to_counts(math.degrees(q), s["sgn"], 0, c.get("ratio", 1.0), c.get("ref_deg", 0.0)))) % 4096

    def _reply(self, sid, params):
        body = bytes([sid, len(params) + 2, self.servos[sid]["err"]]) + params
        self.out += b"\xff\xff" + body + bytes([P.checksum(body)])

    def _regs(self, sid, addr, n):
        if addr == P.ADDR_PRESENT:
            p = self._pos(self.servos[sid])
            return bytes([p & 255, p >> 8, 0, 0, 0, 0, int(self.V*10)])[:n]
        return bytes([self.servos[sid]["torque"]]) if addr == P.ADDR_TORQUE else bytes([32, 0])[:n]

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
        elif ins == P.READ:
            self.reads += 1
            self._reply(sid, self._regs(sid, p[0], p[1]))
        elif ins == P.SYNC_READ:
            for i in p[2:]:
                self._reply(i, self._regs(i, p[0], p[1]))

    def read(self, n):
        r, self.out = self.out[:n], self.out[n:]
        return r

    # ---------------------------------------------------------------- pictures
    def picture(self, cam, w, h, depth=False):
        key = (w, h)
        if key not in self._r:
            self._r[key] = mujoco.Renderer(self.m, h, w)
        r = self._r[key]
        if depth:
            r.enable_depth_rendering()
        r.update_scene(self.d, cam, self.look_option)
        out = r.render().copy()
        if depth:
            r.disable_depth_rendering()
        return out

    # ---------------------------------------------------------------- truth: for scoring and pictures only
    def truth(self):
        out = []
        for k, b in enumerate(self.blocks):
            x = self.d.body(f"block{k}")
            R = x.xmat.reshape(3, 3)
            yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
            out.append(dict(b, x=1000*x.xpos[0], y=1000*x.xpos[1], z=1000*x.xpos[2], yaw=(yaw + 45) % 90 - 45, upright=bool(R[2, 2] > 0.995)))
        return out

    def nudge(self, k, dx, dy):
        a = self.m.joint(f"block{k}_free").qposadr[0]
        self.d.qpos[a:a+2] += np.array([dx, dy])/1000
        mujoco.mj_forward(self.m, self.d)

    # ---------------------------------------------------------------- save and load (for driving it one command at a time)
    def save(self, path):
        d = self.d
        json.dump(dict(blocks=self.blocks, seed=self.seed, level=self.level, radial=self.radial, qpos=d.qpos.tolist(), qvel=d.qvel.tolist(),
                       warm=d.qacc_warmstart.tolist(), t=self.t, lowest=self.lowest_pad_mm, rng=self.rng.bit_generator.state,
                       servos={str(k): v for k, v in self.servos.items()}), open(path, "w"))

    @classmethod
    def load(cls, path):
        s = json.load(open(path))
        w = cls(s["blocks"], s["seed"], s["level"], s["radial"])
        w.d.qpos[:], w.d.qvel[:], w.d.qacc_warmstart[:] = s["qpos"], s["qvel"], s["warm"]
        w.t, w.lowest_pad_mm, w.servos = s["t"], s["lowest"], {int(k): v for k, v in s["servos"].items()}
        w.rng.bit_generator.state = s["rng"]
        mujoco.mj_forward(w.m, w.d)
        return w


def set_pose_keep(w, deg):
    for k, (a, v) in enumerate(zip(w.qa, deg)):
        w.d.qpos[a] = math.radians(v)
    S.mirror_fingers(w.m, w.d)
    mujoco.mj_forward(w.m, w.d)


class Clock:
    def __init__(self, world):
        self.w = world

    def sleep(self, seconds):
        self.w.run(seconds)


# ==================================================================== the two cameras, as their real byte streams
class A010Port:
    """Looks like the A010's USB serial port. Understands AT+UNIT, and sends its frame packets."""
    def __init__(self, world):
        self.w, self.buf, self.unit, self.frames = world, bytearray(), 0, 0
        n, (fh, fv) = A010_N, A010_FOV
        self.H = 330
        self.W = int(round(self.H*math.tan(math.radians(fh/2))/math.tan(math.radians(fv/2))))
        x = (np.arange(self.W) + 0.5)/self.W*2 - 1
        y = (np.arange(self.H) + 0.5)/self.H*2 - 1
        self.slant = np.sqrt(1 + (x[None, :]*math.tan(math.radians(fh/2)))**2 + (y[:, None]*math.tan(math.radians(fv/2)))**2)

    def write(self, data):
        for line in data.decode(errors="ignore").split("\r"):
            if line.startswith("AT+UNIT="):
                self.unit = int(line.split("=")[1])

    def reset_input_buffer(self):
        self.buf.clear()

    def _frame(self):
        w = self.w
        w.run(0.1)                                                    # 10 frames a second
        mm = w.picture("a010", self.W, self.H, depth=True)*1000.0
        if w.radial:
            mm = mm*self.slant
        mm = cv2.resize(mm.astype(np.float32), (A010_N, A010_N), interpolation=cv2.INTER_AREA)   # edge pixels mix, like the real one
        mm = mm*(1 + w.rng.normal(0, w.err.depth_noise, mm.shape))
        raw = (mm/self.unit) if self.unit else 5.1*np.sqrt(np.maximum(mm, 0))
        raw = np.clip(np.round(raw), 0, 255).astype(np.uint8)
        raw[mm < 150] = 255                                           # too near: no reading
        body = bytes(16) + raw.tobytes()
        head = b"\x00\xff" + len(body).to_bytes(2, "little")
        self.frames += 1
        return head + body + bytes([sum(head + body) & 0xFF, 0xDD])

    def read(self, n):
        if len(self.buf) < n:
            self.buf += self._frame()
        out = bytes(self.buf[:n])
        del self.buf[:n]
        return out


class VisionAIPort:
    """Looks like the Grove Vision AI V2's serial port. The board's neural network is replaced by a colour finder with
    jitter and missed detections: this tests everything AROUND the network, not how well a trained network sees."""
    def __init__(self, world):
        self.w, self.image, self.on = world, False, False

    def write(self, data):
        for line in data.decode().split("\r"):
            if line.startswith("AT+INVOKE="):
                self.on, self.image = True, line.split(",")[-1] == "0"
            elif line.startswith("AT+BREAK"):
                self.on = False

    def detect(self, rgb):
        w, out = self.w, []
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        for c, name in enumerate(CLASSES):
            lo, hi = {"red": (-8, 8), "green": (45, 85), "blue": (100, 130)}[name]
            hue = hsv[..., 0].astype(int)
            hue = np.where(hue > 150, hue - 180, hue)
            mask = ((hue >= lo) & (hue <= hi) & (hsv[..., 1] > 130) & (hsv[..., 2] > 25)).astype(np.uint8)
            n, _, st, _ = cv2.connectedComponentsWithStats(mask)
            for k in range(1, n):
                x, y, bw, bh, area = st[k]
                if area < 60*VAI_K**2 or w.rng.random() < w.err.miss:
                    continue
                x1, y1, x2, y2 = np.array([x, y, x + bw, y + bh]) + w.rng.normal(0, w.err.jitter, 4)
                x1, x2 = [float(np.clip(v, 0, VAI_W)) for v in (x1, x2)]
                y1, y2 = [float(np.clip(v, 0, VAI_H)) for v in (y1, y2)]
                out.append([round((x1 + x2)/2), round((y1 + y2)/2), round(x2 - x1), round(y2 - y1),
                            int(np.clip(88 + w.rng.normal(0, 4), 50, 99)), c])
        return out

    def readline(self):
        if not self.on:
            return b""
        self.w.run(0.12)                                              # about 8 pictures a second
        rgb = self.w.picture("wrist_cam", VAI_W, VAI_H)
        data = dict(count=1, perf=[7, 45, 2], boxes=self.detect(rgb))
        if self.image:
            data["image"] = base64.b64encode(cv2.imencode(".jpg", rgb[..., ::-1])[1].tobytes()).decode()
            self.w.run(len(data["image"])/92_000)                      # the picture itself crosses the 921600 baud link: about 92 kB a second
        return b"\r" + json.dumps(dict(type=1, name="INVOKE", code=0, data=data)).encode() + b"\n"
