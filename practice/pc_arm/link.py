"""Connects the arm to this PC: servo adapter, A010 and Vision AI on three USB ports. TESTED ON PRETEND HARDWARE ONLY.

    arm = connect("fake")                                          the pretend hardware (start fake_usb.py first)
    arm = connect("COM5", a010="COM6", vai="COM7")                 the real one: find_ports.py tells which port is which

Nobody has to measure a stiffness: the arm reads its servos' P setting and the voltage, and XGO's numbers do the rest (lesson 21).

What a PC can do wrong, and what happens here:
  the program crashes, or you press Ctrl+C    the servos hold their last goal (a move is sent in tiny steps, so there is no jump)
  the USB cable falls out                     the program stops with a message, the servos hold, nothing moves when it comes back
  the PC wants to sleep                       it is kept awake while connected
  two programs use the arm                    the second one is refused
  old camera pictures pile up                 a reader keeps only the newest, and every look starts with a fresh one
  the servo power goes off                    nothing on the PC can help: THE ARM FALLS
"""
import ctypes
import json
import os
import sys
import threading
import time as clock

PC_ARM = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(PC_ARM, "..", "vision_sim"))
import serial

import brain
from brain import *
import calib
import real_servo
import steady

FAKE = dict(servos="socket://127.0.0.1:7001", a010="socket://127.0.0.1:7002", vai="socket://127.0.0.1:7003")
CONFIG = os.path.abspath(os.path.join(PC_ARM, "..", "arm_config.json"))
PORTS = os.path.join(PC_ARM, "ports.json")
CALIBRATION = os.path.join(PC_ARM, "calibration.json")    # made by: run_pc.py COM5 calibrate
LIMITS = real_servo.LIMITS                                # A per servo, at 6.0 V (your plan of 28 November, shoulder and elbow raised: lesson 21)
_gravity = P.gravity_ff


class Unplugged(P.ServoError):
    pass


class Stopped(P.ServoError):
    """You asked it to stop. It holds still."""


def open_port(name, baud, timeout):
    try:
        return serial.serial_for_url(name, baudrate=baud, timeout=timeout)
    except (serial.SerialException, OSError) as e:
        t = str(e)
        if "PermissionError" in t or "Access is denied" in t:
            raise Unplugged(f"{name} is already open in another program. Close that one first.") from None
        if "refused" in t or "10061" in t or "FileNotFoundError" in t:
            hint = "Start fake_usb.py first." if "socket" in name else "Is it plugged in? Run find_ports.py."
            raise Unplugged(f"{name} is not there. {hint}") from None
        raise Unplugged(f"{name} could not be opened: {t}") from None


class PcBus:
    """The servo adapter. Every USB problem becomes a ServoError, which stops a move and leaves the servos holding."""
    def __init__(self, name, timeout=0.06):
        self.name, self.dead, self.echo = name, False, False
        self.s = open_port(name, P.BAUD, timeout)
        ask = P.packet(11, P.READ, bytes([P.ADDR_PRESENT, P.PRESENT_LEN]))     # does this adapter repeat what it is sent?
        try:
            if "socket" in name:
                self.read(4)                              # the pretend hardware says BUSY
            for _ in range(3):
                self.write(ask)
                if self.read(len(ask)) == ask:
                    self.echo = True
                self.read(64)                             # (wait until everything is in)
        except Unplugged:
            self.s.close()
            raise

    def _try(self, f):
        if self.dead:
            raise Unplugged("the servo adapter was unplugged. Plug it in and start the program again.")
        try:
            return f()
        except (serial.SerialException, OSError):
            self.dead = True
            raise Unplugged("the servo adapter was unplugged; the servos hold where they are") from None

    def write(self, data):
        def send():
            self.s.reset_input_buffer()
            self.s.write(data)
            if self.echo:                                 # take our own words out, or they get mixed up with the next answer
                self.s.read(len(data))
        self._try(send)

    def read(self, n):
        out = self._try(lambda: self.s.read(n))
        if out[:4] == b"BUSY":                            # (pretend hardware only: Windows refuses to open the port at all)
            self.dead = True
            raise Unplugged(f"{self.name} is already open in another program. Close that one first.")
        return out


class LivePort:
    """A camera port with its own reader, so the newest bytes are always here and old pictures are thrown away."""
    def __init__(self, name, baud, keep):
        self.name, self.keep, self.buf, self.dead, self.last = name, keep, bytearray(), False, clock.monotonic()
        self.s = open_port(name, baud, 0.02)
        try:
            self.s.set_buffer_size(rx_size=262144)        # Windows keeps only 4096 bytes otherwise, and one A010 picture is 10000
        except (AttributeError, serial.SerialException):
            pass
        self.cond = threading.Condition()
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        try:
            while True:
                # a COM port knows how many bytes are waiting; the pretend cable only knows "some", so ask it for many
                b = self.s.read(8192 if "socket" in self.name else max(1, min(self.s.in_waiting, 65536)))
                if b:
                    with self.cond:
                        self.buf += b
                        self.last = clock.monotonic()
                        if len(self.buf) > self.keep:
                            del self.buf[:len(self.buf) - self.keep]
                        self.cond.notify_all()
        except Exception:                                 # any read error means the cable or the board is gone
            with self.cond:
                self.dead = True
                self.cond.notify_all()

    def _wait(self, ready, seconds=1.0):
        begin = clock.monotonic()
        end = begin + seconds
        while not ready():
            left = end - clock.monotonic()
            if self.dead:
                raise CameraDead(f"{self.name} was unplugged")
            if left <= 0:
                if clock.monotonic() - max(self.last, self.asked) > 2.5:
                    raise CameraDead(f"{self.name} has stopped sending")
                return False
            self.cond.wait(left)
        return True

    def read(self, n):
        with self.cond:
            self._wait(lambda: len(self.buf) >= n)
            out = bytes(self.buf[:n])
            del self.buf[:n]
            return out

    def readline(self):
        with self.cond:
            if not self._wait(lambda: b"\n" in self.buf):
                return b""
            k = self.buf.index(b"\n") + 1
            out = bytes(self.buf[:k])
            del self.buf[:k]
            return out

    def write(self, data):
        try:
            if self.dead:
                raise OSError
            self.s.write(data)
        except (serial.SerialException, OSError):
            self.dead = True
            raise CameraDead(f"{self.name} was unplugged") from None

    asked = 0.0

    def reset_input_buffer(self):
        with self.cond:
            self.buf.clear()
            self.asked = clock.monotonic()


class PcWorld:
    """What the arm programs call 'the world': the servo bus, the cameras and real time. It cannot see anything else."""
    def __init__(self, servos, a010=None, vai=None, cfg=None):
        self.cfg, self.t0, self.stop, self.on_tick = cfg, clock.monotonic(), threading.Event(), None
        self.bus = PcBus(servos)
        self.a010 = self.vai = None
        try:
            self.a010 = LivePort(a010, 115200, 40_000) if a010 else None
            self.vai = LivePort(vai, 921600, 600_000) if vai else None
        except P.ServoError:
            self.close()
            raise
        self.write, self.read = self.bus.write, self.bus.read

    @property
    def t(self):
        return clock.monotonic() - self.t0

    def run(self, seconds):
        if self.stop.is_set():
            raise Stopped("stopped by you; holding position")
        if self.on_tick:
            self.on_tick()
        clock.sleep(seconds)
        if self.stop.is_set():
            raise Stopped("stopped by you; holding position")

    def close(self):
        for p in (self.bus, self.a010, self.vai):
            try:
                if p:
                    p.s.close()
            except OSError:
                pass
        stay_awake(False)


def stay_awake(on):
    """Windows may not sleep while the arm is holding something up. (It can still be switched off, or lose power.)"""
    if os.name == "nt":
        ctypes.windll.kernel32.SetThreadExecutionState(0x80000000 | (0x00000001 if on else 0))


class FreshDepth(DepthEye):
    fresh = True                                          # False shows what happens without this (see test_pc.py)

    settle = 0.6

    def set_unit(self, u):
        """Pictures already on their way are still measured in the old steps: wait for them to arrive, then throw them away."""
        super().set_unit(u)
        clock.sleep(self.settle)
        self.port.reset_input_buffer()

    def learn_table(self, n=16):
        for wait in (0.6, 1.5, 3.0):
            self.settle = wait
            self.set_unit(3)
            first = self.frames(4)[40:60, 40:60]
            super().learn_table(n)                        # (this may change to finer steps: the distance has to stay the same)
            a, b = float(np.nanmedian(first)), float(np.nanmedian(self.ref[40:60, 40:60]))
            if abs(a - b) < 0.04*a:
                self.settle = 0.6
                return
            self.log(f"   the A010 says {a:.0f} mm, then {b:.0f} mm: trying again, slower")
        raise CameraDead("the A010 gives two different distances to the same table")

    def frames(self, n):
        if self.fresh:
            self.port.reset_input_buffer()                # pictures taken before the arm got here
            self.cam.ser.fresh()
            self.cam.read_frame()                         # this one may have started before we stopped moving
        return super().frames(n)


class FreshWrist(WristEye):
    def look(self, n=3, image=False):
        self.cam.ser.port.reset_input_buffer()
        return super().look(n, image)


class JustMath:
    """Stands in for the wrist camera when there is none: the position math needs its arm model."""
    def __init__(self, *_):
        self.m = S.load(payload=0.0)
        self.d = mujoco.MjData(self.m)


def arrive(arm, close=2.5, far=8.0, patience=2.5):
    """Did it really get there? Waits a little for a slow arm. Far off at the end means that something is in the way."""
    end = clock.monotonic() + patience
    while True:
        q = arm.sv.read_joints()
        off = {j: abs(q[j] - arm.goal[j]) for j in q if j != "gripper"}       # (a closed gripper stops at what it holds)
        worst = max(off, key=off.get)
        if off[worst] < close:
            return
        if clock.monotonic() > end:
            if off[worst] > far:
                raise P.ServoError(f"{worst} did not arrive: it is {off[worst]:.0f} degrees off. Is something in the way? Holding position")
            return
        arm.w.run(0.05)


def take_over(arm, plain_start):
    """Start. If the servos are already holding (an earlier program stopped or crashed), keep their goals, so the arm does not sag."""
    sv = arm.sv
    ids = [m[0] for j in P.JOINT_ORDER for m in sv.cfg[j]["motors"]]
    if all(sv.torque_on_state(sid) for sid in ids):
        if hasattr(arm, "prepare"):
            arm.prepare(write=False)
        goals = {sid: int.from_bytes(sv.read_reg(sid, P.ADDR_GOAL, 2), "little") for sid in ids}
        here = {sid: v["pos"] for sid, v in sv.present_all(ids).items()}
        if max(abs(goals[s] - here[s]) for s in ids) < 115:                    # 10 degrees: otherwise it is not simply holding
            for j in ("shoulder", "elbow"):
                if abs(sv.pair_mismatch_counts(j)) > 8:
                    raise P.ServoError(f"{j}: the two servos of the pair disagree; support the arm and switch off")
            q = {}
            for j in P.JOINT_ORDER:
                (sid, sgn), trim = sv.cfg[j]["motors"][0], sv.cfg[j].get("trim", [0])[0]
                q[j] = P.counts_to_deg(goals[sid], sgn, trim, sv.cfg[j].get('ratio', 1.0), sv.cfg[j].get('ref_deg', 0.0))
            ff = P.gravity_ff(q, 0.0)[0]
            arm.goal = {j: q[j] - ff.get(j, 0.0) for j in q}
            if hasattr(arm, "cal"):                       # the servos' goals are in the servos' own angles
                t = arm.cal.true([arm.goal[j] for j in calib.JOINTS])
                arm.goal.update({j: float(v) for j, v in zip(calib.JOINTS, t)})
            arm.log("the servos are already holding: taking over from there")
            arm.move_joints(dict(P.HOME, gripper=arm.goal["gripper"]))
            arm.move_joints(dict(P.HOME))
            return
    plain_start()


def watch_current(arm, limits, seconds=0.8):
    """The servo's own limit may not mean what we think. So every servo's current is read too (register 69, 6.5 mA steps): one that pushes
    more than its limit plus a quarter for this long stops the move, and the arm holds."""
    sv, since = arm.sv, {}
    arm.amps, arm.temps = {}, {}

    def check_one(sid):
        sv._send(P.packet(sid, P.READ, bytes([P.ADDR_PRESENT, 15])))
        got = sv._status(sid, 15, raise_on_missing=False)
        if got is None:
            return False
        c = int.from_bytes(got[13:15], "little")
        amp = arm.amps[sid] = (c & 0x7FFF)*0.0065
        now = clock.monotonic()
        arm.temps[sid] = got[7]                           # register 63, degrees C. Above its own limit a servo goes limp, and the arm falls
        if got[7] >= (80 if getattr(arm, "parking", False) else 65):
            raise P.ServoError(f"servo {sid} ({sv.joint_of(sid)}) is {got[7]} C hot; holding position. Park it now (run_pc.py PORT park), before it goes limp by itself")
        total = sum(arm.amps.values())
        if total <= 5.0:                                  # all together: the supply gives 5 A, and if its voltage breaks down the arm falls
            since.pop("all", None)
        elif now - since.setdefault("all", now) > seconds:
            since.pop("all", None)
            raise P.ServoError(f"all servos together push with {total:.1f} A; holding position")
        if amp <= 1.25*limits.get(sid, limits[0]):
            since.pop(sid, None)
        elif now - since.setdefault(sid, now) > seconds:
            since.pop(sid, None)
            raise P.ServoError(f"servo {sid} ({sv.joint_of(sid)}) pushes with {amp:.2f} A, its limit is {limits.get(sid, limits[0]):.2f} A; holding position")
        return True
    sv.check_one = check_one


def settings():
    return json.load(open(PORTS)) if os.path.exists(PORTS) else {}


def connect(servos="fake", a010=None, vai=None, stiffness=None, cameras=True, arm_class=brain.Arm, log=print, limits=LIMITS, calibration=None):
    """Opens everything, checks that all eight servos answer, and returns the arm.
    Nothing moves and no torque changes until you call arm.start()."""
    real = servos != "fake"
    if real:
        if not os.path.exists(CONFIG):
            raise SystemExit("No joint has been zeroed yet. Do FIRST_POWER_UP.md first.")
        cfg = json.load(open(CONFIG))
        missing = [j for j, c in cfg.items() if c.get("zero_ok") is not True]
        if missing:
            raise SystemExit(f"Zero these joints first: {', '.join(missing)}")
        if stiffness is not None and not 5 <= stiffness <= 15:
            raise SystemExit("That stiffness is outside 5 to 15 N m per radian. Leave it out: the arm finds it by itself.")
    else:
        servos, a010, vai = FAKE["servos"], FAKE["a010"], FAKE["vai"]
        cfg = json.loads(json.dumps(P.DEFAULT))
    if not cameras:
        a010 = vai = None
    w = PcWorld(servos, a010, vai, cfg)
    # the arm programs ask brain.py for cameras: hand them the USB ones
    brain.A010Port, brain.VisionAIPort = (lambda _: w.a010), (lambda _: w.vai)
    brain.DepthEye = FreshDepth if w.a010 else (lambda *_: None)
    brain.WristEye = FreshWrist if w.vai else JustMath
    P.gravity_ff = lambda q, payload_kg=0.0, masses=None, k_servo=None: _gravity(q, payload_kg, masses, k_servo or stiffness or 8.0)
    arm = arm_class(w, log)
    steady.steady(arm, limits=limits, log=log)
    if limits:
        watch_current(arm, limits)
    if stiffness is not None:
        arm.set_k(stiffness, lock=True)
    path = None if calibration is False else calibration or (CALIBRATION if real and os.path.exists(CALIBRATION) else None)
    if path:
        calib.load(arm, path)
        log("   using the saved calibration")
    if real:
        P.CONFIG = CONFIG
    plain_go = arm.go

    def go(target, seconds):
        plain_go(target, seconds)
        arrive(arm)
    arm.go = go
    plain_start = arm.start
    arm.start = lambda: take_over(arm, plain_start)
    arm.sv.k_servo = 8.0                                  # (your stiffness is already inside gravity_ff)
    silent = []
    try:
        for sid in [m[0] for j in P.JOINT_ORDER for m in cfg[j]["motors"]]:
            try:
                v = arm.sv.present(sid)["volts"]
                if not 6.0 <= v <= 8.4:
                    log(f"   careful: servo {sid} sees {v:.1f} V")
            except Unplugged:
                raise
            except P.ServoError as e:
                silent.append(f"{sid} ({e})")
        if silent:
            raise P.ServoError("nothing was moved, because of " + "; ".join(silent))
    except P.ServoError:
        w.close()
        raise
    stay_awake(True)
    return arm
