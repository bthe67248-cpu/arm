"""ONE servo on the bench, before it goes into the arm. TESTED ON PRETEND HARDWARE ONLY (python fake_usb.py bench): never run on a real servo.

    python bench.py COM5 11              read its settings (nothing moves, nothing is changed)
    python bench.py COM5 11 limit 0.6    it holds where it is for 20 s. Twist the horn slowly by hand: the current may not go over the limit
    python bench.py COM5 11 play         it holds. Wiggle the horn gently: how far does it turn freely?
        (those three: one servo alone, clamped, nothing on its horn)

With the printed test stand (cad/test_stand.py, guide: practice/SERVO_TEST_STAND.md), lever on the horn. Do them in this order:
    python bench.py COM5 11 dims         you type caliper readings; compared with cad/params.py, and which arm parts are affected if one is off
    python bench.py COM5 11 zero         turns the servo to its middle, you read the pointer: from now on every angle is the printed scale's
    python bench.py COM5 11 speed        timed sweeps, no load (add mass=300 hole=100 for a weight on the string)
    python bench.py COM5 11 hold mass=300 hole=100       a weight on a string at that hole (grams, millimetres): does it hold, how far does it sag
    python bench.py COM5 11 stall limit=30               it pushes into a kitchen scale for 2 s: you read the grams. Start at 30, then 60, then 100
    python bench.py COM5 11 backlash     torque off, you wiggle the lever and read the pointer: how much free play
    python bench.py COM5 11 report       puts it all together: is this servo good enough for each joint, and which numbers to change
Options: out=FILE (results, default bench_results.json next to this program), sign=-1 (if "up" turns it the wrong way), p=64, cool=20 (seconds).

Safety: no motion leaves the lever's travel (-15 to +40 degrees on the printed scale); a stall lasts 2 s at most and is followed by a cool-down; torque is switched
off at the end and on Ctrl+C (a weight on the string falls then: you take it off before the program ends); the servo's permanent memory (everything below
register 40, and the 0x37 lock) is NEVER written. P (50) and the torque limit (48) are gone when the power goes off.
The results are NOT used by the simulation or the arm's programs: the report says which numbers you would change by hand.
"""
import datetime
import math
import os
import socket
import statistics
import sys
import threading

from link import *
import bench_world as BW

DEG = 360.0/4096
OHM = (real_servo.FITS[0]["R"] + real_servo.FITS[1]["R"])/2
G = 9.80665
STAND = BW.STAND
TRAVEL = tuple(STAND["TRAVEL_DEG"])                # the lever may go here and not further
PUSH_MAX_S = 2.0                                   # a stall lasts at most this long
SAG_HOLDS_DEG = 5.0                                # a weight "is held" if the arm sags less than this and the servo does not let go
HOT_C = 55                                         # stop a series of stalls at this temperature (the program's limit for everything is 60)
MAX_HANG_NM = 1.0                                  # the lever was checked for 1 kg at 100 mm (0.98 N m); nothing heavier
PC_ARM = os.path.dirname(os.path.abspath(__file__))
ARM = next((d for d in (os.path.join(PC_ARM, "..", "..", "arm"), os.path.join(PC_ARM, "..", "..")) if os.path.isdir(os.path.join(d, "sim"))), os.path.join(PC_ARM, "..", ".."))
RESULTS = os.path.join(PC_ARM, "bench_results.json")
OLD_JOBS = ("read", "limit", "play")
NEW_JOBS = ("dims", "zero", "speed", "hold", "stall", "backlash", "report")
OHM_NOTE = "register 48 is a share of the full drive; the pretend servo and the arm's programs treat it that way (the real servo's meaning is not known)"

OHM = (real_servo.FITS[0]["R"] + real_servo.FITS[1]["R"])/2


# ====================================================================== the old three jobs: read, limit, play
def show(sv, sid):
    v = sv.present(sid)["volts"]
    r = lambda a, n: int.from_bytes(sv.read_reg(sid, a, n), "little")
    g = sv.gains(sid)
    print(f"servo {sid}: {v:.1f} V, {r(63, 1)} C")
    print(f"   P = {g['kp']} now, {g['kp_stored']} stored: {real_servo.stiffness(g['kp'], v):.2f} N m per radian now (the arm wants about 8)")
    print(f"   unload bits (19) = {r(19, 1)}: bit 4 is heat, bit 8 is current, bit 32 is overload on some servos. A set bit means it goes LIMP by itself then")
    print(f"   protection current (28) = {r(28, 2)} = {r(28, 2)*0.0065:.2f} A after {r(38, 1)/100:.2f} s")
    print(f"   torque limit (48) = {r(48, 2)/10:.1f} %, registers 44 and 46 = {r(44, 2)} and {r(46, 2)} (the arm's programs always write 0 to these two)")


def old_job(sv, sid, job, a, port):
    amps = float(a[0]) if a else 0.6
    if not 0.2 <= amps <= 1.0:
        sys.exit("The limit must be between 0.2 and 1.0 A.")
    if port != "fake" and input("Is this ONE servo alone, clamped, with nothing on its horn? Type yes: ").strip().lower() != "yes":
        sys.exit("Stopped. Nothing was changed.")
    volts = sv.present(sid)["volts"]
    one = (real_servo.stiffness(1, volts, 0) + real_servo.stiffness(1, volts, 1))/2
    sv.write_goals([(sid, sv.present(sid)["pos"])])              # hold where it is: no jump
    sv.sync_write_reg(48, {sid: list(int(min(1000, 1000*amps*OHM/volts)).to_bytes(2, "little"))})
    sv.sync_write_reg(50, {sid: [int(round(8.0/one))]})
    clock.sleep(0.05)
    show(sv, sid)
    start, most, lo, hi = sv.present(sid)["pos"], 0.0, 1e9, -1e9
    sv.torque([sid], True)
    print("holding. Twist the horn slowly, both ways. Ctrl+C stops early." if job == "limit" else "holding. Wiggle the horn gently: only until you feel it push back.")
    end = clock.monotonic() + (20 if port != "fake" else 3)
    while clock.monotonic() < end:
        p = sv.read_reg(sid, P.ADDR_PRESENT, 15)
        pos, amp, hot = p[0] | p[1] << 8, (int.from_bytes(p[13:15], "little") & 0x7FFF)*0.0065, p[7]
        most, lo, hi = max(most, amp), min(lo, pos), max(hi, pos)
        print(f"   turned {(pos - start)*0.0879:+6.1f} deg, {amp:.2f} A (most {most:.2f}), {hot} C   ", end="\r")
        if hot >= 60:
            print("\ntoo hot: stopping")
            break
        clock.sleep(0.05)
    print()
    if job == "limit":
        print(f"most current {most:.2f} A, the limit was {amps:.2f} A: " + ("it obeys the limit" if most < 1.25*amps else "it does NOT obey register 48. Stop here and ask"))
        print("(only counts if you twisted until it gave way)")
    else:
        print(f"it turned {(hi - lo)*0.0879:.1f} degrees altogether. The maker says 0.5 or less; up to 3 still worked in the simulation")


# ====================================================================== what is measured: tables
# (key, what to measure, how, tolerance mm, why that tolerance, arm parts that depend on it, the number in cad/params.py)
DIMS = [
    ("case_width", "case width (the short side, across the horn)", "caliper jaws on the two long flat sides, away from the screw holes", 0.30,
     "2 x SLOT_CLEAR: the printed pockets are 0.30 mm wider than the nominal case", "turntable, elbow_cradle, wrist_cradle, wrist_bracket, gripper_frame, base_block", "SERVO['W']"),
    ("case_thickness", "case thickness (between the two big flat faces, not over the horns)", "jaws on the two big faces", 0.30,
     "2 x SLOT_CLEAR", "turntable, elbow_cradle, wrist_cradle, wrist_bracket, gripper_frame, base_block", "SERVO['T']"),
    ("case_length", "case length (end to end, not counting the horn)", "jaws on the two short end faces", 0.30,
     "the cradles hold the case with 0.15 mm each end", "elbow_cradle, wrist_cradle, wrist_bracket, gripper_frame, turntable", "SERVO['y_top'] - SERVO['y_bot']"),
    ("horn_diameter", "output horn outside diameter (the toothed one that turns)", "jaws across the round horn", 0.50,
     "the horn clear-hole is 17 mm for a 16 mm horn", "horn_coupler, shoulder_coupler_L, shoulder_coupler_R, lever", "SERVO['horn_d']"),
    ("horn_height", "output horn height above the case face", "depth rod, or jaws on the horn rim and the case face", 0.30,
     "the plates lie on the horn face", "horn_coupler, shoulder_coupler_L, shoulder_coupler_R, every link plate", "SERVO['horn_t']"),
    ("idler_diameter", "idler horn (the far side, not toothed) outside diameter", "jaws across it", 0.50,
     "same clear-hole as the output horn", "turntable, cradles (idler side)", "SERVO['idler_d']"),
    ("idler_height", "idler horn height above the case face", "depth rod", 0.30, "the plates lie on it", "turntable, cradles (idler side)", "SERVO['idler_t']"),
    ("axis_to_case_end", "centre of the output horn to the case end next to it", "jaws from the case end to the horn's nearest EDGE, then add half the horn diameter", 0.30,
     "the stand_gauge plate has 0.30 mm of play; the stand sensitivity check jams from 0.35 mm", "ALL links: every link length and every joint position is measured from this", "SERVO['y_top']  (derived, not from a drawing)"),
    ("hole_spacing_across", "case screw holes, across: centre to centre of the two holes at one end", "outside edge to outside edge of the two holes, minus one hole's diameter", 0.20,
     "M2_CLEAR 2.4 mm hole for a 2.0 mm screw: 0.2 mm each way", "every part that screws to a case: turntable, elbow_cradle, wrist_cradle, wrist_bracket, gripper_frame, base_block", "2 x abs(SERVO['holes'][0][0])"),
    ("hole_spacing_along", "case screw holes, along: centre of the holes at one end to the centre of the holes at the other end", "outside edge to outside edge, minus one hole's diameter", 0.20,
     "M2_CLEAR 2.4 mm hole for a 2.0 mm screw: 0.2 mm each way", "every part that screws to a case (as above)", "SERVO['holes'][0][1] - SERVO['holes'][2][1]"),
]


def verdict_needs():
    """What the arm needs from each servo, from sim/results_torque.json (50 % infill, per servo, the shoulder already halved by its 2:1 gear)."""
    f = os.path.join(ARM, "sim", "results_torque.json")
    try:
        d = json.load(open(f))["infill_50"]
    except (OSError, KeyError, ValueError):
        return None, f
    by = {e["payload_g"]: e for e in d["straight_level_per_servo_Nm"]}
    out = {}
    for j in ("shoulder", "elbow", "wrist"):
        out[j] = dict(none=by[0][j], p50_worst=d["whole_range_worst_50g"][j]["Nm"], p50_level=by[50][j], p100_level=by[100][j])
    return out, f


# ====================================================================== the bench
class Outside(Exception):
    pass


class Bench:
    def __init__(self, sv, sid, bus, fake, out, opt):
        self.sv, self.sid, self.bus, self.fake, self.out, self.opt = sv, sid, bus, fake, out, opt
        self.user = None
        self.sign = int(opt.get("sign", 1))
        self.saved_ram = {}
        data = self.load()
        self.zero = data.get("zero_offset_deg")
        self.sign = int(opt.get("sign", data.get("sign", 1)))
        self.cool_s = float(opt.get("cool", 2 if fake else 20))
        self.t_job = float(opt.get("seconds", 3 if fake else 10))
        self.ktw = None
        self.torque_on = False

    # ---------------------------------------------------------------- results file
    def load(self):
        try:
            return json.load(open(self.out))
        except (OSError, ValueError):
            return {"format": 1, "servo": self.sid, "runs": {}}

    def save(self, key, entry=None, top=None):
        d = self.load()
        d["servo"] = self.sid
        if top:
            d.update(top)
        if entry is not None:
            entry = dict(entry, when=datetime.datetime.now().isoformat(timespec="seconds"), pretend=bool(self.fake))
            d["runs"].setdefault(key, []).append(entry)
        tmp = self.out + ".tmp"
        json.dump(d, open(tmp, "w"), indent=1)
        os.replace(tmp, self.out)

    # ---------------------------------------------------------------- the pretend person
    def pretend(self, **cmd):
        if self.user is None:
            try:
                self.user = socket.create_connection(("127.0.0.1", 7004), timeout=5)
                self.uf = self.user.makefile("rb")
            except OSError:
                sys.exit("The pretend person is not there. Start: python fake_usb.py bench")
        self.user.sendall(json.dumps(cmd).encode() + b"\n")
        return json.loads(self.uf.readline())

    def say(self, text):
        print(text, flush=True)

    def wait_enter(self, text, pretend=None):
        if self.fake:
            if pretend:
                pretend()
            print(f"{text}  [pretend person: done]")
            return
        input(text + " Press Enter when done: ")

    def ask_num(self, text, pretend, lo=None, hi=None):
        if self.fake:
            v = float(pretend())
            print(f"{text} [pretend person: {v}]")
            return v
        for _ in range(3):
            try:
                v = float(input(text + " ").strip().replace(",", "."))
            except ValueError:
                print("   a number, please (or Ctrl+C to stop)")
                continue
            except EOFError:
                raise Stopped("no answer")
            if (lo is not None and v < lo) or (hi is not None and v > hi):
                print(f"   between {lo} and {hi}, please")
                continue
            return v
        raise Stopped("no usable number after 3 tries")

    def ask_yes(self, text, pretend=True):
        if self.fake:
            print(f"{text} [pretend person: {'yes' if pretend else 'no'}]")
            return pretend
        return input(text + " (yes/no) ").strip().lower() in ("y", "yes")

    # ---------------------------------------------------------------- the servo, always inside the travel
    def counts(self, deg):
        if self.zero is None:
            raise Outside("run 'zero' first: the angles are the printed scale's, and the program does not know where yours is")
        if not TRAVEL[0] - 1e-9 <= deg <= TRAVEL[1] + 1e-9:
            raise Outside(f"{deg:.1f} degrees is outside the lever's travel {TRAVEL[0]} to {TRAVEL[1]}")
        return int(round(2048 + self.sign*(deg - self.zero)/DEG))

    def pointer(self, count):
        return self.zero + self.sign*(count - 2048)*DEG

    def sample(self):
        p = self.sv.read_reg(self.sid, P.ADDR_PRESENT, 15)
        pos = p[0] | p[1] << 8
        amp = (int.from_bytes(p[13:15], "little") & 0x7FFF)*0.0065
        return dict(t=clock.monotonic(), pos=pos, deg=self.pointer(pos) if self.zero is not None else None, speed_dps=P.sign_mag(p[2], p[3], 15)*DEG,
                    load_pct=abs(P.sign_mag(p[4], p[5], 10))/10.0, volts=p[6]/10.0, temp=p[7], amp=amp)

    def goal(self, deg):
        self.sv.write_goals([(self.sid, self.counts(deg))])

    def goto(self, deg, seconds):
        """Ramp the goal there in 20 ms steps (at least 0.5 s), then wait. Never leaves the travel."""
        self.counts(deg)
        now = self.sample()
        here = self.pointer(now["pos"]) if self.zero is not None else deg
        here = min(max(here, TRAVEL[0]), TRAVEL[1])
        steps = max(2, int(max(seconds, 0.5)/0.02))
        for k in range(1, steps + 1):
            self.goal(here + (deg - here)*k/steps)
            clock.sleep(0.02)

    def ram(self, addr, value):
        """RAM only: register 40 and up. Anything below is the servo's permanent memory and is never written."""
        if addr < 40 or addr == P.ADDR_UNLOCK:
            raise ValueError(f"register {addr} is permanent memory: refused")
        if addr not in self.saved_ram:
            self.saved_ram[addr] = self.sv.read_reg(self.sid, addr, 2 if addr == 48 else 1)
        if addr == 48:
            self.sv.sync_write_reg(48, {self.sid: list(int(value).to_bytes(2, "little"))})
        else:
            self.sv.sync_write_reg(addr, {self.sid: [int(value)]})

    def restore(self):
        for addr, v in self.saved_ram.items():
            try:
                self.sv.sync_write_reg(addr, {self.sid: list(v)})
            except (P.ServoError, Unplugged):
                pass
        self.saved_ram = {}

    def on(self):
        self.sv.torque([self.sid], True)
        self.torque_on = True

    def off(self):
        try:
            self.sv.torque([self.sid], False)
            self.torque_on = False
            print("torque off")
        except (P.ServoError, Unplugged):
            print("could not switch its torque off: cut the power")

    def first_goal_here(self):
        """Hold where it is, so switching torque on does not jump."""
        s = self.sample()
        self.sv.write_goals([(self.sid, s["pos"])])
        return s

    # ---------------------------------------------------------------- jobs
    def job_dims(self):
        pretend = self.pretend(do="truth")["dims"] if self.fake else {}
        if self.fake and self.opt.get("off"):                                    # pretend servo that is a little off: off=case_width:0.5
            k, v = self.opt["off"].split(":")
            pretend = self.pretend(do="dims", d={k: float(v)})["dims"]
        self.say("Measure with the caliper, in millimetres. Press Enter on a line to skip it.")
        rows, bad, parts = [], [], set()
        nominal = BW.BenchWorld().dims()
        for key, what, how, tol, why, who, where in DIMS:
            nom = nominal[key]
            val = self.ask_blank(f"\n{what}\n   how: {how}\n   expected {nom:.2f}, fine within +-{tol:.2f}. Reading?", pretend.get(key))
            if val is None:
                continue
            diff = val - nom
            ok = abs(diff) <= tol + 1e-9
            rows.append(dict(key=key, what=what, nominal=nom, measured=val, diff=round(diff, 2), tolerance=tol, ok=ok, tolerance_because=why, affects=who, param=where))
            if not ok:
                bad.append(rows[-1])
                parts.update(x.strip() for x in who.split(","))
        gauge = None
        self.say("\nThe stand_gauge (the small hooked plate) checks the horn axis position by feel.")
        gauge = self.ask_yes("Does it slide onto the horn and sit flat on the case end, with a little play but no jam?", pretend=not any(r["key"] == "axis_to_case_end" and not r["ok"] for r in rows))
        self.say("\nkey                     expected  measured    diff   result")
        for r in rows:
            self.say(f"{r['key']:22} {r['nominal']:8.2f} {r['measured']:9.2f} {r['diff']:+7.2f}   " + ("ok" if r["ok"] else f"OFF by more than {r['tolerance']:.2f}"))
        for r in bad:
            self.say(f"\n{r['key']} is off by {r['diff']:+.2f} mm (the fit tolerance is +-{r['tolerance']:.2f}: {r['tolerance_because']}).\n   arm parts affected: {r['affects']}.\n"
                     f"   the number in cad/params.py: {r['param']}. Nothing was changed.")
        if not gauge:
            self.say("\nthe gauge does not fit: the horn axis is NOT where cad/params.py says (9.5 mm from the case end), or the servo is a different one. Do not print the arm yet.")
        if not bad and gauge and rows:
            self.say("\nEvery reading is inside the fit tolerance: the printed parts should fit this servo.")
        self.save("dims", dict(rows=rows, gauge_fits=gauge, out_of_tolerance=[r["key"] for r in bad], parts_affected=sorted(parts)))

    def ask_blank(self, text, pretend):
        if self.fake:
            if pretend is None:
                return None
            print(f"{text} [pretend person: {pretend}]")
            return float(pretend)
        for _ in range(3):
            t = input(text + " ").strip().replace(",", ".")
            if not t:
                return None
            try:
                return float(t)
            except ValueError:
                print("   a number, please")
        return None

    def job_zero(self):
        s = self.first_goal_here()
        if abs(s["pos"] - 2048) > 700:
            raise Outside("the horn is more than 60 degrees from the servo's middle. Turn the lever by hand to about level first (the servo is limp now), then run this again")
        self.say("The lever will turn slowly to the servo's own middle (count 2048) and hold.")
        self.on()
        steps = max(25, int(abs(s["pos"] - 2048)*DEG/20*50))                       # at most 20 degrees a second
        for k in range(1, steps + 1):
            self.sv.write_goals([(self.sid, int(round(s["pos"] + (2048 - s["pos"])*k/steps)))])
            clock.sleep(0.02)
        clock.sleep(0.5)
        off = self.ask_num("What degree does the pointer read now? (the printed scale, - below level, + above; 0.5 degree is fine)", lambda: self.pretend(do="truth")["pointer_deg"], -8, 8)
        self.zero = round(off, 2)
        self.sign = 1
        self.say("Now it turns about 6 degrees to the + side of its count.")
        self.sv.write_goals([(self.sid, 2048 + int(6/DEG))])
        clock.sleep(1.0)
        up = self.ask_yes("Did the pointer move UP the scale (toward the + numbers)?", pretend=self.pretend(do="truth")["pointer_deg"] > off + 3 if self.fake else True)
        self.sign = 1 if up else -1
        self.sv.write_goals([(self.sid, 2048)])
        clock.sleep(0.5)
        self.say(f"zero offset {self.zero:+.2f} degrees, sign {self.sign:+d}: the program's angle = the printed scale's angle. Saved to {self.out}.")
        self.save("zero", dict(zero_offset_deg=self.zero, sign=self.sign), top=dict(zero_offset_deg=self.zero, sign=self.sign))

    def need_zero(self):
        if self.zero is None:
            self.say("No zero yet: doing it now.")
            self.job_zero()

    def hang(self, mass, hole, prompt=True):
        tau = mass/1000*G*hole/1000
        if tau > MAX_HANG_NM:
            raise Outside(f"{mass:.0f} g at {hole:.0f} mm is {tau:.2f} N m: more than the lever was checked for ({MAX_HANG_NM} N m = 1 kg at 100 mm)")
        if hole not in STAND["LEVER_HOLES"]:
            raise Outside(f"the lever has holes at {list(STAND['LEVER_HOLES'])} mm, not {hole:.0f}")
        self.wait_enter(f"Hang {mass:.0f} g from the hole at {hole:.0f} mm with the string, let it hang still, and keep a hand under it for the first seconds.",
                        lambda: self.pretend(do="hang", g=mass, hole=hole))
        return tau

    def unhang(self):
        self.wait_enter("Take the weight off the string (the lever is still powered).", lambda: self.pretend(do="hang", g=0, hole=100))

    def check_temp(self, s):
        if s["temp"] >= HOT_C:
            raise Outside(f"it is {s['temp']} C: stopping. Let it cool for 5 minutes")

    # ---- speed
    def sweep(self, a, b):
        """Goal jumps from a to b (degrees): the straight-line speed through the middle 60 % of the way, deg/s, and the fastest the servo says it went."""
        self.goto(a, 1.5)
        clock.sleep(0.4)
        self.goal(b)
        pts, t0, fastest, amp = [], clock.monotonic(), 0.0, 0.0
        while clock.monotonic() - t0 < 2.5:
            s = self.sample()
            pts.append((s["t"] - t0, s["deg"]))
            fastest, amp = max(fastest, abs(s["speed_dps"])), max(amp, s["amp"])
            if abs(s["deg"] - b) < 1.0:
                break
        lo, hi = a + 0.2*(b - a), a + 0.8*(b - a)
        mid = [(t, d) for t, d in pts if min(lo, hi) <= d <= max(lo, hi)]
        if len(mid) < 3:
            return None, fastest, amp, len(pts)
        n = len(mid)
        tm, dm = sum(t for t, _ in mid)/n, sum(d for _, d in mid)/n
        den = sum((t - tm)**2 for t, _ in mid)
        return (sum((t - tm)*(d - dm) for t, d in mid)/den if den else None), fastest, amp, len(pts)

    def job_speed(self):
        self.need_zero()
        mass, hole = float(self.opt.get("mass", 0)), float(self.opt.get("hole", 100))
        tau = 0.0
        if mass:
            if mass/1000*G*hole/1000 > 0.45:
                raise Outside("a speed test with more than 0.45 N m of weight on the string is too much: use less mass or a shorter hole (a heavy weight swings past the end of the travel when it comes down fast)")
            tau = self.hang(mass, hole)
        self.first_goal_here()
        self.on()
        a, b = (-8.0, 32.0) if not mass else (-3.0, 30.0)                  # with a weight: only UP is swept fast; it comes down slowly (a weight falling fast would swing past the travel)
        res = dict(mass_g=mass, hole_mm=hole, torque_Nm=round(tau, 3), up=[], down=[], fastest_reported_dps=0.0, peak_A=0.0, volts=self.sample()["volts"], kp=self.sv.gains(self.sid)["kp"])
        for rep in range(3):
            for name, x, y in (("up", a, b), ("down", b, a)):
                if mass and name == "down":
                    self.goto(a, 2.0)
                    continue
                v, fast, amp, n = self.sweep(x, y)
                res[name].append(None if v is None else round(abs(v), 1))
                res["fastest_reported_dps"] = max(res["fastest_reported_dps"], round(fast, 1))
                res["peak_A"] = max(res["peak_A"], round(amp, 2))
                self.say(f"   sweep {rep + 1} {name:4}: " + (f"{abs(v):6.0f} deg/s" if v else "too few readings") + f"  ({n} readings, {amp:.2f} A at most)")
                self.check_temp(self.sample())
        for name in ("up", "down"):
            good = [v for v in res[name] if v]
            res[name + "_dps"] = round(statistics.median(good), 1) if good else None
        self.goto(0.0, 1.0)
        if mass:
            self.unhang()
        self.say(f"speed {'with ' + format(mass, '.0f') + ' g at ' + format(hole, '.0f') + ' mm' if mass else 'with no load'}: up {res['up_dps']} deg/s" + ("" if mass else f", down {res['down_dps']} deg/s") + " "
                 f"(the servo itself reported up to {res['fastest_reported_dps']:.0f}). The arm's programs plan for {P.MAX_SPEED_FRAC*P.SERVO_NOLOAD_DPS:.0f} deg/s at most.")
        self.save("speed", res)

    # ---- hold
    def job_hold(self):
        self.need_zero()
        mass, hole = float(self.opt.get("mass", 0)), float(self.opt.get("hole", 100))
        if not mass:
            raise Outside("say how much: hold mass=300 hole=100 (grams, millimetres)")
        pct = float(self.opt.get("limit", 100))
        if not 10 <= pct <= 100:
            raise Outside("limit= is between 10 and 100 (percent of full drive)")
        self.first_goal_here()
        if "p" in self.opt:
            self.ram(P.ADDR_KP, int(self.opt["p"]))
        self.ram(48, int(pct*10))
        self.on()
        self.goto(0.0, 1.5)
        clock.sleep(0.8)
        base = [self.sample() for _ in range(10)]
        err0 = statistics.mean(0.0 - s["deg"] for s in base)
        tau = self.hang(mass, hole)
        end = clock.monotonic() + self.t_job
        rec, fault, t0 = [], None, clock.monotonic()
        try:
            while clock.monotonic() < end:
                s = self.sample()
                rec.append(s)
                print(f"   pointer {s['deg']:+6.2f} deg, {s['amp']:.2f} A, load {s['load_pct']:.0f} %, {s['temp']} C   ", end="\r")
                self.check_temp(s)
                if s["deg"] < TRAVEL[0]:
                    raise Outside(f"the weight pulled the lever down to {s['deg']:.0f} degrees, past the end of the travel ({TRAVEL[0]:.0f}): it cannot hold this much")
                clock.sleep(0.1)
        except P.ServoError as e:
            fault = str(e)
        except Outside as e:
            fault = str(e)
        print()
        res = dict(mass_g=mass, hole_mm=hole, torque_Nm=round(tau, 3), limit_pct=pct, kp=self.sv.gains(self.sid)["kp"] if fault is None else None, seconds=self.t_job)
        if rec:
            tail = rec[len(rec)//2:]
            sag = statistics.mean(0.0 - s["deg"] for s in tail) - err0
            half1 = statistics.mean(0.0 - s["deg"] for s in rec[:len(rec)//2]) if len(rec) > 3 else sag
            res.update(sag_deg=round(sag, 2), drift_deg=round(sag - (half1 - err0), 2), amp_A=round(statistics.mean(s["amp"] for s in tail), 3), peak_A=round(max(s["amp"] for s in rec), 3),
                       load_pct=round(statistics.mean(s["load_pct"] for s in tail), 1), temp_start=rec[0]["temp"], temp_end=rec[-1]["temp"], volts=rec[-1]["volts"],
                       stiffness_Nm_per_rad=round(tau/math.radians(sag), 2) if sag > 0.05 else None)
        res["fault"] = fault
        res["holds"] = bool(fault is None and rec and res["sag_deg"] < SAG_HOLDS_DEG and abs(res["drift_deg"]) < 1.0)
        res["hot"] = bool(rec and rec[-1]["temp"] - rec[0]["temp"] > 10)
        self.say(f"holding {mass:.0f} g at {hole:.0f} mm = {tau:.3f} N m: " + (f"it LET GO ({fault})" if fault else
                 f"sagged {res['sag_deg']:.2f} deg ({'stiffness ' + format(res['stiffness_Nm_per_rad'], '.1f') + ' N m per radian; the arm wants about 8' if res['stiffness_Nm_per_rad'] else 'no measurable sag'}), "
                 f"{res['amp_A']:.2f} A, load {res['load_pct']:.0f} %, {res['temp_start']} to {res['temp_end']} C: " + ("it holds" if res["holds"] else "it does NOT hold")))
        self.unhang()
        self.goto(0.0, 1.0)
        self.save("hold", res)

    # ---- stall
    def job_stall(self):
        self.need_zero()
        pct = float(self.opt.get("limit", 30))
        pushes = int(self.opt.get("pushes", 3))
        if not 5 <= pct <= 100:
            raise Outside("limit= is between 5 and 100 (percent of full drive)")
        if pct > 60 and not self.ask_yes(f"At {pct:.0f} % the stand pulls hard on its tape or clamp. Is the stand stuck down with all its tape (or clamped) and your hand off the lever?"):
            raise Stopped("not at this limit then. Try limit=30 first")
        kp0 = self.sv.gains(self.sid)["kp"]
        self.first_goal_here()
        self.ram(P.ADDR_KP, int(self.opt.get("p", max(kp0, 64))))
        self.ram(48, int(pct*10))
        self.wait_enter("Put the kitchen scale under the lever's foot (the 100 mm end), on something flat, with its platform 10 to 25 mm above the table. Switch it on and press its zero/tare "
                        "with nothing on it, then slide it so the foot will land on the middle of the platform.", lambda: None if self.opt.get("noscale") else self.pretend(do="scale", h=20))
        self.on()
        self.goto(10.0, 2.0)
        contact, g = None, TRAVEL[0] + 3.0
        goal = 10.0
        while goal > g:
            goal -= 0.2
            self.goal(goal)
            clock.sleep(0.02)
            s = self.sample()
            if s["deg"] - goal > 2.0:                                     # it is not following the goal: is it stopped (by the scale) or just slow?
                clock.sleep(0.2)
                s2 = self.sample()
                if s2["deg"] - goal > 2.0 and abs(s2["deg"] - s["deg"]) < 0.5:
                    contact = s2["deg"]
                    break
        if contact is None:
            raise Outside("the foot found no platform above -12 degrees: raise the scale (at least 10 mm) and run it again")
        arm = BW.foot_arm_m(contact)
        self.say(f"the foot touches at {contact:+.1f} degrees; the force acts {arm*1000:.0f} mm from the axis.")
        res_list = []
        for k in range(pushes):
            deep = max(TRAVEL[0], contact - 8.0)
            self.say(f"push {k + 1} of {pushes} at limit {pct:.0f} %: PUSHING for {PUSH_MAX_S:.0f} s. READ THE SCALE NOW.")
            rec, fault, seen = [], None, None
            t0 = clock.monotonic()
            s0 = self.sample()
            try:
                self.goal(deep)
                while clock.monotonic() - t0 < PUSH_MAX_S:
                    s = self.sample()
                    rec.append(s)
                    if self.fake and seen is None and clock.monotonic() - t0 > 1.4:
                        seen = round(self.pretend(do="truth")["scale_g"])      # the pretend person reads the scale while it pushes
                    clock.sleep(0.02)
            except P.ServoError as e:
                fault = str(e)
            finally:
                if fault is None:
                    self.goal(min(contact + 4.0, TRAVEL[1]))               # let go at once: 2 s at most
            held = clock.monotonic() - t0
            assert held < PUSH_MAX_S + 0.5, "a stall must not last more than 2 s"
            if fault:
                res_list.append(dict(limit_pct=pct, fault=fault))
                self.say(f"   the servo reported {fault}")
                break
            grams = self.ask_num("   What did the scale read, in grams?", lambda: seen, 0, 20000)
            tail = [s for s in rec if s["t"] >= rec[-1]["t"] - 0.5]
            amp = statistics.mean(s["amp"] for s in tail)
            tq = grams/1000*G*arm
            e = dict(limit_pct=pct, scale_g=grams, contact_deg=round(contact, 1), arm_mm=round(arm*1000, 1), torque_Nm=round(tq, 3), mean_A=round(amp, 3), peak_A=round(max(s["amp"] for s in rec), 3),
                     load_pct=round(statistics.mean(s["load_pct"] for s in tail), 1), volts=tail[-1]["volts"], temp_start=s0["temp"], temp_end=rec[-1]["temp"], push_s=round(held, 2),
                     torque_per_amp=round(tq/amp, 3) if amp > 0.05 else None, kp=int(self.opt.get("p", max(kp0, 64))), fault=None)
            res_list.append(e)
            self.say(f"   torque {tq:.3f} N m ({grams:.0f} g x {arm*1000:.0f} mm), {amp:.2f} A, " + (f"{e['torque_per_amp']:.2f} N m per amp" if e["torque_per_amp"] else "no current seen") +
                     f", {s0['temp']} to {rec[-1]['temp']} C")
            if k + 1 < pushes:
                self.say(f"   cool-down {self.cool_s:.0f} s (lever up, torque on, no push)")
                end = clock.monotonic() + self.cool_s
                while clock.monotonic() < end:
                    s = self.sample()
                    self.check_temp(s)
                    clock.sleep(0.5)
        for e in res_list:
            self.save("stall", e)
        got = [e["torque_Nm"] for e in res_list if e.get("torque_Nm")]
        if got:
            self.say(f"stall at limit {pct:.0f} %: median {statistics.median(got):.3f} N m. The maker says 1.18 N m at 6 V; the model the simulation uses says 0.74.")
        self.goto(min(5.0, TRAVEL[1]), 1.0)
        self.wait_enter("Take the scale away.", lambda: self.pretend(do="scale", h=None))

    # ---- backlash
    def job_backlash(self):
        self.need_zero()
        self.first_goal_here()
        self.on()
        self.goto(0.0, 1.5)
        clock.sleep(0.5)
        self.off()                                                                  # limp: the lever moves only through the free play, then the gears stop it
        self.say("The servo is limp. Hold the lever near its middle. Push it GENTLY up until it stops, then GENTLY down until it stops, and again, for "
                 f"{self.t_job:.0f} s. Do not force it: stop when you feel the gears. Ctrl+C stops early.")
        stop, pos_lo, pos_hi = threading.Event(), 1e9, -1e9
        if self.fake:
            def hand():
                sgn = 1
                while not stop.is_set():
                    self.pretend(do="hand", tau=0.012*sgn)
                    sgn = -sgn
                    stop.wait(0.6)
                self.pretend(do="hand", tau=0.0)
            th = threading.Thread(target=hand, daemon=True)
            th.start()
        end = clock.monotonic() + self.t_job
        try:
            while clock.monotonic() < end:
                s = self.sample()
                pos_lo, pos_hi = min(pos_lo, s["pos"]), max(pos_hi, s["pos"])
                clock.sleep(0.02)
        finally:
            stop.set()
            if self.fake:
                th.join(2)
        enc = (pos_hi - pos_lo)*DEG
        self.say(f"the servo's own sensor saw the lever move {enc:.2f} degrees in all.")
        ups, downs = [], []
        for k in range(3):
            if self.fake:
                self.pretend(do="hand", tau=0.012)
                clock.sleep(0.8)
            ups.append(self.ask_num(f"   push UP until it stops, hold it there. Pointer reads (degrees, {k + 1} of 3):", lambda: self.pretend(do="truth")["pointer_deg"], -30, 60))
            if self.fake:
                self.pretend(do="hand", tau=-0.012)
                clock.sleep(0.8)
            downs.append(self.ask_num("   push DOWN until it stops, hold it there. Pointer reads:", lambda: self.pretend(do="truth")["pointer_deg"], -30, 60))
        if self.fake:
            self.pretend(do="hand", tau=0.0)
        scale = statistics.median(u - d for u, d in zip(ups, downs))
        self.say(f"by the pointer: {scale:.2f} degrees free play. (the maker says 0.5 or less; the sim's own lash is 0.37 per side at the shoulder; up to 3 still worked in the practice simulation)")
        self.save("backlash", dict(encoder_deg=round(enc, 2), pointer_deg=round(scale, 2), pointer_ups=ups, pointer_downs=downs, agree=bool(abs(enc - scale) < 0.7)))

    # ---- report
    def job_report(self):
        d = self.load()
        runs = d.get("runs", {})
        if not runs:
            self.say(f"No results in {self.out} yet. Run the tests first.")
            return
        pretend = any(e.get("pretend") for v in runs.values() for e in v)
        lines = []
        w = lines.append
        S = real_servo.S
        if pretend:
            w("!! PRETEND HARDWARE: some of these numbers come from the pretend servo, not from yours. Run the tests on the real servo before you believe any of it.")
        volts = next((e["volts"] for k in ("stall", "hold", "speed") for e in runs.get(k, []) if e.get("volts")), None)
        w(f"Servo {d.get('servo')}, supply {volts} V" if volts else f"Servo {d.get('servo')}")
        # ---- dims
        dm = runs.get("dims", [])
        if dm:
            last = dm[-1]
            if last["out_of_tolerance"] or not last["gauge_fits"]:
                w(f"DIMENSIONS: {', '.join(last['out_of_tolerance']) or 'the gauge'} outside the fit tolerance. Arm parts affected: {', '.join(last['parts_affected']) or 'all (horn axis)'}.")
            else:
                w("DIMENSIONS: every reading inside the fit tolerance; the stand_gauge fits: the derived horn axis (9.5 mm from the case end) holds to about 0.3 mm for this servo.")
        else:
            w("DIMENSIONS: not measured (python bench.py PORT ID dims).")
        # ---- the numbers
        st = [e for e in runs.get("stall", []) if e.get("torque_Nm")]
        maxlim = max((e["limit_pct"] for e in st), default=0)
        top = [e for e in st if e["limit_pct"] == maxlim]                       # the pushes at the highest limit you ran: their median
        best = dict(top[0], torque_Nm=statistics.median(e["torque_Nm"] for e in top), torque_range=(min(e["torque_Nm"] for e in top), max(e["torque_Nm"] for e in top)),
                    torque_per_amp=statistics.median([e["torque_per_amp"] for e in top if e.get("torque_per_amp")] or [0]) or None) if top else None
        hl = [e for e in runs.get("hold", []) if e.get("holds")]
        usable = max((e["torque_Nm"] for e in hl if not e.get("hot")), default=None)
        usable_hot = max((e["torque_Nm"] for e in hl), default=None)
        sp = runs.get("speed", [])
        v0 = max((e["up_dps"] for e in sp if not e["mass_g"] and e.get("up_dps")), default=None)
        loaded = [e for e in sp if e["mass_g"] and e.get("up_dps")]
        bl = runs.get("backlash", [])
        play = bl[-1]["pointer_deg"] if bl else None
        w("")
        w("MEASURED                         this servo         supplier / model")
        w(f"  stall torque                  " + (f"{best['torque_Nm']:.2f} N m at limit {best['limit_pct']:.0f} % (median of {len(top)}, {best['torque_range'][0]:.2f} to {best['torque_range'][1]:.2f})" if best else "not measured") + f"       supplier 1.18 at 6 V, bench-fit model 0.74")
        if best and maxlim < 90:
            w(f"     (only up to limit {maxlim:.0f} %: the full stall is not measured; run stall limit=100)")
        if best and best.get("torque_per_amp"):
            w(f"  torque per amp at stall       {best['torque_per_amp']:.2f} N m per A       model {real_servo.FITS[0]['kt']:.2f}")
        if best and volts:
            full = best["torque_Nm"]/(best["limit_pct"]/100) if best["limit_pct"] < 90 else best["torque_Nm"]
            w(f"  full stall at the arm's 7.2 V about {full*7.2/volts:.2f} N m (torque goes with voltage" + ("; the full limit was not run, so this is the measured torque divided by the limit share" if best["limit_pct"] < 90 else "") + ": a rough scaling)")
        w(f"  largest weight it held        " + (f"{usable:.2f} N m (sag < {SAG_HOLDS_DEG:.0f} deg, not hot; the heaviest you tried)" if usable else (f"{usable_hot:.2f} N m but it got hot" if usable_hot else "no hold test passed / done")) + f"        rated 0.29 at 6 V, 0.36 at 7.4 V")
        w(f"  speed, no load                " + (f"{v0:.0f} deg/s" if v0 else "not measured") + f"             model {P.SERVO_NOLOAD_DPS:.0f}; the planner uses {P.MAX_SPEED_FRAC*P.SERVO_NOLOAD_DPS:.0f}")
        w(f"  free play                     " + (f"{play:.2f} deg" if play is not None else "not measured") + "              maker 0.5 or less; sim lash 0.37 per side at the shoulder")
        for e in hl[-3:]:
            w(f"  hold {e['mass_g']:.0f} g @ {e['hole_mm']:.0f} mm: {e['torque_Nm']:.2f} N m, sag {e['sag_deg']:.2f} deg, stiffness {e['stiffness_Nm_per_rad']} N m/rad (model at P={e['kp']}: {real_servo.stiffness(e['kp'], e['volts'] or 6.0):.1f}), {e['temp_start']} to {e['temp_end']} C")
        need, f = verdict_needs()
        w("")
        w("IS IT GOOD ENOUGH? (needs from sim/results_torque.json, 50 % infill, per servo; the shoulder's two servos and 2:1 gear already counted)")
        if need is None:
            w(f"  cannot read {f}")
        else:
            basis = usable if usable is not None else (0.25*best["torque_Nm"] if best and maxlim >= 90 else None)
            how = "measured hold" if usable is not None else "ESTIMATE: a quarter of the measured stall (the supplier's rated/stall ratio), run 'hold' for a real number"
            w(f"  torque it can give for a long time: " + (f"{basis:.2f} N m ({how})" if basis else "unknown (run hold, and stall limit=100)"))
            for j, n in need.items():
                if basis is None:
                    w(f"  {j:9} needs {n['p50_worst']:.2f} N m worst pose with 50 g ({n['p100_level']:.2f} with 100 g level): cannot say yet")
                    continue
                r50 = basis/n["p50_worst"]
                word = "GOOD ENOUGH" if r50 >= 1.5 else "THIN: works, little margin" if r50 >= 1.0 else "NOT ENOUGH"
                w(f"  {j:9} needs {n['p50_worst']:.2f} N m worst pose with 50 g ({n['p100_level']:.2f} with 100 g level, {n['none']:.2f} no payload): {basis/n['p50_worst']:.1f}x -> {word}")
            w("  yaw, wrist roll, gripper: the simulation has no torque number for them; the hold test above is the only guide (they carry little weight)")
        need_dps = P.MAX_SPEED_FRAC*P.SERVO_NOLOAD_DPS
        if v0:
            w(f"  speed: no load {v0:.0f} deg/s against the {need_dps:.0f} the planner may ask for: " + ("fine" if v0 >= need_dps else "TOO SLOW for the planner: lower SERVO_NOLOAD_DPS (below)"))
        for e in loaded:
            w(f"  speed lifting {e['mass_g']:.0f} g at {e['hole_mm']:.0f} mm ({e['torque_Nm']:.2f} N m): {e['up_dps']:.0f} deg/s: " + ("fine" if e["up_dps"] >= need_dps else "slower than the planner assumes"))
        if play is not None:
            w(f"  free play {play:.2f} deg: " + ("within the maker's 0.5" if play <= 0.5 else "more than the maker says, but the practice simulation still worked up to 3" if play <= 3 else "TOO LOOSE for this arm (3 or more)") +
              " (the elbow, wrist and yaw feel all of it; the geared shoulder feels half)")
        w("")
        w("WHAT TO CHANGE IF YOU WANT THE SIMULATION TO USE YOUR NUMBERS (nothing is changed for you; these are the places, edit them yourself):")
        w("  sim/servo.py            STALL_BAM (now 0.74 at 6 V, 0.91 at 7.4 V) and STALL_SUPPLIER (1.18, 1.47): your full stall at 6 V and 7.4 V; RATED (0.294, 0.363) if you measured a continuous hold")
        w("  control/pairing.py      SHOULDER_STALL_NM (1.18); SHOULDER_TORQUE_LIMIT_NM (0.7: about 60 % of the measured stall); SERVO_NOLOAD_DPS (551: your no-load speed)")
        w("  practice/vision_sim/real_servo.py   FITS kt (N m per A: your torque per amp) and R (volts / amps at stall)")
        w("  sim/servo.py            LASH_DEG (0.37 per side at the shoulder: half of your free play, divided by the 2:1 gear)")
        w("  cad/params.py           SERVO[...] for any dimension that was off, SERVO['y_top'] for the horn axis")
        self.save("report", dict(lines=lines))
        for x in lines:
            print(x)


def main(a):
    if len(a) < 2 or not a[1].isdigit():
        sys.exit(__doc__)
    port, sid, job = a[0], int(a[1]), (a[2] if len(a) > 2 else "read")
    rest = a[3:]
    opt = dict(x.split("=", 1) for x in rest if "=" in x)
    pos = [x for x in rest if "=" not in x]
    if job not in OLD_JOBS + NEW_JOBS:
        sys.exit(__doc__)
    bus = PcBus(FAKE["servos"] if port == "fake" else port)
    P.time = clock
    sv = P.Servos(bus, json.loads(json.dumps(P.DEFAULT)))
    bench = None
    try:
        show(sv, sid)
        if job == "read":
            return
        if job in OLD_JOBS:
            return old_job(sv, sid, job, pos, port)
        bench = Bench(sv, sid, bus, port == "fake", opt.get("out", RESULTS), opt)
        if job in ("speed", "hold", "stall", "backlash", "zero") and port != "fake" and input("Is the servo in the test stand, stuck down, with the lever on its horn and nothing in the way? Type yes: ").strip().lower() != "yes":
            sys.exit("Stopped. Nothing was changed.")
        getattr(bench, "job_" + job)()
    except KeyboardInterrupt:
        print("\nstopped by you")
    except (Outside, Stopped) as e:
        print(f"STOPPED: {e}")
    except P.ServoError as e:
        print(f"STOPPED: {e}")
    finally:
        if job in OLD_JOBS and job != "read" or bench and job not in ("dims", "report"):
            if bench:
                bench.restore()
            try:
                sv.torque([sid], False)
                print("torque off")
            except (P.ServoError, Unplugged):
                print("could not switch its torque off: cut the power")
        bus.s.close()
        if bench and bench.user:
            bench.user.close()


if __name__ == "__main__":
    main(sys.argv[1:])
