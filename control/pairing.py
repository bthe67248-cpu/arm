"""Drive the arm's 8 HD1910M servos on one bus, with the shoulder and elbow pairs moving as one joint.

Protocol (from the XGO-Duck runtime, sketch/scs_bus.h + duck_config.h, which drives the same servo):
  1 Mbit/s half-duplex TTL. Packet: FF FF id len instr params... chk, len = n_params + 2,
  chk = ~(id + len + instr + sum(params)) & 0xFF. Words are little-endian.
  0x02 READ, 0x03 WRITE, 0x82 SYNC READ, 0x83 SYNC WRITE, 0x0B calibrate (2-byte param = "this spot reads N").
  0x2A goal (pos, time, speed: 6 bytes), 0x38 present block (pos 2, speed 2 sign-magnitude bit 15,
  load 2, voltage 1 in 0.1 V), 40 torque enable, 50/51 live KP/KD, 0x15/0x16 stored KP/KD, 0x37 EEPROM unlock.
  Status reply: FF FF id len error params chk. The error byte flags overload / overheat / voltage faults.
  Some HD-1910s miss a read after idle unless the header has one extra leading 0xFF (handled below).
  Many half-duplex adapters echo what they send: replies are matched by id and length, so echoes are skipped.

WIRING: the servo plug is pin 1 signal, pin 2 VCC, pin 3 GND, and all three wires are black. Make any
adapter lead by pin function and check it with a meter before you plug in, or 7.2 V lands on the signal pin.

How pairing works
  * Both servos of a pair are calibrated at the same physical pose with 0x0B. Each is told what that pose
    reads in its own direction, then both are read back (must be within 1 count) before anything is saved.
  * They are mounted back to back, so B turns the other way: goal_B = 2*CENTER - goal_A (+ trim_B).
  * Both goals go out in the same SYNC WRITE packet, so they start together, and torque goes on for both
    in one packet too.
  * Same gains on both (checked) and no integral term (these servos are P-D), so an offset of n counts
    makes the two servos' torques differ by KP*n (0.012 N m per count) and adds KP*n/2 (0.006 N m per
    count) to the more loaded one. Keep |trim| <= 2: at 2 counts the loaded servo carries 0.012 N m extra.
  * Optional: trim_pair() nudges B's trim until both report similar load (load sign format unverified).
  * gravity_ff() adds tau_gravity / stiffness to the targets so the arm doesn't sag 1-2 deg (5-18 mm at
    the tip). The shoulder counterbalance spring lifts the arm (about 0.4 N m at level) and is subtracted (spring.json).
    It needs to know whether the gripper holds something: a 50 g mismatch costs about 5 mm at 300 mm.
  * With torque OFF the spring raises the arm: see PARK and park_and_off() below.
  * Startup (`home`): read every position, write goal = present, torque on (pairs together), then ramp
    in software at 50 Hz. The servo's own time field is never used (its meaning on this servo is unknown).
"""
import json, math, os, time

CENTER = 2048
COUNTS_PER_REV = 4096
BAUD = 1_000_000
ADDR_GOAL, ADDR_PRESENT, PRESENT_LEN = 0x2A, 0x38, 7
ADDR_TORQUE, ADDR_KP, ADDR_KD, ADDR_UNLOCK, ADDR_ID = 40, 50, 51, 0x37, 0x05
ADDR_KP_STORED = 0x15                    # stored KP, KD at 0x15, 0x16 (EEPROM)
ADDR_UNLOAD, ADDR_PROT_CURRENT = 0x13, 0x1C
READ, WRITE, SYNC_READ, SYNC_WRITE, CALIBRATE = 0x02, 0x03, 0x82, 0x83, 0x0B
BROADCAST = 0xFE
MAX_TRIM = 2
RAMP_HZ = 50

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, 'arm_config.json')

# joint -> motors (id, direction). Change the ids to match yours; directions follow the mounting:
# the B servo of each pair faces the A servo, so it turns the opposite way.
# Limits match cad/params.py JOINT_LIMITS (yaw clears the mast, elbow plates collide at -132,
# roll stays off the encoder seam; the gripper is symmetric under a half turn; gripper 0..32 = pad roots 14..50 mm apart, pads square at a 30 mm gap (13.7 deg)).
# Directions come from the CAD: +1 where the servo's horn faces along the joint's positive axis.
# That assumes a servo's position count goes up when the horn turns counter-clockwise seen from the
# horn side. Feetech doesn't state this for the HD1910M, so before the first `home` run `watch`
# (torque off, it prints the joint angles while you move the arm by hand) and check that every joint
# reads + when moved the + way (POSITIVE below). Flip a wrong sign in arm_config.json.
DEFAULT = {
    'yaw':         {'motors': [[11, 1]],            'limits_deg': [-115, 115]},
    'shoulder':    {'motors': [[21, -1], [22, 1]],  'limits_deg': [-15, 100]},
    'elbow':       {'motors': [[31, -1], [32, 1]],  'limits_deg': [-128, 20]},
    'wrist_pitch': {'motors': [[41, -1]],           'limits_deg': [-90, 105]},
    'wrist_roll':  {'motors': [[51, 1]],            'limits_deg': [-95, 95]},
    'gripper':     {'motors': [[61, -1]],           'limits_deg': [0, 32]},   # 0 = fingertips touching, + opens
}
JOINT_ORDER = list(DEFAULT)
POSITIVE = {'yaw': 'counter-clockwise seen from above', 'shoulder': 'upper arm swings up (0 = straight out forward, 90 = upright)',
            'elbow': 'forearm swings up, same way as the shoulder (0 = in line with the upper arm)',
            'wrist_pitch': 'gripper tips up (0 = in line with the forearm)',
            'wrist_roll': 'clockwise seen from behind the gripper, looking along it',
            'gripper': 'fingers open (0 = fingertips touching)'}
HOME = {'yaw': 0, 'shoulder': 90, 'elbow': -90, 'wrist_pitch': 0, 'wrist_roll': 0, 'gripper': 25}
# Where to switch the torque off (v2_reports/spring.md, sim/check_poweroff.py): arm upright, leaning back about 10 deg, forearm up. With the torque off the arm
# stays put there (gravity pushes it back 0.04 N m, friction holds it or it leans against the post at 104 deg). From any lower pose the arm drops, the
# shoulder spring lifts the shoulder back up to about 55 deg with the elbow folded: it does not stay where it was, whatever the spring does.
PARK = {'yaw': 0, 'shoulder': 100, 'elbow': -10, 'wrist_pitch': 0, 'wrist_roll': 0, 'gripper': 25}
# where each joint is zeroed (deg), set by eye against a square or a straight edge (build guide step 35).
# The shoulder is zeroed upright so the arm's weight is not on your hand; everything else straight out.
ZERO_POSE_DEG = {'yaw': 0, 'shoulder': 90, 'elbow': 0, 'wrist_pitch': 0, 'wrist_roll': 0, 'gripper': 0}


class ServoError(IOError):
    pass


ERR_BITS = {0: 'voltage', 1: 'angle', 2: 'overheat', 3: 'range', 4: 'checksum', 5: 'overload', 6: 'instruction'}


def describe_error(err):
    return ', '.join(v for b, v in ERR_BITS.items() if err & (1 << b)) or f'0x{err:02x}'


# ---------------------------------------------------------------- packets
def checksum(body):
    return (~sum(body)) & 0xFF


def packet(sid, instr, params=b''):
    params = bytes(params)
    body = bytes([sid, len(params) + 2, instr]) + params
    return b'\xff\xff' + body + bytes([checksum(body)])


def word(v):
    v = int(v) & 0xFFFF
    return bytes([v & 0xFF, v >> 8])


def parse_status(buf, expect_id=None, expect_n=None, sent=None):
    """Find one status packet in buf and return (id, error, params, rest), or raise ValueError.
    With expect_id / expect_n, only a packet from that id with exactly n data bytes counts, and a copy of
    the request we just sent (`sent`, an echo with a valid checksum) is skipped."""
    sent = bytes(sent).lstrip(b'\xff') if sent else None
    i = buf.find(b'\xff\xff')
    while i >= 0:
        j = i
        while j + 2 < len(buf) and buf[j + 2] == 0xFF:
            j += 1                                   # tolerate extra leading 0xFF
        if len(buf) < j + 6:
            break
        sid, ln = buf[j + 2], buf[j + 3]
        end = j + 4 + ln
        if ln >= 2 and len(buf) >= end and checksum(buf[j + 2:end - 1]) == buf[end - 1]:
            err, params = buf[j + 4], bytes(buf[j + 5:end - 1])
            echo = sent is not None and bytes(buf[j + 2:end]) == sent
            if not echo and (expect_id is None or sid == expect_id) and (expect_n is None or ln == expect_n + 2):
                return sid, err, params, buf[end:]
            i = buf.find(b'\xff\xff', end)          # an echo or someone else's packet: skip it whole
            continue
        i = buf.find(b'\xff\xff', i + 1)
    raise ValueError('no matching status packet')


def sign_mag(lo, hi, bit=15):
    raw = lo | (hi << 8)
    mag = raw & ((1 << bit) - 1)
    return -mag if raw & (1 << bit) else mag


def deg_to_counts(deg, sgn, trim=0):
    return CENTER + sgn * deg * COUNTS_PER_REV / 360.0 + trim


# ---------------------------------------------------------------- bus
class Bus:
    """echo=True if your adapter echoes what it sends (most single-wire half-duplex ones do)."""
    def __init__(self, port, baud=BAUD, timeout=0.02, echo=False):
        import serial                              # pip install pyserial
        self.s = serial.Serial(port, baud, timeout=timeout)
        self.echo = echo
        try:
            self.s.set_low_latency_mode(True)      # Linux FTDI-style adapters: 1 ms instead of 16 ms per read
        except Exception:
            pass

    def write(self, data):
        self.s.reset_input_buffer()
        self.s.write(data); self.s.flush()
        if self.echo:
            self.s.read(len(data))                 # drop our own bytes

    def read(self, n):
        return self.s.read(n)


class Servos:
    def __init__(self, bus, config=None):
        self.bus = bus
        self.cfg = config or load_config()
        self._sent = None

    def _send(self, data):
        self._sent = data
        self.bus.write(data)

    # ------------------------------------------------ raw access
    def _status(self, sid, n=0, raise_on_missing=True):
        buf = self.bus.read(6 + n)
        if self._sent and self._sent.lstrip(b'\xff')[:4] in buf:
            buf += self.bus.read(len(self._sent))        # adapter echoed the request: the reply follows it
        try:
            rid, err, params, _ = parse_status(buf, sid, n, self._sent)
        except ValueError:
            if raise_on_missing:
                raise ServoError(f'no reply from servo {sid}')
            return None
        if err:
            self.on_fault(sid, err)
        return params

    def on_fault(self, sid, err):
        """A servo reported overload / overheat / voltage: drop the whole joint's torque, then raise."""
        joint = self.joint_of(sid)
        ids = [m[0] for m in self.cfg[joint]['motors']] if joint else [sid]
        try:
            self.sync_write_reg(ADDR_TORQUE, {i: [0] for i in ids})
        finally:
            raise ServoError(f'servo {sid} ({joint}) reports {describe_error(err)}; torque off for {ids}')

    def joint_of(self, sid):
        for j, c in self.cfg.items():
            if any(m[0] == sid for m in c['motors']):
                return j
        return None

    def write_reg(self, sid, addr, data):
        self._send(packet(sid, WRITE, bytes([addr]) + bytes(data)))
        if sid != BROADCAST:
            self._status(sid, 0)

    def sync_write_reg(self, addr, values):
        """values: {id: bytes}; all servos get it in one packet (no replies)."""
        n = len(next(iter(values.values())))
        params = bytes([addr, n])
        for sid, data in values.items():
            assert len(data) == n
            params += bytes([sid]) + bytes(data)
        self.bus.write(packet(BROADCAST, SYNC_WRITE, params))

    def read_reg(self, sid, addr, n, tries=3):
        for k in range(tries):
            pre = b'\xff' if k < tries - 1 else b''        # HD-1910 idle quirk: extra leading 0xFF first
            self._send(pre + packet(sid, READ, bytes([addr, n])))
            params = self._status(sid, n, raise_on_missing=False)
            if params is not None:
                return params
        raise ServoError(f'no reply from servo {sid}')

    def sync_read(self, ids, addr, n):
        """SYNC READ: one request, one reply per servo in order. Falls back to single reads."""
        req = packet(BROADCAST, SYNC_READ, bytes([addr, n]) + bytes(ids))
        self._send(req)
        buf = self.bus.read(len(ids) * (6 + n))
        if req[2:6] in buf:
            buf += self.bus.read(len(req))
        out = {}
        for sid in ids:
            try:
                rid, err, params, buf = parse_status(buf, sid, n, req)
                if err:
                    self.on_fault(sid, err)
                out[sid] = params
            except ValueError:
                out[sid] = self.read_reg(sid, addr, n)
        return out

    def torque(self, ids, on):
        """Torque for several servos in one packet, so the two servos of a pair switch together."""
        self.sync_write_reg(ADDR_TORQUE, {i: [1 if on else 0] for i in ids})

    def torque_on_state(self, sid):
        return self.read_reg(sid, ADDR_TORQUE, 1)[0] == 1

    def calibrate_here(self, sid, reads_as=CENTER):
        """0x0B with a 2-byte parameter: the servo's present spot now reads `reads_as` (stored in the servo).
        Raises if the servo does not acknowledge."""
        self._send(packet(sid, CALIBRATE, word(reads_as)))
        self._status(sid, 0)

    @staticmethod
    def _present(p):
        return dict(pos=p[0] | (p[1] << 8), speed=sign_mag(p[2], p[3], 15),
                    load=sign_mag(p[4], p[5], 10),          # STS-style sign bit 10: unverified on HD1910M
                    volts=p[6] / 10.0)

    def present(self, sid):
        return self._present(self.read_reg(sid, ADDR_PRESENT, PRESENT_LEN))

    def present_all(self, ids):
        return {sid: self._present(p) for sid, p in self.sync_read(ids, ADDR_PRESENT, PRESENT_LEN).items()}

    def gains(self, sid):
        live = self.read_reg(sid, ADDR_KP, 2); stored = self.read_reg(sid, ADDR_KP_STORED, 2)
        return dict(kp=live[0], kd=live[1], kp_stored=stored[0], kd_stored=stored[1])

    def check_pair_gains(self, joint):
        """Refuse a pair whose servos have different gains: they would share the load unevenly."""
        g = [self.gains(sid) for sid, _ in self.cfg[joint]['motors']]
        if any(x != g[0] for x in g[1:]):
            raise ServoError(f'{joint}: servos have different gains {g}; set them equal first')
        return g[0]

    def protection(self, sid):
        """Read-only: unload condition (0x13) and protection current (0x1C). Nothing here writes EEPROM."""
        return dict(unload=self.read_reg(sid, ADDR_UNLOAD, 1)[0], prot_current=list(self.read_reg(sid, ADDR_PROT_CURRENT, 2)))

    # ------------------------------------------------ joint space
    def motor_goals(self, joint_deg):
        out = []
        for j, deg in joint_deg.items():
            c = self.cfg[j]
            lo, hi = c['limits_deg']
            deg = min(max(deg, lo), hi)
            trims = c.get('trim', [0] * len(c['motors']))
            if len(trims) != len(c['motors']):
                raise ValueError(f'{j}: {len(c["motors"])} motors but {len(trims)} trim values in the config')
            for (sid, sgn), trim in zip(c['motors'], trims):
                out.append((sid, int(round(min(max(deg_to_counts(deg, sgn, trim), 0), 4095)))))
        return out

    def write_goals(self, goals, time_ms=0, speed=0):
        time_ms = max(0, min(int(time_ms), 0xFFFF))
        speed = max(0, min(int(speed), 0x7FFF))   # sign-magnitude on this servo: never send a negative
        params = bytes([ADDR_GOAL, 6])
        for sid, cnt in goals:
            params += bytes([sid]) + word(cnt) + word(time_ms) + word(speed)
        self.bus.write(packet(BROADCAST, SYNC_WRITE, params))

    def move(self, joint_deg, time_ms=0, speed=0):
        """One SYNC WRITE for every motor named (pairs go in the same packet). Keep time and speed at 0
        (as the reference runtime does) and ramp in software."""
        goals = self.motor_goals(joint_deg)
        self.write_goals(goals, time_ms, speed)
        return goals

    def read_joints(self):
        ids = [self.cfg[j]['motors'][0][0] for j in JOINT_ORDER]
        pres = self.present_all(ids)
        q = {}
        for j in JOINT_ORDER:
            sid, sgn = self.cfg[j]['motors'][0]
            trim = self.cfg[j].get('trim', [0])[0]
            q[j] = (pres[sid]['pos'] - CENTER - trim) * 360.0 / COUNTS_PER_REV * sgn
        return q

    def ramp(self, q_from, q_to, seconds, ff=None, hz=RAMP_HZ):
        """Software min-jerk ramp, one SYNC WRITE per tick. ff(q) -> extra deg per joint (gravity)."""
        n = max(1, int(seconds * hz))
        for k in range(1, n + 1):
            s = k / n; s = 10 * s**3 - 15 * s**4 + 6 * s**5
            q = {j: q_from[j] + (q_to[j] - q_from[j]) * s for j in q_to}
            if ff is not None:
                for j, v in ff(q).items():
                    if j in q:
                        q[j] += v
            self.move(q)
            time.sleep(1.0 / hz)

    def home(self, target=HOME, seconds=3.0, payload_kg=0.0, max_pair_mismatch=8):
        """Safe start: goal = present on every servo, torque on (pairs together), ramp to `target`."""
        ids = [m[0] for j in JOINT_ORDER for m in self.cfg[j]['motors']]
        pres = self.present_all(ids)
        for j in ('shoulder', 'elbow'):
            mm = self.pair_mismatch_counts(j, pres)
            if abs(mm) > max_pair_mismatch:
                raise ServoError(f'{j}: the two servos disagree by {mm} counts; re-zero the pair before torque on')
            self.check_pair_gains(j)
        self.write_goals([(sid, pres[sid]['pos']) for sid in ids])          # hold where they are
        for j in JOINT_ORDER:
            self.torque([m[0] for m in self.cfg[j]['motors']], True)        # both servos of a pair in one packet
        q0 = self.read_joints()
        ff = lambda q: gravity_ff(q, payload_kg)[0]
        self.ramp(q0, dict(target), seconds, ff)

    def park_and_off(self, pose=None, seconds=3.0, payload_kg=0.0):
        """Ramp (gravity and spring feed-forward) to the PARK pose, then torque off on every servo. Use this instead of switching a raised arm off."""
        self.ramp(self.read_joints(), dict(PARK if pose is None else pose), seconds, lambda q: gravity_ff(q, payload_kg)[0])
        self.torque([m[0] for j in JOINT_ORDER for m in self.cfg[j]['motors']], False)

    # ------------------------------------------------ pairing
    def calibrate_joint_zero(self, joint, settle_s=0.3, at_deg=None):
        """Hold the joint at its zero pose (ZERO_POSE_DEG, or at_deg) with torque off. Each motor is told
        what that pose reads in its own direction, then both are read back. Saves only if every motor
        acknowledged and reads back within 1 count."""
        at_deg = ZERO_POSE_DEG[joint] if at_deg is None else at_deg
        motors = self.cfg[joint]['motors']
        ids = [m[0] for m in motors]
        self.torque(ids, False)
        time.sleep(settle_s)
        want = {sid: int(round(deg_to_counts(at_deg, sgn))) for sid, sgn in motors}
        for sid in ids:
            self.calibrate_here(sid, want[sid])       # raises if not acknowledged
            time.sleep(0.1)                           # the reference waits 100 ms between servos
        got = {sid: self.present(sid)['pos'] for sid in ids}
        bad = {sid: (got[sid], want[sid]) for sid in ids if abs(got[sid] - want[sid]) > 1}
        if bad:
            raise ServoError(f'{joint}: read back after calibration does not match (got, want): {bad}; nothing saved')
        self.cfg[joint]['trim'] = [0] * len(ids)
        save_config(self.cfg)
        return got

    def pair_mismatch_counts(self, joint, pres=None):
        """Both motors' readings mapped to motor A's direction. Torque off, at any pose, this should be 0 or
        +-1. Check it at the zero pose AND at a pose moved by hand: a direction error only shows away from zero."""
        (a, sa), (b, sb) = self.cfg[joint]['motors']
        pa = pres[a]['pos'] if pres else self.present(a)['pos']
        pb = pres[b]['pos'] if pres else self.present(b)['pos']
        return (pa - CENTER) * sa - (pb - CENTER) * sb

    def trim_pair(self, joint, hold_deg, max_trim=MAX_TRIM, rounds=6, tol=40, samples=8):
        """Hold a pose and nudge B's trim until the two loads agree within `tol` (0.1 % units).
        Needs torque on (run `home` first) and the load sign to be right: check on the bench that pushing
        the arm down raises both loads with the same sign before trusting this. Never moves trim more than
        max_trim counts."""
        (a, sa), (b, sb) = self.cfg[joint]['motors']
        if not (self.torque_on_state(a) and self.torque_on_state(b)):
            raise ServoError(f'{joint}: torque is off, loads would read ~0; run home first')
        self.check_pair_gains(joint)
        trim = self.cfg[joint].setdefault('trim', [0, 0])
        for _ in range(rounds):
            self.move({joint: hold_deg}); time.sleep(0.4)
            la = lb = 0.0
            for _ in range(samples):
                p = self.present_all([a, b]); la += p[a]['load'] * sa / samples; lb += p[b]['load'] * sb / samples
                time.sleep(0.02)
            if abs(la - lb) <= tol:
                break
            step = 1 if lb < la else -1          # B doing too little -> push its goal further the same way
            trim[1] = max(-max_trim, min(max_trim, trim[1] + step * sb))
        save_config(self.cfg)
        return trim


# ---------------------------------------------------------------- gravity feed-forward
L2, L3, H_SH = 0.110, 0.100, 0.0865
ROLL_X0, FINGER_PIVOT_X, TCP = 0.046, 0.030, 0.079   # wrist-pitch axis -> roll horn face; finger pivots and TCP along the tool axis


# The shoulder counterbalance spring (extension spring from a post on the turntable to a fin on the upper arm). Written by sim/build_model.py
# from cad/params.py into spring.json next to this file; the numbers below are the same ones, used when the file is missing.
SPRING_DEFAULT = {'k': 0.13, 'F_base': -3.75, 'A': [-24.8, 40.0], 'B': [88.0, 38.0]}     # k N/mm, F = F_base + k L (N, L = pin distance mm); A on the turntable, B on the upper arm (x, z mm from the shoulder axis)


def load_spring():
    p = os.path.join(HERE, 'spring.json')
    return json.load(open(p)) if os.path.exists(p) else dict(SPRING_DEFAULT)


def spring_lift(q_shoulder_deg, spring=None):
    """Torque (N m, total for the shoulder pair, + = lifts the arm) of the counterbalance spring at shoulder angle q (deg). spring=False: none.
    The spring pulls its upper-arm pin B toward the turntable pin A with F = F_base + k L; the lift is B x F about the shoulder axis."""
    if spring is False:
        return 0.0
    sp = spring or load_spring()
    a = math.radians(q_shoulder_deg); c, s = math.cos(a), math.sin(a)
    bx, bz = sp['B'][0] * c - sp['B'][1] * s, sp['B'][0] * s + sp['B'][1] * c
    vx, vz = sp['A'][0] - bx, sp['A'][1] - bz                      # pin B -> pin A (mm)
    L = math.hypot(vx, vz)
    F = sp['F_base'] + sp['k'] * L
    return (bx * F * vz / L - bz * F * vx / L) * 1e-3


def gravity_ff(q_deg, payload_kg=0.0, masses=None, k_servo=8.0, spring=None):
    """Extra target (deg) per joint so the P-only servos end up where asked instead of sagging.
    q_deg: dict with shoulder, elbow, wrist_pitch (deg, zero = arm straight out, positive = tip up).
    Planar statics with link masses/CoMs from sim/link_masses.json (50 % infill), minus the lift of the shoulder counterbalance spring
    (spring.json; spring=False for an arm without it, or a dict like spring.json). k_servo: N m/rad per
    servo (bench fit of the HD1910M; measure yours by hanging a known weight).
    Returns (targets, (shoulder, elbow, wrist torque the servos must supply, N m, total per joint, the spring already taken off the shoulder))."""
    if masses is None:
        p = os.path.join(HERE, '..', 'sim', 'link_masses.json')
        masses = json.load(open(p))['infill_50']
    g = 9.81
    a1 = math.radians(q_deg['shoulder']); a2 = a1 + math.radians(q_deg['elbow'])
    a3 = a2 + math.radians(q_deg['wrist_pitch'])
    # joint positions in the arm plane (radial x, height z), shoulder at the origin
    pe = (L2 * math.cos(a1), L2 * math.sin(a1))
    pw = (pe[0] + L3 * math.cos(a2), pe[1] + L3 * math.sin(a2))

    def com(link, base, ang):
        cx, _, cz = [v / 1000 for v in masses[link]['com_mm']]
        return base[0] + cx * math.cos(ang) - cz * math.sin(ang)
    xs = {'upper': com('upper', (0, 0), a1), 'fore': com('fore', pe, a2)}
    tool = [(l, com(l, pw, a3)) for l in ('wrist',)]
    # roll/jaw/payload sit on the tool axis beyond the wrist: CoMs given in their own frames along x
    roll_x0 = pw[0] + ROLL_X0 * math.cos(a3)
    tool += [('roll', roll_x0 + masses['roll']['com_mm'][0] / 1000 * math.cos(a3) - masses['roll']['com_mm'][2] / 1000 * math.sin(a3))]
    for fl in ('jaw', 'jaw2'):          # the two fingers: pivots on the tool axis plane at x = 30 mm
        if fl in masses:
            tool.append((fl, roll_x0 + (FINGER_PIVOT_X + masses[fl]['com_mm'][0] / 1000) * math.cos(a3)
                         - masses[fl]['com_mm'][2] / 1000 * math.sin(a3)))
    pts = [(masses['upper']['mass_g'] / 1000, xs['upper']), (masses['fore']['mass_g'] / 1000, xs['fore'])]
    pts += [(masses[l]['mass_g'] / 1000, x) for l, x in tool]
    pts.append((payload_kg, roll_x0 + TCP * math.cos(a3)))
    def tau(about_x, start):
        return sum(m * g * (x - about_x) for m, x in pts[start:])
    t_sh, t_el, t_wr = tau(0.0, 0) - spring_lift(q_deg['shoulder'], spring), tau(pe[0], 1), tau(pw[0], 2)
    return {'shoulder': math.degrees(t_sh / (2 * k_servo)), 'elbow': math.degrees(t_el / (2 * k_servo)),
            'wrist_pitch': math.degrees(t_wr / k_servo)}, (t_sh, t_el, t_wr)


# ---------------------------------------------------------------- config
def load_config():
    if os.path.exists(CONFIG):
        return json.load(open(CONFIG))
    return json.loads(json.dumps(DEFAULT))


def save_config(cfg):
    json.dump(cfg, open(CONFIG, 'w'), indent=1)


if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser(description='HD1910M arm bus tool')
    ap.add_argument('port'); ap.add_argument('cmd', choices=['scan', 'watch', 'zero', 'check', 'trim', 'home', 'park', 'off'])
    ap.add_argument('--joint', default='shoulder')
    ap.add_argument('--echo', action='store_true', help='adapter echoes what it sends')
    a = ap.parse_args()
    sv = Servos(Bus(a.port, echo=a.echo))
    if a.cmd == 'scan':
        for j in JOINT_ORDER:
            for sid, _ in sv.cfg[j]['motors']:
                try:
                    print(j, sid, sv.present(sid), sv.gains(sid), sv.protection(sid))
                except IOError as e:
                    print(j, sid, e)
    elif a.cmd == 'watch':
        sv.torque([m[0] for j in JOINT_ORDER for m in sv.cfg[j]['motors']], False)
        for j in JOINT_ORDER:
            print(f'{j}: + is {POSITIVE[j]}')
        print('Torque is off. Move each joint by hand; Ctrl+C to stop.')
        try:
            while True:
                print('  '.join(f'{j} {v:+7.1f}' for j, v in sv.read_joints().items()), end='\r')
                time.sleep(0.2)
        except KeyboardInterrupt:
            print()
    elif a.cmd == 'zero':
        input(f'Torque goes off. Hold {a.joint} at {ZERO_POSE_DEG[a.joint]} deg (square or straight edge against it), then press Enter...')
        print('read back:', sv.calibrate_joint_zero(a.joint))
    elif a.cmd == 'check':
        if len(sv.cfg[a.joint]['motors']) < 2:
            print(f'{a.joint} has one servo, so there is no pair to compare. Run watch: at the zero pose it should read '
                  f'{ZERO_POSE_DEG[a.joint]} deg.')
        else:
            print('mismatch (counts):', sv.pair_mismatch_counts(a.joint), '(repeat with the joint moved by hand)')
    elif a.cmd == 'trim':
        print('trim:', sv.trim_pair(a.joint, hold_deg=30))
    elif a.cmd == 'home':
        sv.home()
    elif a.cmd == 'park':
        sv.park_and_off()
    elif a.cmd == 'off':
        sv.torque([m[0] for j in JOINT_ORDER for m in sv.cfg[j]['motors']], False)
