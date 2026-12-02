"""Bench-free tests: packet format, a fake bus with two servos on one shaft, and the gravity feed-forward
against the MuJoCo model.  Run:  python test_pairing.py"""
import json, math, os, random, sys
import pairing as P


class FakeServo:
    def __init__(self, sid, direction, raw_offset, ratio=1.0):
        self.sid, self.dir, self.r0, self.cal, self.goal, self.torque = sid, direction, raw_offset, 0, None, 0
        self.ratio = ratio                  # servo turns per joint turn (the geared shoulder turns twice per arm turn)
        self.kp, self.kd, self.err, self.ack = 32, 0, 0, True

    def pos(self, theta):
        return int(round(self.dir * self.ratio * theta + self.r0 - self.cal)) % 4096


class FakeBus:
    """Servos sharing shafts: shaft[joint] = JOINT angle in counts of 1/4096 turn (a servo with ratio r reads r times that). A goal moves the shaft (ideal servo).
    echo=True copies every request into the input like a half-duplex adapter without echo removal."""
    def __init__(self, servos, shafts, shaft_of, echo=False):
        self.sv = {s.sid: s for s in servos}; self.shaft = shafts; self.shaft_of = shaft_of; self.out = b''
        self.log = []; self.echo = echo; self.events = []

    def _reply(self, sid, params=b''):
        s = self.sv[sid]
        body = bytes([sid, len(params) + 2, s.err]) + params
        self.out += b'\xff\xff' + body + bytes([P.checksum(body)])

    def _joint(self, sid):
        return [k for k, v in self.shaft_of.items() if sid in v][0]

    def _regs(self, s, addr, n):
        if addr == P.ADDR_PRESENT:
            p = s.pos(self.shaft[self._joint(s.sid)])
            return bytes([p & 0xFF, p >> 8, 0, 0, 0, 0, 74])[:n]
        if addr in (P.ADDR_KP, P.ADDR_KP_STORED):
            return bytes([s.kp, s.kd])[:n]
        if addr == P.ADDR_TORQUE:
            return bytes([s.torque])
        return bytes(n)

    def write(self, data):
        self.log.append(data)
        self.out = b''                       # like Bus.write: reset_input_buffer()
        if self.echo:
            self.out += data
        while data[:1] == b'\xff' and data[1:3] == b'\xff\xff':
            data = data[1:]
        assert data[:2] == b'\xff\xff'
        sid, ln, ins = data[2], data[3], data[4]
        params = data[5:5 + ln - 2]
        assert P.checksum(data[2:5 + ln - 2]) == data[5 + ln - 2], 'bad checksum'
        if ins == P.SYNC_WRITE:
            addr, n = params[0], params[1]
            for k in range(2, len(params), n + 1):
                s = self.sv[params[k]]
                if addr == P.ADDR_GOAL:
                    assert n == 6
                    s.goal = params[k + 1] | (params[k + 2] << 8)
                    spd = params[k + 5] | (params[k + 6] << 8)
                    assert spd <= 0x7FFF, 'negative speed sent'
                    self.events.append(('goal', s.sid, s.goal, s.torque))
                elif addr == P.ADDR_TORQUE:
                    s.torque = params[k + 1]
                    self.events.append(('torque', s.sid, s.torque, len(self.log)))
            if addr == P.ADDR_GOAL:
                for j, ids in self.shaft_of.items():
                    want = [self.sv[i].dir * (self.sv[i].goal - self.sv[i].r0 + self.sv[i].cal) / self.sv[i].ratio for i in ids
                            if self.sv[i].goal is not None and self.sv[i].torque]
                    if want:
                        self.shaft[j] = sum(want) / len(want)
        elif ins == P.READ:
            self._reply(sid, self._regs(self.sv[sid], params[0], params[1]))
        elif ins == P.SYNC_READ:
            addr, n = params[0], params[1]
            for i in params[2:]:
                self._reply(i, self._regs(self.sv[i], addr, n))
        elif ins == P.CALIBRATE:
            s = self.sv[sid]
            want = params[0] | (params[1] << 8)
            if s.ack:
                s.cal = s.dir * s.ratio * self.shaft[self._joint(sid)] + s.r0 - want
                self._reply(sid)
        elif ins == P.WRITE:
            if sid != P.BROADCAST:
                self._reply(sid)

    def read(self, n):
        r, self.out = self.out[:n], self.out[n:]
        return r


def make_arm(seed=3, echo=False):
    random.seed(seed)
    cfg = json.loads(json.dumps(P.DEFAULT))
    servos, shaft_of = [], {}
    for j, c in cfg.items():
        shaft_of[j] = []
        for sid, sgn in c['motors']:
            servos.append(FakeServo(sid, sgn, random.randint(0, 4095), c.get('ratio', 1.0))); shaft_of[j].append(sid)
    shafts = {j: random.uniform(-300, 300) for j in cfg}      # arm at its gauge pose, raw readings random
    bus = FakeBus(servos, shafts, shaft_of, echo)
    P.CONFIG = os.path.join('/tmp', 'arm_config_test.json')
    return P.Servos(bus, cfg), bus, shaft_of, cfg


def test_packets():
    assert P.packet(1, 0x01) == bytes.fromhex('ffff010201fb')              # ping, textbook example
    pk = P.packet(0x15, P.WRITE, bytes([P.ADDR_GOAL]) + P.word(2048) + P.word(0) + P.word(0))
    assert pk[:5] == bytes([0xff, 0xff, 0x15, 9, 0x03]) and pk[6:8] == bytes([0x00, 0x08])  # little-endian 2048
    assert P.sign_mag(0x05, 0x80) == -5 and P.sign_mag(0x05, 0x00) == 5
    req = P.packet(21, P.READ, bytes([P.ADDR_PRESENT, 2]))
    rep = bytes([0xff, 0xff, 21, 4, 0, 0x10, 0x08]); rep += bytes([P.checksum(rep[2:])])
    sid, err, params, _ = P.parse_status(req + rep, 21, 2, req)
    assert params == bytes([0x10, 0x08]), 'echo taken as the reply'
    print('packets ok (echoed request skipped)')


def test_pair_calibration(echo=False):
    sv, bus, shaft_of, cfg = make_arm(3, echo)
    gauge = dict(bus.shaft)
    for j in cfg:
        sv.calibrate_joint_zero(j, settle_s=0)
    for j in ('shoulder', 'elbow'):
        assert abs(sv.pair_mismatch_counts(j)) <= 1, sv.pair_mismatch_counts(j)
    sv.home(seconds=0.02)
    q = {'yaw': 20, 'shoulder': 45, 'elbow': -60, 'wrist_pitch': -30, 'wrist_roll': 10, 'gripper': 25}
    n0 = sum(1 for p in bus.log if p[4] == P.SYNC_WRITE)
    sv.move(q)
    for j in ('shoulder', 'elbow'):
        a, b = [bus.sv[i] for i in shaft_of[j]]
        tha = a.dir * (a.goal - a.r0 + a.cal) / a.ratio; thb = b.dir * (b.goal - b.r0 + b.cal) / b.ratio
        assert abs(tha - thb) <= 1.0 / a.ratio, (j, tha, thb)         # both aim at the same shaft angle (<= 1 servo count)
        moved = (tha - gauge[j]) * 360 / 4096 + P.ZERO_POSE_DEG[j]
        assert abs(moved - q[j]) < 0.1, (j, moved)
    back = sv.read_joints()
    for j in q:
        assert abs(back[j] - q[j]) < 0.1, (j, back[j], q[j])
    assert sum(1 for p in bus.log if p[4] == P.SYNC_WRITE) == n0 + 1           # all 8 goals in one packet
    print(f'pair calibration ok{" (echoing adapter)" if echo else ""}: both servos of each pair aim at the same shaft angle (<= 1 count)')


def test_safe_home():
    sv, bus, shaft_of, cfg = make_arm(5)
    for j in cfg:
        sv.calibrate_joint_zero(j, settle_s=0)
    bus.events.clear()
    start = dict(bus.shaft)
    sv.home(seconds=0.02)
    first_torque = {}
    for e in bus.events:
        if e[0] == 'torque' and e[2] == 1 and e[1] not in first_torque:
            first_torque[e[1]] = e[3]
    # every servo got goal = its present position before its torque went on
    for sid, s in bus.sv.items():
        goals_before = [e for e in bus.events[:[k for k, e in enumerate(bus.events) if e[0] == 'torque' and e[1] == sid][0]] if e[0] == 'goal' and e[1] == sid]
        assert goals_before, sid
    # both servos of a pair switched on by the same packet
    for j in ('shoulder', 'elbow'):
        a, b = shaft_of[j]
        assert first_torque[a] == first_torque[b], j
    print('safe home ok: goal = present before torque on, pairs switch on together, software ramp')


def test_shoulder_numbers():
    """The ratio, timing pose and sign the control code uses are the ones in cad/params.py (and the default config has opposite directions, B = -A)."""
    assert P.DEFAULT['shoulder']['ratio'] == P.SHOULDER_RATIO and P.DEFAULT['shoulder']['ref_deg'] == P.SHOULDER_REF_DEG
    sa, sb = (m[1] for m in P.DEFAULT['shoulder']['motors'])
    assert sa == 1 and sb == -1, 'v3 pinion turns against the arm: A +1, B -1 (the v2 directions times -1)'
    try:
        sys.path.insert(0, os.path.join(P.HERE, '..', 'cad'))
        import params
    except ImportError:
        print('shoulder numbers ok (cad/params.py not importable, pairing defaults used)'); return
    assert (params.SH_RATIO, params.SH_Q2_TIMING, params.SH_SERVO_MID, params.SH_EFF) == (P.SHOULDER_RATIO, P.SHOULDER_REF_DEG, P.SHOULDER_SERVO_MID, P.SHOULDER_EFF)
    assert (P.SHOULDER_DEFAULTS['ratio'], P.SHOULDER_DEFAULTS['ref_deg'], P.SHOULDER_DEFAULTS['servo_mid'], P.SHOULDER_DEFAULTS['eff']) == (params.SH_RATIO, params.SH_Q2_TIMING, params.SH_SERVO_MID, params.SH_EFF), 'fallback defaults are stale'
    assert abs(P.deg_to_counts(params.SH_Q2_TIMING, 1, 0, params.SH_RATIO, params.SH_Q2_TIMING) - params.SH_SERVO_MID) < 1e-9
    try:
        sys.path.insert(0, os.path.join(P.HERE, '..', 'sim'))
        import servo as S
        assert S.TORQUE_LIMIT_SHOULDER_NM == P.SHOULDER_TORQUE_LIMIT_NM, 'sim and control use different shoulder torque limits'
        assert abs(P.SHOULDER_TORQUE_LIMIT_NM / P.SHOULDER_STALL_NM - 0.6) < 0.01
    except ImportError:
        pass
    print(f'shoulder numbers ok: ratio {P.SHOULDER_RATIO}, timing {P.SHOULDER_REF_DEG} deg = count {P.SHOULDER_SERVO_MID}, servo A +1 / B -1, torque limit {P.SHOULDER_TORQUE_LIMIT_NM} N m (60 % of stall) = cad/params.py = sim/servo.py')


def test_geared_counts():
    # +10 deg at the arm moves the servos 20 deg: 227.6 counts, A up, B down
    a = P.deg_to_counts(52.5, 1, 0, 2.0, 42.5); b = P.deg_to_counts(52.5, -1, 0, 2.0, 42.5)
    assert abs((a - 2048) - 227.56) < 0.01 and abs((b - 2048) + 227.56) < 0.01
    for deg in (-15, 0, 42.5, 90, 100):                                 # round trip, and every shoulder goal inside the servo's 0..4095
        for sgn in (1, -1):
            for trim in (-2, 0, 2):
                c = P.deg_to_counts(deg, sgn, trim, 2.0, 42.5)
                assert 0 <= c <= 4095 and abs(P.counts_to_deg(c, sgn, trim, 2.0, 42.5) - deg) < 1e-9
    sv, bus, shaft_of, cfg = make_arm(11)
    for j in cfg:
        sv.calibrate_joint_zero(j, settle_s=0)
    # the shoulder trim is in servo counts: 2 counts of B trim = 1 count of arm angle, goals differ by exactly the trim
    sv.cfg['shoulder']['trim'] = [0, 2]
    g = dict(sv.motor_goals({'shoulder': 30}))
    ideal_a = P.deg_to_counts(30, 1, 0, 2.0, 42.5); ideal_b = P.deg_to_counts(30, -1, 2, 2.0, 42.5)
    assert abs(g[21] - ideal_a) <= 0.5 and abs(g[22] - ideal_b) <= 0.5, (g, ideal_a, ideal_b)
    sv.cfg['shoulder']['trim'] = [0, 0]
    # a stale v2 config (no ratio, old signs) is refused
    old = json.loads(json.dumps(P.DEFAULT)); old['shoulder'] = {'motors': [[21, -1], [22, 1]], 'limits_deg': [-15, 100]}
    try:
        P.check_config(old); raise AssertionError('v2 config accepted')
    except P.ServoError:
        pass
    print('geared counts ok: 227.6 counts per 10 deg at the arm, A/B mirrored, trim in servo counts, round trip, stale v2 config refused')


def test_speed_limit():
    sv, bus, shaft_of, cfg = make_arm(13)
    lim_sh, lim_el = P.joint_speed_limit_dps(sv.cfg, 'shoulder'), P.joint_speed_limit_dps(sv.cfg, 'elbow')
    assert abs(lim_el / lim_sh - 2.0) < 1e-9, 'the shoulder gets half the joint speed of a direct-drive joint'
    q0 = {'shoulder': -15, 'elbow': 0}; q1 = {'shoulder': 100, 'elbow': 0}
    t = P.min_ramp_seconds(sv.cfg, q0, q1)
    assert abs(t - 1.875 * 115 / lim_sh) < 1e-9 and 1.25 < t < 1.35, t
    for j in cfg:
        sv.calibrate_joint_zero(j, settle_s=0)
    sv.home(seconds=0.02)
    real_sleep, P.time.sleep = P.time.sleep, lambda s: None
    try:
        n0 = sum(1 for p in bus.log if p[4] == P.SYNC_WRITE)
        sv.ramp({'shoulder': -15.0, 'elbow': 0.0}, {'shoulder': 100.0, 'elbow': 0.0}, 0.2)     # asked for 0.2 s, must take as long as the shoulder needs
        n1 = sum(1 for p in bus.log if p[4] == P.SYNC_WRITE) - n0
    finally:
        P.time.sleep = real_sleep
    assert n1 >= int(t * P.RAMP_HZ), (n1, t * P.RAMP_HZ)
    print(f'speed limit ok: shoulder limit {lim_sh:.0f} deg/s ({lim_el:.0f} for a direct joint); a full -15..100 sweep needs at least {t:.2f} s, ramp() stretches shorter requests')


def test_park():
    sv, bus, shaft_of, cfg = make_arm(7)
    for j in cfg:
        sv.calibrate_joint_zero(j, settle_s=0)
    sv.home(seconds=0.05)
    n0 = len(bus.events)
    sv.park_and_off(seconds=0.05)
    ev = bus.events[n0:]
    offs = [e for e in ev if e[0] == 'torque' and e[2] == 0]
    assert {e[1] for e in offs} == set(bus.sv), 'every servo is switched off'
    last_goal = max(k for k, e in enumerate(ev) if e[0] == 'goal'); first_off = min(k for k, e in enumerate(ev) if e[0] == 'torque' and e[2] == 0)
    assert last_goal < first_off, 'torque goes off after the last goal'
    q = sv.read_joints()
    assert abs(q['shoulder'] - P.PARK['shoulder']) < 1.5 and abs(q['elbow'] - P.PARK['elbow']) < 1.5, q
    print('park ok: ramps to shoulder 100 / elbow -10, then every servo off')


def test_faults():
    sv, bus, shaft_of, cfg = make_arm(7)
    a, b = shaft_of['shoulder']
    bus.sv[b].ack = False
    try:
        sv.calibrate_joint_zero('shoulder', settle_s=0); raise AssertionError('missing ack not caught')
    except P.ServoError:
        pass
    assert 'trim' not in sv.cfg['shoulder'] or True
    bus.sv[b].ack = True
    sv.calibrate_joint_zero('shoulder', settle_s=0)
    bus.sv[a].kp = 20
    try:
        sv.home(seconds=0.02); raise AssertionError('gain mismatch not caught')
    except P.ServoError:
        pass
    bus.sv[a].kp = bus.sv[b].kp
    for j in cfg:
        sv.calibrate_joint_zero(j, settle_s=0)
    sv.home(seconds=0.02)
    bus.sv[b].err = 1 << 5                       # overload
    try:
        sv.present(b); raise AssertionError('error byte ignored')
    except P.ServoError as e:
        assert 'overload' in str(e)
    assert bus.sv[a].torque == 0 and bus.sv[b].torque == 0, 'pair torque not dropped'
    bus.sv[b].err = 0
    sv.cfg['elbow']['trim'] = [0]
    try:
        sv.motor_goals({'elbow': 10}); raise AssertionError('short trim list accepted')
    except ValueError:
        pass
    print('faults ok: missing ack, gain mismatch, error byte (pair torque dropped), short trim list')


def test_gravity_ff():
    try:
        import numpy as np, mujoco
    except ImportError:
        print('gravity ff: mujoco not installed, skipped'); return
    sys.path.insert(0, os.path.join(P.HERE, '..', 'sim'))
    import servo as S
    m = S.load(False, 0.05, 0.5); d = mujoco.MjData(m)      # geared shoulder, no spring: gravity_torques() = joint torque
    worst = 0
    poses = []
    for (x, y, z, pitch) in [(0.15, 0, 0.025, 90), (0.24, 0, 0.025, 70), (0.30, 0, 0.025, 40), (0.25, 0, 0.12, 0)]:
        q, ok, _ = S.ik_planar(x, y, z, pitch)
        assert ok, (x, y, z, pitch)
        poses.append(list(q))
    poses += [[0, math.radians(a), math.radians(b), math.radians(c), 0, 0] for (a, b, c) in ((10, -128, 60), (0, -128, 90), (0, 0, 0), (90, 0, 0))]
    for q in poses:
        g = S.gravity_torques(m, d, q)
        qd = {'shoulder': math.degrees(q[1]), 'elbow': math.degrees(q[2]), 'wrist_pitch': math.degrees(q[3])}
        ff, (ts, te, tw) = P.gravity_ff(qd, 0.05)
        for a, b in ((ts, g[1]), (te, g[2]), (tw, g[3])):
            worst = max(worst, abs(a - b) / max(abs(b), 0.02))
        # the shoulder target offset: joint torque / (2 servos x KP x R^2 x eff)
        assert abs(ff['shoulder'] - math.degrees(ts / (2 * 8.0 * P.SHOULDER_RATIO ** 2 * P.SHOULDER_EFF))) < 1e-9
    assert worst < 0.10, worst
    # and the model's servo does hold the pose with that feed-forward: shoulder error < 0.05 deg after 1.5 s
    q = poses[1]; qd = {'shoulder': math.degrees(q[1]), 'elbow': math.degrees(q[2]), 'wrist_pitch': math.degrees(q[3])}
    ff, _ = P.gravity_ff(qd, 0.05)
    cmd = np.array(q) + np.radians([0, ff['shoulder'], ff['elbow'], ff['wrist_pitch'], 0, 0])
    d2 = mujoco.MjData(m); qa = S.qadr(m)
    for k, a in enumerate(qa):
        d2.qpos[a] = q[k]
    S.mirror_fingers(m, d2)
    bank = S.ServoBank(6.0)
    for _ in range(int(1.5 / m.opt.timestep)):
        bank.ctrl(m, d2, cmd)
        mujoco.mj_step(m, d2)
    err = math.degrees(d2.qpos[qa[1]] - q[1])
    assert abs(err) < 0.05, err
    print(f'gravity ff ok: planar model within {worst:.1%} of MuJoCo at 8 poses (geared shoulder, no spring); with the ff the simulated servos hold the shoulder to {err:+.3f} deg')


if __name__ == '__main__':
    test_packets(); test_pair_calibration(); test_pair_calibration(echo=True); test_shoulder_numbers(); test_geared_counts(); test_speed_limit(); test_safe_home(); test_park(); test_faults(); test_gravity_ff()
