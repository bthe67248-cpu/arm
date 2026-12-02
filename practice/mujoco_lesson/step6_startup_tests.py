"""Step 6: do the problems found by reading the code really happen? Runs the real pairing.py on a simulated arm."""
from sim_bus import *

POSES = {"home pose": dict(P.HOME),
         "reaching out, 45 deg up": dict(yaw=0, shoulder=45, elbow=-45, wrist_pitch=0, wrist_roll=0, gripper=25),
         "arm straight out, level": dict(yaw=0, shoulder=0, elbow=0, wrist_pitch=0, wrist_roll=0, gripper=25)}


def ramp_part(pose, t):
    """How far the 3 s ramp itself is meant to have moved the shoulder by time t."""
    x = min(1, t/3.0)
    return (90 - pose["shoulder"])*(10*x**3 - 15*x**4 + 6*x**5)


def power_on(pose, ff, reply_delay=0.0, hand=True):
    """Switch on, and measure how far the arm is from where the ramp wants it in the first half second."""
    real = P.gravity_ff
    ramp = P.Servos.ramp
    bus = SimBus(pose, reply_delay=reply_delay)
    if hand:
        bus.held_until = 1e9
    sv = connect(bus)
    start = {}

    def spy(self, *a, **k):
        start["t"] = bus.t
        if hand:
            bus.held_until = bus.t + 0.0201          # the hand lets go one tick into the ramp
        return ramp(self, *a, **k)

    old_torque = sv.torque

    def torque(ids, on):
        old_torque(ids, on)
        if not hand and 21 in ids and not start.get("go"):
            start["go"] = True
            bus.held_until = 0                       # the hand lets go as soon as the shoulder has torque
    sv.torque = torque
    if not hand:
        bus.held_until = 1e9
    if ff == "off":
        P.gravity_ff = lambda q, payload=0.0: ({}, None)
    if ff == "fade in":
        def faded(q, payload=0.0):
            k = min(1.0, (bus.t - start["t"])/0.5)
            return {j: v*k for j, v in real(q, payload)[0].items()}, None
        P.gravity_ff = faded
    P.Servos.ramp = spy
    try:
        sv.home(seconds=3.0)
    finally:
        P.gravity_ff, P.Servos.ramp = real, ramp
    tr = np.array(bus.trace)
    w = tr[(tr[:, 0] > start["t"] - reply_delay*20) & (tr[:, 0] < start["t"] + 0.5)]
    off = [r[1] - pose["shoulder"] - ramp_part(pose, max(0, r[0] - start["t"])) for r in w]
    g = [x for t, x in bus.goals[:2]]
    return (g[1][22] - g[0][22])*360/4096, min(off), max(off), abs(w[:, 2]).max()


def test_jump():
    print("A. Power-on: the goal jump, and how far the arm really strays from the planned ramp (0 = perfect)")
    for title, ff, delay, hand in (("as written, hand lets go just after the ramp starts", "on", 0, True),
                                   ("gravity help removed", "off", 0, True),
                                   ("the 'obvious fix': fade the help in over 0.5 s", "fade in", 0, True),
                                   ("as written, slow adapter (5 ms a reply), hand lets go at torque-on", "on", 0.005, False)):
        print("   " + title)
        for name, pose in POSES.items():
            j, lo, hi, v = power_on(pose, ff, delay, hand)
            print(f"      {name:25} goal jump {j:+.2f} deg, arm strays {lo:+.2f} to {hi:+.2f} deg, fastest {v:.0f} deg/s")


def test_supported():
    print("\nB. Switching on while something holds the arm up: does the arm push on the support, or just carry itself?")
    for name, pose in POSES.items():
        bus = SimBus(pose, held_until=0.30)
        connect(bus).home(seconds=3.0)
        tr = np.array(bus.trace)
        push = tr[(tr[:, 0] > 0.005) & (tr[:, 0] < 0.02)][:, 3].max()
        need = P.gravity_ff(pose)[1][0]/2
        print(f"   {name:25} each servo pushes {push:.3f} N m, and carrying the arm needs {need:.3f}: extra push {push - need:+.3f}")


def test_outside_limits():
    print("\nC. Starting with a joint past its software limit")
    for joint, start in (("shoulder", -25), ("yaw", 125), ("wrist_pitch", -100)):
        pose = dict(POSES["reaching out, 45 deg up"])
        pose[joint] = start
        bus = SimBus(pose, held_until=0.020, ignore_limits=True)
        k = P.JOINT_ORDER.index(joint)
        speed = []
        old = bus.run

        def run(sec):
            for _ in range(int(round(sec/0.002))):
                old(0.002)
                if bus.t > 0.02:
                    speed.append((bus.t, abs(math.degrees(bus.d.qvel[bus.da[k]]))))
        bus.run = run
        connect(bus).home(seconds=3.0)
        sid, sgn = bus.cfg[joint]["motors"][0]
        jump = sgn*(bus.goals[1][1][sid] - bus.goals[0][1][sid])*360/4096
        print(f"   {joint:12} starts at {start:5} deg: first goal jumps {jump:+.1f} deg, peak speed "
              f"{max(s for t, s in speed if t < 0.3):.0f} deg/s (a normal 3 s ramp peaks at {max(s for t, s in speed if t > 0.6):.0f})")


def test_faults():
    print("\nD. A servo reports overload halfway through a 3 s move")
    state = {}

    def tick(bus):
        if bus.t > 1.5 and "at" not in state:
            bus.servos[22]["err"] = 1 << 5
            state["at"], state["reads"] = bus.t, bus.reads
    bus = SimBus(POSES["reaching out, 45 deg up"], held_until=0.02)
    sv = connect(bus, tick)
    raised = None
    try:
        sv.home(seconds=3.0)
    except P.ServoError as e:
        raised = e
    print(f"   fault set at t = {state['at']:.2f} s. Replies read during the rest of the move: {bus.reads - state['reads']}. "
          f"home() raised: {raised}")
    print(f"   the program kept driving for {bus.t - state['at']:.2f} s after the fault, shoulder torque still on: {bool(bus.servos[22]['torque'])}")
    try:
        sv.present(22)
    except P.ServoError as e:
        print("   the next read does notice it:", e)

    print("\nE. Cutting power to the whole arm (the E-stop)")
    park = dict(zip(P.JOINT_ORDER, np.degrees(S.ik_planar(0.15, 0, 0.026, 80)[0])))
    park["wrist_roll"], park["gripper"] = 0, 25
    upright = dict(yaw=0, shoulder=100, elbow=-10, wrist_pitch=0, wrist_roll=0, gripper=25)     # brain.PARK: the pose that stays put with torque off
    print("   (the shoulder spring lifts the arm when the servos let go: low poses still drop for a moment, then swing up and fold; only the upright park stays)")
    for name, pose in {**POSES, "parked low, 30 mm up": park, "parked upright (PARK)": upright}.items():
        bus = SimBus(pose, held_until=0.02)
        sv = connect(bus)
        sv.home(target=pose, seconds=1.0)
        bus.run(0.5)
        z0, t0 = tcp_mm(bus.m, bus.d)[2], bus.t
        sv.torque(list(bus.servos), False)               # what the E-stop does: every servo off
        bus.run(1.5)
        tr = np.array(bus.trace)
        fall = tr[tr[:, 0] > t0]
        hit = fall[fall[:, 6] < 15]
        when = f"gripper is 15 mm from the table after {hit[0, 0] - t0:.2f} s, moving {abs(np.gradient(fall[:, 6], fall[:, 0])[len(fall) - len(fall[fall[:, 0] >= hit[0, 0]])]):.0f} mm/s" \
            if len(hit) else f"gripper ends at {fall[-1, 6]:.0f} mm"
        print(f"   {name:25} gripper starts at {z0:.0f} mm; {when}")


def test_failed_zero():
    print("\nF. A pair that was zeroed properly is zeroed again, and the second servo does not answer (Duet's fake servos)")
    import test_pairing as T
    for counts in (5, 8, 9, 40):
        real_join, tmp = os.path.join, tempfile.mkdtemp()
        T.os.path.join = lambda a, *b: real_join(tmp, *b) if a == "/tmp" else real_join(a, *b)
        try:
            sv, bus, shaft_of, cfg = T.make_arm(7)
        finally:
            T.os.path.join = real_join
        for j in cfg:
            sv.calibrate_joint_zero(j, settle_s=0)
        a, b = shaft_of["shoulder"]
        bus.shaft["shoulder"] += counts                  # this time you hold it slightly differently
        saved = open(P.CONFIG).read()
        bus.sv[b].ack = False
        try:
            sv.calibrate_joint_zero("shoulder", settle_s=0)
            result = "no error"
        except P.ServoError:
            result = "error shown"
        bus.sv[b].ack = True
        mm = sv.pair_mismatch_counts("shoulder")
        same = open(P.CONFIG).read() == saved
        try:
            sv.home(seconds=0.02)
            home = "home() ACCEPTS it"
        except P.ServoError:
            home = "home() refuses"
        extra = S.KP*abs(mm)*2*math.pi/4096/2
        print(f"   held {counts*360/4096:.1f} deg differently: {result}, config unchanged: {same}, pair now {mm:+.0f} counts apart, "
              f"{home} ({extra:.3f} N m extra on one servo)")


def test_stale_length():
    print("\nG. Make the upper arm 5 mm longer in the model, and leave the IK's typed-in 110 alone")
    m = S.load(payload=0.0)
    m.body_pos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "fore")][0] += 0.005
    d = mujoco.MjData(m)
    for x, y, z, pitch in ((0.12, 0.09, 0.016, 90), (0.30, 0, 0.021, 30)):
        q, ok, why = S.ik_planar(x, y, z, pitch)
        set_pose(m, d, q)
        print(f"   target {x*1000:.0f}, {y*1000:.0f}: IK says {why!r}, but the tip misses by {math.dist(tcp_mm(m, d), (x*1000, y*1000, z*1000 + LIFT)):.1f} mm")


def test_power():
    print("\nH. Current at 7.2 V, and what the 12 V adapter must give (90 % buck efficiency is an assumption)")
    from step4_move import simulate
    for T in (1.2, 0.8, 0.5, 0.3):
        r = simulate((300, 0, 25, 30), True, V=7.2, move_s=T)
        print(f"   {T} s move: peak {r['amps']:.2f} A at 7.2 V = {r['amps']*7.2/0.9/12:.2f} A from the adapter")
    stall = S.supply_current(S.KT/S.RW*7.2, 0, 7.2)
    for n in (2, 4, 5, 6, 8):
        print(f"   {n} servos stalled at once: {n*stall:.1f} A at 7.2 V = {n*stall*7.2/0.9/12:.1f} A from the adapter"
              + ("  (over the 8 A buck)" if n*stall > 8 else "") + ("  (over the 5 A adapter)" if n*stall*7.2/0.9/12 > 5 else ""))


if __name__ == "__main__":
    test_jump()
    test_supported()
    test_outside_limits()
    test_faults()
    import time
    P.time = time
    test_failed_zero()
    test_stale_length()
    test_power()
