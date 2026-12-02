"""Lesson 10: Duet's pairing.py and the safer layer side by side, on the simulated arm."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "mujoco_lesson"))
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True
from sim_bus import *
from safer_pairing import make_safer

Safer = make_safer(P)
LEVEL = dict(yaw=0, shoulder=0, elbow=0, wrist_pitch=0, wrist_roll=0, gripper=25)
OUT45 = dict(LEVEL, shoulder=45, elbow=-45)
ALL = [("Duet ", P.Servos), ("safer", Safer)]


def arm(cls, pose, tick=None, held=0.02, **kw):
    bus = SimBus(pose, held_until=held, **kw)
    connect(bus, tick)
    return bus, cls(bus, bus.cfg)


def attempt(f):
    try:
        f()
        return "finished, no error"
    except P.ServoError as e:
        return f"stopped: {e}"


def drop(bus, t0):
    tr = np.array(bus.trace)
    w = tr[tr[:, 0] >= t0]
    return w[0, 1] - w[:, 1].min()


def main():
    print("1. Power-on: how far the arm strays from the planned ramp in the first half second (must not get worse)")
    for name, cls in ALL:
        for pose_name, pose in (("level", LEVEL), ("reaching out", OUT45)):
            bus, sv = arm(cls, pose)
            sv.home(seconds=3.0)
            off = [r[1] - pose["shoulder"] - (90 - pose["shoulder"])*(10*(r[0]/3)**3 - 15*(r[0]/3)**4 + 6*(r[0]/3)**5)
                   for r in bus.trace if r[0] < 0.5]
            print(f"   {name} {pose_name:12} {min(off):+.2f} to {max(off):+.2f} deg, ends {bus.deg('shoulder') - 90:+.2f} deg from home")

    print("\n2. A servo reports overload 1.5 s into a 3 s move")
    for victim in (11, 22, 61):
        for name, cls in ALL:
            st = {}

            def tick(b):
                if b.t > 1.5 and "t" not in st:
                    st["t"] = b.t
                    b.servos[victim]["err"] = 1 << 5
            bus, sv = arm(cls, OUT45, tick)
            r = attempt(lambda: sv.home(seconds=3.0))
            t1 = bus.t
            bus.run(1.0)
            print(f"   {name} servo {victim}: {t1 - st['t']:.2f} s until it stopped; {r[:72]}; in the next second the shoulder dropped {drop(bus, t1):.2f} deg")

    print("\n3. A servo's wire falls out 1.5 s into the move (it stops answering, but the others are fine)")
    for name, cls in ALL:
        st = {}

        def tick(b):
            if b.t > 1.5 and "t" not in st:
                st["t"] = b.t
                old = b._reply
                b._reply = lambda sid, par: None if sid == 31 else old(sid, par)
        bus, sv = arm(cls, OUT45, tick)
        r = attempt(lambda: sv.home(seconds=3.0))
        print(f"   {name}: {bus.t - st['t']:.2f} s after the wire fell out: {r}")

    print("\n4. Starting 10 degrees past a limit: the fastest that joint moves in the first 0.3 s")
    for joint, start in (("shoulder", -25), ("yaw", 125), ("wrist_pitch", -100)):
        for name, cls in ALL:
            bus, sv = arm(cls, dict(OUT45, **{joint: start}), ignore_limits=True)
            k, fastest, old = P.JOINT_ORDER.index(joint), [0], bus.run

            def run(sec):
                for _ in range(max(1, int(round(sec/0.002)))):
                    old(0.002)
                    if 0.02 < bus.t < 0.3:
                        fastest[0] = max(fastest[0], abs(math.degrees(bus.d.qvel[bus.da[k]])))
            bus.run = run
            r = attempt(lambda: sv.home(seconds=3.0))
            print(f"   {name} {joint:12} {fastest[0]:4.0f} deg/s; {r}; ends at {bus.deg(joint):.1f} (home is {P.HOME[joint]})")

    print("\n5. A slow adapter (5 ms per reply): does listening get in the way?")
    for name, cls in ALL:
        bus, sv = arm(cls, OUT45, held=0.0, reply_delay=0.005)
        bus.held_until = 0.12
        r = attempt(lambda: sv.home(seconds=3.0))
        print(f"   {name}: {r}; took {bus.t:.1f} s, ends {bus.deg('shoulder') - 90:+.2f} deg from home")

    print("\n6. Switching off: pulling the power, or park_and_off to the upright park pose (shoulder 100, elbow -10)")
    print("   (the shoulder spring lifts a switched-off arm, so the old low pose 30 mm above the table no longer stays put)")
    park = dict(yaw=0, shoulder=100, elbow=-10, wrist_pitch=0, wrist_roll=0, gripper=25)
    for name in ("pull the power", "park_and_off"):
        bus, sv = arm(Safer, dict(P.HOME))
        sv.home(seconds=1.0)
        if name == "pull the power":
            t0 = bus.t
            sv.torque(list(bus.servos), False)
        else:
            sv.park_and_off(park)
            t0 = bus.t
        bus.run(1.5)
        f = np.array([r for r in bus.trace if r[0] >= t0])
        v = abs(np.gradient(f[:, 6], f[:, 0])).max()
        print(f"   {name:15} gripper starts at {f[0, 6]:.0f} mm, ends at {f[-1, 6]:.0f} mm after 1.5 s (fastest {v/1000:.2f} m/s)")

    print("\n7. Zeroing fails (the second servo does not answer), on Duet's fake servos")
    import time
    P.time = time
    import test_pairing as T
    for name, cls in ALL:
        for counts in (5, 8, 40):
            real, tmp = os.path.join, tempfile.mkdtemp()
            T.os.path.join = lambda a, *b: real(tmp, *b) if a == "/tmp" else real(a, *b)
            try:
                base, bus, shafts, cfg = T.make_arm(7)
            finally:
                T.os.path.join = real
            sv = cls(bus, cfg)
            for j in cfg:
                sv.calibrate_joint_zero(j, settle_s=0)
            a, b = shafts["shoulder"]
            bus.shaft["shoulder"] += counts
            bus.sv[b].ack = False
            attempt(lambda: sv.calibrate_joint_zero("shoulder", settle_s=0))
            bus.sv[b].ack = True
            r1 = attempt(lambda: cls(bus, P.load_config()).home(seconds=0.02))     # after a restart, from the saved file
            attempt(lambda: sv.calibrate_joint_zero("shoulder", settle_s=0))
            r2 = attempt(lambda: sv.home(seconds=0.02))
            print(f"   {name} {counts:2} counts off: home after the failure: {r1[:76]}; after zeroing again: {r2}")


if __name__ == "__main__":
    main()
