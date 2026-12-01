"""ONE servo on the bench, before it goes into the arm: what is it set to, and does it obey the current limit? TESTED ON PRETEND HARDWARE ONLY.

    python bench.py COM5 11              read its settings (nothing moves, nothing is changed)
    python bench.py COM5 11 limit 0.6    it holds where it is for 20 s. Twist the horn slowly by hand: the current may not go over the limit
    python bench.py COM5 11 play         it holds. Wiggle the horn gently: how far does it turn freely?

Only with one servo alone, clamped, nothing on its horn. It goes limp at the end, which in the assembled arm would drop the arm.
Nothing here writes the servo's permanent memory: P (50) and the torque limit (48) are gone when the power goes off.
"""
import sys

from link import *

OHM = (real_servo.FITS[0]["R"] + real_servo.FITS[1]["R"])/2


def show(sv, sid):
    v = sv.present(sid)["volts"]
    r = lambda a, n: int.from_bytes(sv.read_reg(sid, a, n), "little")
    g = sv.gains(sid)
    print(f"servo {sid}: {v:.1f} V, {r(63, 1)} C")
    print(f"   P = {g['kp']} now, {g['kp_stored']} stored: {real_servo.stiffness(g['kp'], v):.2f} N m per radian now (the arm wants about 8)")
    print(f"   unload bits (19) = {r(19, 1)}: bit 4 is heat, bit 8 is current, bit 32 is overload on some servos. A set bit means it goes LIMP by itself then")
    print(f"   protection current (28) = {r(28, 2)} = {r(28, 2)*0.0065:.2f} A after {r(38, 1)/100:.2f} s")
    print(f"   torque limit (48) = {r(48, 2)/10:.1f} %, registers 44 and 46 = {r(44, 2)} and {r(46, 2)} (the arm's programs always write 0 to these two)")


def main(a):
    if len(a) < 2 or not a[1].isdigit():
        sys.exit(__doc__)
    port, sid, job = a[0], int(a[1]), (a[2] if len(a) > 2 else "read")
    bus = PcBus(FAKE["servos"] if port == "fake" else port)
    P.time = clock
    sv = P.Servos(bus, json.loads(json.dumps(P.DEFAULT)))
    try:
        show(sv, sid)
        if job == "read":
            return
        if job not in ("limit", "play"):
            sys.exit(__doc__)
        amps = float(a[3]) if len(a) > 3 else 0.6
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
    except KeyboardInterrupt:
        print("\nstopped by you")
    except P.ServoError as e:
        print(f"STOPPED: {e}")
    finally:
        try:
            if job != "read":
                sv.torque([sid], False)
                print("torque off")
        except (P.ServoError, Unplugged):
            print("could not switch its torque off: cut the power")
        bus.s.close()


if __name__ == "__main__":
    main(sys.argv[1:])
