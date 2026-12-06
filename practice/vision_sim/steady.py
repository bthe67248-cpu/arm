"""Makes the arm less sensitive to servo numbers that are a bit wrong. steady(arm) adds, to any arm:

  1. gains     reads the P setting and the voltage, and works out the stiffness from XGO's numbers (nobody has to measure it).
               A P that is too soft for an arm (XGO's duck uses 5) is raised with the temporary setting: gone after a power cycle.
  2. friction  the gears hold back a known amount, against the direction of motion: the goal is moved ahead by that much
  3. settle    after a move it reads the joints, and nudges the goals until they are where they should be
  4. self_test the arm weighs itself: the sag in two poses, from above and from below, gives stiffness and friction

It never moves a goal more than MOST degrees away from where the math says.
"""
import math

import real_servo as R
from brain import P, Trouble

GOOD_K, WANT_K = (6.0, 10.0), 8.0                          # N m per radian: P depends on the voltage (40 at 7.2 V, 48 at 6.0 V)
MOST = 3.0
PAIR = {"shoulder": 2, "elbow": 2}
MOVES = ("yaw", "shoulder", "elbow", "wrist_pitch", "wrist_roll")
_gravity = P.gravity_ff


def read_gains(sv):
    """{servo: (P, volts)}"""
    ids = [m[0] for j in P.JOINT_ORDER for m in sv.cfg[j]["motors"]]
    return {i: (sv.gains(i)["kp"], sv.present(i)["volts"]) for i in ids}


def steady(arm, friction=True, settle=True, gains=True, log=None, limits=None):
    sv, log = arm.sv, log or arm.log
    st = arm.steady = dict(k=8.0, extra=dict.fromkeys(P.JOINT_ORDER, 0.0), last={}, going=dict.fromkeys(P.JOINT_ORDER, 0.0), rounds=0, moves=0,
                           friction=friction, settle=settle)

    def set_k(k, lock=False):
        if st.get("locked"):
            return
        st["k"], st["locked"] = k, lock
        P.gravity_ff = lambda q, payload_kg=0.0, masses=None, k_servo=None: _gravity(q, payload_kg, masses, k_servo or st["k"])
    arm.set_k = set_k

    def prepare(write=True):
        g = read_gains(sv)
        ps, volts = [v[0] for v in g.values()], sum(v[1] for v in g.values())/len(g)
        one = (R.stiffness(1, volts, 0) + R.stiffness(1, volts, 1))/2
        if st.get("locked") and not 0.6 < st["k"]/(sum(ps)/len(ps) if not write else max(sum(ps)/len(ps), WANT_K/one))/one < 1.7:
            raise P.ServoError(f"--stiffness {st['k']:.1f} does not fit the servos' P and voltage ({one*max(sum(ps)/len(ps), WANT_K/one):.1f}). Leave it out")
        on = [i for i in g if sv.torque_on_state(i)]
        if on and limits:                                             # it is holding something up: do not take away torque that it needs
            for i in on:
                c = int.from_bytes(sv.read_reg(i, 69, 2), "little") & 0x7FFF
                if c*0.0065 > limits.get(i, limits[0]):
                    raise P.ServoError(f"servo {i} is holding with {c*0.0065:.2f} A, more than its limit. Support the arm by hand and switch off; nothing was changed")
        if limits:                                                    # register 48, gone when the power goes off. Checked by reading it back
            ohm = (R.FITS[0]["R"] + R.FITS[1]["R"])/2
            want = {i: int(min(1000, round(1000*limits.get(i, limits[0])*ohm/volts))) for i in g}
            if want:
                sv.sync_write_reg(48, {i: list(v.to_bytes(2, "little")) for i, v in want.items()})
                P.time.sleep(0.05)
                got = {i: int.from_bytes(sv.read_reg(i, 48, 2), "little") for i in g}
                if any(abs(got[i] - want[i]) > 2 for i in g):
                    raise P.ServoError(f"the torque limits were not accepted: wanted {want}, they say {got}")
                log("   torque limits: " + ", ".join(f"{i} {limits.get(i, limits[0]):.2f} A" for i in g))
        if not write:
            set_k(sum(ps)/len(ps)*one)
            return
        if not all(GOOD_K[0] <= p*one <= GOOD_K[1] for p in ps) or len(set(ps)) > 1:
            WANT_P = int(round(WANT_K/one))
            if on:                                                    # torque is on: change goal and P together, so that the push stays the same
                ids = list(g)
                pres = sv.present_all(ids)
                goals = {i: int.from_bytes(sv.read_reg(i, P.ADDR_GOAL, 2), "little") for i in ids}
                sv.write_goals([(i, int(round(pres[i]["pos"] + (goals[i] - pres[i]["pos"])*min(1.0, g[i][0]/WANT_P)))) for i in ids])
            sv.sync_write_reg(50, {i: [WANT_P] for i in g})
            P.time.sleep(0.05)
            g2 = read_gains(sv)
            if any(v[0] != WANT_P for v in g2.values()):
                raise P.ServoError(f"could not set P to {WANT_P}: {g2}")
            log(f"   the servos had P = {sorted(set(ps))}: set to {WANT_P} until the power goes off")
            ps = [WANT_P]
        set_k((R.stiffness(ps[0], volts, 0) + R.stiffness(ps[0], volts, 1))/2)
        log(f"   P = {ps[0]}, {volts:.1f} V: stiffness {st['k']:.1f} N m per radian per servo")
    arm.prepare = prepare
    if gains:
        plain_home = sv.home

        def home(*a, **k):
            prepare()
            return plain_home(*a, **k)
        sv.home = home

    def drag(j, tq, way):
        """Degrees the goal has to lead, because the gears hold back (XGO's numbers, mean of the two fits, moving)."""
        n = PAIR.get(j, 1)
        out = 0.0
        for f in R.FITS:
            t = abs(tq)/n
            m = t + f["base"] if way*tq > 0 else max(t - f["base"], 0.0)
            hold = f["base"] + abs(t*f["le"] + m*f["lm"])
            out += hold/2
        return way*math.degrees(out*1.1/st["k"])

    plain_move = sv.move

    def move(q, *a, **k):
        """Every goal goes through here: the learned skills use it too."""
        out = {}
        tq = None
        for j, v in q.items():
            was = st["last"].get(j, v)
            d = v - was
            st["last"][j] = v
            if j in MOVES and st["friction"]:
                way = st["going"][j]
                if abs(d) > 0.015:
                    way += (math.copysign(1.0, d) - way)*0.25                # fades in over a few ticks, so it does not kick
                st["going"][j] = way
                if abs(way) > 0.01:
                    if tq is None:
                        full = dict(arm.goal or q, **q)
                        t = _gravity(full, arm.payload, None, 8.0)[1]
                        tq = dict(shoulder=t[0], elbow=t[1], wrist_pitch=t[2])
                    v += drag(j, tq.get(j, 0.0), 1 if way > 0 else -1)*abs(way)
            out[j] = v + st["extra"][j]
        return plain_move(out, *a, **k)
    sv.move = move

    def fix(want, rounds=8, close=0.13, joints=MOVES, least=0.08, gain=0.6):
        """Read, nudge, wait, until every joint is within `close` degrees. Returns the worst that is left."""
        st["moves"] += 1
        base = dict(want)
        ff = P.gravity_ff(base, arm.payload)[0]
        worst, calm, old, begin, ENOUGH = 9.0, 0, {}, dict(st["extra"]), 1.8
        for n in range(rounds):
            q = sv.read_joints()
            off = {j: base[j] - q[j] for j in joints}
            worst = max(abs(v) for v in off.values())
            if worst <= close:
                calm += 1
                if calm >= 2:
                    break
            for j, v in off.items():
                if abs(v) > close and (j not in old or abs(v) < abs(old[j][0]) - 0.02 or abs(st["extra"][j] - begin[j]) < ENOUGH):
                    # (gears stick: nothing happens until the push is big enough. But past ENOUGH degrees, something is in the way)
                    lead = st["extra"][j] + math.copysign(min(0.6, max(gain*abs(v), least)), v)
                    st["extra"][j] = max(-MOST, min(MOST, lead))
                old[j] = (v, 0)
            st["rounds"] += 1
            sv.move({j: base[j] + ff.get(j, 0.0) for j in base})             # (through the calibration, if there is one)
            arm.w.run(0.07)
        return worst
    arm.fix = fix
    arm.exactly = lambda: fix(arm.goal, 24, 0.05, MOVES, 0.05, 0.4) if st["settle"] else None      # about 1 s: before gripping and letting go

    def calm(within=0.1, patience=2.5):
        """Wait until the joints stand still. A joint that carries no weight (yaw) swings in its gear play for a while."""
        end, old = arm.w.t + patience, sv.read_joints()
        turned = 0.0
        while arm.w.t < end:
            arm.w.run(0.12)
            new = sv.read_joints()
            if max(abs(new[j] - old[j]) for j in MOVES) <= within:
                return True
            turned, old = abs(new["yaw"] - old["yaw"]), new
        if turned <= within:
            return False                                              # something else is still settling: that is not the yaw swinging
        st["swings"] = st.get("swings", 0) + 1
        if st["swings"] == 3 and not st.get("soft_yaw"):              # it keeps swinging: a softer yaw stops pumping it
            ids = [m[0] for m in sv.cfg["yaw"]["motors"]]
            now = sv.gains(ids[0])["kp"]
            sv.sync_write_reg(50, {i: [max(24, now//2)] for i in ids})
            st["soft_yaw"] = True
            log(f"   yaw swings in its gear play: its P is now {max(24, now//2)} instead of {now}")
        return False
    arm.calm = calm

    def too_far(q, part=0.95):
        """Could the arm lift itself out of this position at its current limits (XGO's friction, 10 % extra)? None, or what is too much."""
        if not limits:
            return None
        t = _gravity(q, arm.payload, None, 8.0)[1]
        for j, tq, sid in (("shoulder", t[0], 21), ("elbow", t[1], 31), ("wrist_pitch", t[2], 41)):
            tq, amps = abs(tq)/PAIR.get(j, 1), 0.0
            for f in R.FITS:
                m = tq
                for _ in range(12):
                    m = tq + 1.1*(f["base"] + f["strib"] + abs(tq*f["le"] + m*f["lm"]) + abs(tq*f["les"] + m*f["lms"]))
                amps += m/f["kt"]/2
            most = limits.get(sid, limits[0])
            if amps > part*most:
                return f"too far out: the {j} would need {amps:.2f} A there, its limit is {most:.2f} A"
        return None
    arm.too_far = too_far

    LAG, GIVE_UP = 5.0, 2.5                                               # degrees behind, seconds

    def ramp(q_from, q_to, seconds, ff=None, hz=P.RAMP_HZ):
        """Like the safer ramp, but the move waits for its slowest joint. A joint at its current limit falls behind, and then the arm is
        not on the path that was checked: the hand may swing down before the shoulder has lifted it."""
        ids = [m[0] for j in P.JOINT_ORDER for m in sv.cfg[j]["motors"]]
        missed, n = dict.fromkeys(ids, 0), max(1, int(seconds*hz))
        if limits and not too_far(dict(P.HOME, **q_from)):                # (from a bad position every way out is allowed)
            for k in (1, 2, 3, 4):
                bad = too_far(dict(P.HOME, **{j: q_from[j] + (q_to[j] - q_from[j])*k/4 for j in q_to}))
                if bad:
                    raise P.ServoError(f"{bad}. Nothing was moved")
        sv._wide = {}
        for j in q_to:
            lo, hi = sv.cfg[j]["limits_deg"]
            if not lo <= q_from[j] <= hi:
                sv._wide[j] = (min(lo, q_from[j] - 3), max(hi, q_from[j] + 3))
        sent = None
        try:
            k, tick, waited, hold = 0, 0, 0, None
            while k < n:
                tick += 1
                if hold is None:
                    k += 1
                else:                                                     # a joint is behind: send the same goal again, never an earlier one
                    waited += 1                                           # (going back made a loaded joint chase a goal that jumped back and
                    if waited > GIVE_UP*hz:                               # forth: 7 -> 9.5 -> 12 -> 7 degrees, again and again)
                        raise P.ServoError(f"{hold} cannot follow: it is {late[hold]:.0f} degrees behind. Too heavy for its current limit, or something is in the way. Holding position")
                t = k/n
                t = 10*t**3 - 15*t**4 + 6*t**5
                q = {j: q_from[j] + (q_to[j] - q_from[j])*t for j in q_to}
                out = dict(q)
                if ff is not None:
                    for j, v in ff(q).items():
                        if j in out:
                            out[j] += v
                sv.move(out)
                sent = q
                sid = ids[tick % len(ids)]
                missed[sid] = 0 if sv.check_one(sid) else missed[sid] + 1
                if missed[sid] >= sv.max_missed:
                    raise P.ServoError(f"servo {sid} ({sv.joint_of(sid)}) stopped answering; holding position, torque still on")
                P.time.sleep(1.0/hz)
                if tick % 3 == 0:
                    try:
                        here = sv.read_joints()
                    except P.ServoError:
                        continue                                          # (one lost answer: the check above counts them)
                    late = {j: abs(q[j] - here[j]) for j in MOVES if j in q}
                    worst = max(late, key=late.get)
                    if late[worst] > LAG and abs(q[worst] - q_to[worst]) + abs(q_to[worst] - q_from[worst]) > 1:
                        if hold is None:                                  # the goal stops where it is and waits
                            st["waits"] = st.get("waits", 0) + 1
                        hold = worst
                    else:
                        hold = None
                        waited = max(0, waited - 1)
        except BaseException:
            if sent is not None and arm.goal is not None:
                arm.goal = dict(arm.goal, **sent)                         # (a later move starts from here, not from where this one began)
            raise
        finally:
            sv._wide = None
    sv.ramp = ramp
    plain_go = arm.go

    def go(target, seconds):
        # the correction found at the last pose mostly belongs to that pose: let half of it go
        for j in MOVES:
            far = max(abs(target[k] - arm.goal[k]) for k in MOVES)
            if far > 4:
                st["extra"][j] *= 0.5 if far < 20 else 0.2
        plain_go(target, seconds)
        if st["settle"] and any(abs(target[j] - st.get("at", {}).get(j, 999)) > 0.2 for j in MOVES):
            fix(target, *((10, 0.09) if st.get("fine") else ()))
            if st.get("fine"):
                calm()
        st["at"] = dict(target)
    arm.go = go

    def self_test():
        """Two poses, each reached from above and from below. Returns what stiffness and friction it finds."""
        old = dict(st)
        st.update(friction=False, settle=False)
        st["extra"] = dict.fromkeys(P.JOINT_ORDER, 0.0)
        poses = [dict(P.HOME, shoulder=70, elbow=-70, wrist_pitch=0), dict(P.HOME, shoulder=48, elbow=-48, wrist_pitch=0)]
        rows = {"shoulder": [], "elbow": []}
        try:
            for p in poses:
                for way in (1, -1):
                    plain_go(dict(p, shoulder=p["shoulder"] - 5*way, elbow=p["elbow"] - 5*way), 1.5)
                    plain_go(p, 1.2)
                    arm.w.run(0.2)
                    q, ff = sv.read_joints(), P.gravity_ff(p, 0.0)
                    for j, t in (("shoulder", ff[1][0]), ("elbow", ff[1][1])):
                        rows[j].append((t/2, math.radians(p[j] + ff[0].get(j, 0.0) - q[j]), way))
            plain_go(dict(P.HOME), 2.0)                                   # (only if nothing stopped it: after a Ctrl+C nothing may move)
        finally:
            st.update(friction=old["friction"], settle=old["settle"])
        out = {}
        for j, r in rows.items():
            t = [(a[0] + b[0])/2 for a, b in (r[:2], r[2:])]
            e = [(a[1] + b[1])/2 for a, b in (r[:2], r[2:])]
            half = [(a[1] - b[1])/2 for a, b in (r[:2], r[2:])]
            # the zero of the joint does not matter for the sag: goal and reading share it
            k = sum(x*x for x in t)/max(1e-9, sum(x*y for x, y in zip(t, e)))
            out[j] = dict(k=k, friction=sum(half)/2*k)
        return out
    arm.self_test = self_test

    look_at = [0]

    def watch(n=2):
        """For loops that send goals themselves: two servos are asked how they are. A fault, heat or too much current stops everything."""
        st["at"] = {}                                                     # (the arm was moved without go)
        ids = [m[0] for j in P.JOINT_ORDER for m in sv.cfg[j]["motors"]]
        for _ in range(n):
            look_at[0] += 1
            sid = ids[look_at[0] % len(ids)]
            ok = sv.check_one(sid)
            st.setdefault("silent", {})[sid] = 0 if ok else st.get("silent", {}).get(sid, 0) + 1
            if st["silent"][sid] >= sv.max_missed:
                raise P.ServoError(f"servo {sid} ({sv.joint_of(sid)}) stopped answering; holding position, torque still on")
    arm.watch = watch
    return arm
