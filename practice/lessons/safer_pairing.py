"""A safer layer on top of Duet's pairing.py (which is not changed). Tested in simulation only, never on real servos.

What it changes:
  1. A move listens while it moves: one servo is read on every tick (all 8 in about 0.16 s).
     A reported fault, or a servo that stops answering, stops the move and HOLDS, instead of carrying on or dropping.
  2. A joint that starts past its limit is eased back by the ramp instead of snapping to the limit.
  3. A zeroing that fails is remembered in the config, and home() refuses until that joint is zeroed again.
  4. home() allows 3 counts between the servos of a pair, not 8.
  5. k_servo sets the gravity help to the stiffness YOU measured (lesson 10). Duet's home() always assumes 8.
"""


def make_safer(P):
    class SaferServos(P.Servos):
        drop_on_fault = False          # True = Duet's behaviour: torque off, the arm falls
        k_servo = 8.0                  # N m per radian, per servo: measure yours
        max_missed = 5                 # replies in a row that may go missing before it counts as a fault
        _checking = False
        _wide = None

        # ------------------------------------------------ faults
        def on_fault(self, sid, err):
            if self.drop_on_fault:
                return super().on_fault(sid, err)
            raise P.ServoError(f"servo {sid} ({self.joint_of(sid)}) reports {P.describe_error(err)}; holding position, torque still on")

        def check_one(self, sid):
            """Read one servo without retries. Returns False if it did not answer. A fault raises."""
            self._send(P.packet(sid, P.READ, bytes([P.ADDR_PRESENT, P.PRESENT_LEN])))
            return self._status(sid, P.PRESENT_LEN, raise_on_missing=False) is not None

        # ------------------------------------------------ limits
        def motor_goals(self, joint_deg):
            if not self._wide:
                return super().motor_goals(joint_deg)
            old = {j: self.cfg[j]["limits_deg"] for j in joint_deg}
            try:
                for j, (lo, hi) in old.items():
                    w = self._wide.get(j, (lo, hi))
                    self.cfg[j]["limits_deg"] = [min(lo, w[0]), max(hi, w[1])]
                return super().motor_goals(joint_deg)
            finally:
                for j, lim in old.items():
                    self.cfg[j]["limits_deg"] = lim

        # ------------------------------------------------ moving
        def ramp(self, q_from, q_to, seconds, ff=None, hz=P.RAMP_HZ):
            ids = [m[0] for j in P.JOINT_ORDER for m in self.cfg[j]["motors"]]
            missed = dict.fromkeys(ids, 0)
            n = max(1, int(seconds*hz))
            # only as much room past a limit as this joint already uses (plus the gravity help)
            self._wide = {}
            for j in q_to:
                lo, hi = self.cfg[j]["limits_deg"]
                if not lo <= q_from[j] <= hi:
                    self._wide[j] = (min(lo, q_from[j] - 3), max(hi, q_from[j] + 3))
            try:
                for k in range(1, n + 1):
                    s = k/n
                    s = 10*s**3 - 15*s**4 + 6*s**5
                    q = {j: q_from[j] + (q_to[j] - q_from[j])*s for j in q_to}
                    if ff is not None:
                        for j, v in ff(q).items():
                            if j in q:
                                q[j] += v*8.0/self.k_servo
                    self.move(q)
                    sid = ids[k % len(ids)]
                    missed[sid] = 0 if self.check_one(sid) else missed[sid] + 1
                    if missed[sid] >= self.max_missed:
                        raise P.ServoError(f"servo {sid} ({self.joint_of(sid)}) stopped answering; holding position, torque still on")
                    P.time.sleep(1.0/hz)
            finally:
                self._wide = None

        def home(self, target=P.HOME, seconds=3.0, payload_kg=0.0, max_pair_mismatch=3):
            bad = [j for j in P.JOINT_ORDER if self.cfg[j].get("zero_ok") is False]
            if bad:
                raise P.ServoError(f"zero these joints again first, the last try failed: {', '.join(bad)}")
            super().home(target, seconds, payload_kg, max_pair_mismatch)

        def park_and_off(self, pose, seconds=3.0, payload_kg=0.0):
            """Lower the arm to `pose` (just above foam), then switch off. Use this instead of pulling the power."""
            q0 = self.read_joints()
            self.ramp(q0, dict(pose), seconds, lambda q: P.gravity_ff(q, payload_kg)[0])
            self.torque([m[0] for j in P.JOINT_ORDER for m in self.cfg[j]["motors"]], False)

        # ------------------------------------------------ zeroing
        def calibrate_joint_zero(self, joint, settle_s=0.3, at_deg=None):
            self.cfg[joint]["zero_ok"] = False
            P.save_config(self.cfg)
            got = super().calibrate_joint_zero(joint, settle_s, at_deg)
            self.cfg[joint]["zero_ok"] = True
            P.save_config(self.cfg)
            return got

    return SaferServos
