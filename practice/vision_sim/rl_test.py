"""Test a learned policy in the full physics world, which it never trained in: real servo packets, gravity, sag, contact,
rendered pictures and the Vision AI's messages.

    python rl_test.py g11 50            50 random blocks
    python rl_test.py g11 50 double     hidden errors twice as big (or: blind = the wrist camera sees nothing)
    python rl_test.py g11 one 7         one block, with a step-by-step print
    python rl_test.py g11 film 7        one block, saved as policy.mp4
"""
import multiprocessing as mp
import sys

from rl_env import ACT, observe, ONE, STACK, STEP_TURN, STEP_XY, STEP_Z, STEPS, Z_GRIP, Z_TOP
from vai import CX, CY
from run_one import *


UNALIGNED = {"g12_640": "g12s_lo"}   # the unaligned grab used beside each aligned policy: g12s_lo = g12_640 fine-tuned with a small
                                     # action-change cost (fewer turn reversals, square closes; cad_v4/out/pickup/REPORT.md, 12-09)


class Net:
    """The whole policy in plain numpy: this is all the UNO Q would have to run."""
    def __init__(self, name):
        z = np.load(os.path.join(HERE, "policies", name + ".npz"))
        self.L = [(z[f"net_{k}_weight"].astype(np.float32), z[f"net_{k}_bias"].astype(np.float32)) for k in (0, 2, 4)]

    def __call__(self, x):
        for k, (W, b) in enumerate(self.L):
            x = W @ x + b
            x = np.where(x > 0, x, np.expm1(np.minimum(x, 0))) if k < 2 else np.tanh(x)
        return x


class BoxFilter:
    """Kalman filter on the Vision AI box (x1, y1, x2, y2, pixels), one per corner coordinate, constant speed in the picture.
    The detector's corners jitter by a few pixels from one frame to the next, and the policy answered that jitter with small
    back-and-forth moves. A missed frame only predicts. A jump far beyond the jitter (another block, a new view) starts over."""
    def __init__(self, r=3.0, q=20.0, gate=40.0):
        self.r2, self.q, self.gate, self.x, self.P = r*r, q, gate, None, None
        self.F = np.array([[1.0, 1.0], [0.0, 1.0]])
        self.Q = q*np.array([[0.25, 0.5], [0.5, 1.0]])

    def predict(self):
        if self.x is not None:
            self.x = self.x @ self.F.T
            self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, z):
        self.predict()
        if self.x is None or np.abs(z - self.x[:, 0]).max() > self.gate:
            self.x, self.P = np.c_[z, np.zeros(4)], np.diag([self.r2, 100.0])
            return z.copy()
        K = self.P[:, 0]/(self.P[0, 0] + self.r2)
        self.x = self.x + np.outer(z - self.x[:, 0], K)
        self.P = self.P - np.outer(K, self.P[0, :])
        return self.x[:, 0].copy()


class GoalStream:
    """Sends the arm's goal 50 times a second and moves it smoothly from the last decision's goal to the new one, instead of
    one jump 8 times a second. A jump makes each servo lurch and stop every 0.12 s: that is the shake on the way down.
    On the real arm a thread calls tick() every 20 ms (with the bus behind a lock); in the simulation the world calls it.
    mode "minjerk": a minimum-jerk move to each new goal in `seconds`, from standing and ending standing. Decisions come
        exactly that often, so the sent goal stops at every decision: the joints still slow to 10-25 % of their speed
        8 times a second (approach_compare.py).
    mode "carry": each new goal starts from where the sent goal is now AND how fast it is moving (a cubic, so the speed
        never jumps), taking a little longer than the measured time between decisions so the next goal arrives before it
        stops. It ends moving on at the speed of this step when the step goes the same way as the last one (the policy is
        still coming down), and at rest after a reversal or a step under 0.2 deg (slow down, settle). Of the end speeds
        allowed it takes the one with the least peak acceleration. Uses only goals already given, never the next one.
        The first step after start() has no step before it: with first_carries it may end moving too (the stack demo's
        descent stopped dead 0.12 s in, at the second decision, on every pickup: pickup_compare.py), and its time has the
        same 1.15 x margin as the later ones (it was exactly one decision long, so it ended just as the next goal came)."""
    first_carries = True

    def __init__(self, arm, seconds=0.12, mode="minjerk"):
        self.arm, self.T, self.a, self.mode = arm, (1.15*seconds if mode == "carry" and self.first_carries else seconds), None, mode
        self.v0 = self.v1 = self.step = None
        self.last = None                                                    # when the last goal came

    def now(self):
        return self.arm.w.t

    def start(self, goal):
        """Begin at rest at this goal (the one the servos already have)."""
        self.a, self.b, self.t0 = dict(goal), dict(goal), self.now()
        self.v0 = self.v1 = {j: 0.0 for j in goal}

    def state(self, t=None):
        """The sent goal and its speed (deg/s) at time t."""
        u = ((self.now() if t is None else t) - self.t0)/self.T
        if self.mode != "carry":
            s = min(max(u, 0.0), 1.0)
            pos, vel = s*s*s*(10 - 15*s + 6*s*s), 30*s*s*(1 - s)**2/self.T
            return ({j: self.a[j] + pos*(self.b[j] - self.a[j]) for j in self.b}, {j: vel*(self.b[j] - self.a[j]) for j in self.b})
        if u >= 1.0:                                                        # no new goal in time: hold the last one
            return dict(self.b), {j: 0.0 for j in self.b}
        u, T = max(u, 0.0), self.T
        h = (2*u**3 - 3*u**2 + 1, u**3 - 2*u**2 + u, -2*u**3 + 3*u**2, u**3 - u**2)
        dh = ((6*u**2 - 6*u)/T, 3*u**2 - 4*u + 1, (6*u - 6*u**2)/T, 3*u**2 - 2*u)
        pos = {j: h[0]*self.a[j] + h[1]*T*self.v0[j] + h[2]*self.b[j] + h[3]*T*self.v1[j] for j in self.b}
        vel = {j: dh[0]*self.a[j] + dh[1]*self.v0[j] + dh[2]*self.b[j] + dh[3]*self.v1[j] for j in self.b}
        return pos, vel

    def here(self):
        return self.state()[0]

    def set(self, cmd):
        t = self.now()
        if self.a is None:
            self.start(cmd)
        a, v = self.state(t)
        if self.mode == "carry":
            if self.last is not None:                                       # 1.15 x the measured time between goals
                self.T = float(np.clip(0.7*self.T + 0.3*1.15*(t - self.last), 0.08, 0.35))
            T, v1 = self.T, {}
            for j in cmd:
                d, prev = cmd[j] - a[j], (self.step or {}).get(j)
                step = cmd[j] - self.b[j]
                goes_on = step*prev > 0 if prev is not None else self.first_carries    # the first step: nothing to reverse
                ends = np.linspace(0.0, d/T, 9) if goes_on and abs(step) > 0.2 and d*step > 0 else np.zeros(1)
                acc = [max(abs(6*d - 4*T*v[j] - 2*T*e), abs(-6*d + 2*T*v[j] + 4*T*e)) for e in ends]   # x T^2, at both ends
                v1[j] = float(ends[int(np.argmin(acc))])
            self.step = {j: cmd[j] - self.b[j] for j in cmd}
            self.v0, self.v1 = v, v1
        self.last = t
        self.a, self.b, self.t0 = a, dict(cmd), t
        if self.tick not in self.arm.w.tickers:
            self.arm.w.tickers.append(self.tick)

    def tick(self):
        self.arm.sv.move(self.here())

    def stop(self):
        if self.tick in self.arm.w.tickers:
            self.arm.w.tickers.remove(self.tick)
            self.arm.sv.move(self.b)                                        # the last decision's goal, whole


class ToolStream:
    """The descent ramped in the tool point's coordinates (x, y, z mm, turn deg) instead of the joints' (Skill.stream_space "tool").
    Each policy decision gives a target; the ramp is the same "carry" cubic as GoalStream's, per axis, replanned from the
    commanded tool pose AND its speed, on a trajectory clock. Every 20 ms bus tick takes the next sample, solves IK there
    (gripper down, roll = yaw - turn: Skill.joints, so the same grasp geometry and joint limits), adds the gravity help and
    sends it. So a sideways correction that reverses y only turns y round: z keeps coming down (in joint space the shoulder,
    elbow and pitch all reverse together, and the joint ramp stopped them all).
      - first step: may end moving (GoalStream.first_carries); ends at rest after a reversal or a step under 0.2.
      - a sample that IK cannot reach, or that needs a joint faster than `cap` (or a jump from the last sample: a different
        solution), is not sent: the trajectory clock advances less (1/2, 1/4, 1/10 of the tick: the whole tool motion slows
        together); if none works the last sample is held (a stop). Both are counted in `events`.
      - when the policy says close, finish() brings the commanded pose from where it is and how fast it moves to the
        last accepted target and to rest, taking as long as a bounded deceleration needs; the last sample sent is exactly
        that pose, and stop() sends nothing more (no snap). arm.goal becomes that command, so the slide starts from it.
      - `done` turns True only on the tick that actually sends that terminal sample. Slowed or held ticks push it later
        than finish()'s planned time, so arrive() runs the world one bus tick at a time until done (or a timeout) instead
        of a fixed wait; `handoff` records what was asked, what was last sent and where the hand is."""
    cap = 250.0                                   # deg/s per joint, commanded (the servo model's no-load speed is about 660 deg/s)
    a_stop = 1500.0                               # mm/s^2 (and deg/s^2 for turn): the most deceleration finish() uses
    AX = ("x", "y", "z", "turn")
    bus_dt = 0.002                                # s between goal writes while it streams (the world's ticker period is set to it,
                                                  # then put back): each write is a step the servo answers with a pulse, so 20 ms
                                                  # writes left a 50 Hz ripple in the hand's speed (1.6 mm/s rms on ref 0); 10 ms:
                                                  # 0.66, 2 ms: 0.58 (each write then moves about one count, 0.088 deg). The real
                                                  # bus and PC loop must keep this rate: not checked on the arm
    late = 0.3                                    # s: how much longer than planned arrive() waits for the terminal sample
    trace = None                                  # set to a list to keep every sample (pickup_trace.py)

    def __init__(self, skill, seconds=0.12):
        self.skill, self.arm = skill, skill.arm
        self.T = 1.15*seconds if GoalStream.first_carries else seconds
        self.a = self.b = self.v0 = self.v1 = self.step = self.last = None
        self.tau, self.cmd, self.cmd_v, self.q_last = 0.0, None, None, None
        self.events, self.finishing, self.done, self.handoff = [], False, False, None

    def start(self, q_goal):
        """At rest at the joint goal the servos already have."""
        from arm_math import fk
        x, y, z = fk(*[q_goal[j] for j in ("yaw", "shoulder", "elbow", "wrist_pitch")])
        self.cmd = dict(x=x, y=y, z=z, turn=q_goal["yaw"] - q_goal["wrist_roll"])
        self.cmd_v = {k: 0.0 for k in self.AX}
        self.a, self.b, self.v0, self.v1 = dict(self.cmd), dict(self.cmd), dict(self.cmd_v), dict(self.cmd_v)
        self.q_last, self.tau = dict(q_goal), self.T

    def now(self):
        return self.arm.w.t

    def state(self, tau):
        """Pose and speed (per second of trajectory clock) of the current segment."""
        T = self.T
        if tau >= T - 1e-9:
            return dict(self.b), {k: 0.0 for k in self.AX}
        u = max(tau, 0.0)/T
        h = (2*u**3 - 3*u**2 + 1, u**3 - 2*u**2 + u, -2*u**3 + 3*u**2, u**3 - u**2)
        dh = ((6*u**2 - 6*u)/T, 3*u**2 - 4*u + 1, (6*u - 6*u**2)/T, 3*u**2 - 2*u)
        pos = {k: h[0]*self.a[k] + h[1]*T*self.v0[k] + h[2]*self.b[k] + h[3]*T*self.v1[k] for k in self.AX}
        vel = {k: dh[0]*self.a[k] + dh[1]*self.v0[k] + dh[2]*self.b[k] + dh[3]*self.v1[k] for k in self.AX}
        return pos, vel

    def set_tool(self, tip, turn):
        t = self.now()
        tgt = dict(x=float(tip[0]), y=float(tip[1]), z=float(tip[2]), turn=float(turn))
        tgt["turn"] += 360.0*round((self.cmd["turn"] - tgt["turn"])/360.0)       # continuous: never the long way round
        if self.last is not None:
            self.T = float(np.clip(0.7*self.T + 0.3*1.15*(t - self.last), 0.08, 0.35))
        T, a, v, v1 = self.T, dict(self.cmd), dict(self.cmd_v), {}
        for k in self.AX:
            d, prev, step = tgt[k] - a[k], (self.step or {}).get(k), tgt[k] - self.b[k]
            goes_on = step*prev > 0 if prev is not None else GoalStream.first_carries
            ends = np.linspace(0.0, d/T, 9) if goes_on and abs(step) > 0.2 and d*step > 0 else np.zeros(1)
            acc = [max(abs(6*d - 4*T*v[k] - 2*T*e), abs(-6*d + 2*T*v[k] + 4*T*e)) for e in ends]
            v1[k] = float(ends[int(np.argmin(acc))])
        self.step = {k: tgt[k] - self.b[k] for k in self.AX}
        self.a, self.b, self.v0, self.v1, self.tau, self.last = a, tgt, v, v1, 0.0, t
        if self.trace is not None:
            self.trace.append(("set", t, dict(tgt), dict(v1), T))
        self._on()

    def _on(self):
        w = self.arm.w
        if self.tick not in w.tickers:
            if not w.tickers:                                                  # alone on the bus: its own write period
                self._steps_was = getattr(w, "tick_steps", 40)
                w.tick_steps = max(1, int(round(self.bus_dt/w.dt)))
            w.tickers.append(self.tick)

    def tick(self, dt=None):
        dt = dt or getattr(self.arm.w, "tick_steps", 40)*self.arm.w.dt
        q0 = self.q_last
        for k in (1.0, 0.5, 0.25, 0.1):
            tau = self.tau + k*dt
            pos, vel = self.state(tau)
            q = self.skill.joints((pos["x"], pos["y"], pos["z"]), pos["turn"])
            if q is None:
                why = "ik"
                continue
            fast = max(abs(q[j] - q0[j]) for j in ("yaw", "shoulder", "elbow", "wrist_pitch", "wrist_roll"))/dt
            if fast > self.cap:
                why = f"joint {fast:.0f} deg/s"
                continue
            if k < 1.0:
                self.events.append((self.now(), "slowed", k, why))
            break
        else:
            self.events.append((self.now(), "held", 0.0, why))                     # nothing reachable: stay (a stop)
            self.cmd_v = {k_: 0.0 for k_ in self.AX}
            self.send(q0)
            return
        if not self.finishing and self.tau < self.T <= tau and any(abs(x) > 1e-6 for x in self.v1.values()):
            self.events.append((self.now(), "expired", 0.0, "no new target before the segment ended moving"))
        self.tau, self.cmd, self.cmd_v, self.q_last = tau, pos, {a: vel[a]*k for a in self.AX}, q
        self.send(q)
        if self.finishing and tau >= self.T - 1e-9:                           # this tick sent the terminal sample (exactly b)
            self.done = True

    def send(self, q):
        ff = P.gravity_ff(q, 0.0)[0]
        cmd = {j: v + ff.get(j, 0.0) for j, v in q.items()}
        self.arm.sv.move(cmd)
        if self.trace is not None:
            self.trace.append(("tick", self.now(), dict(self.cmd), dict(self.cmd_v), dict(q), dict(cmd)))

    def finish(self):
        """To the last accepted target and to rest, from the commanded pose and speed, with at most a_stop deceleration;
        returns the time it takes (the caller runs the world that long)."""
        a, v = dict(self.cmd), dict(self.cmd_v)
        for T in np.arange(0.12, 0.6001, 0.02):
            peak = max(max(abs(6*(self.b[k] - a[k]) - 4*T*v[k]), abs(-6*(self.b[k] - a[k]) + 2*T*v[k]))/T**2 for k in self.AX)
            if peak <= self.a_stop:
                break
        self.T, self.a, self.v0, self.v1, self.tau, self.finishing = float(T), a, v, {k: 0.0 for k in self.AX}, 0.0, True
        self.done, self.t_finish, self.n_events = False, self.now(), len(self.events)
        self.events.append((self.now(), "finish", float(T), f"peak {peak:.0f}"))
        if self.trace is not None:
            self.trace.append(("finish", self.now(), dict(self.b), float(T), float(peak)))
        self._on()
        return float(T)

    def arrive(self, planned):
        """After finish(): run the world one bus tick at a time until the terminal sample has been sent, at most `planned` +
        `late` s. Waits at least `planned` + 0.02 s (as long as the old fixed wait, so an unhindered finish is unchanged).
        Fills `handoff` and returns whether it arrived."""
        w, t0 = self.arm.w, self.now()
        n_min, n_max = int(round(planned/0.02)) + 1, int(round((planned + self.late)/0.02))
        from arm_math import fk
        n, at_old = 0, None
        while n < n_min or (not self.done and n < n_max):
            w.run(0.02)
            n += 1
            if n == n_min:                                                     # where the old fixed wait handed over
                at_old = (self.done, float(math.dist([self.b[k] for k in "xyz"], [self.cmd[k] for k in "xyz"])),
                          float((self.b["turn"] - self.cmd["turn"] + 180) % 360 - 180))
        q = self.arm.angles()
        meas = dict(zip(("x", "y", "z"), fk(q[0], q[1], q[2], q[3])), turn=q[0] - q[4])
        ev = self.events[self.n_events:]
        err = lambda p: (float(math.dist([self.b[k] for k in "xyz"], [p[k] for k in "xyz"])),
                         float((self.b["turn"] - p["turn"] + 180) % 360 - 180))
        self.handoff = dict(t=self.now(), waited=self.now() - t0, planned=planned, arrived=self.done,
                            requested=dict(self.b), sent=dict(self.cmd), measured=meas,
                            sent_err=err(self.cmd), measured_err=err(meas),
                            slowed=sum(e[1] == "slowed" for e in ev), held=sum(e[1] == "held" for e in ev), at_old_wait=at_old,
                            slowed_total=sum(e[1] == "slowed" for e in self.events), held_total=sum(e[1] == "held" for e in self.events))
        if not self.done:
            self.events.append((self.now(), "short", 0.0, f"{self.handoff['sent_err'][0]:.1f} mm, {self.handoff['sent_err'][1]:.1f} deg left"))
        return self.done

    def stop(self):
        """No snap: the last sample sent stays the command; arm.goal becomes it (without the gravity help)."""
        if self.tick in self.arm.w.tickers:                                      # once: grab() calls stop() again at the
            self.arm.w.tickers.remove(self.tick)                                  # end, when arm.goal is the lifted grip
            if hasattr(self, "_steps_was"):
                self.arm.w.tick_steps = self._steps_was
            if self.q_last is not None:
                self.arm.goal = dict(self.q_last)


DESCENTS = {"orig": ("joint", False), "carry": ("joint", True), "tool": ("tool", True)}


def set_descent(name):
    """The learned grab's descent: "orig" = joint ramp as before 12-09, "carry" = joint ramp with first-step carry,
    "tool" = ToolStream. Class-wide (the stack demo makes its own Skill)."""
    Skill.stream_space, GoalStream.first_carries = DESCENTS[name]


class Skill:
    """Runs the policy on an Arm: look, decide, move a little, 8 times a second."""
    turn_cap = 0.25                                       # once turned to the block's outline: at most 0.25 x 8 = 2 degrees a step
    stream, recenter = True, True                         # goals ramped between decisions; slide to the outline's centre before closing
    stream_s = 0.12                                       # how long each ramp takes (one decision)
    stream_mode = "carry"                                 # GoalStream ramp: carry the speed between decisions (approach_compare.py)
    trace_steps = None                                    # set to a list: every decision's raw and accepted target (pickup_trace.py)
    trace_obs = None                                      # tests: a list, to log each decision's input and the truth (box_fit.py)
    first_look = True                                     # one picture before the first decision, as in training (without it the first
                                                          # decision was blind: 71 -> 16 stutter pickups on 121 stacks; REPORT, 12-09)
    stream_space = "tool"                                 # ToolStream: the ramp in tool-point coordinates; "joint" = GoalStream (set_descent("carry"/"orig"))
    box_filter = False                                    # Kalman filter on the camera box: no difference in the simulation, even with twice
                                                          # its jitter (2 px on a box of 100+); worth trying if the real detector jitters more

    def __init__(self, arm, net, log=None, lined=None):
        """lined: a policy trained to start already turned to the block (rl_gpu.py aligned=1). Without it, net finds the turn itself."""
        self.arm, self.net, self.log, self.lined = arm, net, log, lined
        if self.unaligned_policy:                                              # a different unaligned grab for a test (smooth fine-tunes)
            self.net = Net(self.unaligned_policy)
        if not self.use_lined:                                                 # every pickup by the unaligned grab (a test)
            self.lined = None

    def joints(self, tip, turn):
        arm = self.arm
        a = ik(*tip, 90)
        if a is None:
            return None
        roll = a[0] - turn
        if not in_limits(a) or abs(roll) > 95:
            return None
        return dict(yaw=a[0], shoulder=a[1], elbow=a[2], wrist_pitch=a[3], wrist_roll=roll, gripper=arm.goal["gripper"])

    unaligned_policy = None                               # tests: name of the policy that replaces the unaligned grab
    use_lined = True                                      # tests: False = never align first (every pickup searches)
    start_off = 0.0                                       # tests: deg; turn to the outline's turn +/- this first (a wrong first estimate),
                                                          # then search with the unaligned grab (sign alternates per pickup)
    keep_descent = True                                   # target unreachable: try 1/2, 1/4, 0 of the sideways step at the asked height
    KEEP_CLEAR = 6.0                                      # mm above the block's top: lower than that, only the old fallbacks (no new spot)
    second_look = True                                    # alignment failed: one more look from LOOK_FROM before the unaligned search
    LOOK_FROM = ((0, 12), (0, 20), (0, 6))               # (mm nearer the base, mm higher): the first reachable. Looks from nearer the
                                                          # base (-10..-20 mm) were tried: 7 of 46 found the outline, +1.5 s a stack

    def look_turn(self, b, cls, second=None):
        """One wrist picture: the block's turn and centre from its outline, or (None, None, why). Logged in self.align."""
        arm = self.arm
        looks, jpg = arm.wrist.look(1, image=True)
        bs = [k for k in looks[0] if k[5] == cls]
        t = ctr = None
        if bs:
            k = max(bs, key=lambda k: k[2]*k[3])                               # (each servo read takes bus time: read as before)
            t = arm.wrist.turn_of(jpg, k, (b["x"], b["y"], b["h"]), arm.wrist.pose(arm.angles()))
            if t is not None:
                ctr = arm.wrist.center_of(jpg, k, (b["x"], b["y"], b["h"]), t, arm.wrist.pose(arm.angles()))
        why = "no box" if not bs else (getattr(arm.wrist, "why", None) or "no outline") if t is None else "ok"
        self.align["tries"].append(dict(t=arm.w.t, why=why, turn=t, up=second, box=[float(v) for v in k[:4]] if bs else None))
        return t, ctr, why

    def where(self):
        q = self.arm.angles()
        from arm_math import fk
        x, y, z = fk(*q[:4])
        return np.array([x, y, z]), q[0] - q[4]

    def grab(self, b, cls):
        """b = the A010's rough block. Returns True if the gripper closed on something."""
        arm = self.arm
        r, a = math.hypot(b["x"], b["y"]), math.atan2(b["y"], b["x"])
        start = None
        for z in (Z_TOP - 1, 68, 64, 60, 56):
            for rr in (r, min(r, 156), min(r, 150), max(r, 112)):
                start = start or self.joints((rr*math.cos(a), rr*math.sin(a), z), math.degrees(a))
        if not start:
            raise Trouble("the skill cannot start there")
        arm.over(dict(start, gripper=25))
        net, cap, self.ctr = self.net, 1.0, None
        self.align = dict(tries=[], aligned=False)                             # what the alignment found (logged; pickup_trace.py)
        if self.start_off and not self.lined:                                  # a wrong first estimate: start off the block's turn
            self.align = dict(tries=[], aligned=False)
            t, ctr, why = self.look_turn(b, cls)
            tip0, turn0 = self.where()
            if t is not None:
                self._n_off = getattr(self, "_n_off", 0) + 1                   # +, -, + by pickup within a run (same for every policy)
                tt = t + 90*round((turn0 - t)/90) + self.start_off*(1 if self._n_off % 2 else -1)
                for x in (tt, tt - 90*np.sign(tt - turn0)):
                    p = self.joints(tip0, x)
                    if p:
                        arm.move_joints(p)
                        self.align["tries"][-1]["why"] = f"started {x - (t + 90*round((turn0 - t)/90)):+.0f} deg off"
                        break
        if self.lined:                                                         # one picture first: the outline gives the turn, so the
            t, ctr, why = self.look_turn(b, cls)                               # policy need not try one way, then the other, to find it
            tip0, turn0 = self.where()
            r0 = math.hypot(tip0[0], tip0[1])
            pulled = lambda dr, dz: (tip0[0]*(r0 + dr)/r0, tip0[1]*(r0 + dr)/r0, tip0[2] + dz)
            if t is None and self.second_look:                                 # a second look from a little higher or nearer the base (a
                for dr, dz in self.LOOK_FROM:                                  # wider or shifted view: the block cut off by the picture's
                    q2 = self.joints(pulled(dr, dz), turn0)                    # edge, or not seen); at full reach only nearer works
                    if q2:
                        arm.move_joints(q2)
                        t, ctr, why = self.look_turn(b, cls, second=(dr, dz))
                        break
            p = None
            if t is not None:
                self.ctr = ctr
                for dr in ((0.0, -8.0, -15.0) if self.second_look else (0.0,)):   # aligned where it started, else a little nearer
                    for tt in sorted((t + 90*n for n in range(-2, 3)), key=lambda x: abs(x - turn0))[:2]:   # the same block turned
                        p = self.joints(pulled(dr, 0.0) if dr else tip0, tt)   # the nearest way, else the next nearest
                        if p:
                            break
                    if p:
                        break
                why = ("ok" if tt == t + 90*round((turn0 - t)/90) else "ok, next turn") + (f", {dr:+.0f} mm" if dr else "") if p else "unreachable"
                self.align["tries"][-1]["why"] = why
            if p:
                arm.move_joints(p)
                net, cap = self.lined, self.turn_cap
                self.align["aligned"] = True
            elif len(self.align["tries"]) > 1:                                 # back where the unaligned policy starts
                arm.move_joints(start)
        box, seen, age, last, frames = np.array([CX, CY, CX, CY]), 0.0, 0.0, np.zeros(ACT), None
        guess = np.array([[b["x"], b["y"]]])
        kf = BoxFilter() if self.box_filter else None
        if self.first_look:                                                    # training starts with a box from a picture already taken;
            looks, _ = arm.wrist.look(1)                                       # without this the first decision is made blind
            bs = [k for k in looks[0] if k[5] == cls]
            if bs:
                k = max(bs, key=lambda k: k[2]*k[3])
                box, seen = np.array([k[0] - k[2]/2, k[1] - k[3]/2, k[0] + k[2]/2, k[1] + k[3]/2], float), 1.0
                if kf:
                    box = kf.update(box)
        goal_tip, goal_turn = self.where()
        if self.stream and self.stream_space == "tool":
            gs = ToolStream(self, self.stream_s)
            gs.start(arm.goal)
        else:
            gs = GoalStream(arm, self.stream_s, self.stream_mode) if self.stream else None
            if gs:                                                             # it starts from the goal the arm already has
                ff = P.gravity_ff(arm.goal, 0.0)[0]
                gs.start({j: v + ff.get(j, 0.0) for j, v in arm.goal.items()})
        self.stream_obj = gs
        try:
            return self._steps(b, cls, net, cap, box, seen, age, last, frames, guess, goal_tip, goal_turn, kf, gs)
        finally:
            if gs:
                gs.stop()

    def _steps(self, b, cls, net, cap, box, seen, age, last, frames, guess, goal_tip, goal_turn, kf, gs):
        arm = self.arm
        for n in range(STEPS):
            looks, _ = arm.wrist.look(1)                                       # 0.12 s passes here while the arm keeps moving
            bs = [k for k in looks[0] if k[5] == cls]
            tip, turn = self.where()
            o = observe(box[None], np.array([seen]), np.array([age]), guess, tip[None], np.array([turn]), np.array([b["h"]]),
                        np.array([math.degrees(math.atan2(tip[1], tip[0])) - turn]), last[None])[0]
            frames = np.repeat(o[None], STACK, 0) if frames is None else np.concatenate([frames[1:], o[None]])
            act = np.clip(net(frames.ravel()), -1, 1)
            act[3] = np.clip(act[3], -cap, cap)                                # already turned right: only small corrections
            if Skill.trace_obs is not None:                                    # tests: what it saw against the truth (box_fit.py)
                w = arm.w
                tcp = w.d.site_xpos[w.m.site("tcp").id]*1000
                tb = min(w.truth(), key=lambda k: math.hypot(k["x"] - tcp[0], k["y"] - tcp[1]) + (0 if k["color"] == b.get("color") else 1e3))
                Skill.trace_obs.append(dict(t=w.t, n=n, o=[float(v) for v in o], box=[float(v) for v in box], seen=seen,
                                            raw=[[float(v) for v in k[:4]] for k in bs], tip=[float(v) for v in tip], turn=float(turn),
                                            tcp=[float(v) for v in tcp], q=[float(v) for v in arm.angles()],
                                            block=dict(x=tb["x"], y=tb["y"], z=tb["z"], yaw=tb["yaw"], **{k: tb[k] for k in tb if k in ("size", "w", "h", "color")}),
                                            act=[float(v) for v in act]))
            if bs:                                                           # this picture is used at the next decision, as in training
                k = max(bs, key=lambda k: k[2]*k[3])
                box, seen, age = np.array([k[0] - k[2]/2, k[1] - k[3]/2, k[0] + k[2]/2, k[1] + k[3]/2], float), 1.0, 0.0
                if kf:
                    box = kf.update(box)
            else:
                seen, age = 0.0, age + 1
                if kf:
                    kf.predict()
            if self.log:
                self.log(f"{n:2}  tip ({tip[0]:6.1f}, {tip[1]:6.1f}, {tip[2]:5.1f}) turn {turn:6.1f}  sees {'yes' if seen else 'no '}  acts {np.round(act, 2)}")
            if act[4] > 0 and tip[2] < Z_GRIP + 5:
                if isinstance(gs, ToolStream):                                 # finish at the accepted pose, then let the hand arrive
                    arrived = gs.arrive(gs.finish())
                    gs.stop()
                    if not arrived:                                            # stopped short: do not close there
                        h = gs.handoff
                        if self.log:
                            self.log(f"stopped short of the close pose: {h['sent_err'][0]:.1f} mm, {h['sent_err'][1]:.1f} deg left "
                                     f"after {h['waited']:.2f} s ({h['slowed']} slowed, {h['held']} held ticks)")
                        return False
                    self.settle()
                elif gs:
                    gs.stop()
                    if gs.mode == "carry":                                     # its hand is still arriving at the last goal
                        self.settle()
                self.slide_to(self.ctr if self.recenter else None)
                return self.close(b)
            c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
            new = np.array([goal_tip[0] + c*act[0]*STEP_XY - s*act[1]*STEP_XY, goal_tip[1] + s*act[0]*STEP_XY + c*act[1]*STEP_XY,
                            np.clip(goal_tip[2] + act[2]*STEP_Z, 17.0, Z_TOP)])
            new[:2] = tip[:2] + np.clip(new[:2] - tip[:2], -14, 14)            # never ask for a spot far from where it is
            t2 = goal_turn + act[3]*STEP_TURN
            tries = [(0, new, t2)]
            if self.keep_descent and new[2] < goal_tip[2] - 0.2 and new[2] >= b["h"] + self.KEEP_CLEAR:
                for i_k, k in ((4, 0.5), (5, 0.25), (6, 0.0)):                # unreachable: a smaller sideways step that still goes
                    tries.append((i_k, (goal_tip[0] + k*(new[0] - goal_tip[0]), goal_tip[1] + k*(new[1] - goal_tip[1]), new[2]), t2))
            tries += [(1, (*new[:2], goal_tip[2]), t2), (2, goal_tip, t2), (3, goal_tip, goal_turn)]   # down, before stopping it
            for i_fb, tip2, tu in tries:
                p = self.joints(tip2, tu)
                if p:
                    if self.trace_steps is not None:
                        self.trace_steps.append((arm.w.t, [float(v) for v in new], float(t2), i_fb, [float(v) for v in tip2], float(tu),
                                                 [float(v) for v in tip], float(turn), [float(v) for v in act]))
                    goal_tip, goal_turn, last = np.array(tip2, float), tu, act.copy()
                    ff = P.gravity_ff(p, 0.0)[0]
                    cmd = {j: v + ff.get(j, 0.0) for j, v in p.items()}
                    if isinstance(gs, ToolStream):
                        gs.set_tool(tip2, tu)
                    else:
                        gs.set(cmd) if gs else arm.sv.move(cmd)
                    arm.goal = p
                    break
            else:
                if self.trace_steps is not None:                               # nothing reachable: the goal stays
                    self.trace_steps.append((arm.w.t, [float(v) for v in new], float(t2), -1, [float(v) for v in goal_tip], float(goal_turn),
                                             [float(v) for v in tip], float(turn), [float(v) for v in act]))
        raise Trouble("the skill ran out of time")

    def settle(self, limit=0.3):
        """Wait (at most `limit` s) until no joint turns more than 0.1 deg in 20 ms (5 deg/s): the hand has reached the last
        goal, so the slide measures from where it will close. Servo readings only."""
        arm, prev = self.arm, self.arm.angles()
        for _ in range(int(round(limit/0.02))):
            arm.w.run(0.02)
            q = arm.angles()
            if max(abs(a - b) for a, b in zip(q[:5], prev[:5])) < 0.1:
                break
            prev = q

    LOWEST = Z_GRIP - 0.5                                 # closing lower than this swings the fingertips within 2 mm of the table

    def slide_to(self, ctr):
        """Just before closing: move along the pads (the jaws centre the block across them themselves) so the block sits in the
        middle of the pads, and no lower than LOWEST. The policy centres the camera's box, and low down the fingers hide part
        of the block, so it ends about 3.5 mm short; the outline seen from the start pose (ctr, or None) says where the centre
        really is. With ramped goals the hand trails them and the policy sometimes closes a little low: lift it back."""
        tip, turn = self.where()
        c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
        along = c*(ctr["x"] - tip[0]) + s*(ctr["y"] - tip[1]) if ctr else 0.0
        along = along if 1.0 < abs(along) < 10.0 else 0.0
        z = max(tip[2] + (1.5 if along else 0.0), self.LOWEST)            # (sliding: 1.5 mm up, so it never drags a finger lower)
        if along or z > tip[2] + 0.3:
            p = self.joints((tip[0] + c*along, tip[1] + s*along, z), turn)
            if p:
                self.arm.move_joints(dict(p, gripper=self.arm.goal["gripper"]))

    def close(self, b):
        arm = self.arm
        arm.w.run(0.15)
        arm.jaw(6.0, 0.6)
        arm.w.run(0.2)
        if not arm.holding():
            return False
        arm.ease_grip()
        w = gap(arm.sv.read_joints()["gripper"])
        arm.payload = (w/10)**2*(b["h"]/10)*1.24/1000
        tip, turn = self.where()
        up = self.joints((tip[0], tip[1], 60), turn) or self.joints((tip[0], tip[1], 50), turn)
        if up:
            arm.move_joints(dict(up, gripper=arm.goal["gripper"]))
        return arm.holding()


def near_block(rng):
    r, a = rng.uniform(110, 150), math.radians(rng.uniform(-70, 70))     # v4 reach
    return dict(x=r*math.cos(a), y=r*math.sin(a), yaw=float(rng.uniform(-45, 45)), w=float(rng.uniform(22, 33)), h=float(rng.uniform(23, 37)), color=str(rng.choice(CLASSES)))


def trial(a):
    name, seed, level = a[:3]
    try:
        rng = np.random.default_rng(seed + 30000)
        b = near_block(rng)
        w = make([b], seed, level, bool(rng.integers(2)))
        arm = Arm(w, lambda s: None)
        arm.start()
        arm.learn_table()
        bring(w)
        seen, _ = arm.find()
        if not seen:
            return dict(seed=seed, good=False, why="the A010 did not see it", low=99, t=0)
        if "blind" in a:
            arm.wrist.cam.ser.port.detect = lambda rgb: []
        t0 = w.t
        if name == "scripted":
            arm.pick(arm.closer_look(seen[0], CLASSES.index(b["color"])))
            ok = arm.holding()
        else:
            ok = Skill(arm, Net(name), next((k for k in a[3:] if callable(k)), None)).grab(seen[0], CLASSES.index(b["color"]))
        z = w.truth()[0]["z"] - b["h"]/2
        return dict(seed=seed, good=bool(ok and z > 10), why=f"says {ok}, lifted {z:.0f} mm", low=w.lowest_pad_mm, t=w.t - t0)
    except (Trouble, CameraDead, P.ServoError) as e:
        return dict(seed=seed, good=False, why=str(e), low=w.lowest_pad_mm, t=w.t)


def many(name, n, level=1.0, pool=None, extra=()):
    rs = pool.map(trial, [(name, s, level, *extra) for s in range(n)], 1)
    g = [r for r in rs if r["good"]]
    print(f"{name}{' BLIND' if extra else ''}, hidden errors x{level:g}: {len(g)} of {n} picked up; {np.mean([r['t'] for r in g]) if g else 0:.0f} s each; lowest pads {min(r['low'] for r in rs):.1f} mm", flush=True)
    for r in rs:
        if not r["good"]:
            print(f"     seed {r['seed']}: {r['why']}", flush=True)


if __name__ == "__main__":
    name = sys.argv[1] if len(sys.argv) > 1 else sys.exit(__doc__)
    nums = [int(a) for a in sys.argv[2:] if a.isdigit()]
    if "one" in sys.argv:
        print(trial((name, nums[0] if nums else 7, 1.0, print)))
    elif "film" in sys.argv:
        import drive
        v = cv2.VideoWriter(os.path.join(HERE, "policy.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 25, (640, 480))
        old = make

        def make(*a, **k):
            w = old(*a, **k)
            w.on_step = lambda world: v.write(drive.overview(world)) if world.n % 80 == 0 else None
            return w
        print(trial((name, nums[0] if nums else 7, 1.0)))
        v.release()
        print("saved policy.mp4")
    else:
        with mp.Pool(4) as pool:
            many(name, nums[0] if nums else 50, 2.0 if "double" in sys.argv else 1.0, pool, ("blind",) if "blind" in sys.argv else ())
