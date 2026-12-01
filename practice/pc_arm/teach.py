"""Show the arm up to 50 positions with the space bar, then let it play them back.

    python teach.py                          practice on the pretend arm (opens its window by itself)
    python teach.py COM5                     the real arm (read FIRST_POWER_UP.md first)
    add: --file dance.json                   another file to keep the positions in (normal: moves.json)

    SPACE       record this position           ENTER       play them all
    BACKSPACE   forget the last one            ESC         stop (it holds still)
    arrows, Page Up, Page Down   move the tip  Q E tilt, A D roll, Z X close and open the gripper
    H           hand mode: push the arm, it follows, and stays where you let go
"""
import argparse
import json
import os
import queue
import subprocess
import sys
import threading

from link import *
from guard import Guard as PathGuard

FOLDER = os.path.dirname(os.path.abspath(__file__))
MOST = 50
HZ = 25
DEAD = dict(yaw=1.2, shoulder=0.75, elbow=0.75, wrist_pitch=0.9, wrist_roll=2.0, gripper=99.0)      # degrees. (The gears stick: a push moves a joint less than the push asks for)


class Teacher:
    """Everything except the window, so that it can be tested."""
    def __init__(self, arm, file=None, say=print):
        self.arm, self.guard, self.file, self.say = arm, PathGuard(), file, say
        self.points, self.hand = [], False
        self.target = None                                # where the sliders or keys want it
        self.bias = self.rest = None
        if file and os.path.exists(file):
            try:
                self.load(file)
            except (ValueError, KeyError, TypeError) as e:
                self.say(f"{os.path.basename(file)} could not be read ({e}); starting empty")

    # ------------------------------------------------ the list
    def record(self):
        if len(self.points) >= MOST:
            self.say(f"that is all {MOST}: forget one first")
            return False
        q = dict(self.arm.goal)
        bad = self.guard.problem(q)
        if bad:
            self.say(f"not recorded: {bad} would touch")
            return False
        bad = self.arm.too_far(q)
        if bad:
            self.say(f"not recorded: {bad}")
            return False
        self.points.append({j: round(float(q[j]), 2) for j in P.JOINT_ORDER})
        self.save()
        self.say(f"{len(self.points)}")
        return True

    def undo(self):
        if self.points:
            self.points.pop()
            self.save()
        self.say(f"{len(self.points)} left")

    def clear(self):
        self.points = []
        self.save()
        self.say("empty")

    def save(self):
        if self.file:
            tmp = self.file + ".tmp"
            json.dump(self.points, open(tmp, "w"), indent=0)
            os.replace(tmp, self.file)

    def load(self, file):
        pts = json.load(open(file))
        if not isinstance(pts, list) or len(pts) > MOST:
            raise ValueError("not a list of positions")
        self.points = [{j: float(p[j]) for j in P.JOINT_ORDER} for p in pts]

    # ------------------------------------------------ moving it
    def send(self, goal):
        g = dict(goal)
        for j, v in P.gravity_ff(goal, self.arm.payload)[0].items():
            g[j] += v
        self.arm.sv.move(g)
        self.arm.goal = dict(goal)

    def aim(self, q):
        """Set where it should go (sliders). It walks there at a limited speed and stops before it would touch something."""
        self.target = {j: float(np.clip(q.get(j, self.arm.goal[j]), *P.DEFAULT[j]["limits_deg"])) for j in P.JOINT_ORDER}

    def nudge(self, dx=0.0, dy=0.0, dz=0.0, tilt=0.0, roll=0.0, jaw=0.0):
        """Move the tip a little (mm), keeping the hand's tilt; or tilt, roll or open the hand (degrees)."""
        q = dict(self.target or self.arm.goal)
        pitch = -(q["shoulder"] + q["elbow"] + q["wrist_pitch"])
        x, y, z = fk_tip(q)
        a = ik(x + dx, y + dy, z + dz, pitch + tilt) if dx or dy or dz or tilt else [q["yaw"], q["shoulder"], q["elbow"], q["wrist_pitch"]]
        if a is None or not in_limits(a):
            self.say("out of reach")
            return
        q.update(yaw=a[0], shoulder=a[1], elbow=a[2], wrist_pitch=a[3], wrist_roll=q["wrist_roll"] + roll, gripper=q["gripper"] + jaw)
        self.aim(q)

    def tick(self):
        """Called 25 times a second when nothing is playing."""
        if self.hand:
            self.follow()
        elif self.target:
            speed = dict.fromkeys(P.JOINT_ORDER, 45.0/HZ)
            g = self.arm.goal
            big = max(abs(self.target[j] - g[j]) for j in g)
            if big < 1e-6:
                self.target = None
                return
            part = min(1.0, speed["yaw"]/big)
            new = {j: g[j] + (self.target[j] - g[j])*part for j in g}
            bad = self.guard.problem(new)
            if bad and not self.guard.problem(g):
                self.say(f"stopped: {bad} would touch")
                self.target = None
                return
            self.send(new)
            self.check()

    _n = 0
    _lost = 0

    def check(self):
        """One servo per tick is asked whether it is well: a fault or silence stops everything."""
        ids = [m[0] for j in P.JOINT_ORDER for m in self.arm.sv.cfg[j]["motors"]]
        Teacher._n += 1
        ok = self.arm.sv.check_one(ids[Teacher._n % len(ids)])
        self._lost = 0 if ok else self._lost + 1
        if self._lost >= 12:
            raise P.ServoError("a servo has stopped answering; holding position")

    # ------------------------------------------------ hand mode
    def set_hand(self, on):
        self.hand, self.target = on, None
        self.bias, self.rest = None, 0
        self.say("hand mode: push it gently, it stays where you let go" if on else "hand mode off")

    def follow(self):
        arm = self.arm
        q = arm.sv.read_joints()
        err = {j: q[j] - arm.goal[j] for j in q}
        if self.bias is None:
            self.bias = err
        moved, new = False, dict(arm.goal)
        for j in q:
            e = err[j] - self.bias[j]
            if abs(e) > DEAD[j]:
                new[j] += float(np.clip(math.copysign(abs(e) - DEAD[j], e), -60/HZ, 60/HZ))
                moved = True
        self.check()
        if not moved:
            self.rest += 1
            if self.rest > 0.5*HZ:                        # at rest: what is left over is sag, not your hand (but a steady push is not sag)
                self.bias = {j: self.bias[j] + (0.15 if abs(err[j] - self.bias[j]) < 0.5 else 0.01)*(err[j] - self.bias[j]) for j in q}
            return
        self.rest = 0
        for j in q:
            lo, hi = P.DEFAULT[j]["limits_deg"]
            new[j] = min(max(new[j], lo), hi)
        if self.guard.problem(new) and not self.guard.problem(arm.goal):
            return                                        # it pushes back instead of going into something
        self.send(new)

    # ------------------------------------------------ playing
    def plan(self):
        """Every move, checked before anything moves: [(which position, [poses to go through])]."""
        here, out = dict(self.arm.goal), []
        for n, p in enumerate(self.points, 1):
            bad = self.guard.problem(p)
            if bad:
                raise Trouble(f"position {n} is not safe: {bad} would touch. Nothing was moved.")
            legs = self.guard.route(here, p)
            if self.arm.too_far(p):
                raise Trouble(f"position {n} is {self.arm.too_far(p)}. Nothing was moved.")
            if legs and any(self.heavy(x, y) for x, y in zip([here] + legs, legs)):      # on the way it would be stretched too far: fold up first
                home = dict(P.HOME, yaw=here["yaw"]), dict(P.HOME, yaw=p["yaw"])
                legs = [*home, p]
                if any(self.guard.path(x, y) or self.heavy(x, y) for x, y in zip([here] + legs, legs)):
                    raise Trouble(f"on the way to position {n} the arm would be stretched too far for its current limits. Nothing was moved.")
            if legs is None:
                raise Trouble(f"there is no safe way to position {n}: {self.guard.path(here, p)} would touch. Nothing was moved.")
            out.append((n, legs))
            here = p
        return out

    def heavy(self, a, b):
        return any(self.arm.too_far({j: a[j] + (b[j] - a[j])*k/4 for j in b}) for k in range(1, 5))

    def play(self, times=1, speed=45.0, pause=0.3, on_point=None):
        if not self.points:
            self.say("nothing recorded yet")
            return False
        self.hand, self.target = False, None
        self.plan()
        for lap in range(times):
            for n, legs in self.plan():                   # planned again every lap: it starts from another place
                for k, leg in enumerate(legs):
                    big = max(abs(leg[j] - self.arm.goal[j]) for j in leg)
                    self.arm.go(dict(leg), max(0.35, 1.9*big/speed))
                    if len(legs) > 1 and k < len(legs) - 1:
                        self.say(f"   {n}: going around by way of the folded-up pose")
                if on_point:
                    on_point(n)
                self.say(f"at {n} of {len(self.points)}")
                self.arm.w.run(pause)
        return True


def fk_tip(q):
    from arm_math import fk
    return fk(q["yaw"], q["shoulder"], q["elbow"], q["wrist_pitch"])


# ==================================================================== the window
class Window:
    def __init__(self, teacher):
        import tkinter as tk
        self.t, self.jobs, self.text = teacher, queue.Queue(), queue.Queue()
        teacher.say = self.text.put
        teacher.arm.log = self.text.put
        self.busy, self.gone, self.error = False, False, None
        r = self.r = tk.Tk()
        r.title("Teach the arm")
        self.big = tk.Label(r, text=str(len(teacher.points)), font=("Segoe UI", 64, "bold"))
        self.big.pack()
        self.line = tk.Label(r, text=f"positions recorded (up to {MOST})", font=("Segoe UI", 12), width=58, wraplength=700)
        self.line.pack()
        row = tk.Frame(r)
        row.pack(pady=8)
        for text, f in (("Record (Space)", self.record), ("Play (Enter)", lambda: self.play(1)), ("Loop", lambda: self.play(1000)),
                        ("STOP (Esc)", self.stop), ("Undo", self.undo), ("Clear", self.clear)):
            tk.Button(row, text=text, command=f, takefocus=0, height=2).pack(side="left", padx=3)
        self.hand = tk.Button(r, text="Hand mode is off (H)", command=self.hand_mode, takefocus=0)
        self.hand.pack(pady=4)
        self.speed = tk.Scale(r, from_=10, to=70, orient="horizontal", label="playing speed (degrees per second)", length=420, takefocus=0)
        self.speed.set(40)
        self.speed.pack()
        self.sliders, self.shown = {}, {}
        grid = tk.Frame(r)
        grid.pack(padx=12, pady=8)
        for k, j in enumerate(P.JOINT_ORDER):
            lo, hi = P.DEFAULT[j]["limits_deg"]
            s = tk.Scale(grid, from_=lo, to=hi, resolution=0.5, orient="horizontal", label=f"{j} (degrees)", length=300, takefocus=0,
                         command=lambda v, j=j: self.slid(j, float(v)))
            s.grid(row=k % 3, column=k//3, padx=8)
            self.sliders[j] = s
        keys = {"<space>": self.record, "<Return>": lambda: self.play(1), "<Escape>": self.stop, "<BackSpace>": self.undo, "h": self.hand_mode,
                "<Up>": lambda: self.nudge(dx=4), "<Down>": lambda: self.nudge(dx=-4), "<Left>": lambda: self.nudge(dy=4), "<Right>": lambda: self.nudge(dy=-4),
                "<Prior>": lambda: self.nudge(dz=4), "<Next>": lambda: self.nudge(dz=-4), "q": lambda: self.nudge(tilt=-3), "e": lambda: self.nudge(tilt=3),
                "a": lambda: self.nudge(roll=-4), "d": lambda: self.nudge(roll=4), "z": lambda: self.nudge(jaw=-2), "x": lambda: self.nudge(jaw=2)}
        for k, f in keys.items():
            r.bind_all(k, lambda _, f=f: f())
        self.last_space = 0.0
        r.protocol("WM_DELETE_WINDOW", self.close)
        self.worker = threading.Thread(target=self.work, daemon=True)
        self.worker.start()
        r.after(50, self.refresh)

    # the worker is the only one that talks to the arm
    def work(self):
        arm = self.t.arm
        try:
            arm.start()
            self.text.put(f"ready. {len(self.t.points)} positions are stored" if self.t.points else "ready. Move it, then press SPACE")
        except Exception as e:
            self.error = str(e)
        while not self.gone:
            begin = clock.monotonic()
            try:
                if self.error:
                    clock.sleep(0.1)
                    continue
                try:
                    f = self.jobs.get_nowait()
                except queue.Empty:
                    f = None
                if f:
                    self.busy = True
                    f()
                else:
                    self.t.tick()
            except Stopped:
                self.text.put("stopped, holding still")
                arm.w.stop.clear()
                while not self.jobs.empty():
                    self.jobs.get_nowait()
                self.after_stop()
            except (Trouble, CameraDead) as e:
                self.text.put(str(e))
            except P.ServoError as e:
                self.error = f"{e}. Close this window; the arm is still holding."
            except Exception as e:
                self.error = f"{type(e).__name__}: {e}. Close this window; the arm is still holding."
            self.busy = False
            clock.sleep(max(0.002, 1/HZ - (clock.monotonic() - begin)))

    def after_stop(self):
        """A move was cut short: the goal in the servos is somewhere along the way. Take it from there."""
        q = self.t.arm.sv.read_joints()
        self.t.target = None
        self.t.arm.goal = {j: float(np.clip(q[j], *P.DEFAULT[j]["limits_deg"])) if j != "gripper" else self.t.arm.goal["gripper"] for j in q}

    def record(self):
        now = clock.monotonic()
        held, self.last_space = now - self.last_space < 0.12, now     # a held-down key repeats: count it once
        if not held and not self.busy:
            self.jobs.put(self.t.record)

    def play(self, times):
        if not self.busy:
            self.hand.config(text="Hand mode is off (H)")
            v = float(self.speed.get())
            self.jobs.put(lambda: self.t.play(times, v))

    def stop(self):
        if self.busy:
            self.t.arm.w.stop.set()
        else:
            self.jobs.put(lambda: (setattr(self.t, "target", None), self.t.set_hand(False)))

    def undo(self):
        self.jobs.put(self.t.undo)

    def clear(self):
        from tkinter import messagebox
        if self.t.points and messagebox.askyesno("Clear", f"Forget all {len(self.t.points)} positions?"):
            self.jobs.put(self.t.clear)

    def hand_mode(self):
        if not self.busy:
            self.jobs.put(lambda: self.t.set_hand(not self.t.hand))

    def nudge(self, **k):
        if not self.busy and not self.t.hand and self.jobs.qsize() < 3:
            self.jobs.put(lambda: self.t.nudge(**k))

    def slid(self, j, v):
        if abs(v - self.shown.get(j, v + 1)) < 0.3:      # this is us showing where the arm is, not you dragging
            return
        if not self.busy and not self.t.hand and not self.error and self.t.arm.goal:
            q = dict(self.t.target or self.t.arm.goal)
            q[j] = v
            self.shown[j] = v
            self.t.aim(q)

    def refresh(self):
        while not self.text.empty():
            self.line.config(text=self.text.get())
        if self.error:
            self.line.config(text=self.error, fg="red")
        self.big.config(text=str(len(self.t.points)))
        self.hand.config(text="Hand mode is ON (H)" if self.t.hand else "Hand mode is off (H)", relief="sunken" if self.t.hand else "raised")
        if self.t.arm.goal and (self.busy or self.t.hand or not self.t.target):
            for j, s in self.sliders.items():
                if abs(s.get() - self.t.arm.goal[j]) > 0.3 and (self.busy or self.t.hand or abs(s.get() - self.shown.get(j, 1e9)) < 0.3 or j not in self.shown):
                    self.shown[j] = self.t.arm.goal[j]
                    s.set(self.t.arm.goal[j])
        self.r.after(60, self.refresh)

    def close(self):
        self.gone = True
        self.t.arm.w.stop.set()
        self.worker.join(3)
        self.t.arm.w.close()
        self.r.destroy()
        print("The window is closed. The arm is still HOLDING. Park it before you switch off the power.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="fake")
    ap.add_argument("--stiffness", type=float)
    ap.add_argument("--file", default="moves.json")
    a = ap.parse_args()
    fake = None
    file = os.path.join(FOLDER, a.file)
    if a.port == "fake":
        fake = subprocess.Popen([sys.executable, "-B", os.path.join(FOLDER, "fake_usb.py"), "watch"], stdout=subprocess.PIPE, text=True)
        if "is on" not in fake.stdout.readline():
            sys.exit("The pretend arm did not start. Is another one still open?")
    else:
        if input("Foam under the arm, hands and face out of its reach, everyone warned? Type yes: ").strip().lower() != "yes":
            sys.exit("Stopped. Nothing was sent.")
    try:
        arm = connect(a.port, stiffness=a.stiffness, cameras=False)
        Window(Teacher(arm, file)).r.mainloop()
    except (P.ServoError, Trouble) as e:
        print(f"STOPPED: {e}")
    finally:
        if fake:
            fake.terminate()


if __name__ == "__main__":
    main()
