"""Pretend hardware: the arm, the A010 and the Vision AI, running in real time in their own program.

    python fake_usb.py                        two blocks on the table
    python fake_usb.py podium award 5         the podium table
    add: watch (a window), slow (a USB adapter with 16 ms delay), echo (an adapter that repeats what it is sent)
    python fake_usb.py bench                  ONE servo on the test stand (cad/test_stand.py): lever, weight, scale, hand. Used by bench.py and test_bench.py.
                                              options: id=11 seed=3 volts=6.0. Port 7001 is the servo, 7000 is for tests, 7004 is the pretend person (bench.py asks it what the scale reads)

Your PC programs talk to it through 127.0.0.1 exactly as they would through COM ports: real bytes, real delays, real time.
Nothing outside this PC can reach it. Ports: 7001 servos, 7002 A010, 7003 Vision AI, 7000 for tests (unplug, freeze, truth).
"""
import json
import os
import select
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "vision_sim"))
BASE_PORT = 7000


class Frozen:
    """The world, but taking a picture takes no time: the server's own clock runs the physics."""
    def __init__(self, w):
        self.__dict__["w"] = w

    def run(self, s):
        pass

    def __getattr__(self, k):
        return getattr(self.w, k)


class Line:
    """One pretend USB cable: one program at a time may have it open, like a COM port."""
    def __init__(self, port):
        self.s = socket.socket()
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.s.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        else:
            self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)       # Linux and macOS: the next test may start while the last port is still in TIME_WAIT
        self.s.bind(("127.0.0.1", port))
        self.s.listen(4)
        self.s.setblocking(False)
        self.c, self.plugged, self.inbox, self.later = None, True, bytearray(), []

    def drop(self):
        if self.c:
            self.c.close()
        self.c, self.inbox, self.later = None, bytearray(), []

    def poll(self):
        if self.c and getattr(self, "eof", False):
            self.eof_polls = getattr(self, "eof_polls", 0) + 1
            if not self.inbox or self.eof_polls > 20:
                self.eof, self.eof_polls = False, 0
                self.drop()                                   # the program has closed the port, and everything it sent before has been handled
        if self.c and not getattr(self, "eof", False):
            try:
                while True:
                    b = self.c.recv(65536)
                    if not b:
                        self.eof = True                   # (do not throw away the last packet: a program that sends "torque off" and closes at once)
                        break
                    self.inbox += b
            except BlockingIOError:
                pass
            except OSError:
                self.drop()
        if select.select([self.s], [], [], 0)[0]:
            c, _ = self.s.accept()
            if not self.plugged:
                c.close()
            elif self.c:
                c.sendall(b"BUSY")                        # somebody else has this port open
                self.refused = c
            else:
                c.setblocking(False)
                c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.c = c

    def send(self, data, at=0.0):
        self.later.append((at, data))

    def flush(self, now):
        while self.c and self.later and self.later[0][0] <= now:
            _, data = self.later[0]
            try:
                n = self.c.send(data)
            except BlockingIOError:
                return                                    # the PC is not reading fast enough
            except OSError:
                self.drop()
                return
            if n < len(data):
                self.later[0] = (0.0, data[n:])
                return
            self.later.pop(0)
        if len(self.later) > 400:
            del self.later[1:-200]


def main_bench(argv):
    """The test stand: one servo, run in real time. Nothing else is simulated."""
    import bench_world
    opt = {a.split("=")[0]: a.split("=")[1] for a in argv if "=" in a}
    w = bench_world.BenchWorld(sid=int(opt.get("id", 11)), seed=int(opt.get("seed", 3)), V=float(opt.get("volts", 6.0)))
    sv, ctl, usr = Line(BASE_PORT + 1), Line(BASE_PORT), Line(BASE_PORT + 4)
    delay, state = (0.016 if "slow" in argv else 0.0015), dict(quit=False)
    print("pretend hardware is on (test stand, one servo): 7001 servo, 7004 pretend person. Ctrl+C to switch off.", flush=True)
    t0, sim = time.perf_counter(), 0.0

    def servo_bytes(now):
        while True:
            k = sv.inbox.find(b"\xff\xff")
            if k < 0 or len(sv.inbox) < k + 4:
                return
            j = k
            while j + 2 < len(sv.inbox) and sv.inbox[j + 2] == 0xFF:
                j += 1
            if len(sv.inbox) < j + 4 or len(sv.inbox) < j + 4 + sv.inbox[j + 3]:
                return
            end = j + 4 + sv.inbox[j + 3]
            pkt = bytes(sv.inbox[j:end])
            del sv.inbox[:end]
            w.write(pkt)
            out, w.out = w.out, b""
            if out:
                sv.send(out, now + delay)

    def commands(line):
        while b"\n" in line.inbox:
            k = line.inbox.index(b"\n")
            msg = json.loads(bytes(line.inbox[:k]))
            del line.inbox[:k + 1]
            what = msg.get("do")
            if what == "hang":
                w.hang(msg["g"], msg["hole"])
            elif what == "scale":
                w.scale(msg.get("h"))
            elif what == "hand":
                w.hand(msg["tau"])
            elif what == "dims":
                w.set_dims(**msg["d"])
            elif what == "fault":
                w.servos[w.sid]["err"] = msg["err"]
            elif what in ("unplug", "plug"):
                sv.plugged = what == "plug"
                if not sv.plugged:
                    sv.drop()
            elif what == "quit" and line is ctl:
                state["quit"] = True
            line.send(json.dumps(w.truth()).encode() + b"\n")

    try:
        while not state["quit"]:
            now = time.perf_counter() - t0
            if now - sim > 0.25:
                sim = now - 0.02
            step = min(now - sim, 0.02)
            if step >= 0.001:
                w.run(step)
                sim += step
            else:
                time.sleep(0.0005)
            for line in (sv, ctl, usr):
                line.poll()
            servo_bytes(now)
            commands(ctl)
            commands(usr)
            for line in (sv, ctl, usr):
                line.flush(time.perf_counter() - t0)
    except KeyboardInterrupt:
        pass


def main(argv):
    if "bench" in argv:
        return main_bench(argv)
    jobs = ("award", "fix", "heights", "crowded")
    job = next((a for a in argv if a in jobs), None)
    seed = next((int(a) for a in argv if a.isdigit()), 5)
    if "calib" in argv:                                   # a bare table with one trophy on it
        import podium
        from podium import World, W, math, mujoco, np, P
        import calib
        x, y = calib.SPOTS[0]
        blocks, want, STEP_MM = [dict(x=x + 3, y=y - 4, yaw=20.0, w=24.0, h=30.0, color="gold", kind="trophy")], {}, {}
    elif job:
        from podium import STEP_MM, World, W, judge_podium, math, mujoco, np, set_up, P
        blocks, want = set_up(job, seed)
    else:
        import world as W
        from run_one import World, math, mujoco, np, P
        blocks = [dict(x=130.0, y=60.0, yaw=20.0, w=26.0, h=30.0, color="red"), dict(x=70.0, y=-145.0, yaw=-10.0, w=24.0, h=26.0, color="blue")]
        blocks, want, STEP_MM = ([] if "empty" in argv else blocks), {}, {}
    level = 0.0 if "perfect" in argv else 1.0
    start = dict(P.HOME)
    if "lying" in argv:                                   # as you would find it: limp, resting low
        start.update(shoulder=60, elbow=-110, wrist_pitch=-20)

    import real_servo

    class Wired(real_servo.RealWorld):
        dead = set()

        def _reply(self, sid, params):
            if sid not in self.dead:
                super()._reply(sid, params)

    w = Wired(blocks, seed, level, bool(np.random.default_rng(seed + 60000).integers(2)), start=start, V=6.0, P=5, more=level)

    if "calib" in argv:
        for g in range(w.m.ngeom):
            if w.m.geom(g).name.startswith("step"):
                w.m.geom_conaffinity[g] = w.m.geom_contype[g] = 0
                w.m.geom_pos[g][2] -= 0.2

    def put(k, b, away=False):
        a, v = w.m.joint(f"block{k}_free").qposadr[0], w.m.joint(f"block{k}_free").dofadr[0]
        z, yaw = b["h"]/2 + STEP_MM.get(b.get("on"), 0) + 0.3, math.radians(b["yaw"])/2
        w.d.qpos[a:a+7] = [(b["x"] + (900 if away else 0))/1000, b["y"]/1000, z/1000, math.cos(yaw), 0, 0, math.sin(yaw)]
        w.d.qvel[v:v+6] = 0
    if "hidden" in argv:
        for k, b in enumerate(blocks):
            put(k, dict(b, on=None), True)
    mujoco.mj_forward(w.m, w.d)
    if "limp" not in argv:                                # it starts holding still, as after `home` (so the P is already right)
        for s in w.servos.values():
            s["P"] = 48
            s["goal"], s["torque"] = w._pos(s), 1
    frozen = Frozen(w)
    a010, vai = W.A010Port(frozen), W.VisionAIPort(frozen)
    sv, dp, ai, ctl = (Line(BASE_PORT + k) for k in (1, 2, 3, 0))
    delay, echo = (0.016 if "slow" in argv else 0.0015), "echo" in argv
    viewer = None
    if "watch" in argv:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(w.m, w.d, show_left_ui=False, show_right_ui=False)
        viewer.cam.lookat[:], viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = [0.1, 0, 0.12], 0.9, 60, -18
    streaming, next_depth, next_ai, next_view = False, 0.0, 0.0, 0.0
    state = dict(a010=True, vai=True, garbage=0.0, peak=0.0, moved=None, quit=False)
    print("pretend hardware is on: 7001 servos, 7002 A010, 7003 Vision AI. Ctrl+C to switch off.", flush=True)
    t0 = time.perf_counter()
    sim = skipped = 0.0

    def servo_bytes(now):
        while True:
            k = sv.inbox.find(b"\xff\xff")
            if k < 0 or len(sv.inbox) < k + 4:
                return
            j = k
            while j + 2 < len(sv.inbox) and sv.inbox[j + 2] == 0xFF:
                j += 1
            if len(sv.inbox) < j + 4 or len(sv.inbox) < j + 4 + sv.inbox[j + 3]:
                return
            end = j + 4 + sv.inbox[j + 3]
            pkt, whole = bytes(sv.inbox[j:end]), bytes(sv.inbox[:end])
            del sv.inbox[:end]
            if echo:
                sv.send(whole, now + delay/2)
            if P.checksum(pkt[2:-1]) != pkt[-1] or (pkt[2] != P.BROADCAST and pkt[2] not in w.servos):
                continue
            w.write(pkt)
            out, w.out = w.out, b""
            if pkt[4] == P.WRITE and pkt[2] in w.servos:
                if pkt[5] == P.ADDR_TORQUE:
                    w.servos[pkt[2]]["torque"] = pkt[6]
                w._reply(pkt[2], b"")
                out, w.out = w.out, b""
            if state["garbage"] and w.rng.random() < state["garbage"]:
                out = bytes(w.rng.integers(0, 256, 5, dtype=np.uint8)) + out[:-2]
            if out:
                sv.send(out, now + delay)

    def camera_commands():
        nonlocal streaming
        for line, port in ((dp, a010), (ai, vai)):
            while b"\r" in line.inbox:
                k = line.inbox.index(b"\r")
                cmd = bytes(line.inbox[:k + 1])
                del line.inbox[:k + 1]
                port.write(cmd)
                if line is dp:
                    streaming = streaming or b"DISP" in cmd
                    line.send(b"OK\r\n")
                else:
                    name = cmd.decode(errors="ignore").strip()[3:].split("=")[0]
                    line.send(b"\r" + json.dumps(dict(type=0, name=name, code=0, data={})).encode() + b"\n")

    def test_commands(now):
        while b"\n" in ctl.inbox:
            k = ctl.inbox.index(b"\n")
            msg = json.loads(bytes(ctl.inbox[:k]))
            del ctl.inbox[:k + 1]
            what, ans = msg.get("do"), {}
            if what in ("unplug", "plug"):
                line = dict(servos=sv, a010=dp, vai=ai)[msg["which"]]
                line.plugged = what == "plug"
                if not line.plugged:
                    line.drop()
            elif what == "camera":
                state[msg["which"]] = msg["on"]
            elif what == "dead":
                w.dead = set(msg["ids"])
            elif what == "fault":
                w.servos[msg["id"]]["err"] = msg["err"]
            elif what == "garbage":
                state["garbage"] = msg["part"]
            elif what == "hide":
                for k, b in enumerate(blocks):
                    put(k, dict(b, on=None), True)
            elif what == "bring":
                for k, b in enumerate(blocks):
                    put(k, b)
            elif what == "push":                          # a hand pushing on the gripper, newtons
                w.d.xfrc_applied[w.m.body("roll").id][:3] = msg["n"]
            elif what == "mark":
                state["peak"], state["moved"] = 0.0, [math.degrees(w.d.qpos[k]) for k in w.qa]
            elif what == "quit":
                state["quit"] = True
            tip = w.d.site_xpos[W.S.site_id(w.m)]*1000
            ans.update(q=[math.degrees(w.d.qpos[k]) for k in w.qa], torque=[s["torque"] for s in w.servos.values()], peak=state["peak"], t=w.t,
                       tip=[float(v) for v in tip], skipped=skipped, low=w.lowest_pad_mm,
                       blocks=[{k: v if isinstance(v, (bool, str)) or v is None else float(v) for k, v in b.items()} for b in w.truth()])
            if job and what == "judge":
                good, info = judge_podium(w, want)
                ans.update(good=bool(good), off=float(info["off"]), what=info["what"])
            ctl.send(json.dumps(ans).encode() + b"\n")

    try:
        while not state["quit"]:
            now = time.perf_counter() - t0
            if now - sim > 0.25:                          # this PC was busy: skip that time, do not race to catch up
                skipped += now - sim - 0.02
                sim = now - 0.02
            step = min(now - sim, 0.02)
            if step >= 0.001:
                w.run(step)
                sim += step
                if state["moved"]:
                    q = [math.degrees(w.d.qpos[k]) for k in w.qa]
                    state["peak"] = max(state["peak"], max(abs(a - b) for a, b in zip(q, state["moved"])))
            else:
                time.sleep(0.0005)
            for line in (sv, dp, ai, ctl):
                line.poll()
            servo_bytes(now)
            camera_commands()
            if dp.c and streaming and state["a010"] and now >= next_depth:
                dp.send(a010._frame())
                next_depth = now + 0.1
            if not dp.c:
                streaming = False
            if ai.c and vai.on and state["vai"] and now >= next_ai:
                ai.send(vai.readline())
                next_ai = now + 0.12
            test_commands(now)
            for line in (sv, dp, ai, ctl):
                line.flush(time.perf_counter() - t0)
            if viewer and now >= next_view:
                if not viewer.is_running():
                    return
                viewer.sync()
                next_view = now + 1/30
    except KeyboardInterrupt:
        pass
    finally:
        if viewer:
            viewer.close()


if __name__ == "__main__":
    main(sys.argv[1:])
