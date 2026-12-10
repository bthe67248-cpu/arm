"""Every signal of a pickup in the normal stack demo, on one simulation clock: the full xfer_video run (stack3, variant B),
recorded every 2 ms instead of every 40 ms. Changes nothing in the controller.

    python pickup_trace.py [kind=ref] [seed=0] [variant=B] [name=ref_B] [close=1] [descent=orig|carry|tool]
    -> cad_v4/out/pickup/<name>.npz  (per 2 ms: t, phase id, servo goal register, measured angle and speed per joint,
       gripper centre, wrist-camera orientation; events: policy goals, scripted ramps, bus writes, rendered frames)
       and <name>_frames/ (the outside view every 40 ms, as in the video; with close=1 also a close view of the hand)

The video clock of xfer_video.py starts at the first trace sample: video time = t - t_video0 (saved).
"""
import json
import math
import os
import sys

import cv2
import numpy as np

import mujoco
import rl_test
import xfer
import xfer_trace
import xfer_video
from run_one import P

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "cad_v4", "out", "pickup")
JS = ("yaw", "shoulder", "elbow", "wrist_pitch", "wrist_roll")

CLOSE = dict(distance=0.15, azimuth=205, elevation=-14)   # the close view: the video's direction, nearer and lower, fixed on the
                                                          # block being picked (the controller's own estimate of where it is)


def close_view(w, at, size=(480, 480)):
    key = ("close_view",) + size
    if key not in w._r:
        w._r[key] = mujoco.Renderer(w.m, size[1], size[0])
    cam = mujoco.MjvCamera()
    cam.lookat[:] = at
    cam.distance, cam.azimuth, cam.elevation = CLOSE["distance"], CLOSE["azimuth"], CLOSE["elevation"]
    w._r[key].update_scene(w.d, cam, w.look_option)
    return w._r[key].render()[..., ::-1].copy()


def record(kind="ref", seed=0, variant="B", name=None, close=False, builder_opts=None, close_at=None, gs_opts=None, frames=True,
           descent=None, tool_opts=None, skill_opts=None):
    """descent: rl_test.set_descent name (orig, carry, tool). gs_opts: GoalStream class settings (older switch)."""
    saved_gs = {k: getattr(rl_test.GoalStream, k) for k in set(gs_opts or {}) | {"first_carries"}}
    saved_space = rl_test.Skill.stream_space
    if descent:
        rl_test.set_descent(descent)
    for k, v in (gs_opts or {}).items():
        setattr(rl_test.GoalStream, k, v)
    saved_skill = {k: getattr(rl_test.Skill, k) for k in (skill_opts or {})}
    for k, v in (skill_opts or {}).items():                 # e.g. {"second_look": False}: the grab before the second look
        setattr(rl_test.Skill, k, v)
    saved_tool = {k: getattr(rl_test.ToolStream, k) for k in (tool_opts or {})}
    for k, v in (tool_opts or {}).items():                  # e.g. {"cap": 60}: a stress test of the slowed/held path
        setattr(rl_test.ToolStream, k, v)
    name = name or f"{kind}{seed}_{variant}"
    if frames:
        os.makedirs(os.path.join(OUT, name + "_frames"), exist_ok=True)
    rows, phases, pid, ev = [], [], {}, dict(policy=[], ramp=[], move=[], frame=[], stream=[], cmd=[], close_req=[], tool_events=[])
    from arm_math import fk
    st = dict(tr=None, w=None, n=0, arm=None, t_video0=None, cam=None, sids=None)
    real_step = mujoco.mj_step

    def joint_servos(w):
        out = {}
        for sid, s in w.servos.items():
            out.setdefault(s["j"], sid)
        return [out[k] for k in range(5)]

    def sample(m, d):
        w, tr = st["w"], st["tr"]
        if st["sids"] is None:
            st["sids"] = joint_servos(w)
            st["cam"] = m.camera("wrist_cam").id
            st["tcp"] = m.site("tcp").id
        goal, q, qd = [], [], []
        for k, sid in enumerate(st["sids"]):
            s = w.servos[sid]
            c = w.cfg[P.JOINT_ORDER[k]]
            goal.append(P.counts_to_deg(s["goal"], s["sgn"], 0, c.get("ratio", 1.0), c.get("ref_deg", 0.0)))
            q.append(math.degrees(d.qpos[w.qa[k]]) - w.err.zero_deg[k])
            qd.append(math.degrees(d.qvel[w.da[k]]))
        lab = tr.label() if tr else "-"
        if lab not in pid:
            pid[lab] = len(phases); phases.append(lab)
        rows.append([w.t, pid[lab]] + goal + q + qd + (d.site_xpos[st["tcp"]]*1000).tolist() + d.cam_xmat[st["cam"]].tolist())

    def step(m, d):
        real_step(m, d)
        if st["w"] is not None and m is st["w"].m:
            st["n"] += 1
            if st["n"] % 4 == 0:
                sample(m, d)

    def film(w, tr):
        st["tr"], st["w"] = tr, w
        if st["arm"] is None and tr.arm is not None:
            st["arm"] = tr.arm
            sv = tr.arm.sv
            real_move = sv.move
            def move(q, *a, **k):
                ev["move"].append((w.t, st["tr"].label()))
                r = real_move(q, *a, **k)
                # the commanded tool pose of this write (gravity help taken off), and what reached the goal registers
                arm = st["arm"]
                ff = P.gravity_ff(q, arm.payload)[0]
                qq = {j: q[j] - ff.get(j, 0.0) for j in JS if j in q}
                if len(qq) == 5:
                    x, y, z = fk(qq["yaw"], qq["shoulder"], qq["elbow"], qq["wrist_pitch"])
                    off = 0.0
                    for kk, sid in enumerate(st["sids"] or []):
                        sv_ = w.servos[sid]
                        c = w.cfg[P.JOINT_ORDER[kk]]
                        off = max(off, abs(P.counts_to_deg(sv_["goal"], sv_["sgn"], 0, c.get("ratio", 1.0), c.get("ref_deg", 0.0)) - q[JS[kk]]))
                    ev["cmd"].append((w.t, x, y, z, qq["yaw"] - qq["wrist_roll"], off))
                return r
            sv.move = move
            real_ramp = sv.ramp
            def ramp(q0, q1, seconds, *a, **k):
                ev["ramp"].append((w.t, seconds, [q0.get(j, 0.0) for j in JS], [q1.get(j, 0.0) for j in JS]))
                return real_ramp(q0, q1, seconds, *a, **k)
            sv.ramp = ramp
        if st["t_video0"] is None:
            st["t_video0"] = w.t
        k = len(ev["frame"])
        ev["frame"].append(w.t)
        if not frames:
            return
        img = xfer_video.view(w)
        cv2.imwrite(os.path.join(OUT, name + "_frames", f"v{k:05d}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if close and st.get("at") is not None:
            at = close_at if close_at is not None else st["at"]
            cv2.imwrite(os.path.join(OUT, name + "_frames", f"c{k:05d}.jpg"), close_view(w, at), [cv2.IMWRITE_JPEG_QUALITY, 88])

    real_grab = rl_test.Skill.grab
    def grab(self, b, *a, **k):
        st["at"] = np.array([b["x"], b["y"], b.get("h", 26.0) + 20.0])/1000
        rl_test.Skill.trace_steps = ev.setdefault("steps", [])
        try:
            return real_grab(self, b, *a, **k)
        finally:
            ev.setdefault("align", []).append(dict(getattr(self, "align", {}) or {}, t_grab=float(self.arm.w.t)))
    rl_test.Skill.grab = grab
    real_close = rl_test.Skill.close
    def in_hand(arm, when):
        """Truth, for scoring only: the nearest block's centre from the gripper centre, along the pads and across, its twist
        from the jaws, the gripper centre's speed; at a release also how far it sits from what it is put on (or the stack spot)
        and its twist from it. when: -1 policy done (before the slide), 0 jaws start closing, 1 lifted, 2 release (before the
        jaws open), 3 released (jaws open)."""
        from tasks import STACK
        w = arm.w
        q = arm.angles()
        turn = q[0] - q[4]
        tcp = w.d.site_xpos[w.m.site("tcp").id]*1000
        v = 0.0
        if rows and len(rows) > 3:
            v = float(np.linalg.norm(np.array(rows[-1][17:20]) - np.array(rows[-3][17:20]))/(rows[-1][0] - rows[-3][0]))
        tb = w.truth()
        near = [k for k in tb if math.hypot(k["x"] - tcp[0], k["y"] - tcp[1]) < 35]   # the one in the jaws is the highest near them
        b = max(near, key=lambda k: k["z"]) if near else min(tb, key=lambda k: math.hypot(k["x"] - tcp[0], k["y"] - tcp[1]))
        c, s_ = math.cos(math.radians(turn)), math.sin(math.radians(turn))
        dx, dy = b["x"] - tcp[0], b["y"] - tcp[1]
        po = pt_ = float("nan")
        if when >= 2:
            under = [k for k in tb if k is not b and k["z"] < b["z"] - 5 and math.hypot(k["x"] - b["x"], k["y"] - b["y"]) < 25]
            if under:
                u = max(under, key=lambda k: k["z"])
                po, pt_ = math.hypot(b["x"] - u["x"], b["y"] - u["y"]), (b["yaw"] - u["yaw"] + 45) % 90 - 45
            else:
                po, pt_ = math.hypot(b["x"] - STACK[0], b["y"] - STACK[1]), (b["yaw"] + 45) % 90 - 45
        ev.setdefault("grasp", []).append((w.t, when, c*dx + s_*dy, -s_*dx + c*dy, (b["yaw"] - turn + 45) % 90 - 45, po, pt_, v))
    def close(self, b, *a, **k):
        in_hand(self.arm, 0)
        r = real_close(self, b, *a, **k)
        in_hand(self.arm, 1)
        return r
    rl_test.Skill.close = close
    real_slide = rl_test.Skill.slide_to
    def slide_to(self, ctr):
        in_hand(self.arm, -1)                              # where the policy left it (after the settle), before the slide
        return real_slide(self, ctr)
    rl_test.Skill.slide_to = slide_to
    from brain import Arm
    real_jaw = Arm.jaw
    def jaw(self, deg, seconds=0.5):
        opening = self.payload and self.goal and deg > self.goal["gripper"]
        if opening:
            in_hand(self, 2)
        r = real_jaw(self, deg, seconds)
        if opening:
            in_hand(self, 3)
        return r
    Arm.jaw = jaw
    real_gstop, real_finish, real_tstop = rl_test.GoalStream.stop, rl_test.ToolStream.finish, rl_test.ToolStream.stop
    def gstop(self):
        if self.tick in self.arm.w.tickers:
            ev["close_req"].append(self.arm.w.t)
        return real_gstop(self)
    def finish(self):
        ev["close_req"].append(self.arm.w.t)
        return real_finish(self)
    def tstop(self):
        if self.tick in self.arm.w.tickers:
            ev["tool_events"] += [list(e) for e in self.events]
        return real_tstop(self)
    rl_test.GoalStream.stop, rl_test.ToolStream.finish, rl_test.ToolStream.stop = gstop, finish, tstop
    real_arrive = rl_test.ToolStream.arrive
    def arrive(self, planned):
        r = real_arrive(self, planned)
        ev.setdefault("handoff", []).append(dict(self.handoff, t0=self.t_finish))
        return r
    rl_test.ToolStream.arrive = arrive
    real_tset = rl_test.ToolStream.set_tool
    def tset(self, tip, turn):
        ev.setdefault("tool_set", []).append((self.now(), float(tip[0]), float(tip[1]), float(tip[2]), float(turn)))
        return real_tset(self, tip, turn)
    rl_test.ToolStream.set_tool = tset
    real_set = rl_test.GoalStream.set
    def gs_set(self, cmd):
        r = real_set(self, cmd)
        ev["policy"].append((self.now(), [cmd[j] for j in JS], self.T, [(self.v1 or {}).get(j, 0.0) for j in JS],
                             [(self.v0 or {}).get(j, 0.0) for j in JS]))
        return r
    rl_test.GoalStream.set = gs_set
    real_stream = xfer.DirectBuilder.stream
    def stream(self, pts, q0, q1, extra_dz=None):
        t0 = self.w.t
        r = real_stream(self, pts, q0, q1, extra_dz)
        ev["stream"].append((t0, self.w.t))
        return r
    xfer.DirectBuilder.stream = stream
    mujoco.mj_step = step
    try:
        r, w, tr, tot, loaded, empty = xfer_trace.run("stack3", seed, variant, film=film, kind=kind, builder_opts=builder_opts,
                                                      log=lambda *a: None)
        # xfer_trace.run hooks on_world itself; the world is found from the first step instead
    finally:
        mujoco.mj_step = real_step
        rl_test.GoalStream.set = real_set
        rl_test.Skill.grab = real_grab
        rl_test.Skill.trace_steps = None
        rl_test.Skill.close, rl_test.Skill.slide_to = real_close, real_slide
        Arm.jaw = real_jaw
        rl_test.GoalStream.stop, rl_test.ToolStream.finish, rl_test.ToolStream.stop = real_gstop, real_finish, real_tstop
        rl_test.ToolStream.set_tool = real_tset
        rl_test.ToolStream.arrive = real_arrive
        for k, v in saved_gs.items():
            setattr(rl_test.GoalStream, k, v)
        rl_test.Skill.stream_space = saved_space
        for k, v in saved_tool.items():
            setattr(rl_test.ToolStream, k, v)
        for k, v in saved_skill.items():
            setattr(rl_test.Skill, k, v)
        xfer.DirectBuilder.stream = real_stream
    R = np.array(rows)
    path = os.path.join(OUT, name + ".npz")
    np.savez_compressed(path, rows=R, phases=np.array(phases), t_video0=st["t_video0"], t_trace0=tr.samples[0]["t"],
                        frame_t=np.array(ev["frame"]), policy_t=np.array([e[0] for e in ev["policy"]]),
                        policy_q=np.array([e[1] for e in ev["policy"]]).reshape(-1, 5),
                        policy_T=np.array([e[2] for e in ev["policy"]]), policy_v1=np.array([e[3] for e in ev["policy"]]).reshape(-1, 5),
                        policy_v0=np.array([e[4] for e in ev["policy"]]).reshape(-1, 5),
                        ramp=json.dumps(ev["ramp"], default=float), stream=np.array(ev["stream"]).reshape(-1, 2),
                        move_t=np.array([e[0] for e in ev["move"]]), events=json.dumps(tr.events, default=float), segs=json.dumps(tr.segs, default=float),
                        result=json.dumps({k: v for k, v in r.items()}, default=str),
                        grasp=np.array(ev.get("grasp", []), float).reshape(-1, 8),   # t, when, along, across, twist, place off, place twist, speed
                        cmd=np.array(ev["cmd"], float).reshape(-1, 6),               # per bus write: t, commanded x, y, z, turn, register error
                        close_req=np.array(ev["close_req"], float), tool_events=json.dumps(ev["tool_events"], default=float),
                        tool_set=np.array(ev.get("tool_set", []), float).reshape(-1, 5),   # tool mode decisions: t, x, y, z, turn
                        handoff=json.dumps(ev.get("handoff", []), default=float),   # per close: asked, last sent, measured, ticks
                        steps=json.dumps(ev.get("steps", []), default=float),   # t, raw tip, raw turn, fallback (0 full, 4/5/6 sideways x0.5/0.25/0 at the asked z, 1 keep z, 2 keep xyz, 3 keep all, -1 none), accepted tip, turn, tip then, turn then, act
                        align=json.dumps(ev.get("align", []), default=float),
                        descent=str(descent or ""))
    print(f"{name}: good {r['good']}, {w.t:.1f} s; loaded {np.round(loaded, 2).tolist()} empty {np.round(empty, 2).tolist()}; "
          f"video clock starts at t = {tr.samples[0]['t']:.2f}; saved {path}")
    return r, w, tr


def main():
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    bo = json.loads(opts["set"]) if "set" in opts else None
    gs = {"first_carries": opts["first_carries"] == "1"} if "first_carries" in opts else None
    record(opts.get("kind", "ref"), int(opts.get("seed", 0)), opts.get("variant", "B"), opts.get("name"), opts.get("close") == "1", bo,
           gs_opts=gs, descent=opts.get("descent"), tool_opts=json.loads(opts["tool"]) if "tool" in opts else None,
           skill_opts=json.loads(opts["skill"]) if "skill" in opts else None)


if __name__ == "__main__":
    main()
