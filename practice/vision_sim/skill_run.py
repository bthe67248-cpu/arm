"""Runs the learned skills of skills.py on the arm: the neighbor-aware grab and placing by feel."""
from collections import deque

from rl_env import STEP_TURN, STEP_XY, STEP_Z, Z_GRIP, Z_TOP
from rl_test import Net
from run_one import *
from arm_math import fk


BASE = (-130.0, 43.0, -104.0, 104.0, 52.0)                # the arm's own base: x from, x to, y from, y to, top


def fingers_hit(tip, turn, jaw, boxes):
    """Would either finger be inside a solid thing? turn = direction the camera faces. Plain geometry: the policy cannot overrule it."""
    c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
    inner = gap(jaw)/2
    for sign in (1, -1):
        for out in (inner - 2, inner + 5, inner + 10, inner + 16):
            for q in (-12.0, -4.0, 4.0, 12.0):
                x, y = tip[0] + c*q - s*sign*out, tip[1] + s*q + c*sign*out
                for x0, x1, y0, y1, top in boxes:
                    if x0 < x < x1 and y0 < y < y1 and tip[2] - 15 < top:
                        return True
    return False


class Near:
    """Grab with neighbors (skills.Grab2)."""
    STACK, STEPS = 8, 80
    stopped = 0                                            # how often the shield said no

    def __init__(self, arm, name="grab2"):
        self.arm, self.net, self.log = arm, Net(name), None

    def joints(self, tip, turn):
        a = ik(*tip, 90)
        if a is None or not in_limits(a) or abs(a[0] - turn) > 95:
            return None
        return dict(yaw=a[0], shoulder=a[1], elbow=a[2], wrist_pitch=a[3], wrist_roll=a[0] - turn, gripper=self.arm.goal["gripper"])

    def where(self):
        q = self.arm.angles()
        return np.array(fk(*q[:4])), q[0] - q[4]

    def grab(self, b, cls, others=(), z0=0.0):
        arm = self.arm
        r, a = math.hypot(b["x"], b["y"]), math.atan2(b["y"], b["x"])
        start = None
        for z in (Z_TOP - 1, 68, 64, 60, 56, 52, 48):
            for rr in (r, min(r, 156), min(r, 150), max(r, 112)):
                start = start or self.joints((rr*math.cos(a), rr*math.sin(a), z + z0), math.degrees(a))
        if not start:
            raise Trouble("the skill cannot start there")
        arm.over(dict(start, gripper=25))
        box, seen, age, last, frames, jaw = np.array([120., 120, 120, 120]), 0.0, 0.0, np.zeros(6), None, 25.0
        goal_tip, goal_turn = self.where()
        for n in range(self.STEPS):
            looks, _ = arm.wrist.look(1)
            bs = [k for k in looks[0] if k[5] == cls]
            tip, turn = self.where()
            c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
            d = np.array([b["x"], b["y"]]) - tip[:2]
            yaw = math.degrees(math.atan2(tip[1], tip[0]))
            o = [(box[0] + box[2])/240 - 1, (box[1] + box[3])/240 - 1, (box[2] - box[0])/120, (box[3] - box[1])/120, seen, min(age, 10)/10,
                 (c*d[0] + s*d[1])/40, (-s*d[0] + c*d[1])/40, (tip[2] - z0 - Z_GRIP)/50, b["h"]/40, (yaw - turn)/90, (jaw - 20)/8]
            for k in range(2):
                if k < len(others):
                    e = np.array(others[k]) - tip[:2]
                    o += [float(np.clip((c*e[0] + s*e[1])/60, -1.5, 1.5)), float(np.clip((-s*e[0] + c*e[1])/60, -1.5, 1.5)), 1.0]
                else:
                    o += [0.0, 0.0, 0.0]
            o = [*o, *last]
            if len(self.net.L[0][0][0]) == 26*self.STACK:  # the newer grab (grab3) also knows where it is over the table
                o += [(tip[0] - 100)/60, tip[1]/120]
            o = np.array(o, np.float32)
            frames = np.repeat(o[None], self.STACK, 0) if frames is None else np.concatenate([frames[1:], o[None]])
            act = np.clip(self.net(frames.ravel()), -1, 1)
            if bs:
                k = max(bs, key=lambda k: k[2]*k[3])
                box, seen, age = np.array([k[0] - k[2]/2, k[1] - k[3]/2, k[0] + k[2]/2, k[1] + k[3]/2]), 1.0, 0.0
            else:
                seen, age = 0.0, age + 1
            if self.log:
                self.log(f"{n:2}  tip ({tip[0]:6.1f}, {tip[1]:6.1f}, {tip[2]:5.1f}) turn {turn:6.1f} jaw {jaw:4.1f}  acts {np.round(act, 2)}")
            if act[4] > 0 and tip[2] - z0 < Z_GRIP + 5:
                return self.close(b)
            jaw = jaw + float(np.clip(12 + (act[5] + 1)/2*16 - jaw, -5, 5))
            new = np.array([goal_tip[0] + c*act[0]*STEP_XY - s*act[1]*STEP_XY, goal_tip[1] + s*act[0]*STEP_XY + c*act[1]*STEP_XY,
                            np.clip(goal_tip[2] + act[2]*STEP_Z, z0 + 17.0, z0 + Z_TOP)])
            new[:2] = tip[:2] + np.clip(new[:2] - tip[:2], -14, 14)
            t2 = goal_turn + act[3]*STEP_TURN
            solid, up = [BASE] + list(getattr(arm, "solid", [])), min(Z_TOP, goal_tip[2] + 6)
            for tip2, tu in ((new, t2), ((*new[:2], goal_tip[2]), t2), (goal_tip, t2), (goal_tip, goal_turn), ((*goal_tip[:2], up), goal_turn)):
                p = self.joints(tip2, tu)
                if p and (fingers_hit(tip2, tu, jaw, solid) or fingers_hit((*tip[:2], tip2[2]), turn, jaw, solid)):
                    self.stopped += 1
                    continue
                if p:
                    p["gripper"] = jaw
                    goal_tip, goal_turn, last = np.array(tip2, float), tu, act.copy()
                    ff = P.gravity_ff(p, 0.0)[0]
                    arm.sv.move({j: v + ff.get(j, 0.0) for j, v in p.items()})
                    arm.goal = p
                    break
            if hasattr(arm, "watch"):
                arm.watch()
        raise Trouble("the learned grab ran out of time")

    def close(self, b):
        arm = self.arm
        arm.w.run(0.15)
        arm.jaw(6.0, 0.6)
        arm.w.run(0.2)
        if not arm.holding():
            return False
        w = gap(arm.sv.read_joints()["gripper"])
        arm.payload = (w/10)**2*(b["h"]/10)*1.24/1000
        tip, turn = self.where()
        up = next((p for z in (64, 58, 52) for p in [self.joints((tip[0], tip[1], z), turn)] if p), None)
        if up:
            arm.move_joints(dict(up, gripper=arm.goal["gripper"]))
        return arm.holding()


class Feel:
    """Set down by feel (skills.Place). The only touch sense: told height minus the height the servos report."""
    STACK, STEPS, STEP = 10, 45, 3.0

    def __init__(self, arm, name="place"):
        self.arm, self.net, self.log = arm, Net(name), None

    def height(self):
        return fk(*self.arm.angles()[:4])[2]

    def lower(self, pose_at, expect):
        """pose_at(z) gives the joints for a tip height. expect = the height where it should touch. Returns told height - expect."""
        arm = self.arm
        told = self.height() - expect
        told = float(np.clip(told, 6, 15))
        frames, last = None, np.zeros(2)
        for t in range(self.STEPS):
            meas = self.height() - expect
            o = np.array([(told - meas)/3, told/10, meas/10, last[0], last[1], t/self.STEPS], np.float32)
            frames = np.repeat(o[None], self.STACK, 0) if frames is None else np.concatenate([frames[1:], o[None]])
            act = np.clip(self.net(frames.ravel()), -1, 1)
            if self.log:
                self.log(f"{t:2} told {told:5.1f} measured {meas:5.1f} acts {np.round(act, 2)}")
            if act[1] > 0:
                return told
            new = told + float(act[0])*self.STEP
            p = pose_at(expect + new)
            if p and new > -12:
                told, last = new, act.copy()
                p = dict(p, gripper=arm.goal["gripper"])
                ff = P.gravity_ff(p, arm.payload)[0]
                arm.sv.move({j: v + ff.get(j, 0.0) for j, v in p.items()})
                arm.goal = p
            else:
                last = np.array([0.0, act[1]])
            if hasattr(arm, "watch"):
                arm.watch()
            arm.w.run(0.12)
        raise Trouble("placing by feel ran out of time")
