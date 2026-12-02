"""Torque-off (all servos limp, ctrl = 0) from the poses the control code uses: where the arm settles with the shoulder spring, how fast, what it hits.
Joint friction = the bench fit (FRICTION, 0.02 N m per servo; shoulder / elbow pairs 0.04) times FRIC scale (a real limp servo may be stiffer: 1x and 3x shown).
The arm meshes have no collision geoms in the sim, so the lowest moving point is taken from the meshes (check_motion.lowest_point_mm); the table is passed through,
so for 'table contact' the time and speed of the first touch (height 0) are reported and what happens after is not simulated.
Writes results_poweroff.json."""
import json, math, os, sys
import numpy as np
import mujoco
import servo as S
import check_motion as CM
sys.path.insert(0, os.path.join(S.HERE, '..', 'control'))
import pairing as P

d2r = math.radians
JL = {k: v for k, v in S.JOINT_LIMITS.items()}


def pose(sh, el, wr=0.0, yaw=0.0):
    return [d2r(yaw), d2r(sh), d2r(el), d2r(wr), 0.0, 0.0]



POSES = {
    'HOME (shoulder 90, elbow -90)': pose(90, -90),
    'PARK (shoulder 100, elbow -10)': pose(100, -10),
    'old park: 150 mm out, 26 mm up, pitch 80': None,
    'straight out (0, 0, 0)': pose(0, 0),
    'pick 240 mm, z 25, pitch 70': None,
    'pick 150 mm, z 25, pitch 90': None,
    'raised 45/-45/0': pose(45, -45),
    'arm up, forearm up (90, 0)': pose(90, 0),
}
IK = {'old park: 150 mm out, 26 mm up, pitch 80': (0.15, 0, 0.026, 80), 'pick 240 mm, z 25, pitch 70': (0.24, 0, 0.025, 70),
      'pick 150 mm, z 25, pitch 90': (0.15, 0, 0.025, 90)}


def run(q0, fric=1.0, payload=0.0, T=6.0, spring=True, name=''):
    m = S.load(False, payload, 0.5, spring=spring)
    d = mujoco.MjData(m)
    qa, da = S.qadr(m), S.dadr(m)
    for a in range(m.nv):
        m.dof_frictionloss[a] *= fric
    for k, a in enumerate(qa):
        d.qpos[a] = q0[k]
    S.mirror_fingers(m, d)
    mujoco.mj_forward(m, d)
    dt = m.opt.timestep
    n = int(T / dt)
    rec = []
    touch = None
    low0 = CM.lowest_point_mm([d.qpos[a] for a in qa])
    still = 0
    t_settle = None
    for i in range(n):
        d.ctrl[:] = 0
        mujoco.mj_step(m, d)
        if i % 40 == 0:
            q = np.array([d.qpos[a] for a in qa]); qd = np.array([d.qvel[a] for a in da])
            low = CM.lowest_point_mm(q) if i % 200 == 0 or touch is None else low
            rec.append((i * dt, q.copy(), np.abs(qd[:4]).max(), low))
            if touch is None and low <= 0.0:
                touch = (i * dt, float(np.abs(qd[:4]).max()))
            if np.abs(qd[:4]).max() < 0.02:
                still += 1
                if still >= 30 and t_settle is None:
                    t_settle = i * dt - 30 * 40 * dt
            else:
                still = 0
    qf = rec[-1][1]
    return dict(start_deg=[round(math.degrees(x), 1) for x in q0[1:4]], end_deg=[round(math.degrees(x), 1) for x in qf[1:4]], settled_s=None if t_settle is None else round(t_settle, 2),
                max_joint_speed_dps=round(math.degrees(max(r[2] for r in rec)), 0), start_lowest_mm=round(low0, 1), min_lowest_mm=round(min(r[3] for r in rec), 1),
                table_touch_s=None if touch is None else round(touch[0], 2), speed_at_touch_dps=None if touch is None else round(math.degrees(touch[1]), 0),
                end_lowest_mm=round(rec[-1][3], 1), limits_deg={'shoulder': JL['upper'], 'elbow': JL['fore'], 'wrist': JL['wrist']}), rec


if __name__ == '__main__':
    out = {}
    for name, q0 in POSES.items():
        if q0 is None:
            q0 = list(S.ik_planar(*IK[name])[0])
        row = {}
        for tag, kw in (('spring_f1', dict(fric=1.0)), ('spring_f3', dict(fric=3.0)), ('no_spring_f1', dict(fric=1.0, spring=False)), ('spring_f1_50g', dict(fric=1.0, payload=0.05))):
            r, _ = run(q0, name=name, **kw)
            row[tag] = r
        out[name] = row
        print(name)
        for tag, r in row.items():
            print(f"   {tag:14} {r['start_deg']} -> {r['end_deg']}  settled {r['settled_s']} s  max {r['max_joint_speed_dps']:.0f} deg/s  lowest {r['start_lowest_mm']} -> min {r['min_lowest_mm']} mm  touch {r['table_touch_s']} s @ {r['speed_at_touch_dps']} deg/s")
    json.dump(out, open(os.path.join(S.HERE, 'results_poweroff.json'), 'w'), indent=1)
