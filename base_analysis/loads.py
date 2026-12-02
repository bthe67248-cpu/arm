"""Arm loads on the base from MuJoCo (fixed-base model): the wrench the yaw link puts on the base through its two
bearings (Fx, Fy, Fz, Mx, My) and through the yaw servo (Mz), for the worst static poses and for the fast moves.
The yaw-link subtree is identical for every base design, so these numbers do not depend on the base shape.
Everything is about the point P = (0, 0, Z_REF) on the yaw axis. Forces in N, moments in N m, SI.
Run:  python base_analysis/loads.py   (from the repo root; writes base_analysis/loads.json)."""
import json, math, os, sys
import numpy as np
import mujoco
BA = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(BA, "..", "sim")); sys.path.insert(0, os.path.join(BA, "..", "cad"))
from servo import *
import check_motion as CM
import check_tipping as CT
from params import rel, TOWER

Z_REF = 0.001 * rel((TOWER['lower_bearing'][0] + TOWER['upper_bearing'][1]) / 2)   # mid-height of the two bearings
P = np.array([0.0, 0.0, Z_REF])


def load_on_base(m, d, point=P):
    """Wrench (F[3], M[3]) that the yaw link puts on the base, about `point` (world frame)."""
    mujoco.mj_rnePostConstraint(m, d)
    yid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'yaw')
    Mc, F = d.cfrc_int[yid][:3].copy(), d.cfrc_int[yid][3:].copy()      # base -> yaw link, about the subtree CoM
    c = d.subtree_com[yid]
    M = Mc + np.cross(c - point, F)
    return -F, -M


def static_case(m, d, q):
    qa = qadr(m)
    d.qpos[:] = 0
    for k, a in enumerate(qa):
        d.qpos[a] = q[k]
    mirror_fingers(m, d)
    d.qvel[:] = 0; d.qacc[:] = 0
    mujoco.mj_inverse(m, d)
    return load_on_base(m, d)


def pack(F, M):
    return dict(F_N=[round(float(v), 3) for v in F], M_Nm=[round(float(v), 4) for v in M])


def dynamic_peaks(m_payload, wp, seg_T, infill=0.5):
    m = CT.load(False, 0.0, infill); d = mujoco.MjData(m)
    rec = dict(Fh=(0, None), Mh=(0, None), Mz=(0, None), Fz=(0, None))
    def on_step():
        mujoco.mj_forward(m, d)
        F, M = load_on_base(m, d)
        for key, val in (('Fh', math.hypot(F[0], F[1])), ('Mh', math.hypot(M[0], M[1])), ('Mz', abs(M[2])), ('Fz', abs(F[2]))):
            if val > rec[key][0]:
                rec[key] = (val, pack(F, M))
    CT.drive(m, d, wp, seg_T, on_step)
    return {k: dict(peak=round(v[0], 4), at=v[1]) for k, v in rec.items()}


if __name__ == '__main__':
    out = dict(point_P_mm=[0, 0, round(Z_REF * 1000, 1)], note='load the yaw link puts on the base; M about P; z up')
    m = CT.load(False, 0.05, 0.5); d = mujoco.MjData(m)
    st = {}
    q = np.radians([0, 0, 0, 0, 0, 0])
    st['straight level, yaw 0, 50 g'] = pack(*static_case(m, d, q))
    q90 = np.radians([90, 0, 0, 0, 0, 0])
    st['straight level, yaw 90, 50 g'] = pack(*static_case(m, d, q90))
    for yaw in (0, 90):
        qq, ok, _ = ik_planar(0.30 * math.cos(math.radians(yaw)), 0.30 * math.sin(math.radians(yaw)), 0.025, 40)
        st[f'pick 300 mm, yaw {yaw}, 50 g'] = pack(*static_case(m, d, qq))
    set_payload(m, 0.0)
    st['straight level, yaw 0, no payload'] = pack(*static_case(m, d, q))
    set_payload(m, 0.05)
    # worst horizontal moment over the whole workspace sweep used by check_tipping
    worst = (0, None)
    for yaw in range(-115, 116, 5):
        for spec in (None, (0.15, 0.025, 90), (0.24, 0.025, 70), (0.30, 0.025, 40)):
            qq = [math.radians(yaw), 0, 0, 0, 0, 0] if spec is None else ik_planar(spec[0] * math.cos(math.radians(yaw)), spec[0] * math.sin(math.radians(yaw)), spec[1], spec[2])[0]
            if qq is None:
                continue
            F, M = static_case(m, d, qq)
            if math.hypot(M[0], M[1]) > worst[0]:
                worst = (math.hypot(M[0], M[1]), pack(F, M), yaw, spec)
    st['worst |M_h| in the static sweep'] = dict(max_Mh_Nm=round(worst[0], 4), yaw=worst[2], spec=worst[3], **worst[1])
    out['static'] = st
    pick = CM.waypoints()
    out['dynamic'] = {
        'pick-and-place 0.5 s': dynamic_peaks(0.05, pick, 0.5),
        'swing +-90 at 300 mm, 0.8 s': dynamic_peaks(0.05, CT.swing_waypoints(0.30, 0.05), 0.8),
        'swing +-90 at 240 mm, 0.8 s': dynamic_peaks(0.05, CT.swing_waypoints(0.24, 0.05), 0.8)}
    json.dump(out, open(os.path.join(BA, 'loads.json'), 'w'), indent=1)
    print(json.dumps(out, indent=1))
