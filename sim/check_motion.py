"""Pick-and-place with the servo model (P-D, voltage and back-EMF limited), 50 g picked up mid-way,
then paired-servo fighting vs. count offset between the two servos of a pair."""
import math, json, os
import numpy as np
import mujoco
import sys
from servo import *
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
import assembly as A

MESH = A.load_meshes()
MOVING = ('upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2')
NPAIR = np.array([1, 2, 2, 1, 1, 1])


def lowest_point_mm(q):
    """Lowest point of any moving part (arm meshes have no collision in the sim, so check it here)."""
    T = A.fk(list(q))
    zmin = 1e9
    for n, (l, mm, k) in MESH.items():
        if l in MOVING:
            v = mm.vertices @ T[l][:3, :3].T + T[l][:3, 3]
            zmin = min(zmin, float(v[:, 2].min()))
    return zmin

V = 6.0
CTRL_HZ = 100            # SYNC WRITE rate on the bus
CNT = 2 * math.pi / COUNTS


def min_jerk(q0, q1, T, t):
    s = np.clip(t / T, 0, 1)
    return q0 + (q1 - q0) * (10 * s**3 - 15 * s**4 + 6 * s**5)


def waypoints():
    wp = []
    home = np.radians([0, 90, -90, 0, 0, 25])
    wp.append(('home', home, None))
    def tcp(name, x, y, z, pitch, jaw_deg, pay):
        q, ok, why = ik_planar(x, y, z, pitch)
        assert ok, (name, why)
        q = np.array(q); q[5] = math.radians(jaw_deg)
        wp.append((name, q, pay))
    tcp('above pick', 0.20, 0.10, 0.10, 60, 25, None)
    tcp('pick', 0.20, 0.10, 0.030, 60, 25, None)
    tcp('grip', 0.20, 0.10, 0.030, 60, 13, 0.05)
    tcp('lift', 0.20, 0.10, 0.10, 60, 13, None)
    tcp('above place (far)', 0.25, -0.12, 0.09, 40, 13, None)
    tcp('place', 0.25, -0.12, 0.045, 40, 13, None)
    tcp('release', 0.25, -0.12, 0.045, 40, 25, 0.0)
    tcp('retreat', 0.25, -0.12, 0.09, 40, 25, None)
    wp.append(('home', home, None))
    return wp


def run(seg_T, infill=0.5, offsets_counts=(0, 0), ff=True):
    """ff=True: gravity feed-forward on the targets, using the payload the controller knows it holds."""
    m = load(False, 0.0, infill); d = mujoco.MjData(m); dg = mujoco.MjData(m)
    qa, da = qadr(m), dadr(m)
    wp = waypoints()
    for k, a in enumerate(qa):
        d.qpos[a] = wp[0][1][k]
    mirror_fingers(m, d)
    mujoco.mj_forward(m, d)
    dt = m.opt.timestep; n_hold = int(round(1 / (CTRL_HZ * dt)))
    # per-motor offset (counts) on the B servo of each pair
    off = np.zeros(8); off[2] = offsets_counts[0] * CNT; off[4] = offsets_counts[1] * CNT
    stats = dict(max_track_err_deg=np.zeros(6), peak_tau=np.zeros(8), peak_I=0.0, sat_frac=np.zeros(8),
                 lowest_part_mm=1e9, settle={})
    Isum = []; nsteps = 0
    target = wp[0][1].copy()
    for i in range(1, len(wp)):
        name, q1, pay = wp[i]; q0 = wp[i - 1][1]
        T = seg_T if np.max(np.abs(q1 - q0)) > 1e-6 else 0.3
        if pay is not None:
            set_payload(m, pay)
        steps = int((T + 0.25) / dt)
        for s in range(steps):
            t = s * dt
            if s % n_hold == 0:
                target = min_jerk(q0, q1, T, t)
                cmd = target + (gravity_torques(m, dg, target) / (KP * NPAIR) if ff else 0.0)
            if s % 20 == 0:
                stats['lowest_part_mm'] = min(stats['lowest_part_mm'], lowest_point_mm([d.qpos[a] for a in qa]))
            q = np.array([d.qpos[a] for a in qa]); qd = np.array([d.qvel[a] for a in da])
            I = 0.0
            for k in range(8):
                j = ACT_JOINT[k]
                tau = servo_torque(cmd[j] + off[k], q[j], qd[j], V)
                lim = min(KT / RW * (V - KT * qd[j]), KT / RW * V) if tau > 0 else max(KT / RW * (-V - KT * qd[j]), -KT / RW * V)
                if abs(tau - lim) < 1e-9:
                    stats['sat_frac'][k] += 1
                d.ctrl[k] = tau
                stats['peak_tau'][k] = max(stats['peak_tau'][k], abs(tau))
                I += supply_current(abs(tau), abs(qd[j]), V)
            Isum.append(I); stats['peak_I'] = max(stats['peak_I'], I)
            mujoco.mj_step(m, d); nsteps += 1
            err = np.degrees(np.abs(target - q))
            stats['max_track_err_deg'] = np.maximum(stats['max_track_err_deg'], err)
        if name in ('pick', 'grip', 'place', 'release'):
            sid = site_id(m)
            stats['settle'][name] = dict(tcp_z_mm=round(float(d.site_xpos[sid][2]) * 1000, 1),
                                         lowest_part_mm=round(lowest_point_mm([d.qpos[a] for a in qa]), 1))
    q = np.array([d.qpos[a] for a in qa])
    stats['final_err_deg'] = np.degrees(np.abs(q - wp[-1][1]))
    stats['sat_frac'] /= nsteps
    stats['mean_I'] = float(np.mean(Isum))
    return stats


def fight(delta_counts, infill=0.5, payload=0.05):
    """Hold a far pose; B servos of both pairs offset by delta counts. Returns steady torques."""
    m = load(False, payload, infill); d = mujoco.MjData(m)
    qa, da = qadr(m), dadr(m)
    q_t, ok, _ = ik_planar(0.24, 0.0, 0.025, 70)
    q_t = np.array(q_t)
    for k, a in enumerate(qa):
        d.qpos[a] = q_t[k]
    mirror_fingers(m, d)
    off = np.zeros(8); off[2] = off[4] = delta_counts * CNT
    taus = np.zeros(8)
    for s in range(int(1.5 / m.opt.timestep)):
        q = np.array([d.qpos[a] for a in qa]); qd = np.array([d.qvel[a] for a in da])
        for k in range(8):
            j = ACT_JOINT[k]
            taus[k] = servo_torque(q_t[j] + off[k], q[j], qd[j], V)
            d.ctrl[k] = taus[k]
        mujoco.mj_step(m, d)
    I = sum(supply_current(abs(t), 0, V) for t in taus)
    return dict(delta_counts=delta_counts, delta_deg=round(delta_counts * 360 / COUNTS, 2),
                shoulder_A=round(taus[1], 3), shoulder_B=round(taus[2], 3),
                elbow_A=round(taus[3], 3), elbow_B=round(taus[4], 3),
                worst_servo_pct_rated6V=round(max(abs(taus[1:5])) / RATED[V] * 100),
                bus_current_A=round(I, 2))


def droop(x, y, z, pitch, payload=0.05, infill=0.5, ff=False, ff_payload=None, kp_scale=1.0):
    """Static sag at a pose: the servos are P-only, so gravity pulls each joint off target by tau/(KP*n).
    ff=True adds the model's gravity torque / stiffness to the targets (feed-forward)."""
    m = load(False, payload, infill); d = mujoco.MjData(m); d2 = mujoco.MjData(m)
    qa, da = qadr(m), dadr(m); sid = site_id(m)
    q_t, ok, _ = ik_planar(x, y, z, pitch); q_t = np.array(q_t)
    cmd = q_t.copy()
    if ff:
        set_payload(m, payload if ff_payload is None else ff_payload)
        g = gravity_torques(m, d2, q_t)
        set_payload(m, payload)
        cmd = q_t + g / (KP * np.array([1, 2, 2, 1, 1, 1]))
    for k, a in enumerate(qa):
        d.qpos[a] = q_t[k]
    mirror_fingers(m, d)
    for s in range(int(1.5 / m.opt.timestep)):
        q = np.array([d.qpos[a] for a in qa]); qd = np.array([d.qvel[a] for a in da])
        for k in range(8):
            j = ACT_JOINT[k]
            d.ctrl[k] = servo_torque(q[j] + kp_scale * (cmd[j] - q[j]), q[j], qd[j], V)   # kp_scale: real stiffness / model
        mujoco.mj_step(m, d)
    mujoco.mj_forward(m, d)
    q = np.array([d.qpos[a] for a in qa])
    return dict(pose=f'{int(x*1000)},{int(y*1000)},{int(z*1000)} mm pitch {pitch}', feedforward=ff,
                payload_g=int(payload * 1000), ff_payload_g=None if not ff else int(1000 * (payload if ff_payload is None else ff_payload)),
                real_stiffness_vs_model=kp_scale,
                joint_err_deg=np.round(np.degrees(q - q_t)[:4], 2).tolist(),
                tcp_err_mm=round(float(np.linalg.norm(d.site_xpos[sid] - [x, y, z])) * 1000, 1))


if __name__ == '__main__':
    out = {'bus_rate_hz': CTRL_HZ, 'supply_V': V, 'payload_g': 50}
    out['pick_place'] = {}
    for T in (1.2, 0.8, 0.5):
        s = run(T)
        r = dict(segment_s=T, gravity_feedforward=True, lowest_part_above_table_mm=round(s['lowest_part_mm'], 1), settled=s['settle'],
                 max_tracking_err_deg=dict(zip(JOINTS, np.round(s['max_track_err_deg'], 1).tolist())),
                 final_err_deg=dict(zip(JOINTS, np.round(s['final_err_deg'], 2).tolist())),
                 peak_torque_Nm=dict(zip(ACTS, np.round(s['peak_tau'], 3).tolist())),
                 time_at_voltage_limit_pct=dict(zip(ACTS, np.round(100 * s['sat_frac'], 1).tolist())),
                 peak_bus_current_A=round(s['peak_I'], 2), mean_bus_current_A=round(s['mean_I'], 2))
        out['pick_place'][f'{T}s_per_move'] = r
        print(json.dumps(r))
    out['pair_fight_hold_240mm'] = [fight(dc) for dc in (0, 1, 2, 5, 10, 20, 40)]
    for r in out['pair_fight_hold_240mm']:
        print(r)
    out['gravity_sag'] = [droop(*p, ff=f) for p in ((0.15, 0, 0.025, 90), (0.24, 0, 0.025, 70), (0.30, 0, 0.025, 40)) for f in (False, True)]
    # feed-forward is only as good as the model: wrong payload or softer servos
    out['gravity_sag_ff_errors'] = [droop(0.30, 0, 0.025, 40, payload=0.0, ff=True, ff_payload=0.05),
                                    droop(0.30, 0, 0.025, 40, payload=0.05, ff=True, ff_payload=0.0),
                                    droop(0.30, 0, 0.025, 40, payload=0.05, ff=True, kp_scale=0.8),
                                    droop(0.24, 0, 0.025, 70, payload=0.05, ff=True, kp_scale=0.8)]
    s0 = run(0.8, ff=False)
    out['pick_place_0.8s_without_feedforward'] = dict(lowest_part_above_table_mm=round(s0['lowest_part_mm'], 1), settled=s0['settle'])
    for r in out['gravity_sag'] + out['gravity_sag_ff_errors']:
        print(r)
    print('no ff:', out['pick_place_0.8s_without_feedforward'])
    json.dump(out, open(os.path.join(HERE, 'results_motion.json'), 'w'), indent=1)
