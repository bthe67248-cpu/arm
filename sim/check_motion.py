"""Pick-and-place with the servo model (P-D on the SERVO angle, voltage and back-EMF limited, shoulder servos on the 2:1 pinion with the
firmware torque limit and, by default, +-0.97 deg mesh + Oldham lash as a dead band), 50 g picked up mid-way, at 6.0 and 7.2 V; then paired-servo fighting vs.
count offset between the two servos of a pair, static droop, and the joint-speed demand against what a geared shoulder can do."""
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
SUPPLY_LIMIT_A = 5.0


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


def run(seg_T, infill=0.5, offsets_counts=(0, 0), ff=True, V=V, lash_deg=LASH_DEG):
    """ff=True: gravity feed-forward on the targets, using the payload the controller knows it holds."""
    m = load(False, 0.0, infill); d = mujoco.MjData(m); dg = mujoco.MjData(m)
    qa, da = qadr(m), dadr(m)
    wp = waypoints()
    for k, a in enumerate(qa):
        d.qpos[a] = wp[0][1][k]
    mirror_fingers(m, d)
    mujoco.mj_forward(m, d)
    dt = m.opt.timestep; n_hold = int(round(1 / (CTRL_HZ * dt)))
    # per-motor offset (SERVO counts) on the B servo of each pair
    off = np.zeros(8); off[2] = offsets_counts[0]; off[4] = offsets_counts[1]
    bank = ServoBank(V, lash_deg, off)
    stats = dict(max_track_err_deg=np.zeros(6), peak_tau=np.zeros(8), peak_I=0.0, peak_sh_joint_Nm=0.0, sat_frac=np.zeros(8),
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
                cmd = target + (gravity_torques(m, dg, target) / KJ if ff else 0.0)
            if s % 20 == 0:
                stats['lowest_part_mm'] = min(stats['lowest_part_mm'], lowest_point_mm([d.qpos[a] for a in qa]))
            q = np.array([d.qpos[a] for a in qa])
            tau, I, sat = bank.ctrl(m, d, cmd, qa, da)
            stats['sat_frac'] += sat
            stats['peak_tau'] = np.maximum(stats['peak_tau'], np.abs(tau))
            stats['peak_sh_joint_Nm'] = max(stats['peak_sh_joint_Nm'], abs(tau[1] + tau[2]) * R_SH * SH_EFF)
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


def fight(delta_counts, infill=0.5, payload=0.05, V=V):
    """Hold a far pose; B servos of both pairs offset by delta SERVO counts (at the shoulder that is delta/2 joint counts). Returns steady servo torques."""
    m = load(False, payload, infill); d = mujoco.MjData(m)
    qa, da = qadr(m), dadr(m)
    q_t, ok, _ = ik_planar(0.24, 0.0, 0.025, 70)
    q_t = np.array(q_t)
    for k, a in enumerate(qa):
        d.qpos[a] = q_t[k]
    mirror_fingers(m, d)
    off = np.zeros(8); off[2] = off[4] = delta_counts
    bank = ServoBank(V, 0.0, off)
    for s in range(int(1.5 / m.opt.timestep)):
        taus, I, _ = bank.ctrl(m, d, q_t, qa, da)
        mujoco.mj_step(m, d)
    I = sum(supply_current(abs(t), 0, V) for t in taus)
    return dict(delta_counts=delta_counts, delta_deg_servo=round(delta_counts * 360 / COUNTS, 2), delta_deg_shoulder_joint=round(delta_counts * 360 / COUNTS / R_SH, 2),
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
        cmd = q_t + g / KJ
    for k, a in enumerate(qa):
        d.qpos[a] = q_t[k]
    mirror_fingers(m, d)
    bank = ServoBank(V, 0.0)
    for s in range(int(1.5 / m.opt.timestep)):
        q = np.array([d.qpos[a] for a in qa])
        bank.ctrl(m, d, q + kp_scale * (cmd - q), qa, da)      # kp_scale: real stiffness / model
        mujoco.mj_step(m, d)
    mujoco.mj_forward(m, d)
    q = np.array([d.qpos[a] for a in qa])
    return dict(pose=f'{int(x*1000)},{int(y*1000)},{int(z*1000)} mm pitch {pitch}', feedforward=ff,
                payload_g=int(payload * 1000), ff_payload_g=None if not ff else int(1000 * (payload if ff_payload is None else ff_payload)),
                real_stiffness_vs_model=kp_scale,
                joint_err_deg=np.round(np.degrees(q - q_t)[:4], 2).tolist(),
                tcp_err_mm=round(float(np.linalg.norm(d.site_xpos[sid] - [x, y, z])) * 1000, 1))


def speed_demand(T):
    """Peak commanded joint speed of the min-jerk waypoints (1.875 x dq / T) per segment, against the servo's no-load speed (V / KT, servo shaft)
    divided by the ratio (shoulder: half). Returns rows per segment with the joints that exceed 60 % of the no-load joint speed at 6 V."""
    wp = waypoints(); rows = []
    for i in range(1, len(wp)):
        dq = np.degrees(np.abs(wp[i][1] - wp[i - 1][1])); v = 1.875 * dq / T
        lim = np.degrees(6.0 / KT) / np.array([1, R_SH, 1, 1, 1, 1])      # no-load joint speed, deg/s, at 6 V
        rows.append(dict(segment=f'{wp[i-1][0]} -> {wp[i][0]}', peak_deg_s=dict(zip(JOINTS, np.round(v, 0).tolist())),
                         frac_of_noload_6V=dict(zip(JOINTS, np.round(v / lim, 2).tolist()))))
    return rows


def summary(s, T, V, lash):
    return dict(segment_s=T, supply_V=V, lash_deg_per_side=lash, gravity_feedforward=True, lowest_part_above_table_mm=round(s['lowest_part_mm'], 1), settled=s['settle'],
                max_tracking_err_deg=dict(zip(JOINTS, np.round(s['max_track_err_deg'], 1).tolist())),
                final_err_deg=dict(zip(JOINTS, np.round(s['final_err_deg'], 2).tolist())),
                peak_servo_torque_Nm=dict(zip(ACTS, np.round(s['peak_tau'], 3).tolist())),
                shoulder_peak_joint_torque_Nm=round(s['peak_sh_joint_Nm'], 3),
                shoulder_peak_torque_per_servo_Nm=round(float(max(s['peak_tau'][1:3])), 3),
                time_at_voltage_or_torque_limit_pct=dict(zip(ACTS, np.round(100 * s['sat_frac'], 1).tolist())),
                peak_bus_current_A=round(s['peak_I'], 2), mean_bus_current_A=round(s['mean_I'], 2),
                bus_over_5A_supply=bool(s['peak_I'] > SUPPLY_LIMIT_A))


if __name__ == '__main__':
    out = {'bus_rate_hz': CTRL_HZ, 'payload_g': 50, 'supply_limit_A': SUPPLY_LIMIT_A, 'lash_deg_per_side_default': LASH_DEG,
           'shoulder_torque_limit_Nm_per_servo': TORQUE_LIMIT_SHOULDER_NM}
    out['pick_place'] = {}
    for Vs in (6.0, 7.2):
        for T in (1.2, 0.8, 0.5):
            s = run(T, V=Vs)
            r = summary(s, T, Vs, LASH_DEG)
            out['pick_place'][f'{Vs}V_{T}s_per_move'] = r
            print(json.dumps(r))
    for T in (1.2, 0.8, 0.5):                    # same without lash, to see what the dead band costs
        s = run(T, lash_deg=0.0)
        out['pick_place'][f'6.0V_{T}s_per_move_no_lash'] = summary(s, T, 6.0, 0.0)
    out['joint_speed_demand'] = {f'{T}s': speed_demand(T) for T in (1.2, 0.8, 0.5)}
    out['noload_joint_speed_deg_s_6V'] = dict(zip(JOINTS, np.round(np.degrees(6.0 / KT) / np.array([1, R_SH, 1, 1, 1, 1]), 0).tolist()))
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
    try:
        out['v2_spring_reference_pick_place'] = json.load(open(os.path.join(HERE, 'v2_reference', 'results_motion.json')))['pick_place']
    except OSError:
        pass
    json.dump(out, open(os.path.join(HERE, 'results_motion.json'), 'w'), indent=1)
