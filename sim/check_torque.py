"""Static holding torque with the real-weight mass model, at 50% and 30% infill. v3: the shoulder is geared 2:1 (SH_RATIO, SH_EFF), so the
shoulder number is PER SERVO = joint torque / (2 servos x SH_RATIO x SH_EFF); 'nogear' columns = joint torque / 2 (the same arm with no spring and no gear),
'v2_spring' = the committed v2 results (spring, no gear), read from v2_reference/ if present.
1) arm straight and level (worst lever), 2) worst pose over the whole joint range,
3) picking off the table: for each reach, the steepest grasp angle that fits (IK + joint limits +
   no part below the table or inside the base/mast), and the payload each servo can hold there."""
import math, json, os, sys
import numpy as np
import mujoco
from servo import *
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
import assembly as A

NS = np.array([1, 2 * R_SH * SH_EFF, 2, 1, 1, 1])      # joint torque -> per-servo torque: shoulder = 2 servos x ratio x efficiency
NS_NOGEAR = np.array([1, 2, 2, 1, 1, 1])
MOVING = ['upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2']
MESH = A.load_meshes()
BASE_SOLIDS = [n for n, (l, m, k) in MESH.items() if l == 'base' and k != 'servo']


def pose_clear(q, table_gap_mm=2.0):
    """True if no moving part dips below the table (z=0) and none overlaps the base/mast."""
    T = A.fk(q)
    for n, (l, m, k) in MESH.items():
        if l not in MOVING:
            continue
        v = m.vertices @ T[l][:3, :3].T + T[l][:3, 3]
        if v[:, 2].min() < table_gap_mm:
            return False, f'{n} touches the table'
    posed = A.posed(MESH, q)
    for n, (l, m, k) in posed.items():
        if l not in ('fore', 'wrist', 'roll', 'jaw'):
            continue
        for b in BASE_SOLIDS:
            mb = posed[b][1]
            lo = np.maximum(m.bounds[0], mb.bounds[0]); hi = np.minimum(m.bounds[1], mb.bounds[1])
            if np.all(hi > lo) and A.overlap_volume(m, mb) > 1.0:
                return False, f'{n} hits {b}'
    return True, 'ok'


def per_servo(m, d, q, ns=NS):
    return np.abs(gravity_torques(m, d, q)) / ns


KP_SERVO = 8.0                          # N m/rad (servo shaft), bench fit
TRIM_COUNTS = 2                         # pairing rule: the two servos of a pair may disagree by up to 2 counts (servo counts; at the geared shoulder 1 count = half a joint count)


def trim_extra_Nm(counts=TRIM_COUNTS):
    """A pair that disagrees by `counts` SERVO counts loads one servo by KP*delta/2 more than its share (servo-shaft torque: the same number at the geared shoulder)."""
    return KP_SERVO * counts * 2 * math.pi / 4096 / 2


def max_payload_g(m, d, q, limit, trim_counts=0, ns=NS, which=False):
    lims = [limit, limit - trim_extra_Nm(trim_counts), limit - trim_extra_Nm(trim_counts), limit]
    set_payload(m, 0.0); g0 = gravity_torques(m, d, q) / ns
    set_payload(m, 0.1); g1 = gravity_torques(m, d, q) / ns
    dg = (g1 - g0) / 0.1
    best = 2.0; lj = None
    for k in (1, 2, 3):
        lim = lims[k]
        if abs(g0[k]) > lim:
            return (0, JOINTS[k]) if which else 0
        if abs(dg[k]) < 1e-9:
            continue
        for s in (1, -1):
            mm = (s * lim - g0[k]) / dg[k]
            if mm > 0 and mm < best:
                best = mm; lj = JOINTS[k]
    return (int(round(1000 * best)), lj) if which else int(round(1000 * best))


out = {'limits_Nm_per_servo': dict(rated_6V=RATED[6.0], rated_7V4=RATED[7.4], half_measured_stall_6V=0.5 * STALL_BAM[6.0]),
       'pair_trim_counts': TRIM_COUNTS, 'pair_trim_extra_Nm_on_loaded_servo': round(trim_extra_Nm(), 4)}
for infill in (0.5, 0.3):
    key = f'infill_{int(infill*100)}'
    m = load(False, 0.0, infill); d = mujoco.MjData(m)
    res = {}
    # 1) straight and level
    rows = []
    for pay in (0.0, 0.025, 0.05, 0.10):
        set_payload(m, pay)
        per = per_servo(m, d, [0] * 6)
        rows.append(dict(payload_g=int(pay * 1000), shoulder=round(per[1], 3), shoulder_nogear=round(per_servo(m, d, [0] * 6, NS_NOGEAR)[1], 3), shoulder_joint_Nm=round(per[1] * NS[1], 3), elbow=round(per[2], 3), wrist=round(per[3], 3),
                         shoulder_pct_rated6V=round(per[1] / RATED[6.0] * 100)))
    res['straight_level_per_servo_Nm'] = rows
    res['straight_level_max_payload_g'] = dict(rated_6V=max_payload_g(m, d, [0] * 6, RATED[6.0]),
                                               rated_7V4=max_payload_g(m, d, [0] * 6, RATED[7.4]),
                                               half_stall_6V=max_payload_g(m, d, [0] * 6, 0.5 * STALL_BAM[6.0]))
    res['straight_level_max_payload_limiting_joint'] = {k: max_payload_g(m, d, [0] * 6, v, which=True) for k, v in dict(rated_6V=RATED[6.0], rated_7V4=RATED[7.4]).items()}
    res['straight_level_max_payload_g_nogear'] = dict(rated_6V=max_payload_g(m, d, [0] * 6, RATED[6.0], ns=NS_NOGEAR, which=True),
                                                      rated_7V4=max_payload_g(m, d, [0] * 6, RATED[7.4], ns=NS_NOGEAR, which=True))
    # 2) worst over the joint range, 50 g
    set_payload(m, 0.05)
    worst = np.zeros(4); wq = [None] * 4; worst_ng = 0.0
    for q2 in np.radians(np.arange(-15, 101, 5)):
        for q3 in np.radians(np.arange(JOINT_LIMITS['fore'][0], JOINT_LIMITS['fore'][1] + 1, 4)):
            for q4 in np.radians(np.arange(-90, 106, 15)):
                gt = np.abs(gravity_torques(m, d, [0, q2, q3, q4, 0, 0]))
                per = gt / NS; worst_ng = max(worst_ng, gt[1] / 2)
                for k in range(1, 4):
                    if per[k] > worst[k]:
                        worst[k] = per[k]; wq[k] = [round(math.degrees(v)) for v in (q2, q3, q4)]
    res['whole_range_worst_50g'] = {nm: dict(Nm=round(worst[k], 3), q2_q3_q4_deg=wq[k])
                                    for k, nm in ((1, 'shoulder'), (2, 'elbow'), (3, 'wrist'))}
    res['whole_range_worst_50g_shoulder_nogear_Nm'] = round(worst_ng, 3)
    # 3) table picking
    table = []
    for z_mm in (25, 60):
        for r_mm in range(80, 341, 20):
            row = dict(tcp_height_mm=z_mm, reach_mm=r_mm, steepest_pitch_deg=None)
            for pitch in range(90, -1, -5):
                q, ok, why = ik_planar(r_mm / 1000, 0, z_mm / 1000, pitch)
                if not ok:
                    continue
                clear, why = pose_clear(q)
                if not clear:
                    continue
                row.update(steepest_pitch_deg=pitch, q_deg=[round(math.degrees(v)) for v in q[:4]],
                           arm_only_shoulder_Nm=round(per_servo(m, d, q)[1] if set_payload(m, 0.0) is None else 0, 3),
                           max_payload_g_rated6V=max_payload_g(m, d, q, RATED[6.0]),
                           max_payload_g_rated6V_trim2=max_payload_g(m, d, q, RATED[6.0], TRIM_COUNTS),
                           max_payload_g_rated7V4=max_payload_g(m, d, q, RATED[7.4]),
                           max_payload_g_rated7V4_trim2=max_payload_g(m, d, q, RATED[7.4], TRIM_COUNTS),
                           max_payload_g_half_stall6V=max_payload_g(m, d, q, 0.5 * STALL_BAM[6.0]),
                           limiting_joint_rated6V=max_payload_g(m, d, q, RATED[6.0], which=True)[1],
                           limiting_joint_rated7V4=max_payload_g(m, d, q, RATED[7.4], which=True)[1],
                           max_payload_g_rated6V_nogear=max_payload_g(m, d, q, RATED[6.0], ns=NS_NOGEAR))
                break
            table.append(row)
    res['table_picking'] = table
    # furthest reach (on the table, either height) at which 50 g is held, per column
    reach50 = {}
    for col in ('max_payload_g_rated6V', 'max_payload_g_rated6V_trim2', 'max_payload_g_rated7V4', 'max_payload_g_rated7V4_trim2'):
        for z_mm in (25, 60):
            ok_r = [r['reach_mm'] for r in table if r['tcp_height_mm'] == z_mm and r.get(col, 0) >= 50]
            # contiguous from the inside out
            best = None
            for r in [r for r in table if r['tcp_height_mm'] == z_mm and r['steepest_pitch_deg'] is not None]:
                if r.get(col, 0) >= 50: best = r['reach_mm']
                else: break
            reach50[f'{col}_z{z_mm}'] = best
    res['reach_holding_50g_mm'] = reach50
    print(' reach holding 50 g:', reach50)
    out[key] = res
    print(f'== {key}')
    print(' straight & level:', rows, res['straight_level_max_payload_g'])
    print(' worst 50 g:', res['whole_range_worst_50g'])
    for r in table:
        print(' ', {k: v for k, v in r.items() if k != 'q_deg'})
try:   # the committed v2 results (spring, no gear) for the before/after tables
    v2 = json.load(open(os.path.join(HERE, 'v2_reference', 'results_torque.json')))
    out['v2_spring_reference'] = {k: dict(straight_level_per_servo_Nm=v['straight_level_per_servo_Nm'], straight_level_max_payload_g=v['straight_level_max_payload_g'],
                                          whole_range_worst_50g=v['whole_range_worst_50g'], reach_holding_50g_mm=v['reach_holding_50g_mm']) for k, v in v2.items() if k.startswith('infill')}
except OSError:
    pass
json.dump(out, open(os.path.join(HERE, 'results_torque.json'), 'w'), indent=1)
