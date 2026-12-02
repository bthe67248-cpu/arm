"""Before -> after of the built-in shoulder spring: writes results_spring.json.
before = the committed results_*.json of the base commit (no spring) for torque, tipping, grasp; for motion also the same model with the spring switched off
(servo.set_spring(m, False)) so the mass of the post/fin/spring is in both.  Run after check_torque / check_tipping / grasp_cube / check_motion."""
import json, os, subprocess, sys
import numpy as np
import check_motion as CM
import servo as S
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))


def head(f):
    return json.loads(subprocess.check_output(['git', 'show', 'HEAD:sim/' + f], cwd=HERE))


def cur(f):
    return json.load(open(os.path.join(HERE, f)))


out = {'note': 'before = base commit results (no spring); after = current default model (spring part of every model, params.SPRING)'}
# ---- torque
t0, t1 = head('results_torque.json'), cur('results_torque.json')
tq = {}
for inf in ('infill_50', 'infill_30'):
    a, b = t0[inf], t1[inf]
    r = {'straight_level_per_servo_Nm': {'before': a['straight_level_per_servo_Nm'], 'after': b['straight_level_per_servo_Nm']},
         'straight_level_max_payload_g': {'before': a['straight_level_max_payload_g'], 'after': b['straight_level_max_payload_g']},
         'whole_range_worst_50g': {'before': a['whole_range_worst_50g'], 'after': b['whole_range_worst_50g']}}
    pick = {}
    for ta, tb in zip(a['table_picking'], b['table_picking']):
        if ta.get('max_payload_g_rated7V4') is None:
            continue
        if ta['tcp_height_mm'] == 25 and ta['reach_mm'] in (100, 160, 200, 260, 320):
            pick[f"z25_r{ta['reach_mm']}"] = {k: [ta[k], tb[k]] for k in ('max_payload_g_rated6V', 'max_payload_g_rated7V4') if k in ta}
    r['table_picks_max_payload_g_before_after'] = pick
    tq[inf] = r
out['torque'] = tq
# ---- tipping / grasp
p0, p1 = head('results_tipping.json'), cur('results_tipping.json')
out['tipping'] = {inf: {'static_50g_margin_mm': [p0[inf]['static_50g']['margin_mm'], p1[inf]['static_50g']['margin_mm']],
                        'keys': [k for k in p1[inf]]} for inf in ('infill_50', 'infill_30')}
g0, g1 = head('results_grasp.json'), cur('results_grasp.json')
keep = ('cube_lifted_mm', 'cube_slip_in_gripper_mm', 'peak_grip_N', 'cube_tilt_while_carried_deg')
out['grasp'] = {k: {kk: [g0[k].get(kk), g1[k].get(kk)] for kk in keep if kk in g1[k]} for k in g1 if isinstance(g1[k], dict) and 'cube_lifted_mm' in g1[k]}
# ---- motion, spring on / off, 6 V and 7.2 V
orig = CM.load
CM.lowest_point_mm = CM.lowest_point_mm


def seg_time(T):
    wp = CM.waypoints(); t = 0.0
    for i in range(1, len(wp)):
        TT = T if np.max(np.abs(wp[i][1] - wp[i - 1][1])) > 1e-6 else 0.3
        t += int((TT + 0.25) / 0.0005) * 0.0005
    return t


mo = []
for V in (6.0, 7.2):
    CM.V = V
    for T in (1.2, 0.8, 0.5):
        row = dict(V=V, segment_s=T)
        for mode in ('no_spring', 'spring'):
            CM.load = (lambda *a, **k: S.load(*a, spring=False, **{kk: vv for kk, vv in k.items() if kk != 'contact'})) if mode == 'no_spring' else orig
            s = CM.run(T)
            row[mode] = dict(mean_A=round(s['mean_I'], 2), peak_A=round(s['peak_I'], 2), energy_J=round(V * s['mean_I'] * seg_time(T), 1),
                             shoulder_peak_Nm=round(float(s['peak_tau'][1]), 3), elbow_peak_Nm=round(float(s['peak_tau'][3]), 3),
                             max_track_err_deg=[round(float(x), 1) for x in s['max_track_err_deg']],
                             lowest_part_mm=round(float(s['lowest_part_mm']), 1))
        mo.append(row)
        print(row, flush=True)
CM.V = 6.0
CM.load = orig
out['motion_supply_limit_A'] = 5.0
out['motion'] = mo
json.dump(out, open(os.path.join(HERE, 'results_spring.json'), 'w'), indent=1, default=float)
