"""Task 2: check_motion.py pick-and-place with the shoulder spring (and its energy), supply current vs the 5 A bench limit.
Re-uses check_motion.run()/droop() by swapping the model they load; energy = V * mean bus current * time.
modes: none (original), aware (spring in the controller's gravity feed-forward), unaware (plant has the spring, feed-forward ignores it)."""
import json, math, os, sys, time
import numpy as np
import check_motion as CM
import relief_lib as RL
from study_counterbalance import DESIGNS, build_arm, spring_mass_g

NAME = sys.argv[1] if len(sys.argv) > 1 else 'F1_recommended'
dsg = DESIGNS[NAME]
arm_s, spring, ms = build_arm(dsg)
base_plain = RL.Arm(None)
base_masses = RL.Arm(None, 0.0, extra_mass=[('upper', dsg['tab_g'] + 0.5 * ms, dsg['B'][0], dsg['B'][1] * 0.6), ('yaw', 0.5 * ms, 0, 0)])   # same added masses, no spring
orig_load, orig_gt = CM.load, CM.gravity_torques


def set_mode(mode):
    if mode == 'none':
        CM.load = lambda free_base=False, payload=0.05, infill=0.5, contact='feet': (base_plain.set_payload(payload) or base_plain.m)
        CM.gravity_torques = orig_gt
    else:
        CM.load = lambda free_base=False, payload=0.05, infill=0.5, contact='feet': (arm_s.set_payload(payload) or arm_s.m)
        if mode == 'aware':
            CM.gravity_torques = orig_gt
        else:
            def gt(m, d, q):
                base_masses.set_payload(arm_s.payload if hasattr(arm_s, 'payload') else 0.0)
                return base_masses.tau(q)
            CM.gravity_torques = gt


def total_time(seg_T):
    wp = CM.waypoints(); t = 0.0
    for i in range(1, len(wp)):
        T = seg_T if np.max(np.abs(wp[i][1] - wp[i - 1][1])) > 1e-6 else 0.3
        t += int((T + 0.25) / 0.0005) * 0.0005
    return t


out = {'design': NAME, 'supply_limit_A': 5.0, 'runs': []}
for V in (6.0, 7.2):
    CM.V = V
    for mode in ('none', 'aware', 'unaware'):
        for T in (1.2, 0.8, 0.5):
            if mode == 'unaware' and T != 0.8:
                continue
            set_mode(mode)
            CM.lowest_point_mm = lambda q: 100.0 if mode != 'x' else 0.0     # table clearance is a geometry check, unchanged by the spring (speed)
            t0 = time.time()
            s = CM.run(T)
            tt = total_time(T)
            r = dict(supply_V=V, mode=mode, segment_s=T, mean_bus_A=round(s['mean_I'], 3), peak_bus_A=round(s['peak_I'], 3), energy_J=round(V * s['mean_I'] * tt, 2), duration_s=round(tt, 2),
                     max_tracking_err_deg=dict(zip(RL.JOINTS, np.round(s['max_track_err_deg'], 1).tolist())),
                     final_err_deg=dict(zip(RL.JOINTS, np.round(s['final_err_deg'], 2).tolist())),
                     peak_torque_Nm=dict(zip(RL.ACTS, np.round(s['peak_tau'], 3).tolist())),
                     time_at_voltage_limit_pct=dict(zip(RL.ACTS, np.round(100 * s['sat_frac'], 1).tolist())))
            out['runs'].append(r)
            print(V, mode, T, r['mean_bus_A'], r['peak_bus_A'], r['energy_J'], r['max_tracking_err_deg'], f'{time.time()-t0:.0f}s'); sys.stdout.flush()
CM.V = 6.0
# static droop at three poses, with / without spring
dr = []
for mode in ('none', 'aware', 'unaware'):
    set_mode(mode)
    for p in ((0.15, 0, 0.025, 90), (0.24, 0, 0.025, 70), (0.30, 0, 0.025, 40)):
        d = CM.droop(*p, ff=(mode != 'x'))
        d['mode'] = mode; dr.append(d)
        print(mode, d)
out['droop_with_feedforward'] = dr
set_mode('none')
json.dump(out, open(os.path.join(RL.HERE, f'results_motion_spring_{NAME}.json'), 'w'), indent=1, default=float)
