"""Task 2: shoulder extension-spring counterbalance, evaluated in MuJoCo (spatial tendon) over the whole shoulder x elbow x wrist grid.
usage: python study_counterbalance.py [design ...]   -> results_counterbalance.json"""
import json, math, sys, os
import numpy as np
from spring_phys import *
import relief_lib as RL
from relief_lib import Arm, NS, LIM_6V, LIM_72V, LIM_74V

# --- candidate designs.  A: pin on the turntable post (x, z from the shoulder axis, mm); B: pin on the upper-arm tab (arm frame, mm)
# spring: k N/mm, F0 N, Lf = free length inside the hooks (mm), PIN = 3 mm pins -> pin-to-pin length at zero extension = Lf + 3
DESIGNS = {
    # recommended: pin post behind the shoulder, fin on the elbow-cradle rear block; wire 0.9, OD 15, Lf 42 (k 0.13 N/mm, F0 2.1 N)
    'F1_recommended': dict(A=(-24.8, 36.0), B=(84.0, 35.0), k=0.13, F0=2.1, Lf=42.0, wire=0.9, OD=15.0, tab_g=3.0),
    # weaker (about 10 N peak): less stress and radial load, less margin
    'F2_weak': dict(A=(-22.5, 37.3), B=(84.0, 35.0), k=0.115, F0=2.2, Lf=44.0, wire=0.9, OD=15.0, tab_g=3.0),
    # long lever (pin tab 45 mm above the elbow axis at x 100, post at -30, 43): same margin with 12.5 N, needs a gantry over the elbow servos
    'F3_long_lever': dict(A=(-30.0, 43.0), B=(100.0, 45.0), k=0.116, F0=2.8, Lf=53.0, wire=1.0, OD=16.0, tab_g=4.0),
    # stronger (about 14 N peak)
    'F4_strong': dict(A=(-25.5, 34.0), B=(84.0, 35.0), k=0.15, F0=2.4, Lf=43.0, wire=1.0, OD=15.0, tab_g=3.0),
}


def spring_mass_g(wire, OD, Lf, k):
    D = OD - wire
    Na = max(Lf - 1.8 * D, 5) / wire - 1
    return math.pi * D * Na * math.pi / 4 * wire ** 2 * 7.85e-3 + 0.4


def build_arm(dsg, payload=0.0):
    spring = dict(A=dsg['A'], B=dsg['B'], k=dsg['k'], F_base=dsg['F0'] - dsg['k'] * (dsg['Lf'] + PIN))
    ms = spring_mass_g(dsg['wire'], dsg['OD'], dsg['Lf'], dsg['k'])
    extra = [('upper', dsg['tab_g'] + 0.5 * ms, dsg['B'][0], dsg['B'][1] * 0.6), ('yaw', 0.5 * ms, 0, 0)]     # tab COM about 60 % of the way up to the pin
    return Arm(spring, payload, extra_mass=extra), spring, ms


def stress_report(dsg, F, L):
    sp = spring_props(dsg['wire'], dsg['OD'], max(dsg['Lf'] - 1.8 * (dsg['OD'] - dsg['wire']), 5))
    Lmin = dsg['Lf'] + PIN
    return dict(k_theory_N_per_mm=round(sp['k'], 3), F0_typ_N=round(sp['F0typ'], 2), Fmax_N=round(float(F.max()), 2), Fmin_N=round(float(F.min()), 2),
                L_pin_min_mm=round(float(L.min()), 1), L_pin_max_mm=round(float(L.max()), 1), zero_ext_pin_length_mm=Lmin,
                extension_max_mm=round(float(L.max() - Lmin), 1), extension_over_free_length=round(float((L.max() - Lmin) / dsg['Lf']), 2),
                body_stress_MPa=round(float(F.max() * sp['tau_per_N']), 0), body_stress_pct_UTS=round(float(100 * F.max() * sp['tau_per_N'] / sp['uts']), 0),
                hook_stress_MPa=round(float(F.max() * sp['hook_per_N']), 0), hook_stress_pct_UTS=round(float(100 * F.max() * sp['hook_per_N'] / sp['uts']), 0),
                C=round(sp['C'], 1), active_coils=round(sp['Na'], 1), body_len_mm=round(sp['Lb'], 1), uts_MPa=round(sp['uts'], 0))


def capacity(arm, q, lims):
    """max payload (g) for per-servo limits, joint order sh, el, wr (limits may differ per joint: pair trim). Returns (g, limiting joint)."""
    arm.set_payload(0.0); g0 = arm.per_servo(q)[1:4]
    arm.set_payload(0.1); g1 = arm.per_servo(q)[1:4]
    sl = (g1 - g0) / 100.0                                     # N m per g
    best, who = 2000.0, '-'
    for k, nm in enumerate(('shoulder', 'elbow', 'wrist')):
        lim = lims[k]
        if abs(g0[k]) > lim:
            return 0, nm
        for sgn in (1, -1):
            if abs(sl[k]) < 1e-9: continue
            mm = (sgn * lim - g0[k]) / sl[k]
            if mm > 0 and mm < best: best, who = mm, nm
    arm.set_payload(0.0)
    return int(round(best)), who


def eval_design(name, dsg, env, picks):
    arm, spring, ms = build_arm(dsg)
    base = Arm(None)
    out = dict(name=name, design={k: v for k, v in dsg.items()}, spring_mass_g=round(ms, 1), tab_mass_g=dsg['tab_g'])
    # --- analytic vs MuJoCo check at 9 poses
    chk = []
    for q2 in (-15, 0, 30, 60, 100):
        q = [0, math.radians(q2), math.radians(-40), math.radians(10), 0, 0]
        arm.set_payload(0.0); base.set_payload(0.0)
        tau_mj = base.tau(q)[1] - arm.tau(q)[1]
        # arm has extra masses, so compare the spring part alone: subtract mass effect by a spring-free copy with the same masses
        chk.append((q2, round(tau_mj, 4)))
    # spring-free copy with identical added masses (to isolate the spring torque)
    nospr = Arm(None, 0.0, extra_mass=[('upper', dsg['tab_g'] + 0.5 * ms, dsg['B'][0], dsg['B'][1] * 0.6)])
    err = 0
    for q2 in np.radians(np.arange(-15, 101, 5)):
        q = [0, q2, math.radians(-40), math.radians(10), 0, 0]
        tau_mj = nospr.tau(q)[1] - arm.tau(q)[1]
        tau_an = spring_eval(dsg['A'], dsg['B'], spring['k'], spring['F_base'], np.array([q2]))[0][0]
        err = max(err, abs(tau_mj - tau_an))
    out['analytic_vs_mujoco_max_err_Nm'] = round(err, 6)
    # --- grid
    Gs = np.stack([arm.grid(p)[..., :] for p in PAYLOADS])        # [3, q2, q3, q4, 4]
    Gb = env.G
    ok = env.ok
    res = {}
    for pi, p in enumerate(PAYLOADS):
        r = {}
        for nm, msk in (('feasible', ok), ('whole_range', np.ones_like(ok))):
            sb = Gb[pi, ..., 1][msk]; ss = Gs[pi, ..., 1][msk]
            ib = np.argmax(np.abs(Gb[pi, ..., 1]) * msk); is_ = np.argmax(np.abs(Gs[pi, ..., 1]) * msk)
            ub = np.unravel_index(ib, ok.shape); us = np.unravel_index(is_, ok.shape)
            diff = np.abs(Gs[pi, ..., 1]) - np.abs(Gb[pi, ..., 1])
            idw = np.argmax(np.where(msk, diff, -9)); uw = np.unravel_index(idw, ok.shape)
            r[nm] = dict(worst_before_Nm=round(float(np.abs(sb).max()), 3), worst_before_pose_deg=[round(math.degrees(v)) for v in (Q2[ub[0]], Q3[ub[1]], Q4[ub[2]])],
                         worst_after_Nm=round(float(np.abs(ss).max()), 3), worst_after_pose_deg=[round(math.degrees(v)) for v in (Q2[us[0]], Q3[us[1]], Q4[us[2]])],
                         worst_after_signed=round(float(ss[np.argmax(np.abs(ss))]), 3),
                         most_negative_after_Nm=round(float(ss.min()), 3), most_negative_pose_deg=[round(math.degrees(v)) for v in (Q2[np.unravel_index(np.argmin(np.where(msk, Gs[pi, ..., 1], 9)), ok.shape)[0]], Q3[np.unravel_index(np.argmin(np.where(msk, Gs[pi, ..., 1], 9)), ok.shape)[1]], Q4[np.unravel_index(np.argmin(np.where(msk, Gs[pi, ..., 1], 9)), ok.shape)[2]])],
                         most_negative_before_Nm=round(float(sb.min()), 3),
                         max_increase_of_abs_demand_Nm=round(float(np.where(msk, diff, -9).max()), 3), max_increase_pose_deg=[round(math.degrees(v)) for v in (Q2[uw[0]], Q3[uw[1]], Q4[uw[2]])],
                         pct_poses_worse=round(float(100 * (diff[msk] > 0.002).mean()), 1),
                         pct_poses_over_limit_7V4_before=round(float(100 * (np.abs(sb) > LIM_74V).mean()), 1), pct_poses_over_limit_7V4_after=round(float(100 * (np.abs(ss) > LIM_74V).mean()), 1),
                         pct_poses_over_limit_6V_before=round(float(100 * (np.abs(sb) > LIM_6V).mean()), 1), pct_poses_over_limit_6V_after=round(float(100 * (np.abs(ss) > LIM_6V).mean()), 1))
        res[f'{int(p*1000)}g'] = r
    out['grid'] = res
    # elbow and wrist: unchanged by the shoulder spring except the added tab mass (upper arm: acts on shoulder only) -> identical
    out['elbow_wrist_change_Nm'] = round(float(np.abs(Gs[..., 2:4] - Gb[..., 2:4]).max()), 5)
    # --- per-q2 band (feasible) of demand before/after (50 g): for the report figure
    band = []
    for i, a in enumerate(Q2):
        o = ok[i]
        if not o.any(): continue
        band.append(dict(q2=int(round(math.degrees(a))),
                         before=[round(float(Gb[pi, i, :, :, 1][o].min()), 3) for pi in (0,)] + [round(float(Gb[pi, i, :, :, 1][o].max()), 3) for pi in (2,)],
                         after=[round(float(Gs[0, i, :, :, 1][o].min()), 3), round(float(Gs[2, i, :, :, 1][o].max()), 3)]))
    out['band_q2_empty_min__100g_max'] = band
    # --- spring state / radial load over feasible poses (spring depends on q2 only)
    tau_s, L, F, Fv, Bw = spring_eval(dsg['A'], dsg['B'], spring['k'], spring['F_base'])
    out['spring'] = stress_report(dsg, F, L)
    out['spring_torque_total_Nm_by_q2'] = {int(round(math.degrees(a))): round(float(t), 3) for a, t in zip(Q2, tau_s) if int(round(math.degrees(a))) % 15 == 0 or int(round(math.degrees(a))) in (-15, 100)}
    # radial load on both shoulder shafts (total) over the feasible grid
    rad = {}
    Mtot = {}
    for pi, p in enumerate(PAYLOADS):
        arm.set_payload(p)
        b = arm.bodies; Mtot[pi] = sum(arm.m.body_mass[x] for x in b)
    for pi, p in enumerate(PAYLOADS):
        Wt = Mtot[pi] * G
        # base arm weight: without the added masses (baseline model)
        base.set_payload(p); Wb = sum(base.m.body_mass[x] for x in base.bodies) * G
        Fj_s = np.hypot(-Fv[:, 0], Wt - Fv[:, 1])            # per q2
        okq = ok.any(axis=(1, 2))
        rad[f'{int(p*1000)}g'] = dict(without_spring_total_N=round(Wb, 2), with_spring_max_total_N=round(float(Fj_s[okq].max()), 2),
                                      with_spring_at_q2_0_total_N=round(float(Fj_s[3]), 2), with_spring_max_per_shaft_N=round(float(Fj_s[okq].max() / 2), 2),
                                      without_spring_per_shaft_N=round(Wb / 2, 2), q2_of_max=int(round(math.degrees(Q2[np.argmax(np.where(okq, Fj_s, 0))]))))
    out['shoulder_shaft_radial_load'] = rad
    # --- capacity: straight out, level at 320 mm, table picks
    lims = {'6V': LIM_6V, '7.2V': LIM_72V, '7.4V': LIM_74V}
    trim = RL_trim = 0.0123
    cap = {}
    poses = [('straight_out_0_0_0 (TCP 335 mm)', [0, 0, 0, 0, 0, 0])]
    q320, ok320, _ = ik_planar(0.320, 0.0, 0.0865, 0.0)
    if ok320: poses.append(('level_320mm_pitch0', list(q320)))
    for nm, qd in picks:
        if nm in ('z25_r320', 'z25_r300', 'z25_r260', 'z25_r240', 'z25_r200', 'z25_r160', 'z60_r320', 'z25_r120', 'z25_r80'):
            poses.append((nm, [0] + [math.radians(v) for v in qd[1:]] + [0, 0]))
    for nm, q in poses:
        row = {}
        for vk, lim in lims.items():
            for tr in (0, 1):
                l3 = [lim - trim * tr, lim - trim * tr, lim]
                cb, wb = capacity(base, q, l3); ca, wa = capacity(arm, q, l3)
                row[f'{vk}{"_trim2" if tr else ""}'] = dict(before_g=cb, before_limited_by=wb, after_g=ca, after_limited_by=wa)
        cap[nm] = row
    out['capacity'] = cap
    arm.set_payload(0.0)
    return out


if __name__ == '__main__':
    env = Env()
    picks = RL.pick_points()
    names = sys.argv[1:] or list(DESIGNS)
    results = {}
    for n in names:
        r = eval_design(n, DESIGNS[n], env, picks)
        results[n] = r
        g = r['grid']
        print(n, 'check err', r['analytic_vs_mujoco_max_err_Nm'], r['spring']['Fmax_N'], 'W feasible', [g[k]['feasible']['worst_after_Nm'] for k in g], 'before', [g[k]['feasible']['worst_before_Nm'] for k in g])
        print('  capacity straight 7V4', r['capacity']['straight_out_0_0_0 (TCP 335 mm)']['7.4V'], ' 6V', r['capacity']['straight_out_0_0_0 (TCP 335 mm)']['6V'])
        print('  radial', r['shoulder_shaft_radial_load'])
        print('  stress', r['spring'])
    json.dump(results, open(os.path.join(RL.HERE, 'results_counterbalance.json'), 'w'), indent=1)
