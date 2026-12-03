"""FEA of the v3 shoulder parts: python run_shoulder.py <model> [--tag t] [--h mm] ...   (results/sh_<model>.json)

models: pinion (tooth root, journal, Oldham pocket and channel), pinion_screw (same with the M3x30 clamp), coupler, cheek, plate, turntable.
Load cases: (a) 100 g hold, tooth torque 0.44 N m at the pinion (the hand-calc value, about 2x the sim's 0.22 N m per servo), category 'static'
(10 / 4.4 MPa creep guard); (b) one servo at the supplier stall 1.18 N m, category 'abuse' (45 / 20 MPa, SF >= 1.5).
"""
import sys, os, json, math, time, argparse
import numpy as np
import fe
import shoulder_models as SM
import shoulder as SH
from run_models import sf_of, ALLOW
from fe import stress_metrics
from params import *

Y = SH_Y
RES = os.path.join(fe.HERE, 'results')
T_HOLD = 440.0          # N mm at the pinion (hand-calc value; sim joint torque per side 440 N mm -> 220 N mm at the pinion)
T_STALL = 1180.0        # N mm supplier stall at 6 V
SF_NEED = {'static': 1.0, 'abuse': 1.5}


def region_metrics(S, v, mask_el=None, mask_ip=None, body=None):
    """Smoothed (element, 1.5 mm average) and raw (integration point) maxima over a region given by centroid masks (functions of (n,3) coords)."""
    bn = body or next(iter(S.model.bodies))
    b = S.model.bodies[bn]
    out = {}
    Sm = np.tensordot(np.asarray(v, np.float32), S.Ss, axes=(0, 0)).astype(float)
    ms = S.el_body == bn
    if mask_el is not None:
        ms = ms & mask_el(S.el_cent)
    sm = stress_metrics(Sm[ms], b.layer_n)
    for k in ('vm', 's_in', 's_n', 'tau_n', 'p1'):
        out[k + '_sm'] = float(sm[k].max()) if ms.any() else float('nan')
    Sr = S.stress(v)
    mi = S.body_of_ip == bn
    if mask_ip is not None:
        mi = mi & mask_ip(S.ip_centroid)
    rw = stress_metrics(Sr[mi].astype(float), b.layer_n)
    for k in ('vm', 's_in', 's_n', 'tau_n', 'p1'):
        out[k + '_raw'] = float(rw[k].max()) if mi.any() else float('nan')
    mf = mi & ~S.near_patch                                  # raw, but away from the rigid patches (elements next to a load / clamp patch excluded)
    rf = stress_metrics(Sr[mf].astype(float), b.layer_n) if mf.any() else None
    for k in ('vm', 's_in', 's_n'):
        out[k + '_far'] = float(rf[k].max()) if rf is not None else float('nan')
    # min (most compressive) across-layer stress, smoothed
    out['s_n_min_sm'] = float(sm['s_n'].min()) if ms.any() else float('nan')
    return out


def reactions(S, v):
    """Reaction force on every fixed rigid patch (N), superposed."""
    out = {}
    for r in S.model.rigid:
        if not r['fix']:
            continue
        tot = np.zeros(3); mt = np.zeros(3)
        for k, c in enumerate(v):
            if c == 0: continue
            rf = S.steps[k].get('RF', {})
            if r['ref_id'] in rf: tot += c * np.asarray(rf[r['ref_id']])
            if r['rot_id'] in rf: mt += c * np.asarray(rf[r['rot_id']])
        out[r['name']] = dict(F=[round(float(x), 2) for x in tot], M=[round(float(x), 1) for x in mt])
    return out


def sf_regions(sm, cat):
    """SF from smoothed region maxima with the v2 allowables."""
    ain, an, req = ALLOW[cat]
    return dict(SF_in=round(ain / max(sm['s_in_sm'], 1e-9), 2), SF_n=round(an / max(sm['s_n_sm'], 1e-9), 2),
                SF=round(min(ain / max(sm['s_in_sm'], 1e-9), an / max(sm['s_n_sm'], 1e-9)), 2),
                SF_raw=round(min(ain / max(sm['s_in_raw'], 1e-9), an / max(sm['s_n_raw'], 1e-9)), 2),
                SF_far=round(min(ain / max(sm['s_in_far'], 1e-9), an / max(sm['s_n_far'], 1e-9)), 2) if sm.get('s_in_far') == sm.get('s_in_far') else None, required=req)


# ----------------------------------------------------------------------------- pinion
SMR = 0.5     # mm smoothing radius for the small gear parts (the v2 value 1.5 mm is wider than a tooth)


def solve_model(M, itfs, comps, tag, smr=SMR):
    cases = fe.unit_cases(M, itfs, {}, accel=False, comps=comps)
    steps = M.solve(cases, tag=tag)
    S = fe.Solved(M, itfs, cases, steps)
    if smr != fe.SMOOTH_R:
        S._smoothing(R=smr)
    return S


def pinion_regions(S, v, cat):
    r = lambda C: np.hypot(C[:, 0], C[:, 2])
    ay = lambda C: np.abs(C[:, 1])
    regs = {
        'teeth': lambda C: (r(C) > 10.2) & (ay(C) >= Y['gear_in'] - 0.01) & (ay(C) <= Y['gear_out'] + 0.01),
        'journal_root': lambda C: (ay(C) >= Y['cheek_in'] - 0.6) & (ay(C) <= Y['cheek_in'] + 3.0),
        'journal': lambda C: (ay(C) >= Y['cheek_in'] - 0.6),
        'channel': lambda C: (ay(C) >= SH_OLD['pocket_floor'] - 0.2) & (ay(C) <= SH_OLD['chan_floor'] + 0.2) & (r(C) < 10.2),
        'whole': None}
    out = {}
    for k, f in regs.items():
        e = region_metrics(S, v, f, f)
        e.update(sf_regions(e, cat))
        out[k] = e
    return out


def run_pinion(a):
    sy = +1
    scr = None
    import shoulder as SHD
    if a.screw:
        scr = SHD.screw_patches(sy)
    t0 = time.time()
    res = dict(model='pinion', screw=bool(a.screw), steel=bool(a.steel), h=a.h, hfine=a.hfine, cases={})
    for load, R in (('HPSTC', None), ('tip', SM.contact()['R_load_tip'])):
        if load == 'tip' and not a.tip:
            continue
        M, itfs, comps, ex = SM.pinion_model(sy, R_load=R, h=a.h, tag=f'{a.tag}_{load}', screw=scr, hfine=a.hfine, steel=a.steel)
        print(load, 'R', round(ex['R'], 3), {n: len(b.tets) for n, b in M.bodies.items()}, flush=True)
        S = solve_model(M, itfs, comps, f'{a.tag}_{load}_h{a.h}')
        print('solved', round(M.solve_s, 1), 's', flush=True)
        for cname, T, cat in (('a_hold', T_HOLD, 'static'), ('b_stall', T_STALL, 'abuse')):
            for P_ in ([0.0] if not scr else [0.0, 150.0, 300.0]):
                Fn = T / SM.RB1
                Fv = Fn * ex['n']
                Md = -(ex['pc'][2] * Fv[0] - ex['pc'][0] * Fv[1])          # Oldham torque (about +y) that balances the tooth
                fch = abs(Md) / (2 * ex['zref'])                          # force on each channel wall patch (x direction): +x wall at +z, -x wall at -z for a +y torque
                sg_ = 1.0 if Md > 0 else -1.0
                w = {'tooth': (np.array([Fv[0], 0, Fv[1]]), np.zeros(3)), 'ch1': (np.array([sg_ * fch, 0, 0]), np.zeros(3)), 'ch2': (np.array([-sg_ * fch, 0, 0]), np.zeros(3))}
                if scr:
                    w['head'] = (np.array([0, -sy * P_, 0]), np.zeros(3)); w['nut'] = (np.array([0, sy * P_, 0]), np.zeros(3))
                v = S.vec(w)
                e = pinion_regions(S, v, cat)
                e['reactions'] = reactions(S, v)
                e['Fn_N'] = round(Fn, 1); e['T_Nmm'] = T; e['category'] = cat; e['preload_N'] = P_
                key = f'{cname}_{load}' + (f'_P{int(P_)}' if scr else '')
                res['cases'][key] = e
                t_, j_, jr_, n_ = e['teeth'], e['journal'], e['journal_root'], e['channel']
                print(f'{key}: teeth SF {t_["SF"]} (in {t_["s_in_sm"]:.1f} sm {t_["s_in_raw"]:.1f} raw); journal root SF {jr_["SF"]} (n {jr_["s_n_sm"]:.1f} sm {jr_["s_n_raw"]:.1f} raw); journal SF {j_["SF"]}; channel SF {n_["SF"]}; whole SF {e["whole"]["SF"]} raw {e["whole"]["SF_raw"]}', flush=True)
                if P_ == 0.0:
                    print('   reactions', e['reactions'], flush=True)
    res['total_s'] = round(time.time() - t0, 1)
    json.dump(res, open(os.path.join(RES, f'sh_{a.tag}.json'), 'w'), indent=1)


# ----------------------------------------------------------------------------- cheek
FN_A = T_HOLD / SM.RB1
FN_B = T_STALL / SM.RB1


def run_cheek(a):
    sy = +1
    M, itfs, comps, ex = SM.cheek_model(sy, h=a.h, tag=a.tag, hfine=a.hfine)
    name = 'shoulder_cheek_L'
    print('cheek', {n: len(b.tets) for n, b in M.bodies.items()}, flush=True)
    S = solve_model(M, itfs, comps, f'{a.tag}_h{a.h}', smr=0.8)
    print('solved', round(M.solve_s, 1), flush=True)
    H = H_SHOULDER; xp = SH_PINION_X
    ay = lambda C: np.abs(C[:, 1])
    regs = {
        'pin_root': lambda C: (np.hypot(C[:, 0], C[:, 2] - H) <= 6.6) & (ay(C) <= Y['cheek_in'] + 0.5),
        'pocket_ring': lambda C: (np.hypot(C[:, 0] - xp, C[:, 2] - H) >= 10.9) & (np.hypot(C[:, 0] - xp, C[:, 2] - H) <= 15.0),
        'tongue': lambda C: (C[:, 2] <= SH_BEAM_TOP + 0.3),
        'foot_flange': lambda C: (C[:, 2] >= SH_BEAM_TOP + 0.01) & (C[:, 2] <= SH_BEAM_TOP + SH_FLANGE_T + 0.1) & (ay(C) <= Y['cheek_in'] + 0.1),
        'rear_block': lambda C: (C[:, 0] <= xp - 11.0) & (C[:, 2] >= SH_BEAM_TOP + 0.01) & (ay(C) >= Y['cheek_in'] - 0.1),
        'whole': None}
    res = dict(model='cheek', h=a.h, cases={})
    for cname, Fn, cat, sgns in (('a_hold', FN_A, 'static', (+1,)), ('b_stall', FN_B, 'abuse', (+1, -1))):
        for sg in sgns:
            loads, Fd = SM.cheek_loads(Fn, sg)
            v = S.vec(loads)
            e = {}
            for k, f in regs.items():
                e[k] = region_metrics(S, v, f, f); e[k].update(sf_regions(e[k], cat))
            # deflection: pinion axis (extrapolated to the tooth mid-plane y 41) vs the pin axis (patch reference, y 43.3 -> 41)
            kk = [i for i, c in enumerate(S.cases)]
            def u_of(rn, yy=None):
                tot = np.zeros(3)
                for i, c in enumerate(v):
                    if c: tot += c * SM.disp_at(S, i, rn, yy)
                return tot
            yt = 41.0
            uA, uB = u_of('pA'), u_of('pB')
            yA_, yB_ = ex['yA'], ex['yB']
            u_ax41 = uA + (uA - uB) / (yA_ - yB_) * (yt - yA_)
            u_pin41 = u_of('pin', yt)
            e['defl'] = dict(pinion_axis_at_tooth=[round(float(x), 4) for x in u_ax41], pin_axis_at_tooth=[round(float(x), 4) for x in u_pin41],
                             centre_dist_change_x=round(float(u_pin41[0] - u_ax41[0]), 4), vertical_offset_z=round(float(u_pin41[2] - u_ax41[2]), 4),
                             pinion_axis_tilt_mrad=[round(float(1000 * (uA[i] - uB[i]) / (yA_ - yB_)), 3) for i in (0, 2)],
                             uA=[round(float(x), 4) for x in uA], uB=[round(float(x), 4) for x in uB], upin=[round(float(x), 4) for x in u_of('pin')])
            e['reactions'] = reactions(S, v)
            e['Fn_N'] = round(Fn, 1); e['category'] = cat; e['sgn'] = sg
            # screw tension: overturning about the beam's front edge from the applied z-forces
            Mz = sum(((ex_x - SH_BEAM_X[1]) * Fz) for ex_x, Fz in ((xp, loads['pA'][0][2] + loads['pB'][0][2]), (0.0, loads['pin'][0][2])))
            e['lift_moment_Nmm_about_front_edge'] = round(float(Mz), 0)
            key = f'{cname}_{"+" if sg > 0 else "-"}'
            res['cases'][key] = e
            print(key, {k: (e[k]['SF'], round(e[k]['s_in_sm'], 1), round(e[k]['s_n_sm'], 1), 'raw', e[k]['SF_raw']) for k in regs}, flush=True)
            print('   defl', e['defl']['centre_dist_change_x'], e['defl']['vertical_offset_z'], 'tilt mrad', e['defl']['pinion_axis_tilt_mrad'], 'lift moment', e['lift_moment_Nmm_about_front_edge'], flush=True)
            print('   reactions', e['reactions'], flush=True)
    json.dump(res, open(os.path.join(RES, f'sh_{a.tag}.json'), 'w'), indent=1)


# ----------------------------------------------------------------------------- plate
def run_plate(a):
    sy = +1
    res = dict(model='plate', h=a.h, cases={})
    for k_t in a.teeth:
        M, itfs, comps, ex = SM.plate_model(sy, tooth_k=k_t, h=a.h, hfine=a.hfine, tag=f'{a.tag}_k{k_t}')
        print('plate tooth', k_t, 'Rg', round(ex['Rg'], 3), {n: len(b.tets) for n, b in M.bodies.items()}, flush=True)
        S = solve_model(M, itfs, comps, f'{a.tag}_k{k_t}_h{a.h}', smr=0.6)
        print('solved', round(M.solve_s, 1), flush=True)
        ay = lambda C: np.abs(C[:, 1])
        rr = lambda C: np.hypot(C[:, 0], C[:, 2])
        regs = {
            'teeth': lambda C: (rr(C) > 22.1) & (ay(C) >= Y['gear_in'] - 0.01),
            'tooth_root_band': lambda C: (rr(C) > 21.0) & (ay(C) >= Y['gear_in'] - 0.01),
            'hub_pocket': lambda C: (rr(C) <= 14.5) & (ay(C) >= Y['pl_floor'] - 2),
            'web_sector': lambda C: (rr(C) > 14.5) & (rr(C) <= 22.1) & (ay(C) <= Y['gear_in'] + 0.01) & (C[:, 0] < 5.0),
            'plate_body': lambda C: (C[:, 0] > 5.0) & (ay(C) <= Y['plate_out'] + 0.01),
            'whole': None}
        for cname, Fn, cat in (('a_hold', FN_A, 'static'), ('b_stall', FN_B, 'abuse')):
            Fv = Fn * (-ex['n'])
            pc = ex['pc']
            Mt = pc[2] * Fv[0] - pc[0] * Fv[1]
            Fdz = Mt / L2
            w = {'tooth': (np.array([Fv[0], 0, Fv[1]]), np.zeros(3)), 'dist': (np.array([0, 0, Fdz]), np.zeros(3))}
            # the 'dist' wrench acts at (L2, y, 0): moment about y of a z force at x = L2 is -L2*Fdz, set so that the plate is balanced about the hub
            v = S.vec(w)
            e = {}
            for k, f in regs.items():
                e[k] = region_metrics(S, v, f, f); e[k].update(sf_regions(e[k], cat))
            e['reactions'] = reactions(S, v)
            e['Fn_N'] = round(Fn, 1); e['category'] = cat; e['Fd_N'] = round(float(Fdz), 2)
            key = f'{cname}_k{k_t}'
            res['cases'][key] = e
            print(key, {k: (e[k]['SF'], round(e[k]['s_in_sm'], 1), round(e[k]['s_n_sm'], 1), 'raw', e[k]['SF_raw'], round(e[k]['s_in_raw'], 1)) for k in regs}, flush=True)
            print('   reactions', e['reactions'], flush=True)
    json.dump(res, open(os.path.join(RES, f'sh_{a.tag}.json'), 'w'), indent=1)


# ----------------------------------------------------------------------------- Oldham hub and disc
def _fe_run(model, a, smr):
    return solve_model(*model[:3], f'{a.tag}_h{a.h}', smr=smr)


def run_hub(a):
    M, itfs, comps, ex = SM.hub_model(+1, h=a.h, tag=a.tag)
    print('hub', {n: len(b.tets) for n, b in M.bodies.items()}, flush=True)
    S = solve_model(M, itfs, comps, f'{a.tag}_h{a.h}', smr=0.5)
    print('solved', round(M.solve_s, 1), flush=True)
    res = dict(model='hub', h=a.h, cases={})
    O = SH_OLD
    for cname, T, cat in (('a_hold', T_HOLD, 'static'), ('b_stall', T_STALL, 'abuse')):
        f = T / (2 * ex['xc'])
        # +y torque on the disc: the disc's walls push the +x tongue segment toward +z and the -x segment toward -z (reaction of the hub on the disc is -z at +x ...)
        w = {'t1': (np.array([0, 0, f]), np.zeros(3)), 't2': (np.array([0, 0, -f]), np.zeros(3))}
        v = S.vec(w)
        e = {}
        for reg, fn in (('tongues', lambda C: (np.abs(C[:, 1]) >= Y['cpl_in'] + Y['cpl_t'] - 0.01)), ('root', lambda C: (np.abs(C[:, 1]) >= Y['cpl_in'] + Y['cpl_t'] - 1.0)), ('disc_part', lambda C: np.abs(C[:, 1]) <= Y['cpl_in'] + Y['cpl_t'] + 0.01), ('whole', None)):
            e[reg] = region_metrics(S, v, fn, fn); e[reg].update(sf_regions(e[reg], cat))
        e['reactions'] = reactions(S, v)
        e['f_contact_N'] = round(f, 1)
        res['cases'][cname] = e
        print(cname, 'f', round(f, 1), {k: (e[k]['SF'], round(e[k]['s_in_sm'], 1), round(e[k]['s_n_sm'], 1), 'raw', e[k]['SF_raw']) for k in ('tongues', 'root', 'disc_part', 'whole')}, e['reactions'], flush=True)
    json.dump(res, open(os.path.join(RES, f'sh_{a.tag}.json'), 'w'), indent=1)


def run_disc(a):
    M, itfs, comps, ex = SM.disc_model(+1, h=a.h, tag=a.tag)
    print('disc', {n: len(b.tets) for n, b in M.bodies.items()}, flush=True)
    S = solve_model(M, itfs, comps, f'{a.tag}_h{a.h}', smr=0.5)
    print('solved', round(M.solve_s, 1), flush=True)
    res = dict(model='disc', h=a.h, cases={})
    O = SH_OLD
    for cname, T, cat in (('a_hold', T_HOLD, 'static'), ('b_stall', T_STALL, 'abuse')):
        fg = T / (2 * ex['xc']); fp = T / (2 * ex['zc'])
        w = {'g1': (np.array([0, 0, -fg]), np.zeros(3)), 'g2': (np.array([0, 0, fg]), np.zeros(3)),
             'p1': (np.array([-fp, 0, 0]), np.zeros(3)), 'p2': (np.array([fp, 0, 0]), np.zeros(3))}
        v = S.vec(w)
        e = {}
        for reg, fn in (('hub_tongues', lambda C: np.abs(C[:, 1]) <= O['disc_y'][0] + O['tongue_h'] + 0.01), ('pin_tongues', lambda C: np.abs(C[:, 1]) >= O['disc_y'][1] - 0.01 - O['tongue_h']), ('web', lambda C: (np.abs(C[:, 1]) > O['disc_y'][0] + O['tongue_h'] + 0.01) & (np.abs(C[:, 1]) < O['disc_y'][1] - O['tongue_h'] - 0.01)), ('whole', None)):
            e[reg] = region_metrics(S, v, fn, fn); e[reg].update(sf_regions(e[reg], cat))
        e['reactions'] = reactions(S, v)
        res['cases'][cname] = e
        print(cname, 'fg', round(fg, 1), 'fp', round(fp, 1), {k: (e[k]['SF'], round(e[k]['s_in_sm'], 1), round(e[k]['s_n_sm'], 1), 'raw', e[k]['SF_raw']) for k in ('hub_tongues', 'pin_tongues', 'web', 'whole')}, e['reactions'], flush=True)
    json.dump(res, open(os.path.join(RES, f'sh_{a.tag}.json'), 'w'), indent=1)


# ----------------------------------------------------------------------------- turntable
def run_turntable(a):
    shp = None
    if a.tt:
        kw = {}
        for kv in a.tt.split(','):
            k, v = kv.split('=')
            kw[k] = tuple(float(x) for x in v.split(':')) if ':' in v else (float(v) if k != 'wall_ext' else bool(int(v)))
        import parts as P_
        shp = P_.turntable(**kw)
        print('turntable options', kw, flush=True)
    M, itfs, comps, ex = SM.turntable_model(h=a.h, tag=a.tag, shape=shp, ref=a.ttref)
    print('turntable', {n: len(b.tets) for n, b in M.bodies.items()}, flush=True)
    S = solve_model(M, itfs, comps, f'{a.tag}_h{a.h}', smr=1.5)
    print('solved', round(M.solve_s, 1), flush=True)
    z0 = SH_BEAM_TOP
    res = dict(model='turntable', h=a.h, cases={})
    rows = [('a_hold_both', FN_A, 'static', +1, ('L', 'R')), ('a_hold_L', FN_A, 'static', +1, ('L',)), ('b_stall_L+', FN_B, 'abuse', +1, ('L',)), ('b_stall_L-', FN_B, 'abuse', -1, ('L',))]
    for cname, Fn, cat, sg, sides in rows:
        w = {}
        for sd in sides:
            s_ = 1 if sd == 'L' else -1
            loads, Fd = SM.cheek_loads(Fn, sg)
            yA = s_ * (Y['cheek_in'] + 3.5); yB = s_ * (Y['cheek_in'] + 10.5); yP = s_ * 0.5 * (Y['pl_floor'] + 0.2 + Y['gear_out'])
            R0 = np.array([-62.0, s_ * 50.0, z0])
            Ft = np.zeros(3); Mt = np.zeros(3)
            for key, (F, _), pos in (('pA', loads['pA'], np.array([SH_PINION_X, yA, H_SHOULDER])), ('pB', loads['pB'], np.array([SH_PINION_X, yB, H_SHOULDER])), ('pin', loads['pin'], np.array([0.0, yP, H_SHOULDER]))):
                Ft += F; Mt += np.cross(pos - R0, F)
            w.update(SM.tt_wrench(s_, Ft, Mt))
            # servo case reaction: the Oldham coupling drives the pinion with +T about y (sgn +1) -> the case takes -T
            w['case' + ('A' if s_ > 0 else 'B')] = (np.zeros(3), np.array([0, -sg * Fn * SM.RB1, 0]))
        v = S.vec(w)
        met = S.metrics(v)['turntable']
        ay = lambda C: np.abs(C[:, 1])
        regs = {
            'beam_feet': lambda C: (C[:, 0] <= SH_BEAM_X[1] + 0.5) & (C[:, 2] >= 74.0),
            'beam_base': lambda C: (C[:, 0] <= SH_BEAM_X[1] + 0.5) & (C[:, 2] < 74.0),
            'cradle_walls': lambda C: (C[:, 0] > SH_BEAM_X[1] + 0.5) & (ay(C) >= PAIR_CASE_OUT - 0.1) & (C[:, 2] > 73.0),
            'plate_hub': lambda C: (C[:, 0] > SH_BEAM_X[1] + 0.5) & (C[:, 2] <= 73.1),
            'whole': None}
        e = {}
        for k, f in regs.items():
            e[k] = region_metrics(S, v, f, f); e[k].update(sf_regions(e[k], cat))
        e['reactions'] = reactions(S, v)
        e['raw_far_SF'] = sf_of(S.metrics(v), cat)
        res['cases'][cname] = e
        print(cname, {k: (e[k]['SF'], round(e[k]['s_in_sm'], 1), round(e[k]['s_n_sm'], 1), 'raw', e[k]['SF_raw']) for k in regs}, flush=True)
        print('   whole sf_of', e['raw_far_SF'], flush=True)
    json.dump(res, open(os.path.join(RES, f'sh_{a.tag}.json'), 'w'), indent=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('model'); ap.add_argument('--tag', default=None); ap.add_argument('--h', type=float, default=1.5)
    ap.add_argument('--hfine', type=float, default=0.4)
    ap.add_argument('--screw', action='store_true'); ap.add_argument('--steel', action='store_true'); ap.add_argument('--preload', type=float, default=150.0)
    ap.add_argument('--tip', action='store_true'); ap.add_argument('--ttref', type=float, default=None); ap.add_argument('--tt', default=None); ap.add_argument('--teeth', type=int, nargs='*', default=[15])
    a = ap.parse_args()
    a.tag = a.tag or a.model
    {'pinion': run_pinion, 'cheek': run_cheek, 'plate': run_plate, 'hub': run_hub, 'disc': run_disc, 'turntable': run_turntable}[a.model](a)


if __name__ == '__main__':
    main()
