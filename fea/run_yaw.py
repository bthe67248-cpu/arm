"""FEA of the yaw in-plane Oldham coupler: python run_yaw.py hub|cross|shaft [--h mm] [--tag t]   (results/yaw_<model>.json)
Cases: dynamic peak of the sim's yaw joint torque (0.356 N m, category 'dynamic', SF >= 1) and the servo stall 1.47 N m ('abuse', SF >= 1.5). Smoothing 0.5 mm."""
import sys, os, json, argparse
import numpy as np
import fe
import yaw_models as YM
from run_shoulder import solve_model, region_metrics, sf_regions, reactions, RES
from params import *

T_DYN = 356.0; T_STALL = 1470.0


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('model'); ap.add_argument('--h', type=float, default=0.8); ap.add_argument('--tag', default=None)
    a = ap.parse_args(); tag = a.tag or f'yawo_{a.model}'
    build = {'hub': YM.hub_model, 'cross': YM.cross_model, 'shaft': YM.shaft_model}[a.model]
    M, itfs, comps, ex = build(h=a.h, tag=tag)
    print(a.model, {n: len(b.tets) for n, b in M.bodies.items()}, flush=True)
    S = solve_model(M, itfs, comps, f'{tag}_h{a.h}', smr=0.5)
    xc = ex['xc']; z0 = COUPLER['z0'] + COUPLER['t']
    regs = {
        'hub': {'teeth': lambda C: C[:, 2] >= z0 + 0.0, 'disc': lambda C: C[:, 2] < z0, 'whole': None},
        'shaft': {'teeth': lambda C: C[:, 2] <= SHAFT['z_bot'], 'flange': lambda C: (C[:, 2] > SHAFT['z_bot']) & (C[:, 2] <= SHAFT['body_top']), 'journal': lambda C: C[:, 2] > SHAFT['body_top'], 'whole': None},
        'cross': {'stubs': lambda C: np.hypot(C[:, 0], C[:, 1]) > YAWO['r'] - 0.01, 'web': lambda C: np.hypot(C[:, 0], C[:, 1]) <= YAWO['r'] - 0.01, 'whole': None}}[a.model]
    res = dict(model=a.model, h=a.h, xc=xc, cases={})
    for cname, T, cat in (('dyn', T_DYN, 'dynamic'), ('stall', T_STALL, 'abuse')):
        f = T / (2 * xc)
        if a.model == 'hub':
            w = {'t1': (np.array([0, -f, 0]), np.zeros(3)), 't2': (np.array([0, f, 0]), np.zeros(3))}
        elif a.model == 'shaft':
            w = {'t1': (np.array([-f, 0, 0]), np.zeros(3)), 't2': (np.array([f, 0, 0]), np.zeros(3))}
        else:
            w = {'g1': (np.array([0, f, 0]), np.zeros(3)), 'g2': (np.array([0, -f, 0]), np.zeros(3)), 'p1': (np.array([f, 0, 0]), np.zeros(3)), 'p2': (np.array([-f, 0, 0]), np.zeros(3))}
        v = S.vec(w)
        e = {}
        for reg, fn in regs.items():
            e[reg] = region_metrics(S, v, fn, fn); e[reg].update(sf_regions(e[reg], cat))
        e['reactions'] = reactions(S, v); e['f_contact_N'] = round(f, 1)
        res['cases'][cname] = e
        print(cname, 'f', round(f, 1), {k: (e[k]['SF'], round(e[k]['s_in_sm'], 1), round(e[k]['s_n_sm'], 1), 'raw', e[k]['SF_raw']) for k in regs}, e['reactions'], flush=True)
    json.dump(res, open(os.path.join(RES, f'yawo_{a.model}.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
