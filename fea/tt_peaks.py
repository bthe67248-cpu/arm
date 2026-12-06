"""Peak locations and utilisation maps of the turntable shoulder cases: python tt_peaks.py <tag> <h>  (uses the cached solve of run_shoulder.py turntable)"""
import sys, numpy as np
import fe, shoulder_models as SM, run_shoulder as RS
from run_models import ALLOW
from fe import stress_metrics
from params import *
tag, h = sys.argv[1], float(sys.argv[2])
shp=None
if len(sys.argv)>3:
    kw={}
    for kv in sys.argv[3].split(','):
        k,v=kv.split('=')
        kw[k]=tuple(float(x) for x in v.split(':')) if ':' in v else (float(v) if k!='wall_ext' else bool(int(v)))
    import parts as P_
    shp=P_.turntable(**kw)
M, itfs, comps, ex = SM.turntable_model(h=h, tag=tag, shape=shp)
S = RS.solve_model(M, itfs, comps, f'{tag}_h{h}', smr=1.5)
print('solve cached' if M.solve_s == 0 else 'RE-SOLVED')
b = M.bodies['turntable']
cases = [('a_hold_both', RS.FN_A, 'static', +1, ('L', 'R')), ('a_hold_L', RS.FN_A, 'static', +1, ('L',)), ('b_stall_L+', RS.FN_B, 'abuse', +1, ('L',)), ('b_stall_L-', RS.FN_B, 'abuse', -1, ('L',))]
for cname, Fn, cat, sg, sides in cases:
    w = {}
    try:
        w = {}
        for sd in sides:
            s_ = 1 if sd == 'L' else -1
            loads, Fd = SM.cheek_loads(Fn, sg)
            yA = s_ * (SM.Y['cheek_in'] + 3.5); yB = s_ * (SM.Y['cheek_in'] + 10.5); yP = s_ * 0.5 * (SM.Y['pl_floor'] + 0.2 + SM.Y['gear_out'])
            R0 = np.array([-62.0, s_ * 50.0, SH_BEAM_TOP])
            Ft = np.zeros(3); Mt = np.zeros(3)
            for key, pos in (('pA', np.array([SH_PINION_X, yA, H_SHOULDER])), ('pB', np.array([SH_PINION_X, yB, H_SHOULDER])), ('pin', np.array([0.0, yP, H_SHOULDER]))):
                F = loads[key][0]; Ft += F; Mt += np.cross(pos - R0, F)
            w.update(SM.tt_wrench(s_, Ft, Mt))
            w['case' + ('A' if s_ > 0 else 'B')] = (np.zeros(3), np.array([0, -sg * Fn * SM.RB1, 0]))
        v = S.vec(w)
    except KeyError as e:
        print(cname, 'skip', e); continue
    ain, an, req = ALLOW[cat]
    Sm = np.tensordot(np.asarray(v, np.float32), S.Ss, axes=(0, 0)).astype(float)
    ms = S.el_body == 'turntable'
    sm = stress_metrics(Sm[ms], b.layer_n)
    util = np.maximum(sm['s_in'] / ain, sm['s_n'] / an)
    C = S.el_cent[ms]
    o = np.argsort(-util)[:400]
    print(f'== {cname}: SF_sm {1/util.max():.2f}')
    # cluster peaks by 6 mm grid
    seen = []
    for i in o:
        c = C[i]
        if any(np.linalg.norm(c - s) < 8 for s in seen): continue
        seen.append(c)
        kind = 'IN' if sm['s_in'][i] / ain > sm['s_n'][i] / an else 'ACROSS'
        print(f'   at {np.round(c,1)} util {util[i]:.2f} (SF {1/util[i]:.2f}) s_in {sm["s_in"][i]:.1f} s_n {sm["s_n"][i]:.1f} {kind}')
        if len(seen) >= 6: break
    np.savez(f'/home/user/scratch/{tag}_{cname}.npz', C=C, util=util, s_in=sm['s_in'], s_n=sm['s_n'])
