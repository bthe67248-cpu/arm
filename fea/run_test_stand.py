"""FEA of the servo test stand's lever: strength at the supplier stall torque (SF >= 1.5 on strength, the 'abuse' allowables of run_models.py) and
stiffness at the foot / the 100 mm hole.   python run_test_stand.py [--h 1.2]   ->  results/test_stand_lever.json

Model: the lever alone, in its own frame (axis at the origin).  The horn is a rigid fixed patch under the four M2 screws (the same idea as
horn_coupler_p), the load is a rigid patch at the foot (stall: the scale pushes up) or at the 100 mm hole (a hanging mass pulls down).
Orthotropic PLA from fe.py, layers normal to the lever plane (it prints flat).  Numbers are smoothed over 1.5 mm like the other parts."""
import sys, os, json, math, argparse
import numpy as np
import fe
from fe import Body, Model, Interface, cyl_sel, any_sel
import params as PR
from params import *
import test_stand as TS

S_ = STAND
ALLOW = dict(abuse=(45.0, 20.0, 1.5), static=(10.0, 10.0 * 20 / 45, 1.0))      # same as run_models.ALLOW


def build_model(h=1.2):
    shp = TS.lever_local()
    layer_n = np.asarray(TS.PRINT_ROT['stand_lever'][0])[2, :]
    b = Body('lever', shp, layer_n=layer_n, h=h, hmin=0.4, mass_g=9.0)
    M = Model('test_stand_lever', [b])
    y0 = HORN_FACE
    pts = [(SERVO['horn_r'] * math.cos(math.radians(a)), y0, SERVO['horn_r'] * math.sin(math.radians(a))) for a in (0, 90, 180, 270)]
    M.rigid_patch('horn', (0, y0, 0), [('lever', any_sel(*[cyl_sel(p, (0, 1, 0), 2.6, -0.05, 1e9) for p in pts]))], fix='all')
    xf, zf = S_['FOOT_R'], -S_['FOOT_D']
    ym = y0 + S_['LEVER_T'] / 2

    def foot(P):
        return (np.abs(P[:, 0] - xf) < 3.0) & (P[:, 2] < zf + 1.2)

    def hole(P):
        return (np.hypot(P[:, 0] - S_['LEVER_HOLES'][-1], P[:, 2]) < S_['LEVER_HOLE_D'] / 2 + 0.2) & (P[:, 2] > -0.3) & (np.abs(P[:, 1] - ym) < 3)
    M.rigid_patch('foot', (xf, ym, zf), [('lever', foot)])
    M.rigid_patch('hole', (S_['LEVER_HOLES'][-1], ym, 0), [('lever', hole)])
    itfs = [Interface('foot', (xf, ym, zf), ['foot']), Interface('hole', (S_['LEVER_HOLES'][-1], ym, 0), ['hole'])]
    return M, itfs, dict(foot=[2], hole=[2]), (xf, ym, zf)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--h', type=float, default=1.2)
    a = ap.parse_args()
    M, itfs, comps, pf = build_model(a.h)
    print('tets', {n: len(b.tets) for n, b in M.bodies.items()}, flush=True)
    cases = fe.unit_cases(M, itfs, {}, accel=False, comps=comps)
    steps = M.solve(cases, tag=f'test_stand_lever_h{a.h}')
    S = fe.Solved(M, itfs, cases, steps)
    S._smoothing(R=fe.SMOOTH_R)
    res = dict(model='test_stand_lever', h=a.h, mass_fe_g=round(M.bodies['lever'].mass_fe_g(), 2), cases={})
    sup = 1180.0       # N mm: the supplier's stall torque at 6 V
    for name, itf, F, cat, note in (('stall_1.18Nm_foot', 'foot', sup / S_['FOOT_R'], 'abuse', 'scale pushes up on the foot, x = 100 mm (the stall torque as a force)'),
                                    ('hang_1kg_100mm', 'hole', 9.81, 'static', '1 kg hanging from the 100 mm hole (sustained load, the 10 MPa creep limit)'),
                                    ('stall_1.47Nm_foot_7.4V', 'foot', 1470.0 / S_['FOOT_R'], 'abuse', 'the servo at 7.4 V (supplier stall 1.47 N m)')):
        v = S.vec({itf: (np.array([0, 0, F]), np.zeros(3))})
        m = S.metrics(v)['lever']
        ain, an, req = ALLOW[cat]
        C = S.compliance(itf)
        defl = abs(C[2, 2]) * F
        res['cases'][name] = dict(note=note, F_N=round(F, 2), s_in_raw=round(m['s_in'], 2), s_in_far=round(m['s_in_far'], 2), s_in_sm=round(m['s_in_sm'], 2),
                                  s_n_sm=round(m['s_n_sm'], 2), vm_sm_at=m['vm_sm_at'],
                                  SF_in_sm=round(ain / max(m['s_in_sm'], 1e-9), 2), SF_n_sm=round(an / max(m['s_n_sm'], 1e-9), 2),
                                  SF_in_raw=round(ain / max(m['s_in'], 1e-9), 2), required=req, allowable_in_MPa=ain, allowable_n_MPa=round(an, 1),
                                  deflection_mm=round(defl, 3), flex_mm_per_N=round(abs(C[2, 2]), 4), rot_deg_per_Nmm=round(abs(C[4, 2]) * 180 / math.pi, 6))
        print(name, res['cases'][name], flush=True)
    os.makedirs(os.path.join(fe.HERE, 'results'), exist_ok=True)
    json.dump(res, open(os.path.join(fe.HERE, 'results', 'test_stand_lever.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
