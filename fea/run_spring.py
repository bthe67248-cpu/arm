"""FEA of the spring post (turntable) and fin (elbow cradle) under the pin load.

    python run_spring.py post            -> results/spring_post.json
    python run_spring.py fin <B hole 0..2> [--F 24]   -> results/spring_fin<i>.json

The pin is a rigid patch on the hole walls of both cheeks (steel M3 screw), loaded at the pin centre with F = 24 N (= 1.5 x the 16 N the hole table
allows; the nominal spring peaks at 12.2 N) in the XZ plane. The stress is evaluated for the spring axis at every shoulder angle -15..100 deg (force
direction from the CAD geometry), always at the full magnitude (conservative), sustained limit 10 MPa in the layer plane, 10 x 20/45 across the layers.
The servo reactions on the turntable / cradle are not added (they load other regions); the other fixings are the ones of the usual models."""
import sys, os, json, math, argparse
import numpy as np
import fe, models as MD
from fe import Interface, cyl_sel
from params import *
import parts as P
import spring_mount as SM

RES = os.path.join(fe.HERE, 'results')
ap = argparse.ArgumentParser()
ap.add_argument('which'); ap.add_argument('idx', nargs='?', type=int, default=0)
ap.add_argument('--F', type=float, default=24.0); ap.add_argument('--h', type=float, default=1.5)
ap.add_argument('--fine', type=float, default=1.0, help='element size in the ball around the pin (mm)')
ap.add_argument('--dirs', type=int, default=12, help='number of spring-axis directions evaluated (extremes always included)')
a = ap.parse_args()


def pin_patch(M, body, x, z):
    M.rigid_patch('pin', (x, 0.0, z), [(body, cyl_sel((x, SM.Y_HEAD - 0.5, z), (0, 1, 0), 1.8, -0.05, SM.Y_NUT - SM.Y_HEAD + 1.0))])


def directions(at_post, ib):
    ds = []
    qs = np.unique(np.r_[np.linspace(-15, 100, max(2, a.dirs)).round(1)])
    for q in np.radians(qs):
        v, w = SM.axis_dirs(SPRING_A_HOLES[0], SPRING_B_HOLES[ib], q)
        ds.append(v if at_post else w)
    return ds


if a.which == 'post':
    ax, az = SPRING_A_HOLES[0]; zp = H_SHOULDER + az
    b = MD.body('turntable', h=a.h, refine=[((ax, 0, zp), 12.0, a.fine), ((ax, 0, H_SHOULDER + 6), 12.0, a.fine * 1.4)])
    M = fe.Model('spring_post', [b])
    p0, p1 = TURNTABLE['plate']
    M.rigid_patch('hub', (0, 0, p0), [('turntable', fe.any_sel(cyl_sel((0, 0, p0), (0, 0, 1), 5.75, -0.05, 0.05),
                                                              cyl_sel((0, 0, p0), (0, 0, 1), 4.3, -0.05, TURNTABLE['socket_top'] - p0 + 0.05)))], fix='all')
    pin_patch(M, 'turntable', ax, zp)
    itfs = [Interface('pin', (ax, 0, zp), ['pin'])]
    dirs = sum([directions(True, ib) for ib in range(len(SPRING_B_HOLES))], [])
    tag = 'spring_post'
else:
    ib = a.idx
    bx, bz = SPRING_B_HOLES[ib]
    M, itfs0, masses = MD.pair_link('upper', h=a.h, tag=f'spring_fin{ib}')
    # re-mesh the cradle with a refinement ball at the pin: build the body again with the ball and swap it in
    cb = MD.body('elbow_cradle', h=a.h, refine=[((bx, 0, bz), 16.0, a.fine), ((bx, 0, 14.0), 14.0, a.fine * 1.4)])
    M.bodies['elbow_cradle'] = cb
    # offsets / ranges are computed in the Model constructor: rebuild it with the new body
    bl, br = M.bodies['upper_arm_plate_L'], M.bodies['upper_arm_plate_R']; bs = M.bodies['upper_arm_spacer']
    M2 = fe.Model(f'spring_fin{ib}', [bl, br, bs, cb])
    M2.rigid, M2.ties = [], []
    # recreate the constraints exactly as pair_link does
    frs = P.FR_SH_U; L = L2; sx = SPACER_X0; xe = L + BLOCK_SCREW_X
    for s, bn, fr in ((1, 'upper_arm_plate_L', frs[0]), (-1, 'upper_arm_plate_R', frs[1])):
        MD.horn_patch(M2, 'prox' + ('L' if s > 0 else 'R'), bn, fr, +1, ref=(0, s * PAIR_C, 0), fix='all', thick=YOKE_T)
    for s, bn in ((1, 'upper_arm_plate_L'), (-1, 'upper_arm_plate_R')):
        for xx, mate in ((xe, 'elbow_cradle'), (sx + 5.0, 'upper_arm_spacer')):
            for zz in (5.0, -5.0):
                MD.tie_screw(M2, bn, mate, (xx, s * YOKE_IN, zz), (0, s, 0))
    for s, fr in ((1, P.FR_EL[0]), (-1, P.FR_EL[1])):
        fl = MD.case_patch(M2, '', 'elbow_cradle', fr, +1, WALL_T, None)
        M2.rigid_patch('dist' + ('A' if s > 0 else 'B'), (L, s * PAIR_C, 0), [('elbow_cradle', fe.any_sel(*fl))])
    pin_patch(M2, 'elbow_cradle', bx, bz)
    M = M2
    itfs = [Interface('pin', (bx, 0, bz), ['pin'])]
    dirs = directions(False, ib)
    tag = f'spring_fin{ib}'

cases = fe.unit_cases(M, itfs, {}, accel=False, comps={'pin': [0, 2]})
steps = M.solve(cases, tag=tag)
S = fe.Solved(M, itfs, cases, steps)
worst = {}
for u in dirs:
    F = np.array([u[0], 0.0, u[1]]) * a.F
    v = S.vec({'pin': (F, np.zeros(3))})
    for bn, d in S.metrics(v).items():
        w = worst.setdefault(bn, {})
        for k, val in d.items():
            if isinstance(val, float) and not math.isnan(val):
                w[k] = max(w.get(k, 0.0), val)
            elif not isinstance(val, float):
                w.setdefault(k, val)
out = dict(tag=tag, F_N=a.F, limits_MPa=dict(sustained_inplane=10.0, sustained_across=10.0 * 20 / 45), worst_over_directions=worst,
           h=a.h, note='vm_sm = von Mises smoothed over 1.5 mm; p1 = max in-plane principal; s_n = across-layer normal; *_far excludes elements touching the constraints')
json.dump(out, open(os.path.join(RES, tag + '.json'), 'w'), indent=1)
for bn, d in worst.items():
    print(bn, {k: round(v, 2) for k, v in d.items() if isinstance(v, float) and k in ('vm', 'vm_sm', 'p1', 'p1_sm', 's_in_sm', 's_n_sm', 'vm_far', 'p1_far')})
