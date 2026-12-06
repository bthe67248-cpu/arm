"""Stress / utilisation maps: python plots.py <model> [--h 2.0] ; writes results/map_<model>.png"""
import sys, os, json, argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import fe, models, run_models as RM
from fe import stress_metrics


def case_vectors(spec, S):
    out = {}
    w0, sp0 = spec.static(RM.LIB_STATIC)
    out['static'] = ('static', S.vec(w0, sp0))
    best = None
    for (li, t) in RM.candidates(spec, S):
        w, sp = spec.static(RM.LIB_DYN[li], t); v = S.vec(w, sp)
        vm = np.abs(np.tensordot(v.astype(np.float32), S.Ss, axes=(0, 0))).max()
        if best is None or vm > best[0]: best = (vm, v)
    out['dynamic'] = ('dynamic', best[1])
    for (nm, wd, sg) in spec.abuse_cases():
        ww = dict(w0)
        for k, wv in wd.items(): ww[k] = RM.add(ww[k], wv) if k in ww else wv
        out['c_' + nm] = ('abuse', S.vec(ww, sp0))
    pcs = spec.push_cases() if hasattr(spec, 'push_cases') else [('push', spec.push_wrenches())]
    for nm, wq in pcs:
        ww = dict(w0)
        for k, wv in wq.items(): ww[k] = RM.add(ww[k], wv) if k in ww else wv
        out[nm] = ('push', S.vec(ww, sp0))
    return out


def utilisation(S, cv, smooth=True):
    """per element: max over cases of in-plane principal / allowable (and across-layer), 1.0 = at the allowable (abuse: at strength/1.5)."""
    nel = S.Se.shape[1]
    util = np.zeros(nel)
    for nm, (cat, v) in cv.items():
        ain, an, req = RM.ALLOW[cat]
        T = np.tensordot(np.asarray(v, np.float32), S.Ss if smooth else S.Se, axes=(0, 0)).astype(float)
        for bn, b in S.model.bodies.items():
            m = S.el_body == bn
            sm = stress_metrics(T[m], b.layer_n)
            u = np.maximum(sm['s_in'] / ain, sm['s_n'] / an) * req
            util[m] = np.maximum(util[m], np.maximum(u, 0))
    return util


def scatter_views(S, util, bodies, views, title, fn, vmax=0.5):
    n = len(views)
    fig, axs = plt.subplots(1, n, figsize=(6 * n, 4.2))
    axs = np.atleast_1d(axs)
    for ax, (nm, (i, j)) in zip(axs, views.items()):
        for bn in bodies:
            m = S.el_body == bn
            c = S.el_cent[m]
            o = np.argsort(util[m])
            sc = ax.scatter(c[o, i], c[o, j], c=util[m][o], s=3, cmap='viridis_r', vmin=0, vmax=vmax)
        ax.set_aspect('equal'); ax.set_title(nm)
    fig.colorbar(sc, ax=axs, shrink=0.8, label='utilisation (1 = allowable)')
    fig.suptitle(title)
    fig.savefig(fn, dpi=110); plt.close(fig)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('model'); ap.add_argument('--h', type=float, default=None)
    a = ap.parse_args()
    build, SpecC, h0, comps = RM.MODELS[a.model]
    h = a.h or h0
    out = build(h); M, itf, ms = out[:3]
    sp = SpecC()
    for k, v in (out[3] if len(out) > 3 else {}).items(): setattr(sp, k, v)
    S = models.solve_unit(M, itf, ms, tag=f'{a.model}_h{h}', comps=comps)
    cv = case_vectors(sp, S)
    util = utilisation(S, cv)
    np.save(os.path.join(RM.RES, f'util_{a.model}.npy'), util)
    for bn in M.bodies:
        m = S.el_body == bn; vol = np.array([M.bodies[bn].elvol[S.el_ids[m] - M.elem_range[bn][0]]]).ravel()
        u = util[m]
        print(bn, 'volume share with util<0.1:', round(float(vol[u < 0.1].sum() / vol.sum()), 2), '<0.2:', round(float(vol[u < 0.2].sum() / vol.sum()), 2),
              'util p99', round(float(np.percentile(u, 99)), 2), 'max', round(float(u.max()), 2))
    views = {'x-z (side)': (0, 2), 'x-y (top)': (0, 1), 'y-z (end)': (1, 2)}
    scatter_views(S, util, list(M.bodies), views, f'{a.model}: max utilisation over static/dynamic/abuse/push (smoothed 1.5 mm)', os.path.join(RM.RES, f'map_{a.model}.png'))
