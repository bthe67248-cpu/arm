"""Records every screw hole and heat-set insert hole the CAD cuts, per part, in the part's own (link) frame.
Writes holes.json: {part: [{kind, p, n, depth, cb}]}. n is the outward normal for screw holes (m2_csk, m2_pan,
m3_cb) and the direction into the part for inserts (m3_insert), as in cad/lib.py."""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
import numpy as np
import lib
import parts as P

REC = []


def recorder(kind, default_depth=None, default_cb=0.0):
    def f(p, n, depth=default_depth, cb=default_cb, **kw):
        n = np.array(n, float); n = n / np.linalg.norm(n)
        REC.append(dict(kind=kind, p=[round(float(v), 3) for v in p], n=[round(float(v), 4) for v in n],
                        depth=None if depth is None else round(float(depth), 3), cb=round(float(cb), 3)))
        return []
    return f


PATCH = {'m2_csk': recorder('m2_csk'), 'm2_pan': recorder('m2_pan', default_cb=0.0),
         'm3_cb': recorder('m3_cb', default_cb=3.0), 'm3_insert': recorder('m3_insert', default_depth=6.0)}


def record_all():
    for k, f in PATCH.items():
        setattr(lib, k, f); setattr(P, k, f)
    out = {}
    for name, (fn, link, qty) in P.PARTS.items():
        REC.clear()
        fn()
        out[name] = list(REC)
    return out


if __name__ == '__main__':
    h = record_all()
    json.dump(h, open(os.path.join(HERE, 'holes.json'), 'w'), indent=0)
    for k, v in h.items():
        print(k, len(v))
        for r in v:
            print('   ', r['kind'], r['p'], r['n'], r['depth'], r['cb'])
