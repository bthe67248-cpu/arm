"""Cache of the arm-only gravity demand over the whole joint grid (no spring), 3 payloads, + feasibility mask
(no moving part below the table / inside the base). Spring torque is analytic in q2 only, so spring studies can be vectorised."""
import os, sys, time
import numpy as np
from relief_lib import *
import assembly as A

CACHE = os.path.join(HERE, 'grid_cache.npz')
PAYLOADS = (0.0, 0.05, 0.10)


def feasibility(table_gap=2.0):
    meshes = A.load_meshes()
    moving = ('upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2')
    parts = [(n, l, m.vertices[::1]) for n, (l, m, k) in meshes.items() if l in moving]
    ok = np.ones((len(Q2), len(Q3), len(Q4)), bool)
    for i, a in enumerate(Q2):
        for j, b in enumerate(Q3):
            for k, c in enumerate(Q4):
                T = A.fk([0, a, b, c, 0, 0])
                for n, l, v in parts:
                    w = v @ T[l][:3, :3].T + T[l][:3, 3]
                    if w[:, 2].min() < table_gap:
                        ok[i, j, k] = False; break
                    # base block / tower (cheap box and cylinder tests; the yaw link is not checked)
                    if l in ('fore', 'wrist', 'roll', 'jaw', 'jaw2'):
                        inb = (w[:, 0] > -125) & (w[:, 0] < 40) & (np.abs(w[:, 1]) < 100) & (w[:, 2] < 46)
                        inc = (np.hypot(w[:, 0], w[:, 1]) < 16) & (w[:, 2] < 75)
                        if inb.any() or inc.any():
                            ok[i, j, k] = False; break
    return ok


def build():
    t = time.time()
    arm = Arm(None)
    G_ = np.stack([arm.grid(p) for p in PAYLOADS])           # [payload, q2, q3, q4, (yaw, sh, el, wr)]
    ok = feasibility()
    np.savez(CACHE, G=G_, ok=ok)
    print('built', time.time() - t, 's feasible poses', ok.sum(), 'of', ok.size)


def load_cache():
    if not os.path.exists(CACHE):
        build()
    z = np.load(CACHE)
    return z['G'], z['ok']


if __name__ == '__main__':
    build()
