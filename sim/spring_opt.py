"""Fast analytic shoulder-spring model + optimiser (validated against the MuJoCo tendon in study_counterbalance.py).
Planar: shoulder axis at the origin, x forward, z up, q2 = angle of the upper arm above horizontal (+ = up).
A = anchor on the turntable (x, z) mm; B = pin on the upper arm (arm frame x, z) mm; force on the arm pin points at A,
magnitude F = F_base + k L  (see relief_lib).  Returns the lifting torque (N m, TOTAL for both servos), length, force, vector."""
import numpy as np
from scipy.optimize import differential_evolution
from grid_cache import *

Q2D = np.degrees(Q2)


def spring_eval(A, B, k, F_base, q2=Q2):
    A = np.asarray(A, float); B = np.asarray(B, float)
    c, s = np.cos(q2), np.sin(q2)
    Bw = np.stack([B[0] * c - B[1] * s, B[0] * s + B[1] * c], -1)          # world position of the pin (mm)
    v = A - Bw
    L = np.linalg.norm(v, axis=-1)
    F = F_base + k * L
    Fv = F[..., None] * v / L[..., None]
    tau = (Bw[..., 0] * Fv[..., 1] - Bw[..., 1] * Fv[..., 0]) * 1e-3        # N m, + = lifts the arm
    return tau, L, F, Fv, Bw


class Env:
    def __init__(self):
        self.G, self.ok = load_cache()
        sh = self.G[..., 1]
        self.hi = np.zeros((3, len(Q2))); self.lo = np.zeros((3, len(Q2)))
        for p in range(3):
            for i in range(len(Q2)):
                v = sh[p, i][self.ok[i]]
                self.hi[p, i], self.lo[p, i] = v.max(), v.min()
        self.hi_all = sh.max(axis=(2, 3)); self.lo_all = sh.min(axis=(2, 3))     # whole joint range (not only feasible)

    def worst(self, tau_total, feasible=True):
        """worst |per-servo shoulder demand| for the 3 payloads; tau_total = spring lifting torque per q2 (N m, both servos)"""
        s = tau_total / 2
        hi, lo = (self.hi, self.lo) if feasible else (self.hi_all, self.lo_all)
        return np.maximum(np.abs(hi - s), np.abs(lo - s)).max(axis=1)


def optimise(env, bounds_A, bounds_B, Fcap, kmax=1.5, direct=True, Lf_min=22.0, F0max=3.0, ext_max=95.0, seed=0, ptw=(1, 1, 1), maxiter=300, feasible=True, extra=None):
    """Minimise max over payload of worst shoulder demand.  direct: F = F0 + k (L - Lf) with Lf <= L_min (hooks directly on the
    pins).  not direct: cord/pulley -> F_base free (>= 0 force over the range)."""
    def unpack(x):
        A = (x[0], x[1]); B = (x[2], x[3]); k = x[4]
        if direct:
            F0 = x[5]; Lf = x[6]
            return A, B, k, F0 - k * Lf, F0, Lf
        return A, B, k, x[5], None, None

    def cost(x):
        A, B, k, Fb, F0, Lf = unpack(x)
        tau, L, F, Fv, Bw = spring_eval(A, B, k, Fb)
        pen = 0.0
        if F.min() < 0.3: pen += (0.3 - F.min())
        if F.max() > Fcap: pen += (F.max() - Fcap) / Fcap
        if direct:
            if L.min() < Lf: pen += (Lf - L.min()) / 10
            if L.max() - Lf > ext_max: pen += (L.max() - Lf - ext_max) / 50
        if extra is not None:
            pen += extra(A, B, L, Bw)
        w = env.worst(tau, feasible)
        return float(np.max(w * np.array(ptw))) + 0.5 * pen
    bnds = [bounds_A[0], bounds_A[1], bounds_B[0], bounds_B[1], (0.005, kmax)]
    bnds += [(0.0, F0max), (Lf_min, 60.0)] if direct else [(0.0, Fcap)]
    r = differential_evolution(cost, bnds, seed=seed, maxiter=maxiter, popsize=25, tol=1e-9, polish=False, init='sobol')
    return r.x, r.fun, unpack(r.x)
