"""Physical extension-spring model (music wire, full-loop machine hooks) + design-space optimiser for the shoulder spring."""
import numpy as np, math
from spring_opt import *

GW = 79000.0          # N/mm^2 shear modulus, music wire
PIN = 3.0             # pin diameter (mm) the hooks sit on


def uts(d):           # music wire A228 tensile strength (MPa)
    return 2211.0 / d ** 0.145


def spring_props(d, OD, Lb):
    """wire d, outer diameter OD, body length Lb (mm) -> dict(k, F0typ, Lf, Fmax_body, Fmax_hook, stress fns)."""
    D = OD - d
    C = D / d
    Na = Lb / d - 1.0
    k = GW * d ** 4 / (8 * D ** 3 * Na)
    Kw = (4 * C - 1) / (4 * C - 4) + 0.615 / C
    tau_per_N = 8 * D * Kw / (math.pi * d ** 3)                  # shear stress per N (MPa/N, Wahl corrected)
    Kb = (4 * C * C - C - 1) / (4 * C * (C - 1))
    hook_per_N = 16 * D * Kb / (math.pi * d ** 3) + 4 / (math.pi * d ** 2)   # full-loop hook bending, r1 = D/2
    F0typ = 90.0 / tau_per_N                                       # about 90 MPa initial shear stress (SMI mid range, C ~ 8-10)
    Lf = Lb + 1.8 * D                                              # free length inside the hooks (approx., machine loop)
    return dict(d=d, OD=OD, D=D, C=C, Na=Na, Lb=Lb, k=k, F0typ=F0typ, Lf=Lf, tau_per_N=tau_per_N, hook_per_N=hook_per_N, uts=uts(d))


def make_spring(sp, F0):
    """F = F0 + k (L - (Lf + PIN)) for pin-to-pin L >= Lf + PIN"""
    Lmin = sp['Lf'] + PIN
    return dict(k=sp['k'], F_base=F0 - sp['k'] * Lmin, Lmin=Lmin)


def geom_penalty(A, B, Lseg, Bw, q2=Q2):
    """clearance of the channel spring + pin tab to the swept arm blocks and the turntable; returns penalty (>=0), min clearance."""
    A = np.asarray(A, float); B = np.asarray(B, float)
    pen = 0.0
    # anchor post and spring clear of the spacer / elbow cradle boxes (arm frame), margin 7 mm (spring OD/2 + 2)
    boxes = [(45, 55, -9, 9), (75, 121.5, -12, 12)]
    mn = 1e9
    for q in np.linspace(q2[0], q2[-1], 24):
        c, s = math.cos(q), math.sin(q)
        Aa = np.array([A[0] * c + A[1] * s, -A[0] * s + A[1] * c])          # anchor in the arm frame
        t = np.linspace(0, 1, 15)[:, None]
        seg = Aa + (B - Aa) * t                                              # spring axis in the arm frame
        for (x0, x1, z0, z1) in boxes:
            dx = np.maximum(np.maximum(x0 - seg[:, 0], seg[:, 0] - x1), 0)
            dz = np.maximum(np.maximum(z0 - seg[:, 1], seg[:, 1] - z1), 0)
            dd = np.hypot(dx, dz)
            if (B[0] >= x0 - 1 and B[0] <= x1 + 1 and B[1] <= z1 + 0.01 + 1e-9) :
                dd = dd[:-3]                                                 # the end sitting on its own block
            mn = min(mn, dd.min())
        # turntable-fixed stuff: spring above the servo/wall tops (z>=12) where it is over x in the cradle walls
        w = np.array([seg[:, 0] * c - seg[:, 1] * s, seg[:, 0] * s + seg[:, 1] * c]).T
        over = (w[:, 0] > -29) & (w[:, 0] < 14)
        if over.any():
            mn = min(mn, float((w[over, 1] - 12.0).min()))
    if mn < 7: pen += (7 - mn) / 7
    return pen, mn


def phys_optimise(env, Fcap, boundsA=((-75, -26), (8, 95)), boundsB=((45, 84), (9, 35)), seed=0, maxiter=80, feasible=True, wF=0.002, dr=(0.6, 1.2), ODr=(5, 14), Lbr=(8, 70), w=(1, 1, 1), fixed=None, Lmargin=0.0):
    def build(x):
        A = (x[0], x[1]); B = (x[2], x[3])
        sp = spring_props(x[4], x[5], x[6])
        F0 = x[7] * sp['F0typ']
        ms = make_spring(sp, F0)
        return A, B, sp, F0, ms

    def cost(x):
        A, B, sp, F0, ms = build(x)
        tau, L, F, Fv, Bw = spring_eval(A, B, ms['k'], ms['F_base'])
        pen = 0.0
        if L.min() < ms['Lmin'] + Lmargin: pen += (ms['Lmin'] + Lmargin - L.min()) / 10
        Fh = min(Fcap, 0.45 * sp['uts'] / sp['tau_per_N'], 0.55 * sp['uts'] / sp['hook_per_N'])
        if F.max() > Fh: pen += (F.max() - Fh) / Fh
        d_ab = np.linalg.norm(Bw - np.asarray(A), axis=-1).min()
        if d_ab < 25: pen += (25 - d_ab) / 10
        gp, _ = geom_penalty(A, B, L, Bw)
        pen += gp
        W = env.worst(tau, feasible)
        return float(np.dot(W, w)) + wF * F.max() + 0.6 * pen
    bnds = [boundsA[0], boundsA[1], boundsB[0], boundsB[1], dr, ODr, Lbr, (0.7, 1.3)]
    r = differential_evolution(cost, bnds, seed=seed, maxiter=maxiter, popsize=20, tol=1e-9, polish=False, init='sobol')
    A, B, sp, F0, ms = build(r.x)
    tau, L, F, Fv, Bw = spring_eval(A, B, ms['k'], ms['F_base'])
    return dict(x=r.x, cost=r.fun, A=A, B=B, sp=sp, F0=F0, ms=ms, tau=tau, L=L, F=F, W=env.worst(tau, feasible))


def show(res):
    sp, ms = res['sp'], res['ms']
    print(f"A={np.round(res['A'],1)} B={np.round(res['B'],1)} wire d={sp['d']:.2f} OD={sp['OD']:.1f} Lb={sp['Lb']:.0f} Na={sp['Na']:.0f} k={sp['k']:.3f} F0={res['F0']:.1f} Lf={sp['Lf']:.0f} "
          f"F {res['F'].min():.1f}-{res['F'].max():.1f} L {res['L'].min():.0f}-{res['L'].max():.0f} W={np.round(res['W'],3)} tau(0)={res['tau'][3]:.3f}")
