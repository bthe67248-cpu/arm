"""Which fin hole for the spring you actually have.   Usage (3 numbers from a hanging-weight test, no CAD needed):

    python trim_helper.py LF W1 L1 W2 L2
    python trim_helper.py listing d OD body_length      (k of a listing from its wire, outside diameter and body length, all mm)

    LF  free length of the spring in mm, measured INSIDE the hooks (hook inner edge to hook inner edge), unloaded
    W1, L1  a light weight (grams, e.g. 300) and the inside-hooks length under it (mm)
    W2, L2  a heavier weight (grams, e.g. 600) and the length under it (mm)      (W1 must pull harder than the spring's initial tension F0: F0 2.1 N = 214 g, so use 300 g or more)
The spring law is F = F0 + k (L_pin - LF - 3), L_pin = pin-centre distance, 3 mm pin.  k = dF/dL from the two readings, F0 = W1 - k (L1 - LF).
Prints k, F0, and for each of the three fin holes: peak force over the shoulder range, shortest / longest pin distance, worst shoulder demand per servo at
0 / 50 / 100 g payload (feasible poses, same model as results_spring_table.json), and the verdict.  Rules: peak force <= 16 N, 14 N at hole B0 (FEA of the fin root: v2_reports/spring.md), hooks never slack and never closer than 1.5 mm to coil-bind: shortest pin distance >= LF + 3 + 1.5."""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'cad'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from spring_opt import Env, spring_eval
from params import SPRING_A_HOLES, SPRING_B_HOLES, SPRING_PIN_D

G = 9.81e-3     # N per gram


def assess(k, F0, Lf, env=None):
    env = env or Env()
    rows = []
    for ib, B in enumerate(SPRING_B_HOLES):
        tau, L, F, _, _ = spring_eval(SPRING_A_HOLES[0], B, k, F0 - k * (Lf + SPRING_PIN_D))
        w = env.worst(tau)
        ok = bool(F.max() <= (14.0 if ib == 0 else 16.0) and L.min() >= Lf + SPRING_PIN_D + 1.5)
        rows.append(dict(hole=ib, B=B, Fmax=float(F.max()), Lmin=float(L.min()), Lmax=float(L.max()), w0=float(w[0]), w50=float(w[1]), w100=float(w[2]), ok=ok,
                         slack=bool(F.min() < 0.3)))
    return rows


def k_from_listing(d, OD, body_len, G=79000.0):
    """Rate of a close-wound music-wire extension spring from a listing: wire d, outside diameter OD, body length (the coils without the hooks), all mm.
    Active coils n = body_len / d - 1 (close wound: body length = (n + 1) d); k = G d^4 / (8 D^3 n) with D = OD - d, G = 79 GPa = 79000 N/mm^2."""
    D = OD - d; n = body_len / d - 1.0
    return n, G * d ** 4 / (8 * D ** 3 * n)


if __name__ == '__main__':
    if len(sys.argv) == 5 and sys.argv[1] == 'listing':
        d, OD, body = map(float, sys.argv[2:])
        n, k = k_from_listing(d, OD, body)
        print(f'active coils n = {n:.1f}, k = {k:.3f} N/mm (G 79 GPa; hand check of a listing, +-15 %); the holes cover k 0.10 to 0.18 N/mm')
        sys.exit()
    if len(sys.argv) != 6:
        sys.exit(__doc__)
    Lf, W1, L1, W2, L2 = map(float, sys.argv[1:])
    k = (W2 - W1) * G / (L2 - L1)
    F0 = W1 * G - k * (L1 - Lf)
    print(f'k = {k:.3f} N/mm, F0 = {F0:.2f} N (F0 at 42 mm free length: {F0 + k * (42 - Lf):.2f} N)')
    if not (0.10 <= k <= 0.18) or not (0.5 <= F0 + k * (42 - Lf) <= 3.5):
        print('   outside the range the holes were checked for (k 0.10 to 0.18 N/mm, F0 about 1 to 3 N): the numbers below are still computed, but read them with care')
    best = None
    for r in assess(k, F0, Lf):
        print(f"  hole {r['hole']} B{tuple(r['B'])}: Fmax {r['Fmax']:.1f} N, pin distance {r['Lmin']:.1f}..{r['Lmax']:.1f} mm, worst shoulder demand per servo "
              f"{r['w0']:.3f} / {r['w50']:.3f} / {r['w100']:.3f} N m (0/50/100 g)  {'OK' if r['ok'] else 'NOT OK'}{'  (slack at some pose)' if r['slack'] else ''}")
        if r['ok'] and (best is None or r['w100'] < best['w100']):
            best = r
    print('use hole', best['hole'] if best else 'NONE: this spring does not fit any hole (too stiff, too long or too weak); pick another spring')
