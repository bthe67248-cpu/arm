"""Lesson 9: tests YOUR my_pair.py: angles to counts, and the two servos of a pair."""
import random
import traceback

from base import *
import pairing as P

if not os.path.exists(os.path.join(HERE, "my_pair.py")):
    sys.exit("my_pair.py is not here yet. Write it in lesson 9 first (and check it is not called my_pair.py.txt).")
try:
    import my_pair as M
except Exception:
    print("my_pair.py stopped with an error:\n")
    print(traceback.format_exc(limit=-1))
    sys.exit(1)


def call(name, *a):
    if not hasattr(M, name):
        sys.exit(f"my_pair.py has no function called {name}.")
    try:
        return getattr(M, name)(*a)
    except Exception as e:
        sys.exit(f"{name}{a} stopped with {type(e).__name__}: {e}")


def expect(what, got, want, tol, hint):
    if got is None or abs(got - want) > tol:
        sys.exit(f"{what} gave {got}, expected {want:g}.\nHint: {hint}")


random.seed(1)
for deg, sign, trim in [(0, 1, 0), (90, 1, 0), (90, -1, 0), (58.23, -1, 0), (58.23, 1, 0), (-81.19, -1, 2), (10, 1, -2)]:
    expect(f"to_counts({deg}, {sign}, {trim})", call("to_counts", deg, sign, trim),
           round(P.deg_to_counts(deg, sign, trim)), 0, "round(2048 + sign * deg * 4096/360 + trim)")
print("to_counts: right")
for _ in range(300):
    deg, sign, trim = random.uniform(-120, 120), random.choice([1, -1]), random.choice([-2, 0, 2])
    c = round(P.deg_to_counts(deg, sign, trim))
    expect(f"to_degrees({c}, {sign}, {trim})", call("to_degrees", c, sign, trim), (c - 2048 - trim)*360/4096*sign, 1e-6,
           "go backward: take away the trim and 2048, times 360/4096, times sign")
print("to_degrees: right")
for _ in range(300):
    a = random.randrange(600, 3500)
    expect(f"partner({a})", call("partner", a), 4096 - a, 0, "the two servos face each other, so their counts mirror around 2048: 2*2048 - goal")
print("partner: right")
for da, db in [(0, 0), (5, 5), (3, -1), (-40, 0)]:
    a, b = 2048 - 100 + da, 2048 + 100 + db
    expect(f"mismatch({a}, {b})", call("mismatch", a, b), P.Servos.pair_mismatch_counts(
        type("S", (), {"cfg": P.DEFAULT})(), "shoulder", {21: dict(pos=a), 22: dict(pos=b)}), 0,
        "turn both into the same direction first: (a - 2048)*(-1) - (b - 2048)*(+1)")
print("mismatch: right")
for counts in (1, 2, 8, 40):
    expect(f"extra_torque({counts})", call("extra_torque", counts), 8*counts*2*math.pi/4096/2, 1e-6,
           "KP 8 x the angle in radians (counts x 2 pi / 4096), shared: half goes on the loaded servo")
print("extra_torque: right")
print("Your pair math matches Duet's.")
print("Note: this is the maths for a joint with a servo straight on it. The shoulder has a 2:1 gear: its count is 2048 + sign*2*(deg - 42.5)*4096/360 + trim, and trim counts are half a degree-step there (pairing.deg_to_counts takes ratio and ref_deg).")
