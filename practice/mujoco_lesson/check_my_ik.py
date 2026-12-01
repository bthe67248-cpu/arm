"""Tests YOUR ik.py (in the folder above this one) against MuJoCo's model of the real arm."""
import contextlib
import importlib.util
import io
import random
import traceback

from common import *
import arm_math as right

MINE = os.path.abspath(os.path.join(HERE, "..", "ik.py"))
if not os.path.exists(MINE):
    hint = " It looks like Notepad saved it as ik.py.txt: rename it to ik.py." if os.path.exists(MINE + ".txt") else ""
    sys.exit(f"There is no {MINE} yet. Write it in lesson 5 first.{hint}")

try:
    spec = importlib.util.spec_from_file_location("my_ik", MINE)
    my = importlib.util.module_from_spec(spec)
    with contextlib.redirect_stdout(io.StringIO()):        # hide what your file prints
        spec.loader.exec_module(my)
except Exception:
    print("Your ik.py stopped with an error. The last lines say where:\n")
    print("\n".join(traceback.format_exc(limit=-1).strip().splitlines()))
    if "math domain error" in traceback.format_exc():
        print("\nHint: acos only takes numbers from -1 to 1. Is the abs(c) > 1 check before it?")
    sys.exit(1)
for name in ("fk", "ik"):
    if not hasattr(my, name):
        sys.exit(f"Your ik.py has no function called {name}. Check the line that starts with def.")


def bad_number(v):
    return v is None or not np.all(np.isfinite(np.array(v, float)))


# ---------------------------------------------------------------- fk
for q in [(0, 0, 0, 0), (0, 90, -90, 0), (90, 0, 0, 0), (0, 30, -60, -60), (36.87, 58.23, -81.19, -67.04)]:
    want = right.fk(*q)
    try:
        got = my.fk(*q)
    except Exception as e:
        sys.exit(f"fk{q} stopped with {type(e).__name__}: {e}")
    if bad_number(got) or math.dist(got, want) > 0.01:
        sys.exit(f"fk{q} gave {np.round(got, 2) if got is not None else None}, but it should be {np.round(want, 2)}.\n"
                 "Fix fk before looking at ik: ik is checked with it.")
print("fk: correct")

# ---------------------------------------------------------------- ik, one step at a time
NAMES = ["yaw", "shoulder", "elbow", "wrist"]
HINTS = {"yaw": "step 1: atan2(y, x), with y first",
         "elbow": "steps 2 and 3: the signs in wr and wz, D, c, and the minus in front of acos",
         "shoulder": "step 4: atan2(wz, wr) minus the inside angle, with the sin part first",
         "wrist": "step 5: -p - sh - el"}


def call(t):
    try:
        return my.ik(*t)
    except Exception as e:
        sys.exit(f"ik{t} stopped with {type(e).__name__}: {e}" +
                 ("\nHint: acos only takes numbers from -1 to 1. Is the abs(c) > 1 check before it?" if "domain" in str(e) else ""))


for t in [(120, 90, 20, 90), (160, -120, 40, 60), (300, 0, 20, 30), (-60, 150, 60, 45)]:
    got, want = call(t), right.ik(*t)
    if bad_number(got) or len(got) != 4:
        sys.exit(f"ik{t} gave {got}, but it should give four angles: {np.round(want, 2)}.\n"
                 "Look at the signs in step 2 (wr and wz) and in c (step 3), math.radians(pitch), and the return line at the end.")
    for name in ("yaw", "elbow", "shoulder", "wrist"):          # the order in which they are worked out
        k = NAMES.index(name)
        if abs(got[k] - want[k]) > 0.01:
            extra = " It looks like radians: use math.degrees." if abs(math.degrees(got[k]) - want[k]) < 0.01 else ""
            sys.exit(f"ik{t}: your {name} is {got[k]:.2f}, but it should be {want[k]:.2f}.\nLook at {HINTS[name]}.{extra}")
if call((300, 0, 20, 90)) is not None:
    sys.exit("ik(300, 0, 20, 90) should give None, because the arm cannot reach it.")
print("ik: correct on the lesson's targets")

# ---------------------------------------------------------------- and on the real arm model
m = S.load(payload=0.0)
d = mujoco.MjData(m)
random.seed(2)
n, worst, tried = 0, 0, 20000
for _ in range(tried):
    t = (random.uniform(-330, 330), random.uniform(-330, 330), random.uniform(0, 300), random.uniform(0, 90))
    a = call(t)
    if a is None or not right.in_limits(a):
        continue
    set_pose(m, d, np.radians(list(a) + [0, 0]))
    n, worst = n + 1, max(worst, math.dist(tcp_mm(m, d), t[:3]))
print(f"real arm model: {n} usable targets out of {tried}, worst miss {worst:.1e} mm")
print("Your IK works." if n == 2649 and worst < 1e-6 else "Something is off: 2649 usable targets and a tiny miss were expected.")
