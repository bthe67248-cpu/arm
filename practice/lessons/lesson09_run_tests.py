"""Lesson 9: run Duet's own tests of pairing.py, on pretend servos.

    python lesson09_run_tests.py           the real pairing.py
    python lesson09_run_tests.py safer     the same tests on safer_pairing.py
"""
import tempfile
import traceback

from base import *
import test_pairing as T

tmp, real = tempfile.mkdtemp(), os.path.join
os.path.join = lambda a, *b: real(tmp, *b) if a == "/tmp" else real(a, *b)      # /tmp does not exist on Windows
if "safer" in sys.argv[1:]:
    from safer_pairing import make_safer
    Safer = make_safer(T.P)
    original = T.P.Servos

    def build(bus, cfg):
        sv = Safer(bus, cfg)
        sv.drop_on_fault = True                # this is what Duet's fault test expects
        return sv
    T.P.Servos = build
    print("testing SaferServos")

tests = [("message format", T.test_packets), ("pair calibration", T.test_pair_calibration),
         ("pair calibration, adapter that echoes", lambda: T.test_pair_calibration(echo=True)),
         ("safe home", T.test_safe_home), ("faults", T.test_faults), ("gravity formula", T.test_gravity_ff)]
failed = 0
for name, f in tests:
    try:
        f()
    except Exception:
        failed += 1
        print(f"FAILED: {name}")
        print("   " + traceback.format_exc(limit=-1).strip().replace("\n", "\n   "))
print(f"{len(tests) - failed} of {len(tests)} pass")
