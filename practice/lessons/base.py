"""Shared by the lesson programs. Uses the COPY of Duet's arm in C:/dev/arm_check, never Desktop/arm."""
import math
import os
import sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
WORK = r"C:\dev\arm_check"
if not os.path.exists(os.path.join(WORK, "cad", "params.py")):
    sys.exit(f"The working copy {WORK} is missing. Lesson 14 shows how to make it again.")
for sub in ("cad", "sim", "control"):
    sys.path.insert(0, os.path.join(WORK, sub))

import numpy as np


def check(name, got, want, tol, unit=""):
    """Print one right/wrong line. Returns True if it is right."""
    ok = abs(got - want) <= tol
    print(f"  {'right' if ok else 'WRONG':5}  {name}: yours {got:g} {unit}, expected {want:g} {unit}")
    return ok
