"""Lesson 13: does the build-guide checker really catch mistakes? Make some in a temporary copy and see.

Runs only the two quick parts of Duet's checker (every hole has its fastener, and the totals match the parts list).
    python lesson13_break_it.py            about 20 seconds
"""
from base import *
import contextlib
import copy
import io
import json
import shutil
import tempfile

SRC = os.path.join(WORK, "build-guide")
tmp = tempfile.mkdtemp()
guide_dir = os.path.join(tmp, "build-guide")
os.makedirs(guide_dir)
for f in ("holes.json", "parts.bin", "parts.json", "verify_guide.py", "grasp_anim.json"):
    shutil.copy(os.path.join(SRC, f), guide_dir)
shutil.copy(os.path.join(WORK, "BOM.md"), tmp)
shutil.copytree(os.path.join(WORK, "cad"), os.path.join(tmp, "cad"), ignore=shutil.ignore_patterns("__pycache__"))
code = open(os.path.join(guide_dir, "verify_guide.py"), encoding="utf8").read()
quick = code.split("# ---------------------------------------------------------------- seated overlaps")[0]
assert quick != code
GOOD = json.load(open(os.path.join(SRC, "guide.json"), encoding="utf8"))


def run(guide):
    json.dump(guide, open(os.path.join(guide_dir, "guide.json"), "w", encoding="utf8"))
    g = {"__file__": os.path.join(guide_dir, "verify_guide.py"), "__name__": "quick_check"}
    old, sys.argv = sys.argv, ["verify_guide.py", "--no-pictures"]
    out = io.StringIO()
    try:
        with contextlib.redirect_stdout(out):
            exec(compile(quick, "verify_guide.py", "exec"), g)
    finally:
        sys.argv = old
    return g["problems"], out.getvalue()


def screw(g, proto):
    return next(i for i in g["items"] if i.get("proto") == proto)


def lose(g):
    s = screw(g, "m2x6_flat")
    g["items"].remove(s)
    return f"remove one screw ({s['id']})"


def move(g):
    s = screw(g, "m3_insert")
    s["M"][3] += 0.5
    return f"move one insert 0.5 mm ({s['id']})"


def flip(g):
    s = screw(g, "m2x6_flat")
    for k in (1, 2, 5, 6, 9, 10):
        s["M"][k] *= -1
    return f"put one screw in backward ({s['id']})"


def double(g):
    s = copy.deepcopy(screw(g, "m2x6_flat"))
    s["id"] += "_again"
    g["items"].append(s)
    return "put two screws in the same hole"


def nudge(g):
    s = screw(g, "m3_insert")
    s["M"][3] += 0.01
    return "move one insert 0.01 mm (too little to matter)"


problems, text = run(GOOD)
print("the real guide:", "no problems" if not problems else problems)
print("   " + next(l.strip() for l in text.splitlines() if "holes in the CAD" in l))
for mistake in (lose, move, flip, double, nudge):
    g = copy.deepcopy(GOOD)
    what = mistake(g)
    problems, _ = run(g)
    print(f"{what}: " + (f"{len(problems)} problem(s) found" if problems else "nothing found"))
    for p in problems[:2]:
        print("     " + p[:150])
shutil.rmtree(tmp, ignore_errors=True)
