"""Lesson 1: type in what you measured on the real servo (mm). Leave None where you have not measured yet."""
MY = {
    "A case length":                     None,
    "B case width":                      None,
    "C case thickness, no horns":        None,
    "D thickness across both horns":     None,
    "E horn diameter":                   None,
    "F horn center to nearest case end": None,
    "G case holes, across the width":    None,
    "H case holes, along the length":    None,
    "I horn holes, straight across":     None,
}

from base import *
from params import SERVO as s, HALF_T, HORN_FACE, SLOT_CLEAR

xs = [h[0] for h in s["holes"]]
ys = [h[1] for h in s["holes"]]
CODE = [s["y_top"] - s["y_bot"], s["W"], s["T"], s["T"] + s["horn_t"] + s["idler_t"], s["horn_d"],
        s["y_top"], max(xs) - min(xs), max(ys) - min(ys), 2*s["horn_r"]]
WHY = ["pocket length", "slot width", "cradle spacing", "distance between the link plates", "clearance hole around the horn",
       "where EVERY joint axis is", "case screws", "case screws", "link plates on the horns"]
bad = 0
for (name, mine), code, why in zip(MY.items(), CODE, WHY):
    if mine is None:
        print(f"  ----   {name:34} code says {code:5.1f}   (not measured)")
        continue
    off = mine - code
    verdict = "good" if abs(off) <= 0.1001 else "measure again, then trust the coupon" if abs(off) <= 0.3001 else "REAL ERROR, do not print yet"
    bad += abs(off) > 0.3001
    print(f"  {off:+5.2f}  {name:34} code says {code:5.1f}   {verdict}   [{why}]")
print(f"\nSingle-servo slots have {SLOT_CLEAR} mm of room on each side.")
print("F matters most: if it is off by 0.5 mm, every horn is 0.5 mm away from the hole made for it."
      if not bad else f"{bad} measurement(s) do not fit the design. Show Claude this list before printing.")
