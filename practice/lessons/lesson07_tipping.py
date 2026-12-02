"""Lesson 7b: does the base tip or slide? First by hand (balance point), then let MuJoCo try to knock it over."""
from base import *
import json
import mujoco
import servo as S
import check_tipping as T

import numpy as np
X = (float(T.HULL[:, 0].min()*1000), float(T.HULL[:, 0].max()*1000))   # the printed plate's edges along x, mm (yaw axis at 0): the support polygon of the base
info = json.load(open(os.path.join(WORK, "sim", "link_masses.json")))["infill_50"]


def balance_point(payload_g):
    """Arm straight out along x: where the whole thing balances, by hand (weight x position, added up). The shoulder spring is internal
    (post on the turntable, fin on the arm), so it adds nothing here except its own 4 g."""
    start = {"base": 0, "yaw": 0, "upper": 0, "fore": 110, "wrist": 210, "roll": 256, "jaw": 286, "jaw2": 286}
    items = [(info[k]["mass_g"], start[k] + info[k]["com_mm"][0]) for k in start]
    items.append((payload_g, 335))
    return sum(g*x for g, x in items)/sum(g for g, x in items), sum(g for g, x in items)


print(f"balance point, arm straight out and holding still (it tips when this passes the front edge at x = {X[1]:.0f}):")
for grams in (0, 50):
    x, total = balance_point(grams)
    m = T.block_model(False, grams/1000, 0.5)
    d = mujoco.MjData(m)
    mujoco.mj_inverse(m, d)
    sim = T.cop(m, d)[0][0]*1000
    print(f"  {grams:2} g: {total:4.0f} g in all, hand x = {x:6.1f}, MuJoCo desk-reaction COP {sim:6.1f} mm, so {X[1]-sim:5.1f} mm to spare")

print("\npush needed to slide it on the bare desk (friction 0.3) and on a rubber mat (0.6), by hand: friction x weight")
x, total = balance_point(50)
for mu in (0.3, 0.6):
    print(f"  {mu} x {total/1000:.2f} kg x 9.81 = {mu*total/1000*9.81:.1f} N")

print("\nfast swing, 300 mm out, 180 degrees in 0.8 s, 50 g, base just standing on the table (nothing holding it):")
for mu, name in ((0.6, "rubber / silicone mat"), (0.3, "bare plastic")):
    r = T.free_run(0.5, T.swing_waypoints(0.30, 0.05), 0.8, mu)
    print(f"  {name:22} slides {r['max_slide_mm']:5.1f} mm, twists {r['max_base_yaw_deg']:5.2f} deg, tilts {r['max_tilt_deg']:.2f} deg"
          f"  {'ok' if r['ok'] else 'NOT ok'}")
