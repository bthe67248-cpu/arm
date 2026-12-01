"""Lesson 7b: does the base tip or slide? First by hand (balance point), then let MuJoCo try to knock it over."""
from base import *
import json
import mujoco
import servo as S
import check_tipping as T

X = (-125, 40)                                   # the base block's edges, mm (yaw axis at 0)
info = json.load(open(os.path.join(WORK, "sim", "link_masses.json")))["infill_50"]


def balance_point(payload_g):
    """Arm straight out along x: where the whole thing balances, by hand (weight x position, added up)."""
    start = {"base": 0, "yaw": 0, "upper": 0, "fore": 110, "wrist": 210, "roll": 256, "jaw": 286, "jaw2": 286}
    items = [(info[k]["mass_g"], start[k] + info[k]["com_mm"][0]) for k in start]
    items.append((payload_g, 335))
    return sum(g*x for g, x in items)/sum(g for g, x in items), sum(g for g, x in items)


print("balance point, arm straight out and holding still (it tips when this passes the front edge at x = 40):")
for infill, name in ((1.0, "solid block"), (0.5, "50 % block"), (0.3, "30 % block")):
    removed, where = T.BLOCK_DELTA[infill]
    for grams in (0, 50):
        x, total = balance_point(grams)
        x = (x*total - removed*where[0]*1000)/(total - removed)
        total -= removed
        m = T.block_model(False, grams/1000, 0.5, infill)
        d = mujoco.MjData(m)
        mujoco.mj_inverse(m, d)
        sim = T.cop(m, d)[0][0]*1000
        print(f"  {name:11} {grams:2} g: {total:4.0f} g in all, hand x = {x:6.1f}, MuJoCo {sim:6.1f} mm, so {X[1]-x:5.1f} mm to spare")

print("\npush needed to slide it on rubber feet, by hand: friction x weight")
x, total = balance_point(50)
print(f"  0.6 x {total/1000:.2f} kg x 9.81 = {0.6*total/1000*9.81:.1f} N")

print("\nfast swing, 300 mm out, 180 degrees in 0.8 s, 50 g, block just standing on the table:")
for infill, contact, mu, name in ((1.0, "feet", 0.6, "solid, rubber feet"), (0.5, "feet", 0.6, "50 %, rubber feet"),
                                  (0.3, "feet", 0.6, "30 %, rubber feet"), (1.0, "pla", 0.3, "solid, bare plastic")):
    r = T.free_run(0.5, T.swing_waypoints(0.30, 0.05), 0.8, infill, contact, mu)
    print(f"  {name:20} slides {r['max_slide_mm']:5.1f} mm, twists {r['max_base_yaw_deg']:5.2f} deg, tilts {r['max_tilt_deg']:.2f} deg"
          f"  {'ok' if r['ok'] else 'NOT ok'}")
