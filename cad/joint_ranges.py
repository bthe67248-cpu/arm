"""Sweep each joint and find where printed parts / servos start to collide (mesh booleans)."""
import math, json, sys
import numpy as np
from assembly import *

M = load_meshes()
LINK_ORDER = ['base', 'yaw', 'pinion', 'upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2']


def hits_between(pm, moving_links):
    names = list(pm)
    mov = [n for n in names if pm[n][0] in moving_links]
    fix = [n for n in names if pm[n][0] not in moving_links]
    out = []
    for a in mov:
        for b in fix:
            v = overlap_volume(pm[a][1], pm[b][1])
            if v > 2.0:
                out.append((a, b, round(v, 1)))
    # table plane: the base is taped on 1 mm of foam tape, so the desk is FOOT_LIFT below the base frame
    for a in mov:
        zmin = pm[a][1].bounds[0][2]
        if zmin < -FOOT_LIFT - 0.01:
            out.append((a, 'table', round(zmin, 1)))
    return out


def sweep(j, base_q, a0, a1, step):
    idx = JOINT_NAMES.index(j)
    moving = LINK_ORDER[LINK_ORDER.index(j):]
    last_ok = None
    a = a0
    while (a <= a1 if step > 0 else a >= a1):
        q = list(base_q); q[idx] = math.radians(a)
        pm = posed(M, q)
        h = hits_between(pm, moving)
        if h:
            return last_ok, a, h
        last_ok = a
        a += step
    return last_ok, None, []


d = math.radians
res = {}
cases = [
    ('upper', [0, 0, 0, 0, 0, 0], 0, 200, 2),
    ('upper', [0, 0, 0, 0, 0, 0], 0, -90, -2),
    ('upper', [0, 0, d(-90), 0, 0, 0], 0, 200, 2),
    ('upper', [0, 0, d(-90), 0, 0, 0], 0, -90, -2),
    ('fore', [0, d(90), 0, 0, 0, 0], 0, 180, 2),
    ('fore', [0, d(90), 0, 0, 0, 0], 0, -180, -2),
    ('wrist', [0, d(90), d(-90), 0, 0, 0], 0, 180, 2),
    ('wrist', [0, d(90), d(-90), 0, 0, 0], 0, -180, -2),
    ('roll', [0, d(90), d(-90), 0, 0, 0], 0, 180, 5),
    ('roll', [0, d(90), d(-90), 0, 0, 0], 0, -180, -5),
    ('jaw', [0, d(90), d(-90), 0, 0, 0], 0, 60, 1),
    ('jaw', [0, d(90), d(-90), 0, 0, 0], 1, -10, -1),
    ('upper', [d(30), 0, d(-60), 0, 0, 0], 0, 200, 2),
    ('upper', [d(-30), 0, d(-60), 0, 0, 0], 0, 200, 2),
    ('fore', [0, d(90), 0, 0, 0, 0], 0, 180, 2),
    ('yaw', [0, d(90), d(-90), 0, 0, 0], 0, 180, 5),
    ('yaw', [0, d(90), d(-90), 0, 0, 0], 0, -180, -5),
    ('yaw', [0, d(120), d(-30), 0, 0, 0], 0, 180, 5),
    ('yaw', [0, d(120), d(-30), 0, 0, 0], 0, -180, -5),
    ('yaw', [0, d(45), d(-45), d(-45), 0, 0], 0, 180, 5),
    ('yaw', [0, d(20), d(-20), 0, 0, 0], 0, 180, 5),
]
for (j, bq, a0, a1, st) in cases:
    ok, bad, h = sweep(j, bq, a0, a1, st)
    key = f"{j} from pose {[round(math.degrees(x)) for x in bq]} toward {a1}"
    res[key] = dict(last_free_deg=ok, first_hit_deg=bad, hits=h[:4])
    print(key, '-> free to', ok, 'hit at', bad, h[:3], flush=True)
# the two fingers against each other: the gears must mesh without overlap over the whole travel,
# and the pads touch (but do not pass) at 0
fing = {}
for a in [-3, -1, 0] + list(range(1, 41, 3)):
    pm = posed(M, [0, d(90), d(-90), 0, 0, d(a)], names=['finger_L', 'finger_R'])
    fing[a] = round(overlap_volume(pm['finger_L'][1], pm['finger_R'][1]), 2)
res['finger_L vs finger_R overlap mm3 by jaw angle'] = fing
print('finger overlap', fing, flush=True)

# close picks around the base block: smallest table reach (TCP at z 20 mm) per yaw with no part of the
# arm touching the block, the mast or the table
sys.path.insert(0, '../sim')
import params as _params
if not hasattr(_params, 'spring_setup'):      # v3: the spring is gone from params; sim/servo.py (the sim pass's file, not merged yet) still imports it. ik_planar does not use it.
    _params.spring_setup = lambda *a, **k: dict(k=0.0)
from servo import ik_planar
base_names = [n for n in M if M[n][0] == 'base']
close = {}
for yaw in range(-115, 116, 10):
    best = None
    for r_mm in range(80, 201, 10):
        q = None
        for pitch in range(90, 29, -5):
            qq, ok, _ = ik_planar(r_mm / 1000 * math.cos(d(yaw)), r_mm / 1000 * math.sin(d(yaw)), 0.020, pitch)
            if ok:
                q = qq; q[5] = d(25)
                pm = posed(M, q)
                h = hits_between(pm, LINK_ORDER[1:])
                if not h:
                    break
                q = None
        if q is not None:
            best = (r_mm, pitch); break
    close[yaw] = best
res['closest table pick (r mm, pitch) per yaw, z 20 mm'] = close
print('close picks', close, flush=True)


# the object stands on the desk, not on the plate: smallest reach that puts the TCP 10 mm outside the plate outline
def outside_dist(x, y, poly):
    best = 1e9; inside = False; n = len(poly)
    for i in range(n):
        (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % n]
        if (y0 > y) != (y1 > y) and x < (x1 - x0) * (y - y0) / (y1 - y0) + x0:
            inside = not inside
        dx, dy = x1 - x0, y1 - y0
        t = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(x - (x0 + t * dx), y - (y0 + t * dy)))
    return -best if inside else best


foot = {}
for yaw in range(-115, 116, 10):
    r = 0
    while outside_dist(r * math.cos(d(yaw)), r * math.sin(d(yaw)), BASE_OUTLINE) < 10.0 or r < 20:
        r += 1
    foot[yaw] = r
res['smallest reach (mm) with the TCP 10 mm outside the plate outline, per yaw'] = foot
res['closest table pick = max(arm clearance, plate outline), mm per yaw'] = {y: max(foot[y], close[y][0] if close[y] else 999) for y in foot}
print('footprint-limited', foot, flush=True)
json.dump(res, open('../out/joint_ranges.json', 'w'), indent=1)
