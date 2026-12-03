"""Pictures of the v3 geared shoulder, one side:  python render_shoulder.py  ->  out/renders/shoulder_exploded.png, shoulder_side_home.png
The exploded view pulls the left-hand parts apart along y (the way they go together, outward from the servo): servo, Oldham hub,
Oldham disc, upper-arm plate with its gear sector and bearing, pinion, the two pinion bearings, cheek."""
import math, os
import numpy as np
import trimesh
from assembly import *
from render import *

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'out', 'renders'); os.makedirs(OUT, exist_ok=True)
M = load_meshes()
pm = posed(M, [0, math.radians(90), math.radians(-90), 0, 0, 0])

# (part name, outward shift in mm). servo_shoulder_B is the left servo or the right one: both are drawn if the side test below says so.
LEFT = [n for n, (l, m, k) in pm.items() if m.bounds.mean(axis=0)[1] > 0 and n.split('_')[0] != 'finger']
SHIFT = {'servo_shoulder_A': 0, 'servo_shoulder_B': 0, 'shoulder_coupler_L': 24, 'shoulder_oldham_L': 48, 'upper_arm_plate_L': 78, 'bearing_sh_arm_L': 78,
         'pinion_L': 112, 'bearing_sh_pin_L': 140, 'shoulder_cheek_L': 170}


def side(name):
    return pm[name][1].bounds.mean(axis=0)[1]


def draw(exploded, name, eye, target, skip_extra=()):
    L = []
    for n, (l, m, k) in pm.items():
        if n in SHIFT or n.startswith('servo_shoulder'):
            if n.startswith('servo_shoulder') and side(n) < 0:
                continue
            m = m.copy()
            if exploded and n in SHIFT:
                m.apply_translation((0, SHIFT[n], 0))
            elif exploded and n.startswith('servo_shoulder'):
                pass
            if n in skip_extra:
                continue
            L.append((m, PALETTE[k]))
    e, f, r, u = look_at(eye, target)
    img, dep = cast(L, e, f, r, u, 1100, 850, 26)
    save(edges_overlay(img, dep, 6.0), os.path.join(OUT, name)); print('saved', name, flush=True)


draw(True, 'shoulder_exploded.png', (520, 330, 230), (-20, 100, 70))
draw(False, 'shoulder_side_home.png', (300, 330, 220), (0, 45, 70))
