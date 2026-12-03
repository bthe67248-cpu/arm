"""Pictures for the build guide's new parts:  python render_rest.py
  out/renders/timing_rest_in_use.png    the upper arm at the timing pose on the two timing rests (turntable, shoulder servos and the upper arm; the cheeks are not on yet)
  out/renders/yaw_coupler_exploded.png  the yaw Oldham coupler pulled apart along z: servo with its horn, hub, cross disc, shaft (the shaft lifted, turned the right way); the base is left out"""
import math, os
import numpy as np
import trimesh
from params import *
from assembly import load_meshes, posed, shape_to_mesh
from render import PALETTE, look_at, cast, save, edges_overlay
import timing_rest as TR

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'out', 'renders'); os.makedirs(OUT, exist_ok=True)
M = load_meshes()
TEAL = (0.16, 0.72, 0.66)
ORANGE, GREY, SILVER = PALETTE['part'], PALETTE['servo'], PALETTE['bought']


def rest_in_use():
    pm = posed(M, [0, math.radians(SH_Q2_TIMING), 0, 0, 0, 0])
    keep = ('turntable', 'upper_arm_plate_L', 'upper_arm_plate_R', 'upper_arm_spacer', 'elbow_cradle', 'servo_elbow_A', 'servo_elbow_B',
            'servo_shoulder_A', 'servo_shoulder_B', 'tower_upper', 'yaw_shaft', 'base_block')
    L = []
    for n in keep:
        l, m, k = pm[n]
        L.append((m, PALETTE[k]))
    for s in (1, -1):
        L.append((shape_to_mesh(TR.clip(s)), TEAL))
    e, f, r, u = look_at((230, 240, 190), (22, 0, 100))
    img, dep = cast(L, e, f, r, u, 1100, 850, 30)
    save(edges_overlay(img, dep, 6.0), os.path.join(OUT, 'timing_rest_in_use.png')); print('saved timing_rest_in_use.png', flush=True)


def yaw_exploded():
    pm = posed(M, [0, 0, 0, 0, 0, 0])
    shift = {'horn_coupler': 0.0, 'yaw_cross': 18.0, 'yaw_shaft': 38.0}
    L = []
    for n, dz in shift.items():
        l, m, k = pm[n]
        m = m.copy(); m.apply_translation((0, 0, dz))
        L.append((m, TEAL if n == 'yaw_cross' else PALETTE[k]))
    l, m, k = pm['servo_yaw']; L.append((m, PALETTE[k]))
    e, f, r, u = look_at((150, -170, 115), (0, 0, 62))
    img, dep = cast(L, e, f, r, u, 1000, 800, 22)
    save(edges_overlay(img, dep, 6.0), os.path.join(OUT, 'yaw_coupler_exploded.png')); print('saved yaw_coupler_exploded.png', flush=True)


if __name__ == '__main__':
    rest_in_use()
    yaw_exploded()
