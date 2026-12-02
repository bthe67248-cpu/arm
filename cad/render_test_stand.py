"""Pictures of the servo test stand for practice/SERVO_TEST_STAND.md:  python render_test_stand.py   ->  out/renders/test_stand_*.png"""
import os, math
import numpy as np
import trimesh
from params import *
from lib import transform
import test_stand as T
from assembly import shape_to_mesh
from render import PALETTE, look_at, cast, save, edges_overlay

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'out', 'renders'); os.makedirs(OUT, exist_ok=True)
ORANGE, GREY, BLUE, GREEN = PALETTE['part'], PALETTE['servo'], PALETTE['object'], (0.30, 0.65, 0.35)


def lever_at(deg):
    R = np.array([[math.cos(math.radians(deg)), 0, -math.sin(math.radians(deg))], [0, 1, 0], [math.sin(math.radians(deg)), 0, math.cos(math.radians(deg))]])
    # lever angle th (up positive): rotate about the y axis through the output axis (0, 0, H_AX)
    c = np.array([0, 0, STAND['H_AX']])
    return transform(T.lever(), R, c - R @ c)


def scene(deg=0.0, servo=True, lever=True, gauge=False, table=True):
    L = [(shape_to_mesh(T.base()), ORANGE)]
    if servo:
        L.append((shape_to_mesh(T.servo_in_stand()), GREY))
    if lever:
        L.append((shape_to_mesh(lever_at(deg)), BLUE))
    if gauge:
        L.append((shape_to_mesh(transform(T.axis_gauge(), T.FR.R, T.FR.o)), GREEN))
    if table:
        t = trimesh.creation.box((500, 400, 2)); t.apply_translation((60, -10, -1))
        L.append((t, PALETTE['table']))
    return L


def shot(name, eye, target, W=1000, H=760, fovy=30, **kw):
    e, f, r, u = look_at(eye, target)
    img, dep = cast(scene(**kw), e, f, r, u, W, H, fovy)
    save(edges_overlay(img, dep, 6.0), os.path.join(OUT, name)); print('saved', name, flush=True)


if __name__ == '__main__':
    shot('test_stand_iso.png', (230, -260, 170), (20, 0, 40), lever=True, deg=0)
    shot('test_stand_servo_only.png', (200, -220, 150), (0, 0, 40), lever=False, gauge=False)
    shot('test_stand_side.png', (40, -420, 60), (25, 0, 45), lever=True, deg=0, table=False)
    shot('test_stand_lever_up.png', (230, -260, 170), (20, 0, 40), lever=True, deg=30)
    shot('test_stand_horn_side.png', (230, 260, 170), (20, 0, 40), lever=True, deg=0)
    shot('test_stand_gauge_on.png', (200, 230, 140), (0, 0, 40), lever=False, gauge=True)
    shot('test_stand_base_only.png', (200, -220, 150), (0, 0, 40), servo=False, lever=False)
