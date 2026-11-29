import math, os
import numpy as np
import trimesh
from assembly import *
from render import *

OUT = '../out/renders'; os.makedirs(OUT, exist_ok=True)
M = load_meshes()
d = math.radians


def scene_list(q, skip=(), table=True):
    pm = posed(M, q)
    L = [(m, PALETTE[k]) for n, (l, m, k) in pm.items() if n not in skip]
    if table:
        t = trimesh.creation.box((700, 600, 2)); t.apply_translation((60, -10, -1))
        L.append((t, PALETTE['table']))
    return L


def shot(q, eye, target, name, W=1100, H=850, fovy=32, skip=(), table=True):
    e, f, r, u = look_at(eye, target)
    img, dep = cast(scene_list(q, skip, table), e, f, r, u, W, H, fovy)
    save(edges_overlay(img, dep, 8.0), os.path.join(OUT, name))
    print('saved', name, flush=True)


HOME = [0, d(90), d(-90), 0, 0, 0]
REACH = [d(25), d(15), d(-55), d(-50), 0, d(22)]
FULL = [0, 0, 0, 0, 0, d(22)]
shot(HOME, (520, -620, 420), (-10, 0, 190), 'arm_home_iso.png', fovy=40)
shot(REACH, (480, -560, 330), (90, 20, 150), 'arm_reaching.png', fovy=40)
shot(FULL, (150, -650, 260), (120, 0, 120), 'arm_full_reach_side.png', fovy=38)
shot(HOME, (300, -380, 340), (60, -20, 120), 'arm_close_no_mast.png', fovy=42, skip=('tube_mast', 'tube_boom', 'mast_corner', 'a010_holder'))
# gripper close-up (roll link frame -> world)
T = fk(HOME)
pR = T['roll'][:3, 3]
shot(HOME, pR + np.array([160, -150, 90]), pR + np.array([35, 0, 0]), 'gripper_camera.png', W=900, H=700, fovy=34,
     skip=('tube_mast', 'tube_boom', 'mast_corner', 'a010_holder'), table=False)
# base stack section at y=0
pm = posed(M, HOME)
sec = []
for n in ('base_block', 'tower_upper', 'horn_coupler', 'yaw_shaft', 'bearing_spacer', 'top_washer', 'turntable', 'servo_yaw',
          'bearing_low', 'bearing_up', 'servo_shoulder_A', 'servo_shoulder_B'):
    l, m, k = pm[n]
    try:
        s = trimesh.intersections.slice_mesh_plane(m, plane_normal=(0, 1, 0), plane_origin=(0, 0, 0), cap=True)
        if len(s.faces):
            sec.append((s, PALETTE[k]))
    except Exception as ex:
        print('slice fail', n, ex)
e, f, r, u = look_at((40, -260, 60), (-5, 0, 55))
img, dep = cast(sec, e, f, r, u, 900, 900, 38)
save(edges_overlay(img, dep, 3.0), os.path.join(OUT, 'base_section.png')); print('saved section')
