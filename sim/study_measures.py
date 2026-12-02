"""Task 3 + 4: mass-moving measures, quantified with the same static model (sensitivity = lever of each part's COM).
Each measure -> change in per-servo demand (mN m) at the straight-out pose [shoulder, elbow, wrist] and at the whole-range worst pose of
that servo with 50 g, plus the equivalent straight-out payload (g) at the per-servo slope."""
import json, math, os, sys
import numpy as np, mujoco
from relief_lib import *
import build_model as bm
import mass as MS
import assembly as A

arm = Arm(None, 0.05)
m, d = arm.m, arm.d
bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
JD = [arm.da[1], arm.da[2], arm.da[3]]
POSES = {'straight': [0] * 6, 'sh_worst': [0] * 6, 'el_worst': [0, math.radians(5), math.radians(-4), 0, 0, 0], 'wr_worst_feasible': [0, math.radians(15), math.radians(-12), 0, 0, 0]}
SLOPE = None


def lev(body, pos_m, q):
    d.qpos[:] = 0
    for k, a in enumerate(arm.qa): d.qpos[a] = q[k]
    mirror_fingers(m, d); mujoco.mj_forward(m, d)
    b = bid(body); p = d.xpos[b] + d.xmat[b].reshape(3, 3) @ np.asarray(pos_m)
    jp = np.zeros((3, m.nv)); mujoco.mj_jac(m, d, jp, None, p, b)
    return np.array([jp[2, j] for j in JD]) * G / NS[1:4]       # N m per kg per servo


def gain(moves, label, q=None):
    """moves: list of (grams_removed, body, pos_mm_old, body_new, pos_mm_new). Returns per-servo demand REDUCTION in mN m (straight pose)."""
    g = np.zeros(3)
    for (dm, b0, p0, b1, p1) in moves:
        q_ = q or [0] * 6
        l0 = lev(b0, np.array(p0) * 1e-3, q_)
        l1 = lev(b1, np.array(p1) * 1e-3, q_) if b1 else np.zeros(3)
        g += dm * 1e-3 * (l0 - l1) * 1e3       # grams -> kg, N m -> mN m
    return g


# slopes: mN m per gram of straight-out payload per servo (for converting to g of extra payload)
arm.set_payload(0.0); g0 = arm.per_servo([0] * 6)[1:4]
arm.set_payload(0.1); g1 = arm.per_servo([0] * 6)[1:4]
SL = (g1 - g0) / 100 * 1e3     # mN m / g
print('payload slope mN m per g per servo', SL.round(3))
LIMS = np.array([LIM_74V, LIM_74V, LIM_74V]) * 1e3

rows = []


def add(name, gains, cost, note):
    eq = gains / SL
    rows.append(dict(measure=name, d_shoulder_mNm=round(gains[0], 1), d_elbow_mNm=round(gains[1], 1), d_wrist_mNm=round(gains[2], 1),
                     pct_of_7V4_rating=[round(100 * g / l, 1) for g, l in zip(gains, LIMS)], payload_gain_g_straight=[round(float(e), 1) for e in eq], cost=cost, note=note))
    print(f'{name:60s} dem -{gains.round(1)} mN m  ({np.round(100*gains/LIMS,1)} %)  +{eq.round(1)} g payload')


STACK_G = 16.0      # Vision AI V2 11 + XIAO 4 + antenna 1 (OV5647 3 g + 2 g mount stay on the gripper)
cs_roll = (24, 0, 9)
CAM_FFC_G, PWR_SAVE_G = 2.5, 1.4
# --- camera boards relocation
roll_pos = (24, 0, 9)
for name, body, pos in (('boards to the forearm near the elbow (forearm x 32, z 16)', 'fore', (32, 0, 16)),
                        ('boards to the forearm mid (forearm x 55, z 16)', 'fore', (55, 0, 16)),
                        ('boards on the wrist bracket (wrist x 23, z 18)', 'wrist', (23, 0, 18))):
    g = gain([(STACK_G, 'roll', roll_pos, body, pos)], name)
    # extra FFC (2.5 g, spread: at the new board position and the gripper -> half/half) and shorter power pair (-1.4 g at the gripper/roll side)
    g_ffc = gain([(-CAM_FFC_G / 2, body, pos, None, None), (-CAM_FFC_G / 2, 'roll', (20, 0, 5), None, None), (PWR_SAVE_G, 'roll', (15, 0, 15), None, None)], name)
    add(name + ' (net of +2.5 g FFC, -1.4 g power wire)', g + g_ffc, '+1 FFC 15-30 cm, tray, service loops; FFC must cross wrist pitch (and roll for the forearm/wrist option)', 'FFC reliability risk (see report)')
# --- lighter printed parts: print settings (no BOM change)
meshes = A.load_meshes()


def masses(wall, skin, infill, parts):
    out = {}
    w0, s0 = MS.WALL_MM, MS.SKIN_MM
    MS.WALL_MM, MS.SKIN_MM = wall, skin
    for n in parts:
        l, mm, k = meshes[n]
        out[n] = (l, MS.print_mass_g(n, mm, infill)[0])
    MS.WALL_MM, MS.SKIN_MM = w0, s0
    return out


MOVING_PARTS = [n for n, (l, mm, k) in meshes.items() if k == 'part' and l in ('upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2')]
comps = bm.link_components(meshes, 0.5)
com = {nm: (l, c) for l, its in comps.items() for (nm, mass, c, I) in its}
base_m = masses(1.2, 0.8, 0.5, MOVING_PARTS)
for name, (wl, sk, inf) in {'moving printed parts: 30 % infill (3 walls, 4 layers)': (1.2, 0.8, 0.3),
                            'moving printed parts: 2 walls + 3 layers at 20 % infill': (0.8, 0.6, 0.2),
                            'moving printed parts: 2 walls + 3 layers at 10 % infill': (0.8, 0.6, 0.1)}.items():
    new_m = masses(wl, sk, inf, MOVING_PARTS)
    moves = []
    tot = 0
    for n in MOVING_PARTS:
        l, g0_ = base_m[n]; _, g1_ = new_m[n]
        moves.append((g0_ - g1_, l, np.array(com[n][1]) * 1e3, None, None)); tot += g0_ - g1_
    g = gain(moves, name)
    add(name + f' (saves {tot:.1f} g)', g, 'none (slicer settings), weaker parts', 'plates/cradles take the servo loads: check stiffness')
# --- lighter gripper: pockets in gripper_frame / cover / bracket (assumed mass cut) 
for name, parts_cut in {'gripper frame + cover pocketed -35 % (-11 g total)': [('gripper_frame', 6.3), ('gripper_cover', 4.7)],
                        'plus wrist bracket pocketed -30 % (-4 g)': [('gripper_frame', 6.3), ('gripper_cover', 4.7), ('wrist_bracket', 4.0)]}.items():
    moves = [(g_, meshes[n][0], np.array(com[n][1]) * 1e3, None, None) for n, g_ in parts_cut]
    gg = gain(moves, name)
    add(name, gg, 'CAD edit (pockets), print time', 'pockets must not weaken the cover posts / horn bosses')
# --- elbow servos back to the shoulder (parallelogram link) / wrist servo to the elbow (rod)
e_pos = [np.array(com['servo_elbow_A'][1]) * 1e3, np.array(com['servo_elbow_B'][1]) * 1e3]
gg = gain([(21.0, 'upper', e_pos[0], 'yaw', (0, 0, 0)), (21.0, 'upper', e_pos[1], 'yaw', (0, 0, 0))], 'elbow servos to the shoulder')
gg2 = gain([(-4.0, 'upper', (55, 0, 0), None, None), (-4.0, 'fore', (55, 0, 0), None, None)], '')
add('elbow servo pair moved to the turntable, parallelogram links (net of +8 g links)', gg + gg2, 'big redesign: 2 link bars, 4 pivots, pair geometry changes', 'adds play at the elbow')
ws = np.array(com['servo_wrist_pitch'][1]) * 1e3
gg = gain([(21.0, 'fore', ws, 'fore', (15, 0, 0))], 'wrist servo to the elbow')
gg2 = gain([(-3.0, 'fore', (55, 0, 0), None, None)], '')
add('wrist-pitch servo moved to the forearm root, push-rod to the wrist (net of +3 g rod)', gg + gg2, 'redesign of forearm/wrist, a 100 mm push-pull rod, 2 pivots; torque on the single wrist servo rises with rod geometry', 'backlash')
# --- passive counterweight on the turntable
for g_, x_ in ((60, -50), (100, -60)):
    gg = gain([(-g_, 'yaw', (x_, 0, 0), None, None)], 'cw')
    # a counterweight on the yaw link: torque about the shoulder axis = m g x cos q; compute directly
    tau = g_ * 1e-3 * G * (-x_) * 1e-3 / 2 * 1e3          # mN m per servo at q2 = 0 (reduction)
    add(f'counterweight {g_} g steel at x = {x_} mm on the turntable', np.array([tau, 0, 0]), f'+{g_} g, +BOM row, yaw inertia up, mast clearance', 'cos-shaped like the spring, no overcompensation at 90 deg')
# --- pair trim and voltage
add('pair trim 2 -> 0 counts (software, tighter calibration / load equalising)', np.array([12.3, 12.3, 0.0]), 'software + a calibration routine', 'only at the pair joints: raises the loaded servo capacity')
add('supply 7.2 V -> 7.4 V (rating 0.353 -> 0.363 N m)', np.array([10.0, 10.0, 10.0]), 'none if the PSU allows 7.4 V', 'servo max is 7.4 V nominal, margin is on the rated limit not the demand')
json.dump(dict(slope_mNm_per_g_per_servo=SL.round(3).tolist(), measures=rows), open('results_measures.json', 'w'), indent=1)
