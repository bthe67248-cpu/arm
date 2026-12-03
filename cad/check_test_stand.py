"""Checks of the servo test stand (cad/test_stand.py):  python check_test_stand.py   ->  prints a report, writes out/check_test_stand.json

  1 fit        servo dummy in the base, case screw holes, lever sweep over the travel, the axis gauge and how far off an axis it still goes on
  2 mass       30 / 50 % infill, filament, print time estimate (no slicer here: a rule of thumb, see PRINT_G_PER_H)
  3 lever      hand calculation (beam, same allowables as fea/) next to the CalculiX run (fea/run_test_stand.py -> fea/results/test_stand_lever.json)
  4 tape       how much the table has to hold: 1 kg on the 100 mm hole at a table edge, and the stall push on a kitchen scale; free-standing tip limit
Run test_stand.py (exports STL / parts_info.json) and check_print.py stand_base stand_lever stand_gauge for the printability part.
"""
import os, sys, json, math
import numpy as np
from shapely.geometry import box as sbox, Polygon
from shapely.ops import unary_union
import cadquery as cq
from params import *
from lib import transform, box, cyl
import test_stand as T

S = STAND
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'out')
PRINT_G_PER_H = 20.0       # rule of thumb for a 0.4 mm nozzle, 0.2 mm layers, 60 mm/s hobby printer, first layers and travel included
G = 9.81
PLA_E = 3200.0             # MPa, in-plane (fea/fe.py PLA E1)
res = {}


def vol(shape):
    return shape.Volume() if shape is not None else 0.0


def inter(a, b):
    try:
        return vol(a.intersect(b))
    except Exception:
        return float('nan')


def lever_rot(deg):
    a = math.radians(deg); c = np.array([0, 0, S['H_AX']])
    R = np.array([[math.cos(a), 0, -math.sin(a)], [0, 1, 0], [math.sin(a), 0, math.cos(a)]])
    return R, c - R @ c


def servo_local(horn_dx=0.0, horn_dy=0.0):
    """Servo in its own frame with the horn moved by (horn_dx, horn_dy) mm (the gauge's test dummy)."""
    case = box((-SERVO['W'] / 2, SERVO['y_bot'], -HALF_T), (SERVO['W'] / 2, SERVO['y_top'], HALF_T))
    horn = cyl((horn_dx, horn_dy, HALF_T), (0, 0, 1), SERVO['horn_d'] / 2, SERVO['horn_t'])
    return case.fuse(horn)


# ------------------------------------------------------------------ 1 fit
def fit():
    out = {}
    base = T.base()
    servo = T.servo_in_stand()
    out['servo_in_base_overlap_mm3'] = round(inter(base, servo), 3)
    # screw probes: a 2.0 mm rod from outside each wall straight to 3.35 mm into the case along the real hole axis must not touch the base
    clear, miss = 0, []
    for s in (1, -1):
        for (hx, hy) in SERVO['holes']:
            p = T.FR.p(hx, hy, s * (HALF_T + 6.0)); q = T.FR.p(hx, hy, s * (HALF_T - 3.3))
            rod = cq.Solid.makeCylinder(1.0, float(np.linalg.norm(p - q)), cq.Vector(*q), cq.Vector(*(p - q)))
            v = inter(base, rod)
            if v < 0.05:
                clear += 1
            else:
                miss.append((s, hx, hy, round(v, 2)))
    out['screw_probes_clear_of_8'] = clear; out['screw_probes_blocked'] = miss
    out['case_screw_depth_into_case_mm'] = round(6.0 - (WALL_T + SLOT_CLEAR), 2)       # M2x6 csk, head flush with the wall's outer face: 6 - 2.65
    out['lever_horn_screw_engagement_mm'] = round(6.2 - S['LEVER_T'], 2)               # same rule as check_screws.py: must be 2.0 .. 3.0
    sweep = {}
    lev = T.lever()
    for th in range(int(S['TRAVEL_DEG'][0]), int(S['TRAVEL_DEG'][1]) + 1, 5):
        R, t = lever_rot(th)
        sweep[th] = round(inter(base, transform(lev, R, t)), 3)
    R, t = lever_rot(0); 
    out['lever_vs_base_overlap_mm3_by_deg'] = sweep
    out['lever_vs_servo_overlap_mm3'] = round(inter(servo, lev), 3)
    # lowest points over the travel (table z = 0): lever tip, foot
    low = {}
    for th in (S['TRAVEL_DEG'][0],):
        a = math.radians(th)
        low['lever_tip_z_at_min_travel_mm'] = round(S['H_AX'] + (S['LEVER_L'] + S['LEVER_R'][1]) * math.sin(a) - 0.0, 1)
        low['foot_tip_z_at_min_travel_mm'] = round(S['H_AX'] + S['FOOT_R'] * math.sin(a) - S['FOOT_D'] * math.cos(a), 1)
    out.update(low)
    # foot contact angle on a scale whose platform is h mm high, and the force arm at that angle
    arms = {}
    for h in (10, 15, 20, 25, 30, 35):
        # foot tip height = H + R sin(th) - D cos(th) = h  ->  solve
        lo, hi = -40.0, 40.0
        f = lambda d: S['H_AX'] + S['FOOT_R'] * math.sin(math.radians(d)) - S['FOOT_D'] * math.cos(math.radians(d)) - h
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if f(mid) < 0 else (lo, mid)
        th = (lo + hi) / 2
        arm = S['FOOT_R'] * math.cos(math.radians(th)) + S['FOOT_D'] * math.sin(math.radians(th))
        arms[h] = dict(contact_deg=round(th, 1), arm_mm=round(arm, 1), in_travel=bool(S['TRAVEL_DEG'][0] <= th <= S['TRAVEL_DEG'][1]))
    out['scale_platform_height_mm'] = arms
    # axis gauge: does it go over the horn when the horn axis is moved along the case (dy) or across it (dx)?
    gauge = T.axis_gauge()
    g = {}
    for d in (0.0, 0.1, 0.2, 0.25, 0.3, 0.35, 0.4, 0.6):
        g[d] = dict(along_case=round(inter(gauge, servo_local(0.0, d)), 2), across_case=round(inter(gauge, servo_local(d, 0.0)), 2),
                    along_case_neg=round(inter(gauge, servo_local(0.0, -d)), 2))
    out['gauge_overlap_mm3_by_horn_offset_mm'] = g
    # where the bore edge touches the horn rim: 0.3 mm exactly by construction
    out['gauge_radial_play_mm'] = round((S['RING']['bore'] - SERVO['horn_d']) / 2, 3)
    out['gauge_on_case_overlap_mm3'] = round(inter(gauge, servo_local()), 3)
    return out


# ------------------------------------------------------------------ 2 mass
def mass():
    info = json.load(open(os.path.join(OUT, 'stand_parts_info.json')))
    out = {}
    for n in T.PARTS:
        out[n] = dict(g30=info[n]['est_mass_g_30pct'], g50=info[n]['est_mass_g_50pct'], solid_cc=info[n]['solid_cc'], bbox=info[n]['bbox_mm'])
    out['total_g30'] = round(sum(v['g30'] for v in out.values() if isinstance(v, dict)), 1)
    out['total_g50'] = round(sum(v['g50'] for v in out.values() if isinstance(v, dict)), 1)
    out['print_time_h_30pct'] = {n: round(out[n]['g30'] / PRINT_G_PER_H, 2) for n in T.PARTS}
    out['print_time_h_total_30pct'] = round(out['total_g30'] / PRINT_G_PER_H, 2)
    out['print_time_note'] = f'{PRINT_G_PER_H:g} g/h rule of thumb (0.4 mm nozzle, 0.2 mm layers, ~60 mm/s); no slicer is installed here'
    return out


# ------------------------------------------------------------------ 3 lever
def lever_hand():
    """Cantilever from the horn: stress and tip deflection with the lever's real depth along x (upper edge from the tangent line, hole and notch deducted)."""
    L = S['LEVER_L']; t = S['LEVER_T']
    xs = np.linspace(SERVO['horn_r'] + 2.6, L, 400)
    h = 2 * np.array([T._top_z(x) for x in xs])
    for hx in S['LEVER_HOLES']:                                     # string holes
        h = np.where(np.abs(xs - hx) < S['LEVER_HOLE_D'] / 2, h - S['LEVER_HOLE_D'], h)
    for k in range(15, 101, 5):                                     # ruler notches in the upper edge
        d = 3.0 if k % 25 == 0 else 1.5
        h = np.where(np.abs(xs - k) < 0.35, h - d, h)
    I = t * h ** 3 / 12; Z = t * h ** 2 / 6
    out = {}
    for name, F in (('stall_1.18Nm_foot_F=11.8N', 1180.0 / S['FOOT_R']), ('hang_1kg_100mm_F=9.81N', G)):
        M = F * (S['FOOT_R'] - xs)
        sig = M / Z
        # tip deflection of a cantilever fixed at xs[0] (the horn's edge): integral of M m / (E I), unit load at the foot
        m = (S['FOOT_R'] - xs)
        dx = xs[1] - xs[0]
        defl = float(np.sum(M * m / (PLA_E * I)) * dx)
        out[name] = dict(max_bending_MPa=round(float(sig.max()), 2), at_x_mm=round(float(xs[sig.argmax()]), 1), deflection_mm=round(defl, 3))
    out['note'] = 'beam theory from the horn edge (r 8.6): no hub flexibility, no stress concentration at the hole or notches'
    fea = os.path.join(HERE, '..', 'fea', 'results', 'test_stand_lever.json')
    if os.path.exists(fea):
        out['fea'] = {k: {kk: v[kk] for kk in ('F_N', 's_in_raw', 's_in_far', 's_in_sm', 'SF_in_sm', 'SF_in_raw', 'required', 'deflection_mm')} for k, v in json.load(open(fea))['cases'].items()}
    # case screws: torque reacted by the 4 horn-side screws, shear shared in proportion to the distance from the axis
    r = [math.hypot(hx, hy) for hx, hy in SERVO['holes']]
    Fs = [1180.0 * ri / sum(x * x for x in r) for ri in r]
    out['case_screw_shear_N_at_1.18Nm'] = [round(f, 1) for f in Fs]
    out['case_screw_bearing_MPa_on_2.5mm_wall'] = round(max(Fs) / (M2_CLEAR * WALL_T), 2)
    return out


# ------------------------------------------------------------------ 4 tape and tipping
def groups():
    f = S['FLOOR']
    w = f['rear_window']
    rear = sbox(f['rear'][0], f['rear'][2], f['rear'][1], f['rear'][3]).difference(sbox(w[0], w[2], w[1], w[3]))
    mid = sbox(f['mid'][0], f['mid'][2], f['mid'][1], f['mid'][3])
    ski = sbox(f['ski'][0], f['ski'][2], f['ski'][1], f['ski'][3])
    return dict(rear=rear, mid=mid, ski=ski)


def tape():
    gs = groups()
    ar = {k: v.area / 100.0 for k, v in gs.items()}                       # cm2
    cen = {k: (v.centroid.x, v.centroid.y) for k, v in gs.items()}
    cap = {k: S['TAPE_NCM2'] * ar[k] for k in gs}                         # N, pull-off
    out = dict(area_cm2={k: round(v, 1) for k, v in ar.items()}, area_total_cm2=round(sum(ar.values()), 1),
               centroid_xy_mm={k: tuple(round(c, 1) for c in v) for k, v in cen.items()},
               tape_strip_25mm_wide_cm=round(sum(ar.values()) / 2.5, 0),
               capacity_N={k: round(v, 0) for k, v in cap.items()}, assumed=f"{S['TAPE_NCM2']} N/cm2 pull-off and safety {S['TAPE_SAFETY']} (BOM tape / params.TAPE)")
    info = json.load(open(os.path.join(OUT, 'stand_parts_info.json')))
    # weight and centre of gravity of what stands on the table: base (centroid of the solid), servo 21 g at the axis x = 0, lever 8.6 g, screws
    b = T.base(); bc = b.Center()
    m_base = info['stand_base']['est_mass_g_30pct'] / 1000.0
    m_servo, m_lev = 0.021, info['stand_lever']['est_mass_g_30pct'] / 1000.0
    W = (m_base + m_servo + m_lev) * G
    xc = (m_base * bc.x + m_servo * 0.0 + m_lev * 40.0) / (m_base + m_servo + m_lev)
    yc = (m_base * bc.y + m_servo * 0.0 + m_lev * 16.5) / (m_base + m_servo + m_lev)
    out['weight_N'] = round(W, 2); out['cg_xy_mm'] = (round(xc, 1), round(yc, 1))
    xe = S['TABLE_EDGE_X']
    # (A) 1 kg hung from the 100 mm hole, lever level, stand at a table edge across x = TABLE_EDGE_X: it pivots about the edge; the rear group holds it down
    Fa, xa = 1.0 * G, 100.0
    x_r = cen['rear'][0]
    T_rear = (Fa * (xa - xe) - W * (xe - xc)) / (xe - x_r)                # moment about the edge, rear tape in tension
    out['A_hang_1kg_100mm'] = dict(rear_tension_N=round(T_rear, 1), rear_capacity_N=round(cap['rear'], 0), SF=round(cap['rear'] / T_rear, 2),
                                   needed_SF=S['TAPE_SAFETY'], ok=bool(cap['rear'] / T_rear >= S['TAPE_SAFETY']))
    # free standing (no tape) tip mass at the 100 mm hole: weight moment about the table edge (front of the mid group)
    m_tip = W * (xe - xc) / ((xa - xe) * G)
    out['A_free_standing_tips_above_g'] = round(m_tip * 1000, 0)
    # (B) stall push on a kitchen scale. The base is a rigid plate on the tape, which stretches and squeezes like a spring (same stiffness both ways): the tape pushes
    # on the plate in proportion to how far each 2 mm cell moves, p = k (a + b x + c y). Equilibrium of weight, the scale's push F on the foot and the tape gives a, b, c.
    # The worst local TENSION (a peel at the edge of a pad) is compared with the pull-off figure with safety 3.
    from shapely.geometry import Point
    pts = []
    for p_ in gs.values():
        x0, y0, x1, y1 = p_.bounds
        pts += [(x, y) for x in np.arange(x0 + 1, x1, 2.0) for y in np.arange(y0 + 1, y1, 2.0) if p_.contains(Point(x, y))]
    pts = np.array(pts); Bm = np.c_[np.ones(len(pts)), pts[:, 0], pts[:, 1]]; d2 = 4.0
    inv = np.linalg.inv(Bm.T @ Bm * d2)
    yF = HORN_FACE + S['LEVER_T'] / 2

    def arm_for(h):
        lo, hi = -40.0, 40.0
        f = lambda d: S['H_AX'] + S['FOOT_R'] * math.sin(math.radians(d)) - S['FOOT_D'] * math.cos(math.radians(d)) - h
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if f(mid) < 0 else (lo, mid)
        th = (lo + hi) / 2
        return S['FOOT_R'] * math.cos(math.radians(th)) + S['FOOT_D'] * math.sin(math.radians(th))

    def peak_tension(F, arm):                                              # N/cm2, worst local peel
        coef = inv @ np.array([W - F, W * xc - F * arm, W * yc - F * yF])
        return float((-(Bm @ coef) * 100.0).max())
    B = {}
    for tau in (0.35, 0.74, 1.18, 1.47):
        for h in (15, 25):
            arm = arm_for(h); F = tau * 1000.0 / arm
            pk = peak_tension(F, arm)
            B[f'{tau}Nm_scale{h}mm'] = dict(foot_force_N=round(F, 1), arm_mm=round(arm, 1), peak_tape_tension_N_per_cm2=round(pk, 2),
                                            SF_vs_pulloff=round(S['TAPE_NCM2'] / pk, 1) if pk > 0 else None, ok=bool(pk <= S['TAPE_NCM2'] / S['TAPE_SAFETY']))
    out['B_stall_on_scale'] = B
    arm = arm_for(20)
    unit = peak_tension(1.0, arm) - peak_tension(0.0, arm)                 # linear in F
    out['B_max_stall_torque_Nm_tape_SF3_scale20mm'] = round((S['TAPE_NCM2'] / S['TAPE_SAFETY'] - peak_tension(0.0, arm)) / unit * arm / 1000.0, 2)
    return out


if __name__ == '__main__':
    res['fit'] = fit(); res['mass'] = mass(); res['lever'] = lever_hand(); res['tape'] = tape()
    json.dump(res, open(os.path.join(OUT, 'check_test_stand.json'), 'w'), indent=1, default=str)
    print(json.dumps(res, indent=1, default=str))
