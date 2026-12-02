"""FE builders for the v3 shoulder parts (pinion, coupler, cheek, upper-arm plate with its sector, turntable).

Frames as in cad/: pinion + coupler in the 'pinion' link frame (origin on the pinion axis, y absolute), cheek and turntable in the yaw frame,
plate in the upper-arm frame (origin on the shoulder axis).  Loads are in-plane (x-z) tooth forces, torques about y and bearing reactions.
Unit-load cases of fe.py are superposed by run_shoulder.py.
Sign convention: polar angle phi in the x-z plane from +x toward +z; a torque about +y turns x toward -z (decreasing phi).
"""
import math
import numpy as np
import fe
from fe import Model, Interface, cyl_sel, box_sel, any_sel
from params import SH_SCREW
from params import *
import parts as P
import shoulder as SH
import models as MD

Y = SH_Y
G = SH_GEAR
M_ = G['m']
RB1 = M_ * G['z_pinion'] / 2 * math.cos(math.radians(G['pa_deg']))
RB2 = M_ * G['z_gear'] / 2 * math.cos(math.radians(G['pa_deg']))
AW = math.acos((RB1 + RB2) / SH_CENTER_DIST)
RW1 = RB1 / math.cos(AW)
RW2 = RB2 / math.cos(AW)
RA1 = SH_PINION_TIP
RA2 = M_ * G['z_gear'] / 2 + M_
PB = math.pi * M_ * math.cos(math.radians(G['pa_deg']))


def contact():
    """Line-of-action quantities: distance s from the pinion base-circle tangent point, and the pinion radius there."""
    t12 = (RB1 + RB2) * math.tan(AW)
    sA = t12 - math.sqrt(RA2 ** 2 - RB2 ** 2)
    sE = math.sqrt(RA1 ** 2 - RB1 ** 2)
    rr = lambda s: math.sqrt(RB1 ** 2 + s ** 2)
    return dict(sA=sA, sE=sE, R_A=rr(sA), R_HPSTC=rr(sA + PB), R_LPSTC=rr(sE - PB), R_tip=rr(sE), R_load_tip=rr(sE - 0.25), pitch=RW1)


def flank_point(R, tooth_c_deg=0.0, side=+1):
    """Point on the pinion flank at radius R (tooth centred on tooth_c_deg); side +1 = flank at the larger polar angle.
    Returns xz point, outward unit normal of the tooth material, polar angle."""
    z = G['z_pinion']; sh = G['x_pinion']; a_p = math.radians(G['pa_deg']); r = M_ * z / 2
    inv = lambda a: math.tan(a) - a
    half_p = (math.pi / 2 + 2 * sh * math.tan(a_p)) / z - (G['backlash'] / 2) / (2 * r)
    half = half_p + inv(a_p) - inv(math.acos(min(1.0, RB1 / R)))
    th = math.radians(tooth_c_deg) + side * half
    p = np.array([R * math.cos(th), R * math.sin(th)])
    beta = math.acos(RB1 / R)
    nang = th + side * (math.pi / 2 - beta)
    return p, np.array([math.cos(nang), math.sin(nang)]), th


def wall_sel(phi, r0, r1, y0, y1, tol=0.12):
    c, s = math.cos(phi), math.sin(phi)

    def f(Pn):
        r = np.hypot(Pn[:, 0], Pn[:, 2]); d = -s * Pn[:, 0] + c * Pn[:, 2]; a = c * Pn[:, 0] + s * Pn[:, 2]
        return (r >= r0 - 1e-6) & (r <= r1 + 1e-6) & (np.abs(d) <= tol) & (a > 0) & (Pn[:, 1] >= y0 - 1e-6) & (Pn[:, 1] <= y1 + 1e-6)
    return f


def ring_sel(c, axis, r0, r1, a0=-0.05, a1=0.05):
    c = np.asarray(c, float); a = np.asarray(axis, float); a = a / np.linalg.norm(a)

    def f(Pn):
        d = Pn - c; ax = d @ a; rad = np.linalg.norm(d - np.outer(ax, a), axis=1)
        return (rad >= r0 - 1e-6) & (rad <= r1 + 1e-6) & (ax >= a0) & (ax <= a1)
    return f


# --------------------------------------------------------------------------- pinion
def pinion_model(side=+1, R_load=None, h=1.5, tag='pinion', shape=None, screw=None, hfine=0.4, torque_dir=+1, name=None, steel=False):
    """Pinion on its two bearings; tooth force on a flank band at radius R_load; dog torque on the notch walls; optional screw preload patches.
    screw = dict(head_y=, nut_y=, r0=, r1=) -> patches 'head' (outer journal end face) and 'nut' (pocket ceiling)."""
    c = contact()
    R_load = R_load or c['R_HPSTC']
    sy = side
    p, n, th = flank_point(R_load, 0.0, +1 if torque_dir > 0 else -1)
    ymid = 0.5 * (Y['gear_in'] + Y['gear_out'])
    pc = np.array([p[0], sy * ymid, p[1]])
    name = name or ('pinion_L' if side > 0 else 'pinion_R')
    shp = shape if shape is not None else P.PARTS['pinion_L' if side > 0 else 'pinion_R'][0]()
    pr = flank_point(RW1, 0.0, +1 if torque_dir > 0 else -1)[0]
    ref = [(tuple(pc), 3.0, hfine), (tuple([pr[0], sy * ymid, pr[1]]), 6.0, hfine * 1.4)]
    b = MD.body(name, shp, h=h, hmin=0.2, refine=ref)
    bodies = [b]
    if steel:                                   # M3 shank bonded to the hole wall over the pinion's length (best case: no gap, no slip)
        import cadquery as cq
        from lib import cyl
        rs = SH_SCREW['hole'] / 2
        ya_, yb_ = sorted((sy * (Y['gear_in'] + 0.0), sy * (Y['pocket_end'] - 0.1)))
        sc = cyl((0, ya_, 0), (0, 1, 0), rs, yb_ - ya_)
        bs = fe.Body(name + '_screw', sc, layer_n=(0, 1, 0), h=1.2, hmin=0.3, iso=True, E_scale=200000.0 / 2900.0, mass_g=1.9)
        bodies.append(bs)
    M = Model(tag, bodies)
    if steel:
        rs = SH_SCREW['hole'] / 2
        ya_, yb_ = sorted((sy * (Y['gear_in'] + 0.0), sy * (Y['pocket_end'] - 0.1)))
        # thread / shank bonded from the nut pocket ceiling to the journal end
        fn = lambda Pn: (np.abs(np.hypot(Pn[:, 0], Pn[:, 2]) - rs) <= 0.03) & (Pn[:, 1] >= sy * (Y['gear_in'] + SH_SCREW['nut_t']) - 1e-6 if sy > 0 else True) & (Pn[:, 1] <= yb_ + 1e-6) & (Pn[:, 1] >= ya_ + SH_SCREW['nut_t'] - 1e-6)
        M.tie_region(name + '_screw', name, fn, fn, name='SCR')
    y0, y1 = sorted((sy * Y['gear_in'], sy * Y['gear_out']))

    def flank_sel(Pn):
        R = np.hypot(Pn[:, 0], Pn[:, 2]); a = np.arctan2(Pn[:, 2], Pn[:, 0])
        da = np.angle(np.exp(1j * (a - th)))
        return (np.abs(R - R_load) <= 0.3) & (np.abs(da * R) <= 0.15) & (Pn[:, 1] >= y0 - 1e-6) & (Pn[:, 1] <= y1 + 1e-6)
    M.rigid_patch('tooth', pc, [(name, flank_sel)])
    ya = sorted((sy * Y['cheek_in'], sy * (Y['cheek_in'] + 7.0 - 0.02))); yb = sorted((sy * (Y['cheek_in'] + 7.0 + 0.02), sy * (Y['cheek_in'] + 14.0)))
    rad = lambda Pn: np.hypot(Pn[:, 0], Pn[:, 2])
    JR = SH.JR
    selA = lambda Pn: (np.abs(rad(Pn) - JR) <= 0.08) & (Pn[:, 1] >= ya[0] - 1e-6) & (Pn[:, 1] <= ya[1] + 1e-6)
    selB = lambda Pn: (np.abs(rad(Pn) - JR) <= 0.08) & (Pn[:, 1] >= yb[0] - 1e-6) & (Pn[:, 1] <= yb[1] + 1e-6)
    M.rigid_patch('brgA', (0, sy * (Y['cheek_in'] + 3.5), 0), [(name, selA)], fix=[1, 2, 3])
    M.rigid_patch('brgB', (0, sy * (Y['cheek_in'] + 10.5), 0), [(name, selB)], fix=[1, 3, 5])
    # notch walls: torque about +y (T_d > 0) pushes the wall at (a0 - half) from the dog; torque_dir > 0 means the flank (side +1) is loaded
    # force on the pinion at the flank = -n_out*Fn  -> its torque about y has sign: computed in run (T_d = -M_flank_y); the wall angle is chosen for that sign
    Fdir = -n
    My_f = pc[2] * Fdir[0] - pc[0] * Fdir[1]            # about y: z*Fx - x*Fz   (Fdir = (Fx, Fz))
    Td_sign = -np.sign(My_f)
    walls = [wall_sel(math.radians(a0) - Td_sign * math.radians(SH.NOTCH_HALF), SH.NOTCH_R[0] + 0.05, SH.NOTCH_R[1] - 0.05,
                      *sorted((sy * Y['gear_in'] - 0.01, sy * (Y['gear_in'] + Y['notch_depth'] + 0.01)))) for a0 in SH.DOG_ANGLES]
    M.rigid_patch('dogs', (0, sy * Y['gear_in'], 0), [(name, any_sel(*walls))])
    itfs = [Interface('tooth', pc, ['tooth']), Interface('dog', (0, sy * Y['gear_in'], 0), ['dogs'])]
    comps = {'tooth': [0, 2], 'dog': [4]}
    if screw:
        M.rigid_patch('head', (0, screw['head_y'], 0), [(name, ring_sel((0, screw['head_y'], 0), (0, 1, 0), screw['r0'], screw['r1']))])
        M.rigid_patch('nut', (0, screw['nut_y'], 0), [(name, ring_sel((0, screw['nut_y'], 0), (0, 1, 0), screw['r0'], screw['r1']))])
        itfs += [Interface('head', (0, screw['head_y'], 0), ['head']), Interface('nut', (0, screw['nut_y'], 0), ['nut'])]
        comps.update(head=[1], nut=[1])
    extra = dict(pc=pc, th=th, n=Fdir, R=R_load, sy=sy, Td_sign=float(Td_sign), My_f=float(My_f))
    return M, itfs, comps, extra


# --------------------------------------------------------------------------- gear flank helper (pinion or gear)
def flank_point_gear(R, tooth_c_deg, side, z, shift, rb, m=M_, backlash=None):
    """Involute flank point of a gear with z teeth (profile shift `shift`), tooth centred on tooth_c_deg, flank on side +-1 (polar angle sign)."""
    backlash = G['backlash'] if backlash is None else backlash
    a_p = math.radians(G['pa_deg']); r = m * z / 2
    inv = lambda a: math.tan(a) - a
    half_p = (math.pi / 2 + 2 * shift * math.tan(a_p)) / z - (backlash / 2) / (2 * r)
    half = half_p + inv(a_p) - inv(math.acos(min(1.0, rb / R)))
    th = math.radians(tooth_c_deg) + side * half
    beta = math.acos(rb / R)
    nang = th + side * (math.pi / 2 - beta)
    return np.array([R * math.cos(th), R * math.sin(th)]), np.array([math.cos(nang), math.sin(nang)]), th


def gear_contact_radius(R_pin):
    """Radius on the 32T gear of the contact point whose pinion radius is R_pin (same point of the line of action)."""
    s = math.sqrt(R_pin ** 2 - RB1 ** 2)
    t12 = (RB1 + RB2) * math.tan(AW)
    return math.sqrt(RB2 ** 2 + (t12 - s) ** 2)


F_RATIO_A, F_RATIO_B = 2.643, -1.643     # cheek bearing loads / tooth force on the pinion: (y_B - y_t)/7 and -(y_A - y_t)/7 with y_t 41, A 52.5, B 59.5


# --------------------------------------------------------------------------- cheek
def disp_at(S, k, rname, ypos=None):
    """Displacement (ux, uy, uz) of rigid patch `rname` in unit step k, at axial position ypos along its axis (default: its ref point)."""
    r = next(x for x in S.model.rigid if x['name'] == rname)
    u = np.asarray(S.steps[k]['U'][r['ref_id']]); th = np.asarray(S.steps[k]['U'][r['rot_id']])
    if ypos is None:
        return u
    dy = ypos - r['ref'][1]
    return u + np.array([-th[2] * dy, 0.0, th[0] * dy])


def cheek_model(side=+1, h=1.6, tag='cheek', hfine=0.7, shape=None):
    name = 'shoulder_cheek_L' if side > 0 else 'shoulder_cheek_R'
    shp = shape if shape is not None else P.PARTS[name][0]()
    H = H_SHOULDER; xp = SH_PINION_X; sy = side
    yA = sy * (Y['cheek_in'] + 3.5); yB = sy * (Y['cheek_in'] + 10.5)
    yP = sy * 0.5 * (Y['pl_floor'] + 0.2 + Y['gear_out'])           # pin: inner race 39.8 .. 46.8
    ref = [((0.0, yP, H), 8.0, hfine), ((xp, yA, H), 14.0, hfine * 1.3)]
    b = MD.body(name, shp, h=h, hmin=0.35, refine=ref)
    M = Model(tag, [b])
    rad = lambda Pn, cx: np.hypot(Pn[:, 0] - cx, Pn[:, 2] - H)
    ya = sorted((sy * Y['cheek_in'], sy * (Y['cheek_in'] + 7.0 - 0.02))); yb = sorted((sy * (Y['cheek_in'] + 7.0 + 0.02), sy * (Y['cheek_in'] + 14.0)))
    PR_ = SH.POCKET_R
    M.rigid_patch('pA', (xp, yA, H), [(name, lambda Pn: (np.abs(rad(Pn, xp) - PR_) <= 0.08) & (Pn[:, 1] >= ya[0] - 1e-6) & (Pn[:, 1] <= ya[1] + 1e-6))])
    M.rigid_patch('pB', (xp, yB, H), [(name, lambda Pn: (np.abs(rad(Pn, xp) - PR_) <= 0.08) & (Pn[:, 1] >= yb[0] - 1e-6) & (Pn[:, 1] <= yb[1] + 1e-6))])
    y_in = sorted((sy * (Y['pl_floor'] + 0.2), sy * Y['gear_out']))
    M.rigid_patch('pin', (0.0, yP, H), [(name, lambda Pn: (np.abs(rad(Pn, 0.0) - SH.JR) <= 0.08) & (Pn[:, 1] >= y_in[0] - 1e-6) & (Pn[:, 1] <= y_in[1] + 1e-6))])
    # beam seat (z = SH_BEAM_TOP plane under the foot flange and the rear block) and the tongue's side walls
    z0 = SH_BEAM_TOP
    yl = sorted((sy * (Y['plate_in'] + 5.5), sy * Y['cheek_out']))
    xr = SH_BEAM_X[1]
    M.rigid_patch('seat', (-62.0, sy * 50.0, z0), [(name, lambda Pn: (np.abs(Pn[:, 2] - z0) <= 0.05) & (Pn[:, 0] <= xr + 0.05) & (Pn[:, 1] >= yl[0] - 1e-6) & (Pn[:, 1] <= yl[1] + 1e-6))], fix=[2, 3, 4, 5])
    k = SH_KEY
    yt = sorted((sy * Y['cheek_in'], sy * Y['cheek_out']))
    M.rigid_patch('tongue', (-62.0, sy * 57.0, z0 - 1.5), [(name, lambda Pn: ((np.abs(Pn[:, 0] - k['x'][0]) <= 0.05) | (np.abs(Pn[:, 0] - k['x'][1]) <= 0.05)) & (Pn[:, 2] <= z0 - 0.3) & (Pn[:, 2] >= z0 - k['depth'] - 0.2) & (Pn[:, 1] >= yt[0] - 1e-6) & (Pn[:, 1] <= yt[1] + 1e-6))], fix=[1, 6])
    itfs = [Interface('pA', (xp, yA, H), ['pA']), Interface('pB', (xp, yB, H), ['pB']), Interface('pin', (0.0, yP, H), ['pin'])]
    comps = {'pA': [0, 2], 'pB': [0, 2], 'pin': [0, 2]}
    return M, itfs, comps, dict(yA=yA, yB=yB, yP=yP)


def cheek_loads(Fn, sgn):
    """Forces on the cheek (xz) from the pinion bearings and the arm's pin for tooth force Fn; sgn = +1 hold direction (rear of the sector pushed down),
    -1 the opposite torque.  Returns dict iface -> (F(3), M(3)), plus the arm's distal reaction."""
    s = math.sin(AW); c = math.cos(AW)
    Fg = Fn * np.array([s, 0.0, -sgn * c])                  # force on the gear (arm) from the pinion
    Fp = -Fg                                               # on the pinion
    Mg = (24.29 * Fg[2])                                    # torque_y of Fg about the shoulder axis (contact on the -x side)
    Fd = np.array([0.0, 0.0, Mg / L2])                      # distal reaction that balances it (acts on the arm at the elbow)
    Fpin = Fg + Fd
    return {'pA': (F_RATIO_A * Fp, np.zeros(3)), 'pB': (F_RATIO_B * Fp, np.zeros(3)), 'pin': (Fpin, np.zeros(3))}, Fd


# --------------------------------------------------------------------------- upper-arm plate with the 32T sector
def plate_model(side=+1, tooth_k=15, h=2.0, hfine=0.5, tag='plate', shape=None, R_pin=None, torque_sgn=+1):
    """Plate alone (the stiffer-neighbour assumption: all torque goes through this plate): hub pocket as the fixed rigid patch (bearing reaction),
    sector tooth tooth_k (centre angle GEAR_PHASE + 11.25 k) loaded on its flank at the gear radius that matches the pinion's HPSTC, balancing distal
    force on the four clamp circles at the spacer / cradle screws (acts at the elbow axis)."""
    name = 'upper_arm_plate_L' if side > 0 else 'upper_arm_plate_R'
    shp = shape if shape is not None else P.PARTS[name][0]()
    sy = side
    c = contact()
    R_pin = R_pin or c['R_HPSTC']
    Rg = gear_contact_radius(R_pin)
    tc = SH.GEAR_PHASE + 360.0 / G['z_gear'] * tooth_k
    sd = +1 if torque_sgn > 0 else -1
    p, n, th = flank_point_gear(Rg, tc, sd, G['z_gear'], 0.0, RB2)
    ymid = 0.5 * (Y['gear_in'] + Y['gear_out'])
    pc = np.array([p[0], sy * ymid, p[1]])
    pr = flank_point_gear(RW2, tc, sd, G['z_gear'], 0.0, RB2)[0]
    ref = [(tuple(pc), 3.5, hfine), (tuple([pr[0], sy * ymid, pr[1]]), 7.0, hfine * 1.5)]
    b = MD.body(name, shp, h=h, hmin=0.25, refine=ref)
    M = Model(tag, [b])
    y0, y1 = sorted((sy * Y['gear_in'], sy * Y['gear_out']))

    def flank_sel(Pn):
        R = np.hypot(Pn[:, 0], Pn[:, 2]); a = np.arctan2(Pn[:, 2], Pn[:, 0])
        da = np.angle(np.exp(1j * (a - th)))
        return (np.abs(R - Rg) <= 0.3) & (np.abs(da * R) <= 0.15) & (Pn[:, 1] >= y0 - 1e-6) & (Pn[:, 1] <= y1 + 1e-6)
    M.rigid_patch('tooth', pc, [(name, flank_sel)])
    # hub pocket (bearing outer ring): fixed
    yh = sorted((sy * Y['pl_floor'], sy * Y['gear_out']))
    M.rigid_patch('hub', (0.0, sy * 43.0, 0.0), [(name, lambda Pn: (np.abs(np.hypot(Pn[:, 0], Pn[:, 2]) - SH.POCKET_R) <= 0.08) & (Pn[:, 1] >= yh[0] - 1e-6) & (Pn[:, 1] <= yh[1] + 1e-6))], fix='all')
    # clamp circles at the spacer / cradle screws (inner face)
    xe = L2 + BLOCK_SCREW_X
    pts = [(xx, zz) for xx in (xe, SPACER_X0 + 5.0) for zz in (5.0, -5.0)]
    fl = [cyl_sel((xx, sy * YOKE_IN, zz), (0, 1, 0), 3.5, -0.05, 0.05) for xx, zz in pts]
    M.rigid_patch('dist', (L2, sy * YOKE_IN, 0.0), [(name, any_sel(*fl))])
    itfs = [Interface('tooth', pc, ['tooth']), Interface('dist', (L2, sy * YOKE_IN, 0.0), ['dist'])]
    comps = {'tooth': [0, 2], 'dist': [0, 2]}
    return M, itfs, comps, dict(pc=pc, th=th, n=n, Rg=Rg, tc=tc, sy=sy)


# --------------------------------------------------------------------------- shoulder coupler (dogs, on the horn)
def coupler_model(side=+1, h=0.9, tag='coupler', shape=None):
    name = 'shoulder_coupler_L' if side > 0 else 'shoulder_coupler_R'
    shp = shape if shape is not None else P.PARTS[name][0]()
    sy = side
    b = MD.body(name, shp, h=h, hmin=0.25)
    M = Model(tag, [b])
    y_in = Y['cpl_in']; y_out = Y['cpl_in'] + Y['cpl_t']
    pts = [(6 * math.cos(math.radians(a)), 6 * math.sin(math.radians(a))) for a in (0, 90, 180, 270)]
    fl = [cyl_sel((x, sy * y_in, z), (0, sy, 0), 2.6, -0.05, Y['cpl_t'] + 0.05) for x, z in pts]
    M.rigid_patch('horn', (0, sy * y_in, 0), [(name, any_sel(*fl))], fix='all')
    ya, yb = sorted((sy * (y_out - 0.01), sy * (y_out + Y['dog_h'])))
    itfs = []; comps = {}
    rm = 0.5 * (SH.DOG_R[0] + SH.DOG_R[1])
    info = []
    for i, a0 in enumerate(SH.DOG_ANGLES):
        phi = math.radians(a0) - math.radians(SH.DOG_HALF)          # wall at the lower angle side (torque about +y)
        M.rigid_patch(f'd{i}', (rm * math.cos(phi), sy * (y_out + 0.5 * Y['dog_h']), rm * math.sin(phi)),
                      [(name, wall_sel(phi, SH.DOG_R[0] + 0.05, SH.DOG_R[1] - 0.05, ya, yb))])
        itfs.append(Interface(f'd{i}', (rm * math.cos(phi), sy * (y_out + 0.5 * Y['dog_h']), rm * math.sin(phi)), [f'd{i}']))
        comps[f'd{i}'] = [0, 2]
        # direction of the force the notch exerts on this wall face (pointing toward larger angle... the dog is pushed back): tangent at phi, +angle direction
        info.append(dict(phi=phi, tdir=np.array([-math.sin(phi), math.cos(phi)])))
    return M, itfs, comps, dict(rm=rm, dogs=info)


# --------------------------------------------------------------------------- turntable (v3)
def turntable_model(h=1.7, tag='turntable_v3', shape=None, hfine=0.8):
    from fe import Body
    b = MD.body('turntable', shape, h=h, hmin=0.4, refine=[((SH_PINION_X, 0.0, H_SHOULDER), 0.01, h)] if False else [])
    M = Model(tag, [b])
    p0, p1 = TURNTABLE['plate']
    M.rigid_patch('hub', (0, 0, p0), [('turntable', any_sel(cyl_sel((0, 0, p0), (0, 0, 1), 5.75, -0.05, 0.05),
                                                          cyl_sel((0, 0, p0), (0, 0, 1), 4.3, -0.05, TURNTABLE['socket_top'] - p0 + 0.05)))], fix='all')
    for s in (1, -1):
        fr = P.FR_SH[0 if s > 0 else 1]
        fl = MD.case_patch(M, '', 'turntable', fr, +1, WALL_T, None)
        M.rigid_patch('case' + ('A' if s > 0 else 'B'), (0, s * PAIR_C, H_SHOULDER), [('turntable', any_sel(*fl))])
    z0 = SH_BEAM_TOP
    k = SH_KEY
    xr0 = SH_BEAM_X[0]
    for s in (1, -1):
        yl = sorted((s * (Y['plate_in'] + 5.5), s * Y['cheek_out']))
        yt = sorted((s * (Y['cheek_in'] - 0.5), s * (Y['cheek_out'] + 1.0)))
        nm = 'chk' + ('L' if s > 0 else 'R')
        seat = lambda Pn, yl=yl: (np.abs(Pn[:, 2] - z0) <= 0.05) & (Pn[:, 0] <= SH_BEAM_X[1] + 0.05) & (Pn[:, 0] >= xr0 - 0.05) & (Pn[:, 1] >= yl[0] - 1e-6) & (Pn[:, 1] <= yl[1] + 1e-6)
        wall = lambda Pn, yt=yt: ((np.abs(Pn[:, 0] - (k['x'][0] - k['clear'])) <= 0.05) | (np.abs(Pn[:, 0] - (k['x'][1] + k['clear'])) <= 0.05)) & (Pn[:, 2] <= z0 - 0.3) & (Pn[:, 2] >= z0 - k["depth"] - 0.2) & (Pn[:, 1] >= yt[0] - 1e-6) & (Pn[:, 1] <= yt[1] + 1e-6)
        M.rigid_patch(nm, (-62.0, s * 50.0, z0), [('turntable', any_sel(seat, wall))])
    itfs = [Interface('caseA', (0, PAIR_C, H_SHOULDER), ['caseA']), Interface('caseB', (0, -PAIR_C, H_SHOULDER), ['caseB']),
            Interface('chkL', (-62.0, 50.0, z0), ['chkL']), Interface('chkR', (-62.0, -50.0, z0), ['chkR'])]
    comps = {'caseA': [4], 'caseB': [4], 'chkL': list(range(6)), 'chkR': list(range(6))}
    return M, itfs, comps, dict()
