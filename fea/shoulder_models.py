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
    """Pinion on its two bearings; tooth force on a flank band at radius R_load; Oldham-coupling torque on the channel walls; optional screw preload patches.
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
    # Oldham channel walls (z axis, 5.6 wide, |y| 37.5 .. 40.2): the disc's tongue bears on the +x wall near its +z end and on the -x wall near its -z end
    # (a torque about +y needs force +x at +z and -x at -z on the pinion, the other sign swaps the walls). Contact patch: the outer `Lc` of the tongue (z_c .. r_out + stroke).
    Fdir = -n
    My_f = pc[2] * Fdir[0] - pc[0] * Fdir[1]            # about y: z*Fx - x*Fz   (Fdir = (Fx, Fz)): the tooth's torque on the pinion; the Oldham must supply -My_f
    Td_sign = -np.sign(My_f)                              # sign of the Oldham torque about +y
    O = SH_OLD
    wch = O['tongue_w'] / 2 + O['clear']
    zc0, zc1 = O['r_out'] - O['contact_len'], O['r_out']
    ya_, yb_ = sorted((sy * (O['pocket_floor'] + O['cham']), sy * (O['disc_y'][1] + O['tongue_h'] - O['tip'])))
    def chan_sel(zsgn, xsgn):
        def f(Pn):
            return (np.abs(Pn[:, 0] - xsgn * wch) <= 0.03) & (zsgn * Pn[:, 2] >= zc0 - 1e-6) & (zsgn * Pn[:, 2] <= zc1 + 1e-6) & (Pn[:, 1] >= ya_ - 1e-6) & (Pn[:, 1] <= yb_ + 1e-6)
        return f
    zref = 0.5 * (zc0 + zc1)
    xs = +1 if Td_sign > 0 else -1                         # wall pushed at +z: the +x wall for a +y torque
    M.rigid_patch('ch1', (xs * wch, 0.5 * (ya_ + yb_), zref), [(name, chan_sel(+1, xs))])
    M.rigid_patch('ch2', (-xs * wch, 0.5 * (ya_ + yb_), -zref), [(name, chan_sel(-1, -xs))])
    itfs = [Interface('tooth', pc, ['tooth']), Interface('ch1', (xs * wch, 0.5 * (ya_ + yb_), zref), ['ch1']), Interface('ch2', (-xs * wch, 0.5 * (ya_ + yb_), -zref), ['ch2'])]
    comps = {'tooth': [0, 2], 'ch1': [0], 'ch2': [0]}
    if screw:
        M.rigid_patch('head', (0, screw['head_y'], 0), [(name, ring_sel((0, screw['head_y'], 0), (0, 1, 0), screw['r0'], screw['r1']))])
        M.rigid_patch('nut', (0, screw['nut_y'], 0), [(name, ring_sel((0, screw['nut_y'], 0), (0, 1, 0), screw['r0'], screw['r1']))])
        itfs += [Interface('head', (0, screw['head_y'], 0), ['head']), Interface('nut', (0, screw['nut_y'], 0), ['nut'])]
        comps.update(head=[1], nut=[1])
    extra = dict(pc=pc, th=th, n=Fdir, R=R_load, sy=sy, Td_sign=float(Td_sign), My_f=float(My_f), zref=zref)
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


# --------------------------------------------------------------------------- Oldham hub (on the horn) and middle disc
def _contact_box(xs, y0, y1, zs, tol=0.03):
    """nodes on a face x = xs (|dx| <= tol), z in zs = (z0, z1), y in (y0, y1)."""
    return lambda Pn: (np.abs(Pn[:, 0] - xs) <= tol) & (Pn[:, 2] >= zs[0] - 1e-6) & (Pn[:, 2] <= zs[1] + 1e-6) & (Pn[:, 1] >= y0 - 1e-6) & (Pn[:, 1] <= y1 + 1e-6)


def hub_model(side=+1, h=0.9, tag='hub', shape=None):
    """Oldham hub on the horn. Fixed: the two M2x6 holes (rigid patch, as the old coupler's four). Loaded: the disc's groove walls push the outer `contact_len` of each tongue
    segment (face z = -w/2 of the +x segment and z = +w/2 of the -x segment for a +y torque on the disc). One sign only: the hub is mirror symmetric (z -> -z), so the other sign gives the same stresses."""
    name = 'shoulder_coupler_L' if side > 0 else 'shoulder_coupler_R'
    shp = shape if shape is not None else P.PARTS[name][0]()
    sy = side
    O = SH_OLD
    b = MD.body(name, shp, h=h, hmin=0.25)
    M = Model(tag, [b])
    y_in = Y['cpl_in']; y_out = Y['cpl_in'] + Y['cpl_t']
    fl = [cyl_sel((x, sy * y_in, z), (0, sy, 0), 2.6, -0.05, Y['cpl_t'] + 0.05) for (x, z) in O['hub_screws']]
    # the hub's underside bears on the horn face (flat annulus, centre hole to the rim) and the two M2 screws hold it: all of it is the fixed patch
    under = lambda Pn: (np.abs(Pn[:, 1] - sy * y_in) <= 0.03) & (np.hypot(Pn[:, 0], Pn[:, 2]) >= SERVO['horn_center_d'] / 2 - 0.05) & (np.hypot(Pn[:, 0], Pn[:, 2]) <= O['hub_r'] + 0.05)
    M.rigid_patch('horn', (0, sy * y_in, 0), [(name, any_sel(*fl, under))], fix='all')
    yt_h = y_out + O['tongue_h'] - O['tip']
    if O.get('flange_r'):
        yt_h = min(yt_h, O['disc_y'][0] + O['flange_t'] - 0.05)                       # the disc flange is 1.8 thick: the contact height ends with it
    ya, yb = sorted((sy * (y_out + O['fil']), sy * yt_h))
    x0, x1 = O.get('hub_rout', O['r_out']) - O['contact_len'], O.get('hub_rout', O['r_out'])
    w2 = O['tongue_w'] / 2
    yc = 0.5 * (ya + yb)
    xc = 0.5 * (x0 + x1)
    M.rigid_patch('t1', (xc, yc, -w2), [(name, lambda Pn: (np.abs(Pn[:, 2] + w2) <= 0.03) & (Pn[:, 0] >= x0 - 1e-6) & (Pn[:, 0] <= x1 + 1e-6) & (Pn[:, 1] >= ya - 1e-6) & (Pn[:, 1] <= yb + 1e-6))])
    M.rigid_patch('t2', (-xc, yc, w2), [(name, lambda Pn: (np.abs(Pn[:, 2] - w2) <= 0.03) & (Pn[:, 0] <= -x0 + 1e-6) & (Pn[:, 0] >= -x1 - 1e-6) & (Pn[:, 1] >= ya - 1e-6) & (Pn[:, 1] <= yb + 1e-6))])
    itfs = [Interface('t1', (xc, yc, -w2), ['t1']), Interface('t2', (-xc, yc, w2), ['t2'])]
    comps = {'t1': [2], 't2': [2]}
    return M, itfs, comps, dict(xc=xc, w2=w2)


def disc_model(side=+1, h=0.8, tag='disc', shape=None):
    """Oldham middle disc, free body: loaded by the hub's tongue on the groove walls (z = -w/2 wall at the +x end: force -z; z = +w/2 wall at the -x end: force +z, a +y torque)
    and held by the pinion's channel walls on the two tongue faces (x = +w0/2 face of the +z segment and x = -w0/2 of the -z segment), each over the outer `contact_len`.
    Three single-node rigid supports (3-2-1) remove the rigid-body modes; their reactions are ~0 (checked in the run)."""
    name = 'shoulder_oldham_L' if side > 0 else 'shoulder_oldham_R'
    shp = shape if shape is not None else P.PARTS[name][0]()
    sy = side
    O = SH_OLD
    b = MD.body(name, shp, h=h, hmin=0.25)
    M = Model(tag, [b])
    w = O['tongue_w'] / 2 + O['clear']                     # groove half width
    t2 = O['tongue_w'] / 2                                  # tongue half width
    ya, yb = O['disc_y']
    # hub side: contact on the groove walls over y (disc bottom .. groove floor, the tongue height) and x = outer contact_len
    yt_h = Y['cpl_in'] + Y['cpl_t'] + O['tongue_h'] - O['tip']
    if O.get('flange_r'):
        yt_h = min(yt_h, ya + O['flange_t'] - 0.05)
    yh0, yh1 = sorted((sy * (ya + O['cham']), sy * yt_h))
    x0, x1 = O.get('hub_rout', O['r_out']) - O['contact_len'], O.get('hub_rout', O['r_out'])
    xc = 0.5 * (x0 + x1); yhc = 0.5 * (yh0 + yh1)
    gsel = lambda zw, xs: (lambda Pn: (np.abs(Pn[:, 2] - zw) <= 0.03) & (xs * Pn[:, 0] >= x0 - 1e-6) & (xs * Pn[:, 0] <= x1 + 1e-6) & (Pn[:, 1] >= yh0 - 1e-6) & (Pn[:, 1] <= yh1 + 1e-6))
    M.rigid_patch('g1', (xc, yhc, -w), [(name, gsel(-w, +1))])
    M.rigid_patch('g2', (-xc, yhc, w), [(name, gsel(w, -1))])
    # pinion side: tongue faces
    yp0, yp1 = sorted((sy * (yb + O['fil']), sy * (yb + O['tongue_h'] - O['tip'])))
    ypc = 0.5 * (yp0 + yp1)
    z0, z1 = O['r_out'] - O['contact_len'], O['r_out']
    zc = 0.5 * (z0 + z1)
    psel = lambda xs, zs: (lambda Pn: (np.abs(Pn[:, 0] - xs * t2) <= 0.03) & (zs * Pn[:, 2] >= z0 - 1e-6) & (zs * Pn[:, 2] <= z1 + 1e-6) & (Pn[:, 1] >= yp0 - 1e-6) & (Pn[:, 1] <= yp1 + 1e-6))
    M.rigid_patch('p1', (t2, ypc, zc), [(name, psel(+1, +1))])
    M.rigid_patch('p2', (-t2, ypc, -zc), [(name, psel(-1, -1))])
    # 3-2-1 supports on single rim nodes far from the contacts (45 deg positions on the disc rim, mid-height of the groove face region): reaction should come out ~0
    R_ = O['disc_r']
    # nearest boundary node to a point (generic single-node selector)
    def near(pt):
        pt = np.asarray(pt, float)
        def f(Pn):
            bn = np.unique(b.bf_nodes.ravel())
            d = np.linalg.norm(Pn[bn] - pt, axis=1)
            sel = np.zeros(len(Pn), bool); sel[bn[np.argmin(d)]] = True
            return sel
        return f
    ymid = sy * 0.5 * (ya + yb)
    pt1 = (R_ * math.cos(math.radians(45)), ymid, R_ * math.sin(math.radians(45)))
    pt2 = (R_ * math.cos(math.radians(135)), ymid, R_ * math.sin(math.radians(135)))
    pt3 = (R_ * math.cos(math.radians(225)), ymid, R_ * math.sin(math.radians(225)))
    M.rigid_patch('s1', pt1, [(name, near(pt1))], fix=[1, 2, 3])
    M.rigid_patch('s2', pt2, [(name, near(pt2))], fix=[2, 3])
    M.rigid_patch('s3', pt3, [(name, near(pt3))], fix=[2])
    itfs = [Interface('g1', (xc, yhc, -w), ['g1']), Interface('g2', (-xc, yhc, w), ['g2']), Interface('p1', (t2, ypc, zc), ['p1']), Interface('p2', (-t2, ypc, -zc), ['p2'])]
    comps = {'g1': [2], 'g2': [2], 'p1': [0], 'p2': [0]}
    return M, itfs, comps, dict(xc=xc, zc=zc)


# --------------------------------------------------------------------------- turntable (v3)
def turntable_model(h=1.7, tag='turntable_v3', shape=None, hfine=0.8, ref=None, ref_r=6.0):
    from fe import Body
    spots = []
    if ref:
        for sg in (1, -1):
            spots += [((-71.0, sg * 36.5, 79.5), ref_r, ref), ((-11.7, sg * 26.7, 74.0), ref_r, ref), ((-12.9, sg * 22.3, 67.5), ref_r, ref)]
        spots += [((-6.5, 0.0, 67.5), ref_r, ref)]
    b = MD.body('turntable', shape, h=h, hmin=0.3 if ref else 0.4, refine=spots)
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
    itfs = [Interface('caseA', (0, PAIR_C, H_SHOULDER), ['caseA']), Interface('caseB', (0, -PAIR_C, H_SHOULDER), ['caseB'])]
    comps = {'caseA': [4], 'caseB': [4]}
    for s in (1, -1):
        sd = 'L' if s > 0 else 'R'
        yt = sorted((s * (Y['cheek_in'] - 0.5), s * (Y['cheek_out'] + 1.0)))
        yb = sorted((s * (Y['plate_in'] + 5.5), s * Y['cheek_out']))
        # (a) the foot screws: the nut bears on its slot ceiling (z 75.2) -- the only way the cheek can pull the beam UP
        for tag_, (bx, by) in (('nutR', SH_CHEEK_BOLTS[0]), ('nutF', SH_CHEEK_BOLTS[1])):
            zc = z0 - 6.2 + 1.4
            sel = lambda Pn, bx=bx, by=by, zc=zc, s=s: (np.abs(Pn[:, 2] - zc) <= 0.05) & (np.abs(Pn[:, 0] - bx) <= 3.0) & (np.abs(Pn[:, 1] - s * by) <= 3.0)
            M.rigid_patch(tag_ + sd, (bx, s * by, zc), [('turntable', sel)])
            itfs.append(Interface(tag_ + sd, (bx, s * by, zc), [tag_ + sd])); comps[tag_ + sd] = [2]
        # (b) the beam top under the cheek's foot and body: unilateral in reality, so only the band at the pressed end carries load
        for tag_, (x0_, x1_) in (('bandF', (-60.0, SH_BEAM_X[1])), ('bandR', (SH_CHEEK_X0, -66.0))):
            sel = lambda Pn, x0_=x0_, x1_=x1_, yb=yb: (np.abs(Pn[:, 2] - z0) <= 0.05) & (Pn[:, 0] >= x0_ - 1e-6) & (Pn[:, 0] <= x1_ + 1e-6) & (Pn[:, 1] >= yb[0] - 1e-6) & (Pn[:, 1] <= yb[1] + 1e-6)
            xc_ = 0.5 * (x0_ + x1_) + (-2.0 if tag_ == 'bandF' else 2.0) * 0.0
            M.rigid_patch(tag_ + sd, (xc_, s * 50.0, z0), [('turntable', sel)])
            itfs.append(Interface(tag_ + sd, (xc_, s * 50.0, z0), [tag_ + sd])); comps[tag_ + sd] = [2]
        # (c) the key (tongue in the groove): its walls take the lateral force and the moment about z
        wall = lambda Pn, yt=yt: ((np.abs(Pn[:, 0] - (k['x'][0] - k['clear'])) <= 0.05) | (np.abs(Pn[:, 0] - (k['x'][1] + k['clear'])) <= 0.05)) & (Pn[:, 2] <= z0 - 0.3) & (Pn[:, 2] >= z0 - k["depth"] - 0.2) & (Pn[:, 1] >= yt[0] - 1e-6) & (Pn[:, 1] <= yt[1] + 1e-6)
        M.rigid_patch('kw' + sd, (-62.0, s * 50.0, z0), [('turntable', wall)])
        itfs.append(Interface('kw' + sd, (-62.0, s * 50.0, z0), ['kw' + sd])); comps['kw' + sd] = [0, 5]
    return M, itfs, comps, dict()


def tt_wrench(s_, Ft, Mt):
    """Split the cheek's reaction wrench on the beam (Ft, Mt about R0 = (-62, s*50, 80)) onto the physical load paths: a vertical couple between the foot screw's nut
    (pulled up, the screw at the lifting end) and the pressed band (the opposite end), the key walls for Fx and Mz. Returns {patch name: (F, M)}."""
    sd = 'L' if s_ > 0 else 'R'
    x0 = -62.0
    My = Mt[1]
    if My >= 0:                       # rear lifts: tension at the rear nut, pressure on the front band
        na, xa = 'nutR', SH_CHEEK_BOLTS[0][0]; nb, xb = 'bandF', 0.5 * (-60.0 + SH_BEAM_X[1])
    else:
        na, xa = 'nutF', SH_CHEEK_BOLTS[1][0]; nb, xb = 'bandR', -69.0
    # Fa + Fb = Fz ; My = -(xa - x0) Fa - (xb - x0) Fb
    A = np.array([[1.0, 1.0], [-(xa - x0), -(xb - x0)]]); rhs = np.array([Ft[2], My])
    Fa, Fb = np.linalg.solve(A, rhs)
    w = {na + sd: (np.array([0, 0, Fa]), np.zeros(3)), nb + sd: (np.array([0, 0, Fb]), np.zeros(3)),
         'kw' + sd: (np.array([Ft[0], 0, 0]), np.array([0, 0, Mt[2]]))}
    return w
