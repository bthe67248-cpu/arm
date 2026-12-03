"""FE model builders for the arm parts and link assemblies (all in the part's link frame)."""
import json, math, os
import numpy as np
import fe
from fe import Body, Model, Interface, cyl_sel, box_sel, any_sel
import params as PR
from params import *
import parts as P
from build import PRINT_ROT

INFO = json.load(open(os.path.join(fe.ROOT, 'out', 'parts_info.json')))
SERVO_T = 21e-6      # tonne


def layer_normal(name):
    R = PRINT_ROT[name][0]
    return np.asarray(R)[2, :]


def body(name, shape=None, mass_key=None, **kw):
    if shape is None:
        mass = INFO[mass_key or name]['est_mass_g_50pct']
        shape = P.PARTS[name][0]()
    else:                                                  # prototype geometry: its own 50 % infill mass estimate
        from build import _mass
        mass = _mass(mass_key or name, shape)['est_mass_g_50pct']
    return Body(name, shape, layer_n=layer_normal(name), mass_g=mass, **kw)


def horn_axes(fr, side=+1, r=SERVO['horn_r'], center=True):
    """Screw axes (point on horn face, outward axis) of the 4 horn bolts + centre in the link frame."""
    n = fr.d(0, 0, side)
    pts = [fr.p(r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), side * HORN_FACE) for a in (0, 90, 180, 270)]
    return pts, n


def horn_patch(model, name, bodyname, fr, side=+1, ref=None, fix=None, rsel=2.6, r=SERVO['horn_r'], thick=None):
    pts, n = horn_axes(fr, side, r)
    parts = [(bodyname, cyl_sel(p, n, rsel, -0.05, thick if thick else 1e9)) for p in pts]
    model.rigid_patch(name, ref if ref is not None else fr.p(0, 0, 0), [(bodyname, any_sel(*[f for _, f in parts]))], fix=fix)


def case_patch(model, name, bodyname, fr, side, wall_t, ref, fix=None, gap=0.0, rsel=2.4, which=(0, 1, 2, 3)):
    """Case-screw holes through a wall lying on a servo case face (side +1 horn face, -1 idler face)."""
    n = fr.d(0, 0, side)
    fs = []
    for i in which:
        hx, hy = SERVO['holes'][i]
        p_in = fr.p(hx, hy, side * (HALF_T + gap))
        fs.append(cyl_sel(p_in, n, rsel, 0.0, wall_t + gap))
    return fs


def tie_screw(model, a, b, p, n, r=3.5):
    model.tie_circle(a, b, p, n, r, name=f'T{len(model.ties)}')


# ======================================================================= link assemblies
def pair_link(kind='upper', h=1.5, E_scale=1.0, refine=True, plates=None, spacer=None, cradle=None, tag=None):
    """kind 'upper': plates + spacer + elbow cradle (upper-arm frame). 'fore': plates + spacer + wrist cradle (forearm frame).
    plates/spacer/cradle: optional replacement CadQuery shapes (prototype geometry); plates = (shape_L, shape_R)."""
    up = kind == 'upper'
    pn = 'upper_arm_plate' if up else 'forearm_plate'; sn = 'upper_arm_spacer' if up else 'forearm_spacer'
    cn = 'elbow_cradle' if up else 'wrist_cradle'
    L = L2 if up else L3
    sx = SPACER_X0 if up else SPACER_X0_FOREARM
    kw = dict(h=h, E_scale=E_scale)
    bl = body(pn + '_L', plates[0] if plates else None, **kw)
    br = body(pn + '_R', plates[1] if plates else None, **kw)
    bs = body(sn, spacer, **kw)
    bc = body(cn, cradle, **kw)
    M = Model(tag or ('upper_arm' if up else 'forearm'), [bl, br, bs, bc])
    frs = None if up else P.FR_EL_F
    # proximal horns, fixed
    if up:                       # v3: no horn; each plate turns on the cheek pin in its 608 pocket (bearing outer ring = the fixed patch; the tooth path is run_shoulder.py plate)
        import shoulder as SHm
        for s, bn in ((1, pn + '_L'), (-1, pn + '_R')):
            yh = sorted((s * SH_Y['pl_floor'], s * SH_Y['gear_out']))
            M.rigid_patch('prox' + ('L' if s > 0 else 'R'), (0.0, s * 43.0, 0.0), [(bn, lambda Pn, yh=yh: (np.abs(np.hypot(Pn[:, 0], Pn[:, 2]) - SHm.POCKET_R) <= 0.15) & (Pn[:, 1] >= yh[0] - 1e-6) & (Pn[:, 1] <= yh[1] + 1e-6))], fix='all')
    else:
        for s, bn, fr in ((1, pn + '_L', frs[0]), (-1, pn + '_R', frs[1])):
            horn_patch(M, 'prox' + ('L' if s > 0 else 'R'), bn, fr, +1, ref=(0, s * PAIR_C, 0), fix='all', thick=YOKE_T)
    xe = L + BLOCK_SCREW_X
    # screw clamps plate <-> spacer / cradle rear block
    for s, bn in ((1, pn + '_L'), (-1, pn + '_R')):
        for xx, mate in ((xe, cn), (sx + 5.0, sn)):
            for zz in (5.0, -5.0):
                tie_screw(M, bn, mate, (xx, s * YOKE_IN, zz), (0, s, 0))
    # servo cases on the cradle walls
    if up:
        frs_el = P.FR_EL
        for s, fr in ((1, frs_el[0]), (-1, frs_el[1])):
            fl = case_patch(M, '', cn, fr, +1, WALL_T, None)
            M.rigid_patch('dist' + ('A' if s > 0 else 'B'), (L, s * PAIR_C, 0), [(cn, any_sel(*fl))])
        itf = Interface('dist', (L, 0, 0), ['distA', 'distB'], d=PAIR_C)
        masses = {'distA': SERVO_T, 'distB': SERVO_T}
    else:
        fl = []
        for sd in (+1, -1):
            fl += case_patch(M, '', cn, P.FR_WR, sd, WALL_T, None, gap=SLOT_CLEAR)
        M.rigid_patch('dist', (L, 0, 0), [(cn, any_sel(*fl))])
        itf = Interface('dist', (L, 0, 0), ['dist'])
        masses = {'dist': SERVO_T}
    return M, [itf], masses


def solve_unit(M, itfs, masses, tag=None, accel=True, orthotropic=True, comps=None):
    cases = fe.unit_cases(M, itfs, masses, accel=accel, comps=comps)
    steps = M.solve(cases, tag=tag or M.name, orthotropic=orthotropic)
    return fe.Solved(M, itfs, cases, steps)


# ======================================================================= single parts / smaller assemblies
def wrist_bracket_model(h=1.5, shape=None, tag='wrist_bracket'):
    b = body('wrist_bracket', shape, h=h)
    M = Model(tag, [b])
    horn_patch(M, 'prox_out', 'wrist_bracket', P.FR_WR_W, +1, ref=(0, HORN_FACE, 0), fix='all', thick=WB_OUT - WB_IN + 0.2)
    horn_patch(M, 'prox_idl', 'wrist_bracket', P.FR_WR_W, -1, ref=(0, -HORN_FACE, 0), fix=[1, 2, 3, 4, 6], thick=WB_OUT - WB_IN + 0.2)
    fl = case_patch(M, '', 'wrist_bracket', P.FR_ROLL, -1, WB_CROSS_X[1] - WB_CROSS_X[0], None)
    M.rigid_patch('dist', (ROLL_FACE_X, 0, 0), [('wrist_bracket', any_sel(*fl))])
    return M, [Interface('dist', (ROLL_FACE_X, 0, 0), ['dist'])], {'dist': SERVO_T}


def roll_link_model(h=1.5, frame=None, cover=None, tag='roll_link'):
    bf = body('gripper_frame', frame, h=h); bc = body('gripper_cover', cover, h=h)
    M = Model(tag, [bf, bc])
    horn_patch(M, 'prox', 'gripper_frame', P.FR_ROLL_R, +1, ref=(0, 0, 0), fix='all', thick=4.0)
    thick = FLOOR_Z[1] - FLOOR_Z[0]
    fl = case_patch(M, '', 'gripper_frame', P.FR_GRIP, +1, thick, None)
    M.rigid_patch('servo', (PIVOT_L[0], PIVOT_L[1], 0), [('gripper_frame', any_sel(*fl))])
    c0, c1 = COVER_Z
    ax = (PIVOT_R[0], PIVOT_R[1])
    M.rigid_patch('axle', (PIVOT_R[0], PIVOT_R[1], 0),
                  [('gripper_frame', cyl_sel((ax[0], ax[1], FLOOR_Z[0]), (0, 0, 1), 2.4, -0.1, FLOOR_Z[1] - FLOOR_Z[0] + 0.1)),
                   ('gripper_cover', cyl_sel((ax[0], ax[1], c0), (0, 0, 1), 3.4, -0.1, c1 - c0 + 0.1))])
    for (qx, qy) in GRIP_POSTS:
        M.tie_circle('gripper_cover', 'gripper_frame', (qx, qy, c0), (0, 0, 1), 3.0, name=f'POST{len(M.ties)}')
    M.rigid_patch('cam', (40.0, 0, c1 + 4), [('gripper_cover', box_sel((38.0, -13, c1 - 0.01), (44.0, 13, c1 + 8.0)))])
    return M, [Interface('jawL', (PIVOT_L[0], PIVOT_L[1], 0), ['servo']), Interface('jawR', (PIVOT_R[0], PIVOT_R[1], 0), ['axle'])], \
        {'servo': SERVO_T, 'cam': 21e-6}


def finger_model(side, h=2.0, shape=None, tag=None):
    name = 'finger_L' if side < 0 else 'finger_R'
    b = body(name, shape, h=h, refine=[((0, 0, -6.5), 13.0, 0.8)])
    M = Model(tag or name, [b])
    fz0, fz1 = FINGER_Z
    gy = 12.0 if side < 0 else -12.0          # pitch point of the mesh, in this finger's pivot frame (partner pivot is 24 mm away)
    gp = np.array([0.0, gy, 0.5 * (fz0 + fz1)])
    # mesh patch: tooth flank nodes within 1.3 mm of the pitch point (z across the gear)
    gsel = lambda Pn: (np.linalg.norm(Pn[:, :2] - gp[:2], axis=1) <= 1.4) & (Pn[:, 2] >= fz0 - 1e-6) & (Pn[:, 2] <= fz1 + 1e-6) & (np.linalg.norm(Pn[:, :2], axis=1) > 10.0)
    px, py = PIVOT_L; bb = P.pad_beta()
    u = np.array([math.cos(bb), math.sin(bb)])
    T = np.array([PAD['tip_x'] - px, -py])
    pc = T - 8.0 * u
    pc = np.array([pc[0], pc[1] if side < 0 else -pc[1]])
    tsel = lambda Pn: (np.linalg.norm(Pn - np.array([pc[0], pc[1], 0.0]), axis=1) <= 4.0)
    if side < 0:
        horn_patch(M, 'horn', name, P.FR_GRIP_J, +1, ref=(0, 0, fz0), fix='all', thick=fz1 - fz0 + 0.1)
        M.rigid_patch('gear', (0, gy, gp[2]), [(name, gsel)])
        itfs = [Interface('tip', (pc[0], pc[1], 0), ['pad']), Interface('gear', gp, ['gear'])]
    else:
        # v3: the right finger carries its own pin (d 6.9) that stands into the cover's blind bore: the pin's cylinder surface inside the bore is the support (all but the rotation about z)
        pp = PIVOT_PIN; zb0 = COVER_Z[0]; zb1 = COVER_Z[1] - 0.8 - pp['top_gap'] - 0.4
        psel = lambda Pn: (np.abs(np.hypot(Pn[:, 0], Pn[:, 1]) - pp['d'] / 2) <= 0.06) & (Pn[:, 2] >= zb0 - 1e-6) & (Pn[:, 2] <= zb1 + 1e-6)
        M.rigid_patch('pivot', (0, 0, gp[2]), [(name, psel)], fix=[1, 2, 3, 4, 5])
        M.rigid_patch('gear', (0, gy, gp[2]), [(name, gsel)], fix='all')
        itfs = [Interface('tip', (pc[0], pc[1], 0), ['pad'])]
    M.rigid_patch('pad', (pc[0], pc[1], 0), [(name, tsel)])
    return M, itfs, {}, dict(pc=pc, gp=gp)


def turntable_model(h=1.5, shape=None, tag='turntable'):
    b = body('turntable', shape, h=h)
    M = Model(tag, [b])
    p0, p1 = TURNTABLE['plate']
    M.rigid_patch('hub', (0, 0, p0), [('turntable', any_sel(cyl_sel((0, 0, p0), (0, 0, 1), 5.75, -0.05, 0.05),
                                                          cyl_sel((0, 0, p0), (0, 0, 1), 4.3, -0.05, TURNTABLE['socket_top'] - p0 + 0.05)))], fix='all')
    for s in (1, -1):
        fr = P.FR_SH[0 if s > 0 else 1]
        fl = case_patch(M, '', 'turntable', fr, +1, WALL_T, None)
        M.rigid_patch('dist' + ('A' if s > 0 else 'B'), (0, s * PAIR_C, H_SHOULDER), [('turntable', any_sel(*fl))])
    return M, [Interface('dist', (0, 0, H_SHOULDER), ['distA', 'distB'], d=PAIR_C)], {'distA': SERVO_T, 'distB': SERVO_T}


def _wall_sel(theta_deg, rmin, rmax, z0, z1, tol=0.15):
    th = math.radians(theta_deg); c, s = math.cos(th), math.sin(th)

    def f(Pn):
        r = np.hypot(Pn[:, 0], Pn[:, 1])
        d = -s * Pn[:, 0] + c * Pn[:, 1]; a = c * Pn[:, 0] + s * Pn[:, 1]
        return (r >= rmin - 1e-6) & (r <= rmax + 1e-6) & (np.abs(d) <= tol) & (a > 0) & (Pn[:, 2] >= z0 - 1e-6) & (Pn[:, 2] <= z1 + 1e-6)
    return f


def coupler_model(sgn=+1, h=0.9, tag=None, one=False):
    c = COUPLER
    b = body('horn_coupler', h=h, hmin=0.3)
    M = Model(tag or f'horn_coupler_{"p" if sgn > 0 else "n"}', [b])
    z1 = c['z0'] + c['t']
    pts = [(6 * math.cos(math.radians(a)), 6 * math.sin(math.radians(a)), c['z0']) for a in (0, 90, 180, 270)]
    M.rigid_patch('horn', (0, 0, c['z0']), [('horn_coupler', any_sel(*[cyl_sel(p, (0, 0, 1), 2.6, -0.05, c['t'] + 0.05) for p in pts]))], fix='all')
    fl = [_wall_sel(a + sgn * c['dog_half_deg'], c['dog_r'][0], c['dog_r'][1], z1, z1 + c['dog_h']) for a in ((45,) if one else (45, 225))]
    if one:       # ONE dog carries the whole torque (axis offset larger than the clearance): force on its loaded wall, reaction through the horn bolts
        phi = math.radians(45 + sgn * c['dog_half_deg']); rm = 0.5 * (c['dog_r'][0] + c['dog_r'][1])
        ref = (rm * math.cos(phi), rm * math.sin(phi), z1 + c['dog_h'] / 2)
        M.rigid_patch('dogs', ref, [('horn_coupler', any_sel(*fl))])
        return M, [Interface('d1', ref, ['dogs'])], {}
    M.rigid_patch('dogs', (0, 0, z1), [('horn_coupler', any_sel(*fl))])
    return M, [Interface('dist', (0, 0, z1), ['dogs'])], {}


def yaw_shaft_model(sgn=+1, h=0.9, tag=None, one=False):
    s = SHAFT
    b = body('yaw_shaft', h=h, hmin=0.3)
    M = Model(tag or f'yaw_shaft_{"p" if sgn > 0 else "n"}', [b])
    zt = rel(TOWER['upper_bearing'][1])
    flats = lambda Pn: (np.abs(Pn[:, 0]) >= s['d_flat'] / 2 - 0.02) & (Pn[:, 2] >= zt - 1e-6) & (Pn[:, 2] <= s['top'] + 1e-6)
    M.rigid_patch('top', (0, 0, zt), [('yaw_shaft', flats)], fix='all')
    z0 = s['z_bot']
    fl = [_wall_sel(a + sgn * 25.0, s['notch_r'], 11.0, z0, z0 + s['notch_h']) for a in ((45,) if one else (45, 225))]
    if one:
        # one dog loads the shaft sideways: the two 608 bearings (journal r 3.98, lower z 42..49, upper z 53..60 rel) carry that radial force, the D flats carry the torque
        for nm, (za, zb) in (('brgL', TOWER['lower_bearing']), ('brgU', TOWER['upper_bearing'])):
            zm = rel(0.5 * (za + zb))
            selb = lambda Pn, za=rel(za), zb=rel(zb): (np.abs(np.hypot(Pn[:, 0], Pn[:, 1]) - (B608['d'] / 2 - 0.02)) <= 0.06) & (Pn[:, 2] >= za - 1e-6) & (Pn[:, 2] <= zb + 1e-6)
            M.rigid_patch(nm, (0, 0, zm), [('yaw_shaft', selb)], fix=[1, 2])
        phi = math.radians(45 + sgn * 25.0); rm = 0.5 * (COUPLER['dog_r'][0] + COUPLER['dog_r'][1])
        ref = (rm * math.cos(phi), rm * math.sin(phi), z0 + s['notch_h'] / 2)
        M.rigid_patch('dogs', ref, [('yaw_shaft', any_sel(*fl))])
        return M, [Interface('d1', ref, ['dogs'])], {}
    M.rigid_patch('dogs', (0, 0, z0), [('yaw_shaft', any_sel(*fl))])
    return M, [Interface('dist', (0, 0, z0), ['dogs'])], {}


def tower_upper_model(h=1.5, tag='tower_upper'):
    b = body('tower_upper', h=h)
    M = Model(tag, [b])
    t = TOWER
    zf0, zf1 = rel(t['top']), rel(t['top'] + t['flange_t'])
    for k, (px, py) in enumerate(t['cols']):
        M.rigid_patch(f'screw{k}', (px, py, zf0), [('tower_upper', cyl_sel((px, py, zf0), (0, 0, 1), 3.4, -0.05, zf1 - zf0 + 0.05))], fix='all')
    zl = (rel(t['lower_bearing'][0]), rel(t['lower_bearing'][1])); zu = (rel(t['upper_bearing'][0]), rel(t['upper_bearing'][1]))
    rb = B608['bore_fit'] / 2
    for nm, (a, b2) in (('blo', zl), ('bup', zu)):
        M.rigid_patch(nm, (0, 0, 0.5 * (a + b2)), [('tower_upper', cyl_sel((0, 0, a), (0, 0, 1), rb + 0.05, -0.05, b2 - a + 0.05))])
    zlo, zup = 0.5 * sum(zl), 0.5 * sum(zu)
    return M, [Interface('lo', (0, 0, zlo), ['blo']), Interface('up', (0, 0, zup), ['bup'])], {}, dict(zlo=zlo, zup=zup)
