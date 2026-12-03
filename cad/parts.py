"""Printable parts. Each function returns a CadQuery shape in its LINK frame (see params.py)."""
import math
import numpy as np
import cadquery as cq
from params import *
from lib import *
import shoulder as SHD

X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
NX, NY, NZ = (-1, 0, 0), (0, -1, 0), (0, 0, -1)

# ---------------- servo frames (in the frame of the link that HOLDS the servo case) ----------------
FR_YAW = Frame((0, 0, YAW_SERVO_MID), Y=X, Z=Z)                      # base frame
FR_SH = [Frame((SH_PINION_X, s * PAIR_C, H_SHOULDER), Y=NX, Z=(0, s, 0)) for s in (1, -1)]   # yaw-link frame: the v2 pair (centres +-15, horns OUTWARD), case turned to extend FORWARD from the horn axis (local Y = -x)
FR_EL = [Frame((L2, s * PAIR_C, 0), Y=X, Z=(0, s, 0)) for s in (1, -1)]           # upper-arm frame
FR_WR = Frame((L3, 0, 0), Y=X, Z=Y)                                   # forearm frame
FR_ROLL = Frame((ROLL_MID_X, 0, 0), Y=Z, Z=X)                         # wrist frame
FR_GRIP = Frame((PIVOT_L[0], PIVOT_L[1], GRIP_SERVO_Z), Y=X, Z=Z)    # roll frame: axis up, case toward the roll horn

# same servos seen from the link that is driven by their horns
FR_EL_F = [Frame((0, s * PAIR_C, 0), Y=X, Z=(0, s, 0)) for s in (1, -1)]    # forearm frame
FR_WR_W = Frame((0, 0, 0), Y=X, Z=Y)                                         # wrist frame
FR_ROLL_R = Frame((-HORN_FACE, 0, 0), Y=Z, Z=X)                              # roll frame
FR_GRIP_J = Frame((0, 0, GRIP_SERVO_Z), Y=X, Z=Z)                           # left-finger frame (origin on its pivot)


def sector_xy(r0, r1, a_deg, half_deg, z0, z1, n=12):
    a0 = math.radians(a_deg - half_deg); a1 = math.radians(a_deg + half_deg)
    pts = [(r1 * math.cos(a0 + (a1 - a0) * i / n), r1 * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]
    pts += [(r0 * math.cos(a1 - (a1 - a0) * i / n), r0 * math.sin(a1 - (a1 - a0) * i / n)) for i in range(n + 1)]
    return prism_xy(pts, z0, z1)


def hex_xy(af, z0, z1, cx=0.0, cy=0.0):
    r = af / math.sqrt(3)
    pts = [(cx + r * math.cos(math.radians(30 + 60 * i)), cy + r * math.sin(math.radians(30 + 60 * i))) for i in range(6)]
    return prism_xy(pts, z0, z1)


def d_prism(r, flat, z0, z1, off=0.0):
    """The double-D outline (circle r with two flats at +-flat), grown by off, as a prism from z0 to z1 (x/y centred on 0)."""
    from shapely.geometry import Point, box as sbox
    g = Point(0, 0).buffer(r + off, 48).intersection(sbox(-flat - off, -r - 2, flat + off, r + 2))
    return prism_xy(list(g.exterior.coords)[:-1], z0, z1)


# =====================================================================================
# BASE (fixed)
# =====================================================================================
def _plate_outline(z0, z1):
    """Plate: nose disc segment (BASE_OUTLINE with its rear end pulled in to overlap the bar) z0..z1, fused with the thick rear bar."""
    xr = BAR['x'][1] - 2.0
    pts = [(xr, y) if x < xr else (x, y) for (x, y) in BASE_OUTLINE]
    ded = []
    for p in pts:
        if not ded or p != ded[-1]:
            ded.append(p)
    nose = cq.Workplane('XY', origin=(0, 0, z0)).polyline(ded).close().extrude(z1 - z0).val()
    bar = rrect_xy(BAR['x'][0], BAR['x'][1], BAR['y'][0], BAR['y'][1], z0, z0 + REAR_T, BAR['r'])
    return nose.fuse(bar).clean()


def base_block():
    """Base v2: one flat print. 5 mm plate (narrow nose, wide rear bar) + tower core around the yaw servo pocket
    + column around the mast socket + two rear gussets. Block top (z = 46) is where tower_upper sits."""
    bk = BLOCK; top = bk['top']
    t = TOWER; cr = CORE; mc = MAST_COL
    cx0, cx1 = t['cav_x']; cy = t['cav_y']
    adds = [_plate_outline(0, PLATE_T),
            rrect_xy(cr['x'][0], cr['x'][1], cr['y'][0], cr['y'][1], 0, top, cr['r']),
            rrect_xy(mc['x'][0], mc['x'][1], mc['y'][0], mc['y'][1], 0, top, mc['r'])]
    g = GUSSET                                                        # webs on the core's rear face (x = CORE x0): triangle in x-z
    for gy in g['y']:
        x0 = cr['x'][0]
        adds.append(prism_xz([(x0 + 1.0, PLATE_T - 0.5), (x0 - g['L'], PLATE_T - 0.5), (x0 + 1.0, PLATE_T - 0.5 + g['H'])],
                             gy - g['t'] / 2, gy + g['t'] / 2))
    cuts = [box((cx0 - 8.0, -cy, rel(t['floor_t'])), (cx1, cy, top + 1)),   # yaw servo pocket (+8 mm behind the case for an end plug)
            cyl((0, 0, rel(28.0)), Z, YAWO['cup_r'], top + 1 - rel(28.0)),   # round cup for the yaw coupler (hub teeth, cross disc, shaft flange + offsets)
            cyl((0, 0, rel(t['floor_t']) - 4.0), Z, 8.5, 5.0),             # recess for the servo's idler horn
            cyl((0, 0, rel(t['floor_t']) - 6.5), Z, 4.0, 2.51)]            # 2.5 mm deeper in its centre: idler-horn screw head
    cuts += case_screws(FR_YAW, -1, YAW_CSK_WALL)   # M2x6 countersunk: seat 2.7 mm under the servo, 3.3 mm into the case
    for (hx, hy) in SERVO['holes']:                 # head bores from the bottom face up to the seats
        ps = FR_YAW.p(hx, hy, -HALF_T - YAW_CSK_WALL)
        cuts.append(cyl((ps[0], ps[1], -1.0), Z, M2_CSK_D / 2, ps[2] + 1.0))
    zn = top - TOWER_NUT_DEPTH                                              # tower_upper screws: M3x12 socket head + captive nut
    x1 = cr['x'][1]
    for (px, py) in t['cols']:
        cuts.append(cyl((px, py, top + 1), NZ, M3_CLEAR / 2, 15.0))         # clearance hole down to top - 14 (screw tip at top - 8)
        if px < 0:      # rear pair: the nut slides in from the servo pocket (behind the case, above it)
            cuts += m3_nut_slot((px, py, zn), NZ, (0, -math.copysign(1, py), 0), abs(py) - cy)
        else:           # front pair: the nut slides in from the front face
            cuts += m3_nut_slot((px, py, zn), NZ, X, x1 - px)
    # mast socket, 40 mm deep. Two M3x12 socket heads from the column's back face press the tube; captive nuts 1.5 mm from the socket,
    # dropped in from the top. The screws sit 4 mm either side of the centre line so the two nut channels don't overlap.
    mx, my = MAST_XY; hw = TUBE_FIT / 2
    cuts.append(box((mx - hw, my - hw, Z0), (mx + hw, my + hw, top + 1)))
    xn = mx - hw - MAST_CLAMP_WALL - M3_NUT_SLOT_T / 2
    xb = mc['x'][0]                                                         # head seat = column back face; tip ends 1 mm past the tube face
    for zz, dy in ((Z0 + 30, MAST_CLAMP_DY), (Z0 + 12, -MAST_CLAMP_DY)):
        cuts.append(cyl((xb - 1, my + dy, zz), X, M3_CLEAR / 2, mx - hw + 1 - (xb - 1)))
        cuts += m3_nut_slot((xn, my + dy, zz), X, Z, top - zz)
    # cable channels: from the pocket out through the core's side walls (open at the top)
    for sg in (1, -1):
        ya, yb = sg * (cy - 1.0), sg * (cr['y'][1] + 1.0)
        cuts.append(box((-23.0, min(ya, yb), rel(6.0)), (-11.0, max(ya, yb), top + 1)))
        # zip-tie slots in the plate where the cable comes out, for strain relief (a tie runs along x between the pair)
        for xs in (-24.0, -11.0):
            cuts.append(box((xs - 0.9, sg * 41.0 - 2.1, -1.0), (xs + 0.9, sg * 41.0 + 2.1, PLATE_T + 1.0)))
    for (hx, hy) in CLAMP_HOLES:                                            # holes for wood screws into the desk, heads sunk in the plate
        cuts.append(cyl((hx, hy, -1.0), Z, CLAMP_HOLE_D / 2, REAR_T + 2.0))
        ht = REAR_T if hx < BAR['x'][1] else PLATE_T
        cuts.append(cyl((hx, hy, PLATE_T - CLAMP_HEAD_DEPTH), Z, CLAMP_HEAD_D / 2, ht - PLATE_T + CLAMP_HEAD_DEPTH + 1.0))
    return build(adds, cuts)


def tower_upper():
    t = TOWER
    zf0, zf1 = rel(t['top']), rel(t['top'] + t['flange_t'])
    adds = [rrect_xy(-33.5, 18.5, -19.5, 19.5, zf0, zf1, 4.5),
            cyl((0, 0, zf0), Z, t['housing_d'] / 2, rel(t['upper_bearing'][1]) - zf0)]
    b = B608
    cuts = [cyl((0, 0, zf0 - 0.1), Z, b['bore_fit'] / 2, rel(t['lip'][0]) - zf0 + 0.1),
            cyl((0, 0, rel(t['lip'][0]) - 0.1), Z, 19.5 / 2, 4.2),   # 1.3 mm lip: prints flange-down
            cyl((0, 0, rel(t['upper_bearing'][0])), Z, b['bore_fit'] / 2, 7.2)]
    rb, ch, zt = b['bore_fit'] / 2, 0.4, rel(t['upper_bearing'][1])
    cuts += [cone((0, 0, zf0 - 0.1), Z, rb + ch + 0.1, rb, ch + 0.1),      # 0.4 x 45 deg entry chamfers: lower bore on the bed side,
             cone((0, 0, zt - ch), Z, rb, rb + ch + 0.1, ch + 0.1)]        # upper bore at the top
    for (px, py) in t['cols']:
        cuts += m3_cb((px, py, zf1), Z, t['flange_t'], cb=0)              # M3x12 socket heads into captive nuts in the base
    cuts.append(box((-33.6, -4, zf0 - 1), (-30.5, 4, zf1 + 1)))   # zip-tie slot for the arm cable loop
    return build(adds, cuts)


# =====================================================================================
# YAW LINK
# =====================================================================================
def _teeth(xr, yr, er, rmax, z0, z1):
    """four tooth blocks (x in +-xr, |y| in yr) closed by an end wall (x in +-er, |y| <= yr[1]) at each end, all cut to the circle rmax: two U pockets, one per stub"""
    out = None
    for sx in (1, -1):
        xs = sorted((sx * xr[0], sx * er[1]))
        yy = yr[1]
        blk = None
        for sy in (1, -1):
            ys = sorted((sy * yr[0], sy * yr[1]))
            t = box((min(sx * xr[0], sx * er[0]), ys[0], z0), (max(sx * xr[0], sx * er[0]), ys[1], z1))
            blk = t if blk is None else blk.fuse(t)
        ew = box((min(sx * er[0], sx * er[1]), -yy, z0), (max(sx * er[0], sx * er[1]), yy, z1))
        blk = blk.fuse(ew).intersect(cyl((0, 0, z0 - 1), Z, rmax, z1 - z0 + 2))
        out = blk if out is None else out.fuse(blk)
    return out


def _teeth_y(xr, yr, er, rmax, z0, z1):
    """the same with x and y swapped (shaft teeth: pairs on the y axis)"""
    t = _teeth(yr, xr, er, rmax, z0, z1)
    return t.rotate((0, 0, 0), (0, 0, 1), 90)


def horn_coupler():
    """Hub on the yaw servo horn: disc + two tooth pairs on the x axis (they straddle the cross disc's x stubs)."""
    c = COUPLER
    z0 = c['z0']; z1 = z0 + c['t']
    adds = [cyl((0, 0, z0), Z, c['d'] / 2, c['t']), _teeth(c['tooth_x'], c['tooth_y'], c['end_x'], c['rmax'], z1 - 0.01, c['tooth_top'])]
    cuts = [cyl((0, 0, z0 - 1), Z, SERVO['horn_center_d'] / 2, c['t'] + 2)]
    for a in (0, 90, 180, 270):
        x = 6 * math.cos(math.radians(a)); y = 6 * math.sin(math.radians(a))
        cuts += m2_csk((x, y, z1), Z, c['t'])
    return build(adds, cuts)


def yaw_cross():
    """Floating cross disc of the yaw coupler: x stubs in the hub's tooth pairs, y stubs in the shaft's. Prints flat."""
    o = YAWO; z0, z1 = o['z']
    d = cyl((0, 0, z0), Z, o['r'], z1 - z0)
    for ang in (0, 90):
        st = box((-o['stub_r'], -o['stub_w'] / 2, z0), (o['stub_r'], o['stub_w'] / 2, z1))
        d = d.fuse(st.rotate((0, 0, 0), (0, 0, 1), ang))
    return build([d], [])


def yaw_shaft():
    s = SHAFT
    adds = [cyl((0, 0, s['z_bot']), Z, s['body_d'] / 2, s['body_top'] - s['z_bot']),
            cyl((0, 0, s['collar'][0] - 0.01), Z, s['collar_d'] / 2, s['collar'][1] - s['collar'][0] + 0.01),
            cyl((0, 0, s['collar'][1] - 0.01), Z, B608['d'] / 2 - 0.02, s['top'] - s['collar'][1] + 0.01),
            _teeth_y(s['tooth_x'], s['tooth_y'], s['end_y'], s['rmax'], s['tooth_z0'], s['z_bot'] + 0.01)]
    cuts = [cyl((0, 0, s['z_bot'] - 1), Z, M3_CLEAR / 2, s['top'] - s['z_bot'] + 2),
            cyl((0, 0, s['z_bot'] - 1), Z, s['recess_d'] / 2, s['nut'][0] - s['z_bot'] + 1),
            hex_xy(M3_NUT_AF, s['nut'][0] - 0.01, s['nut'][1])]
    zt = rel(TOWER['upper_bearing'][1])
    for sx in (1, -1):
        cuts.append(box((sx * s['d_flat'] / 2 if sx > 0 else -10, -10, zt), (10 if sx > 0 else -s['d_flat'] / 2, 10, s['top'] + 1)))
    return build(adds, cuts)


def bearing_spacer():
    sp = SPACER_608
    zc = rel((TOWER['lip'][0] + TOWER['lip'][1]) / 2)
    return build([cyl((0, 0, zc - sp['L'] / 2), Z, sp['od'] / 2, sp['L'])],
                 [cyl((0, 0, zc - sp['L']), Z, sp['id'] / 2, 2 * sp['L']),
                  bore_chamfer((0, 0, zc - sp['L'] / 2), Z, sp['id'] / 2, 0.3)])    # prints standing: 0.3 mm chamfer cancels the elephant foot


def top_washer():
    """1 mm washer between the upper bearing's inner race and the turntable (keeps the turntable flat)."""
    r0, r1 = TURNTABLE['ring']
    return build([cyl((0, 0, r0), Z, B608['inner_race_od'] / 2, r1 - r0)],
                 [cyl((0, 0, r0 - 1), Z, SPACER_608['id'] / 2, 3),
                  bore_chamfer((0, 0, r0), Z, SPACER_608['id'] / 2, 0.3)])


def turntable(foot_y0=29.0, wall_ext=True, win=(6.0, 22.0), wall_ext_top=None, fil=2.5, deck=(-10.5, 8.0, 4.0), gusset=True):
    """v3 turntable (second layout): the v2 plate on the yaw bearing (z 67..73, half width 29 under the servo walls, 28 in front of them so the arm's gear web,
    which sweeps beside it at |y| >= 29.5, has 1.5 mm), the two shoulder servos behind the hub with their cases extending FORWARD from the horn axis (cradle walls
    |y| 26.5..29 on the horn faces, v2 style), pads under the cases, and a rear beam (x -72..-54, |y| <= 65, z 67..80) that carries the two cheeks'
    feet. Everything sits on the plate: prints plate down, no supports."""
    tt = TURNTABLE; s = SH_Y; H = H_SHOULDER
    p0, p1 = tt['plate']; zt = p1
    xr0 = SH_BEAM_X[1]
    adds = [rrect_xy(xr0 - 1.0, -10.0, -PAIR_CASE_OUT - WALL_T, PAIR_CASE_OUT + WALL_T, p0, p1, 4.0),      # plate under the servos and walls (half width 29.0)
            rrect_xy(-12.0, tt['x'][1] + 5.0, -28.0, 28.0, p0, p1, 4.0),                              # hub part (half width 28.0): 19 in front of the yaw axis
            box((SH_BEAM_X[0], -s['cheek_out'], p0), (SH_BEAM_X[1] + 0.01, s['cheek_out'], p1))]               # rear beam (plate thickness across)
    for sg in (1, -1):                                                                                   # raised feet of the beam under the cheeks (|y| 33 .. 65, z to 80)
        fy = sorted((sg * foot_y0, sg * s['cheek_out']))
        adds.append(box((SH_BEAM_X[0], fy[0], p0), (SH_BEAM_X[1] + 0.01, fy[1], SH_BEAM_TOP)))
    if deck:                                                                                             # hub deck: the plate between the cradle walls' front ends and the yaw hub, thickened upward (box section with the walls)
        adds.append(box((deck[0], -PAIR_CASE_OUT - 0.01, p1 - 0.01), (deck[1], PAIR_CASE_OUT + 0.01, p1 + deck[2])))
        # (the gusset below joins each cradle wall's front end to the deck, so the walls' moment goes into a continuous deep section)
    cuts = []
    for sg in (1, -1):
        yin, yout = sg * PAIR_CASE_OUT, sg * (PAIR_CASE_OUT + WALL_T)
        wy = sorted((yin, yout))
        adds.append(box((SH_BEAM_X[1] - 0.01, wy[0], p0), (SH_PINION_X + 24.5 + 0.5, wy[1], H + 11.0)))        # cradle wall, from the beam to the case's front end (+0.5)
        if wall_ext:                                                                                        # wall continued rearward over the beam: the cheek's moment goes into the deep wall
            adds.append(box((SH_BEAM_X[0], wy[0], p0), (SH_BEAM_X[1] + 0.01, wy[1], wall_ext_top or H + 11.0)))
        if fil > 0:                                                                                         # fillet along the inner root of the wall, in front of the pad (under the case, which starts at z 76.5)
            adds.append(prism_yz([(sg * (PAIR_CASE_OUT - fil), zt - 0.01), (sg * (PAIR_CASE_OUT + 0.01), zt - 0.01), (sg * (PAIR_CASE_OUT + 0.01), zt + fil)], SH_PINION_X + 24.5 - 12.0 - 0.01, SH_PINION_X + 24.5 + 0.5))
        if deck and gusset:                                                                                 # sloping continuation of the wall over the deck (no sharp step in the wall's front end)
            xw = SH_PINION_X + 24.5 + 0.5
            ya, yb = sorted((sg * (PAIR_CASE_OUT - 0.5), yout))
            adds.append(prism_xz([(xw - 0.5, H + 11.0), (xw - 0.5, p0), (deck[1], p0), (deck[1], p1 + deck[2]), (xw + 6.0, p1 + deck[2] + 6.0)], ya, yb))
        py = sorted((sg * 4.0, yin))
        adds.append(box((SH_PINION_X - 9.0, py[0], zt - 0.01), (SH_PINION_X + 24.5 - 12.0, py[1], zt + PAD_H)))   # pad under the case (x -45.4 .. -24)
    for fr in FR_SH:
        cuts += horn_clear(fr, +1, WALL_T)
        cuts += case_screws(fr, +1, WALL_T)
    for sg in (1, -1):
        cuts += SHD.cheek_nut_cuts(sg)
        cuts.append(SHD.beam_groove(sg))
        # plug / cable notch under the front end of each case (the base's cable channels run right below it, x -23 .. -11)
        wa, wb = win
        pts = [(sg * wa, zt + 0.5), (sg * wa, p0 - 1), (sg * wb, p0 - 1), (sg * wb, zt + 0.5), (sg * (wb - 5), zt + 5.5), (sg * (wa + 5), zt + 5.5)]
        cuts.append(prism_yz(pts, -22.0, -11.9))
    # hub: double-D socket and bolt hole (as v2); the bolt head stands on the plate (nothing sweeps over it any more)
    dsock = cyl((0, 0, p0 - 0.1), Z, 8.25 / 2, tt['socket_top'] - p0 + 0.1)
    dsock = dsock.intersect(box((-SHAFT['d_flat'] / 2 - 0.1, -6, tt['ring'][0] - 1), (SHAFT['d_flat'] / 2 + 0.1, 6, tt['socket_top'] + 1)))
    cuts.append(dsock)
    fl = SHAFT['d_flat'] / 2 + 0.1
    cuts += [d_prism(8.25 / 2, fl, p0 - 0.1, p0 + 0.2, 0.3), d_prism(8.25 / 2, fl, p0 + 0.19, p0 + 0.4, 0.15)]   # elephant-foot relief on the bed side
    cuts.append(cyl((0, 0, tt['ring'][0] - 1), Z, M3_CLEAR / 2, 20))
    if deck:
        cuts.append(cyl((0, 0, p1 - 0.01), Z, 4.4, deck[2] + 1.0))                                         # the bolt head stays on the plate top, in a pocket in the deck
    return build(adds, cuts)


def shoulder_cheek(side):
    return SHD.cheek(side)


# =====================================================================================
# UPPER ARM
# =====================================================================================
def yoke_nut(x, s, zz, x_face):
    """M3x12 socket head from a link plate's outer face (|y| = YOKE_OUT, tip at |y| 21.5) into a captive M3 nut
    (replaces a heat-set insert). The nut slides in from the -x face at x = x_face; clearance hole from
    |y| = YOKE_IN to |y| = 20 (1.5 mm past the tip)."""
    n = (0, -s, 0)
    cuts = m3_nut_slot((x, s * YOKE_NUT_Y, zz), n, NX, x - x_face)
    cuts.append(cyl((x, s * (YOKE_IN + 1.0), zz), n, M3_CLEAR / 2, YOKE_IN + 1.0 - 20.0))
    return cuts


def link_plate(side, L, fr_horn, spacer_x, extra_adds=(), extra_cuts=(), hub_r=HUB_R):
    y0, y1 = (YOKE_IN, YOKE_OUT) if side > 0 else (-YOKE_OUT, -YOKE_IN)
    xe = L + BLOCK_SCREW_X
    adds = [slot_plate_xz([(0, 0, hub_r), (xe, 0, LINK_H / 2)], y0, y1)]
    yo = y1 if side > 0 else y0
    n = (0, side, 0)
    cuts = horn_pattern_csk(fr_horn, +1, YOKE_T) if fr_horn is not None else []
    for xx in (xe, spacer_x + 5.0):
        for zz in (5.0, -5.0):
            cuts += m3_cb((xx, yo, zz), n, YOKE_T, cb=0)
    # lightening slots
    for (a, b) in ((hub_r + 6, spacer_x - 6), (spacer_x + 16, xe - 9)):
        if b - a > 10:
            cuts.append(slot_plate_xz([(a, 0, 4.5), (b, 0, 4.5)], y0 - 1, y1 + 1))
    return build(adds + list(extra_adds), cuts + list(extra_cuts))


def upper_arm_plate(side):
    """v3: the plate no longer sits on a horn. It carries the 32T gear sector (teeth |y| 35..47) and the hub with the plate's 608 bearing pocket
    (one piece, torque goes tooth -> plate); it turns on the fixed pin of the outer cheek. Prints flat on its INNER face (|y| 29.5), no supports."""
    return link_plate(side, L2, None, SPACER_X0, extra_adds=SHD.plate_gear_adds(side), extra_cuts=SHD.plate_gear_cuts(side), hub_r=SHD.SH_HUB_R)


def forearm_plate(side):
    return link_plate(side, L3, FR_EL_F[0 if side > 0 else 1], SPACER_X0_FOREARM)


def link_spacer(x0=SPACER_X0):
    hw = YOKE_IN
    adds = [box((x0, -hw, -9), (x0 + 10, hw, 9))]
    cuts = [box((x0 - 1, -7, -4), (x0 + 11, 7, 4))]
    for s in (1, -1):
        cuts.append(box((x0 - 1, min(s * 9.5, s * 22), -6.5), (x0 + 11, max(s * 9.5, s * 22), 6.5)))
        for zz in (5, -5):
            cuts += yoke_nut(x0 + 5, s, zz, x0)                     # nuts slide in from the x0 face
    return build(adds, cuts)


def pair_cradle(L, extra_adds=(), extra_cuts=()):
    """Elbow cradle (holds the elbow pair) in the upper-arm frame."""
    frs = [Frame((L, s * PAIR_C, 0), Y=X, Z=(0, s, 0)) for s in (1, -1)]
    adds = []
    for s in (1, -1):
        yin, yout = s * PAIR_CASE_OUT, s * (PAIR_CASE_OUT + WALL_T)
        adds.append(box((L - 27.5, min(yin, yout), -12), (L + 11.5, max(yin, yout), 12)))
    adds.append(box((L - 27.5, -(PAIR_CASE_OUT + WALL_T), -12), (L + 11.5, PAIR_CASE_OUT + WALL_T, -10)))
    adds.append(box((L + BLOCK_X[0], -YOKE_IN, -12), (L + BLOCK_X[1], YOKE_IN, 10)))
    cuts = []
    for fr in frs:
        cuts += horn_clear(fr, +1, WALL_T)
        cuts += case_screws(fr, +1, WALL_T)
    for s in (1, -1):
        cuts.append(box((L - 25.0, min(s * 5, s * 25), -13), (L - 12.0, max(s * 5, s * 25), -9)))
        for zz in (5, -5):
            cuts += yoke_nut(L + BLOCK_SCREW_X, s, zz, L + BLOCK_X[0])   # nuts slide in from the rear face
    cuts.append(box((L + BLOCK_X[0] - 1, -7, -4), (L + BLOCK_X[1] + 2, 7, 4)))
    return build(adds + list(extra_adds), cuts + list(extra_cuts))


def elbow_cradle():
    return pair_cradle(L2)


# =====================================================================================
# FOREARM
# =====================================================================================
def wrist_cradle():
    L = L3
    fr = FR_WR
    adds = []
    trim = box((L - 40, -20, -12), (L + 20, 20, 12))
    for s in (1, -1):
        yin, yout = s * (HALF_T + SLOT_CLEAR), s * (HALF_T + SLOT_CLEAR + WALL_T)
        y0, y1 = min(yin, yout), max(yin, yout)
        w = box((L - 27.5, y0, -12), (L, y1, 12)).fuse(cyl((L, y0, 0), Y, WRIST_WALL_TRIM_R, y1 - y0)).intersect(trim)
        adds.append(w)
    adds.append(box((L - 27.5, -(HALF_T + SLOT_CLEAR + WALL_T), -12), (L + 5, HALF_T + SLOT_CLEAR + WALL_T, -10)))
    adds.append(box((L + BLOCK_X[0], -YOKE_IN, -12), (L + BLOCK_X[1], YOKE_IN, 10)))
    cuts = horn_clear(fr, +1, WALL_T) + horn_clear(fr, -1, WALL_T)
    cuts += case_screws(fr, +1, WALL_T, gap=SLOT_CLEAR) + case_screws(fr, -1, WALL_T, gap=SLOT_CLEAR)
    cuts.append(box((L - 25.0, -9, -13), (L - 12.0, 9, -9)))
    for s in (1, -1):
        for zz in (5, -5):
            cuts += yoke_nut(L + BLOCK_SCREW_X, s, zz, L + BLOCK_X[0])   # nuts slide in from the rear face
    cuts.append(box((L + BLOCK_X[0] - 1, -7, -4), (L + BLOCK_X[1] + 2, 7, 4)))
    return build(adds, cuts)


# =====================================================================================
# WRIST (pitch bracket carrying the roll servo)
# =====================================================================================
def wrist_bracket():
    cx0, cx1 = WB_CROSS_X
    zlo, zhi = -27.0, 12.0
    adds = []
    for s in (1, -1):
        y0, y1 = (WB_IN, WB_OUT) if s > 0 else (-WB_OUT, -WB_IN)
        adds.append(cyl((0, y0, 0), Y, HUB_R, y1 - y0))
        adds.append(prism_xz([(0, -HUB_R), (cx0 - 3, zlo), (cx1, zlo), (cx1, zhi), (0, HUB_R)], y0, y1))
        # side rails that stop the roll servo rocking
        r0, r1 = (10.2, 12.7) if s > 0 else (-12.7, -10.2)
        adds.append(box((cx1 - 0.01, r0, zlo), (cx1 + 12.0, r1, 8.0)))   # from the bed up
    adds.append(box((cx0, -WB_OUT, zlo), (cx1, WB_OUT, zhi)))
    cuts = horn_pattern_csk(FR_WR_W, +1, WB_OUT - WB_IN)
    cuts += horn_pattern_csk(FR_WR_W, -1, WB_OUT - WB_IN)
    cuts += horn_clear(FR_ROLL, -1, cx1 - cx0)
    cuts += case_screws(FR_ROLL, -1, cx1 - cx0)
    return build(adds, cuts)


# =====================================================================================
# ROLL LINK: gripper frame, cover with the camera, and the two fingers (JAW = left, JAW2 = right)
# =====================================================================================
def pad_beta():
    """Pad face angle (rad) at closed so the pads are parallel when PAD['parallel_at_mm'] apart."""
    px, py = PIVOT_L
    tx, ty = PAD['tip_x'] - px, -py
    lo, hi = 0.0, math.radians(30)
    for _ in range(60):
        b = (lo + hi) / 2
        cx = tx - PAD['len'] / 2 * math.cos(b); cy = ty - PAD['len'] / 2 * math.sin(b)
        y_open = -cx * math.sin(b) + cy * math.cos(b)              # pad centre after opening by b
        gap = -2 * (py + y_open)
        lo, hi = (b, hi) if gap < PAD['parallel_at_mm'] else (lo, b)
    return (lo + hi) / 2


def finger(side):
    """side -1 = left finger (driven, on the servo horn), +1 = right finger (on the bushing).
    Modelled in its own pivot frame (axes = roll frame), closed: fingertips touching on y = 0."""
    px, py = PIVOT_L
    b = pad_beta()
    u = np.array([math.cos(b), math.sin(b)]); n = np.array([math.sin(b), -math.cos(b)])   # left finger: face direction, outward
    T = np.array([PAD['tip_x'] - px, -py]); B = T - PAD['len'] * u; t = PAD['t']
    pad = [T, B, B + t * n, T - 6.0 * u + t * n, T + 1.5 * n]
    arm = [(-2.0, -8.0), (-2.0, 8.0), tuple(B), tuple(B + 10 * u), tuple(B + 10 * u + t * n), tuple(B + t * n)]
    m = (lambda pts: [(p[0], -p[1]) for p in pts]) if side > 0 else (lambda pts: [(p[0], p[1]) for p in pts])
    fz0, fz1 = FINGER_Z
    adds = [prism_xy(m([tuple(p) for p in pad]), PAD['z'][0], PAD['z'][1]),
            prism_xy(m(arm), fz0, fz1),
            cyl((0, 0, fz0), Z, 10.0, fz1 - fz0)]
    phase = 90.0 if side < 0 else -90.0 + 180.0 / GEAR['z']       # left: tooth toward the other pivot; right: a gap
    gp = gear_pts(GEAR['m'], GEAR['z'], GEAR['backlash'], phase)
    from shapely.geometry import Polygon as _Poly                  # first 0.3 mm of the teeth 0.3 mm smaller:
    gin = list(_Poly(gp).buffer(-0.3, join_style=2).exterior.coords)[:-1]   # stands in for a chamfer, eats the elephant foot
    adds += [prism_xy(gin, fz0, fz0 + 0.3), prism_xy(gp, fz0 + 0.29, fz1)]
    cuts = []
    for k in range(4):                                             # grip grooves across the pad face
        c = T - (4.0 + 6.0 * k) * u
        g = [c - 0.6 * u - 1.0 * n, c + 0.6 * u - 1.0 * n, c + 0.6 * u + 0.6 * n, c - 0.6 * u + 0.6 * n]
        cuts.append(prism_xy(m([tuple(p) for p in g]), PAD['z'][0] - 1, PAD['z'][1] + 1))
    if side < 0:
        cuts += horn_pattern_csk(FR_GRIP_J, +1, fz1 - fz0, recess=1.0, center_d=6.0)   # 4 x M2x6 countersunk (head 1 mm down: 4 mm of plate) + the horn centre screw (6 mm: keeps a web)
    else:                                                          # right finger: its own pivot pin, up into a blind bore in the cover
        pp = PIVOT_PIN
        ztop = COVER_Z[1] - 0.8 - pp['top_gap']                    # pin top, 0.3 mm under the bore's roof
        adds.append(cyl((0, 0, fz1 - 0.01), Z, pp['d'] / 2, ztop - 0.4 - fz1 + 0.01))
        adds.append(cone((0, 0, ztop - 0.4), Z, pp['d'] / 2, pp['d'] / 2 - 0.4, 0.4))
    return build(adds, cuts)


def gripper_frame():
    """Back plate on the roll horn, floor under the fingers, the gripper servo hanging under the floor."""
    y0, y1 = GRIP_Y
    f0, f1 = FLOOR_Z
    zb = GRIP_SERVO_Z - HALF_T                                    # servo bottom face
    ws = PIVOT_L[1] - SERVO['W'] / 2 - SLOT_CLEAR                  # servo outer side face (y), plus clearance
    floor = (cq.Workplane('XY', origin=((3.99 + GRIP_FRONT_X) / 2, (y0 + y1) / 2, f0))
             .rect(GRIP_FRONT_X - 3.99, y1 - y0).extrude(f1 - f0).edges('|Z and >X').fillet(6.0).val())
    adds = [box((0, y0, zb - 1.0), (4, y1, 10.0)),                 # back plate on the roll horn
            floor,
            box((3.99, ws - WALL_T, zb), (40.0, ws, f0 + 0.01)),   # side wall on the servo's outer face
            box((3.99, y1 - 2.5, f0 - 8.0), (40.0, y1, f0 + 0.01))]  # stiffening rib on the open side
    for (qx, qy) in GRIP_POSTS:                                     # cover posts, joined to the back plate (prints on its back)
        adds.append(box((3.99, qy - 4.0, f1 - 0.01), (qx + 3.5, qy + 4.0, COVER_Z[0])))
    cuts = horn_pattern_csk(FR_ROLL_R, +1, 4.0)                     # 4 x M2x6 countersunk, driven along +x before the fingers go in
    cuts += horn_clear(FR_GRIP, +1, f1 - f0)
    cuts += case_screws(FR_GRIP, +1, f1 - f0)                       # from the top of the floor into the servo
    cuts.append(box((-1.0, ws + 1.0, zb + 4.0), (4.5, -3.0, f0 - 3.0)))  # window in the back plate if your servo's plug is on its end face
    zt = COVER_Z[1] + POST_BOSS - 12.0                              # tip of the M3x12 cover screw, head on the 2 mm boss (-10.85, inside the floor)
    for (qx, qy) in GRIP_POSTS:                                     # captive nut, slides in from the post's +x face
        cuts += m3_nut_slot((qx, qy, GRIP_POST_NUT_Z), NZ, X, 3.5)
        cuts.append(cyl((qx, qy, COVER_Z[0] + 1.0), NZ, M3_CLEAR / 2, COVER_Z[0] + 1.0 - (zt - 0.55)))   # 0.55 mm of free hole past the tip (floor bottom z -12.0: 0.6 mm left)
    cuts.append(box((7.0, ws - WALL_T - 1, zb + 5), (19.0, ws + 1, f0 - 4)))   # cable window (plug end of the servo)
    return build(adds, cuts)


CAM_C = (46.0, 0.0, COVER_Z[1] + 19.0)      # OV5647 board plate centre (roll frame)


def cam_frame():
    """Frame of the OV5647 board plate on the gripper cover (roll frame)."""
    a = math.radians(CAM_TILT_DEG)
    w = np.array([math.cos(a), 0, -math.sin(a)])     # plate normal (camera view direction)
    v = np.array([math.sin(a), 0, math.cos(a)])      # up the plate
    u = np.array([0, 1, 0])
    return np.array(CAM_C), u, v, w


def gripper_cover():
    """Plate over the fingers (with the right finger's bushing) and the camera tray on top of it."""
    y0, y1 = GRIP_Y
    c0, c1 = COVER_Z
    cx0 = 4.9                                                       # clears the roll-horn screw heads (tops at x 4.6)
    plate = (cq.Workplane('XY', origin=((cx0 + GRIP_FRONT_X) / 2, (y0 + y1) / 2, c0))
             .rect(GRIP_FRONT_X - cx0, y1 - y0).extrude(c1 - c0).edges('|Z and >X').fillet(6.0).val())
    adds = [plate]
    for sg in (1, -1):                                              # tray walls for the Vision AI V2 + XIAO stack
        adds.append(box((6.0, 11.0 if sg > 0 else -13.0, c1 - 0.01), (42.0, 13.0 if sg > 0 else -11.0, c1 + 22.0)))
    for (qx, qy) in GRIP_POSTS:                                     # 2 mm bosses lift the M3x12 heads so the tips end inside the floor
        adds.append(cyl((qx, qy, c1 - 0.01), Z, 4.5, POST_BOSS + 0.01))
    c, u, v, w = cam_frame()
    R = np.column_stack([u, v, w])
    pl = box((-13.5, -14, -3), (13.5, 14, 0))
    vl = -CAMBOARD['h'] / 2 + CAMBOARD['lens_from_ribbon']        # lens line (ribbon edge down)
    holes = [(sx * CAMBOARD['hole_dx'] / 2, vl + dv) for sx in (1, -1) for dv in (0.0, CAMBOARD['hole_dz'])]
    pl = pl.fuse(*[cyl((hu, hv, -0.01), (0, 0, 1), 2.3, 3.0) for (hu, hv) in holes])
    pc = [cyl((hu, hv, -4), (0, 0, 1), M2_PILOT / 2, 7.5) for (hu, hv) in holes]
    rib = [(-9, -14.5), (9, -14.5), (9, -9.5), (5, -5.5), (-5, -5.5), (-9, -9.5)]   # ribbon notch, arched at 45 deg (10 mm flat) so it needs no long bridge
    pc.append(prism_xy(rib, -4, 1))                                # ribbon notch
    adds.append(transform(pl.cut(*pc), R, c))
    adds.append(box((38.0, -13, c1 - 0.01), (44.0, 13, c1 + 8.0)))  # foot joining the plate to the tray
    cuts = []
    for (qx, qy) in GRIP_POSTS:
        cuts += m3_cb((qx, qy, c1 + POST_BOSS), Z, c1 - c0 + POST_BOSS, cb=0)   # M3x12 socket head on the boss, into the post nuts
    pp = PIVOT_PIN                                                  # blind bore (0.8 mm roof) for the right finger's pivot pin, 0.4 mm entry chamfer on the bed side
    cuts += [cyl((PIVOT_R[0], PIVOT_R[1], c0 - 1), Z, pp['bore'] / 2, 1 + (c1 - 0.8 - c0)),
             bore_chamfer((PIVOT_R[0], PIVOT_R[1], c0), Z, pp['bore'] / 2, 0.4)]
    for xx in (14.0, 30.0):                                         # zip-tie slots
        cuts.append(box((xx, -14, c1 + 4), (xx + 2.2, 14, c1 + 18)))
    cuts.append(transform(prism_xy(rib, -8, 1), R, c))             # keep the ribbon path clear
    return build(adds, cuts)


# =====================================================================================
# OVERHEAD MAST PARTS (base frame)
# =====================================================================================
def mast_corner():
    mx, my = MAST_XY
    hw = TUBE_FIT / 2
    bz0, bz1 = BOOM_Z - hw, BOOM_Z + hw
    W = CLAMP_WALL     # head seat -> socket: the M3x12 tips end 0.5 mm inside the socket and press the tube
    adds = [box((mx - hw - 6, my - hw - 5, bz0 - 38), (mx + hw + 5, my + hw + 5, bz1 + 6)),
            box((mx - hw - 6, my - hw - 5, bz0 - 5), (mx + hw + 40, my + hw + 5, bz1 + 6))]
    # pads lift the screw heads to W = CLAMP_WALL from the socket; the walls stay 6 mm
    adds.append(box((mx - hw - W, my - 6, bz0 - 35), (mx - hw - 5.99, my + 6, bz0 - 5)))                       # two mast screws, -x face
    for xx in (mx + 8, mx + hw + 25):
        adds.append(box((xx - 7, my - hw - 5, bz1 + 5.99), (xx + 7, my + hw + 5, bz1 + W)))                     # boom screws, top face (a band across the sleeve: no free ridge when printing)
    cuts = [box((mx - hw, my - hw, bz0 - 39), (mx + hw, my + hw, bz0 - 2)),
            box((mx - hw, my - hw, bz0), (mx + hw + 41, my + hw, bz1))]
    # M3x12 socket heads press the tubes; captive nuts 2.4 mm short of the socket face, slid in from the -y face
    yo = my - hw - 5
    xo = mx - hw - W
    for zz in (bz0 - 28, bz0 - 12):                                         # on the mast, from the -x face
        cuts.append(cyl((xo - 1, my, zz), X, M3_CLEAR / 2, W + 2.0))
        cuts += m3_nut_slot((xo + CORNER_NUT_IN, my, zz), X, NY, my - yo)
    zo = bz1 + W
    for xx in (mx + 8, mx + hw + 25):                                       # on the boom, from the top
        cuts.append(cyl((xx, my, zo + 1), NZ, M3_CLEAR / 2, W + 2.0))
        cuts += m3_nut_slot((xx, my, zo - CORNER_NUT_IN), NZ, NY, my - yo)
    # prints on its edge (see build.py): the boom's top / -y edge is chamfered 7 x 45 deg into a 10 mm flat that is the bed
    y0, ztop = my - hw - 5, bz1 + W
    bev = 7.0
    cuts.append(prism_yz([(y0 - 1, ztop - bev - 1), (y0 + bev + 1, ztop + 1), (y0 - 1, ztop + 1)], mx - hw - W - 1, mx + hw + 41))
    return build(adds, cuts)


def a010_holder():
    """Sleeve on the boom (boom runs along x at y = MAST_XY[1]) with an arm reaching to y = A010_Y,
    where the A010 hangs lens-down. Optional plate for the OV5647 board beside it was never used and is gone."""
    hw = TUBE_FIT / 2
    by = MAST_XY[1]
    bz0, bz1 = BOOM_Z - hw, BOOM_Z + hw
    ax, ay = A010_X, A010_Y
    aw, ah, at = A010['w'], A010['h'], A010['t']
    lz = A010_LENS_Z
    cz1 = bz0 - 3.0                       # top of the cradle block
    W = CLAMP_WALL
    adds = [box((ax - 20, by - hw - 5, bz0 - 5), (ax + 20, by + hw + 5, bz1 + 6)),                 # sleeve
            box((ax - 15, by, bz0 - 8), (ax + 15, ay + aw / 2 + 3.3, bz0 - 2.99)),                 # arm
            box((ax - ah / 2 - 3.3, ay - aw / 2 - 3.3, lz - 2.5), (ax + ah / 2 + 3.3, ay + aw / 2 + 3.3, cz1))]   # cradle
    for xx in (ax - 10, ax + 10):         # 12 mm wide pads lift the screw heads to W = CLAMP_WALL from the socket (the wall stays 6 mm)
        adds.append(box((xx - 7, by - hw - 5, bz1 + 5.99), (xx + 7, by + hw + 5, bz1 + W)))   # a band across the sleeve
    for xx in (ax - 15, ax + 12):         # ribs under the arm
        adds.append(prism_yz([(by + hw + 5, bz0 - 7.99), (ay - aw / 2 - 3.3, bz0 - 7.99), (by + hw + 5, lz + 4)], xx, xx + 3))
    cuts = [box((ax - 21, by - hw, bz0), (ax + 21, by + hw, bz1))]
    zo = bz1 + W
    for xx in (ax - 10, ax + 10):       # M3x12 socket heads from the top press the boom; captive nuts slid in from the -y face
        cuts.append(cyl((xx, by, zo + 1), NZ, M3_CLEAR / 2, W + 2.0))
        cuts += m3_nut_slot((xx, by, zo - CORNER_NUT_IN), NZ, NY, hw + 5)
    # A010 pocket, lens down, slides in from +y (its plug end), window in the floor
    cuts.append(box((ax - ah / 2 - 0.3, ay - aw / 2 - 0.3, lz), (ax + ah / 2 + 0.3, ay + aw / 2 + 4, lz + at + 0.4)))
    cuts.append(box((ax - ah / 2 + 2.0, ay - aw / 2 + 2.0, lz - 3), (ax + ah / 2 - 2.0, ay + aw / 2 + 4, lz + 0.1)))
    # 45 deg chamfer under the window so an off-centre lens (70 x 60 deg FOV) is not clipped by the floor
    cuts.append(cq.Workplane('XY', origin=(ax, ay, lz - 2.51)).rect(ah - 4.0 + 5.2, aw - 4.0 + 5.2).extrude(2.6, taper=45).val())
    for xx in (ax - 6, ax + 4):     # zip-tie slots across the pocket
        cuts.append(box((xx, ay - aw / 2 - 4, lz + 2), (xx + 2.2, ay + aw / 2 + 4, lz + 6)))
    # prints on its edge (see build.py), like the mast corner: the sleeve's top / -y edge is chamfered 7 x 45 deg into the bed flat
    y0, ztop, bev = by - hw - 5, bz1 + W, 7.0
    cuts.append(prism_yz([(y0 - 1, ztop - bev - 1), (y0 + bev + 1, ztop + 1), (y0 - 1, ztop + 1)], ax - 21, ax + 21))
    return build(adds, cuts)


# =====================================================================================
# FIT COUPON: print this first
# =====================================================================================
def fit_coupon():
    fr = Frame((0, 0, 0), Y=X, Z=Z)      # servo lying horn-up on the coupon
    # A: cradle wall piece with the horn hole where the design assumes it, case outline lip
    a = box((-14, -30, -HALF_T - WALL_T), (14, 13.5, -HALF_T))
    a = a.fuse(box((-14, -30, -HALF_T - 0.01), (14, -24.5 - 0.0, -HALF_T + 1.5)))   # end stop for the far case end
    a = a.cut(*(horn_clear(fr, -1, WALL_T) + case_screws(fr, -1, WALL_T)))
    a = transform(a, np.eye(3), (0, 0, HALF_T + WALL_T))
    # B: horn plate (4 mm) with the 12 mm PCD pattern and centre hole
    b = cyl((0, 0, 0), Z, 12, 4.0)
    b = b.cut(*horn_pattern_csk(Frame((0, 0, -HORN_FACE), Y=X, Z=Z), +1, 4.0))     # the four M2x6 countersunk horn seats
    b = transform(b, np.eye(3), (40, 0, 0))
    # C: 608 seat ring, D: 8 mm pin, E: captive-nut test block, F: double-D pin into turntable-style socket
    c = cyl((75, 0, 0), Z, 16, 9).cut(cyl((75, 0, 2), Z, B608['bore_fit'] / 2, 8), cyl((75, 0, -1), Z, 8.5, 5))
    d = cyl((75, 30, 0), Z, B608['d'] / 2 - 0.02, 12)
    # E: two captive-nut slots, M3x12 socket heads from the y = 20 face (through holes): left, side entry from the x = 38 face
    #    (channel along x, screw along y, as in the arm spacers); right, top entry (channel up, screw level, as in the mast clamp)
    e = box((38, 20, 0), (62, 34, 12))
    ec = []
    for ex, d_open, open_len in ((45, NX, 45 - 38), (55, Z, 12 - 6)):
        ec.append(cyl((ex, 19, 6), Y, M3_CLEAR / 2, 16))
        ec += m3_nut_slot((ex, 26, 6), Y, d_open, open_len)
    e = e.cut(*ec)
    # F: double-D socket (as in the turntable hub) and a double-D pin (as the yaw shaft top)
    fs = box((96, -9, 0), (114, 9, 10)).cut(
        cyl((105, 0, -1), Z, 8.25 / 2, 12).intersect(box((105 - SHAFT['d_flat'] / 2 - 0.1, -6, -2), (105 + SHAFT['d_flat'] / 2 + 0.1, 6, 12))))
    fp = cyl((105, 30, 0), Z, B608['d'] / 2 - 0.02, 12).intersect(box((105 - SHAFT['d_flat'] / 2, 20, -1), (105 + SHAFT['d_flat'] / 2, 40, 13)))
    # G: single-servo slot, two 2.5 mm walls 23 + 2 x SLOT_CLEAR apart: the case should slide in by hand
    gap = SERVO['T'] + 2 * SLOT_CLEAR
    g = box((-10, 20, 0), (10, 25 + gap, 2)).fuse(box((-10, 20, 0), (10, 22.5, 12)), box((-10, 22.5 + gap, 0), (10, 25 + gap, 12)))
    # H: the right finger's pivot, as built: a 3 mm cover coupon with the blind 7.2 mm bore (0.8 mm roof, 0.4 mm entry chamfer on the bed side)
    #    and a 6.9 mm pin with the 0.4 mm lead-in chamfer. The pin should turn in the bore with no rocking and no binding.
    pp = PIVOT_PIN
    h1 = box((126, -9, 0), (144, 9, 3.0)).cut(cyl((135, 0, -1), Z, pp['bore'] / 2, 1 + 2.2), bore_chamfer((135, 0, 0), Z, pp['bore'] / 2, 0.4))
    h2 = cyl((135, 30, 0), Z, pp['d'] / 2, 5.0 - 0.4).fuse(cone((135, 30, 5.0 - 0.4), Z, pp['d'] / 2, pp['d'] / 2 - 0.4, 0.4))
    # I: Oldham tongue / groove (hub tongue 5.4 x 2.5 into the disc groove 5.4 + 2 x clear wide, 2.65 deep): the tongue should slide along the groove by hand with no play you can feel across it
    O = SH_OLD
    i1 = box((96, 44, 0), (110, 53, 2.0)).fuse(box((97, 44 + 1.8, 2.0 - 0.01), (109, 44 + 1.8 + O['tongue_w'], 2.0 + O['tongue_h'])))
    i2 = box((114, 44, 0), (128, 56, O['groove_depth'] + 2.2)).cut(box((113, 50 - O['tongue_w'] / 2 - O['clear'] + 0.4, 2.2), (129, 50 + O['tongue_w'] / 2 + O['clear'] + 0.4, O['groove_depth'] + 2.3)))
    return build([a, b, c, d, e, fs, fp, g, h1, h2, i1, i2])


PARTS = {
    # name: (function, link, qty, print-rotation note)
    'base_block': (base_block, 'base', 1),
    'tower_upper': (tower_upper, 'base', 1),
    'horn_coupler': (horn_coupler, 'yaw', 1),
    'yaw_cross': (yaw_cross, 'yaw', 1),
    'yaw_shaft': (yaw_shaft, 'yaw', 1),
    'bearing_spacer': (bearing_spacer, 'yaw', 1),
    'top_washer': (top_washer, 'yaw', 1),
    'turntable': (turntable, 'yaw', 1),
    'shoulder_cheek_L': (lambda: shoulder_cheek(+1), 'yaw', 1),
    'shoulder_cheek_R': (lambda: shoulder_cheek(-1), 'yaw', 1),
    'pinion_L': (lambda: SHD.pinion(+1), 'pinion', 1),
    'pinion_R': (lambda: SHD.pinion(-1), 'pinion', 1),
    'shoulder_coupler_L': (lambda: SHD.horn_coupler_sh(+1), 'pinion', 1),
    'shoulder_coupler_R': (lambda: SHD.horn_coupler_sh(-1), 'pinion', 1),
    'shoulder_oldham_L': (lambda: SHD.oldham_disc(+1), 'pinion', 1),
    'shoulder_oldham_R': (lambda: SHD.oldham_disc(-1), 'pinion', 1),
    'upper_arm_plate_L': (lambda: upper_arm_plate(+1), 'upper', 1),
    'upper_arm_plate_R': (lambda: upper_arm_plate(-1), 'upper', 1),
    'upper_arm_spacer': (lambda: link_spacer(SPACER_X0), 'upper', 1),
    'elbow_cradle': (elbow_cradle, 'upper', 1),
    'forearm_plate_L': (lambda: forearm_plate(+1), 'fore', 1),
    'forearm_plate_R': (lambda: forearm_plate(-1), 'fore', 1),
    'forearm_spacer': (lambda: link_spacer(SPACER_X0_FOREARM), 'fore', 1),
    'wrist_cradle': (wrist_cradle, 'fore', 1),
    'wrist_bracket': (wrist_bracket, 'wrist', 1),
    'gripper_frame': (gripper_frame, 'roll', 1),
    'gripper_cover': (gripper_cover, 'roll', 1),
    'finger_L': (lambda: finger(-1), 'jaw', 1),
    'finger_R': (lambda: finger(+1), 'jaw2', 1),
    'mast_corner': (mast_corner, 'base', 1),
    'a010_holder': (a010_holder, 'base', 1),
}

# servo dummies: (frame, link)
SERVOS = {
    'yaw': (FR_YAW, 'base'),
    'shoulder_A': (FR_SH[0], 'yaw'), 'shoulder_B': (FR_SH[1], 'yaw'),
    'elbow_A': (FR_EL[0], 'upper'), 'elbow_B': (FR_EL[1], 'upper'),
    'wrist_pitch': (FR_WR, 'fore'),
    'wrist_roll': (FR_ROLL, 'wrist'),
    'gripper': (FR_GRIP, 'roll'),
}

