"""v3 shoulder, second layout: one pinion per servo, outboard; the upper-arm plates carry the gear sectors.

Parts made here: pinion (one print: dog notches, teeth, boss, journal), dog coupler (on the horn), cheek (bearing block with the plate's fixed pin),
and the gear / hub pieces that the arm plate adds to itself (see parts.upper_arm_plate).

Frames: 'pinion' link = origin on the pinion axis (x = SH_PINION_X, z = H_SHOULDER in the yaw frame), y absolute, rotates about -y.
        'upper' link  = origin on the shoulder axis.  'yaw' link = yaw-frame (world at yaw 0) coordinates.
y layout: see SH_Y in params.py (|y| values, mirrored on both sides; `side` = +1 left (y > 0), -1 right)."""
import math
import numpy as np
from shapely.geometry import Point, Polygon, box as sbox
from shapely.ops import unary_union
from params import *
from lib import *

Yv = (0, 1, 0)
G = SH_GEAR
R_P = G['m'] * G['z_pinion'] / 2           # 12
R_G = G['m'] * G['z_gear'] / 2             # 24
B = B608
JR = B['d'] / 2 - 0.02                     # journal / pin radius 3.98 (as the yaw shaft)
BOSS_R = 5.5                               # boss (inner race is 11.5 across)
Y = SH_Y
GEAR_PHASE = 8.125                         # gear tooth centre angle (upper-arm frame): a GAP is centred at 180 - SH_Q2_TIMING = 137.5
Q_T = SH_Q2_TIMING
DOG_R = (6.2, 8.8)                         # coupler dogs, radial extent
DOG_HALF = 22.0                            # dog half angle, deg
DOG_CLEAR = 0.10                           # clearance per side, mm, at the dogs' mean radius
NOTCH_R = (5.8, 9.4)                       # pinion notch radial extent (0.4 mm radial clearance each side)
NOTCH_HALF = DOG_HALF + math.degrees(DOG_CLEAR / (0.5 * (DOG_R[0] + DOG_R[1])))   # 22.76 deg
DOG_ANGLES = (45.0, 135.0, 225.0, 315.0)   # four dogs, four notches: 90 deg symmetric (the 16T pinion looks the same after a quarter turn)
CPL_R = 9.5                                # coupler disc radius
POCKET_R = B['bore_fit'] / 2               # 11.025


def ys(side, a, b):
    """|y| range a..b on `side` as a sorted (y0, y1)."""
    return tuple(sorted((side * a, side * b)))


def cyl_y(x, z, r, y0, y1):
    return cyl((x, y0, z), Yv, r, y1 - y0)


def cyl_ys(side, x, z, r, a, b):
    y0, y1 = ys(side, a, b)
    return cyl_y(x, z, r, y0, y1)


def prism_poly_y(poly, y0, y1):
    """shapely polygon in (x, z) -> prism between y0 < y1."""
    return prism_xz(list(poly.exterior.coords)[:-1], y0, y1)


def sector_xz(r0, r1, a_deg, half_deg, y0, y1, n=24):
    a0 = math.radians(a_deg - half_deg); a1 = math.radians(a_deg + half_deg)
    pts = [(r1 * math.cos(a0 + (a1 - a0) * i / n), r1 * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]
    if r0 > 0:
        pts += [(r0 * math.cos(a1 - (a1 - a0) * i / n), r0 * math.sin(a1 - (a1 - a0) * i / n)) for i in range(n + 1)]
    return prism_xz(pts, y0, y1)


def mark_groove(side, a_deg, r0, r1, y_face, w=1.6, depth=1.0, cx=0.0, cz=0.0):
    """Timing groove (w wide, depth deep) along a radial line at angle a_deg (xz plane), cut into the outer face at |y| = y_face."""
    a = math.radians(a_deg); u = np.array([math.cos(a), math.sin(a)]); n = np.array([-u[1], u[0]])
    p = [u * r0 + n * w / 2, u * r1 + n * w / 2, u * r1 - n * w / 2, u * r0 - n * w / 2]
    y0, y1 = ys(side, y_face - depth, y_face + 1.0)
    return prism_xz([(q[0] + cx, q[1] + cz) for q in p], y0, y1)


def pinion_pts():
    return gear_pts(G['m'], G['z_pinion'], G['backlash'], phase_deg=0.0, pa_deg=G['pa_deg'], shift=G['x_pinion'], ra=SH_PINION_TIP)


def gear_outline_pts():
    return gear_pts(G['m'], G['z_gear'], G['backlash'], phase_deg=GEAR_PHASE, pa_deg=G['pa_deg'])


# =====================================================================================
def pinion(side):
    """Pinion, in the 'pinion' link frame (origin on its axis). Prints standing on its inner face (|y| 35): notches open to the bed, then the 12 mm tooth
    layer, the 2 mm boss (the bearings' stop) and the 14 mm journal, every step narrower than the one below: no support, no overhang.
    Timing groove on the outer face at tooth 0 (tooth 0 points at the gear at the timing pose)."""
    y0, y1 = ys(side, Y['gear_in'], Y['gear_out'])
    adds = [prism_xz(pinion_pts(), y0, y1),
            cyl_ys(side, 0, 0, BOSS_R, Y['gear_out'] - 0.01, Y['cheek_in'] + 0.01)]
    jb = Y['pocket_end'] - 0.1                                           # journal end (63.1), 0.1 short of the closed wall
    adds.append(cyl_ys(side, 0, 0, JR, Y['cheek_in'], jb - 0.5))
    adds.append(cone((0, side * (jb - 0.5), 0), (0, side, 0), JR, JR - 0.5, 0.5))     # 0.5 mm lead-in chamfer
    fl = SH_SCREW['fillet']
    adds.append(cone((0, side * Y['cheek_in'], 0), (0, side, 0), JR + fl, JR, fl))   # 45 deg fillet at the root of the journal (the weakest section, bending across the layers)
    cuts = [mark_groove(side, 0.0, 6.6, R_P - 1.0, Y['gear_out'])]
    for a in DOG_ANGLES:
        cuts.append(sector_xz(NOTCH_R[0], NOTCH_R[1], a, NOTCH_HALF, *ys(side, Y['gear_in'] - 1.0, Y['gear_in'] + Y['notch_depth'])))
    cuts += pinion_screw_cuts(side)
    pinion_screw_rec(side)
    return build(adds, cuts)


def pinion_screw_cuts(side):
    """M3x30 along the pinion axis: 3.1 mm hole through the whole pinion, hex pocket for the M3 nut in the inner face (opens to the bed, 2.8 deep; the nut sits on the
    pocket ceiling at |y| 37.8). The screw head seats on the journal end (|y| 63.1), the tip ends 33.1 (1.9 below the pinion face, inside the coupler's centre hole)."""
    S_ = SH_SCREW
    jb = Y['pocket_end'] - 0.1
    rc = S_['nut_af'] / math.sqrt(3)
    hexp = [(rc * math.cos(math.radians(60 * i + 30)), rc * math.sin(math.radians(60 * i + 30))) for i in range(6)]
    return [cyl_ys(side, 0, 0, S_['hole'] / 2, Y['gear_in'] - 1.0, jb + 1.0),
            prism_xz(hexp, *ys(side, Y['gear_in'] - 1.0, Y['gear_in'] + S_['nut_t']))]


def pinion_screw_rec(side):
    """Hook for cad/holes_v3.py (records the M3x30 screw of the pinion); does nothing here."""
    return None


def screw_patches(side):
    """Face rings where the M3x30 clamps the pinion (for the FEA): head on the journal end, nut on the pocket ceiling (pinion frame, y absolute)."""
    S_ = SH_SCREW
    return dict(head_y=side * (Y['pocket_end'] - 0.1), nut_y=side * (Y['gear_in'] + S_['nut_t']), r0=S_['hole'] / 2 + 0.02, r1=S_['head_d'] / 2)


def horn_coupler_sh(side):
    """Dog coupler on a shoulder horn (the horn faces outward): disc 4.0 thick at |y| 29.5..33.5, dogs 5.0 high on its outer face (33.5..38.5),
    four M2x6 countersunk from the dog face into the horn, 12 mm PCD, heads between the dogs. 'pinion' link frame. Prints disc down, dogs up."""
    y0, y1 = Y['cpl_in'], Y['cpl_in'] + Y['cpl_t']
    adds = [cyl_ys(side, 0, 0, CPL_R, y0, y1)]
    for a in DOG_ANGLES:
        adds.append(sector_xz(DOG_R[0], DOG_R[1], a, DOG_HALF, *ys(side, y1 - 0.01, y1 + Y['dog_h'])))
    cuts = [cyl_ys(side, 0, 0, SERVO['horn_center_d'] / 2, y0 - 1, y1 + Y['dog_h'] + 1)]
    for a in (0, 90, 180, 270):
        x = 6 * math.cos(math.radians(a)); z = 6 * math.sin(math.radians(a))
        cuts += m2_csk((x, side * y1, z), (0, side, 0), Y['cpl_t'])      # head on the dog-side face, the screw runs inward into the horn
    return build(adds, cuts)


# =====================================================================================
def plate_gear_adds(side):
    """What the upper-arm plate grows on its outer face, in the upper-arm frame (origin on the shoulder axis): the hub boss around the bearing pocket
    (r 14, |y| 29.5..47), the sector web (r 22 over the gear arc, |y| 29.5..35: supports the teeth layer, so the plate prints flat on its inner face
    without support) and the 32T teeth layer (35..47) over the gear arc."""
    a0, a1 = SH_GEAR_ARC
    am, ah = (a0 + a1) / 2, (a1 - a0) / 2
    full = prism_xz(gear_outline_pts(), *ys(side, Y['gear_in'], Y['gear_out']))
    wedge = sector_xz(0.0, R_G + 5.0, am, ah, *ys(side, Y['gear_in'] - 1, Y['gear_out'] + 1))
    teeth = full.intersect(wedge)
    web = sector_xz(0.0, SH_WEB_R, am, ah, *ys(side, Y['plate_in'], Y['gear_in'] + 0.01))
    hub = cyl_ys(side, 0, 0, SH_HUB_R, Y['plate_in'], Y['gear_out'])
    return [teeth, web, hub]


def plate_gear_cuts(side):
    """Bearing pocket (opens on the outer face), recess under the inner race, timing groove at the marked gap."""
    return [cyl_ys(side, 0, 0, POCKET_R, Y['pl_floor'], Y['gear_out'] + 1.0),
            cyl_ys(side, 0, 0, 13.0 / 2, Y['pl_recess'], Y['pl_floor'] + 0.01),
            mark_groove(side, 180.0 - Q_T, 15.0, R_G - 0.5, Y['gear_out'])]


# =====================================================================================
def cheek(side):
    """Outer cheek, yaw-link frame (world coordinates at yaw 0). One 16 mm plate (|y| 49..65): a bone from the pinion boss (two 608 in one 14.2 mm
    pocket against the closed 1.8 mm end wall) to the pin boss, a rear block, and a 4 mm foot flange pointing inboard (|y| 35..49, z 80..84) that is
    screwed down with 2 x M3x12 into captive nuts in the turntable's rear beam. The 608 pin for the arm plate stands on the inner face
    (boss r 5.5 for 2 mm, then the 7.96 mm journal 7.2 mm long). Prints on its outer face (|y| 65), inner face up: pin and pockets open upward."""
    H = H_SHOULDER; xp = SH_PINION_X
    y0, y1 = ys(side, Y['cheek_in'], Y['cheek_out'])
    fy0, fy1 = ys(side, Y['plate_in'] + 5.5, Y['cheek_in'] + 0.01)                      # foot flange |y| 35 .. 49
    pin0 = Y['pl_floor'] + 0.2                                                           # inner race inner face 39.8
    adds = [slot_plate_xz([(xp, H, 15.0), (0.0, H, 13.0)], y0, y1),
            box((SH_CHEEK_X0, y0, SH_BEAM_TOP), (xp - 11.5, y1, H + 15.0)),            # rear block
            box((SH_CHEEK_X0, fy0, SH_BEAM_TOP), (SH_BEAM_X[1] - 0.5, fy1, SH_BEAM_TOP + SH_FLANGE_T)),   # foot flange, 3 thick
            box((SH_KEY['x'][0], y0, SH_BEAM_TOP - SH_KEY['depth']), (SH_KEY['x'][1], y1, SH_BEAM_TOP + 0.01)),   # tongue (printed on the cheek's rear block)
            cyl_ys(side, 0.0, H, BOSS_R, Y['gear_out'] - 0.01, Y['cheek_in'] + 0.01),   # pin boss (the plate bearing's stop)
            cyl_ys(side, 0.0, H, JR, pin0 + 0.5, Y['gear_out'] + 0.01),                 # pin: inner race 39.8 .. 46.8
            cone((0.0, side * pin0, H), (0, side, 0), JR - 0.5, JR, 0.5)]               # 0.5 mm lead-in
    cuts = [cyl_ys(side, xp, H, POCKET_R, Y['cheek_in'] - 1.0, Y['pocket_end']),          # two 608 (14.0) in 14.2
            cyl_ys(side, xp, H, SH_SCREW['cheek_hole'] / 2, Y['pocket_end'] - 0.01, Y['cheek_out'] + 1.0)]   # head hole through the end wall (M3x30 head 5.5 x 3, key access)
    for (bx, by) in SH_CHEEK_BOLTS:                                                      # foot screws: M3x12 vertical, head on the flange top (z 84)
        cuts += m3_cb((bx, side * by, SH_BEAM_TOP + SH_FLANGE_T), (0, 0, 1), SH_FLANGE_T + 1.0, cb=0)
    cuts += cheek_pocket(side, y0, y1)
    return build(adds, cuts)


def cheek_pocket(side, y0, y1):
    """Lightening pocket in the cheek's inner face (|y| 49 .. 57, the outer 8 mm stay solid): 3.5 mm rim, solid rings round the two bosses, rear block left solid
    (the foot flange hangs on it). Opens upward in the print."""
    from shapely.geometry import MultiPoint
    H = H_SHOULDER; xp = SH_PINION_X
    c1, c2 = Point(xp, H).buffer(15.0, 48), Point(0.0, H).buffer(13.0, 48)
    bone = unary_union([c1, c2, MultiPoint(list(c1.exterior.coords) + list(c2.exterior.coords)).convex_hull])
    keep = unary_union([Point(xp, H).buffer(POCKET_R + 3.0, 48), Point(0.0, H).buffer(BOSS_R + 3.5, 48), sbox(SH_CHEEK_X0 - 1, 0, xp - 4.0, 200)])
    pk = bone.buffer(-3.5).difference(keep)
    out = []
    ya, yb = ys(side, Y['cheek_in'] - 1.0, Y['cheek_in'] + 8.0)
    for g in (pk.geoms if hasattr(pk, 'geoms') else [pk]):
        if g.area > 20:
            g = g.simplify(0.05)
            p = prism_poly_y(g, ya, yb)
            holes = [prism_xz(list(r.coords)[:-1], ya - 1, yb + 1) for r in g.interiors]
            out.append(p.cut(*holes) if holes else p)
    return out


def cheek_nut_cuts(side):
    """For the turntable: hole + captive-nut slot of each foot screw (slot opens toward the outer end of the beam, along y)."""
    cuts = []
    for (bx, by) in SH_CHEEK_BOLTS:
        zn = SH_BEAM_TOP - 6.2                                                  # nut centre 73.8 (slot 72.4 .. 75.2)
        cuts.append(cyl((bx, side * by, SH_BEAM_TOP + 1.0), (0, 0, -1), M3_CLEAR / 2, SH_BEAM_TOP + 1.0 - (zn - 4.0)))   # hole past the screw tip (z 71)
        cuts += m3_nut_slot((bx, side * by, zn), (0, 0, -1), (0, side, 0), Y['cheek_out'] + 1.0 - by)
    return cuts


def beam_groove(side):
    """For the turntable: groove along y in the beam top (open at the outer end) for the cheek's tongue."""
    k = SH_KEY
    y0, y1 = ys(side, Y['cheek_in'] - 0.5, Y['cheek_out'] + 1.0)
    return box((k['x'][0] - k['clear'], y0, SH_BEAM_TOP - k['depth'] - 0.1), (k['x'][1] + k['clear'], y1, SH_BEAM_TOP + 1.0))


def bearing_ring(x, z, y0, y1, ro=10.9, ri=4.0):
    """Collision stand-in for a 608 (full ring)."""
    return cyl_y(x, z, ro, y0, y1).cut(cyl_y(x, z, ri, y0 - 1, y1 + 1))
