"""v3 shoulder: 2:1 spur reduction. Pinion (turns on 2 x 608, driven from both ends by the two shoulder servos through
dog couplers), upper-arm gear sector (2 x 608), two bearing caps, pinion end hubs, horn couplers.

Frames: 'pinion' link = origin on the pinion axis (x = SH_PINION_X, z = H_SHOULDER in the yaw frame), y absolute, rotates about -y.
        'upper' link  = origin on the shoulder axis. 'yaw' link = yaw-frame (world at yaw 0) coordinates.
y layout: see SH_Y in params.py (|y| values, mirrored on both sides)."""
import math
import numpy as np
from shapely.geometry import Point, Polygon, box as sbox
from shapely import affinity
from params import *
from lib import *

Yv = (0, 1, 0)
G = SH_GEAR
R_P = G['m'] * G['z_pinion'] / 2           # 12
R_G = G['m'] * G['z_gear'] / 2             # 24
B = B608
JR = B['d'] / 2 - 0.02                     # journal radius 3.98
BOSS_R = 5.5                               # boss (inner race is 11.5 across)
HUB_R_COLLAR = 9.5
D_FLAT = 3.3                               # double-D half width (pinion ends), as the yaw shaft (d_flat 6.6)
D1_FLAT = 2.0                              # single-D flat distance (gear stubs and plate sockets): 1.98 mm key
NOTCH_DEG = 45.0                           # hub notches (and coupler dogs) at +-this + 0/180
DOG_CLEAR_DEG = 0.7                         # notch half angle minus dog half angle: 0.1 mm per side at the dogs' mean radius 8.1 mm (printed dogs come out fat: see the coupon)
GEAR_PHASE = 8.125                         # gear tooth centre angle (upper-arm frame): a GAP is centred at 180 - SH_Q2_TIMING = 137.5
Q_T = SH_Q2_TIMING


def cyl_y(x, z, r, y0, y1):
    return cyl((x, y0, z), Yv, r, y1 - y0)


def prism_poly_y(poly, y0, y1):
    """shapely polygon in (x, z) -> prism between y0 < y1."""
    return prism_xz(list(poly.exterior.coords)[:-1], y0, y1)


def d_poly(r, flat, ang_deg=0.0, off=0.0, single=False):
    """(x, z) outline: circle r + off cut by two flats at +-flat (normal at ang_deg), or one flat at +flat if single."""
    c = Point(0, 0).buffer(r + off, 48)
    lo = 0.0 if single else -flat - off
    strip = sbox(lo if not single else -r - 2, -r - 2, flat + off, r + 2)
    g = c.intersection(strip)
    return affinity.rotate(g, ang_deg, origin=(0, 0))


def sector_xz(r0, r1, a_deg, half_deg, y0, y1, n=12):
    a0 = math.radians(a_deg - half_deg); a1 = math.radians(a_deg + half_deg)
    pts = [(r1 * math.cos(a0 + (a1 - a0) * i / n), r1 * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]
    if r0 > 0:
        pts += [(r0 * math.cos(a1 - (a1 - a0) * i / n), r0 * math.sin(a1 - (a1 - a0) * i / n)) for i in range(n + 1)]
    return prism_xz(pts, y0, y1)


def mark_groove(a_deg, r0, r1, y_face, w=1.6, depth=1.0):
    """Timing groove (w wide, depth deep) along a radial line at angle a_deg (xz plane), cut into the +y face at y = y_face."""
    a = math.radians(a_deg); u = np.array([math.cos(a), math.sin(a)]); n = np.array([-u[1], u[0]])
    p = [u * r0 + n * w / 2, u * r1 + n * w / 2, u * r1 - n * w / 2, u * r0 - n * w / 2]
    pts = [(q[0], q[1]) for q in p]
    return prism_xz(pts, y_face - depth, y_face + 1)


# =====================================================================================
# The pinion and the gear are NOT one piece with their shafts: a gear lying flat can only grow its shaft up from one face, and a standing gear
# would need supports under its disc. So each is a flat disc with a keyed bore, plus two identical stubs (key + 8 mm journal + keyed end) that
# slide in from both faces; loose 2.2 mm spacer rings on the journals set the axial position against the bearings' inner races.
KEY_OVER = 0.03            # radial oversize of the hex key sockets in the gear discs (printed holes come out about this much small: a snug, vise-or-thumb push fit)
END_OVER = 0.03            # same for the double-D / single-D end sockets (hubs, arm plates)
HEX_AF = 9.6               # stub key: hexagon, 5.54 corner radius (< the 5.75 inner race radius, so its 2.2 mm outside the gear face is the bearing's axial stop)
PIN_D = (135.0, False)     # pinion ends: double-D, flats' normal at 135 deg (invariant under the 180 deg turn about the 45 deg line, so the two stubs / hubs are one print)
GEAR_D = (45.0, True)      # gear ends: single D, flat at +45 deg (same invariance)


def _dpoly(kind, off=0.0):
    ang, single = kind
    return d_poly(JR, D1_FLAT if single else D_FLAT, ang, off=off, single=single)


def hex_poly(af, off=0.0):
    R = (af / 2 + off) / math.cos(math.pi / 6)
    c0 = math.radians(15.0)     # corners at 15 + 60k deg: invariant under the flip about the 45 deg line, so the two stubs fit one bore orientation
    return Polygon([(R * math.cos(math.pi / 3 * i + c0), R * math.sin(math.pi / 3 * i + c0)) for i in range(6)])


def rot_flip(shp):
    """The same print turned 180 deg about the 45 deg line in the xz plane: puts a +y part on the -y side with its xz pattern unchanged."""
    return shp.rotate((0, 0, 0), (1, 0, 1), 180)


def pinion():
    """Pinion disc: 16 T, face 10, through bore with the double-D key socket. Timing groove on the +y face at tooth 0 (tooth 0 points at the gear at the timing pose)."""
    s = SH_Y
    pts = gear_pts(G['m'], G['z_pinion'], G['backlash'], phase_deg=0.0, pa_deg=G['pa_deg'])
    adds = [prism_xz(pts, -s['body'], s['body'])]
    cuts = [prism_poly_y(hex_poly(HEX_AF, KEY_OVER), -s['body'] - 1, s['body'] + 1), mark_groove(0.0, 7.0, R_P - 2.0, s['body'])]
    return build(adds, cuts)


def _stub(kind, y_end, pilot):
    """Stub on the +y side: hex key 0.1..7.2 (the last 2.2 mm stand proud of the gear face and are the bearing's stop), round journal 7.2..14.2,
    keyed end 14.2..y_end (all |y|)."""
    adds = [prism_poly_y(hex_poly(HEX_AF), 0.1, 7.2 + 0.01), cyl_y(0, 0, JR, 7.2, 14.2 + 0.01),
            prism_poly_y(_dpoly(kind), 14.2, y_end)]
    cuts = [cyl_y(0, 0, M2_PILOT / 2, y_end - 5.0, y_end + 1.0)] if pilot else []
    return build(adds, cuts)


def pinion_stub(flip=False):
    sh = _stub(PIN_D, 20.3, False)
    return rot_flip(sh) if flip else sh


def pinion_hub(flip=False):
    """End hub: boss (touches the inner race), 19 mm collar with two notches on its outer face, double-D socket. Modelled on the +y side;
    flip=True gives the -y one (the same print turned over, see rot_flip)."""
    s = SH_Y
    adds = [cyl_y(0, 0, BOSS_R, 14.2, s['collar_in'] + 0.01), cyl_y(0, 0, HUB_R_COLLAR, s['collar_in'], s['collar_out'])]
    cuts = [prism_poly_y(_dpoly(PIN_D, END_OVER), 13.0, 20.9)]
    for a in (NOTCH_DEG, NOTCH_DEG + 180.0):
        cuts.append(sector_xz(6.4, 11.5, a, NOTCH_DEG_HALF, s['collar_out'] - 4.5, s['collar_out'] + 1.0))
    sh = build(adds, cuts)
    return rot_flip(sh) if flip else sh


COUPLER_SH = dict(t=4.0, d=19.0, dog_h=4.0, dog_r=(6.8, 9.4), dog_half_deg=22.0)
NOTCH_DEG_HALF = COUPLER_SH['dog_half_deg'] + DOG_CLEAR_DEG


def horn_coupler_sh(flip=False):
    """Coupler on a shoulder horn (the horn faces inward): disc 4.0 thick at |y| cpl_in .. cpl_in + 4, dogs on its inner face toward y = 0,
    four M2x6 countersunk from the dog face into the horn, 12 mm PCD, heads between the dogs. Dogs at 45 / 225 deg."""
    c = COUPLER_SH; s = SH_Y
    y0 = s['cpl_in']; y1 = y0 + c['t']
    adds = [cyl_y(0, 0, c['d'] / 2, y0, y1)]
    for a in (NOTCH_DEG, NOTCH_DEG + 180.0):
        adds.append(sector_xz(c['dog_r'][0], c['dog_r'][1], a, c['dog_half_deg'], y0 - c['dog_h'], y0 + 0.01))
    cuts = [cyl_y(0, 0, SERVO['horn_center_d'] / 2, y0 - c['dog_h'] - 1, y1 + 1)]
    for a in (0, 90, 180, 270):
        x = 6 * math.cos(math.radians(a)); z = 6 * math.sin(math.radians(a))
        cuts += m2_csk((x, y0, z), (0, -1, 0), c['t'])           # head on the dog-side face (y0), screw runs outward into the horn
    sh = build(adds, cuts)
    return rot_flip(sh) if flip else sh




# =====================================================================================
def gear_sector():
    """Upper-arm gear in the upper-arm frame (origin on the shoulder axis): 32 T sector over SH_GEAR_ARC, hub r 9 with the single-D key bore."""
    s = SH_Y
    pts = gear_pts(G['m'], G['z_gear'], G['backlash'], phase_deg=GEAR_PHASE, pa_deg=G['pa_deg'])
    full = prism_xz(pts, -s['body'], s['body'])
    a0, a1 = SH_GEAR_ARC
    wedge = sector_xz(0.0, R_G + 5.0, (a0 + a1) / 2, (a1 - a0) / 2, -s['body'] - 1, s['body'] + 1)
    adds = [full.intersect(wedge), cyl_y(0, 0, 9.0, -s['body'], s['body'])]
    cuts = [prism_poly_y(hex_poly(HEX_AF, KEY_OVER), -s['body'] - 1, s['body'] + 1),
            mark_groove(180.0 - Q_T, 13.0, R_G - 1.0, s['body'])]            # timing groove on the +y face at the marked gap (arm angle 180 - Q_T)
    return build(adds, cuts)


def gear_stub(flip=False):
    """Stub for the gear: key, journal, single-D end to |y| 29.6 (the arm plate's boss slides over it), M2 pilot in the end."""
    sh = _stub(GEAR_D, 29.6, True)
    return rot_flip(sh) if flip else sh


# =====================================================================================
def bearing_cap(side):
    """Cap for the bearing wall on `side` (+1 / -1): clamps the pinion and gear bearings, 3 x M3x12 into captive nuts in the wall.
    Modelled in place (yaw frame); prints with its top face down."""
    s = SH_Y; H = H_SHOULDER
    y0, y1 = (s['wall_in'], s['wall_out']) if side > 0 else (-s['wall_out'], -s['wall_in'])
    x0, x1 = SH_WALL_X
    adds = [box((x0, y0, H), (x1, y1, H + SH_CAP_T))]
    cuts = bearing_bores(side, 0.0) + bearing_bores(side, SH_PINION_X)
    yc = side * (s['wall_in'] + s['wall_out']) / 2
    for x in SH_BOLTS_X:
        cuts += m3_cb((x, yc, H + SH_CAP_T), (0, 0, 1), SH_CAP_T + 4.5, cb=5.5)       # head seat 5.5 under the top, clearance on down to the wall
    return build(adds, cuts)


def bearing_bores(side, xc):
    """Cuts that make half of a bearing housing on a wall / cap: 22.05 pocket (7.2 wide) and the 13.2 rim holes (cylinders centred on the split plane)."""
    s = SH_Y; H = H_SHOULDER
    ya, yb = sorted((side * s['rim_in'], side * s['brg_out']))
    yo0, yo1 = sorted((side * (s['wall_in'] - 0.1), side * (s['wall_out'] + 0.1)))
    return [cyl_y(xc, H, B['bore_fit'] / 2, ya, yb), cyl_y(xc, H, 6.6, yo0, yo1)]
