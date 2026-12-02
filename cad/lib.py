"""Small geometry helpers on top of CadQuery (OCC)."""
import math
import numpy as np
import cadquery as cq
from OCP.gp import gp_Trsf
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from params import *


def V(a):
    return cq.Vector(float(a[0]), float(a[1]), float(a[2]))


class Frame:
    """Servo (or any) frame given origin, Y axis and Z axis in the parent frame. X = Y x Z."""
    def __init__(self, o, Y, Z):
        self.o = np.array(o, float)
        Y = np.array(Y, float); Z = np.array(Z, float)
        self.Y = Y / np.linalg.norm(Y); self.Z = Z / np.linalg.norm(Z)
        self.X = np.cross(self.Y, self.Z)
        self.R = np.column_stack([self.X, self.Y, self.Z])

    def p(self, x, y, z):
        return self.o + self.R @ np.array([x, y, z], float)

    def d(self, x, y, z):
        return self.R @ np.array([x, y, z], float)


def box(lo, hi):
    lo = np.array(lo, float); hi = np.array(hi, float)
    s = hi - lo
    return cq.Solid.makeBox(s[0], s[1], s[2], V(lo))


def cyl(p0, d, r, h):
    d = np.array(d, float); d = d / np.linalg.norm(d)
    return cq.Solid.makeCylinder(float(r), float(h), V(p0), V(d))


def cyl_between(p0, p1, r):
    p0 = np.array(p0, float); p1 = np.array(p1, float)
    return cyl(p0, p1 - p0, r, np.linalg.norm(p1 - p0))


def cone(p0, d, r1, r2, h):
    d = np.array(d, float); d = d / np.linalg.norm(d)
    return cq.Solid.makeCone(float(r1), float(r2), float(h), V(p0), V(d))


def prism_xz(pts, y0, y1):
    """Extrude a polygon given in (x, z) between y0 and y1."""
    wp = cq.Workplane('XZ', origin=(0, y1, 0)).polyline(pts).close().extrude(y1 - y0)
    return wp.val()


def prism_xy(pts, z0, z1):
    wp = cq.Workplane('XY', origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)
    return wp.val()


def prism_yz(pts, x0, x1):
    wp = cq.Workplane('YZ', origin=(x0, 0, 0)).polyline(pts).close().extrude(x1 - x0)
    return wp.val()


def rrect_xy(x0, x1, y0, y1, z0, z1, r):
    w = x1 - x0; h = y1 - y0
    wp = (cq.Workplane('XY', origin=((x0 + x1) / 2, (y0 + y1) / 2, z0))
          .rect(w, h).extrude(z1 - z0).edges('|Z').fillet(r))
    return wp.val()


def slot_plate_xz(segments, y0, y1):
    """Union of discs (x, z, r) and their convex hulls pairwise: a 'bone' outline, extruded in y."""
    solids = []
    for i, (x, z, r) in enumerate(segments):
        solids.append(cyl((x, y0, z), (0, 1, 0), r, y1 - y0))
    for (xa, za, ra), (xb, zb, rb) in zip(segments[:-1], segments[1:]):
        # tangent hull of two circles
        dx, dz = xb - xa, zb - za
        L = math.hypot(dx, dz)
        ux, uz = dx / L, dz / L
        nx, nz = -uz, ux
        s = (ra - rb) / L
        c = math.sqrt(max(0.0, 1 - s * s))
        # outer tangent normals
        n1 = (s * ux + c * nx, s * uz + c * nz)
        n2 = (s * ux - c * nx, s * uz - c * nz)
        pts = [(xa + ra * n1[0], za + ra * n1[1]), (xb + rb * n1[0], zb + rb * n1[1]),
               (xb + rb * n2[0], zb + rb * n2[1]), (xa + ra * n2[0], za + ra * n2[1])]
        solids.append(prism_xz(pts, y0, y1))
    out = solids[0]
    if len(solids) > 1:
        out = out.fuse(*solids[1:]).clean()
    return out


def transform(shape, R, t):
    T = gp_Trsf()
    R = np.asarray(R, float); t = np.asarray(t, float)
    T.SetValues(R[0, 0], R[0, 1], R[0, 2], t[0],
                R[1, 0], R[1, 1], R[1, 2], t[1],
                R[2, 0], R[2, 1], R[2, 2], t[2])
    return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, T, True).Shape())


# ---------------- holes ----------------
def m2_csk(p_out, n_out, depth):
    """Countersunk M2 clearance hole. p_out = point on the outer surface, n_out = outward normal,
    depth = material thickness under the outer surface."""
    p = np.array(p_out, float); n = np.array(n_out, float); n /= np.linalg.norm(n)
    k = (M2_CSK_D - M2_CLEAR) / 2
    return [cyl(p - n * (depth + 1.0), n, M2_CLEAR / 2, depth + 2.0),
            cone(p - n * k, n, M2_CLEAR / 2, M2_CSK_D / 2, k),
            cyl(p, n, M2_CSK_D / 2, 6.0)]


def m2_pan(p_out, n_out, depth, cb=0.0):
    p = np.array(p_out, float); n = np.array(n_out, float); n /= np.linalg.norm(n)
    out = [cyl(p - n * (depth + 1.0), n, M2_CLEAR / 2, depth + 2.0)]
    if cb > 0:
        out.append(cyl(p - n * cb, n, M2_HEAD_CB / 2, cb + 6.0))
    return out


def m3_cb(p_out, n_out, depth, cb=3.0):
    p = np.array(p_out, float); n = np.array(n_out, float); n /= np.linalg.norm(n)
    out = [cyl(p - n * (depth + 1.0), n, M3_CLEAR / 2, depth + 2.0)]
    if cb > 0:
        out.append(cyl(p - n * cb, n, M3_HEAD_CB / 2, cb + 10.0))
    return out


def m3_insert(p_surf, n_into, depth=M3_INSERT_L):
    p = np.array(p_surf, float); n = np.array(n_into, float); n /= np.linalg.norm(n)
    return [cyl(p - n * 0.5, n, M3_INSERT_D / 2, depth + 0.5),
            cone(p - n * 0.01, n, M3_INSERT_D / 2 + 0.5, M3_INSERT_D / 2, 0.5)]


def horn_pattern(fr, side, plate_t, cb=0.0, center=True, angles=(0, 90, 180, 270), center_d=None):
    """Holes through a plate lying on a horn. side=+1 output horn, -1 idler horn."""
    face_z = side * HORN_FACE
    n = fr.d(0, 0, side)
    cuts = []
    for a in angles:
        x = SERVO['horn_r'] * math.cos(math.radians(a)); y = SERVO['horn_r'] * math.sin(math.radians(a))
        p_out = fr.p(x, y, face_z) + n * plate_t
        cuts += m2_pan(p_out, n, plate_t, cb)
    if center:
        cuts.append(cyl(fr.p(0, 0, face_z) - n * 1.0, n, (center_d or SERVO['horn_center_d']) / 2, plate_t + 2.0))
    return cuts



def horn_pattern_csk(fr, side, plate_t, recess=0.0, center=True, angles=(0, 90, 180, 270), center_d=None):
    """Same as horn_pattern, but the four horn screws are M2x6 countersunk (the one M2 screw of the arm).
    The plate is plate_t thick and lies on the horn; the countersink sits `recess` mm under the plate's outer face (a
    plain 4.2 mm pocket above it), so the plate under the head is plate_t - recess thick. The screw tip then ends
    6.2 - (plate_t - recess) mm below the plate's inner face: 2.2 mm into the 3 mm horn for 4 mm of plate."""
    face_z = side * HORN_FACE
    n = fr.d(0, 0, side)
    cuts = []
    for a in angles:
        x = SERVO['horn_r'] * math.cos(math.radians(a)); y = SERVO['horn_r'] * math.sin(math.radians(a))
        p_out = fr.p(x, y, face_z) + n * (plate_t - recess)
        cuts += m2_csk(p_out, n, plate_t - recess)
    if center:
        cuts.append(cyl(fr.p(0, 0, face_z) - n * 1.0, n, (center_d or SERVO['horn_center_d']) / 2, plate_t + 2.0))
    return cuts


def bore_chamfer(p_bed, n_up, r, ch=0.4):
    """Entry chamfer (ch x 45 deg) for a round bore that opens on the print bed (cancels the elephant foot).
    p_bed = centre of the bore on the bed face, n_up = direction pointing away from the bed, r = bore radius."""
    p = np.array(p_bed, float); n = np.array(n_up, float); n /= np.linalg.norm(n)
    return cone(p - n * 0.01, n, r + ch + 0.01, r, ch + 0.01)


def case_screws(fr, side, wall_t, which=(0, 1, 2, 3), gap=0.0):
    """Countersunk M2 holes through a wall lying on a servo case face (side +1 horn face, -1 idler face)."""
    n = fr.d(0, 0, side)
    cuts = []
    for i in which:
        hx, hy = SERVO['holes'][i]
        p_out = fr.p(hx, hy, side * (HALF_T + gap)) + n * wall_t
        cuts += m2_csk(p_out, n, wall_t + gap)
    return cuts


def horn_clear(fr, side, wall_t, d=17.0):   # 17: keeps a web to the case-screw countersinks
    n = fr.d(0, 0, side)
    return [cyl(fr.p(0, 0, side * HALF_T) - n * 0.5, n, d / 2, wall_t + 1.5)]


def servo_dummy(fr, with_horns=True):
    W = SERVO['W']
    s = box((-W / 2, SERVO['y_bot'], -HALF_T), (W / 2, SERVO['y_top'], HALF_T))
    parts = [s]
    if with_horns:
        parts.append(cyl((0, 0, HALF_T), (0, 0, 1), SERVO['horn_d'] / 2, SERVO['horn_t']))
        parts.append(cyl((0, 0, -HALF_T), (0, 0, -1), SERVO['idler_d'] / 2, SERVO['idler_t']))
    sh = parts[0].fuse(*parts[1:]).clean()
    return transform(sh, fr.R, fr.o)


def build(adds, cuts=()):
    adds = [a for a in adds if a is not None]
    out = adds[0]
    if len(adds) > 1:
        out = out.fuse(*adds[1:])
    cuts = [c for c in cuts if c is not None]
    if cuts:
        out = out.cut(*cuts)
    return out.clean()


# ---------------- spur gear outline ----------------
def gear_pts(m, z, backlash=0.15, phase_deg=0.0, pa_deg=20.0, n_inv=8, shift=0.0, ra=None):
    """Closed (x, y) outline of an involute spur gear centred on the origin, one tooth centred on phase_deg.
    Each gear's teeth are thinned by backlash/2 at the pitch circle.
    shift = profile shift coefficient x (tooth thickness at the pitch circle m (pi/2 + 2 x tan a), root r - (1.25 - x) m);
    ra = tip radius (default r + (1 + x) m)."""
    r = m * z / 2; rb = r * math.cos(math.radians(pa_deg)); ra = (r + (1 + shift) * m) if ra is None else ra; rf = r - (1.25 - shift) * m
    inv = lambda a: math.tan(a) - a
    a_p = math.radians(pa_deg)
    half_p = (math.pi / 2 + 2 * shift * math.tan(a_p)) / z - (backlash / 2) / (2 * r)   # half tooth angle at the pitch circle
    def half(R):                                                    # half tooth angle at radius R (involute)
        aR = math.acos(min(1.0, rb / R))
        return half_p + inv(a_p) - inv(aR)
    r0 = max(rb, rf)
    radii = [r0 + (ra - r0) * i / n_inv for i in range(n_inv + 1)]
    pts = []
    pitch = 2 * math.pi / z
    for k in range(z):
        c = math.radians(phase_deg) + k * pitch
        h0 = half(r0)
        flank_l = [(R, c - half(R)) for R in radii]
        flank_r = [(R, c + half(R)) for R in reversed(radii)]
        if rf < r0:
            pts.append((rf * math.cos(c - h0), rf * math.sin(c - h0)))
        pts += [(R * math.cos(a), R * math.sin(a)) for R, a in flank_l]
        pts += [(R * math.cos(a), R * math.sin(a)) for R, a in flank_r]
        if rf < r0:
            pts.append((rf * math.cos(c + h0), rf * math.sin(c + h0)))
        # root arc to the next tooth
        a0, a1 = c + h0, c + pitch - h0
        for i in range(1, 4):
            a = a0 + (a1 - a0) * i / 4
            pts.append((rf * math.cos(a), rf * math.sin(a)))
    return pts


def m3_nut_slot(p_nut, n_screw, d_open, open_len, t=None, af=None):
    """Captive M3 hex-nut slot (replaces a heat-set insert).
    p_nut   : nut centre, on the screw axis, mid-thickness of the slot
    n_screw : screw axis direction, pointing from the screw head toward the nut
    d_open  : unit direction from the nut centre to the face the nut slides in from (perpendicular to n_screw)
    open_len: distance from the nut centre to that face (1 mm overshoot is added)
    The hexagon has two flats parallel to d_open, so the nut slides in on its flats, stops on its far corner
    and sits centred on the screw axis without being held. The screw's clearance hole is NOT cut here."""
    t = M3_NUT_SLOT_T if t is None else t
    af = M3_NUT_SLOT_AF if af is None else af
    p = np.array(p_nut, float); n = np.array(n_screw, float); n /= np.linalg.norm(n)
    d = np.array(d_open, float); d = d - n * float(d @ n); d /= np.linalg.norm(d)
    e = np.cross(n, d)
    R = np.column_stack([d, e, n])
    rc = af / math.sqrt(3)                                   # corner radius (corners point along +-d)
    pts = [(rc * math.cos(math.radians(60 * i)), rc * math.sin(math.radians(60 * i))) for i in range(6)]
    hexp = prism_xy(pts, -t / 2, t / 2)
    chan = box((0.0, -af / 2, -t / 2), (open_len + 1.0, af / 2, t / 2))
    return [transform(hexp, R, p), transform(chan, R, p)]
