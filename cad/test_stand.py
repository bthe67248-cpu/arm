"""One-servo test stand: base (cradle + scale), lever and horn-axis gauge.  Parameters: STAND in params.py.

    python test_stand.py            build the three parts, write out/step and out/stl, write out/stand_parts_info.json

The servo stands on its end between two walls, like the arm's single-servo cradles (same 0.15 mm slot clearance, same M2x6 countersunk case
screws at SERVO['holes']), so if a servo drops in and the four holes line up, the arm's cradles will fit.  The lever lies on the horn like a
link plate (4 mm, four M2x6 countersunk on the 12 mm circle).  Frame: see params.py (x forward along the lever at 0 deg, y = output axis, z up).
"""
import math, os, json
import numpy as np
import cadquery as cq
from params import *
from lib import *

S = STAND
X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
H = S['H_AX']
GAP = HALF_T + SLOT_CLEAR                  # 11.65: wall inner face |y|
FR = Frame((0, 0, H), Y=Z, Z=Y)            # servo frame in the stand: local Y up, local Z = +y (horn side), local X = -x
HORN_Y = HORN_FACE                         # 14.5: lever underside


def _fillet_top(shape, r):
    return cq.Workplane('XY').add(shape).edges('|Y and >Z').fillet(r).val()


def _top_z(x, r1=S['LEVER_R'][0], r2=S['LEVER_R'][1], L=S['LEVER_L']):
    """Height of the lever's upper edge at x (tangent line of the two end circles, same construction as slot_plate_xz)."""
    s = (r1 - r2) / L; c = math.sqrt(1 - s * s)
    xa, za, xb, zb = r1 * s, r1 * c, L + r2 * s, r2 * c
    return za + (zb - za) * (x - xa) / (xb - xa)


def _wedge_y(s, z_lo, z_hi, x0, x1, y_in, y_out):
    """45 degree gusset under a shelf, a prism along x with the (y, z) triangle  (y_out, z_lo) (y_in, z_hi) (y_out, z_hi)."""
    pts = [(s * y_out, z_lo), (s * y_in, z_hi), (s * y_out, z_hi)]
    return prism_yz(pts, x0, x1)


# =====================================================================================
def base():
    f = S['FLOOR']; t = S['FLOOR_T']; wx = S['WALL_X']
    adds = []
    r = f['rear']; w = f['rear_window']
    rear = box((r[0], r[2], 0), (r[1], r[3], t)).cut(box((w[0], w[2], -1), (w[1], w[3], t + 1)))
    adds += [rear, box((f['mid'][0] - 0.01, f['mid'][2], 0), (f['mid'][1], f['mid'][3], t)),
             box((f['ski'][0] - 0.01, f['ski'][2], 0), (f['ski'][1], f['ski'][3], t))]
    sh0, sh1 = S['SHELF']
    for s in (1, -1):
        y_in, y_out = s * GAP, s * (GAP + WALL_T)
        ylo, yhi = min(y_in, y_out), max(y_in, s * GAP)
        wall = box((-wx, min(y_in, y_out), 0), (wx, max(y_in, y_out), S['WALL_TOP']))
        adds.append(_fillet_top(wall, 4.0))
        # shelves under the case end (two 4 mm ledges per side of the cable gap), 45 deg gussets under them, side lips for the width gauge
        ya, yb = (GAP - S['SHELF_W']), GAP + 0.01
        adds.append(box((-wx, min(s * ya, s * yb), sh0), (wx, max(s * ya, s * yb), sh1)))
        adds.append(_wedge_y(s, sh0 - S['SHELF_W'], sh0 + 0.01, -wx, wx, ya, GAP + 0.01))
        for sx in (1, -1):
            x_in = sx * (SERVO['W'] / 2 + SLOT_CLEAR); x_out = sx * wx
            adds.append(box((min(x_in, x_out), min(s * ya, s * yb), sh1 - 0.01), (max(x_in, x_out), max(s * ya, s * yb), sh1 + S['LIP_H'])))
    # scale: three ribs and a band, in the horn-side wall plane (|y| GAP .. GAP + WALL_T), behind the axis (pointer is a tail on the lever)
    y0, y1 = GAP, GAP + WALL_T
    r_in, r_out = S['SCALE_R']
    a0, a1 = 180 + S['SCALE_DEG'][0], 180 + S['SCALE_DEG'][1]      # lever angle th -> pointer angle 180 + th
    n = 36
    pts = [((r_out * math.cos(math.radians(a0 + (a1 - a0) * i / n))), (H + r_out * math.sin(math.radians(a0 + (a1 - a0) * i / n)))) for i in range(n + 1)]
    pts += [((r_in * math.cos(math.radians(a1 - (a1 - a0) * i / n))), (H + r_in * math.sin(math.radians(a1 - (a1 - a0) * i / n)))) for i in range(n + 1)]
    adds.append(prism_xz(pts, y0, y1))
    for a in (a0 + 2, (a0 + a1) / 2, a1 - 2):
        ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
        c0, c1 = 10.0, r_in + 0.5
        w2 = 2.5
        p = [(c0 * ca - w2 * sa, H + c0 * sa + w2 * ca), (c1 * ca - w2 * sa, H + c1 * sa + w2 * ca),
             (c1 * ca + w2 * sa, H + c1 * sa - w2 * ca), (c0 * ca + w2 * sa, H + c0 * sa - w2 * ca)]
        adds.append(prism_xz(p, y0, y1))
    # the band's low end stands on a post (a floor-less island would need support); it also stiffens the scale
    ea = math.radians(a1)
    xe = (r_in + r_out) / 2 * math.cos(ea)
    adds.append(box((xe - 4.0, y0, 0), (xe + 4.0, y1, H + (r_in + r_out) / 2 * math.sin(ea) + 3.0)))
    cuts = horn_clear(FR, +1, WALL_T) + horn_clear(FR, -1, WALL_T)
    cuts += case_screws(FR, +1, WALL_T, gap=SLOT_CLEAR) + case_screws(FR, -1, WALL_T, gap=SLOT_CLEAR)
    # comb of 1 degree notches in the band's outer edge, through the band (full thickness), 0.5 mm wide: 3 mm deep every degree, 5 mm every 5 degrees,
    # 7 mm every 10 degrees; 0 degrees is the one WIDE (1.4 mm) notch
    for th in range(S['SCALE_DEG'][0], S['SCALE_DEG'][1] + 1):
        d = 7.0 if th % 10 == 0 else 5.0 if th % 5 == 0 else 3.0
        hw = 0.7 if th == 0 else 0.25
        a = math.radians(180 + th)
        ca, sa = math.cos(a), math.sin(a)
        ra, rb = r_out - d, r_out + 1.2
        p = [(ra * ca - hw * sa, H + ra * sa + hw * ca), (rb * ca - hw * sa, H + rb * sa + hw * ca),
             (rb * ca + hw * sa, H + rb * sa - hw * ca), (ra * ca + hw * sa, H + ra * sa - hw * ca)]
        cuts.append(prism_xz(p, y0 - 0.5, y1 + 0.5))
    return build(adds, cuts)


# =====================================================================================
FR0 = Frame((0, 0, 0), Y=Z, Z=Y)           # servo frame with the output axis at the origin (the lever is modelled about z = 0 and lifted by H_AX at the end)


def lever_local():
    """The lever with the output axis at the origin (x along the lever, y = axis, z up): what the FEA and the print use."""
    y0, y1 = HORN_Y, HORN_Y + S['LEVER_T']
    r1, r2 = S['LEVER_R']; L = S['LEVER_L']
    adds = [slot_plate_xz([(0, 0, r1), (L, 0, r2)], y0, y1),
            cyl((S['FOOT_R'], y0, -(S['FOOT_D'] - 4.0)), Y, 4.0, y1 - y0)]
    # tail pointer (1.2 mm: the first layers on the bed), tip over the scale's notches
    tip = S['NEEDLE_R']
    adds.append(prism_xz([(-8.0, 1.8), (-tip, 0.45), (-tip, -0.45), (-8.0, -1.8)], y0, y0 + 1.2))
    cuts = horn_pattern_csk(FR0, +1, S['LEVER_T'])
    for hx in S['LEVER_HOLES']:
        cuts.append(cyl((hx, y0 - 1, 0), Y, S['LEVER_HOLE_D'] / 2, S['LEVER_T'] + 2))
    # mm ruler: 0.7 mm notches in the upper edge every 5 mm from the axis, deeper every 25 mm
    for k in range(15, 101, 5):
        d = 3.0 if k % 25 == 0 else 1.5
        zt = _top_z(k)
        cuts.append(box((k - 0.35, y0 - 1, zt - d), (k + 0.35, y1 + 1, zt + 1.0)))
    return build(adds, cuts)


def lever():
    """The lever at 0 degrees in the stand frame (axis at z = H_AX)."""
    return transform(lever_local(), np.eye(3), (0, 0, H))


# =====================================================================================
def axis_gauge():
    """Horn-axis gauge, in the SERVO's own frame (origin on the output axis at the case mid-plane, Z = out of the horn face, Y = toward the case end).
    A 2.5 mm plate with a 16.6 mm hole that lies on the case's horn face with the horn through the hole, a hook over the case end and two side lips.
    The hole is where params.py puts the axis (SERVO['y_top'] from the case end): it drops over the 16 mm horn only if the real axis is within
    0.3 mm of that, along the case (the hook) and across it (the lips).  It needs no stand: use it on every servo."""
    g = S['RING']
    W = SERVO['W']; yt = SERVO['y_top']; z0 = HALF_T; t = 2.5
    lip = 2.0
    adds = [box((-(W / 2 + SLOT_CLEAR + lip), yt - 24.0, z0), (W / 2 + SLOT_CLEAR + lip, yt + lip, z0 + t)),            # plate
            box((-(W / 2 + SLOT_CLEAR + lip), yt, z0 - 3.0), (W / 2 + SLOT_CLEAR + lip, yt + lip, z0 + t))]            # hook over the case end (touches the end face)
    for sx in (1, -1):
        xi = sx * (W / 2 + SLOT_CLEAR); xo = sx * (W / 2 + SLOT_CLEAR + lip)
        adds.append(box((min(xi, xo), yt - 24.0, z0 - 3.0), (max(xi, xo), yt, z0 + t)))                                 # side lips down the case sides
    bore = g['bore'] / 2
    cuts = [cyl((0, 0, z0 - 1), Z, bore, t + 2),
            cone((0, 0, z0 - 0.01), Z, bore + 0.5, bore, 0.51)]                                                         # lead-in on the case side (prints facing up)
    # finger notch so it can be lifted off
    cuts.append(cyl((0, yt - 22.0, z0 - 1), Z, 4.0, t + 2))
    return build(adds, cuts)


PARTS = {'stand_base': (base, 'stand', 1), 'stand_lever': (lever, 'stand', 1), 'stand_gauge': (axis_gauge, 'stand', 1)}


def servo_in_stand():
    return servo_dummy(FR)


def _rot(axis, deg):
    a = math.radians(deg); axis = np.array(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


PRINT_ROT = {
    'stand_base': (np.eye(3), 'floor down, as modelled, no supports (the shelves have 45 degree gussets, the scale arc is steeper than 30 degrees from vertical); 0.2 mm layers'),
    'stand_lever': (_rot((1, 0, 0), 90), 'flat on its horn face (the 1.2 mm tail pointer is the first six layers), no supports'),
    'stand_gauge': (_rot((1, 0, 0), 180), 'upside down: the plate\'s outer face on the bed, hook and lips standing up, no supports'),
}


def export():
    """Write STEP (stand frame) and STL (print orientation) for the three parts and write their entries to out/stand_parts_info.json (not parts_info.json: that file is the arm, and its sums are quoted in the BOM and the build guide)."""
    import build as B
    from assembly import shape_to_mesh
    import mass as MS
    out = B.OUT
    info_path = os.path.join(out, 'stand_parts_info.json')
    info = {}
    for name, (fn, link, qty) in PARTS.items():
        shp = fn()
        cq.exporters.export(cq.Workplane().add(shp), os.path.join(B.STEP, name + '.step'))
        R, note = PRINT_ROT[name]
        s2 = transform(shp, R, (0, 0, 0))
        bb = s2.BoundingBox()
        s2 = transform(s2, np.eye(3), (-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))
        cq.exporters.export(cq.Workplane().add(s2), os.path.join(B.STL, name + '.stl'), tolerance=0.02, angularTolerance=0.15)
        bb = s2.BoundingBox()
        m = shape_to_mesh(shp)
        g30, f = MS.print_mass_g(name, m, 0.30); g50, _ = MS.print_mass_g(name, m, 0.50)
        info[name] = dict(link=link, qty=qty, print=note, bbox_mm=[round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
                          solid_cc=round(shp.Volume() / 1000, 2), est_mass_g_30pct=round(g30, 1), est_mass_g_50pct=round(g50, 1), solid_fraction=round(f, 2))
        print(name, info[name], flush=True)
    json.dump(info, open(info_path, 'w'), indent=1)


if __name__ == '__main__':
    export()
