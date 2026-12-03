"""Timing rest: two identical printed clips that hold the upper arm at the timing pose (SH_Q2_TIMING) on their own while the cheeks go on.

    python timing_rest.py           build the part, write out/step/timing_rest.step, out/stl/timing_rest.stl and out/rest_parts_info.json

Each clip hangs on the turntable's front edge (a C: a lip under the plate, a top arm over it, a leg in front) and carries a leaning post that ends in a
V-notch.  The notch takes the lower rear corner of the arm's link spacer (y 7.2 .. 17: the notch's rear wall touches the spacer's full-height strip at |y| 7 .. 9.5 and its 2.5 mm skin
beside the open windows).  Two faces of the notch fix x, z and the angle of the arm in the plane; the other two clips' y positions
fix the rest.  The arm lowers straight down into the notches (the opening of the notch points straight up at the timing pose) and lifts straight out.
It is NOT part of the arm: it is not in parts.PARTS, parts_info.json, the assembly, the mass or the STEP of the arm (as the test stand).
Frame: the yaw frame at yaw 0 (x forward, y left, z up, bearing top at z 67), the same as the arm's world frame.
The part is a prism in y (profile in x, z), so it prints on its side with no supports.
"""
import math, os, json
import numpy as np
import cadquery as cq
from params import *
from lib import *

REST = dict(
    y=(7.2, 17.0),                      # |y| of the clip (9.8 mm thick); the second clip is the same part moved to -y
    g_notch=0.30,                       # clearance of the notch faces to the spacer's corner faces
    a_len=11.0,                         # notch face A (under the spacer): length along the spacer bottom (the spacer is 10 long)
    b_len=6.0,                          # notch face B (behind the spacer): length up the rear face
    wall=4.0,                           # wall thickness behind / below the faces
    post_w=6.0,                         # leaning post width
    c_gap=0.25,                         # C clearance on the plate (top, front)
    c_t=1.8,                            # thickness of the lip and the top arm
    c_leg=3.0,                          # thickness of the front leg
    c_back=3.5,                         # how far the top arm and the lip reach back over the plate
)
SPACER_CORNER = (SPACER_X0, -9.0)       # spacer local (x, z): lower rear corner


def tf_upper():
    """upper-link frame at the timing pose: world = R @ local + (0, 0, H_SHOULDER); rotation about -y by SH_Q2_TIMING"""
    a = math.radians(SH_Q2_TIMING)
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])   # maps (local x, local z) -> (world x, world z - H)


def W(a, b):
    """spacer-local (x, z) -> world (x, z) at the timing pose"""
    R = tf_upper()
    p = R @ np.array([a, b], float)
    return (float(p[0]), float(p[1] + H_SHOULDER))


def profile_parts():
    """Convex polygons (world x, z) of the clip: lug with the notch, post, C."""
    R = REST; g = R['g_notch']
    a0, b0 = SPACER_CORNER[0] - g, SPACER_CORNER[1] - g          # notch bottom corner (local)
    a1 = a0 + R['a_len']; b1 = b0 + R['b_len']
    wl = R['wall']
    # lug: an L around the corner (face A at b = b0 along a0..a1, face B at a = a0 along b0..b1)
    lugA = [W(a0, b0), W(a1, b0), W(a1, b0 - wl), W(a0 - wl, b0 - wl)]
    lugB = [W(a0, b0), W(a0, b1), W(a0 - wl, b1), W(a0 - wl, b0 - wl)]
    # C on the plate's front edge
    p0, p1 = TURNTABLE['plate']; xe = TURNTABLE['x'][1] + 5.0                  # plate z range and front edge (19.0)
    c = R['c_gap']; t = R['c_t']; lg = R['c_leg']; bk = R['c_back']
    top = [(xe + c - bk, p1 + c), (xe + c + lg, p1 + c), (xe + c + lg, p1 + c + t), (xe + c - bk, p1 + c + t)]
    lip = [(xe + c - bk, p0 - c - t), (xe + c + lg, p0 - c - t), (xe + c + lg, p0 - c), (xe + c - bk, p0 - c)]
    leg = [(xe + c, p0 - c - t), (xe + c + lg, p0 - c - t), (xe + c + lg, p1 + c + t), (xe + c, p1 + c + t)]
    # post: from the C's leg top (front) to the lug's rear wall, a parallelogram of width post_w along the line between their centres
    s = (xe + c + lg / 2, p1 + c + t - 0.5)
    e = W(a0 - wl / 2, b0 - wl / 2 + 0.5)
    d = np.array(e) - np.array(s); L = np.linalg.norm(d); n = np.array([-d[1], d[0]]) / L * R['post_w'] / 2
    post = [tuple(np.array(s) - n), tuple(np.array(s) + n), tuple(np.array(e) + n), tuple(np.array(e) - n)]
    return dict(lugA=lugA, lugB=lugB, top=top, lip=lip, leg=leg, post=post)


def clip(sign=1):
    y0, y1 = REST['y']
    ya, yb = sorted((sign * y0, sign * y1))
    adds = [prism_xz(p, ya, yb) for p in profile_parts().values()]
    return build(adds, [])


def timing_rest():
    return clip(+1)


def rest_pair():
    return [clip(+1), clip(-1)]


PARTS = {'timing_rest': (timing_rest, 'rest', 2)}

# printed on its side: the y axis becomes z (the 5 mm thick profile lies on the bed), no supports
PRINT_ROT = {'timing_rest': (np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float),
                             'on its side (the flat profile on the bed), no supports; 0.2 mm layers, 3 walls, 30 % infill. Print two. Assembly aid, not part of the arm.')}


def export():
    import build as B
    from assembly import shape_to_mesh
    import mass as MS
    out = B.OUT
    info_path = os.path.join(out, 'rest_parts_info.json')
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
