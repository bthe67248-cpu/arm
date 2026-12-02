"""Spring anchors: the post (turntable, yaw frame) and the fin (elbow cradle, upper-arm frame). Both return (adds, cuts) that
turntable() / elbow_cradle() fuse into their own solid, so there are no extra parts.

Pin = M3x12 socket head screw along y into a captive M3 nut. y layout (cheek on the head side, 2.6 mm slot centred on y = 0, cheek on the nut side):
  head cheek  y -(SLOT/2 + 4.0) .. -SLOT/2   (head sits on the outer face, no counterbore)
  slot        |y| <= SLOT/2                  (the spring hook, in the XZ plane y = 0)
  nut cheek   y SLOT/2 .. SLOT/2 + 6.0       (nut centre 2.6 mm from the slot face, slides in from the side; hole runs through)
The slot is cut only where a hook wire can be: the union over every hole pair and shoulder angle of the rectangle (hook_len + 2 long, OD wide) laid
along the spring axis from the pin."""
import math
import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union
from params import *
from lib import box, cyl, prism_xz, m3_cb, m3_nut_slot, prism_yz

HS = SPRING_SLOT / 2
Y_HEAD = -(HS + SPRING_CHEEK_HEAD)       # outer face of the head cheek
Y_NUT = HS + SPRING_CHEEK_NUT            # outer face of the nut cheek
Y_NUT_C = HS + SPRING_NUT_U              # nut centre
Q2_RANGE = (math.radians(JOINT_LIMITS['upper'][0]), math.radians(JOINT_LIMITS['upper'][1]))


def axis_dirs(A, B, q2):
    """unit vectors of the spring axis at the post (A -> B, yaw frame) and at the fin (B -> A, upper-arm frame), q2 in rad (x, z)."""
    c, s = math.cos(q2), math.sin(q2)
    Bw = np.array([B[0] * c - B[1] * s, B[0] * s + B[1] * c])
    v = Bw - np.array(A)
    v /= np.linalg.norm(v)
    Aa = np.array([A[0] * c + A[1] * s, -A[0] * s + A[1] * c])       # A in the arm frame
    w = Aa - np.array(B)
    w /= np.linalg.norm(w)
    return v, w


def _rect(p, u, s0, s1, hw):
    n = np.array([-u[1], u[0]])
    p = np.array(p)
    return Polygon([p + u * s0 + n * hw, p + u * s1 + n * hw, p + u * s1 - n * hw, p + u * s0 - n * hw])


def slot_region(pin, anchor, other_holes, at_post, step_deg=2.0):
    """Union (shapely, in the (x, z) frame of the part) of the hook rectangles for one pin over all holes of the other anchor and q2."""
    rects = []
    reach = SPRING['hook_len'] + 2.0
    for ob in other_holes:
        for q in np.radians(np.arange(math.degrees(Q2_RANGE[0]), math.degrees(Q2_RANGE[1]) + 0.01, step_deg)):
            u = axis_dirs(pin, ob, q)[0] if at_post else axis_dirs(ob, pin, q)[1]
            rects.append(_rect(pin, u, -3.0, reach, SPRING['OD'] / 2))
    return unary_union(rects).buffer(0.6)


def _poly_to_solids(region, y0, y1, zshift=0.0):
    out = []
    geoms = list(region.geoms) if hasattr(region, 'geoms') else [region]
    for g in geoms:
        pts = [(x, z + zshift) for x, z in list(g.exterior.coords)[:-1]]
        out.append(prism_xz(pts, y0, y1))
    return out


def _pin_cuts(x, z, nut_open, x_open):
    """screw hole, nut slot and the through hole in the nut cheek for one pin at (x, z) (part frame)."""
    cuts = m3_cb((x, Y_HEAD, z), (0, -1, 0), SPRING_CHEEK_HEAD, cb=0)
    cuts.append(cyl((x, HS - 1.0, z), (0, 1, 0), M3_CLEAR / 2, SPRING_CHEEK_NUT + 2.0))
    cuts += m3_nut_slot((x, Y_NUT_C, z), (0, 1, 0), (nut_open, 0, 0), abs(x - x_open))
    return cuts


# ---------------- post on the turntable (yaw frame, z absolute) ----------------
POST_LEAN = 8.0                                    # rear 45 deg buttress: root of the post is 8 mm deeper (FEA: the 4 mm wall root was the weak spot across the layers)
WALL_REAR = -29.0                                  # turntable back wall now reaches the plate's rear edge (was -27.5): a 4 mm deep post foot
Z_WALL_TOP = H_SHOULDER + 3.5
POST_REAR, POST_FRONT = WALL_REAR - POST_LEAN, -19.5
Z_STEM = H_SHOULDER + 11.0                         # servo tops are at +10: the front flare starts above this
FAN_Y = 18.0                                       # the foot widens to +-18 mm at the wall top and narrows at 45 deg


def post():
    zs = [H_SHOULDER + a[1] for a in SPRING_A_HOLES]
    ztop = max(zs) + 6.0
    z0 = Z_WALL_TOP - 0.01
    pts = [(POST_REAR, z0), (-25.0, z0), (-25.0, Z_STEM), (POST_FRONT, Z_STEM + (POST_FRONT + 25.0)), (POST_FRONT, ztop), (POST_REAR, ztop)]
    prof = prism_xz(pts, -FAN_Y - 1, FAN_Y + 1)
    yp = [(-FAN_Y, z0), (FAN_Y, z0), (Y_NUT, z0 + FAN_Y - Y_NUT), (Y_NUT, ztop + 1), (Y_HEAD, ztop + 1), (Y_HEAD, z0 + FAN_Y + Y_HEAD)]
    fan = prism_yz(yp, POST_REAR - 1, POST_FRONT + 1)
    solid = prof.intersect(fan)
    buttress = prism_xz([(WALL_REAR, z0 - POST_LEAN), (POST_REAR, z0), (WALL_REAR + 1.0, z0)], -FAN_Y, FAN_Y)
    cuts = []
    for (ax, az) in SPRING_A_HOLES:
        z = H_SHOULDER + az
        cuts += _pin_cuts(ax, z, -1.0, POST_REAR)
    for (ax, az) in SPRING_A_HOLES:
        z = H_SHOULDER + az
        reg = slot_region((ax, az), 0, SPRING_B_HOLES, True)
        cuts += _poly_to_solids(reg, -HS, HS, H_SHOULDER)
    return [solid, buttress], cuts


# ---------------- fin on the elbow cradle (upper-arm frame) ----------------
FIN_Z0 = 10.0                    # top of the cradle rear block


def fin():
    xs = [b[0] for b in SPRING_B_HOLES]; zs = [b[1] for b in SPRING_B_HOLES]
    xr, xf, zt = min(xs) - 6.5, max(xs) + 5.0, max(zs) + 6.0
    xb0, xb1 = L2 + BLOCK_X[0], L2 + BLOCK_X[1]       # rear block 75 .. 84.5
    xr = max(xr, xb0)
    blank = Polygon([(xr, FIN_Z0 - 0.01), (xb1, FIN_Z0 - 0.01), (xf, FIN_Z0 + (xf - xb1)), (xf, zt), (xr, zt)])
    # the spring body (coil, OD 15) of every hole starts hook_len behind its pin: keep that volume free of fin material (2 mm margin)
    zones = []
    for (bx, bz) in SPRING_B_HOLES:
        for q in np.radians(np.arange(math.degrees(Q2_RANGE[0]), math.degrees(Q2_RANGE[1]) + 0.01, 3.0)):
            for a in SPRING_A_HOLES:
                u = axis_dirs(a, (bx, bz), q)[1]
                zones.append(_rect((bx, bz), u, SPRING['hook_len'] - 2.5, 80.0, SPRING['OD'] / 2 + 2.5))
    shape = blank.difference(unary_union(zones)).buffer(0)
    if hasattr(shape, 'geoms'):
        shape = max(shape.geoms, key=lambda g: g.area)
    cuts = []
    for (bx, bz) in SPRING_B_HOLES:
        if bx - xr < xf - bx:
            cuts += _pin_cuts(bx, bz, -1.0, xr)
        else:
            cuts += _pin_cuts(bx, bz, +1.0, xf)
    for (bx, bz) in SPRING_B_HOLES:
        reg = slot_region((bx, bz), 0, SPRING_A_HOLES, False)
        cuts += _poly_to_solids(reg, -HS, HS)
    pts = list(shape.exterior.coords)[:-1]
    return [prism_xz(pts, Y_HEAD, Y_NUT)], cuts


def fin_outline():
    """for checks: the fin polygon (shapely)."""
    xs = [b[0] for b in SPRING_B_HOLES]
    return xs
