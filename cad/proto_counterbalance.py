"""Prototype geometry for the shoulder counterbalance spring (NOT part of parts.py).
Coordinates: yaw-link frame = base/world axes with z absolute (shoulder axis at z = H_SHOULDER); upper-arm frame = origin on the
shoulder axis, x along the arm at q2 = 0.  Pins are 3 mm (M3 shank or 3 mm rod) along y, hooks sit on them.

  POST (turntable, yaw frame):  pin A at x = -24.8, z = H_SHOULDER + 36.0; stem x[-29,-24.8] on the rear wall top, block above z + 11
  FIN  (elbow cradle rear block, upper frame): pin B at x = 84.0, z = 35.0 (fin x[78.5,89.5] y[-7,7] z[10, 39])
"""
import numpy as np
from params import *
from lib import box, cyl, build

A_XZ = (-24.8, 36.0)       # relative to the shoulder axis
B_XZ = (84.0, 35.0)        # upper-arm frame
PIN_D = 3.0
SPRING_OD = 15.0


def post():
    z0 = H_SHOULDER + 3.5                      # top of the turntable back wall
    zp = H_SHOULDER + A_XZ[1]
    stem = box((-29.0, -9.0, z0 - 0.01), (-24.8, 9.0, H_SHOULDER + 11.0))
    top = box((-29.0, -9.0, H_SHOULDER + 11.0 - 0.01), (-21.5, 9.0, zp + 5.5))        # overhangs the servo rear ends above their tops (z + 10)
    pad = box((-29.0, -9.0, zp - 5.5), (-19.8, 9.0, zp + 5.5))                       # pin pad, 5 mm of material around the pin forward of it
    return build([stem, top, pad], [cyl((A_XZ[0], -10, zp), (0, 1, 0), PIN_D / 2, 20)])


def fin():
    bz = B_XZ[1]
    f = box((78.5, -7.0, 9.99), (89.5, 7.0, bz + 4.0))
    return build([f], [cyl((B_XZ[0], -10, bz), (0, 1, 0), PIN_D / 2, 20)])


def spring_axis(A=A_XZ, B=B_XZ, q2=0.0):
    """spring axis end points in the yaw frame (x, y=0, z abs) for the upper arm at q2 (rad)."""
    c, s = np.cos(q2), np.sin(q2)
    a = np.array([A[0], 0.0, H_SHOULDER + A[1]])
    b = np.array([B[0] * c - B[1] * s, 0.0, H_SHOULDER + B[0] * s + B[1] * c])
    return a, b


if __name__ == '__main__':
    import os, trimesh
    from assembly import shape_to_mesh
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'v2_reports', 'servo_proto')
    os.makedirs(out, exist_ok=True)
    for n, f in (('spring_post', post), ('spring_fin', fin)):
        m = shape_to_mesh(f())
        m.export(os.path.join(out, n + '.stl'))
        print(n, m.bounds.round(1).tolist(), 'volume cc', round(m.volume / 1000, 2), 'mass g @50% ~', round(m.volume * 1.24e-3 * 0.6, 1))
