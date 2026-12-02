"""Stiffness of a tape layout (rectangles under the rigid plate) for the sim's spring-base model and the hold-down analysis."""
import numpy as np
from params import TAPE, TAPE_PADS


def layout_points(rects, step=1.0):
    pts = []
    for (x0, x1, y0, y1) in rects:
        xs = np.arange(x0 + step / 2, x1, step); ys = np.arange(y0 + step / 2, y1, step)
        X, Y = np.meshgrid(xs, ys)
        pts.append(np.c_[X.ravel(), Y.ravel()])
    return np.vstack(pts), step * step


def layout_stiffness(rects=TAPE_PADS, tape=TAPE):
    """Returns dict(area_mm2, centre=(xc, yc) mm, k_trans=(kx, ky, kz) N/m, k_rot=(Kx, Ky, Kz) N m/rad) about the layout centroid
    on the desk plane. kn = E/t per area (normal), ks = G/t (shear)."""
    pts, dA = layout_points(rects)
    A = len(pts) * dA; c = pts.mean(axis=0); x, y = pts[:, 0] - c[0], pts[:, 1] - c[1]
    kn = tape['E_MPa'] / tape['t_mm']; ks = tape['G_MPa'] / tape['t_mm']          # N/mm per mm2
    Sxx, Syy, Sxy, J = (x * x).sum() * dA, (y * y).sum() * dA, (x * y).sum() * dA, ((x * x + y * y)).sum() * dA
    return dict(area_mm2=A, centre=(float(c[0]), float(c[1])), k_trans=(ks * A * 1000, ks * A * 1000, kn * A * 1000),
                k_rot=(kn * Syy / 1000, kn * Sxx / 1000, ks * J / 1000))   # N mm/rad -> N m/rad (rocking about x uses sum y^2)
