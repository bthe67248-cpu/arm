"""The FK and IK from lesson 5, unchanged. mm and degrees, heights from the table."""
import math

H, L2, L3, TOOL = 90.5, 110.0, 100.0, 125.0
LIMITS = {"yaw": (-115, 115), "shoulder": (-15, 100),
          "elbow": (-128, 20), "wrist": (-90, 105)}


def fk(yaw, sh, el, wr):
    a1 = math.radians(sh)
    a2 = a1 + math.radians(el)
    a3 = a2 + math.radians(wr)
    r = L2*math.cos(a1) + L3*math.cos(a2) + TOOL*math.cos(a3)
    z = H + L2*math.sin(a1) + L3*math.sin(a2) + TOOL*math.sin(a3)
    y = math.radians(yaw)
    return r*math.cos(y), r*math.sin(y), z


def ik(x, y, z, pitch):
    yaw = math.atan2(y, x)
    r = math.hypot(x, y)
    p = math.radians(pitch)
    wr = r - TOOL*math.cos(p)
    wz = z + TOOL*math.sin(p) - H
    D = math.hypot(wr, wz)
    c = (D*D - L2*L2 - L3*L3) / (2*L2*L3)
    if abs(c) > 1:
        return None
    el = -math.acos(c)
    sh = math.atan2(wz, wr) - math.atan2(L3*math.sin(el), L2 + L3*math.cos(el))
    return [math.degrees(a) for a in (yaw, sh, el, -p - sh - el)]


def in_limits(angles):
    return all(lo - 1e-6 <= a <= hi + 1e-6 for a, (lo, hi) in zip(angles, LIMITS.values()))
