"""Checks of the shoulder's Oldham coupling and its assembly (left side; the right side is the mirror image).

usage: python check_oldham.py fit | offsets | flip | slide | yaw | all

  fit      nominal position: overlap volumes between hub, disc, pinion, M3x30 shank, and the smallest gaps of the tongue / groove / channel / pocket
  offsets  axis offsets: the disc follows the hub in z (the pinion's channel runs along z) and the hub tongue slides along x in the disc's groove; every combination of
           dx in -2.0 .. 2.0 and dz in -0.9 .. 0.9 (pinion axis moved against the horn axis) must stay free of overlap
  flip     the disc put in upside down (groove toward the pinion): smallest overlap over every axial position it could take
  slide    the cheek unit (cheek, pinion with the disc in its pocket, bearings, screw) pushed in along y from outside: overlap volumes with the turntable, hub, servo, plate, arm bearing
           at 0..40 mm before its final position (one pose: q2 at the timing pose, yaw 0)
  yaw      the yaw drive's in-plane Oldham (hub teeth on x, cross disc, shaft teeth on y): every axis offset (dx, dy) in -stroke..stroke between the horn and the shaft axes
           (the cross follows the shaft in x and the hub in y), the shaft turned 90 deg against the hub (the beginner's wrong way round), the cross omitted, and the radial reach against the cup
"""
import sys, os, math, json
import numpy as np
import trimesh
from assembly import *
from check_shoulder import meshes, min_dist
import shoulder as S
from params import *

d = math.radians
O = SH_OLD
Y = SH_Y


def pm_at(q2=SH_Q2_TIMING):
    return posed(meshes(), [0, d(q2), 0, 0, 0, 0])


def shifted(m, dx=0.0, dy=0.0, dz=0.0):
    mm = m.copy(); A = np.eye(4); A[:3, 3] = (dx, dy, dz); mm.apply_transform(A); return mm


def fit():
    pm = pm_at()
    hub, disc, pin = pm['shoulder_coupler_L'][1], pm['shoulder_oldham_L'][1], pm['pinion_L'][1]
    print('== nominal fit (q2 = timing pose) ==')
    for a, b in (('hub', 'disc'), ('disc', 'pin'), ('hub', 'pin')):
        A, B = dict(hub=hub, disc=disc, pin=pin)[a], dict(hub=hub, disc=disc, pin=pin)[b]
        print('overlap %s / %s: %.4f mm3, smallest gap %.3f mm' % (a, b, overlap_volume(A, B), min_dist(A, B, n=30000, k=150)))
    # M3x30 shank as a cylinder along the pinion axis, y 33.1 .. 63.1
    shank = trimesh.creation.cylinder(radius=1.5, height=30.0, sections=48)
    A = np.eye(4); A[:3, :3] = trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0))[:3, :3]
    A[:3, 3] = (0, 48.1, 0)
    shank.apply_transform(A)
    T = fk([0, d(SH_Q2_TIMING), 0, 0, 0, 0])['pinion']
    shank.apply_transform(T)
    print('overlap shank / disc %.4f, shank / hub %.4f mm3; shank to disc hole wall %.2f mm (hole r %.2f, shank r 1.5)' % (
        overlap_volume(shank, disc), overlap_volume(shank, hub), O['hole_d'] / 2 - 1.5, O['hole_d'] / 2))


def offsets():
    pm = pm_at()
    hub, disc, pin = pm['shoulder_coupler_L'][1], pm['shoulder_oldham_L'][1], pm['pinion_L'][1]
    # frame: pinion link axes at the timing pose (q = 0): link x = world x, link z = world z; the pinion link is the reference (pinion axis = disc axis in x)
    print('== axis offsets (hub axis moved by (dx, dz) against the pinion axis; the disc follows: x with the pinion, z with the hub) ==')
    worst = 0.0
    for dz in (-0.9, 0.0, 0.9):
        for dx in (-2.0, 0.0, 2.0):
            h2 = shifted(hub, dx=dx, dz=dz)                         # the hub (servo side) moves by the offset
            d2 = shifted(disc, dx=0.0, dz=dz)                       # the disc follows the hub along z, stays with the pinion along x
            o1 = overlap_volume(h2, d2); o2 = overlap_volume(d2, pin); o3 = overlap_volume(h2, pin)
            worst = max(worst, o1, o2, o3)
            print('dx %+.1f dz %+.1f: hub/disc %.4f, disc/pinion %.4f, hub/pinion %.4f mm3' % (dx, dz, o1, o2, o3))
    print('worst overlap %.4f mm3' % worst)


def flip():
    pm = pm_at()
    hub, disc, pin = pm['shoulder_coupler_L'][1], pm['shoulder_oldham_L'][1], pm['pinion_L'][1]
    c = disc.centroid
    print('== disc upside down (rotated 180 deg about the x axis through the pinion axis) ==')
    best = None
    for shift in np.arange(-8.0, 8.1, 0.5):
        m = disc.copy()
        R = trimesh.transformations.rotation_matrix(math.pi, (1, 0, 0), point=(SH_PINION_X, 0, H_SHOULDER))
        m.apply_transform(R)
        m = shifted(m, dy=shift)
        # the rotated disc has y -> -y: put it back on the +y side by mirroring through y = 0 shift: use the translation so its centroid sits at the original |y|
        m = shifted(m, dy=2 * c[1])
        o = overlap_volume(m, hub) + overlap_volume(m, pin)
        if best is None or o < best[0]:
            best = (o, shift)
    print('smallest total overlap with hub + pinion over axial shifts -8..8 mm: %.2f mm3 at shift %.1f' % best)
    return best


def slide(disc_rides=True):
    M = meshes()
    names_mov = ['shoulder_cheek_L', 'pinion_L', 'bearing_sh_pin_L'] + (['shoulder_oldham_L'] if disc_rides else [])
    names_fix = ['turntable', 'shoulder_coupler_L', 'servo_shoulder_A', 'upper_arm_plate_L', 'bearing_sh_arm_L', 'upper_arm_spacer', 'elbow_cradle', 'upper_arm_plate_R'] + ([] if disc_rides else ['shoulder_oldham_L'])
    pm = pm_at()
    print('== cheek unit pushed in along y (L side), %s, overlap volume (mm3) with each fixed part ==' % ('the disc stuck in the pinion pocket and riding with it' if disc_rides else 'the disc staying on the hub tongue'))
    res = {}
    for off in (0.0, 1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 20.0, 40.0):
        tot = {}
        for n in names_mov:
            m = shifted(pm[n][1], dy=off)
            for f in names_fix:
                if f not in pm: continue
                v = overlap_volume(m, pm[f][1])
                if v > 1e-3:
                    tot[(n, f)] = round(v, 3)
        res[off] = tot
        print('%5.1f mm out: %s' % (off, tot if tot else 'free'))
    return res


def yaw():
    import cadquery as cq, tempfile
    import parts as P
    from trimesh.boolean import intersection

    def mesh(name):
        f = tempfile.mktemp(suffix='.stl'); cq.exporters.export(cq.Workplane(obj=P.PARTS[name][0]()), f, tolerance=0.01, angularTolerance=0.05)
        m = trimesh.load(f); os.remove(f); return m

    def ov(a, b):
        try: return float(intersection([a, b], engine='manifold').volume)
        except Exception: return float('nan')

    def sh(m, dx, dy, rot=0.0):
        m = m.copy(); A = trimesh.transformations.rotation_matrix(math.radians(rot), (0, 0, 1)); A[:3, 3] = (dx, dy, 0); m.apply_transform(A); return m
    H, C, Sh, B = (mesh(n) for n in ('horn_coupler', 'yaw_cross', 'yaw_shaft', 'base_block'))
    st = YAWO['stroke']
    print('== yaw coupler: axis offsets (shaft axis moved by (dx, dy) against the horn axis; the cross follows the shaft in x, the hub in y) ==')
    worst = 0.0
    for dx in (-st, 0.0, st):
        for dy in (-st, 0.0, st):
            r = (ov(H, sh(C, dx, 0)), ov(sh(C, dx, 0), sh(Sh, dx, dy)), ov(H, sh(Sh, dx, dy)))
            worst = max(worst, max(r)); print('dx %+.1f dy %+.1f: hub/cross %.4f, cross/shaft %.4f, hub/shaft %.4f mm3' % ((dx, dy) + r))
    print('worst overlap %.4f mm3' % worst)
    print('shaft turned 90 deg against the hub (teeth on the same axis): hub/shaft overlap %.1f mm3 -> the shaft cannot go down, it stands %.1f mm proud on the hub teeth'
          % (ov(H, sh(Sh, 0, 0, 90)), SHAFT['tooth_z0'] + (COUPLER['tooth_top'] - SHAFT['tooth_z0'])  - SHAFT['tooth_z0']))
    print('cross turned 90 deg: identical part (4-fold symmetric): overlaps hub %.4f, shaft %.4f mm3' % (ov(H, sh(C, 0, 0, 90)), ov(sh(C, 0, 0, 90), Sh)))
    print('cross upside down: identical part (mirror symmetric in z): overlap with hub %.4f, shaft %.4f mm3' % (ov(H, C), ov(C, Sh)))
    for nm, m in (('hub', H), ('cross', C), ('shaft', Sh)):
        r = np.hypot(m.vertices[:, 0], m.vertices[:, 1]).max()
        print('%-6s outer radius %.2f mm (+ offset %.1f) against the base cup radius %.1f; overlap with the base block %.4f mm3' % (nm, r, st, YAWO['cup_r'], ov(B, sh(m, 0, 0))))


if __name__ == '__main__':
    mode = sys.argv[1] if len(sys.argv) > 1 else 'all'
    if mode in ('fit', 'all'): fit()
    if mode in ('offsets', 'all'): offsets()
    if mode in ('flip', 'all'): flip()
    if mode in ('slide', 'all'): slide(True); slide(False)
    if mode in ('yaw', 'all'): yaw()
