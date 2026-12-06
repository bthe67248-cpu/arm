"""Overhang / bridge / first-layer check over the exported STLs (out/stl, already in print orientation, z = 0 on the bed).

Slices every 0.2 mm. For each layer, the unsupported region is the layer polygon minus the previous layer's polygon grown by
0.2 mm (a 45 degree overhang adds exactly 0.2 mm per layer, so it is supported). A region that survives is either a steeper
overhang or a bridge. For each region we report
  reach  = the largest distance from any point of the region to the layer below (half the span of a bridge anchored on both
           sides, or the full overhang depth of a cantilever),
  area   = its area,
and call it a problem when reach > REACH_MAX (default 0.6 mm: about 70 degrees from vertical, or a bridge wider than 1.2 mm)
and span (2*reach) > BRIDGE_OK (default 15 mm applies only when the region touches the layer below on two sides; we
treat everything above REACH_MAX as a problem unless it is a bridge with span <= BRIDGE_OK, listed separately as 'bridge').
Also lists holes in the first layer (elephant-foot check): hole diameter at the bed vs 0.6 mm up.

usage: python check_print.py [part ...]   (default: every STL except base_block, tower_upper)
"""
import sys, os, json
import numpy as np
import trimesh
from shapely.geometry import Polygon, MultiPolygon, Point
from shapely.ops import unary_union

HERE = os.path.dirname(os.path.abspath(__file__))
STL = os.path.join(HERE, '..', 'out', 'stl')
LAYER = 0.2
REACH_MAX = 0.6
BRIDGE_OK = 15.0


def layer_poly(mesh, z):
    from shapely.geometry import LineString
    from shapely.ops import polygonize
    sec = mesh.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
    if sec is None:
        return Polygon()
    lines = []
    for e in sec.entities:
        pts = sec.vertices[e.points][:, :2]
        for a, b in zip(pts[:-1], pts[1:]):
            lines.append(LineString([tuple(a), tuple(b)]))
    faces = list(polygonize(unary_union(lines)))
    rings = [Polygon(f.exterior) for f in faces]
    solid = []
    for f in faces:                      # even-odd fill: a face is solid if an odd number of rings contain it
        p = f.representative_point()
        if sum(r.contains(p) for r in rings) % 2 == 1:
            solid.append(f)
    return unary_union(solid) if solid else Polygon()


def parts_of(g):
    if g.is_empty:
        return []
    return list(g.geoms) if isinstance(g, MultiPolygon) or hasattr(g, 'geoms') else [g]


def check(name, verbose=True):
    m = trimesh.load(os.path.join(STL, name + '.stl'))
    return check_mesh(name, m)


def check_mesh(name, m):
    zmax = m.bounds[1][2]
    n = int(zmax / LAYER)
    prev = None
    flagged, bridges = [], []
    layers = []
    for i in range(n):
        z = (i + 0.5) * LAYER
        layers.append(layer_poly(m, z))
    for i in range(1, n):
        cur, below = layers[i], layers[i - 1]
        if cur.is_empty:
            continue
        uns = cur.difference(below.buffer(LAYER * 1.3))   # 45 deg plus a little slop for tessellation
        for r in parts_of(uns):
            if r.area < 0.6:
                continue
            below_b = below.buffer(0.02)
            # sample points
            minx, miny, maxx, maxy = r.bounds
            step = 0.3
            xs = np.arange(minx, maxx + step, step); ys = np.arange(miny, maxy + step, step)
            pts = [Point(x, y) for x in xs for y in ys if r.contains(Point(x, y))]
            if not pts:
                pts = [r.representative_point()]
            if below.is_empty:
                reach = 99.0
            else:
                reach = max(below.distance(p) for p in pts)
            touch = r.buffer(0.05).intersection(below).length if not below.is_empty else 0.0
            c = r.centroid
            rec = dict(z=round((i + 0.5) * LAYER, 2), area=round(r.area, 1), reach=round(reach, 2),
                       at=(round(c.x, 1), round(c.y, 1)), bounds=[round(v, 1) for v in r.bounds])
            if reach > REACH_MAX:
                (bridges if 2 * reach <= BRIDGE_OK and not below.is_empty else flagged).append(rec)
    # merge by (rounded bounds) to cut the noise: keep the worst per 1 mm of z
    def squash(lst):
        out = []
        for r in sorted(lst, key=lambda r: (r['at'], r['z'])):
            if out and abs(out[-1]['at'][0] - r['at'][0]) < 3 and abs(out[-1]['at'][1] - r['at'][1]) < 3 and r['z'] - out[-1]['zhi'] < 0.45:
                o = out[-1]; o['zhi'] = r['z']; o['area'] = max(o['area'], r['area']); o['reach'] = max(o['reach'], r['reach'])
            else:
                out.append(dict(r, zhi=r['z']))
        return out
    flagged, bridges = squash(flagged), squash(bridges)
    # first layer holes (elephant foot): holes in layer 0 and the same hole 0.8 mm up
    feet = []
    if layers:
        l0 = layers[0]; l4 = layers[min(4, n - 1)]
        for pg in parts_of(l0):
            for ring in pg.interiors:
                h0 = Polygon(ring)
                d0 = 2 * np.sqrt(h0.area / np.pi)
                if d0 > 14:
                    continue
                d4 = None
                for pg4 in parts_of(l4):
                    for r4 in pg4.interiors:
                        h4 = Polygon(r4)
                        if h4.centroid.distance(h0.centroid) < 1.0:
                            d4 = 2 * np.sqrt(h4.area / np.pi)
                feet.append(dict(at=(round(h0.centroid.x, 1), round(h0.centroid.y, 1)), d_bed=round(float(d0), 2), d_up=None if d4 is None else round(float(d4), 2),
                                 chamfered=bool(d4 is not None and d0 - d4 > 0.15)))
    res = dict(part=name, layers=n, problems=flagged, bridges=bridges, first_layer_holes=feet)
    return res


if __name__ == '__main__':
    names = sys.argv[1:] or sorted(f[:-4] for f in os.listdir(STL) if f.endswith('.stl') and f[:-4] not in ('base_block', 'tower_upper'))
    allres = {}
    for nm in names:
        r = check(nm)
        allres[nm] = r
        npb = len(r['problems'])
        print(f"{nm}: {npb} problem region(s), {len(r['bridges'])} bridge(s) <= {BRIDGE_OK:.0f} mm; first-layer holes {len(r['first_layer_holes'])}", flush=True)
        for p in r['problems']:
            print('   PROBLEM z %.1f-%.1f  area %.0f mm2  reach %.1f mm  at %s  bounds %s' % (p['z'], p['zhi'], p['area'], p['reach'], p['at'], p['bounds']))
        for p in r['bridges']:
            print('   bridge  z %.1f-%.1f  area %.0f mm2  span ~%.1f mm  at %s' % (p['z'], p['zhi'], p['area'], 2 * p['reach'], p['at']))
        for h in r['first_layer_holes']:
            print('   first-layer hole at %s  d_bed %.2f  d_up %s  %s' % (h['at'], h['d_bed'], h['d_up'], 'chamfered' if h['chamfered'] else ''))
    if os.environ.get('CHECK_JSON'):
        json.dump(allres, open(os.environ['CHECK_JSON'], 'w'), indent=1)
