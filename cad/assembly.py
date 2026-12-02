"""Forward kinematics, meshes in link frames, interference and joint-range checks."""
import math, os, pickle
import numpy as np
import trimesh
from params import *
from lib import servo_dummy, transform
import parts as P

LINKS = ['base', 'yaw', 'pinion', 'upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2']
PARENT = {'yaw': 'base', 'pinion': 'yaw', 'upper': 'yaw', 'fore': 'upper', 'wrist': 'fore', 'roll': 'wrist', 'jaw': 'roll', 'jaw2': 'roll'}
# joint origin in parent frame, axis in parent frame (after origin)
JOINTS = {
    'yaw':   ((0, 0, 0), (0, 0, 1)),
    'pinion': ((SH_PINION_X, 0, H_SHOULDER), (0, -1, 0)),   # driven: q = -SH_RATIO * (q_upper - SH_Q2_TIMING), see fk()
    'upper': ((0, 0, H_SHOULDER), (0, -1, 0)),
    'fore':  ((L2, 0, 0), (0, -1, 0)),
    'wrist': ((L3, 0, 0), (0, -1, 0)),
    'roll':  ((ROLL_FACE_X, 0, 0), (1, 0, 0)),
    'jaw':   ((PIVOT_L[0], PIVOT_L[1], 0), (0, 0, -1)),   # left finger, + opens
    'jaw2':  ((PIVOT_R[0], PIVOT_R[1], 0), (0, 0, 1)),    # right finger, geared to the left one (same angle)
}
JOINT_NAMES = ['yaw', 'upper', 'fore', 'wrist', 'roll', 'jaw']
CACHE = os.path.join(os.path.dirname(__file__), '..', 'out', 'mesh_cache.pkl')


def rot(axis, a):
    axis = np.asarray(axis, float); axis = axis / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def fk(q):
    """q: dict or list of 6 joint angles (rad). Returns {link: 4x4}."""
    if not isinstance(q, dict):
        q = dict(zip(JOINT_NAMES, q))
    q = dict(q); q.setdefault('jaw2', q.get('jaw', 0.0))
    q['pinion'] = -SH_RATIO * (q.get('upper', 0.0) - math.radians(SH_Q2_TIMING))   # the pinion turns against the gear
    T = {'base': np.eye(4)}
    for link in LINKS[1:]:
        o, ax = JOINTS[link]
        A = np.eye(4); A[:3, 3] = o; A[:3, :3] = rot(ax, q.get(link, 0.0))
        T[link] = T[PARENT[link]] @ A
    return T


# shapes in the link frame: parts are modelled at q=0 in link coordinates, except parts of the
# upper/fore/wrist/roll/jaw links which are modelled in coordinates whose origin is the joint.
# Base and yaw parts are in world coordinates (yaw joint at the origin).
# Upper link parts are modelled with origin on the shoulder axis already (frames FR_SH_U...),
# but elbow cradle / spacer are in upper frame too. Forearm parts: forearm frame. Etc.
OFFSETS = {'base': np.zeros(3), 'yaw': np.zeros(3), 'pinion': np.zeros(3), 'upper': np.zeros(3), 'fore': np.zeros(3),
           'wrist': np.zeros(3), 'roll': np.zeros(3), 'jaw': np.zeros(3), 'jaw2': np.zeros(3)}

# servo frames are given in the HOLDING link's frame; yaw/shoulder frames are in world-like coordinates
SERVO_IN_LINK_SHIFT = {'base': np.zeros(3), 'yaw': np.zeros(3)}


def shape_to_mesh(shape, tol=0.08):
    v, f = shape.tessellate(tol, 0.3)
    v = np.array([(p.x, p.y, p.z) for p in v]); f = np.array(f)
    m = trimesh.Trimesh(v, f, process=True)
    if not m.is_watertight and tol > 0.02:      # the involute gear solids tessellate with open edges at 0.08: retry finer (mesh booleans need watertight meshes)
        return shape_to_mesh(shape, 0.02)
    return m


def load_meshes(rebuild=False):
    if os.path.exists(CACHE) and not rebuild:
        return pickle.load(open(CACHE, 'rb'))
    meshes = {}
    for name, (fn, link, qty) in P.PARTS.items():
        if link == 'none':
            continue
        shp = fn()
        m = shape_to_mesh(shp)
        meshes[name] = (link, m, 'part')
    for name, link, xc, y0 in P.SPACERS:
        meshes[name] = (link, shape_to_mesh(transform(P.PARTS['sh_spacer'][0](), np.eye(3), (xc, y0, 0.0))), 'part')
    for name, (fr, link) in P.SERVOS.items():
        m = shape_to_mesh(servo_dummy(fr))
        meshes['servo_' + name] = (link, m, 'servo')
    # bought parts that matter for collisions: mast and boom tubes, 608 bearings
    import cadquery as cq
    from lib import box as _box, cyl as _cyl
    mx, my = MAST_XY; h = TUBE / 2
    meshes['tube_mast'] = ('base', shape_to_mesh(_box((mx - h, my - h, Z0), (mx + h, my + h, Z0 + MAST_LEN))), 'bought')
    bx0 = mx - TUBE_FIT / 2
    meshes['tube_boom'] = ('base', shape_to_mesh(_box((bx0, my - h, BOOM_Z - h), (bx0 + BOOM_LEN, my + h, BOOM_Z + h))), 'bought')
    for nm, (z0, z1) in (('bearing_low', TOWER['lower_bearing']), ('bearing_up', TOWER['upper_bearing'])):
        ring = _cyl((0, 0, rel(z0)), (0, 0, 1), 11, z1 - z0).cut(_cyl((0, 0, rel(z0) - 1), (0, 0, 1), 4, 9))
        meshes[nm] = ('base', shape_to_mesh(ring), 'bought')
    # shoulder 608 bearings (outer races sit in the walls: yaw link; inner races turn with the shaft but the ring is a conservative full ring)
    for sg in (1, -1):
        for nm, xc in (('pin', SH_PINION_X), ('gear', 0.0)):
            y0, y1 = sorted((sg * SH_Y['rim_in'] + sg * 0.1, sg * SH_Y['brg_out'] - sg * 0.1))
            ring = _cyl((xc, y0, H_SHOULDER), (0, 1, 0), 11, y1 - y0).cut(_cyl((xc, y0 - 1, H_SHOULDER), (0, 1, 0), 4, y1 - y0 + 2))
            meshes['bearing_sh_%s_%s' % (nm, 'L' if sg > 0 else 'R')] = ('yaw', shape_to_mesh(ring), 'bought')
    # the shoulder servos and turntable live in world coordinates of the yaw link (fine: yaw axis at 0)
    # upper-link parts: modelled with origin at the shoulder axis -> nothing to shift
    os.makedirs(os.path.dirname(CACHE), exist_ok=True)
    pickle.dump(meshes, open(CACHE, 'wb'))
    return meshes


def posed(meshes, q, names=None):
    T = fk(q)
    out = {}
    for name, (link, m, kind) in meshes.items():
        if names and name not in names:
            continue
        mm = m.copy(); mm.apply_transform(T[link]); out[name] = (link, mm, kind)
    return out


def overlap_volume(a, b):
    if not a.bounds_overlap if hasattr(a, 'bounds_overlap') else False:
        return 0.0
    lo = np.maximum(a.bounds[0], b.bounds[0]); hi = np.minimum(a.bounds[1], b.bounds[1])
    if np.any(hi <= lo):
        return 0.0
    try:
        import manifold3d as mf
        def to_m(t):
            return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32),
                                       tri_verts=np.asarray(t.faces, np.uint32)))
        r = to_m(a) ^ to_m(b)
        return float(r.volume())
    except Exception as e:
        i = trimesh.boolean.intersection([a, b], engine='manifold')
        return float(i.volume) if i is not None and len(i.faces) else 0.0


def interference(meshes, q, pairs=None, tol=1.0):
    pm = posed(meshes, q)
    names = list(pm)
    hits = []
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            a, b = names[i], names[j]
            if pairs and (a, b) not in pairs and (b, a) not in pairs:
                continue
            v = overlap_volume(pm[a][1], pm[b][1])
            if v > tol:
                hits.append((a, b, round(v, 1)))
    return hits
