"""FEA of base_block + tower_upper (bonded, 100 % solid PLA) under the arm loads at the bearing seats, the yaw servo's
stall torque at the case-screw seats, and the mast load at the socket. Usage:
    python base_analysis/fea_run.py {old|old_feet|new} [--coarse]
Geometry: old = commit 334b95c block (fixed on its whole bottom face); old_feet = same, but only the 4 foot disks
carry it (rigid); new = out/step of the current CAD (fixed on its whole bottom face).
Writes base_analysis/fea_<tag>.json. Loads: base_analysis/loads.json (MuJoCo)."""
import json, math, os, sys, time
import numpy as np
BA = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BA); sys.path.insert(0, os.path.join(BA, '..', 'cad'))
import fea as F
from params import MAST_XY, TUBE_FIT, BOOM_Z, BOOM_LEN, TOWER, rel, SERVO, HALF_T, YAW_CSK_WALL

tag = sys.argv[1]
coarse = '--coarse' in sys.argv
STEPS = {'old': ['/tmp/base_old/base_block.step', '/tmp/base_old/tower_upper.step'],
         'old_feet': ['/tmp/base_old/base_block.step', '/tmp/base_old/tower_upper.step'],
         'new': [os.path.join(os.environ.get('STEPDIR', os.path.join(BA, '..', 'out', 'step')), 'base_block.step'), os.path.join(os.environ.get('TOWERDIR', os.path.join(BA, '..', 'out', 'step')), 'tower_upper.step')]}[tag]
L = json.load(open(os.path.join(BA, 'loads.json')))
ZP = L['point_P_mm'][2]                                   # 57 mm: mid-height of the two bearings
ZU = rel(0.5 * sum(TOWER['upper_bearing'])); ZL = rel(0.5 * sum(TOWER['lower_bearing']))   # bearing centres (abs z)
R_BORE = 11.025
RH = 1.0 if not coarse else 1.6

t0 = time.time()
mx, my = MAST_XY; hw = TUBE_FIT / 2
near = (-62, 62, -40, 40, 0, 72)
M = F.mesh(STEPS, h_near=3.2 * RH, h_far=9.0 * RH, near_box=near, bore=(0, 0, 44, 68, 20), h_bore=1.6 * RH, name=tag,
           extra_boxes=[((mx - 25, mx + 25, my - 25, my + 25, 0, 50), 3.2 * RH)], grow=18)
print(tag, 'mesh', M.n_nodes, 'nodes', M.n_el, 'tets', round(time.time() - t0), 's', flush=True)


# ---- supports ----
if tag == 'old_feet':
    feet = [(-125 + 18, -100 + 18), (-125 + 18, 100 - 18), (40 - 18, -100 + 18), (40 - 18, 100 - 18)]
    fixed = F.nodes_where(M, lambda p: abs(p[2] - 1.0) < 1e-3 and any(math.hypot(p[0] - a, p[1] - b) <= 10.0 for a, b in feet))
elif '--fix46' in sys.argv:      # tower_upper alone on a rigid base: fix the plane z = 46 under the flange
    fixed = F.nodes_where(M, lambda p: abs(p[2] - 46.0) < 1e-6 and abs(p[0] + 7.5) < 30 and abs(p[1]) < 21)
else:
    fixed = F.nodes_where(M, lambda p: abs(p[2]) < 1e-6)
print('fixed nodes', len(fixed), flush=True)

# ---- bearing seat triangles ----
def bore_tris(z0, z1):
    return F.tris(M, lambda c, i: abs(math.hypot(c[0], c[1]) - R_BORE) < 0.12 and z0 - 1e-6 <= c[2] <= z1 + 1e-6)
tri_l = bore_tris(48.0, 55.0); tri_u = bore_tris(59.0, 66.0)
tri_lip = F.tris(M, lambda c, i: abs(c[2] - 59.0) < 0.02 and 9.6 < math.hypot(c[0], c[1]) < 11.0 and M.tri_n[i][2] > 0.9)
print('bore tris', len(tri_l), len(tri_u), 'lip', len(tri_lip), flush=True)
seat_nodes = sorted({int(n) for t in (tri_l, tri_u) for i in t for n in M.tri_nodes[i]})


def radial_load(tri_idx, Fh):
    """Bearing -> housing: cosine radial pressure on the half of the bore facing Fh (N, 2-vector), total resultant = Fh."""
    Fh = np.asarray(Fh, float)
    mag = np.hypot(*Fh)
    if mag < 1e-9:
        return {}
    ang = math.atan2(Fh[1], Fh[0])
    f = np.zeros((len(tri_idx), 3)); proj = 0.0
    for k, i in enumerate(tri_idx):
        c = M.tri_c[i]; a = math.atan2(c[1], c[0]); w = max(0.0, math.cos(a - ang))
        rhat = np.array([math.cos(a), math.sin(a), 0.0])
        f[k] = M.tri_A[i] * w * rhat
        proj += (f[k] @ np.array([math.cos(ang), math.sin(ang), 0.0]))
    f *= mag / proj
    return F.nodal(M, tri_idx, f)


def bearing_case(load):
    """load: dict F_N, M_Nm = what the yaw link puts on the base, about P (0,0,57). Returns nodal forces on the housing."""
    Fx, Fy, Fz = load['F_N']; Mx, My, Mz = [v * 1000 for v in load['M_Nm']]     # N mm
    dz = ZU - ZL                                                                   # 11 mm between bearing centres
    zu, zl = ZU - ZP, ZL - ZP
    # forces on the housing at the two bearings (horizontal): Fu + Fl = (Fx, Fy); M = r_u x Fu + r_l x Fl
    #   Mx = -zu Fuy - zl Fly ; My = zu Fux + zl Flx   with Fl = Fh - Fu
    Fuy = (zl * Fy - Mx) / (zl - zu) if False else (Mx + zl * Fy) / (zl - zu)
    Fux = (My - zl * Fx) / (zu - zl)
    Fu = np.array([Fux, Fuy]); Fl = np.array([Fx, Fy]) - Fu
    loads = [radial_load(tri_u, Fu), radial_load(tri_l, Fl)]
    if abs(Fz) > 1e-9:
        loads.append(F.traction(M, tri_lip, (0, 0, Fz)))
    return F.add_loads(*loads), dict(F_upper_bearing_N=[round(v, 1) for v in Fu], F_lower_bearing_N=[round(v, 1) for v in Fl])


def yaw_screw_case(Mz_Nm):
    """Yaw servo stall: couple Mz on the four M2 countersunk seats (equal tangential forces about the screw group's centre)."""
    seats = []
    for (hx, hy) in SERVO['holes']:
        # servo frame: local x -> -y, local y -> +x (cad/parts FR_YAW)
        seats.append((hy, -hx))
    c = np.mean(seats, axis=0)
    zseat = rel(TOWER['floor_t']) - YAW_CSK_WALL                        # 6.8: outer surface of the 2.7 mm floor under the servo
    r = np.array([math.hypot(*(np.array(s) - c)) for s in seats])
    Fi = Mz_Nm * 1000 / r.sum()
    loads = []
    for (sx, sy), ri in zip(seats, r):
        t = np.array([-(sy - c[1]), (sx - c[0])]) / ri
        ti = F.tris(M, lambda cc, i: math.hypot(cc[0] - sx, cc[1] - sy) < 2.15 and zseat - 0.1 <= cc[2] <= zseat + 1.2)
        loads.append(F.traction(M, ti, (t[0] * Fi, t[1] * Fi, 0.0)))
    return F.add_loads(*loads), dict(force_per_screw_N=round(Fi, 1))


# ---- mast load: patches on the socket walls ----
def wall_tris(axis, coord, z0, z1, lo=None, hi=None):
    other = 1 - axis
    def pred(c, i):
        if abs(c[axis] - coord) > 0.02 or not (z0 <= c[2] <= z1):
            return False
        if lo is not None and not (lo <= c[other] <= hi):
            return False
        return abs(M.tri_n[i][axis]) > 0.99
    return F.tris(M, pred)


def mast_case(direction, H=5.0, w_mast_N=3.0, m_weight_Nmm=200.0):
    z_load = BOOM_Z; zt0, zt1, zb0, zb1 = 40.0, 46.0, 6.0, 12.0
    lever = 0.5 * (zt0 + zt1) - 0.5 * (zb0 + zb1)
    loads = []
    info = {}
    if direction == 'y':
        Rt = H * (z_load - 0.5 * (zb0 + zb1)) / lever; Rb = Rt - H
        loads.append(F.traction(M, wall_tris(1, my + hw, zt0, zt1), (0, Rt, 0)))        # +y wall, top rim, pushed +y
        loads.append(F.traction(M, wall_tris(1, my - hw, zb0, zb1), (0, -Rb, 0)))       # -y wall, bottom, pushed -y
        Rw = m_weight_Nmm / lever                                                       # weight moment: x walls
        loads.append(F.traction(M, wall_tris(0, mx + hw, zt0, zt1), (Rw, 0, 0)))
        loads.append(F.traction(M, wall_tris(0, mx - hw, zb0, zb1), (-Rw, 0, 0)))
        T = H * (BOOM_LEN - 10.25 - mx * -1 * 0 + 0)                                   # placeholder, replaced below
        T = H * ((mx - 10.25 + BOOM_LEN) - mx)                                          # bump at boom tip, arm to the mast axis (N mm)
        d = 2 * 6.6; Ft = T / d
        loads.append(F.traction(M, wall_tris(0, mx - hw, 6.0, 46.0, my + 3.0, my + hw), (-Ft, 0, 0)))
        loads.append(F.traction(M, wall_tris(0, mx + hw, 6.0, 46.0, my - hw, my - 3.0), (Ft, 0, 0)))
        info.update(R_top_N=round(Rt, 1), R_bottom_N=round(Rb, 1), torsion_Nmm=round(T), couple_force_N=round(Ft, 1))
        k = 1
    else:
        Rt = (H * (z_load - 0.5 * (zb0 + zb1)) + m_weight_Nmm) / lever; Rb = Rt - H
        loads.append(F.traction(M, wall_tris(0, mx + hw, zt0, zt1), (Rt, 0, 0)))
        loads.append(F.traction(M, wall_tris(0, mx - hw, zb0, zb1), (-Rb, 0, 0)))
        info.update(R_top_N=round(Rt, 1), R_bottom_N=round(Rb, 1))
        k = 0
    floor = F.tris(M, lambda c, i: abs(c[2] - 6.0) < 0.02 and abs(c[0] - mx) < hw and abs(c[1] - my) < hw and M.tri_n[i][2] > 0.99)
    loads.append(F.traction(M, floor, (0, 0, -w_mast_N)))
    return F.add_loads(*loads), info, k


# ---- cases ----
st, dy = L['static'], L['dynamic']
cases = {}; meta = {}
def add(name, loads, info=None):
    cases[name] = loads; meta[name] = info or {}
def bc(name, load):
    l, i = bearing_case(load); add(name, l, i)

bc('static yaw 0, 50 g (M_y 1.45 N m)', st['straight level, yaw 0, 50 g'])
bc('static yaw 90, 50 g (M_x 1.33 N m)', st['straight level, yaw 90, 50 g'])
bc('swing 300 mm 0.8 s: peak moment', dy['swing +-90 at 300 mm, 0.8 s']['Mh']['at'])
bc('swing 300 mm 0.8 s: peak force', dy['swing +-90 at 300 mm, 0.8 s']['Fh']['at'])
bc('envelope: 4.8 N + 1.6 N m + 5.3 N down along x', dict(F_N=[4.8, 0, -5.33], M_Nm=[0, 1.6, 0]))
bc('envelope along y', dict(F_N=[0, 4.8, -5.33], M_Nm=[-1.6, 0, 0]))
bc('unit: M_y 1 N m', dict(F_N=[0, 0, 0], M_Nm=[0, 1.0, 0]))
bc('unit: M_x 1 N m', dict(F_N=[0, 0, 0], M_Nm=[1.0, 0, 0]))
bc('unit: F_x 5 N at P', dict(F_N=[5.0, 0, 0], M_Nm=[0, 0, 0]))
l, i = yaw_screw_case(1.47); add('yaw stall 1.47 N m at the M2 seats', l, i)
mast_info = {}
for dname in ('y', 'x'):
    l, i, k = mast_case(dname); add(f'mast: 5 N bump along {dname} at the boom tip + weight', l, i)
if '--mast' in sys.argv:
    cases = {k: v for k, v in cases.items() if k.startswith('mast')}
    tag = tag + '_mast'
if '--unit' in sys.argv:
    cases = {k: v for k, v in cases.items() if k.startswith('unit') or k.startswith('envelope: ')}
    tag = tag + ('_fix46' if '--fix46' in sys.argv else '') + '_unit'
print('cases', len(cases), flush=True)
res = F.run(M, cases, fixed, os.path.join('/tmp', 'fea_' + tag), name=tag)
meta = {k: meta.get(k, {}) for k in cases}
print('solved', round(time.time() - t0), 's', flush=True)

out = dict(mesh=dict(nodes=M.n_nodes, tets=M.n_el, h_near_mm=3.2 * RH), fixed_nodes=len(fixed), cases={})
xyz_seat = M.xyz[[M.idx[n] for n in seat_nodes]]
P = np.array([0, 0, ZP])
vm_region = lambda mask, vm: float(vm[mask].max()) if mask.any() else None
z = M.xyz[:, 2]
for name, r in res.items():
    U, vm = r['U'], r['vm']
    t, th = F.rigid_fit(xyz_seat, U[[M.idx[n] for n in seat_nodes]], P)
    d = dict(info=meta[name], max_disp_um=round(1000 * float(np.linalg.norm(U, axis=1).max()), 3),
             seat_translation_um=[round(1000 * v, 3) for v in t], seat_rotation_urad=[round(1e6 * v, 2) for v in th])
    # stress: all nodes; excluding nodes within 1.5 mm of a loaded patch (nodal load concentration); by region
    d['vm_max_MPa'] = round(float(vm.max()), 3)
    d['vm_p99_MPa'] = round(float(np.percentile(vm, 99)), 3)
    hi = int(np.argmax(vm)); d['vm_max_at_mm'] = [round(float(v), 1) for v in M.xyz[hi]]
    d['vm_max_tower_upper_MPa'] = round(vm_region(z > 46.05, vm), 3)
    d['vm_max_block_below_46_MPa'] = round(vm_region(z < 45.95, vm), 3)
    # mast cases: patch displacement along the force
    if name.startswith('mast'):
        axis = 1 if ' y ' in name else 0
        tp = F.tris(M, lambda c, i: abs(c[axis] - ((my if axis else mx) + hw)) < 0.02 and 40 <= c[2] <= 46 and abs(M.tri_n[i][axis]) > 0.99)
        bt = F.tris(M, lambda c, i: abs(c[axis] - ((my if axis else mx) - hw)) < 0.02 and 6 <= c[2] <= 12 and abs(M.tri_n[i][axis]) > 0.99)
        ut = np.mean([U[M.idx[int(n)], axis] for i in tp for n in M.tri_nodes[i]]); ub = np.mean([U[M.idx[int(n)], axis] for i in bt for n in M.tri_nodes[i]])
        # tube pushes +axis at the top: wall at the top moves +, wall at the bottom (the other wall) moves -: rotation of the socket
        theta = (ut - ub) / 34.0; u46 = ut + theta * 3.0
        d['top_rim_disp_um'] = round(1000 * float(ut), 2); d['bottom_disp_um'] = round(1000 * float(ub), 2)
        d['boom_tip_from_socket_mm'] = round(float(u46 + theta * (BOOM_Z - 46.0)), 4)
        d['socket_tilt_urad'] = round(1e6 * float(theta), 1)
    out['cases'][name] = d
    print(name, {k: v for k, v in d.items() if k != 'info'}, flush=True)
json.dump(out, open(os.path.join(os.environ.get('FEA_OUT', BA), f'fea_{tag}' + ('_coarse' if coarse else '') + '.json'), 'w'), indent=1)

