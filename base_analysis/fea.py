"""Minimal gmsh + CalculiX linear-static toolkit for the base (my own, small; the arm-link FEA lives with the fea agent).
Units: mm, N, MPa. PLA: E 3200 MPa, nu 0.35, fully solid.

  M = mesh([step, ...], h_near, h_far, ...)       conformal quadratic-tet mesh of the listed STEP solids (fragmented = bonded)
  M.tris(pred)                                      6-node surface triangles whose centroid passes pred(c)
  loads = M.traction(tris, F_vec)                   nodal forces for a uniform traction, total F_vec
  run(M, cases, fixed_nodes, workdir)               cases = {name: {node: (fx, fy, fz)}} -> results per case (U, S per node)
"""
import os, subprocess, re, math
import numpy as np
import gmsh

E_PLA, NU_PLA = 3200.0, 0.35
CCX = '/usr/bin/ccx'
# gmsh 10-node tet order -> CalculiX C3D10 order (edges 3-0, 3-2, 3-1 are swapped at the end)
G2C = [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]


class Mesh:
    pass


def mesh(step_files, h_near, h_far, near_box=None, bore=None, h_bore=None, name='m', grow=15.0, extra_boxes=()):
    gmsh.initialize()
    gmsh.option.setNumber('General.Terminal', 0)
    gmsh.model.add(name)
    ents = []
    for f in step_files:
        ents += gmsh.model.occ.importShapes(f)
    gmsh.model.occ.synchronize()
    if len(ents) > 1:
        gmsh.model.occ.fragment(ents[:1], ents[1:])
        gmsh.model.occ.synchronize()
    fields = []
    def box_field(bx, vin):
        f = gmsh.model.mesh.field.add('Box')
        gmsh.model.mesh.field.setNumber(f, 'VIn', vin); gmsh.model.mesh.field.setNumber(f, 'VOut', h_far)
        for k, v in zip(('XMin', 'XMax', 'YMin', 'YMax', 'ZMin', 'ZMax'), bx):
            gmsh.model.mesh.field.setNumber(f, k, v)
        gmsh.model.mesh.field.setNumber(f, 'Thickness', grow)
        fields.append(f)
    if near_box:
        box_field(near_box, h_near)
    for (bx, h) in extra_boxes:
        box_field(bx, h)
    if bore:   # (x, y, z0, z1, radius) cylinder refinement around the bearing housing
        f = gmsh.model.mesh.field.add('Cylinder')
        gmsh.model.mesh.field.setNumber(f, 'VIn', h_bore); gmsh.model.mesh.field.setNumber(f, 'VOut', h_far)
        gmsh.model.mesh.field.setNumber(f, 'XCenter', bore[0]); gmsh.model.mesh.field.setNumber(f, 'YCenter', bore[1])
        gmsh.model.mesh.field.setNumber(f, 'ZCenter', 0.5 * (bore[2] + bore[3]))
        gmsh.model.mesh.field.setNumber(f, 'XAxis', 0); gmsh.model.mesh.field.setNumber(f, 'YAxis', 0)
        gmsh.model.mesh.field.setNumber(f, 'ZAxis', 0.5 * (bore[3] - bore[2]))
        gmsh.model.mesh.field.setNumber(f, 'Radius', bore[4])
        fields.append(f)
    mn = gmsh.model.mesh.field.add('Min')
    gmsh.model.mesh.field.setNumbers(mn, 'FieldsList', fields)
    gmsh.model.mesh.field.setAsBackgroundMesh(mn)
    gmsh.option.setNumber('Mesh.MeshSizeExtendFromBoundary', 0)
    gmsh.option.setNumber('Mesh.MeshSizeFromPoints', 0)
    gmsh.option.setNumber('Mesh.MeshSizeFromCurvature', 0)
    gmsh.option.setNumber('Mesh.Algorithm3D', 1)
    gmsh.option.setNumber('Mesh.MeshSizeMax', h_far)
    gmsh.option.setNumber('Mesh.MeshSizeMin', min(h_near, h_bore or h_near) * 0.8)
    gmsh.model.mesh.generate(3)
    gmsh.option.setNumber('Mesh.SecondOrderLinear', 1)
    gmsh.model.mesh.setOrder(2)
    M = Mesh()
    tags, xyz, _ = gmsh.model.mesh.getNodes()
    order = np.argsort(tags)
    M.node_tags = np.asarray(tags)[order]
    M.xyz = np.asarray(xyz).reshape(-1, 3)[order]
    M.idx = {int(t): i for i, t in enumerate(M.node_tags)}
    et, en = gmsh.model.mesh.getElementsByType(11)
    M.el_tags = np.asarray(et, int); M.tets = np.asarray(en, int).reshape(-1, 10)[:, G2C]
    tt, tn = gmsh.model.mesh.getElementsByType(9)
    M.tri_nodes = np.asarray(tn, int).reshape(-1, 6)
    gmsh.finalize()
    M.n_nodes = len(M.node_tags); M.n_el = len(M.el_tags)
    M.pos = lambda tag: M.xyz[M.idx[int(tag)]]
    xyzt = M.xyz[[M.idx[int(t)] for t in M.tri_nodes[:, :3].ravel()]].reshape(-1, 3, 3)
    M.tri_c = xyzt.mean(axis=1)
    M.tri_A = 0.5 * np.linalg.norm(np.cross(xyzt[:, 1] - xyzt[:, 0], xyzt[:, 2] - xyzt[:, 0]), axis=1)
    M.tri_n = np.cross(xyzt[:, 1] - xyzt[:, 0], xyzt[:, 2] - xyzt[:, 0]); M.tri_n /= np.linalg.norm(M.tri_n, axis=1)[:, None]
    return M


def tris(M, pred):
    """indices of surface triangles whose centroid and all 3 corner nodes' positions pass pred(c, nodes_xyz)."""
    out = []
    for i in range(len(M.tri_c)):
        c = M.tri_c[i]
        if pred(c, i):
            out.append(i)
    return np.array(out, int)


def nodal(M, tri_idx, force_per_tri):
    """Consistent nodal forces for a quadratic triangle with uniform traction: mid-side nodes get A/3 each, corners 0.
    force_per_tri: (n, 3) total force vector on each triangle."""
    f = {}
    for k, i in enumerate(tri_idx):
        for nd in M.tri_nodes[i, 3:]:
            f.setdefault(int(nd), np.zeros(3))
            f[int(nd)] += force_per_tri[k] / 3.0
    return f


def traction(M, tri_idx, F_vec):
    """Uniform traction over the given triangles, total force F_vec (3,)."""
    A = M.tri_A[tri_idx]
    return nodal(M, tri_idx, np.outer(A / A.sum(), np.asarray(F_vec, float)))


def add_loads(*ds):
    out = {}
    for d in ds:
        for k, v in d.items():
            out[k] = out.get(k, 0) + v
    return out


def nodes_where(M, pred):
    return [int(t) for t, p in zip(M.node_tags, M.xyz) if pred(p)]


def write_inp(M, path, fixed, cases, E=E_PLA, nu=NU_PLA):
    with open(path, 'w') as f:
        f.write('*NODE, NSET=NALL\n')
        for t, p in zip(M.node_tags, M.xyz):
            f.write(f'{int(t)}, {p[0]:.6f}, {p[1]:.6f}, {p[2]:.6f}\n')
        f.write('*ELEMENT, TYPE=C3D10, ELSET=EALL\n')
        for t, n in zip(M.el_tags, M.tets):
            f.write(f'{int(t)}, ' + ', '.join(str(int(x)) for x in n) + '\n')
        f.write('*NSET, NSET=FIXED\n')
        fx = list(fixed)
        for i in range(0, len(fx), 10):
            f.write(', '.join(str(x) for x in fx[i:i + 10]) + ',\n')
        f.write(f'*MATERIAL, NAME=PLA\n*ELASTIC\n{E}, {nu}\n*SOLID SECTION, ELSET=EALL, MATERIAL=PLA\n')
        f.write('*BOUNDARY\nFIXED, 1, 3\n')
        for k, (name, loads) in enumerate(cases.items()):
            f.write(f'*STEP, NAME=S{k}\n*STATIC\n*CLOAD, OP=NEW\n')
            for nd, v in loads.items():
                for d in range(3):
                    if abs(v[d]) > 1e-12:
                        f.write(f'{nd}, {d + 1}, {v[d]:.8g}\n')
            if k == 0:
                f.write('*NODE FILE\nU\n*EL FILE\nS\n')
            f.write('*END STEP\n')


def _frd_blocks(path):
    """list of (name, {node: values}) in file order."""
    blocks = []; cur = None
    for line in open(path):
        if line.startswith(' -4'):
            nm = line.split()[1]
            cur = (nm, {}); blocks.append(cur)
        elif line.startswith(' -1') and cur is not None:
            node = int(line[3:13]); n = (len(line.rstrip('\n')) - 13) // 12
            cur[1][node] = [float(line[13 + 12 * j:25 + 12 * j]) for j in range(n)]
        elif line.startswith(' -3'):
            cur = None
    return blocks


def run(M, cases, fixed, workdir, name='job', threads=1):
    os.makedirs(workdir, exist_ok=True)
    path = os.path.join(workdir, name + '.inp')
    write_inp(M, path, fixed, cases)
    env = dict(os.environ, OMP_NUM_THREADS=str(threads), CCX_NPROC_STIFFNESS='1', CCX_NPROC_EQUATION_SOLVER='1')
    r = subprocess.run([CCX, name], cwd=workdir, env=env, capture_output=True, text=True)
    if not os.path.exists(os.path.join(workdir, name + '.frd')):
        raise RuntimeError(r.stdout[-2000:] + r.stderr[-2000:])
    blocks = _frd_blocks(os.path.join(workdir, name + '.frd'))
    disp = [b for b in blocks if b[0] == 'DISP']; stress = [b for b in blocks if b[0] == 'STRESS']
    res = {}
    for k, cname in enumerate(cases):
        U = np.zeros((M.n_nodes, 3)); S = np.zeros((M.n_nodes, 6))
        for nd, v in disp[k][1].items():
            U[M.idx[nd]] = v[:3]
        for nd, v in stress[k][1].items():
            S[M.idx[nd]] = v[:6]
        sx, sy, sz, txy, tyz, tzx = S.T
        vm = np.sqrt(0.5 * ((sx - sy) ** 2 + (sy - sz) ** 2 + (sz - sx) ** 2) + 3 * (txy ** 2 + tyz ** 2 + tzx ** 2))
        res[cname] = dict(U=U, S=S, vm=vm)
    return res


def rigid_fit(xyz, U, P):
    """Least-squares rigid motion u = t + theta x (x - P) of the points xyz with displacements U: returns (t at P, theta)."""
    r = xyz - np.asarray(P)
    n = len(r)
    A = np.zeros((3 * n, 6)); b = U.reshape(-1)
    for i in range(n):
        x, y, z = r[i]
        A[3 * i:3 * i + 3, :3] = np.eye(3)
        A[3 * i:3 * i + 3, 3:] = np.array([[0, z, -y], [-z, 0, x], [y, -x, 0]])   # theta x r = -r x theta
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    return sol[:3], sol[3:]
