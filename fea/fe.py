"""Small FE toolkit: CadQuery shape -> gmsh 2nd-order tets -> CalculiX linear static / modal.

Units: mm, N, tonne, MPa, s (density in t/mm^3, accelerations in mm/s^2).
Everything is expressed in the LINK frame of cad/params.py (the frame the parts are modelled in).
"""
import os, sys, math, subprocess, time, json, re
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..'))
for p in (os.path.join(ROOT, 'cad'), os.path.join(ROOT, 'sim')):
    if p not in sys.path:
        sys.path.insert(0, p)
WORK = os.path.join(HERE, 'work')
os.makedirs(WORK, exist_ok=True)

# ---------------------------------------------------------------- material
PLA = dict(E1=3200.0, E3=2600.0, nu12=0.35, nu13=0.30, G12=1185.0, G13=950.0, rho_solid=1.24e-9)
ALLOW = dict(inplane=45.0, across=20.0)          # MPa, tensile strength in the layer plane / across layers
G_MM = 9810.0                                     # mm/s^2


def _frame_from_normal(n):
    n = np.asarray(n, float); n = n / np.linalg.norm(n)
    a = np.eye(3)[np.argmin(np.abs(n))]
    e1 = a - n * (a @ n); e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    return e1, e2, n


# ---------------------------------------------------------------- body (meshed part)
class Body:
    """One printed part. shape: CadQuery shape in the link frame. layer_n: layer (print z) normal in that frame."""

    def __init__(self, name, shape, layer_n=(0, 0, 1), h=1.5, hmin=0.45, curv=12, refine=(), E_scale=1.0,
                 mass_g=None, iso=False):
        self.name, self.shape, self.layer_n = name, shape, np.asarray(layer_n, float)
        self.h, self.hmin, self.curv, self.refine = h, hmin, curv, list(refine)
        self.E_scale, self.mass_g, self.iso = E_scale, mass_g, iso
        self._mesh()

    def _mesh(self):
        import cadquery as cq, gmsh
        path = os.path.join(WORK, f'{self.name}.step')
        cq.exporters.export(cq.Workplane().add(self.shape), path)
        gmsh.initialize(); gmsh.option.setNumber('General.Terminal', 0)
        try:
            gmsh.model.add(self.name)
            gmsh.model.occ.importShapes(path); gmsh.model.occ.synchronize()
            gmsh.option.setNumber('Mesh.MeshSizeMax', self.h)
            gmsh.option.setNumber('Mesh.MeshSizeMin', self.hmin)
            gmsh.option.setNumber('Mesh.MeshSizeFromCurvature', self.curv)
            gmsh.option.setNumber('Mesh.Algorithm3D', 1)
            gmsh.option.setNumber('Mesh.Optimize', 1)
            fields = []
            for k, (c, r, s) in enumerate(self.refine):         # ball refinement (centre, radius, size)
                f = gmsh.model.mesh.field.add('Ball')
                gmsh.model.mesh.field.setNumber(f, 'XCenter', float(c[0])); gmsh.model.mesh.field.setNumber(f, 'YCenter', float(c[1]))
                gmsh.model.mesh.field.setNumber(f, 'ZCenter', float(c[2])); gmsh.model.mesh.field.setNumber(f, 'Radius', float(r))
                gmsh.model.mesh.field.setNumber(f, 'Thickness', float(r)); gmsh.model.mesh.field.setNumber(f, 'VIn', float(s))
                gmsh.model.mesh.field.setNumber(f, 'VOut', float(self.h)); fields.append(f)
            if fields:
                mf = gmsh.model.mesh.field.add('Min'); gmsh.model.mesh.field.setNumbers(mf, 'FieldsList', fields)
                gmsh.model.mesh.field.setAsBackgroundMesh(mf)
            gmsh.model.mesh.generate(3); gmsh.model.mesh.setOrder(2)
            et, nt = gmsh.model.mesh.getElementsByType(11)
            try:                                                   # curved mid-nodes can invert a sliver: fall back to straight-sided
                q = np.asarray(gmsh.model.mesh.getElementQualities(et, 'minSJ'))
            except Exception:
                q = np.ones(1)
            if q.min() <= 0.0:
                print(f'  [mesh] {self.name}: minSJ {q.min():.3g} -> straight-sided mid-nodes', flush=True)
                gmsh.model.mesh.setOrder(1)
                gmsh.option.setNumber('Mesh.SecondOrderLinear', 1); gmsh.model.mesh.setOrder(2)
                et, nt = gmsh.model.mesh.getElementsByType(11)
            tags, coords, _ = gmsh.model.mesh.getNodes()
            order = np.argsort(tags); tags = np.asarray(tags)[order]; coords = np.asarray(coords).reshape(-1, 3)[order]
            conn = np.asarray(nt).reshape(-1, 10)
            idx = np.searchsorted(tags, conn)
            used = np.unique(idx); remap = -np.ones(len(tags), int); remap[used] = np.arange(len(used))
            self.nodes = coords[used]; e = remap[idx]
            e = e[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]]              # gmsh -> CalculiX C3D10 ordering
            self.tets = e
        finally:
            gmsh.finalize()
        c = self.nodes[self.tets[:, :4]]
        v = np.einsum('ij,ij->i', np.cross(c[:, 1] - c[:, 0], c[:, 2] - c[:, 0]), c[:, 3] - c[:, 0]) / 6.0
        if (v < 0).sum():                                         # flip negative tets (swap nodes 2<->3 and their mids)
            neg = v < 0
            t = self.tets[neg]
            t = t[:, [0, 2, 1, 3, 6, 5, 4, 8, 7, 9]]
            self.tets[neg] = t
            c = self.nodes[self.tets[:, :4]]
            v = np.einsum('ij,ij->i', np.cross(c[:, 1] - c[:, 0], c[:, 2] - c[:, 0]), c[:, 3] - c[:, 0]) / 6.0
        assert (v > 0).all(), 'bad tets'
        self.vol = float(v.sum()); self.elvol = v
        self.cent = c.mean(axis=1)
        self._faces()

    FACE = [(0, 1, 2, 4, 5, 6), (0, 3, 1, 7, 8, 4), (1, 3, 2, 8, 9, 5), (2, 3, 0, 9, 7, 6)]   # corner a,b,c ; mids

    def _faces(self):
        t = self.tets
        keys, owner, fid = [], [], []
        for f, (a, b, c, *_r) in enumerate(self.FACE):
            k = np.sort(t[:, [a, b, c]], axis=1)
            keys.append(k); owner.append(np.arange(len(t))); fid.append(np.full(len(t), f))
        keys = np.vstack(keys); owner = np.concatenate(owner); fid = np.concatenate(fid)
        _, inv, cnt = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
        inv = inv.ravel()
        bd = cnt[inv] == 1
        self.bf_elem, self.bf_id = owner[bd], fid[bd]
        self.bf_nodes = np.array([t[e, list(self.FACE[f])] for e, f in zip(self.bf_elem, self.bf_id)])  # (nf, 6)

    # ---- selections (all return local node / face index arrays)
    def face_mask(self, fn):
        """fn(P (n,3)) -> bool (n,). A boundary face is selected when all its 6 nodes satisfy fn."""
        ok = fn(self.nodes)
        return ok[self.bf_nodes].all(axis=1)

    def nodes_where(self, fn):
        ok = fn(self.nodes)
        n = np.unique(self.bf_nodes.ravel())
        return n[ok[n]]

    @property
    def rho_eff(self):
        if self.mass_g is None:
            return PLA['rho_solid']
        return self.mass_g * 1e-6 / self.vol          # g -> tonne

    def mass_fe_g(self):
        return self.rho_eff * self.vol * 1e6


# ---------------------------------------------------------------- selectors
def cyl_sel(c, axis, r, a0=-1e9, a1=1e9):
    """nodes within r of the line through c along axis, and axial coordinate within [a0, a1] of c."""
    c = np.asarray(c, float); a = np.asarray(axis, float); a = a / np.linalg.norm(a)

    def f(P):
        d = P - c
        ax = d @ a
        rad = np.linalg.norm(d - np.outer(ax, a), axis=1)
        return (rad <= r + 1e-6) & (ax >= a0 - 1e-6) & (ax <= a1 + 1e-6)
    return f


def box_sel(lo, hi):
    lo = np.asarray(lo, float); hi = np.asarray(hi, float)
    return lambda P: np.all((P >= lo - 1e-6) & (P <= hi + 1e-6), axis=1)


def any_sel(*fs):
    return lambda P: np.any([f(P) for f in fs], axis=0)


# ---------------------------------------------------------------- model
class Model:
    """Bodies + rigid patches (servo horns / cases as rigid bodies) + tied circles (screw clamps) + load cases."""

    def __init__(self, name, bodies):
        self.name = name
        self.bodies = {b.name: b for b in bodies}
        self.rigid = []       # dict(name, ref(3), parts=[(bodyname, node idx array)], fix=None|'all'|tuple of dof(1..6) fixed)
        self.ties = []        # (slave body, slave faces idx, master body, master faces idx, name)
        self.masses = []      # (rigid name, mass tonne) for modal
        self.cases = []       # list of dict(name, cload={rigidname:[(dof,val)]}, grav=(gx,gy,gz) or None)
        self.offset = {}
        n = 0
        for b in self.bodies.values():
            self.offset[b.name] = n; n += len(b.nodes)
        self.nnode = n

    # -- constraints
    def rigid_patch(self, name, ref, parts, fix=None):
        """parts: list of (body, selector fn). ref: reference point (moment arm origin).
        fix: None | 'all' | list of dof numbers 1..6 held at zero (1-3 translation, 4-6 rotation about x,y,z)."""
        pp = []
        for bn, fn in parts:
            idx = self.bodies[bn].nodes_where(fn)
            assert len(idx) > 0, f'rigid patch {name}: no nodes on {bn}'
            pp.append((bn, idx))
        self.rigid.append(dict(name=name, ref=np.asarray(ref, float), parts=pp, fix=fix))
        return sum(len(i) for _, i in pp)

    def tie_circle(self, slave, master, center, axis, r, tol=0.05, rm=None, name=None):
        """Bonded (clamped) circle between two planar faces, e.g. a screw clamp footprint."""
        c = np.asarray(center, float); a = np.asarray(axis, float); a = a / np.linalg.norm(a)
        rm = rm or r + 1.5

        def sel(rr):
            def f(P):
                d = P - c; ax = d @ a
                rad = np.linalg.norm(d - np.outer(ax, a), axis=1)
                return (rad <= rr) & (np.abs(ax) <= tol)
            return f
        fs = self.bodies[slave].face_mask(sel(r)); fm = self.bodies[master].face_mask(sel(rm))
        assert fs.sum() > 0 and fm.sum() > 0, f'tie {name}: no faces ({fs.sum()},{fm.sum()})'
        self.ties.append((slave, np.where(fs)[0], master, np.where(fm)[0], name or f'T{len(self.ties)}'))

    def tie_region(self, slave, master, fn_slave, fn_master, name=None):
        fs = self.bodies[slave].face_mask(fn_slave); fm = self.bodies[master].face_mask(fn_master)
        assert fs.sum() > 0 and fm.sum() > 0, f'tie {name}: no faces'
        self.ties.append((slave, np.where(fs)[0], master, np.where(fm)[0], name or f'T{len(self.ties)}'))

    # -- writing
    def write_inp(self, path, cases, modal=0, orthotropic=True):
        L = []
        L.append('*NODE, NSET=NBODY')
        for b in self.bodies.values():
            o = self.offset[b.name]
            for i, p in enumerate(b.nodes):
                L.append(f'{o + i + 1},{p[0]:.6f},{p[1]:.6f},{p[2]:.6f}')
        nid = self.nnode
        refnodes = []
        for r in self.rigid:
            nid += 1; r['ref_id'] = nid; nid += 1; r['rot_id'] = nid
            refnodes += [r['ref_id'], r['rot_id']]
            L.append('*NODE')
            L.append(f'{r["ref_id"]},{r["ref"][0]:.6f},{r["ref"][1]:.6f},{r["ref"][2]:.6f}')
            L.append(f'{r["rot_id"]},{r["ref"][0]:.6f},{r["ref"][1]:.6f},{r["ref"][2]:.6f}')
        eid = 0
        self.elem_range = {}
        for b in self.bodies.values():
            o = self.offset[b.name]
            L.append(f'*ELEMENT, TYPE=C3D10, ELSET=E_{b.name}')
            e0 = eid + 1
            for t in b.tets:
                eid += 1
                L.append(str(eid) + ',' + ','.join(str(o + int(k) + 1) for k in t))
            self.elem_range[b.name] = (e0, eid)
        L.append('*ELSET, ELSET=EALL')
        for b in self.bodies.values():
            L.append(f'E_{b.name}')
        for b in self.bodies.values():
            Es = b.E_scale
            if orthotropic and not b.iso:
                e1, e2, n = _frame_from_normal(b.layer_n)
                L.append(f'*ORIENTATION, NAME=O_{b.name}')
                L.append(f'{e1[0]:.6f},{e1[1]:.6f},{e1[2]:.6f},{e2[0]:.6f},{e2[1]:.6f},{e2[2]:.6f}')
                L.append(f'*MATERIAL, NAME=M_{b.name}')
                L.append('*ELASTIC, TYPE=ENGINEERING CONSTANTS')
                L.append(f'{PLA["E1"]*Es},{PLA["E1"]*Es},{PLA["E3"]*Es},{PLA["nu12"]},{PLA["nu13"]},{PLA["nu13"]},{PLA["G12"]*Es},{PLA["G13"]*Es},')
                L.append(f'{PLA["G13"]*Es},')
                L.append('*DENSITY'); L.append(f'{b.rho_eff:.6e}')
                L.append(f'*SOLID SECTION, ELSET=E_{b.name}, MATERIAL=M_{b.name}, ORIENTATION=O_{b.name}')
            else:
                L.append(f'*MATERIAL, NAME=M_{b.name}')
                L.append('*ELASTIC'); L.append(f'{2900.0*Es},{PLA["nu12"]}')
                L.append('*DENSITY'); L.append(f'{b.rho_eff:.6e}')
                L.append(f'*SOLID SECTION, ELSET=E_{b.name}, MATERIAL=M_{b.name}')
        # rigid bodies
        for r in self.rigid:
            L.append(f'*NSET, NSET=RB_{r["name"]}')
            ids = []
            for bn, idx in r['parts']:
                ids += [self.offset[bn] + int(i) + 1 for i in idx]
            ids = sorted(set(ids))
            for k in range(0, len(ids), 12):
                L.append(','.join(map(str, ids[k:k + 12])))
            L.append(f'*NSET, NSET=REF_{r["name"]}'); L.append(f'{r["ref_id"]},{r["rot_id"]}')
            L.append(f'*RIGID BODY, NSET=RB_{r["name"]}, REF NODE={r["ref_id"]}, ROT NODE={r["rot_id"]}')
        L.append('*NSET, NSET=NREF')
        for k in range(0, len(refnodes), 12):
            L.append(','.join(map(str, refnodes[k:k + 12])))
        fixed = [r for r in self.rigid if r['fix']]
        if fixed:
            L.append('*NSET, NSET=NFIX')
            L.append(','.join(str(x) for r in fixed for x in (r['ref_id'], r['rot_id'])))
        # ties
        for (sb, sf, mb, mf, nm) in self.ties:
            for tag, bn, fl in (('S', sb, sf), ('M', mb, mf)):
                b = self.bodies[bn]; o = self.elem_range[bn][0] - 1
                L.append(f'*SURFACE, NAME={tag}_{nm}, TYPE=ELEMENT')
                for f in fl:
                    L.append(f'{o + int(b.bf_elem[f]) + 1},S{int(b.bf_id[f]) + 1}')
            L.append(f'*TIE, NAME={nm}, POSITION TOLERANCE=0.08')
            L.append(f'S_{nm},M_{nm}')
        # boundary
        L.append('*BOUNDARY')
        for r in self.rigid:
            fx = r['fix']
            if not fx:
                continue
            dofs = range(1, 7) if fx == 'all' else fx
            for d in dofs:
                if d <= 3:
                    L.append(f'{r["ref_id"]},{d},{d}')
                else:
                    L.append(f'{r["rot_id"]},{d - 3},{d - 3}')
        if modal:
            for (rn, m) in self.masses:
                r = next(x for x in self.rigid if x['name'] == rn)
                L.append('*ELEMENT, TYPE=MASS, ELSET=MS_%s' % rn); eid += 1; L.append(f'{eid},{r["ref_id"]}')
                L.append('*MASS, ELSET=MS_%s' % rn); L.append(f'{m:.6e}')
            L.append('*STEP'); L.append('*FREQUENCY, SOLVER=SPOOLES'); L.append(f'{modal}')
            L.append('*NODE FILE'); L.append('U')
            L.append('*END STEP')
        else:
            for c in cases:
                L.append('*STEP'); L.append('*STATIC')
                L.append('*CLOAD, OP=NEW')
                for rn, lst in c.get('cload', {}).items():
                    r = next(x for x in self.rigid if x['name'] == rn)
                    for dof, val in lst:
                        if val == 0:
                            continue
                        nd = r['ref_id'] if dof <= 3 else r['rot_id']
                        L.append(f'{nd},{(dof - 1) % 3 + 1},{val:.8g}')
                if c.get('grav') is not None:
                    g = np.asarray(c['grav'], float); mag = np.linalg.norm(g)
                    L.append('*DLOAD, OP=NEW')
                    if mag > 0:
                        d = g / mag
                        L.append(f'EALL,GRAV,{mag:.6g},{d[0]:.8f},{d[1]:.8f},{d[2]:.8f}')
                else:
                    L.append('*DLOAD, OP=NEW')
                L.append('*NODE PRINT, NSET=NREF, FREQUENCY=1'); L.append('U')
                if fixed:
                    L.append('*NODE PRINT, NSET=NFIX'); L.append('RF')
                L.append('*EL PRINT, ELSET=EALL'); L.append('S')
                L.append('*END STEP')
        open(path, 'w').write('\n'.join(L) + '\n')

    # -- solving
    def solve(self, cases, tag=None, modal=0, keep_dat=False, orthotropic=True, timeout=7200):
        tag = tag or self.name
        inp = os.path.join(WORK, tag + '.inp')
        self.write_inp(inp, cases, modal=modal, orthotropic=orthotropic)
        import hashlib, pickle
        md5 = hashlib.md5(open(inp, 'rb').read()).hexdigest()
        pk = os.path.join(WORK, tag + '.pkl')
        if os.path.exists(pk) and not modal:
            try:
                h, steps = pickle.load(open(pk, 'rb'))
                if h == md5:
                    self.solve_s = 0.0
                    return steps
            except Exception:
                pass
        env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1', CCX_NPROC_STIFFNESS='1', CCX_NPROC_EQUATION_SOLVER='1')
        t0 = time.time()
        r = subprocess.run(['ccx', '-i', os.path.join(WORK, tag)], cwd=WORK, env=env, capture_output=True, text=True, timeout=timeout)
        self.last_log = r.stdout[-3000:] + r.stderr[-3000:]
        if r.returncode != 0 or '*ERROR' in r.stdout:
            raise RuntimeError('ccx failed:\n' + r.stdout[-2500:] + r.stderr[-1500:])
        self.solve_s = time.time() - t0
        if modal:
            return self._read_freq(os.path.join(WORK, tag + '.dat'))
        res = parse_dat(os.path.join(WORK, tag + '.dat'), len(cases))
        for r_ in res:
            r_['S'] = r_['S'].astype(np.float32)
        pickle.dump((md5, res), open(pk, 'wb'), protocol=4)
        if not keep_dat:
            for ext in ('.dat', '.frd', '.sta', '.cvg', '.12d'):
                try: os.remove(os.path.join(WORK, tag + ext))
                except OSError: pass
        return res

    def _read_freq(self, dat):
        txt = open(dat).read()
        m = re.search(r'E I G E N V A L U E   O U T P U T(.*?)(?:P A R T|\Z)', txt, re.S)
        out = []
        if m:
            for ln in m.group(1).splitlines():
                p = ln.split()
                if len(p) == 5 and p[0].isdigit():
                    out.append(float(p[3]))
        return out


def parse_dat(path, ncases):
    """Return list (per step) of dict(U={node:[ux,uy,uz]}, RF={...}, S=(nel*4,6) array with elem ids)."""
    txt = open(path).read()
    heads = [(m.end(), m.group(1).lower(), float(m.group(2)), m.start()) for m in
             re.finditer(r'^[ \t]*(displacements|forces|stresses)[^\n]*?time\s+([0-9.Ee+-]+)', txt, re.M)]
    steps = {}
    for i, (pos, kind, t, _s) in enumerate(heads):
        end = heads[i + 1][3] if i + 1 < len(heads) else len(txt)
        body = re.sub(r' O_\w+', '', txt[pos:end])
        # keep only numeric lines: cut at the first line that starts with a letter
        m = re.search(r'^.*[A-DF-Za-df-z].*$', body, re.M)
        if m:
            body = body[:m.start()]
        a = np.fromstring(body, sep=' ')
        cols = 8 if kind == 'stresses' else 4
        a = a[: (len(a) // cols) * cols].reshape(-1, cols)
        cur = steps.setdefault(t, dict(t=t))
        if kind == 'stresses':
            cur['S_el'] = a[:, 0].astype(int); cur['S_ip'] = a[:, 1].astype(int); cur['S'] = a[:, 2:8]
        else:
            cur['U' if kind == 'displacements' else 'RF'] = {int(r[0]): r[1:4] for r in a}
    return [steps[k] for k in sorted(steps)]


# ---------------------------------------------------------------- stress post-processing
def stress_metrics(S, n):
    """S: (m,6) xx,yy,zz,xy,xz,yz [MPa] in the link frame; n: layer normal. Returns dict of arrays."""
    sxx, syy, szz, sxy, sxz, syz = S.T
    vm = np.sqrt(0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2) + 3 * (sxy ** 2 + sxz ** 2 + syz ** 2))
    T = np.zeros((len(S), 3, 3))
    T[:, 0, 0], T[:, 1, 1], T[:, 2, 2] = sxx, syy, szz
    T[:, 0, 1] = T[:, 1, 0] = sxy; T[:, 0, 2] = T[:, 2, 0] = sxz; T[:, 1, 2] = T[:, 2, 1] = syz
    e1, e2, nn = _frame_from_normal(n)
    sn = np.einsum('i,mij,j->m', nn, T, nn)
    a = np.einsum('i,mij,j->m', e1, T, e1); b = np.einsum('i,mij,j->m', e2, T, e2); c = np.einsum('i,mij,j->m', e1, T, e2)
    s_in = 0.5 * (a + b) + np.sqrt((0.5 * (a - b)) ** 2 + c ** 2)          # in-plane max principal
    p1 = np.linalg.eigvalsh(T)[:, -1]
    tau = np.linalg.norm(np.einsum('mij,j->mi', T, nn) - sn[:, None] * nn[None, :], axis=1)
    return dict(vm=vm, p1=p1, s_in=s_in, s_n=sn, tau_n=tau)


# ---------------------------------------------------------------- interfaces and unit load cases
F_UNIT, M_UNIT = 10.0, 100.0      # N, N mm


class Interface:
    """A joint axis point P (link frame) at which a wrench (F, M) acts on the link through one rigid patch
    (single servo / horn) or a symmetric pair (two patches at P +- d e_y)."""

    def __init__(self, name, P, rigids, d=None):
        self.name, self.P, self.rigids, self.d = name, np.asarray(P, float), list(rigids), d

    def distribute(self, model, F, M):
        F = np.asarray(F, float); M = np.asarray(M, float)
        out = {}
        if len(self.rigids) == 1:
            r = next(x for x in model.rigid if x['name'] == self.rigids[0])
            Mi = M - np.cross(r['ref'] - self.P, F)
            out[self.rigids[0]] = np.concatenate([F, Mi])
        else:
            d = self.d
            for s, rn in zip((1, -1), self.rigids):
                Fs = F / 2 + np.array([-s * M[2] / (2 * d), 0, s * M[0] / (2 * d)])
                out[rn] = np.concatenate([Fs, [0, M[1] / 2, 0]])
        return out


def unit_cases(model, interfaces, servo_mass_t=None, accel=True, comps=None):
    """Unit load cases: 6 per interface (F=10 N, M=100 N mm) and 3 body-force cases (1 g along x, y, z, parts + servos)."""
    servo_mass_t = servo_mass_t or {}
    cases = []
    for itf in interfaces:
        for k in (range(6) if comps is None else comps.get(itf.name, range(6))):
            F = np.zeros(3); M = np.zeros(3)
            if k < 3: F[k] = F_UNIT
            else: M[k - 3] = M_UNIT
            dist = itf.distribute(model, F, M)
            cases.append(dict(name=f'{itf.name}_{"FM"[k // 3]}{"xyz"[k % 3]}', iface=itf.name, comp=k,
                              cload={rn: [(i + 1, v[i]) for i in range(6)] for rn, v in dist.items()}, grav=None))
    if accel:
        for k in range(3):
            g = np.zeros(3); g[k] = G_MM
            cl = {rn: [(k + 1, m * G_MM)] for rn, m in servo_mass_t.items()}
            cases.append(dict(name=f'accel_{"xyz"[k]}', iface=None, comp=6 + k, cload=cl, grav=g))
    return cases


SMOOTH_R = 1.5     # mm: stress averaging radius (hot-spot smoothing of re-entrant corners / constraint edges)


class Solved:
    def __init__(self, model, interfaces, cases, steps):
        self.model, self.interfaces, self.cases, self.steps = model, interfaces, cases, steps
        el = steps[0]['S_el']; self.S_el = el
        self.S = np.stack([s['S'] for s in steps]).astype(np.float32)     # (ncase, nip, 6)
        # which body each ip belongs to
        self.body_of_ip = np.empty(len(el), object)
        for bn, (a, b) in model.elem_range.items():
            self.body_of_ip[(el >= a) & (el <= b)] = bn
        self.ip_centroid = np.zeros((len(el), 3))
        for bn, (a, b) in model.elem_range.items():
            m = self.body_of_ip == bn
            self.ip_centroid[m] = model.bodies[bn].cent[el[m] - a]
        self.index = {c['name']: i for i, c in enumerate(cases)}
        self.itf = {i.name: i for i in interfaces}
        # touching constraint nodes (for 'away from patch' stresses)
        self._patch_elems()
        self._smoothing(R=SMOOTH_R)

    def _smoothing(self, R):
        """Per body: volume-weighted average of the element-mean stress over elements whose centroid is within R."""
        from scipy.spatial import cKDTree
        import scipy.sparse as sp
        nc = self.S.shape[0]
        n_el = len(self.S_el) // 4
        self.Se = self.S.reshape(nc, n_el, 4, 6).mean(axis=2)             # (ncase, nel, 6) element mean (ips are 4 per element, ordered)
        self.el_ids = self.S_el.reshape(n_el, 4)[:, 0]
        self.el_body = np.empty(n_el, object); self.el_cent = np.zeros((n_el, 3))
        self.Ss = np.zeros_like(self.Se)
        for bn, (a, b) in self.model.elem_range.items():
            m = (self.el_ids >= a) & (self.el_ids <= b)
            idx = np.where(m)[0]
            bd = self.model.bodies[bn]
            c = bd.cent[self.el_ids[idx] - a]; w = bd.elvol[self.el_ids[idx] - a]
            self.el_body[idx] = bn; self.el_cent[idx] = c
            t = cKDTree(c)
            D = t.sparse_distance_matrix(t, R, output_type='coo_matrix')
            Wm = sp.csr_matrix((w[D.col], (D.row, D.col)), shape=(len(idx), len(idx)))
            Wm = Wm + sp.diags(w)                                         # self (distance 0 entries are dropped by sparse_distance_matrix)
            rs = np.asarray(Wm.sum(axis=1)).ravel()
            Wm = sp.diags(1.0 / rs) @ Wm
            for k in range(nc):
                self.Ss[k, idx] = Wm @ self.Se[k, idx]

    def _patch_elems(self):
        mk = np.zeros(len(self.S_el), bool)
        for r in self.model.rigid:
            for bn, idx in r['parts']:
                b = self.model.bodies[bn]; a = self.model.elem_range[bn][0]
                inset = np.zeros(len(b.nodes), bool); inset[idx] = True
                el = np.where(inset[b.tets].any(axis=1))[0] + a
                mk |= np.isin(self.S_el, el)
        for (sb, sf, mb, mf, nm) in self.model.ties:
            for bn, fl in ((sb, sf), (mb, mf)):
                b = self.model.bodies[bn]; a = self.model.elem_range[bn][0]
                el = b.bf_elem[fl] + a
                mk |= np.isin(self.S_el, el)
        self.near_patch = mk

    def vec(self, wrenches=None, spec=None):
        """Coefficient vector over the unit cases. wrenches: {iface: (F(3) N, M(3) N mm)}; spec: specific force (3) m/s^2 = a - g."""
        v = np.zeros(len(self.cases))
        for iname, (F, M) in (wrenches or {}).items():
            for k in range(3):
                for key, val, un in ((f'{iname}_F{"xyz"[k]}', F[k], F_UNIT), (f'{iname}_M{"xyz"[k]}', M[k], M_UNIT)):
                    if key in self.index:
                        v[self.index[key]] = val / un
                    elif abs(val) > 1e-9:
                        raise KeyError('load component not solved: ' + key)
        if spec is not None and 'accel_x' in self.index:
            for k in range(3):
                v[self.index[f'accel_{"xyz"[k]}']] = -spec[k] / 9.81
        return v

    def stress(self, v):
        return np.tensordot(np.asarray(v, np.float32), self.S, axes=(0, 0))

    def metrics(self, v, bodies=None):
        """Per body: max von Mises, max in-plane principal, max across-layer normal, max |tau_n|, + same away from patches."""
        S = self.stress(v); out = {}
        for bn, b in self.model.bodies.items():
            m = self.body_of_ip == bn
            mm = stress_metrics(S[m].astype(float), b.layer_n)
            nm = ~self.near_patch[m]
            d = {}
            for k in ('vm', 'p1', 's_in', 's_n', 'tau_n'):
                d[k] = float(mm[k].max()); d[k + '_far'] = float(mm[k][nm].max()) if nm.any() else float('nan')
            j = int(np.argmax(mm['vm'])); d['vm_at'] = [round(float(x), 1) for x in self.ip_centroid[m][j]]
            ms = self.el_body == bn
            Sm = np.tensordot(np.asarray(v, np.float32), self.Ss, axes=(0, 0))[ms].astype(float)
            sm = stress_metrics(Sm, b.layer_n)
            for k in ('vm', 'p1', 's_in', 's_n', 'tau_n'):
                d[k + '_sm'] = float(sm[k].max())
            js = int(np.argmax(sm['vm'])); d['vm_sm_at'] = [round(float(x), 1) for x in self.el_cent[ms][js]]
            out[bn] = d
        return out

    def compliance(self, iface):
        """6x6 flexibility (rigid-fit displacement/rotation at iface.P per unit wrench), units mm/N etc."""
        itf = self.itf[iface]
        C = np.zeros((6, 6))
        for k in range(6):
            key = f'{iface}_{"FM"[k // 3]}{"xyz"[k % 3]}'
            if key not in self.index:                      # component not solved for this part: column left at zero
                continue
            C[:, k] = self.interface_motion(itf, self.steps[self.index[key]]) / (F_UNIT if k < 3 else M_UNIT)
        return C

    def interface_motion(self, itf, step):
        """Least-squares rigid motion (u0 at P, theta) of the interface's rigid patches from the ref/rot node results."""
        A = []; b = []
        for rn in itf.rigids:
            r = next(x for x in self.model.rigid if x['name'] == rn)
            u = np.asarray(step['U'][r['ref_id']]); th = np.asarray(step['U'][r['rot_id']])
            rr = r['ref'] - itf.P
            # u_ref = u0 + theta x rr
            for i in range(3):
                row = np.zeros(6); row[i] = 1
                skew = np.array([[0, -rr[2], rr[1]], [rr[2], 0, -rr[0]], [-rr[1], rr[0], 0]])   # theta x rr = -skew(rr) theta
                row[3:] = -skew[i]
                A.append(row); b.append(u[i])
            for i in range(3):
                row = np.zeros(6); row[3 + i] = 1; A.append(row); b.append(th[i])
        sol = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)[0]
        return sol

    def reaction_check(self, v):
        """Sum of reaction forces on the fixed rigid bodies for coefficient vector v (should equal minus applied)."""
        tot = np.zeros(6)
        for k, c in enumerate(v):
            if c == 0: continue
            rf = self.steps[k].get('RF', {})
            for nid, f in rf.items():
                pass
        return tot
