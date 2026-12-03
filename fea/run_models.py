"""Run the FEA of one part / assembly against the sim loads, abuse cases and the 10 N side push.

    python run_models.py <model> [--h 2.0] [--tag name] [--proto module.function]

models: upper_arm forearm wrist_bracket roll_link finger_L finger_R turntable tower_upper horn_coupler yaw_shaft
Results go to fea/results/<tag>.json.  See README.md.
"""
import sys, os, json, math, time, argparse
import numpy as np
import fe, models
from fe import stress_metrics, Interface
import params as PR
from params import *

RES = os.path.join(fe.HERE, 'results')
os.makedirs(RES, exist_ok=True)
STALL = 1470.0                                    # N mm, servo stall at 7.4 V (supplier)
PUSH = 10.0                                       # N
# global x of the interface points from the shoulder axis at q = 0 (all link frames are parallel there)
XG = dict(shoulder=0.0, elbow=L2, wrist=L2 + L3, rollax=L2 + L3 + ROLL_FACE_X, tip=L2 + L3 + ROLL_FACE_X + PAD['tip_x'],
          tcp=L2 + L3 + ROLL_FACE_X + TCP_X)
ALLOW = {  # category: (in-plane tensile, across-layer tensile, required SF)
    'static': (10.0, 10.0 * 20 / 45, 1.0),          # sustained: PLA creep limit 10 MPa (across-layer scaled by 20/45)
    'dynamic': (20.0, 20.0 * 20 / 45, 1.0),         # transient peak limit 20 MPa
    'push': (20.0, 20.0 * 20 / 45, 1.0),
    'abuse': (45.0, 20.0, 1.5),                     # stall / blocked: strength with factor 1.5
}
LIB_STATIC = dict(np.load(os.path.join(RES, 'loads_static.npz')))
LIB_DYN = [dict(np.load(os.path.join(RES, f'loads_dyn_{T}.npz'))) for T in (0.5, 0.8)]


def W(F=(0, 0, 0), M=(0, 0, 0)):
    return (np.array(F, float), np.array(M, float))


def add(*ws):
    return (sum(w[0] for w in ws), sum(w[1] for w in ws))


def lib_w(lib, key, idx=None):
    a = lib[key] if idx is None else lib[key][idx]
    return (np.array(a[:3], float), np.array(a[3:], float))


def push_wrench(P_if):
    """10 N lateral (+y) force at the fingertip -> wrench at an interface point (link frame, dx from x positions)."""
    F = np.array([0, PUSH, 0.0]); r = np.array([XG['tip'] - P_if[0], 0.0 - P_if[1], 0.0 - P_if[2]])
    return (F, np.cross(r, F))


class Spec:
    """Per-model definition: how library wrenches map to FE interfaces, abuse cases, tool-centre deflection."""
    name = ''
    libmap = {}          # FE interface -> library key
    speckey = None
    xif = {}             # FE interface -> global x of its point (for tool deflection arm); None -> use point
    abuse = []           # list of (name, {iface: W})
    comps = None

    def static(self, lib, idx=None):
        w = {fi: lib_w(lib, lk, idx) for fi, lk in self.libmap.items()}
        return w, (lib['spec_' + self.speckey] if idx is None else lib['spec_' + self.speckey][idx])


def candidates(spec, S, n_extreme=3, n_norm=6):
    """Indices (lib, t) of time instants with extreme wrench components / norm, over both dynamic runs."""
    out = []
    for li, lib in enumerate(LIB_DYN):
        cols = [lib[lk] for lk in spec.libmap.values()] + [lib['spec_' + spec.speckey]]
        X = np.hstack(cols)
        sc = np.abs(X).max(axis=0); sc[sc < 1e-9] = 1
        Xn = X / sc
        pick = set(np.argsort(-np.linalg.norm(Xn, axis=1))[:n_norm])
        big = np.argsort(-np.abs(X).max(axis=0) / (np.abs(X).max(axis=0).max() + 1e-12))[:0]
        for c in range(X.shape[1]):
            if np.abs(X[:, c]).max() < 1e-6: continue
            pick.add(int(np.argmax(X[:, c]))); pick.add(int(np.argmin(X[:, c])))
        out += [(li, int(t)) for t in sorted(pick)]
    return out


def sf_of(met, cat):
    ain, an, req = ALLOW[cat]
    res = {}
    for suffix in ('', '_far', '_sm'):
        sf = 1e9; who = None
        for bn, d in met.items():
            si, sn = d['s_in' + suffix], d['s_n' + suffix]
            if np.isnan(si): continue
            f = min(ain / max(si, 1e-9), an / max(sn, 1e-9))
            if f < sf: sf, who = f, bn
        res['SF' + suffix] = round(float(sf), 2); res['SF_body' + suffix] = who
    res['required'] = req
    return res


def tool_deflection(S, itf, v, tcp_dx):
    """Tool-centre displacement (mm) caused by this link's compliance for coefficient vector v."""
    u = np.zeros(6)
    for k, c in enumerate(v):
        if c != 0:
            u += c * S.interface_motion(S.itf[itf], S.steps[k])
    # unit cases are scaled (10 N / 100 N mm / 1 g): interface_motion is displacement for the unit case itself
    P = np.asarray(S.itf[itf].P)
    rtcp = np.array([tcp_dx, 0.0, 0.0]) if np.ndim(tcp_dx) == 0 else np.asarray(tcp_dx)
    d = u[:3] + np.cross(u[3:], rtcp)
    return d, u


def run(spec, S, out_name, meta):
    t0 = time.time()
    res = dict(meta); res['cases'] = {}
    res['mass_fe_g'] = {n: round(b.mass_fe_g(), 2) for n, b in S.model.bodies.items()}
    res['elements'] = {n: int(len(b.tets)) for n, b in S.model.bodies.items()}
    res['solve_s'] = round(float(S.model.solve_s), 1)
    w0, sp0 = spec.static(LIB_STATIC)

    def record(name, cat, v):
        met = S.metrics(v)
        e = dict(category=cat, bodies={b: {k: (round(x, 3) if isinstance(x, float) else x) for k, x in d.items()} for b, d in met.items()})
        e.update(sf_of(met, cat))
        res['cases'][name] = e
        return e

    # (a) static worst: straight, level, 50 g
    record('a_static_50g', 'static', S.vec(w0, sp0))
    # (b) dynamic peaks from the pick-and-place moves
    best = None
    for (li, t) in candidates(spec, S):
        w, sp = spec.static(LIB_DYN[li], t)
        v = S.vec(w, sp)
        met = S.metrics(v)
        vm = max(d['vm'] for d in met.values())
        if best is None or vm > best[0]:
            best = (vm, v, (li, t))
    e = record('b_dynamic_peak', 'dynamic', best[1]); e['instant'] = dict(run=(0.5, 0.8)[best[2][0]], idx=best[2][1])
    # (c) abuse: stall against a blocked link (+ gravity), both signs
    for (nm, wd, sg) in spec.abuse_cases():
        ww = dict(w0)
        for k, wv in wd.items():
            ww[k] = add(ww[k], wv) if k in ww else wv
        record('c_' + nm, 'abuse', S.vec(ww, sp0))
    # (d) 10 N side push at the fingertip (+ gravity)
    wp = spec.push_wrenches()
    pcs = spec.push_cases() if hasattr(spec, 'push_cases') else [('d_push_10N', wp)]
    for nm, wq in pcs:
        ww = dict(w0)
        for k, wv in wq.items():
            ww[k] = add(ww[k], wv) if k in ww else wv
        record(nm + '_with_static', 'push', S.vec(ww, sp0))
    record('d_push_10N_alone', 'push', S.vec(wp, None))
    # stiffness: tool-centre deflection of this link's compliance
    defl = {}
    for nm, wd, sp in (('a_static_50g', w0, sp0), ('d_push_10N', wp, None), ('a+d', {k: add(w0[k], wp[k]) if k in wp else w0[k] for k in w0}, sp0)):
        v = S.vec(wd, sp)
        if spec.defl_if is None: continue
        d, u = tool_deflection(S, spec.defl_if, v, spec.defl_dx)
        defl[nm] = dict(tool_mm=[round(float(x), 4) for x in d], tool_abs_mm=round(float(np.linalg.norm(d)), 4),
                        z_mm=round(float(d[2]), 4), y_mm=round(float(d[1]), 4), x_mm=round(float(d[0]), 4),
                        iface_u_mm=[round(float(x), 5) for x in u[:3]], iface_theta_mrad=[round(1000 * float(x), 4) for x in u[3:]])
    res['deflection'] = defl
    if spec.defl_if is not None:
        res['compliance_6x6'] = S.compliance(spec.defl_if).tolist()
    # reaction balance check on the static case: applied force vs fixed-patch reaction
    res['analysis_s'] = round(time.time() - t0, 1)
    json.dump(res, open(os.path.join(RES, out_name + '.json'), 'w'), indent=1)
    return res


# ----------------------------------------------------------------------------- model specs
class UpperArm(Spec):
    libmap = {'dist': 'elbow'}; speckey = 'upper'; defl_if = 'dist'; defl_dx = XG['tcp'] - XG['elbow']

    def abuse_cases(self):
        out = []
        for s in (1, -1):
            out.append((f'elbow_stall_pair_{"+" if s > 0 else "-"}', {'dist': W(M=(0, s * 2 * STALL, 0))}, s))
            out.append((f'shoulder_stall_blocked_at_elbow_{"+" if s > 0 else "-"}', {'dist': W(F=(0, 0, s * 2 * STALL / L2))}, s))
        return out

    def push_wrenches(self):
        return {'dist': push_wrench((L2, 0, 0))}


class Forearm(Spec):
    libmap = {'dist': 'wrist'}; speckey = 'fore'; defl_if = 'dist'; defl_dx = XG['tcp'] - XG['wrist']

    def abuse_cases(self):
        out = []
        for s in (1, -1):
            out.append((f'elbow_stall_blocked_at_wrist_{"+" if s > 0 else "-"}', {'dist': W(F=(0, 0, s * 2 * STALL / L3))}, s))
            out.append((f'wrist_stall_{"+" if s > 0 else "-"}', {'dist': W(M=(0, s * STALL, 0))}, s))
        return out

    def push_wrenches(self):
        return {'dist': push_wrench((L3, 0, 0))}


class WristBracket(Spec):
    libmap = {'dist': 'rollax'}; speckey = 'wrist'; defl_if = 'dist'; defl_dx = XG['tcp'] - XG['rollax']

    def abuse_cases(self):
        out = []
        for s in (1, -1):
            out.append((f'wrist_stall_blocked_at_roll_axis_{"+" if s > 0 else "-"}', {'dist': W(F=(0, 0, s * STALL / ROLL_FACE_X))}, s))
            out.append((f'roll_stall_{"+" if s > 0 else "-"}', {'dist': W(M=(s * STALL, 0, 0))}, s))
        return out

    def push_wrenches(self):
        return {'dist': push_wrench((ROLL_FACE_X, 0, 0))}


class Turntable(Spec):
    libmap = {'dist': 'shoulder'}; speckey = 'yaw'; defl_if = 'dist'; defl_dx = XG['tcp']

    def abuse_cases(self):
        out = []
        for s in (1, -1):
            out.append((f'shoulder_stall_pair_{"+" if s > 0 else "-"}', {'dist': W(M=(0, s * 2 * STALL, 0))}, s))
            out.append((f'yaw_stall_arm_blocked_at_tip_{"+" if s > 0 else "-"}', {'dist': W(F=(0, s * STALL / XG['tcp'], 0), M=(0, 0, s * STALL))}, s))
        return out

    def push_wrenches(self):
        return {'dist': push_wrench((0, 0, 0))}


class RollLink(Spec):
    libmap = {'jawL': 'jawL', 'jawR': 'jawR'}; speckey = 'roll'; defl_if = 'jawL'; defl_dx = np.array([TCP_X - PIVOT_L[0], -PIVOT_L[1], 0.0])

    def static(self, lib, idx=None):
        w = {fi: lib_w(lib, lk, idx) for fi, lk in self.libmap.items()}
        pay = lib_w(lib, 'payload', idx)       # force the roll link carries for the payload, applied at the TCP, via the fingers
        for fi, P_ in (('jawL', PIVOT_L), ('jawR', PIVOT_R)):
            r = np.array([TCP_X - P_[0], -P_[1], 0.0])
            Fh = pay[0] / 2
            w[fi] = add(w[fi], (Fh, np.cross(r, Fh)))
        return w, (lib['spec_roll'] if idx is None else lib['spec_roll'][idx])

    def abuse_cases(self):
        Fc = STALL / 124.0; Fg = Fc * 62.0 / 12.0       # symmetric squeeze at stall: pad force, tangential gear tooth force
        out = []
        for s in (1, -1):
            wl = W(F=(s * Fg, -s * Fc, 0), M=(0, 0, s * STALL))
            wr = W(F=(-s * Fg, s * Fc, 0))
            out.append((f'gripper_stall_squeeze_{"+" if s > 0 else "-"}', {'jawL': wl, 'jawR': wr}, s))
        return out

    def push_wrenches(self):
        Fh = np.array([0, PUSH / 2, 0.0]); out = {}
        for fi, P_ in (('jawL', PIVOT_L), ('jawR', PIVOT_R)):
            r = np.array([PAD['tip_x'] - P_[0], -P_[1], 0.0])
            out[fi] = (Fh, np.cross(r, Fh))
        return out


class FingerSpec(Spec):
    """Finger: pad at 'tip', gear tooth at 'gear' (finger L only; finger R is supported at its gear patch and pivot pin)."""
    libmap = {}; speckey = 'jaw'; defl_if = 'tip'; defl_dx = 0.0
    side = -1

    def static(self, lib, idx=None):
        # holding 50 g: normal force ~ m g / (2 mu) = 0.7 N per pad, plus half the weight
        f = 1.5 if idx is not None else 1.0              # dynamic: x1.5 on the grip force
        return {'tip': W(F=(0, (-0.7 if self.side < 0 else 0.7) * f, -0.25 * f))}, np.zeros(3)

    def abuse_cases(self):
        T = STALL; ax = 54.2; Fc = T / (2 * ax); Fg = T / 24.0
        out = []
        for s in (1, -1):
            if self.side < 0:
                out.append((f'gripper_stall_squeeze_{"+" if s > 0 else "-"}', {'tip': W(F=(0, -s * Fc, 0)), 'gear': W(F=(s * Fg, 0, 0))}, s))
            else:
                out.append((f'gripper_stall_squeeze_{"+" if s > 0 else "-"}', {'tip': W(F=(0, s * Fc, 0))}, s))
        return out

    def push_wrenches(self):
        return {'tip': W(F=(0, PUSH, 0))}

    def push_cases(self):
        return [(f'd_push_10N_{"+" if s > 0 else "-"}y', {'tip': W(F=(0, s * PUSH, 0))}) for s in (1, -1)]


class FingerL(FingerSpec):
    side = -1


class FingerR(FingerSpec):
    side = +1


class TowerSpec(Spec):
    libmap = {'x': 'yawjoint'}; speckey = 'yaw'; defl_if = None; defl_dx = None
    zlo = zup = None

    def split(self, F, M):
        """yaw-joint wrench on the base (at the yaw axis, table level) -> forces on the two bearing seats."""
        zl, zu = self.zlo, self.zup
        A = np.array([[1, 1], [zl, zu]])
        fx = np.linalg.solve(A, [F[0], M[1]]); fy = np.linalg.solve(A, [F[1], -M[0]])
        lo = np.array([fx[0], fy[0], F[2]]); up = np.array([fx[1], fy[1], 0.0])
        return {'lo': W(F=lo), 'up': W(F=up)}

    def static(self, lib, idx=None):
        w = lib_w(lib, 'yawjoint', idx)
        return self.split(*w), np.zeros(3)

    def abuse_cases(self):
        out = []
        for s in (1, -1):
            w = self.split(np.array([0, 0, s * 2 * STALL / XG['tcp']]), np.array([0, s * 2 * STALL, 0]))
            out.append((f'shoulder_stall_arm_blocked_at_tip_{"+" if s > 0 else "-"}', w, s))
        return out

    def push_wrenches(self):
        F = np.array([0, PUSH, 0.0]); r = np.array([XG['tip'], 0, H_SHOULDER])
        return self.split(F, np.cross(r, F))


class TorqueSpec(Spec):
    """Yaw coupler / shaft: torque only (the part sits in the yaw drive line)."""
    libmap = {'x': 'yawjoint'}; speckey = 'yaw'; defl_if = None; defl_dx = None
    sgn = 1

    def static(self, lib, idx=None):
        if idx is None:
            return {'dist': W()}, np.zeros(3)
        Mz = lib['yawjoint'][idx][5]
        return {'dist': W(M=(0, 0, self.sgn * abs(Mz)))}, np.zeros(3)

    def abuse_cases(self):
        return [(f'yaw_stall_{"+" if self.sgn > 0 else "-"}', {'dist': W(M=(0, 0, self.sgn * STALL))}, self.sgn)]

    def push_wrenches(self):
        # a 10 N push at the tip would need 3.5 N m at the yaw axis, the servo holds at most its stall torque
        return {'dist': W(M=(0, 0, self.sgn * STALL))}


class OneDog(TorqueSpec):
    """One dog of the yaw coupler carries the whole torque (axis offset larger than the dog clearance): force T / r_m on its loaded wall."""
    kind = 'coupler'

    def _w(self, T):
        import math
        c = COUPLER
        half = c['dog_half_deg'] if self.kind == 'coupler' else 25.0
        phi = math.radians(45 + self.sgn * half); rm = 0.5 * (c['dog_r'][0] + c['dog_r'][1])
        t = np.array([-math.sin(phi), math.cos(phi), 0.0]); f = abs(T) / rm
        sg = -self.sgn if self.kind == 'coupler' else self.sgn      # the notch pushes the dog back; the dog pushes the notch
        return {'d1': W(F=sg * f * t)}

    def static(self, lib, idx=None):
        if idx is None:
            return {'d1': W()}, np.zeros(3)
        return self._w(lib['yawjoint'][idx][5]), np.zeros(3)

    def abuse_cases(self):
        return [(f'yaw_stall_{"+" if self.sgn > 0 else "-"}', self._w(STALL), self.sgn)]

    def push_wrenches(self):
        return self._w(STALL)


MODELS = {
    'upper_arm': (lambda h, **k: models.pair_link('upper', h=h, **k), UpperArm, 2.0, None),
    'forearm': (lambda h, **k: models.pair_link('fore', h=h, **k), Forearm, 2.0, None),
    'wrist_bracket': (lambda h, **k: models.wrist_bracket_model(h=h, **k), WristBracket, 1.5, None),
    'roll_link': (lambda h, **k: models.roll_link_model(h=h, **k), RollLink, 2.0, {'jawL': range(6), 'jawR': range(6)}),
    'finger_L': (lambda h, **k: models.finger_model(-1, h=h, **k), FingerL, 2.0, {'tip': range(3), 'gear': range(3)}),
    'finger_R': (lambda h, **k: models.finger_model(+1, h=h, **k), FingerR, 2.0, {'tip': range(3)}),
    'tower_upper': (lambda h, **k: models.tower_upper_model(h=h, **k), TowerSpec, 1.5, {'lo': range(3), 'up': range(3)}),
    'horn_coupler_p': (lambda h, **k: models.coupler_model(+1, h=h, **k), type('CP', (TorqueSpec,), dict(sgn=1)), 0.9, {'dist': [5]}),
    'horn_coupler_n': (lambda h, **k: models.coupler_model(-1, h=h, **k), type('CN', (TorqueSpec,), dict(sgn=-1)), 0.9, {'dist': [5]}),
    'yaw_shaft_p': (lambda h, **k: models.yaw_shaft_model(+1, h=h, **k), type('SP', (TorqueSpec,), dict(sgn=1)), 0.9, {'dist': [5]}),
    'yaw_shaft_n': (lambda h, **k: models.yaw_shaft_model(-1, h=h, **k), type('SN', (TorqueSpec,), dict(sgn=-1)), 0.9, {'dist': [5]}),
    # one dog carries all (the v2 coupler has two opposite dogs 1 deg clear per side: an axis offset above 0.14 mm loads only one)
    'horn_coupler_p1': (lambda h, **k: models.coupler_model(+1, h=h, one=True, **k), type('CP1', (OneDog,), dict(sgn=1, kind='coupler')), 0.9, {'d1': [0, 1]}),
    'horn_coupler_n1': (lambda h, **k: models.coupler_model(-1, h=h, one=True, **k), type('CN1', (OneDog,), dict(sgn=-1, kind='coupler')), 0.9, {'d1': [0, 1]}),
    'yaw_shaft_p1': (lambda h, **k: models.yaw_shaft_model(+1, h=h, one=True, **k), type('SP1', (OneDog,), dict(sgn=1, kind='shaft')), 0.9, {'d1': [0, 1]}),
    'yaw_shaft_n1': (lambda h, **k: models.yaw_shaft_model(-1, h=h, one=True, **k), type('SN1', (OneDog,), dict(sgn=-1, kind='shaft')), 0.9, {'d1': [0, 1]}),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('model'); ap.add_argument('--h', type=float, default=None); ap.add_argument('--tag', default=None)
    ap.add_argument('--escale', type=float, default=1.0)
    ap.add_argument('--proto', default=None, help='module:variant, e.g. proto_links:v1 (prototype geometry, see proto_common.py)')
    a = ap.parse_args()
    build, SpecC, h0, comps = MODELS[a.model]
    h = a.h or h0
    tag = a.tag or f'{a.model}'
    kw = {'E_scale': a.escale} if a.model in ('upper_arm', 'forearm') else {}
    proto_info = None
    if a.proto:
        import importlib, proto_common as PC
        mod, vname = a.proto.split(':')
        pk, pshapes = importlib.import_module(mod).VARIANTS[a.model][vname]()
        kw.update(pk)
        tag = a.tag or f'{a.model}_{mod.replace("proto_", "proto_")}_{vname}'
        ds = [PC.delta(n, s_) for n, s_ in pshapes.items()]
        proto_info = dict(variant=a.proto, deltas=ds, torque=PC.torque_saving(ds))
        print('proto', json.dumps(proto_info['torque']['saved_mNm']), 'grams', proto_info['torque']['grams'], flush=True)
    t0 = time.time()
    out = build(h, **kw)
    M, itfs, masses = out[:3]
    extra = out[3] if len(out) > 3 else {}
    print(a.model, {n: len(b.tets) for n, b in M.bodies.items()}, flush=True)
    S = models.solve_unit(M, itfs, masses, tag=f'{tag}_h{h}', comps=comps)
    print('solved in', round(M.solve_s, 1), flush=True)
    sp = SpecC()
    for k_, v_ in extra.items():
        setattr(sp, k_, v_)
    r = run(sp, S, tag, dict(model=a.model, h=h, E_scale=a.escale, **({'proto': proto_info} if proto_info else {})))
    for k, v in r['cases'].items():
        print(f'{k:55s} SF_smooth {v["SF_sm"]:6.2f} (raw {v["SF"]:6.2f}, far {v["SF_far"]:6.2f}) {v["SF_body_sm"]}  req {v["required"]}')
    print('deflection', json.dumps(r['deflection']))
    print('total', round(time.time() - t0, 1), 's')


if __name__ == '__main__':
    main()
