"""Joint reaction wrenches from the MuJoCo model (sim/): static poses and the check_motion.py moves."""
import os, sys, math, json
import numpy as np
import fe
import mujoco
import servo as SV
import assembly as A

LINKS = ['yaw', 'upper', 'fore', 'wrist', 'roll', 'jaw', 'jaw2']
CHILDREN = {'base': ['yaw'], 'yaw': ['upper'], 'upper': ['fore'], 'fore': ['wrist'], 'wrist': ['roll'], 'roll': ['jaw', 'jaw2'], 'jaw': [], 'jaw2': []}


class Sim:
    def __init__(self, payload=0.05, infill=0.5):
        self.m = SV.load(False, payload, infill); self.d = mujoco.MjData(self.m)
        self.bid = {l: mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, l) for l in ['base'] + LINKS + ['payload']}
        self.mass = {l: float(self.m.body_mass[self.bid[l]]) for l in self.bid}

    def inverse(self, qpos=None, qvel=None, qacc=None, d=None):
        d = d or self.d
        if qpos is not None: d.qpos[:] = qpos
        d.qvel[:] = 0 if qvel is None else qvel
        d.qacc[:] = 0 if qacc is None else qacc
        SV.mirror_fingers(self.m, d) if qpos is not None else None
        mujoco.mj_inverse(self.m, d)
        mujoco.mj_rnePostConstraint(self.m, d)
        return d

    def wrenches(self, d=None):
        """For every link L: dict(prox=(F,M) transmitted from its parent to L at L's joint origin, link frame L axes;
        spec = specific force (a - g) of L's centre of mass in link frame, m/s^2 (from the net force balance)).
        Forces in N, moments in N mm."""
        d = d or self.d
        out = {}
        com_ref = d.subtree_com[self.m.body_rootid[self.bid['yaw']]]
        W = {}
        for l in LINKS:
            b = self.bid[l]
            torque, force = d.cfrc_int[b][:3], d.cfrc_int[b][3:]
            P = d.xpos[b]
            M = torque + np.cross(com_ref - P, force)
            R = d.xmat[b].reshape(3, 3)
            W[l] = (R.T @ force, R.T @ M * 1000.0)       # N, N m -> N mm  (link frame)
            out[l] = dict(prox=W[l], R=R, P=P.copy())
        # specific force of each link: (F_prox - sum F_children_on_L ...)/m, global frame
        for l in LINKS:
            b = self.bid[l]
            R = out[l]['R']
            F = d.cfrc_int[b][3:].copy()
            for c in CHILDREN[l]:
                F = F - d.cfrc_int[self.bid[c]][3:]
            # payload body is a (massless-joint) child of roll: include it in 'roll' mass-less balance
            if l == 'roll':
                F = F - d.cfrc_int[self.bid['payload']][3:]
            mtot = self.mass[l]
            out[l]['spec'] = R.T @ (F / mtot)
            out[l]['m'] = mtot
        return out

    def interfaces(self, d=None):
        """Wrench exerted ON the parent link by each child at the child's joint origin, in the PARENT link frame
        (F in N, M in N mm about the joint origin), plus specific force (a - g) of every link in its own frame."""
        d = d or self.d
        com_ref = d.subtree_com[self.m.body_rootid[self.bid['yaw']]]
        out = {}
        Rl = {'base': np.eye(3)}
        for l in LINKS:
            Rl[l] = d.xmat[self.bid[l]].reshape(3, 3)
        for name, (parent, child) in IFACES.items():
            b = self.bid[child]
            torque, force = d.cfrc_int[b][:3], d.cfrc_int[b][3:]
            P = d.xpos[b]
            M = torque + np.cross(com_ref - P, force)
            R = Rl[parent]
            out[name] = (R.T @ (-force), R.T @ (-M) * 1000.0)
        # payload (welded to 'roll' at the TCP): force the gripper must carry
        b = self.bid['payload']; torque, force = d.cfrc_int[b][:3], d.cfrc_int[b][3:]
        P = d.xpos[b]; M = torque + np.cross(com_ref - P, force)
        out['payload'] = (Rl['roll'].T @ (-force), Rl['roll'].T @ (-M) * 1000.0)
        out['_P_payload_roll'] = Rl['roll'].T @ (P - d.xpos[self.bid['roll']])      # TCP in roll frame, mm*1e-3 -> m
        spec = {}
        for l in LINKS:
            b = self.bid[l]
            F = d.cfrc_int[b][3:].copy()
            for c in CHILDREN[l]:
                F = F - d.cfrc_int[self.bid[c]][3:]
            if l == 'roll':
                F = F - d.cfrc_int[self.bid['payload']][3:]
            spec[l] = Rl[l].T @ (F / self.mass[l])
        out['spec'] = spec
        return out


IFACES = {'elbow': ('upper', 'fore'), 'wrist': ('fore', 'wrist'), 'rollax': ('wrist', 'roll'),
          'jawL': ('roll', 'jaw'), 'jawR': ('roll', 'jaw2'), 'shoulder': ('yaw', 'upper'), 'yawjoint': ('base', 'yaw')}


def static_case(payload=0.05, q=None):
    s = Sim(payload=payload)
    q = np.zeros(s.m.nq) if q is None else q
    s.inverse(q)
    return s.interfaces()


def dynamic_series(seg_T=0.5, every=10, ff=True, payload_pick=0.05):
    """Replicates sim/check_motion.run() (pick and place with the servo model) and records the joint wrenches."""
    import check_motion as CM
    m = SV.load(False, 0.0, 0.5); d = mujoco.MjData(m); dg = mujoco.MjData(m)
    sim = Sim(0.0); sim.m = m
    qa, da = SV.qadr(m), SV.dadr(m)
    wp = CM.waypoints()
    for k, a in enumerate(qa):
        d.qpos[a] = wp[0][1][k]
    SV.mirror_fingers(m, d); mujoco.mj_forward(m, d)
    dt = m.opt.timestep; n_hold = int(round(1 / (CM.CTRL_HZ * dt)))
    NP = CM.NPAIR; V = CM.V
    rec = []; ts = []; qs = []
    target = wp[0][1].copy(); step = 0
    for i in range(1, len(wp)):
        name, q1, pay = wp[i]; q0 = wp[i - 1][1]
        T = seg_T if np.max(np.abs(q1 - q0)) > 1e-6 else 0.3
        if pay is not None:
            SV.set_payload(m, pay)
        sim.mass['payload'] = float(m.body_mass[sim.bid['payload']])
        for s in range(int((T + 0.25) / dt)):
            t = s * dt
            if s % n_hold == 0:
                target = CM.min_jerk(q0, q1, T, t)
                cmd = target + (SV.gravity_torques(m, dg, target) / (SV.KP * NP) if ff else 0.0)
            q = np.array([d.qpos[a] for a in qa]); qd = np.array([d.qvel[a] for a in da])
            for k in range(8):
                j = SV.ACT_JOINT[k]
                d.ctrl[k] = SV.servo_torque(cmd[j], q[j], qd[j], V)
            mujoco.mj_step(m, d); step += 1
            if step % every == 0:
                dd = sim.inverse(d.qpos.copy(), d.qvel.copy(), d.qacc.copy(), d=dg)
                it = sim.interfaces(dg)
                rec.append(it); ts.append(step * dt); qs.append(d.qpos.copy())
    return np.array(ts), np.array(qs), rec


def pack(rec):
    """list of interface dicts -> dict name -> (T,6) wrench array, spec -> (T,3)."""
    out = {}
    for k in IFACES:
        out[k] = np.array([np.concatenate(r[k]) for r in rec])
    out['payload'] = np.array([np.concatenate(r['payload']) for r in rec])
    for l in LINKS:
        out['spec_' + l] = np.array([r['spec'][l] for r in rec])
    return out


if __name__ == '__main__':
    import time
    res = os.path.join(fe.HERE, 'results'); os.makedirs(res, exist_ok=True)
    st = static_case()
    np.savez(os.path.join(res, 'loads_static.npz'), **{k: np.concatenate(v) for k, v in st.items() if k in IFACES or k == 'payload'},
             **{'spec_' + l: v for l, v in st['spec'].items()})
    for k in IFACES:
        print('static', k, np.round(st[k][0], 2), np.round(st[k][1], 0))
    for T in (0.5, 0.8):
        t0 = time.time()
        ts, qs, rec = dynamic_series(T)
        np.savez(os.path.join(res, f'loads_dyn_{T}.npz'), t=ts, q=qs, **pack(rec))
        print('dyn', T, len(ts), round(time.time() - t0, 1), 's')
