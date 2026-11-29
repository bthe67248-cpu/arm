"""Does it stay on the table, free-standing on its solid printed block (no screws, no clamps)?
- centre of pressure (COP) of the table reaction, from the fixed-base model, for static poses and
  during fast moves (includes swing loads); tipping starts when the COP reaches a block edge
- extra mass that would be needed to keep the COP 10 mm inside the block (0 = none needed)
- free-standing runs (block just resting on the table): block printed at 100 / 50 / 30 % infill,
  on 4 stick-on rubber feet (friction 0.6) or on its bare PLA bottom (friction 0.3, contact spread over the face)
- yaw breakaway: the twisting torque the block can take before it turns on the table, against the most the
  yaw servo can push back on it (its stall torque, e.g. when the arm hits something and the servo stalls)."""
import math, json, os, sys
import numpy as np
import mujoco
from servo import *
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
from params import BLOCK, PLA_DENSITY
import assembly as A
import mass as MS
import check_motion as CM

G = 9.81
X0, X1 = [v / 1000 for v in BLOCK['x']]; Y0, Y1 = [v / 1000 for v in BLOCK['y']]
PLATE_C = np.array([(X0 + X1) / 2, (Y0 + Y1) / 2])
MARGIN = 0.010


def block_infill_delta():
    """(grams removed vs a solid block, centroid mm) for each block infill, from the block mesh."""
    m = A.load_meshes()['base_block'][1]
    _, fs = MS.print_mass_g('base_block', m, 1.0)
    out = {}
    for f in (1.0, 0.5, 0.3):
        out[f] = (PLA_DENSITY * m.volume * (1 - fs) * (1 - f), m.center_mass / 1000.0)
    return out


BLOCK_DELTA = block_infill_delta()


def cop(m, d):
    """Table-reaction COP (m) and vertical force (N) on the fixed base, from cfrc_int of the base body."""
    mujoco.mj_rnePostConstraint(m, d)
    w = d.cfrc_int[1]; Mt, F = w[:3], w[3:]
    c = d.subtree_com[1]
    px = c[0] - (Mt[1] + c[2] * F[0]) / F[2]
    py = c[1] + (Mt[0] - c[2] * F[1]) / F[2]
    return np.array([px, py]), F[2], F[:2]


def inside(p, mg=0.0, edges=None):
    x0, x1, y0, y1 = edges or (X0, X1, Y0, Y1)
    return min(p[0] - x0, x1 - p[0], p[1] - y0, y1 - p[1]) - mg


def add_ballast(m, grams, xy, z=0.004):
    """Lump a point mass into the base body (body 1): mass, CoM and inertia (full tensor, then back to principal axes).
    Negative grams remove mass (a block printed with less than 100 % infill). xy (or xyz) in the base frame."""
    if grams == 0:
        return
    mb = grams / 1000.0; m0 = m.body_mass[1]; c0 = m.body_ipos[1].copy()
    pb = np.array([xy[0], xy[1], z]) if len(xy) == 2 else np.asarray(xy, float)
    c = (m0 * c0 + mb * pb) / (m0 + mb)
    R = np.zeros(9); mujoco.mju_quat2Mat(R, m.body_iquat[1]); R = R.reshape(3, 3)
    I = R @ np.diag(m.body_inertia[1]) @ R.T                          # about c0, base axes
    par = lambda mm, r: mm * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    I = I + par(m0, c0 - c) + par(mb, pb - c)                          # about the new CoM
    w, V = np.linalg.eigh(I)
    if np.linalg.det(V) < 0:
        V[:, 0] *= -1
    q = np.zeros(4); mujoco.mju_mat2Quat(q, V.flatten())
    m.body_mass[1] = m0 + mb; m.body_ipos[1] = c
    m.body_inertia[1] = np.maximum(w, 1e-6); m.body_iquat[1] = q
    mujoco.mj_setConst(m, mujoco.MjData(m))                           # refresh what MuJoCo derives from the masses


def block_model(free_base, payload, infill, block_infill=1.0, contact='feet'):
    m = load(free_base, payload, infill, contact)
    g, c = BLOCK_DELTA[block_infill]
    add_ballast(m, -g, c)
    return m


def static_reach(infill, payload, block_infill=1.0, edges=None, z=0.025):
    """For each direction, the furthest table pick (steepest pitch that IK allows) that keeps the COP
    inside the footprint (margin >= 0) and 10 mm inside it."""
    m = block_model(False, payload, infill, block_infill); d = mujoco.MjData(m); qa = qadr(m)
    lo, hi = JOINT_LIMITS['yaw']
    out = {}
    for yaw in (0, 45, 90, hi, -45, -90, lo):
        last0 = last10 = None; worst = None
        for r_mm in range(120, 341, 10):
            q = None
            for p in range(90, 14, -5):
                qq, ok, _ = ik_planar(r_mm / 1000 * math.cos(math.radians(yaw)), r_mm / 1000 * math.sin(math.radians(yaw)), z, p)
                if ok:
                    q = qq; break
            if q is None:
                break
            for k, a in enumerate(qa):
                d.qpos[a] = q[k]
            mirror_fingers(m, d)
            d.qvel[:] = 0; d.qacc[:] = 0
            mujoco.mj_inverse(m, d)
            pcop, Fz, _ = cop(m, d)
            mg = inside(pcop, edges=edges) * 1000
            worst = (r_mm, round(mg, 1))
            if mg >= 0 and last0 == r_mm - 10 or (mg >= 0 and r_mm == 120): last0 = r_mm
            if mg >= 10 and last10 == r_mm - 10 or (mg >= 10 and r_mm == 120): last10 = r_mm
        out[f'yaw {yaw:+d}'] = dict(max_reach_mm_stays_down=last0, max_reach_mm_10mm_margin=last10, margin_mm_at_full_reach=worst)
    return out


def need(p, Fz):
    """Extra mass at the block centre (g) that would bring the COP back to MARGIN inside (0 = none needed)."""
    d_out = {'+x': p[0] - (X1 - MARGIN), '-x': (X0 + MARGIN) - p[0], '+y': p[1] - (Y1 - MARGIN), '-y': (Y0 + MARGIN) - p[1]}
    e, over = max(d_out.items(), key=lambda kv: kv[1])
    if over <= 0:
        return 0.0, e
    edge = {'+x': X1 - MARGIN, '-x': X0 + MARGIN, '+y': Y1 - MARGIN, '-y': Y0 + MARGIN}[e]
    k = 0 if 'x' in e else 1
    s = 1 if '+' in e else -1
    dc = s * (edge - PLATE_C[k])                    # block centre distance inside that edge line
    return Fz * over / dc / G * 1000, e


def sweep_static(infill, payload, block_infill=1.0):
    m = block_model(False, payload, infill, block_infill); d = mujoco.MjData(m); qa = qadr(m)
    worst = dict(margin_mm=1e9); req = dict(extra_mass_needed_g=0)
    shapes = [('straight & level', None), ('pick 150 mm', (0.15, 0.025, 90)),
              ('pick 240 mm', (0.24, 0.025, 70)), ('pick 300 mm', (0.30, 0.025, 40))]
    for yaw in range(-125, 126, 5):
        for name, spec in shapes:
            if spec is None:
                q = [math.radians(yaw), 0, 0, 0, 0, 0]
            else:
                r, z, p = spec
                q, ok, _ = ik_planar(r * math.cos(math.radians(yaw)), r * math.sin(math.radians(yaw)), z, p)
                if not ok:
                    continue
            for k, a in enumerate(qa):
                d.qpos[a] = q[k]
            mirror_fingers(m, d)
            d.qvel[:] = 0; d.qacc[:] = 0
            mujoco.mj_inverse(m, d)          # held still by the servos: no acceleration
            p, Fz, _ = cop(m, d)
            mg = inside(p) * 1000
            if mg < worst['margin_mm']:
                worst = dict(margin_mm=round(mg, 1), at=f'yaw {yaw}, {name}')
            b, e = need(p, Fz)
            req['extra_mass_needed_g'] = max(req['extra_mass_needed_g'], round(b))
    worst.update(req)
    return worst


def swing_waypoints(r, payload):
    qs = []
    for yaw in (-90, 90, -90):
        q, ok, _ = ik_planar(r * math.cos(math.radians(yaw)), r * math.sin(math.radians(yaw)), 0.025 if r < 0.28 else 0.025,
                             70 if r < 0.28 else 40)
        qs.append(np.array(q))
    return [('a', qs[0], payload), ('b', qs[1], None), ('c', qs[2], None)]


def drive(m, d, wp, seg_T, on_step):
    qa, da = qadr(m), dadr(m)
    for k, a in enumerate(qa):
        d.qpos[a] = wp[0][1][k]
    mirror_fingers(m, d)
    if wp[0][2]:
        set_payload(m, wp[0][2])
    def step(tgt):
        q = np.array([d.qpos[a] for a in qa]); qd = np.array([d.qvel[a] for a in da])
        for k in range(8):
            j = ACT_JOINT[k]
            d.ctrl[k] = servo_torque(tgt[j], q[j], qd[j], 6.0)
        mujoco.mj_step(m, d); on_step()
    for _ in range(int(0.4 / m.opt.timestep)):
        step(wp[0][1])
    for i in range(1, len(wp)):
        name, q1, pay = wp[i]; q0 = wp[i - 1][1]
        if pay is not None:
            set_payload(m, pay)
        for s in range(int((seg_T + 0.3) / m.opt.timestep)):
            step(CM.min_jerk(q0, q1, seg_T, s * m.opt.timestep))


def dynamic_cop(infill, wp, seg_T, block_infill=1.0):
    m = block_model(False, 0.0, infill, block_infill); d = mujoco.MjData(m)
    st = dict(margin=1e9, extra=0.0, yaw_max=0.0)
    ya = qadr(m)[0]
    def on_step():
        st['yaw_max'] = max(st['yaw_max'], abs(math.degrees(d.qpos[ya])))
        mujoco.mj_forward(m, d)              # state after the step, with the applied servo torques
        p, Fz, _ = cop(m, d)
        st['margin'] = min(st['margin'], inside(p))
        b, e = need(p, Fz)
        st['extra'] = max(st['extra'], b)
    drive(m, d, wp, seg_T, on_step)
    return dict(move_s=seg_T, min_cop_margin_mm=round(st['margin'] * 1000, 1),
                extra_mass_needed_g=round(st['extra']), peak_yaw_deg=round(st['yaw_max'], 1))


def set_friction(m, mu):
    """Table and the block's contact geoms (feet or PLA points): MuJoCo takes the larger of the two, so set both."""
    for g in range(m.ngeom):
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ''
        if nm == 'table' or nm.startswith('foot') or nm.startswith('pla') or nm == 'base_block_col':
            m.geom_friction[g][0] = mu


def free_run(infill, wp, seg_T, block_infill=1.0, contact='feet', friction=0.6):
    """Block resting on the table, nothing holding it down. contact 'feet' (rubber, 0.6) or 'pla' (bare, 0.3)."""
    m = block_model(True, 0.0, infill, block_infill, contact)
    set_friction(m, friction)
    d = mujoco.MjData(m)
    st = dict(tilt=0.0, slide=0.0, p0=None, yaw0=None, byaw=0.0)
    def on_step():
        if st['p0'] is None:
            st['p0'] = d.qpos[0:2].copy()
        zax = d.xmat[1].reshape(3, 3)[:, 2]
        st['tilt'] = max(st['tilt'], math.degrees(math.acos(min(1.0, zax[2]))))
        st['slide'] = max(st['slide'], float(np.linalg.norm(d.qpos[0:2] - st['p0'])) * 1000)
        w, x, y, z = d.qpos[3:7]
        byaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        if st['yaw0'] is None:
            st['yaw0'] = byaw
        st['byaw'] = max(st['byaw'], abs(byaw - st['yaw0']))
    mujoco.mj_forward(m, d)
    drive(m, d, wp, seg_T, on_step)
    return dict(move_s=seg_T, block_infill=f'{block_infill:.0%}', contact=contact, friction=friction,
                base_mass_g=round(float(m.body_mass[1]) * 1000),
                max_tilt_deg=round(st['tilt'], 2), max_slide_mm=round(st['slide'], 1), max_base_yaw_deg=round(st['byaw'], 2),
                lifted=st['tilt'] > 0.2, tipped=st['tilt'] > 5,
                ok=st['tilt'] <= 0.2 and st['slide'] <= 1.0 and st['byaw'] <= 0.3)


def breakaway(infill, block_infill=1.0, contact='feet', friction=0.6, pose=(0.24, 0.0, 0.025, 70), ramp_Nm_s=1.0):
    """Twist the block about the yaw axis with a slowly rising torque (arm held still by its servos at `pose`)
    until it turns 0.5 deg; also a sideways push at the yaw axis, 20 mm up, until it slides 1 mm.
    The yaw servo can never twist the block harder than its stall torque."""
    res = {}
    for kind in ('twist', 'push'):
        m = block_model(True, 0.05, infill, block_infill, contact); set_friction(m, friction)
        d = mujoco.MjData(m); qa, da = qadr(m), dadr(m)
        q_t = np.array(ik_planar(*pose)[0])
        for k, a in enumerate(qa):
            d.qpos[a] = q_t[k]
        mirror_fingers(m, d)
        mujoco.mj_forward(m, d)
        dt = m.opt.timestep; p0 = None; yaw0 = None; t = 0.0; val = None
        while t < 6.0:
            q = np.array([d.qpos[a] for a in qa]); qd = np.array([d.qvel[a] for a in da])
            for k in range(8):
                j = ACT_JOINT[k]
                d.ctrl[k] = servo_torque(q_t[j], q[j], qd[j], 6.0)
            load_now = max(0.0, t - 0.5) * (ramp_Nm_s if kind == 'twist' else 10.0)   # N m, or N for the push
            d.xfrc_applied[1][:] = 0
            if kind == 'twist':
                d.xfrc_applied[1][5] = load_now
            else:
                d.xfrc_applied[1][0] = load_now
            mujoco.mj_step(m, d); t += dt
            w, x, y, z = d.qpos[3:7]
            byaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
            if t > 0.5 and p0 is None:
                p0 = d.qpos[0:2].copy(); yaw0 = byaw
            if p0 is not None:
                if kind == 'twist' and abs(byaw - yaw0) > 0.5:
                    val = load_now; break
                if kind == 'push' and np.linalg.norm(d.qpos[0:2] - p0) > 0.001:
                    val = load_now; break
        res[kind] = None if val is None else round(val, 2)
    yaw_stall = {'BAM fit 6 V': STALL_BAM[6.0], 'supplier 6 V': STALL_SUPPLIER[6.0], 'supplier 7.4 V': STALL_SUPPLIER[7.4]}
    return dict(block_infill=f'{block_infill:.0%}', contact=contact, friction=friction,
                twist_to_turn_block_Nm=res['twist'], push_to_slide_block_N=res['push'],
                yaw_servo_stall_Nm=yaw_stall,
                yaw_servo_can_twist_block={k: (res['twist'] is not None and v >= res['twist']) for k, v in yaw_stall.items()})


if __name__ == '__main__':
    out = {'footprint_mm': dict(x=BLOCK['x'], y=BLOCK['y']), 'payload_g': 50, 'cop_margin_target_mm': MARGIN * 1000,
           'block_grams_removed_vs_solid': {f'{k:.0%}': round(v[0]) for k, v in BLOCK_DELTA.items()}}
    pick = CM.waypoints()
    for infill in (0.5, 0.3):
        key = f'infill_{int(infill*100)}'
        r = {'static_50g': sweep_static(infill, 0.05), 'static_no_payload': sweep_static(infill, 0.0),
             'static_50g_block_30pct': sweep_static(infill, 0.05, 0.3),
             'static_reach_50g': static_reach(infill, 0.05),
             'static_reach_50g_block_30pct': static_reach(infill, 0.05, 0.3)}
        r['dynamic'] = {
            'pick-and-place 0.8 s': dynamic_cop(infill, pick, 0.8),
            'pick-and-place 0.5 s': dynamic_cop(infill, pick, 0.5),
            'yaw swing +-90 at 240 mm, 1.0 s': dynamic_cop(infill, swing_waypoints(0.24, 0.05), 1.0),
            'yaw swing +-90 at 300 mm, 1.0 s': dynamic_cop(infill, swing_waypoints(0.30, 0.05), 1.0),
            'yaw swing +-90 at 300 mm, 0.8 s': dynamic_cop(infill, swing_waypoints(0.30, 0.05), 0.8),
            'yaw swing +-90 at 300 mm, 0.8 s, block 30%': dynamic_cop(infill, swing_waypoints(0.30, 0.05), 0.8, 0.3)}
        fs = {}
        for bi in (1.0, 0.5, 0.3):
            for contact, mu in (('feet', 0.6), ('pla', 0.3)):
                tag = f'block {bi:.0%}, ' + ('rubber feet 0.6' if contact == 'feet' else 'bare PLA 0.3')
                fs[f'pick-and-place 0.5 s, {tag}'] = free_run(infill, pick, 0.5, bi, contact, mu)
                fs[f'swing 300 mm 0.8 s, {tag}'] = free_run(infill, swing_waypoints(0.30, 0.05), 0.8, bi, contact, mu)
        fs['pick-and-place 0.8 s, block 100%, rubber feet 0.6'] = free_run(infill, pick, 0.8)
        fs['swing 240 mm 1.0 s, block 100%, rubber feet 0.6'] = free_run(infill, swing_waypoints(0.24, 0.05), 1.0)
        fs['swing 300 mm 0.8 s, block 100%, rubber feet on a slick table 0.4'] = free_run(infill, swing_waypoints(0.30, 0.05), 0.8, 1.0, 'feet', 0.4)
        r['free_standing_no_clamps'] = fs
        r['breakaway'] = [breakaway(infill, bi, c, mu) for bi in (1.0, 0.5, 0.3) for c, mu in (('feet', 0.6), ('pla', 0.3))]
        out[key] = r
        print(key, json.dumps(r, indent=1), flush=True)
    json.dump(out, open(os.path.join(HERE, 'results_tipping.json'), 'w'), indent=1)
