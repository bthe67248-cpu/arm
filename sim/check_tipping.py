"""Does it stay on the desk? Two questions for the v2 base (5 mm nose plate + 12 mm rear bar + tower core, 100 % solid, ~ 510 g):
A) FREE-STANDING (nothing holding it, bare PLA on the desk mu 0.3, or on a rubber / silicone mat mu 0.6):
   - centre of pressure (COP) of the desk reaction, from the fixed-base model, for static poses and during fast moves;
     tipping starts when the COP reaches an edge of the support polygon (convex hull of the plate outline)
   - furthest reach per direction that keeps the COP inside; payload that tips it at 320 mm; shortest swing time that
     keeps it down; free-standing runs (block resting on the desk, contact = grid of points under the plate)
   - yaw breakaway: twist torque / push the plate can take before it turns / slides, against the yaw servo's stall torque
B) HOLD-DOWN (taped / clamped / screwed): overturning moment about every edge of the footprint, from the same runs:
   M_edge = -Fz * (inward distance of the COP from that edge), positive = net tipping moment the hold-down has to take
   (weights of arm + base + mast already subtracted). The tape / clamp numbers built on these are in base_analysis/holddown.py."""
import math, json, os, sys
import numpy as np
import mujoco
from servo import *
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
from params import BASE_OUTLINE, BLOCK
import assembly as A
import check_motion as CM

G = 9.81
MARGIN = 0.010
# ---- support polygon: convex hull of the plate outline (the plate is what touches the desk) ----
def _hull(pts):
    pts = sorted(set(map(tuple, pts)))
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo = []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    up = []
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return np.array(lo[:-1] + up[:-1]) / 1000.0           # CCW, metres


HULL = _hull(BASE_OUTLINE)
EDGES = []                                                  # (name, point on the edge, inward unit normal)
for i in range(len(HULL)):
    a, b = HULL[i], HULL[(i + 1) % len(HULL)]
    t = (b - a) / np.linalg.norm(b - a); n_in = np.array([-t[1], t[0]])        # CCW polygon: left of the edge is inside
    out_deg = math.degrees(math.atan2(-n_in[1], -n_in[0]))
    nm = {0: 'front (+x)', 180: 'rear (-x)', -180: 'rear (-x)', 90: 'left (+y)', -90: 'right (-y)'}.get(round(out_deg), f'diagonal edge facing {out_deg:+.0f} deg')
    EDGES.append((nm, a, n_in))
X0, X1 = HULL[:, 0].min(), HULL[:, 0].max(); Y0, Y1 = HULL[:, 1].min(), HULL[:, 1].max()
CENTROID = HULL.mean(axis=0)


def edge_margins(p):
    """inward distance (m) of point p from each hull edge (negative = outside)."""
    return np.array([float((np.asarray(p) - a) @ n) for (_, a, n) in EDGES])


def inside(p, mg=0.0, edges=None):
    return float(edge_margins(p).min()) - mg


def cop(m, d):
    """Desk-reaction COP (m), vertical force (N) and horizontal force on the fixed base, from cfrc_int of the base body."""
    mujoco.mj_rnePostConstraint(m, d)
    w = d.cfrc_int[1]; Mt, F = w[:3], w[3:]
    c = d.subtree_com[1]
    px = c[0] - (Mt[1] + c[2] * F[0]) / F[2]
    py = c[1] + (Mt[0] - c[2] * F[1]) / F[2]
    return np.array([px, py]), F[2], F[:2]


def edge_moments(p, Fz):
    """Net tipping moment (N m) about each hull edge: -Fz * inward COP distance. Positive = the weights are not enough."""
    return -Fz * edge_margins(p)


def block_model(free_base, payload, infill, contact='plate'):
    return load(free_base, payload, infill, contact)


def static_reach(infill, payload, z=0.025):
    """For each direction, the furthest table pick (steepest pitch IK allows) that keeps the COP inside the footprint (margin >= 0)
    and 10 mm inside it."""
    m = block_model(False, payload, infill); d = mujoco.MjData(m); qa = qadr(m)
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
            mg = inside(pcop) * 1000
            worst = (r_mm, round(mg, 1))
            if mg >= 0 and (last0 == r_mm - 10 or r_mm == 120): last0 = r_mm
            if mg >= 10 and (last10 == r_mm - 10 or r_mm == 120): last10 = r_mm
        out[f'yaw {yaw:+d}'] = dict(max_reach_mm_stays_down=last0, max_reach_mm_10mm_margin=last10, margin_mm_at_full_reach=worst)
    return out


def static_poses():
    """(label, q) over the whole workspace: arm straight and level at every yaw, and picks at 150 / 240 / 300 mm."""
    shapes = [('straight & level', None), ('pick 150 mm', (0.15, 0.025, 90)), ('pick 240 mm', (0.24, 0.025, 70)), ('pick 300 mm', (0.30, 0.025, 40))]
    for yaw in range(-125, 126, 5):
        for name, spec in shapes:
            if spec is None:
                q = [math.radians(yaw), 0, 0, 0, 0, 0]
            else:
                r, z, p = spec
                q, ok, _ = ik_planar(r * math.cos(math.radians(yaw)), r * math.sin(math.radians(yaw)), z, p)
                if not ok:
                    continue
            yield f'yaw {yaw}, {name}', q


def sweep_static(infill, payload):
    m = block_model(False, payload, infill); d = mujoco.MjData(m); qa = qadr(m)
    worst = dict(margin_mm=1e9)
    edge = {nm: dict(max_tipping_moment_Nm=-1e9) for (nm, _, _) in EDGES}
    for label, q in static_poses():
        for k, a in enumerate(qa):
            d.qpos[a] = q[k]
        mirror_fingers(m, d)
        d.qvel[:] = 0; d.qacc[:] = 0
        mujoco.mj_inverse(m, d)              # held still by the servos: no acceleration
        p, Fz, _ = cop(m, d)
        mg = inside(p) * 1000
        if mg < worst['margin_mm']:
            worst = dict(margin_mm=round(mg, 1), at=label)
        for (nm, _, _), Me in zip(EDGES, edge_moments(p, Fz)):
            if Me > edge[nm]['max_tipping_moment_Nm']:
                edge[nm] = dict(max_tipping_moment_Nm=round(float(Me), 4), at=label)
    worst['per_edge'] = edge
    return worst


def payload_to_tip(infill, reach=0.30, yaws=range(-115, 116, 5)):
    """Smallest payload (g) that brings the COP to an edge, for a pick at `reach`, worst yaw direction."""
    best = (1e9, None)
    m = block_model(False, 0.0, infill); d = mujoco.MjData(m); qa = qadr(m)
    for yaw in yaws:
        q, ok, _ = ik_planar(reach * math.cos(math.radians(yaw)), reach * math.sin(math.radians(yaw)), 0.025, 40)
        if not ok:
            continue
        mg = []
        for pay in (0.0, 0.5):
            set_payload(m, pay)
            for k, a in enumerate(qa):
                d.qpos[a] = q[k]
            mirror_fingers(m, d); d.qvel[:] = 0; d.qacc[:] = 0
            mujoco.mj_inverse(m, d)
            p, Fz, _ = cop(m, d)
            mg.append(inside(p))
        if mg[0] <= 0:
            return dict(payload_g=0, at_yaw=yaw)
        slope = (mg[1] - mg[0]) / 500.0                 # m per g (COP moves linearly with payload to first order)
        if slope < 0:
            g = mg[0] / -slope
            if g < best[0]:
                best = (g, yaw)
    return dict(payload_g=None if best[1] is None else round(best[0]), at_yaw=best[1])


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


def dynamic_cop(infill, wp, seg_T, payload0=0.0):
    m = block_model(False, payload0, infill); d = mujoco.MjData(m)
    st = dict(margin=1e9, yaw_max=0.0, edge={nm: -1e9 for (nm, _, _) in EDGES})
    ya = qadr(m)[0]
    def on_step():
        st['yaw_max'] = max(st['yaw_max'], abs(math.degrees(d.qpos[ya])))
        mujoco.mj_forward(m, d)              # state after the step, with the applied servo torques
        p, Fz, _ = cop(m, d)
        st['margin'] = min(st['margin'], inside(p))
        for (nm, _, _), Me in zip(EDGES, edge_moments(p, Fz)):
            st['edge'][nm] = max(st['edge'][nm], float(Me))
    drive(m, d, wp, seg_T, on_step)
    return dict(move_s=seg_T, min_cop_margin_mm=round(st['margin'] * 1000, 1), peak_yaw_deg=round(st['yaw_max'], 1),
                max_tipping_moment_Nm_per_edge={k: round(v, 4) for k, v in st['edge'].items()})


def set_friction(m, mu):
    """Table and the base's contact points: MuJoCo takes the larger of the two, so set both."""
    for g in range(m.ngeom):
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ''
        if nm == 'table' or nm.startswith('pla'):
            m.geom_friction[g][0] = mu


def free_run(infill, wp, seg_T, friction=0.3, payload0=0.0):
    """Plate resting on the desk, nothing holding it (friction 0.3 bare PLA, 0.6 rubber / silicone mat)."""
    m = block_model(True, payload0, infill)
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
    return dict(move_s=seg_T, friction=friction, base_mass_g=round(float(m.body_mass[1]) * 1000),
                max_tilt_deg=round(st['tilt'], 2), max_slide_mm=round(st['slide'], 1), max_base_yaw_deg=round(st['byaw'], 2),
                lifted=st['tilt'] > 0.2, tipped=st['tilt'] > 5,
                ok=st['tilt'] <= 0.2 and st['slide'] <= 1.0 and st['byaw'] <= 0.3)


def breakaway(infill, friction=0.3, pose=(0.24, 0.0, 0.025, 70), ramp_Nm_s=1.0):
    """Twist the plate about the yaw axis with a slowly rising torque (arm held still by its servos at `pose`)
    until it turns 0.5 deg; also a sideways push at the yaw axis, 20 mm up, until it slides 1 mm.
    The yaw servo can never twist the base harder than its stall torque."""
    res = {}
    for kind in ('twist', 'push'):
        m = block_model(True, 0.05, infill); set_friction(m, friction)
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
    return dict(friction=friction, twist_to_turn_base_Nm=res['twist'], push_to_slide_base_N=res['push'],
                yaw_servo_stall_Nm=yaw_stall,
                yaw_servo_can_twist_base={k: (res['twist'] is not None and v >= res['twist']) for k, v in yaw_stall.items()})


def shortest_ok_swing(infill, r, friction, payload=0.05):
    """Shortest +-90 deg swing time (s, per half swing) at reach r (m) for which the free plate neither lifts (> 0.2 deg),
    slides (> 1 mm) nor twists (> 0.3 deg)."""
    last = None
    for T in (3.0, 2.5, 2.0, 1.6, 1.4, 1.2, 1.0, 0.9, 0.8, 0.7, 0.6):
        if free_run(infill, swing_waypoints(r, payload), T, friction)['ok']:
            last = T
        else:
            break
    return last


if __name__ == '__main__':
    hull_mm = (HULL * 1000).round(1).tolist()
    out = {'support_polygon_mm_ccw': hull_mm, 'edges': [e[0] for e in EDGES], 'payload_g': 50, 'cop_margin_target_mm': MARGIN * 1000,
           'note': ('plate 5 mm (nose) + 12 mm rear bar, ~ 528 g printed (base_block + tower_upper), whole base body incl. mast about 906 g at 50 % arm infill. '
                    'Hold-down: tipping moment per edge = -Fz x inward COP distance (N m, + = weights not enough). Free-standing: no tape, no clamp.')}
    pick = CM.waypoints()
    for infill in (0.5, 0.3):
        key = f'infill_{int(infill*100)}'
        r = {'static_50g': sweep_static(infill, 0.05), 'static_no_payload': sweep_static(infill, 0.0),
             'static_reach_50g': static_reach(infill, 0.05), 'static_reach_no_payload': static_reach(infill, 0.0),
             'payload_that_tips_at_300mm_worst_direction': payload_to_tip(infill, 0.30),
             'payload_that_tips_at_240mm_worst_direction': payload_to_tip(infill, 0.24)}
        r['dynamic'] = {
            'pick-and-place 0.8 s': dynamic_cop(infill, pick, 0.8),
            'pick-and-place 0.5 s': dynamic_cop(infill, pick, 0.5),
            'yaw swing +-90 at 240 mm, 1.0 s': dynamic_cop(infill, swing_waypoints(0.24, 0.05), 1.0),
            'yaw swing +-90 at 300 mm, 1.0 s': dynamic_cop(infill, swing_waypoints(0.30, 0.05), 1.0),
            'yaw swing +-90 at 300 mm, 0.8 s': dynamic_cop(infill, swing_waypoints(0.30, 0.05), 0.8)}
        fs = {}
        for mu, tag in ((0.3, 'bare PLA 0.3'), (0.6, 'rubber / silicone mat 0.6')):
            fs[f'pick-and-place 0.5 s, {tag}'] = free_run(infill, pick, 0.5, mu)
            fs[f'pick-and-place 0.8 s, {tag}'] = free_run(infill, pick, 0.8, mu)
            fs[f'swing 300 mm 0.8 s, {tag}'] = free_run(infill, swing_waypoints(0.30, 0.05), 0.8, mu)
            fs[f'swing 300 mm 1.5 s, {tag}'] = free_run(infill, swing_waypoints(0.30, 0.05), 1.5, mu)
            fs[f'swing 240 mm 1.0 s, {tag}'] = free_run(infill, swing_waypoints(0.24, 0.05), 1.0, mu)
        r['free_standing_no_tape'] = fs
        r['shortest_swing_that_stays_put_s'] = {f'{rr*1000:.0f} mm, {tag}': shortest_ok_swing(infill, rr, mu)
                                                for rr in (0.24, 0.30) for mu, tag in ((0.3, 'bare PLA'), (0.6, 'mat'))}
        r['breakaway'] = [breakaway(infill, mu) for mu in (0.3, 0.6)]
        out[key] = r
        print(key, json.dumps(r, indent=1), flush=True)
    json.dump(out, open(os.path.join(HERE, 'results_tipping.json'), 'w'), indent=1)
