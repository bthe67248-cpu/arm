"""Hold-down analysis from the MuJoCo runs: what the desk (tape, clamps) has to carry.
Wrench = what the desk puts on the fixed base (weights of arm, base, mast included), sampled over
  - the static sweep of check_tipping (every 5 deg of yaw, straight/level and picks at 150/240/300 mm, 0 and 50 g)
  - the fast moves (pick-and-place 0.5 s, +-90 deg swing at 240 / 300 mm in 0.8 s)
  - an abuse case added on top of the worst static pose: yaw servo stalled at 1.47 N m (gripper hits something at 300 mm:
    horizontal force 1.47 / 0.3 = 4.9 N at the tool, 100 mm above the plate, plus the 1.47 N m about the yaw axis)
(a) tape: bilateral elastic layer under the rigid plate, linear stress from the wrench (tension / compression / shear);
(b) clamps: equal-force clamps at given points; force needed so no edge lifts, and to hold against sliding / twisting by friction.
Run from sim/:  python ../base_analysis/holddown.py   -> base_analysis/holddown.json"""
import json, math, os, sys
import numpy as np
import mujoco
BA = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(BA, '..', 'sim')); sys.path.insert(0, os.path.join(BA, '..', 'cad'))
from servo import *
import check_tipping as CT
import check_motion as CM
from params import BASE_OUTLINE, MAST_COL

G = 9.81
from params import TAPE, TAPE_PADS
MU_PLA_DESK = 0.3


def wrench_world(m, d):
    """Force F (N) and moment M0 (N m) about the world origin that the desk puts on the base."""
    mujoco.mj_rnePostConstraint(m, d)
    w = d.cfrc_int[1]; c = d.subtree_com[1]
    F = w[3:].copy(); M0 = w[:3] + np.cross(c, F)
    return F, M0


def collect():
    samples = []
    m = CT.block_model(False, 0.05, 0.5); d = mujoco.MjData(m); qa = qadr(m)
    for pay in (0.05, 0.0):
        set_payload(m, pay)
        for label, q in CT.static_poses():
            for k, a in enumerate(qa):
                d.qpos[a] = q[k]
            mirror_fingers(m, d); d.qvel[:] = 0; d.qacc[:] = 0
            mujoco.mj_inverse(m, d)
            F, M0 = wrench_world(m, d)
            samples.append((f'static {label}, {int(pay*1000)} g', F, M0))
    pick = CM.waypoints()
    for nm, wp, T in (('pick-and-place 0.5 s', pick, 0.5), ('swing 300 mm 0.8 s', CT.swing_waypoints(0.30, 0.05), 0.8),
                      ('swing 240 mm 0.8 s', CT.swing_waypoints(0.24, 0.05), 0.8)):
        m = CT.block_model(False, 0.0, 0.5); d = mujoco.MjData(m); cnt = [0]
        def on_step():
            cnt[0] += 1
            if cnt[0] % 10:
                return
            mujoco.mj_forward(m, d)
            F, M0 = wrench_world(m, d)
            samples.append((nm, F, M0))
        CT.drive(m, d, wp, T, on_step)
    # abuse: worst static sample + stall
    worst = max((s for s in samples if s[0].startswith('static') and s[0].endswith('50 g')), key=lambda s: math.hypot(s[2][0], s[2][1]))
    tool = np.array([0.30 * math.cos(math.radians(float(worst[0].split()[2].rstrip(',')))), 0.30 * math.sin(math.radians(float(worst[0].split()[2].rstrip(',')))), 0.100])
    th = math.radians(float(worst[0].split()[2].rstrip(',')))
    Fh = 1.47 / 0.30; tdir = np.array([-math.sin(th), math.cos(th), 0.0])      # tangential push on the gripper
    for sgn in (1, -1):
        F = worst[1] + sgn * Fh * tdir
        M0 = worst[2] + np.cross(tool, sgn * Fh * tdir) + np.array([0, 0, sgn * 1.47])
        samples.append((f'abuse: stall {sgn:+d} on {worst[0]}', F, M0))
    return samples


# ---- tape layouts: rectangles (x0, x1, y0, y1) in mm ----
from tape import layout_points
LAYOUTS = {
    'full plate (strips under the whole bottom, 3 mm in from the edge)': [(-122, -65, -97, 97), (-65, 33, -45, 45)],
    'recommended TAPE_PADS: 4 rear/nose pads + core + mast column': TAPE_PADS,
    'minimum: five 25 x 25 mm pads (rear corners, nose corners, core)': [(-122, -97, 72, 97), (-122, -97, -97, -72),
                                                                         (9, 34, 20, 45), (9, 34, -45, -20), (-25, 0, -12.5, 12.5)],
}


def tape_stress(pts, dA, F, M0):
    """F, M0: desk wrench on the base about the world origin (N, N m). Returns max tension / compression (N/cm2) and max shear (N/cm2)."""
    xs, ys = pts[:, 0], pts[:, 1]                           # mm
    A = len(pts) * dA; xc, yc = xs.mean(), ys.mean()
    x, y = xs - xc, ys - yc
    O = np.array([xc / 1000, yc / 1000, 0.0])
    M = M0 - np.cross(O, F)                                 # about the layout centroid (N m)
    Mx, My, Mz = M * 1000                                   # N mm
    # vertical forces f_i = k dA (w + a y - b x): Fz = sum f, Mx = sum f y, My = -sum f x
    G3 = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    Sxx, Syy, Sxy = (x * x).sum() * dA, (y * y).sum() * dA, (x * y).sum() * dA
    Gm = np.array([[A, 0, 0], [0, Syy, -Sxy], [0, -Sxy, Sxx]])         # [Fz, Mx, My] = k * Gm @ [w, a, b]
    u = np.linalg.solve(Gm, np.array([F[2], Mx, My]))                  # k folded in
    sig = u[0] + u[1] * y - u[2] * x                                   # N/mm2 (positive = compression, desk pushes up)
    J = (x * x + y * y).sum() * dA
    tau = np.array([F[0], F[1]]) / A + Mz * np.c_[-y, x] / J
    return dict(area_cm2=A / 100, tension_N_cm2=float(max(0.0, -sig.min()) * 100), compression_N_cm2=float(sig.max() * 100),
                shear_N_cm2=float(np.linalg.norm(tau, axis=1).max() * 100)), (Sxx, Syy, J, xc, yc)


def main():
    samples = collect()
    out = dict(assumed_tape=TAPE, n_samples=len(samples))
    # wrench extremes (about the world origin, = under the yaw axis)
    Fz = np.array([-s[1][2] for s in samples])
    out['envelope'] = dict(
        vertical_load_N=dict(min=round(float(Fz.min()), 2), max=round(float(Fz.max()), 2)),
        horizontal_force_N=round(max(math.hypot(s[1][0], s[1][1]) for s in samples if not s[0].startswith('abuse')), 2),
        horizontal_force_with_stall_N=round(max(math.hypot(s[1][0], s[1][1]) for s in samples), 2),
        yaw_reaction_torque_Nm_dynamic=round(max(abs(s[2][2]) for s in samples if not s[0].startswith('abuse')), 3),
        yaw_reaction_torque_stall_Nm=1.47,
        total_weight_N=round(float(Fz.min()), 2))
    lay_out = {}
    for name, rects in LAYOUTS.items():
        pts, dA = layout_points(rects)
        best = dict(tension_N_cm2=-1, shear_N_cm2=-1, compression_N_cm2=-1)
        arg = {}
        for (lab, F, M0) in samples:
            r, geo = tape_stress(pts, dA, F, M0)
            for k in ('tension_N_cm2', 'shear_N_cm2', 'compression_N_cm2'):
                if r[k] > best[k]:
                    best[k] = r[k]; arg[k] = lab
        Sxx, Syy, J, xc, yc = geo
        kn = TAPE['E_MPa'] / TAPE['t_mm']                       # N/mm per mm2 of tape
        lay_out[name] = dict(area_cm2=round(best.get('area_cm2', len(pts) * dA / 100), 1) if False else round(len(pts) * dA / 100, 1),
                             centroid_mm=[round(xc, 1), round(yc, 1)],
                             max_tension_N_cm2=round(best['tension_N_cm2'], 3), at_tension=arg.get('tension_N_cm2'),
                             max_shear_N_cm2=round(best['shear_N_cm2'], 3), at_shear=arg.get('shear_N_cm2'),
                             max_compression_N_cm2=round(best['compression_N_cm2'], 3),
                             margin_tension_x=round(TAPE['tension_N_cm2'] / max(best['tension_N_cm2'], 1e-9), 1),
                             margin_shear_x=round(TAPE['shear_N_cm2'] / max(best['shear_N_cm2'], 1e-9), 1),
                             tape_stiffness_about_yaw_base=dict(
                                 rock_about_y_Nm_per_rad=round(kn * Sxx / 1000, 0), rock_about_x_Nm_per_rad=round(kn * Syy / 1000, 0),
                                 twist_Nm_per_rad=round(TAPE['G_MPa'] / TAPE['t_mm'] * J / 1000, 0)))
        lay_out[name]['area_needed_for_safety_3_cm2'] = round(lay_out[name]['area_cm2'] * TAPE['safety'] / min(lay_out[name]['margin_tension_x'], lay_out[name]['margin_shear_x']), 1)
        print(name, lay_out[name], flush=True)
    out['tape_layouts'] = lay_out
    # ---- clamps ----
    hull = CT.HULL * 1000
    def lever(pt, edge):
        return float((np.asarray(pt) - edge[1] * 1000) @ edge[2])
    CLAMP_SETS = {'2 clamps at the rear corners': [(-112, 86), (-112, -92)],
                  '4 clamps: rear corners + nose corners': [(-112, 86), (-112, -92), (28, 40), (28, -40)],
                  '4 screws in the holes (rear 4)': [(-112, 86), (-112, -92), (-70, 86), (-70, -92)]}
    cl = {}
    for cname, pts in CLAMP_SETS.items():
        # tipping: sum_j T ell_j(e) >= M_e (net tipping moment about the edge); equal T
        need = 0.0; where = None
        for (lab, F, M0) in samples:
            # COP from the desk wrench (without clamps)
            Fz_ = F[2]
            px = -M0[1] / Fz_; py = M0[0] / Fz_
            for e in CT.EDGES:
                Me = -Fz_ * float(CT.edge_margins([px / 1000 * 1000 * 0 + px, py])[CT.EDGES.index(e)])   # N m (positions in m)
                L_sum = sum(max(0.0, lever(p, e)) for p in pts) / 1000
                if L_sum > 1e-3:
                    T = Me / L_sum
                    if T > need:
                        need, where = T, f'{lab} / {e[0]}'
        Fh = max(math.hypot(s[1][0], s[1][1]) for s in samples)
        Fh_stall = Fh
        Wtot = float(Fz.min())
        N_slide = max(0.0, TAPE['safety'] * Fh / MU_PLA_DESK - Wtot)
        r_clamp = float(np.mean([math.hypot(p[0] - CT.CENTROID[0] * 1000, p[1] - CT.CENTROID[1] * 1000) for p in pts])) / 1000
        N_twist = max(0.0, TAPE['safety'] * 1.47 / (MU_PLA_DESK * max(r_clamp, 1e-3)) - Wtot)
        cl[cname] = dict(tension_each_to_stop_lift_N=round(need, 2), at=where,
                         clamp_force_each_for_safety_3_lift_N=round(need * 3, 1),
                         total_clamp_force_to_resist_slide_SF3_mu0p3_N=round(N_slide, 1),
                         total_clamp_force_to_resist_yaw_stall_twist_SF3_mu0p3_N=round(N_twist, 1),
                         per_clamp_for_twist_N=round(N_twist / len(pts), 1))
        print(cname, cl[cname], flush=True)
    out['clamps'] = cl
    json.dump(out, open(os.path.join(BA, 'holddown.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
