"""v3 modal rerun: shoulder is geared 2:1 (pinion on the servo, 32T sector on the arm), so each servo's KP reaches the joint x4, two servos add:
k_joint = 2 * 4 * KP = 64 N m/rad (v2: 2 * KP = 16), in series with the compliance of the Oldham couplers (hub tongue / disc / pinion channel), tooth mesh,
pinion journals, cheeks and pin (joint-referred numbers below). Lash is NOT modelled (linear model; Oldham clearance + tooth backlash is a few degrees of
dead travel at the joint, see results/sh_misalign.json).
Link flexibilities are the v2 FEA ones (results/*.json); only the shoulder joint changes.
Part A: the beam network of modal.py (straight arm). Part B: rigid-link planar chain with q2/q3 springs, for a mid pose.
    python modal_v3.py     -> results/modal_v3.json
"""
import json, os, math
import numpy as np
import fe
import modal as MO
from modal import *

K_DOG = 2570.0; RG = 24.29                               # N/mm per contact face (v2 dog test value; the Oldham tongues are the same kind of face), gear contact radius at the 32T
RC_HUB = 9.25; RC_PIN = 7.25                              # shoulder Oldham: contact radius of the hub stage and of the pin stage (fea/misalign.py)
RC_YAW = 9.5                                              # yaw cross Oldham: contact lever of both stages (fea/yaw_dogs.py)
K_TOOTH = 7000.0                                          # N/mm, tooth pair (pinion + sector tooth in series), E 2.9 GPa x 12 mm: estimate (0.4 E b / 2)
RATIO = 2.0


def shoulder_k(cheek_k_Nmm=None, faces=1.0):
    """joint-referred torsional stiffness (N mm/rad) of the two-servo shoulder with series elements"""
    ks = KP * RATIO ** 2                                   # one servo, referred to the joint
    k_stage = lambda rc: 2 * faces * K_DOG * rc ** 2       # one Oldham stage at the pinion: 2 loaded faces in parallel at the contact radius (faces=0.5: one face only)
    k_dog = RATIO ** 2 / (1 / k_stage(RC_HUB) + 1 / k_stage(RC_PIN))     # hub stage and pin stage in series, referred to the joint
    k_t = K_TOOTH * RG ** 2                                # tooth mesh at the joint
    inv = 1 / ks + 1 / k_dog + 1 / k_t
    if cheek_k_Nmm:
        inv += 1 / (cheek_k_Nmm * RG ** 2)                 # cheek/pin/journal: tooth-line stiffness
    return 2 / inv, dict(servo=ks, dog=k_dog, tooth=k_t)


def yaw_k(faces=1.0):
    """yaw joint: one servo (KP) in series with the cross Oldham (two stages, each 2 loaded faces at RC_YAW)"""
    k_c = 0.5 * 2 * faces * K_DOG * RC_YAW ** 2
    return 1 / (1 / KP + 1 / k_c)


def straight(Cd, k_up, payload, k_yaw=None):
    out = {}
    K, ix = MO.assemble(Cd, kjoint={'upper': k_up, 'yaw': k_yaw if k_yaw else KP})
    Mv = MO.masses_vec(ix['nd'], ix['iu'], payload)
    f, V, idx = MO.eig(K, Mv, ix['iu'], nmodes=4)
    nl = len(MO.LINKS)
    modes = []
    for k in range(len(f)):
        v = np.zeros(ix['nd']); v[idx] = V[:, k]
        u = v[ix['iu'](nl + 1):ix['iu'](nl + 1) + 3]
        modes.append(dict(f_Hz=round(float(f[k]), 2), tcp_dir=[round(float(x), 2) for x in u / (np.linalg.norm(u) + 1e-12)]))
    return modes


if __name__ == '__main__':
    Cd = load_C()
    cheek_k = None
    import glob
    cj = [os.path.join(RES, 'sh_fin_cheek.json')] if os.path.exists(os.path.join(RES, 'sh_fin_cheek.json')) else sorted(glob.glob(os.path.join(RES, 'sh_cheek*.json')), key=os.path.getmtime)
    if cj:                                                  # cheek FEA: centre-distance change per tooth force (tooth-line stiffness of cheek + pin + journals)
        c = json.load(open(cj[-1]))['cases']['b_stall_+']
        d = abs(c['defl']['centre_dist_change_x']) + abs(c['defl']['vertical_offset_z'])
        cheek_k = c['Fn_N'] / d if d > 0 else None
    k_v3, parts = shoulder_k(cheek_k)
    k_v3_1dog, _ = shoulder_k(cheek_k, faces=0.5)
    res = dict(k_yaw_v3=yaw_k(), k_yaw_servo_only=KP, k_joint_v2=2 * KP, k_joint_v3=k_v3, k_joint_v3_half_coupler=k_v3_1dog, parts_joint_referred=parts, cheek_k_tooth_line=cheek_k, straight={})
    for payload in (0.0, 50.0):
        res['straight'][f'{payload:.0f}g'] = dict(v2=straight(Cd, 2 * KP, payload), v3=straight(Cd, k_v3, payload, yaw_k()), v3_half_coupler=straight(Cd, k_v3_1dog, payload, yaw_k(0.5)))
    json.dump(res, open(os.path.join(RES, 'modal_v3.json'), 'w'), indent=1)
    print(json.dumps(res, indent=1)[:3500])


def planar(k_sh, q, payload):
    """rigid links, planar chain (shoulder, elbow, wrist pitch; angles from +x, positive up), joint springs; returns the 3 frequencies (Hz)"""
    mj = json.load(open(os.path.join(fe.ROOT, 'sim', 'link_masses.json')))['infill_50']
    Ls = [L2, L3, X_ROLL - L2 - L3]
    ms = []   # (mass kg-ish in tonne, link index, distance along link)
    for i, nm in enumerate(('upper', 'fore', 'wrist')):
        ms.append((mj[nm]['mass_g'] * 1e-6, i, mj[nm]['com_mm'][0]))
    ms.append((mj['roll']['mass_g'] * 1e-6, 2, X_ROLL - L2 - L3 + 15.0))
    ms.append(((mj['jaw']['mass_g'] + mj['jaw2']['mass_g'] + payload) * 1e-6, 2, X_ROLL - L2 - L3 + TCP_X))
    ang = lambda qq, i: sum(qq[:i + 1])
    def pos(qq, i, d):
        x = z = 0.0
        for j in range(i):
            x += Ls[j] * math.cos(ang(qq, j)); z += Ls[j] * math.sin(ang(qq, j))
        return np.array([x + d * math.cos(ang(qq, i)), z + d * math.sin(ang(qq, i))])
    q = np.array(q, float); n = 3; h = 1e-6
    Mq = np.zeros((n, n))
    for (m, i, d) in ms:
        J = np.zeros((2, n))
        for a in range(n):
            dq = q.copy(); dq[a] += h
            J[:, a] = (pos(dq, i, d) - pos(q, i, d)) / h
        Mq += m * J.T @ J
    Kq = np.diag([k_sh, 2 * KP, KP])
    w2 = np.linalg.eigvals(np.linalg.solve(Mq, Kq)).real
    return sorted(np.sqrt(np.maximum(w2, 0)) / (2 * math.pi))


if __name__ == '__main__':
    pr = {}
    for pn, qd in (('straight', (0, 0, 0)), ('mid_q2_45_q3_-90', (45, -90, 45)), ('mid_q2_30_q3_-60', (30, -60, 30))):
        q = [math.radians(a) for a in qd]
        pr[pn] = {f'{pl:.0f}g': dict(v2=[round(x, 2) for x in planar(2 * KP, q, pl)], v3=[round(x, 2) for x in planar(k_v3, q, pl)]) for pl in (0.0, 50.0)}
    res['planar_rigid_links_pitch_chain_Hz'] = pr
    json.dump(res, open(os.path.join(RES, 'modal_v3.json'), 'w'), indent=1)
    print(json.dumps(pr))
