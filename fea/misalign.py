"""Shoulder servo-to-pinion axis misalignment against the Oldham coupling: stack-up Monte-Carlo of the axis offset d = (dx, dz) between the servo horn axis and the pinion axis.
Sources (mm, 1 sigma unless noted), all printed-part tolerances:
  cheek yaw in the beam groove: gap total 2*clear + N(0, 0.07) (printed groove/tongue), tilt = U(-gap, gap)/L_tongue, radial offset at the coupler plane = tilt * lever
  cheek x slack U(-gap/2, gap/2); servo case screw holes / csk clearance N(0, 0.08) per axis; horn spline + horn axis position N(0, 0.05) per axis;
  pinion bearing seat (608 in the printed pocket, 0.1 clearance by design) U(+-0.05) per axis; hub centring on the horn N(0, 0.03).
Oldham: the hub tongue (x) slides in the disc groove, the disc tongue (z) slides in the pinion channel, so any offset is taken up by sliding with the torque on the SAME two
face pairs: the load on each face does not depend on d. What d limits: |dx| (the hub tongue's outer end must stay inside the disc, r_out + |dx| <= disc half chord) and |dz|
(the disc follows the hub in z inside the pinion's pocket slot: stroke). Reported: the fraction of builds beyond each limit, the sliding friction force on the servo shaft
(mu * T / contact radius per interface) and the angular lash (2 c / r_contact per interface).
    python misalign.py
"""
import json, math, os
import numpy as np
import fe            # puts cad/ on sys.path
from params import SH_KEY, SH_Y, SH_OLD

rng = np.random.default_rng(1)
N = 400000
O = SH_OLD
T_HOLD, T_STALL = 440.0, 1180.0
MU = 0.3                                                                  # PLA on PLA sliding friction (dry, upper bound)
LEV = 57.0 - 0.5 * (SH_Y['cpl_in'] + SH_Y['cpl_in'] + SH_Y['cpl_t'])     # tongue mid-length to the coupler plane (mm)
L_T = 16.0
RC = O['r_out'] - 0.5 * O['contact_len']                                  # contact radius of the faces (outer end of each tongue segment)
DX_MAX = math.sqrt(O['disc_r'] ** 2 - (O['tongue_w'] / 2) ** 2) - O['r_out']     # hub tongue end reaches the disc rim
DZ_MAX = O['stroke']                                                      # pinion pocket slot


def sample(clear, n=N):
    gap = np.maximum(2 * clear + rng.normal(0, 0.07, n), 0.0)
    tilt = rng.uniform(-gap, gap, n) / L_T
    cx = tilt * LEV + rng.uniform(-gap / 2, gap / 2, n)
    d = np.zeros((n, 2))
    d[:, 0] += cx                                                      # the yaw-induced offset is along x (the tongue is a y-axis key)
    d += rng.normal(0, 0.08, (n, 2))                                    # servo case screws / csk clearance
    d += rng.normal(0, 0.05, (n, 2))                                    # horn spline + axis position
    d += rng.uniform(-0.05, 0.05, (n, 2))                               # bearing seat
    d += rng.normal(0, 0.03, (n, 2))
    return d


def run(clear):
    d = sample(clear)
    ad = np.hypot(*d.T)
    out = dict(clear=clear, d_abs_mm=dict(mean=float(ad.mean()), p95=float(np.percentile(ad, 95)), p99=float(np.percentile(ad, 99)), p999=float(np.percentile(ad, 99.9)),
                                          worst=float(ad.max())),
               dx_max_mm=DX_MAX, dz_max_mm=DZ_MAX,
               frac_beyond_dx=float((np.abs(d[:, 0]) > DX_MAX).mean()), frac_beyond_dz=float((np.abs(d[:, 1]) > DZ_MAX).mean()),
               frac_beyond_any=float(((np.abs(d[:, 0]) > DX_MAX) | (np.abs(d[:, 1]) > DZ_MAX)).mean()),
               faces_loaded='2 of 2 on each interface in every build (the faces that bear are the same two pairs, offset or not)')
    for nm, T in (('hold', T_HOLD), ('stall', T_STALL)):
        f = T / (2 * RC)
        out[nm] = dict(face_force_N=round(f, 1), radial_friction_N_per_interface_sliding=round(MU * 2 * f, 1))
    c = clear
    lash = 2 * c / RC                                                   # rad at the pinion per interface (both faces of a pair unload)
    out['lash'] = dict(per_interface_deg_at_pinion=round(math.degrees(lash), 2), two_interfaces_deg_at_pinion=round(2 * math.degrees(lash), 2),
                       deg_at_joint=round(math.degrees(lash), 2), mm_at_tool_335=round(math.radians(math.degrees(lash)) * 335, 1))
    return out


if __name__ == '__main__':
    res = {}
    for c in (0.10, 0.05):
        res[f'clear_{c}'] = run(c)
    res['lever_mm'] = LEV
    json.dump(res, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results', 'sh_misalign.json'), 'w'), indent=1)
    print(json.dumps(res, indent=1))
