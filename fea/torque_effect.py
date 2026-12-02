"""Static joint torques of the arm (straight out, level, 50 g) with part masses changed, from the MuJoCo model of sim/.

    from torque_effect import torque_with
    torque_with({'upper': (-5.0, (80, 0, 0))})   # remove 5 g centred at x = 80 mm in the upper-arm link frame
returns per-servo torque (N m) for shoulder, elbow, wrist pitch at q = 0 (all joints at 0, arm level)
"""
import numpy as np
import mujoco
import fe
import servo as SV

NS = np.array([1, 2, 2, 1, 1, 1])


def torque_with(changes=None, payload=0.05, q=None):
    """changes: {link: (delta_grams, (x, y, z) mm in that link frame)}  (several entries: list of such tuples allowed)."""
    m = SV.load(False, payload, 0.5); d = mujoco.MjData(m)
    for link, ch in (changes or {}).items():
        bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, link)
        items = ch if isinstance(ch, list) else [ch]
        M0 = m.body_mass[bid]; c0 = m.body_ipos[bid].copy()
        mom = M0 * c0; M1 = M0
        for dg, pos in items:
            mom = mom + dg * 1e-3 * np.array(pos) * 1e-3
            M1 += dg * 1e-3
        m.body_mass[bid] = M1; m.body_ipos[bid] = mom / M1
    mujoco.mj_setConst(m, mujoco.MjData(m))
    q = np.zeros(6) if q is None else q
    g = SV.gravity_torques(m, d, q) / NS
    return dict(shoulder=float(abs(g[1])), elbow=float(abs(g[2])), wrist=float(abs(g[3])), total_g=float(1000 * sum(m.body_mass[1:])))


if __name__ == '__main__':
    base = torque_with()
    print('baseline', base)
    for link, x in (('upper', 80.0), ('fore', 66.0), ('wrist', 24.0), ('roll', 21.0)):
        t = torque_with({link: (-1.0, (x, 0, 0))})
        print(f'-1 g at x={x} in {link}: shoulder {1000*(base["shoulder"]-t["shoulder"]):.3f} mN m, elbow {1000*(base["elbow"]-t["elbow"]):.3f} mN m, wrist {1000*(base["wrist"]-t["wrist"]):.3f}')
