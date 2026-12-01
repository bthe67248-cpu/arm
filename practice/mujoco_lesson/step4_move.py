"""Step 4: real movement. Servos push, gravity pulls, and the arm sags."""
from common import *
from arm_math import ik

NPAIR = np.array([1, 2, 2, 1, 1, 1])            # servos per joint
KP = S.KP                                       # 8 N m per radian, per servo


def simulate(target, feedforward, V=6.0, move_s=1.2, hold_s=1.0, draw=None):
    m = S.load(payload=0.0)
    d, dg = mujoco.MjData(m), mujoco.MjData(m)  # dg is a scratch copy for the gravity sums
    q0 = np.radians([0, 90, -90, 0, 0, 25])
    q1 = np.radians(ik(*target) + [0, 25])
    set_pose(m, d, q0)
    qa, da, dt = S.qadr(m), S.dadr(m), m.opt.timestep
    peak, amps = np.zeros(8), 0.0
    for n in range(int((move_s + hold_s)/dt)):
        if n % 20 == 0:                         # a new goal 100 times a second, like the real bus
            s = min(1.0, n*dt/move_s)
            s = 10*s**3 - 15*s**4 + 6*s**5      # smooth start and stop
            want = q0 + (q1 - q0)*s
            cmd = want + (S.gravity_torques(m, dg, want)/(KP*NPAIR) if feedforward else 0)
        total = 0
        for k, j in enumerate(S.ACT_JOINT):     # 8 servos on 6 joints
            q, qd = d.qpos[qa[j]], d.qvel[da[j]]
            tau = S.servo_torque(cmd[j], q, qd, V)
            d.ctrl[k] = tau
            peak[k] = max(peak[k], abs(tau))
            total += S.supply_current(abs(tau), abs(qd), V)
        amps = max(amps, total)
        mujoco.mj_step(m, d)                    # move time forward by half a millisecond
        if draw is not None and n % 33 == 0 and not draw(m, d):
            break
    mujoco.mj_forward(m, d)
    tip = tcp_mm(m, d).copy()
    return dict(tip=tip, err=math.dist(tip, target[:3]), drop=tip[2]-target[2], peak=peak, amps=amps)


if __name__ == "__main__":
    for t in [(120, 90, 20, 90), (160, -120, 40, 60), (300, 0, 25, 30)]:
        for ff in (False, True):
            r = simulate(t, ff)
            print(t, "gravity help" if ff else "no help     ", "tip", np.round(r["tip"], 1),
                  f"off by {r['err']:.1f} mm, height {r['drop']:+.1f} mm")
    print("\nfaster moves to (300, 0, 25, 30), with gravity help:")
    for T in (1.2, 0.8, 0.5, 0.3):
        r = simulate((300, 0, 25, 30), True, move_s=T)
        print(f"  {T} s: hardest shoulder servo {max(r['peak'][1:3]):.3f} N m (rating 0.294), "
              f"peak {r['amps']:.2f} A, off by {r['err']:.1f} mm")
