"""How well does calibrate.py work? The truth is only used here, for scoring."""
import multiprocessing as mp

import podium
from podium import *
import calibrate as C
import real_servo as R
import steady as ST


SHAPE = True


def touch(w, arm, pts):
    """Where the arm THINKS its tip is, against where it really is: mean and worst over some poses, mm. And the camera against the tip."""
    e = []
    for x, y, z in pts:
        p = arm.pose_for(x, y, z, 90) or arm.pose_for(x, y, z, 70)
        arm.over(dict(p, gripper=25.0))
        w.run(0.3)
        q = arm.angles()
        tip = np.array(C.fk_tip(arm, q))
        real = w.d.site_xpos[S.site_id(w.m)]*1000
        e.append(tip - real)
    e = np.array(e)
    return np.linalg.norm(e, axis=1), e


def one(a):
    seed, level = a
    P.gravity_ff = ST._gravity
    rng = np.random.default_rng(seed)
    b = dict(x=float(rng.uniform(125, 150)), y=float(rng.uniform(-45, 45)), yaw=float(rng.uniform(-40, 40)), w=24.0, h=30.0, color="gold", kind="trophy")
    s0 = dict(podium.STEP_MM)
    w = R.RealWorld([b], seed, level, P=40)
    for g in range(w.m.ngeom):                                 # no podium here: the trophy stands where the podium would be
        if w.m.geom(g).name.startswith("step"):
            w.m.geom_contype[g] = w.m.geom_conaffinity[g] = 0
            w.m.geom_rgba[g][3] = 0
    arm = Master(w, lambda *_: None)
    arm.bare_table = True
    ST.steady(arm)
    arm.shape = C.TROPHY if SHAPE else None
    logs = []
    try:
        arm.start()
        rough = (b["x"] + float(rng.normal(0, 3)), b["y"] + float(rng.normal(0, 3)), 0.0)

        def look():                                           # see it, go above where it was seen, and compare with the truth
            out = []
            for k in range(3):
                t = arm.precise(dict(x=rough[0] + rng.normal(0, 2), y=rough[1] + rng.normal(0, 2), w=26.0, h=30.0, z0=0.0, step=0, cls=0, exact=False))
                p = arm.pose_for(t["x"], t["y"], 45, 90)
                arm.over(dict(p, gripper=25.0))
                w.run(0.3)
                real, tr = w.d.site_xpos[S.site_id(w.m)]*1000, w.truth()[0]
                out.append(math.hypot(real[0] - tr["x"], real[1] - tr["y"]))
            return float(np.mean(out))
        pts = [(150, 0, 60), (120, 80, 50), (180, -50, 70), (110, -100, 40)]

        def tips():
            e = []
            for x, y, z in pts:
                p = arm.pose_for(x, y, z, 90) or arm.pose_for(x, y, z, 70)
                arm.over(dict(p, gripper=25.0))
                w.run(0.3)
                q = arm.angles()
                from arm_math import fk
                e.append(np.array(fk(*q[:4])) - (w.d.site_xpos[S.site_id(w.m)]*1000))
            return np.array(e)
        a0, e0 = look(), tips()
        t0 = w.t
        C.calibrate(arm, rough, 0, C.TROPHY, logs.append)
        took = w.t - t0
        a1, e1 = look(), tips()
        return seed, a0, a1, np.linalg.norm(e0, axis=1).mean(), np.linalg.norm(e1, axis=1).mean(), np.abs(e0[:, 2]).mean(), np.abs(e1[:, 2]).mean(), took, logs[-1] + f" | true zeros {np.round(w.err.zero_deg[1:5], 2)}"
    except Exception as e:
        return seed, None, f"{type(e).__name__} {e}", logs


def report(n, level=1.0, cores=4):
    with mp.Pool(cores) as pool:
        rs = pool.map(one, [(s, level) for s in range(n)], 1)
    for r in rs:
        print(r, flush=True)
    g = np.array([r[1:8] for r in rs if r[1] is not None], float)
    print(f"level {level}: {len(g)} of {n}; see-and-go-above error {g[:,0].mean():.2f} -> {g[:,1].mean():.2f} mm (worst {g[:,0].max():.1f} -> {g[:,1].max():.1f}); "
          f"tip {g[:,2].mean():.2f} -> {g[:,3].mean():.2f}; height {g[:,4].mean():.2f} -> {g[:,5].mean():.2f}; {g[:,6].mean():.0f} s")


if __name__ == "__main__":
    report(8)
