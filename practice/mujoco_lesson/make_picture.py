"""Draws sag.png: the same target without (left) and with (right) the gravity help."""
from common import *
from step4_move import simulate
from PIL import Image

TARGET = (300, 0, 25, 30)
shots = []
for ff in (False, True):
    last = {}

    def keep(m, d):
        last["m"], last["q"] = m, d.qpos.copy()
        return True
    r = simulate(TARGET, ff, draw=keep)
    m, d = last["m"], mujoco.MjData(last["m"])
    d.qpos[:] = last["q"]
    mujoco.mj_forward(m, d)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.16, 0, 0.10]
    cam.distance, cam.azimuth, cam.elevation = 0.75, 90, -4
    with mujoco.Renderer(m, 480, 640) as ren:
        ren.update_scene(d, cam)
        # a red ball where the grip point was asked to be, in the model's heights
        g = ren.scene.geoms[ren.scene.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.full(3, 0.004),
                            np.array([TARGET[0], TARGET[1] - 0, TARGET[2] - LIFT])/1000, np.eye(3).flatten(),
                            np.array([1, 0, 0, 1], dtype=np.float32))
        ren.scene.ngeom += 1
        shots.append(ren.render().copy())
    print("gravity help" if ff else "no help", "off by", round(r["err"], 1), "mm")
Image.fromarray(np.hstack(shots)).save(os.path.join(HERE, "sag.png"))
