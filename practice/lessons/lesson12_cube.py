"""Lesson 12: the cube grab, with real contact. Nothing holds the cube except friction.

    python lesson12_cube.py               tries different friction, squeeze and speed (about 25 s)
    python lesson12_cube.py picture       draws cube.png: the arm carrying the cube
"""
from base import *
import grasp_cube as G

if "picture" in sys.argv[1:]:
    import mujoco
    from PIL import Image
    res, frames, events, _ = G.run(0.35, 1.0)
    names = {e["step"]: e["t"] for e in events}
    shots = []
    m = mujoco.MjModel.from_xml_string(G.model_xml(0.35).replace('meshdir="meshes"', f'meshdir="{os.path.join(WORK, "sim", "meshes")}"'))
    d = mujoco.MjData(m)
    cq = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "cube_free")]
    for step in ("close the fingers", "carry", "open the fingers"):
        f = min(frames, key=lambda f: abs(f["t"] - names[step] - 0.45))
        for a, v in zip(G.qadr(m), f["q"]):
            d.qpos[a] = v
        G.mirror_fingers(m, d)
        d.qpos[cq:cq + 7] = f["cube"]
        mujoco.mj_forward(m, d)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0.10, 0, 0.09]
        cam.distance, cam.azimuth, cam.elevation = 0.6, 215, -18
        with mujoco.Renderer(m, 400, 400) as ren:
            ren.update_scene(d, cam)
            shots.append(ren.render().copy())
    Image.fromarray(np.hstack(shots)).save(os.path.join(HERE, "cube.png"))
    print("saved cube.png")
    sys.exit()

need = lambda mu: G.CUBE_G/1000*9.81/2/mu
print("friction  squeeze  speed   needs     grip it gets   lifted    slipped   landed      verdict")
for mu, squeeze, speed in ((0.35, 3, 1.0), (0.35, 5, 1.0), (0.35, 1, 1.0), (0.08, 3, 1.0), (0.06, 3, 1.0), (0.04, 3, 1.0), (0.04, 6, 1.0),
                           (0.35, 3, 1.6), (0.35, 3, 2.5)):
    G.SQUEEZE_DEG = float(squeeze)
    r, *_ = G.run(mu, speed, record=False)
    grip = r["grip_force_per_pad_N_while_carried"]
    print(f"  {mu:4}     {squeeze} deg   x{speed}   {need(mu):5.2f} N   {grip['mean']:5.2f} N        {r['cube_lifted_mm']:5.1f} mm  "
          f"{r['cube_slip_in_gripper_mm']:6.2f} mm  {r['cube_final_error_mm']:5.1f} mm off  {'ok' if r['ok'] else 'FAILED'}")
