"""The v4 arm as a MuJoCo model for the vision practice (practice/vision_sim): same names as v3's sim/arm.xml, so the
cameras, pads, payload, tcp and joints are found the same way.

base, yaw, upper, fore, wrist: from the v4 CAD (cad_v4/out/stl_link, masses as in sim_v4.py, 50 % infill).
roll, jaw, jaw2 (the gripper, its pads, the wrist camera, the payload point): copied unchanged from sim/arm.xml, because
v4 keeps v3's gripper. The A010 camera line is copied as well: v4 keeps v3's mast.
Direct drive: no pinion body, no shoulder gear. Two motors on the shoulder and two on the elbow.

    python cad_v4/vision_model.py          writes cad_v4/out/vision/arm.xml and its meshes
"""
import os, re, shutil, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np, trimesh, mujoco
import sim_v4 as SV
import v4
import build_model as BM

S = 0.001
V3 = os.path.join(HERE, '..', 'sim')
OUT = os.path.join(HERE, 'out', 'vision'); MESHD = os.path.join(OUT, 'meshes')


def subtree(xml, name):
    i = xml.index(f'<body name="{name}" ')
    depth, k = 0, i
    for mt in re.finditer(r'<body\b|</body>', xml[i:]):
        depth += 1 if mt.group(0) == '<body' else -1
        if depth == 0:
            return xml[i:i + mt.end()]
    raise ValueError(name)


def build():
    os.makedirs(MESHD, exist_ok=True)
    v3 = open(os.path.join(V3, 'arm.xml')).read()
    roll = subtree(v3, 'roll')
    need = set(re.findall(r'mesh="([^"]+)"', roll))
    assets = []
    for mname in sorted(need):
        line = re.search(rf'<mesh name="{mname}" file="([^"]+)"/>', v3)
        shutil.copy(os.path.join(V3, 'meshes', line.group(1)), os.path.join(MESHD, 'v3_' + line.group(1)))
        assets.append(f'<mesh name="{mname}" file="v3_{line.group(1)}"/>')
    a010 = re.search(r'<camera name="a010"[^>]*/>', v3).group(0)

    comps = SV.components(0.5)
    inert = {l: BM.combine(comps[l]) for l in v4.LINKS}
    groups = {}
    for n, (link, kind) in SV.LINKS_KIND.items():
        if link not in ('roll', 'jaw', 'jaw2'):
            groups.setdefault((link, kind), []).append(SV.MESH[n])
    rgba = {'part': '0.93 0.55 0.16 1', 'servo': '0.15 0.15 0.18 1', 'tube': '0.7 0.72 0.75 1', 'bearing': '0.6 0.6 0.62 1'}
    for (link, kind), ms in groups.items():
        mm = trimesh.util.concatenate(ms); mm.apply_scale(S)
        fn = f'v4_{link}_{kind}.stl'; mm.export(os.path.join(MESHD, fn))
        assets.append(f'<mesh name="v4_{link}_{kind}" file="{fn}"/>')

    def inertial(l):
        M, c, I = inert[l]
        return (f'<inertial pos="{c[0]:.6f} {c[1]:.6f} {c[2]:.6f}" mass="{M:.6f}" '
                f'fullinertia="{I[0,0]:.3e} {I[1,1]:.3e} {I[2,2]:.3e} {I[0,1]:.3e} {I[0,2]:.3e} {I[1,2]:.3e}"/>')

    def geoms(l):
        return ''.join(f'<geom type="mesh" mesh="v4_{l}_{k}" rgba="{rgba[k]}" contype="0" conaffinity="0" group="1" mass="0"/>'
                       for k in rgba if (l, k) in groups)

    def body(l):
        if l == 'roll':
            return [roll]
        o, ax = v4.JOINTS[l]; lo, hi = SV.LIMITS[l]; n = SV.NSERVO[l]
        out = [f'<body name="{l}" pos="{o[0]*S:.5f} {o[1]*S:.5f} {o[2]*S:.5f}">',
               f'<joint name="{SV.JNAME[l]}" type="hinge" axis="{ax[0]} {ax[1]} {ax[2]}" range="{lo} {hi}" '
               f'armature="{SV.ARMATURE*max(n,0.15):.5f}" frictionloss="{SV.FRICTION*max(n,0.15):.4f}" damping="0.002"/>', inertial(l), geoms(l)]
        for ch in [c for c in v4.LINKS if v4.PARENT.get(c) == l]:
            out += body(ch)
        out.append('</body>')
        return out
    b = ['<body name="base" pos="0 0 0.0000">' + inertial('base') + geoms('base')] + body('yaw') + ['</body>']
    acts = []
    for l in ('yaw', 'upper', 'fore', 'wrist', 'roll', 'jaw'):
        for sfx in {1: [''], 2: ['_A', '_B']}[SV.NSERVO[l]]:
            acts.append(f'<motor name="{SV.JNAME[l]}{sfx}" joint="{SV.JNAME[l]}" gear="1" ctrllimited="true" ctrlrange="-3 3"/>')
    xml = f'''<mujoco model="arm_v4_beam_vision">
  <compiler angle="degree" meshdir="meshes" autolimits="true"/>
  <option timestep="0.0005" gravity="0 0 -9.81" integrator="implicitfast"/>
  <asset>{''.join(assets)}
    <texture name="grid" type="2d" builtin="checker" rgb1=".85 .84 .8" rgb2=".78 .77 .73" width="300" height="300"/>
    <material name="grid" texture="grid" texrepeat="8 8"/>
  </asset>
  <worldbody>
    <light pos="0.3 -0.5 1.2" dir="-0.2 0.4 -1"/>
    <geom name="table" type="plane" size="1 1 0.01" material="grid" friction="0.6"/>
    {a010}
    {''.join(b)}
  </worldbody>
  <equality>
    <joint name="finger_gears" joint1="j6_gripper_mirror" joint2="j6_gripper" polycoef="0 1 0 0 0" solref="0.002 1"/>
  </equality>
  <actuator>
    {chr(10).join(acts)}
  </actuator>
</mujoco>'''
    path = os.path.join(OUT, 'arm.xml')
    open(path, 'w').write(xml)
    m = mujoco.MjModel.from_xml_path(path)
    d = mujoco.MjData(m)
    masses = {}
    for l in v4.LINKS:
        bid = m.body(l).id
        masses[l] = dict(mass_g=round(float(m.body_mass[bid])*1000, 2), com_mm=[round(float(v)*1000, 2) for v in m.body_ipos[bid]])
    import json
    json.dump(dict(infill_50=masses), open(os.path.join(OUT, 'link_masses.json'), 'w'), indent=1)
    print('wrote', path, '| nq', m.nq, 'nu', m.nu, '| masses g', {k: v['mass_g'] for k, v in masses.items()})
    return path


if __name__ == '__main__':
    build()
