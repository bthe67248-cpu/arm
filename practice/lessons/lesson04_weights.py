"""Lesson 4: work out what a printed part weighs, then check Duet's whole weight list."""
import json

from base import *
import trimesh
import mass as MS

DENSITY = 1.24e-3        # PLA, grams per mm3
WALL = 1.2               # 3 walls x 0.4 mm
SKIN = 0.8               # 4 layers x 0.2 mm, top and bottom


def weigh(mesh, infill):
    """mesh = a part lying as it prints. Walls and skins are solid, the rest is partly filled."""
    flat = abs(mesh.face_normals[:, 2]) > 0.7                  # which triangles face up or down
    shell = (mesh.area_faces[flat]*SKIN).sum() + (mesh.area_faces[~flat]*WALL).sum()
    solid = min(shell, mesh.volume)
    return DENSITY*(solid + infill*(mesh.volume - solid))


if __name__ == "__main__":
    if os.path.exists(os.path.join(HERE, "my_weigh.py")):
        from my_weigh import weigh
        print("using YOUR weigh() from my_weigh.py\n")
    info = json.load(open(os.path.join(WORK, "out", "parts_info.json")))
    print(f"{'part':22} {'solid cm3':>9} {'30 %':>7} {'50 %':>7}   Duet says")
    worst = 0
    for name, d in info.items():
        mesh = trimesh.load(os.path.join(WORK, "out", "stl", name + ".stl"))
        f = MS.SOLID_PARTS.get(name)
        g30, g50 = weigh(mesh, f or 0.3), weigh(mesh, f or 0.5)
        worst = max(worst, abs(g30 - d["est_mass_g_30pct"]), abs(g50 - d["est_mass_g_50pct"]))
        print(f"{name:22} {mesh.volume/1000:9.2f} {g30:7.1f} {g50:7.1f}   {d['est_mass_g_30pct']} / {d['est_mass_g_50pct']}")
    print(f"biggest difference from Duet: {worst:.2f} g")

    # a box you can do by hand: 40 x 20 x 10 mm at 50 %
    box = trimesh.creation.box((40, 20, 10))
    print(f"\na 40 x 20 x 10 box at 50 %: {weigh(box, 0.5):.2f} g")

    masses = json.load(open(os.path.join(WORK, "sim", "link_masses.json")))["infill_50"]
    print("\nweight of everything that moves (printed parts, servos, screws, wires):")
    for link in ("yaw", "upper", "fore", "wrist", "roll", "jaw", "jaw2"):
        print(f"  {link:6} {masses[link]['mass_g']:7.1f} g, center of mass {masses[link]['com_mm']} mm from its joint")
    print(f"  moving arm {masses['moving_arm_g']} g, everything {masses['total_g']} g")
