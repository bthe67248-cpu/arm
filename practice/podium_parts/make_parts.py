"""Printable podium and trophies, the same sizes as the simulation. Writes STL files next to this file.

    C:/dev/arm_venv/Scripts/python.exe make_parts.py
"""
import os

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
STEP = {2: 16.0, 1: 24.0, 3: 8.0}          # heights, in the order they stand from the arm's left to its right
W, D = 46.0, 44.0                          # each step: across, deep
FOOT, FOOT_H, BODY, TALL = 30.0, 5.0, 24.0, 30.0

podium = None
for k, (rank, h) in enumerate(STEP.items()):
    s = cq.Workplane("XY").box(D, W, h, centered=(True, True, False)).translate((0, (1 - k)*W, 0))
    s = s.faces(">X").workplane(centerOption="CenterOfBoundBox").text(str(rank), min(h*0.75, 13), -0.8, kind="bold")   # the number, cut into the front
    podium = s if podium is None else podium.union(s)

trophy = (cq.Workplane("XY").box(FOOT, FOOT, FOOT_H, centered=(True, True, False)).edges("|Z").fillet(2)
          .faces(">Z").workplane().rect(BODY, BODY).extrude(TALL - FOOT_H))
trophy = trophy.faces(">Z").workplane().hole(17, 4)                                          # a shallow cup on top
parts = {"podium": podium}
for rank, name in ((1, "gold"), (2, "silver"), (3, "bronze")):
    parts[f"trophy_{rank}_{name}"] = trophy.faces("<Y").workplane(centerOption="CenterOfBoundBox").center(0, 2).text(str(rank), 13, -0.6, kind="bold")
for name, p in parts.items():
    v = p.val()
    b = v.BoundingBox()
    cq.exporters.export(p, os.path.join(HERE, name + ".stl"), tolerance=0.02, angularTolerance=0.15)
    print(f"{name:18} {b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f} mm, {v.Volume()/1000:.1f} cm3, about {v.Volume()*1.24e-3:.0f} g solid, "
          f"one piece: {len(p.solids().vals()) == 1}")
