"""Lesson 3: your first CAD part, the round plate that screws to a servo horn (part B of Duet's fit coupon)."""
import math
import os

import cadquery as cq

PLATE_R = 12.0       # plate radius, mm
PLATE_T = 4.0        # plate thickness
PCD_R = 6.0          # the screws sit on a circle of this radius
SCREW_D = 2.4        # M2 clearance hole
HEAD_D = 4.2         # counterbore for the screw head
HEAD_DEPTH = 1.0
CENTER_D = 7.0       # room for the horn's own screw

# a disc, with the middle hole cut out
part = cq.Workplane("XY").circle(PLATE_R).extrude(PLATE_T)
part = part.faces(">Z").workplane().hole(CENTER_D)

# four screw holes on a circle, each with a counterbore from the top
part = (part.faces(">Z").workplane()
        .polarArray(PCD_R, 0, 360, 4)
        .cboreHole(SCREW_D, HEAD_D, HEAD_DEPTH))

if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    cq.exporters.export(part, os.path.join(here, "my_horn_plate.stl"), tolerance=0.02, angularTolerance=0.15)
    print(f"volume {part.val().Volume():.1f} mm3")
    b = part.val().BoundingBox()
    print(f"size {b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f} mm")
    print("saved my_horn_plate.stl")
