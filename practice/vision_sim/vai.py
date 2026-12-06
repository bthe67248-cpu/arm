"""The Grove Vision AI V2 picture, in one place. The board sends 640 x 480 pictures (the OV5647's whole 4:3 view, binned),
and its boxes are in the same pixels.

The view angles are the OV5647's published full-frame figures (53.5 x 41.4 degrees). Measure yours (lesson 16) and change VAI_FOVY.
K is how much bigger this picture is than the old 240 x 240 one. Pixel noise and the smallest box the board reports grow with it."""
import math

VAI_W, VAI_H = 640, 480                    # pixels
VAI_FOVY = 41.4                            # degrees, vertical (the 480 side); the 640 side then sees about 53.5
F = VAI_H/2/math.tan(math.radians(VAI_FOVY/2))   # pixels per unit of (sideways / distance), the same both ways
CX, CY = VAI_W/2, VAI_H/2
K = VAI_H/240                              # 2.0


def box_obs(b):
    """The four picture numbers a policy sees, from a box [x1, y1, x2, y2] (numpy or torch, last axis = the box).
    -1..1 across the picture for the centre, 0..2 for the size, as before."""
    return ((b[..., 0] + b[..., 2])/VAI_W - 1, (b[..., 1] + b[..., 3])/VAI_H - 1, (b[..., 2] - b[..., 0])/CX, (b[..., 3] - b[..., 1])/CY)
