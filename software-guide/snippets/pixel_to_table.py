"""pixel_to_table.py - turn a camera pixel into a point on the table.

Everything you pick up sits on the table plane, so one homography (a 3x3 matrix)
maps pixels to table x, y. Calibrate it by touching the gripper tip to 4+ spots
and noting where the camera sees the tip each time.
"""
import numpy as np
import cv2

# Where the camera saw the tip (u, v) ...
pixels = np.array([[52, 40], [190, 38], [196, 180], [48, 186], [120, 110]], np.float32)
# ... and where FK says the tip was, in the arm's base frame (x, y metres).
table = np.array([[0.30, 0.10], [0.30, -0.10], [0.15, -0.10], [0.15, 0.10],
                  [0.225, 0.0]], np.float32)

H, inliers = cv2.findHomography(pixels, table, cv2.RANSAC, 0.01)


def pixel_to_table(u, v, H=H):
    p = H @ np.array([u, v, 1.0])
    return p[:2] / p[2]          # divide by the third coordinate: that's the "projective" part


if __name__ == "__main__":
    for (u, v), xy in zip(pixels, table):
        print((int(u), int(v)), "->", pixel_to_table(u, v).round(3), "expected", xy)
