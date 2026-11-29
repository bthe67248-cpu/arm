"""calibrate_camera.py - find a camera's intrinsics from checkerboard photos.

Print a checkerboard, measure one square, take 15-25 photos at different angles
and distances (fill the corners of the frame too). Board of 9 x 7 SQUARES has
8 x 6 INNER corners, and the inner corners are what you pass in.
Usage: python calibrate_camera.py "calib/*.jpg"
"""
import glob
import sys
import numpy as np
import cv2

PATTERN = (8, 6)          # inner corners per row, per column
SQUARE_M = 0.020          # measured square size in metres


def calibrate(paths):
    objp = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:PATTERN[0], 0:PATTERN[1]].T.reshape(-1, 2) * SQUARE_M
    obj_pts, img_pts, size = [], [], None
    for path in paths:
        gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        size = gray.shape[::-1]
        found, corners = cv2.findChessboardCorners(gray, PATTERN)
        if not found:
            print("no board in", path)
            continue
        corners = cv2.cornerSubPix(
            gray, corners, (5, 5), (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
        obj_pts.append(objp)
        img_pts.append(corners)
    rms, K, dist, _, _ = cv2.calibrateCamera(obj_pts, img_pts, size, None, None)
    return rms, K, dist, len(obj_pts)


if __name__ == "__main__":
    rms, K, dist, n = calibrate(sorted(glob.glob(sys.argv[1])))
    print(f"used {n} images, reprojection error {rms:.3f} px (under ~0.5 is good)")
    print("K =\n", K.round(2), "\ndistortion =", dist.ravel().round(4))
    np.savez("camera_calib.npz", K=K, dist=dist)
