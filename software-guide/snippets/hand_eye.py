"""hand_eye.py - where is the camera in the arm's base frame? (eye-to-hand)

Stick an ArUco marker on the gripper. For each of 10-20 varied arm poses record
  T_base_grip  : gripper pose from your FK, 4x4
  T_cam_marker : marker pose seen by the camera (solvePnP on the marker corners)
OpenCV's solver is written for a camera ON the gripper. For a FIXED camera, feed it
the inverse robot poses (base seen from the gripper) and it returns T_base_cam.
"""
import numpy as np
import cv2


def invert(T):
    R, t = T[:3, :3], T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def calibrate_eye_to_hand(T_base_grip_list, T_cam_marker_list):
    T_grip_base = [invert(T) for T in T_base_grip_list]          # the inversion trick
    R, t = cv2.calibrateHandEye(
        [T[:3, :3] for T in T_grip_base], [T[:3, 3] for T in T_grip_base],
        [T[:3, :3] for T in T_cam_marker_list], [T[:3, 3] for T in T_cam_marker_list],
        method=cv2.CALIB_HAND_EYE_TSAI)
    T_base_cam = np.eye(4)
    T_base_cam[:3, :3], T_base_cam[:3, 3] = R, t.ravel()
    return T_base_cam


def marker_pose(gray, K, dist, marker_len_m=0.03):
    """T_cam_marker for the first DICT_4X4_50 marker in the image, or None."""
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
                                  cv2.aruco.DetectorParameters())
    corners, ids, _ = det.detectMarkers(gray)
    if ids is None:
        return None
    h = marker_len_m / 2               # corner order: top-left, top-right, bottom-right, bottom-left
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, rvec, tvec = cv2.solvePnP(obj, corners[0][0], K, dist,
                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rvec)[0]
    T[:3, 3] = tvec.ravel()
    return T
