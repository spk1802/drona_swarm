import numpy as np
import cv2

ARUCO_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
MARKER_SIZE_M = 0.20


def marker_corners_world(cx, cy, size=MARKER_SIZE_M):
    h = size / 2
    return np.array([
        [cx - h, cy + h],
        [cx + h, cy + h],
        [cx + h, cy - h],
        [cx - h, cy - h],
    ], dtype=np.float32)

MARKER_CENTRES = {
    0: (1.371, 1.067),
    1: (0.10,  0.10),
    2: (2.64,  0.10),
    3: (2.64,  2.03),
    4: (0.10,  2.03),
}

WORLD_CORNERS = {mid: marker_corners_world(*centre)
                 for mid, centre in MARKER_CENTRES.items()}

INTRINSICS_FILE = "calibration/intrinsics.npz"
HOMOGRAPHY_FILE = "calibration/homography.npz"
