import cv2
import numpy as np
import os
from config import ARUCO_DICT, WORLD_CORNERS, HOMOGRAPHY_FILE, INTRINSICS_FILE

REQUIRED_IDS = {0, 1, 2, 3, 4}
MIN_MARKERS = 4


def load_intrinsics():
    data = np.load(INTRINSICS_FILE)
    return data["K"], data["dist"]


def detect_markers(frame, K, dist):
    undistorted = cv2.undistort(frame, K, dist)
    gray = cv2.cvtColor(undistorted, cv2.COLOR_BGR2GRAY)

    detector_params = cv2.aruco.DetectorParameters()
    detector = cv2.aruco.ArucoDetector(ARUCO_DICT, detector_params)
    corners, ids, _ = detector.detectMarkers(gray)

    detected = {}
    if ids is not None:
        for i, mid in enumerate(ids.flatten()):
            if mid in WORLD_CORNERS:
                detected[int(mid)] = corners[i].reshape(4, 2)

    return detected, undistorted


def compute_homography(detected_markers):
    image_pts, world_pts = [], []

    for mid, img_corners in detected_markers.items():
        wld_corners = WORLD_CORNERS[mid]
        for img_pt, wld_pt in zip(img_corners, wld_corners):
            image_pts.append(img_pt)
            world_pts.append(wld_pt)

    image_pts = np.array(image_pts, dtype=np.float32)
    world_pts = np.array(world_pts, dtype=np.float32)

    H, mask = cv2.findHomography(image_pts, world_pts, cv2.RANSAC,
                                  ransacReprojThreshold=3.0)
    inliers = int(mask.sum()) if mask is not None else 0
    print(f"Homography: {len(image_pts)} point pairs, {inliers} RANSAC inliers")
    return H


def calibrate_session(frame, K, dist):
    detected, undistorted = detect_markers(frame, K, dist)

    if len(detected) < MIN_MARKERS:
        missing = REQUIRED_IDS - set(detected.keys())
        print(f"ERROR: Only {len(detected)} markers detected. Missing IDs: {missing}")
        print("Check lighting, marker flatness, and camera field of view.")
        return None, undistorted

    H = compute_homography(detected)
    os.makedirs(os.path.dirname(HOMOGRAPHY_FILE), exist_ok=True)
    np.savez(HOMOGRAPHY_FILE, H=H)
    print(f"Saved → {HOMOGRAPHY_FILE}")
    return H, undistorted


def load_homography():
    data = np.load(HOMOGRAPHY_FILE)
    return data["H"]


if __name__ == "__main__":
    K, dist = load_intrinsics()

    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    ret, frame = cap.read()
    cap.release()

    if ret:
        H, _ = calibrate_session(frame, K, dist)
        if H is not None:
            print("Session calibration successful.")
        else:
            print("Session calibration failed — check markers and lighting.")
    else:
        print("Failed to capture frame from camera.")
