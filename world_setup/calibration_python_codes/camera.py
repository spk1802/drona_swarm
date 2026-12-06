import cv2
import numpy as np
from session_calibration import load_intrinsics, calibrate_session, load_homography


class CalibratedCamera:

    def __init__(self, recalibrate_every_n_frames=None):
        self.K, self.dist = load_intrinsics()
        self.H = load_homography()
        self.recalibrate_every = recalibrate_every_n_frames
        self.frame_count = 0

    def process_frame(self, frame):
        if (self.recalibrate_every is not None and
                self.frame_count % self.recalibrate_every == 0):
            new_H, undistorted = calibrate_session(frame, self.K, self.dist)
            if new_H is not None:
                self.H = new_H
        else:
            undistorted = cv2.undistort(frame, self.K, self.dist)

        self.frame_count += 1
        return undistorted

    def pixel_to_world(self, u, v):
        pt = np.array([[[u, v]]], dtype=np.float32)
        world = cv2.perspectiveTransform(pt, self.H)
        return float(world[0][0][0]), float(world[0][0][1])

    def pixels_to_world_batch(self, points):
        pts = points.reshape(-1, 1, 2).astype(np.float32)
        world = cv2.perspectiveTransform(pts, self.H)
        return world.reshape(-1, 2)

    def world_to_pixel(self, X, Y):
        H_inv = np.linalg.inv(self.H)
        pt = np.array([[[X, Y]]], dtype=np.float32)
        px = cv2.perspectiveTransform(pt, H_inv)
        return int(px[0][0][0]), int(px[0][0][1])


if __name__ == "__main__":
    cam = CalibratedCamera(recalibrate_every_n_frames=30)
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)

    print("Running live feed. Press Q to quit.")

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        undistorted = cam.process_frame(frame)

        h, w = undistorted.shape[:2]
        X, Y = cam.pixel_to_world(w // 2, h // 2)

        cv2.putText(undistorted, f"Centre pixel -> ({X:.2f} m, {Y:.2f} m)",
                    (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.circle(undistorted, (w // 2, h // 2), 6, (0, 255, 0), -1)

        cv2.imshow("Calibrated Live Feed", undistorted)
        if cv2.waitKey(1) == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()
