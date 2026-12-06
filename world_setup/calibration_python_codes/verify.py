import cv2
import numpy as np
from camera import CalibratedCamera
from config import MARKER_CENTRES

TEST_POINTS = []


def verify():
    cam = CalibratedCamera()

    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    ret, frame = cap.read()
    cap.release()

    if not ret:
        print("Failed to capture frame from camera.")
        return

    undistorted = cam.process_frame(frame)

    if TEST_POINTS:
        print(f"\n{'Pixel':<18} {'Expected (m)':>20} {'Got (m)':>20} {'Error (cm)':>12}")
        print("-" * 72)
        for (u, v), (ex, ey) in TEST_POINTS:
            gx, gy = cam.pixel_to_world(u, v)
            err_cm = np.sqrt((gx - ex)**2 + (gy - ey)**2) * 100
            status = "OK" if err_cm < 2.0 else "WARN"
            print(f"({u:4d},{v:4d})  ({ex:.3f}, {ey:.3f})  ({gx:.3f}, {gy:.3f})  {err_cm:6.1f} cm  [{status}]")
    else:
        print("No TEST_POINTS defined. Add measured pixel↔world pairs to verify accuracy.")

    for mid, (cx, cy) in MARKER_CENTRES.items():
        u, v = cam.world_to_pixel(cx, cy)
        cv2.circle(undistorted, (u, v), 12, (0, 255, 0), 2)
        cv2.putText(undistorted, f"ID{mid} ({cx:.2f},{cy:.2f})",
                    (u + 14, v + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

    corners_world = [(0.0, 0.0), (2.743, 0.0), (2.743, 2.134), (0.0, 2.134)]
    corners_px = [cam.world_to_pixel(x, y) for x, y in corners_world]
    for i in range(4):
        cv2.line(undistorted, corners_px[i], corners_px[(i + 1) % 4], (255, 100, 0), 2)

    cv2.imshow("Verification — green = expected marker centres, blue = arena boundary", undistorted)
    print("\nPress any key to close.")
    cv2.waitKey(0)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    verify()
