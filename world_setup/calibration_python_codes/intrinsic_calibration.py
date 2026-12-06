import cv2
import numpy as np
import glob
import os
from config import INTRINSICS_FILE

PATH_A = {
    "grid": (9, 6),
    "square_mm": 40.0,
    "label": "Path A — handheld (camera not mounted)"
}

PATH_B = {
    "grid": (7, 5),
    "square_mm": 100.0,
    "label": "Path B — large board (camera mounted at 9ft)"
}

MODE = PATH_A


def collect_images(save_dir="calib_imgs", n=40):
    os.makedirs(save_dir, exist_ok=True)
    grid = MODE["grid"]

    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    count = 0

    print(f"\nRunning: {MODE['label']}")
    print(f"Grid: {grid[0]}x{grid[1]} inner corners, {MODE['square_mm']}mm squares")
    print(f"Target: {n} frames. SPACE = save frame, Q = quit\n")

    while count < n:
        ret, frame = cap.read()
        if not ret:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(gray, grid, None)

        display = frame.copy()
        if found:
            cv2.drawChessboardCorners(display, grid, corners, found)
            cv2.putText(display, f"Found — SPACE to capture ({count}/{n})",
                        (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 2)
        else:
            cv2.putText(display, "Board not found — adjust angle/lighting",
                        (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 2)

        cv2.imshow("Intrinsic Calibration", display)
        key = cv2.waitKey(1)

        if key == ord(' ') and found:
            path = f"{save_dir}/frame_{count:03d}.jpg"
            cv2.imwrite(path, frame)
            count += 1
            print(f"Saved {path}")
        elif key == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()
    print(f"\nCaptured {count} frames.")


def run_calibration(image_dir="calib_imgs"):
    grid = MODE["grid"]
    square_m = MODE["square_mm"] / 1000.0

    objp = np.zeros((grid[0] * grid[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:grid[0], 0:grid[1]].T.reshape(-1, 2) * square_m

    objpoints, imgpoints = [], []
    images = glob.glob(f"{image_dir}/*.jpg")
    img_size = None

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    for fname in sorted(images):
        img = cv2.imread(fname)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        img_size = gray.shape[::-1]

        found, corners = cv2.findChessboardCorners(gray, grid, None)
        if found:
            corners_refined = cv2.cornerSubPix(
                gray, corners, (11, 11), (-1, -1), criteria
            )
            objpoints.append(objp)
            imgpoints.append(corners_refined)

    print(f"\nUsing {len(objpoints)} valid frames out of {len(images)} captured")

    if len(objpoints) < 10:
        print("WARNING: Fewer than 10 valid frames — results may be poor. Capture more images.")
        return None, None

    ret, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        objpoints, imgpoints, img_size, None, None
    )

    print(f"RMS reprojection error: {ret:.4f} px")
    if ret > 0.5:
        print("WARNING: RMS > 0.5px — recapture with more varied tilt angles")
    else:
        print("Intrinsic calibration looks good.")

    os.makedirs(os.path.dirname(INTRINSICS_FILE), exist_ok=True)
    np.savez(INTRINSICS_FILE, K=K, dist=dist, rms=ret)
    print(f"Saved → {INTRINSICS_FILE}")
    return K, dist


if __name__ == "__main__":
    collect_images()
    run_calibration()
