"""
Interactive chessboard camera calibration tool.

Recommended defaults for this project:
- 8x6 inner corners
- 640x480 capture
- save 15-20 good views
"""

import os
from datetime import datetime
from typing import Optional, Tuple

import cv2
import numpy as np


DEFAULT_BOARD_SIZE = (7, 5)
DEFAULT_SQUARE_SIZE_M = 0.019
DEFAULT_CAMERA_ID = 0
DEFAULT_WIDTH = 640
DEFAULT_HEIGHT = 480
MIN_IMAGES_FOR_CALIBRATION = 5
TARGET_IMAGE_COUNT = 20


class CameraCalibrator:
    def __init__(
        self,
        board_size: Tuple[int, int] = DEFAULT_BOARD_SIZE,
        square_size: float = DEFAULT_SQUARE_SIZE_M,
        calibration_dir: str = "calibration_images",
    ) -> None:
        self.board_size = board_size
        self.square_size = square_size
        self.criteria = (
            cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
            30,
            0.001,
        )

        self.objp = np.zeros((board_size[0] * board_size[1], 3), np.float32)
        self.objp[:, :2] = (
            np.mgrid[0 : board_size[0], 0 : board_size[1]].T.reshape(-1, 2) * square_size
        )

        self.objpoints = []
        self.imgpoints = []
        self.calibration_dir = calibration_dir
        os.makedirs(self.calibration_dir, exist_ok=True)

    def find_corners(self, image: np.ndarray) -> Tuple[bool, Optional[np.ndarray]]:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        found = False
        corners = None

        # Prefer the newer SB detector when available; it is much more robust
        # for printed boards, mild blur, and perspective changes.
        if hasattr(cv2, "findChessboardCornersSB"):
            sb_flags = 0
            if hasattr(cv2, "CALIB_CB_NORMALIZE_IMAGE"):
                sb_flags |= cv2.CALIB_CB_NORMALIZE_IMAGE
            if hasattr(cv2, "CALIB_CB_EXHAUSTIVE"):
                sb_flags |= cv2.CALIB_CB_EXHAUSTIVE
            found, corners = cv2.findChessboardCornersSB(gray, self.board_size, sb_flags)
            if found and corners is not None:
                return True, corners.astype(np.float32)

        classic_flags = 0
        if hasattr(cv2, "CALIB_CB_ADAPTIVE_THRESH"):
            classic_flags |= cv2.CALIB_CB_ADAPTIVE_THRESH
        if hasattr(cv2, "CALIB_CB_NORMALIZE_IMAGE"):
            classic_flags |= cv2.CALIB_CB_NORMALIZE_IMAGE
        if hasattr(cv2, "CALIB_CB_FILTER_QUADS"):
            classic_flags |= cv2.CALIB_CB_FILTER_QUADS

        found, corners = cv2.findChessboardCorners(gray, self.board_size, classic_flags)
        if not found or corners is None:
            return False, None

        refined_corners = cv2.cornerSubPix(
            gray,
            corners,
            (11, 11),
            (-1, -1),
            self.criteria,
        )
        return True, refined_corners

    def add_calibration_image(self, image: np.ndarray, corners: np.ndarray) -> None:
        self.objpoints.append(self.objp.copy())
        self.imgpoints.append(corners)

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        filename = os.path.join(self.calibration_dir, f"calib_{timestamp}.jpg")
        cv2.imwrite(filename, image)
        print("Saved calibration frame:", filename)

    def calibrate(
        self, image_size: Tuple[int, int]
    ) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], Optional[float]]:
        if len(self.objpoints) < MIN_IMAGES_FOR_CALIBRATION:
            print(
                "Not enough calibration images. Need at least {}.".format(
                    MIN_IMAGES_FOR_CALIBRATION
                )
            )
            return None, None, None

        _, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
            self.objpoints,
            self.imgpoints,
            image_size,
            None,
            None,
        )

        mean_error = 0.0
        for idx in range(len(self.objpoints)):
            projected_points, _ = cv2.projectPoints(
                self.objpoints[idx],
                rvecs[idx],
                tvecs[idx],
                camera_matrix,
                dist_coeffs,
            )
            error = (
                cv2.norm(self.imgpoints[idx], projected_points, cv2.NORM_L2)
                / len(projected_points)
            )
            mean_error += error

        mean_error /= len(self.objpoints)
        return camera_matrix, dist_coeffs.reshape(-1), mean_error


def print_config_snippet(camera_matrix: np.ndarray, dist_coeffs: np.ndarray) -> None:
    k1 = float(dist_coeffs[0]) if len(dist_coeffs) > 0 else 0.0
    k2 = float(dist_coeffs[1]) if len(dist_coeffs) > 1 else 0.0
    p1 = float(dist_coeffs[2]) if len(dist_coeffs) > 2 else 0.0
    p2 = float(dist_coeffs[3]) if len(dist_coeffs) > 3 else 0.0
    k3 = float(dist_coeffs[4]) if len(dist_coeffs) > 4 else 0.0

    print("\nPaste these values into config.yaml:")
    print("camera_fx: {:.6f}".format(float(camera_matrix[0, 0])))
    print("camera_fy: {:.6f}".format(float(camera_matrix[1, 1])))
    print("camera_cx: {:.6f}".format(float(camera_matrix[0, 2])))
    print("camera_cy: {:.6f}".format(float(camera_matrix[1, 2])))
    print("camera_k1: {:.8f}".format(k1))
    print("camera_k2: {:.8f}".format(k2))
    print("camera_p1: {:.8f}".format(p1))
    print("camera_p2: {:.8f}".format(p2))
    print("camera_k3: {:.8f}".format(k3))


def main() -> None:
    calibrator = CameraCalibrator(
        board_size=DEFAULT_BOARD_SIZE,
        square_size=DEFAULT_SQUARE_SIZE_M,
    )

    cap = cv2.VideoCapture(DEFAULT_CAMERA_ID)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, DEFAULT_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, DEFAULT_HEIGHT)

    if not cap.isOpened():
        print("Failed to open camera {}".format(DEFAULT_CAMERA_ID))
        return

    print("\nCamera calibration tool")
    print(
        "Board: {}x{} inner corners, square size {:.3f} m".format(
            DEFAULT_BOARD_SIZE[0],
            DEFAULT_BOARD_SIZE[1],
            DEFAULT_SQUARE_SIZE_M,
        )
    )
    print(
        "Important: board_size means INNER corners, not number of black/white squares."
    )
    print(
        "Requested resolution: {}x{}".format(
            DEFAULT_WIDTH,
            DEFAULT_HEIGHT,
        )
    )
    print(
        "Driver reported resolution: {}x{}".format(
            int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
            int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
        )
    )
    print("Press SPACE to save a valid frame, press q to finish.\n")

    last_frame = None

    while True:
        ok, frame = cap.read()
        if not ok:
            print("Failed to read a frame from the camera.")
            break

        last_frame = frame
        found, corners = calibrator.find_corners(frame)

        if found:
            cv2.drawChessboardCorners(frame, calibrator.board_size, corners, found)

        frame_size_text = "Frame: {}x{}".format(frame.shape[1], frame.shape[0])
        saved_text = "Saved: {}/{}".format(len(calibrator.objpoints), TARGET_IMAGE_COUNT)
        help_text = "SPACE: save   q: finish"
        board_text = "Board inner corners: {}x{}".format(
            calibrator.board_size[0], calibrator.board_size[1]
        )
        detect_text = "Chessboard: detected" if found else "Chessboard: not detected"

        cv2.putText(
            frame,
            frame_size_text,
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2,
        )
        cv2.putText(
            frame,
            saved_text,
            (10, 60),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2,
        )
        cv2.putText(
            frame,
            board_text,
            (10, 90),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 255),
            2,
        )
        cv2.putText(
            frame,
            detect_text,
            (10, 120),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0) if found else (0, 0, 255),
            2,
        )
        cv2.putText(
            frame,
            help_text,
            (10, frame.shape[0] - 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2,
        )

        cv2.imshow("Camera Calibration", frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord(" "):
            if found:
                calibrator.add_calibration_image(frame.copy(), corners)
                if len(calibrator.objpoints) >= TARGET_IMAGE_COUNT:
                    print(
                        "You already have {} frames. You can press q to calibrate now.".format(
                            TARGET_IMAGE_COUNT
                        )
                    )
            else:
                print("No complete chessboard detected. Adjust the board and try again.")
        elif key == ord("q"):
            break

    if last_frame is not None and len(calibrator.objpoints) >= MIN_IMAGES_FOR_CALIBRATION:
        print("\nRunning calibration...")
        camera_matrix, dist_coeffs, reprojection_error = calibrator.calibrate(
            (last_frame.shape[1], last_frame.shape[0])
        )

        if camera_matrix is not None and dist_coeffs is not None:
            np.savez(
                "camera_params.npz",
                camera_matrix=camera_matrix,
                dist_coeffs=dist_coeffs,
                reprojection_error=reprojection_error,
            )

            print("\nCalibration completed.")
            print("Reprojection error: {:.6f} px".format(reprojection_error))
            print("\nCamera matrix:")
            print(camera_matrix)
            print("\nDistortion coefficients:")
            print(dist_coeffs)
            print("\nSaved camera parameters to camera_params.npz")
            print_config_snippet(camera_matrix, dist_coeffs)
    else:
        print(
            "\nCalibration skipped. Need at least {} valid saved frames.".format(
                MIN_IMAGES_FOR_CALIBRATION
            )
        )

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
