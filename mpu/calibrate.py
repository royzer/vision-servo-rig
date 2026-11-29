from pathlib import Path

import cv2
import numpy as np

### Configuration parameters
CAMERA_INDEX = 0
FRAME_WIDTH = 1280
FRAME_HEIGHT = 960
FRAME_RATE = 30

# Number of corners. Ther are (10, 7) squares in the calibration checkboard.
BOARD_SIZE = (9, 6)
SQUARE_SIZE_MM = 25.0
MIN_IMAGES = 15
OUTPUT_FILE = Path(__file__).with_name("camera_calibration.npz")


def main():
    ### Initializations
    # Prepare inputs needed for cv2.calibrateCameraExtended
    object_points = np.zeros((BOARD_SIZE[0] * BOARD_SIZE[1], 3), dtype=np.float32)
    object_points[:, :2] = np.mgrid[0 : BOARD_SIZE[0], 0 : BOARD_SIZE[1]].T.reshape(
        -1, 2
    )
    object_points *= SQUARE_SIZE_MM
    object_points_list = []
    image_points_list = []
    
    ### Start video capture
    cap = cv2.VideoCapture(CAMERA_INDEX)
    image_size = (FRAME_WIDTH, FRAME_HEIGHT)

    ### Capture calibration images based on key presses
    try:
        if not cap.isOpened():
            raise RuntimeError("Unable to open camera")

        cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, FRAME_RATE)

        print("SPACE: Capture calibration image")
        print("U: Undo last capture")
        print("Q: Finish calibration")
        print("X: Cancel calibration")

        while True:
            success, frame = cap.read()

            if not success:
                raise RuntimeError("Camera could not be opened")

            if frame.shape[:2] != (FRAME_HEIGHT, FRAME_WIDTH):
                raise RuntimeError("Unexpected camera resolution")

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, corners = cv2.findChessboardCornersSB(gray, BOARD_SIZE)

            if found:
                cv2.drawChessboardCorners(frame, BOARD_SIZE, corners, found)

            status = "Checkerboard detected" if found else "Checkerboard not detected"

            cv2.putText(
                frame,
                status,
                (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 0) if found else (0, 0, 255),
                2,
            )

            cv2.putText(
                frame,
                f"Captured: {len(image_points_list)}",
                (20, 70),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 0),
                2,
            )

            cv2.imshow("Camera Calibration", frame)

            key = cv2.waitKey(1) & 0xFF

            if key == ord(" ") and found:
                # Capture the calibration image
                object_points_list.append(object_points.copy())
                image_points_list.append(corners.copy())
                print(f"Captured image {len(image_points_list)}")

            elif key == ord("u"):
                # Discard last colleced image
                if image_points_list:
                    image_points_list.pop()
                    object_points_list.pop()
                    print("Last capture undone")

            elif key == ord("q"):
                # Complete calibration successfully
                if len(image_points_list) >= MIN_IMAGES:
                    break
                print(
                    f"Capture at least {MIN_IMAGES} images before quitting. Press X to cancel calibration."
                )

            if key == ord("x"):
                # Cancel calibration and quit
                print("Calibration cancelled. camera_calibration.npz not saved.")
                return

    finally:
        cap.release()
        cv2.destroyAllWindows()

    ### Run calibration using collected images
    (
        rms,
        K,
        distortion,
        rvecs,
        tvecs,
        std_intrinsics,
        std_extrinsics,
        per_view_errors,
    ) = cv2.calibrateCameraExtended(
        object_points_list, image_points_list, image_size, None, None
    )

    ### Save the calibration data in .npz file
    np.savez(
        OUTPUT_FILE,
        camera_matrix=K,
        dist_coeffs=distortion,
        image_size=np.array(image_size),
        rms_error=rms,
    )

    ### Print calibration results
    print("\nCamera intrinsic matrix:")
    print(K)

    print("\nDistortion coefficients:")
    print(distortion)

    print(f"\nfx: {K[0, 0]:.4f} px")
    print(f"fy: {K[1, 1]:.4f} px")
    print(f"cx: {K[0, 2]:.4f} px")
    print(f"cy: {K[1, 2]:.4f} px")

    # Make sure that the RMS error stays below 1px
    print(f"\nRMS reprojection error: {rms:.4f} px")
    print("\nPer-image reprojection errors:")

    for i, error in enumerate(per_view_errors.ravel()):
        print(f"Image {i + 1:02d}: {error:.4f} px")


if __name__ == "__main__":
    main()
