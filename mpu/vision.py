import math

import cv2
import numpy as np
from pathlib import Path

import serial
from motor_command_pb2 import MotorCommand, Response

### OpenCV static fields
FRAME_WIDTH = 1280
FRAME_HEIGHT = 960
FRAME_RATE = 30
CAMERA_INDEX = 0
CALIBRATION_FILE = Path(__file__).with_name("camera_calibration.npz")
VAL_COLOR_GREEN = (0, 255, 0)
VAL_COLOR_RED = (0, 0, 255)
VAL_COLOR_BLUE = (255, 0, 0)
VAL_COLOR_MAGENTA = (255, 0, 255)


### Vision tracking related fields
## Motor axle center detection
# Approximate center of Area of interest to find motor axle center
MOTOR_SEARCH_CENTER = (int(FRAME_WIDTH / 2), int((FRAME_HEIGHT + 40) / 2))
MOTOR_SEARCH_HALF = 48
# Black area around motor axle
MOTOR_HSV_LOWER = (0, 0, 0)
MOTOR_HSV_UPPER = (179, 255, 80)

## Arrow detection
# Pink color for the arrow
# ARROW_HSV_LOWER = (135, 35, 155)
ARROW_HSV_LOWER = (125, 35, 155)
ARROW_HSV_UPPER = (175, 255, 255)
ARROW_KERNEL_OPEN = np.ones((5, 5), np.uint8)
ARROW_KERNEL_CLOSE = np.ones((7, 7), np.uint8)

## Ball detection
BALL_HSV_LOWER = (90, 45, 165)
BALL_HSV_UPPER = (125, 255, 255)


### Motor control parameters
## Speed calculation
# Proportional controller
SERVO_GAIN = 8.0
# Deadband (in degrees) to prevent infinite vibration
DEADBAND_DEG = 2.0
# Max speed limit
SPEED_LIMIT = 100.0
# Negate this if the motor travels in the opposite direction
MOTOR_DIRECTION = -1.0

## UART communication with MCU
SERIAL_PORT = "/dev/cu.usbmodem21203"
BAUD_RATE = 115200
RAMP_INTERVAL = 1
RAMP_PERCENTAGE = 10
MAX_PAYLOAD_SIZE = 128


def detect_feature(
    hsv,
    motor_center,
    hsv_lower,
    hsv_upper,
    area_range,
    radius_range,
    circular=False,
):
    mask = cv2.inRange(hsv, hsv_lower, hsv_upper)
    if motor_center is None:
        return None, mask

    # Restrict detection to the rig
    roi = np.zeros(mask.shape, dtype=np.uint8)
    cv2.circle(roi, as_pixel(motor_center), 400, 255, -1)
    mask = cv2.bitwise_and(mask, roi)

    # Remove noise
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, ARROW_KERNEL_OPEN)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, ARROW_KERNEL_CLOSE)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = sorted(contours, key=cv2.contourArea, reverse=True)

    # if not circular:
    #     hsv_copy = hsv.copy()
    #     cv2.drawContours(hsv_copy, contours, -1, VAL_COLOR_BLUE, 2)
    #     cv2.imshow("Arrow mask full HSV", hsv_copy)

    for contour in contours:
        area = cv2.contourArea(contour)

        if not area_range[0] <= area <= area_range[1]:
            continue

        if circular:
            perimeter = cv2.arcLength(contour, True)

            if perimeter <= 0:
                continue

            circularity = (4.0 * math.pi * area) / (perimeter**2)

            if circularity < 0.6:
                continue

            center, _ = cv2.minEnclosingCircle(contour)
            centroid = np.array(center)
        else:
            # Find centroid of the contour using spatial moments
            moments = cv2.moments(contour)
            zero_order = moments["m00"]
            if zero_order == 0:
                continue

            centroid = np.array(
                [moments["m10"] / zero_order, moments["m01"] / zero_order]
            )

        distance = np.linalg.norm(centroid - motor_center)

        if not radius_range[0] <= distance <= radius_range[1]:
            continue

        return centroid, mask

    return None, mask


def detect_arrow(hsv, motor_center):
    return detect_feature(
        hsv,
        motor_center,
        ARROW_HSV_LOWER,
        ARROW_HSV_UPPER,
        area_range=(300, 4000),
        radius_range=(65, 155),
        circular=False,
    )


def detect_ball(hsv, motor_center):
    return detect_feature(
        hsv,
        motor_center,
        BALL_HSV_LOWER,
        BALL_HSV_UPPER,
        area_range=(3000, 22000),
        radius_range=(170, 320),
        circular=True,
    )


def detect_motor(frame):
    gx, gy = MOTOR_SEARCH_CENTER
    h, w = frame.shape[:2]

    # Small region of interest around the motor
    x0 = max(0, gx - MOTOR_SEARCH_HALF)
    y0 = max(0, gy - MOTOR_SEARCH_HALF)
    x1 = min(w, gx + MOTOR_SEARCH_HALF + 1)
    y1 = min(h, gy + MOTOR_SEARCH_HALF + 1)
    roi = frame[y0:y1, x0:x1]

    # BGR to HSV
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

    # Extract the black ring
    mask = cv2.inRange(hsv, MOTOR_HSV_LOWER, MOTOR_HSV_UPPER)

    # Remove noise
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    # Find all contours
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = sorted(contours, key=cv2.contourArea, reverse=True)

    for contour in contours:
        area = cv2.contourArea(contour)
        if not 400 <= area <= 2500:
            continue

        (x, y), radius = cv2.minEnclosingCircle(contour)

        if not 25 <= radius <= 42:
            continue

        # convert RIO coordinates to full frame coordinates
        center = np.array([x + x0, y + y0])

        # Reject detections too far from the expected centre.
        if np.linalg.norm(center - np.array(MOTOR_SEARCH_CENTER)) > 12:
            continue

        return center, radius, mask

    return None, None, mask


def as_pixel(point):
    return tuple(map(int, np.rint(point)))


def compute_angular_error(motor_center, arrow_centroid, ball_centroid, K):
    focal_lengths = np.array([K[0, 0], K[1, 1]])

    a = (arrow_centroid - motor_center) / focal_lengths
    b = (ball_centroid - motor_center) / focal_lengths
    cross = (a[0] * b[1]) - (a[1] * b[0])
    dot = float(np.dot(a, b))
    error = math.atan2(cross, dot)
    return error


def compute_motor_speed(error):
    if error is None:
        return 0.0

    if abs(error) <= math.radians(DEADBAND_DEG):
        return 0.0

    # Proportional controller
    speed = MOTOR_DIRECTION * SERVO_GAIN * error
    speed = np.clip(speed, -SPEED_LIMIT, SPEED_LIMIT)

    return float(speed)


def process_frame(frame, K):
    view = frame.copy()
    speed = 0.0
    is_tracking_successful = False
    text = None
    error = None

    ### Find motor caxle centroid
    motor_center, motor_radius, _ = detect_motor(frame)
    if motor_center is not None:
        # Black area around the motor axle
        cv2.circle(
            view, as_pixel(motor_center), int(round(motor_radius)), VAL_COLOR_GREEN, 2
        )
        # Motor axle center
        cv2.circle(view, as_pixel(motor_center), 5, VAL_COLOR_RED, -1)

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    ### Find arrow centroid
    arrow_centroid, _ = detect_arrow(hsv, motor_center)
    if arrow_centroid is not None:
        cv2.circle(view, as_pixel(arrow_centroid), 5, VAL_COLOR_MAGENTA, -1)

    ### Find ball centroid
    ball_centroid, _ = detect_ball(hsv, motor_center)
    if ball_centroid is not None:
        cv2.circle(view, as_pixel(ball_centroid), 5, VAL_COLOR_BLUE, -1)

    is_tracking_successful = (
        motor_center is not None
        and arrow_centroid is not None
        and ball_centroid is not None
    )

    if is_tracking_successful:
        cv2.line(
            view, as_pixel(motor_center), as_pixel(arrow_centroid), VAL_COLOR_MAGENTA, 3
        )
        cv2.line(
            view, as_pixel(motor_center), as_pixel(ball_centroid), VAL_COLOR_BLUE, 3
        )
        error = compute_angular_error(motor_center, arrow_centroid, ball_centroid, K)
        text = f"Angular error: {math.degrees(error):+.2f} deg"
    else:
        text = "Tracking lost"

    cv2.putText(view, text, (20, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.8, VAL_COLOR_RED, 2)

    speed = compute_motor_speed(error)
    cv2.putText(
        view,
        f"MotorCommand.speed: {speed:+.2f}",
        (20, 70),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        VAL_COLOR_RED,
        2,
    )
    
    return view, speed, is_tracking_successful


def read_exact(port: serial.Serial, size: int) -> bytes:
    data = port.read(size)
    if len(data) != size:
        raise TimeoutError(f"Expected {size} bytes, " f"received {len(data)} bytes")

    return data


def send_motor_command(uart, speed):
    if uart is None:
        return

    command = MotorCommand(
        speed=float(speed), ramp_interval=RAMP_INTERVAL, ramp_percentage=RAMP_PERCENTAGE
    )

    payload = command.SerializeToString()

    if not 0 < len(payload) <= MAX_PAYLOAD_SIZE:
        raise ValueError("Invalid protobuf payload size")

    # One-byte length-prefixed protobuf frame.
    packet = bytes([len(payload)]) + payload

    written = uart.write(packet)

    if written != len(packet):
        raise IOError("Incomplete UART write")

    # Receive response length
    response_length = read_exact(uart, 1)[0]
    if response_length > MAX_PAYLOAD_SIZE:
        raise ValueError("Invalid response length")

    # Receive response payload
    response_payload = read_exact(
        uart,
        response_length,
    )

    # Deserialize response
    response = Response()
    response.ParseFromString(response_payload)

    if not response.success:
        raise IOError("Invalid response received")


def main():
    with np.load(CALIBRATION_FILE) as calibration:
        K = calibration["camera_matrix"]
        distortion = calibration["dist_coeffs"]
        image_size = tuple(calibration["image_size"])

    if image_size != (FRAME_WIDTH, FRAME_HEIGHT):
        raise RuntimeError("Calibration resolution mismatch")

    map1, map2 = cv2.initUndistortRectifyMap(
        K, distortion, None, K, image_size, cv2.CV_16SC2
    )

    cap = cv2.VideoCapture(CAMERA_INDEX)
    armed = False
    uart = serial.Serial(
        port=SERIAL_PORT, baudrate=BAUD_RATE, timeout=1, write_timeout=1
    )

    send_motor_command(uart, 0.0)

    try:
        if not cap.isOpened():
            raise RuntimeError("Camera cannot be opened")

        cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, FRAME_RATE)

        while True:
            success, raw_frame = cap.read()

            if not success:
                raise RuntimeError("Camera frame could not be read")

            if raw_frame.shape[:2] != (FRAME_HEIGHT, FRAME_WIDTH):
                raise RuntimeError("Unexpected frame resolution")

            frame = cv2.remap(raw_frame, map1, map2, cv2.INTER_LINEAR)

            view, speed, is_tracking_successful = process_frame(frame, K)

            cv2.putText(
                view,
                f"Motor armed: {armed}",
                (20, 105),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                VAL_COLOR_GREEN if armed else VAL_COLOR_RED,
                2,
            )

            # cv2.imshow("Raw video", raw_frame)
            cv2.imshow("Visual Servo", view)

            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), 27):
                break

            if key == ord(" "):
                if is_tracking_successful and uart is not None:
                    armed = not armed
                else:
                    armed = False

            commanded_speed = speed if armed and is_tracking_successful else 0.0

            send_motor_command(uart, commanded_speed)
    finally:
        try:
            try:
                send_motor_command(uart, 0.0)
            finally:
                uart.close()
        finally:
            cap.release()
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
