#!/usr/bin/env python3
"""D5R-014: red-object pan tracking (drive motors are NOT used)."""
import time

import cv2
from picamera2 import Picamera2
from cvzone.ColorModule import ColorFinder
from libcamera import Transform
from board import SCL, SDA
import busio
from adafruit_motor import servo
from adafruit_pca9685 import PCA9685

MIN_AREA = 800
CONFIRM_FRAMES = 5
RED_HSV = {
    "hmin": 167, "smin": 100, "vmin": 40,
    "hmax": 179, "smax": 255, "vmax": 255,
}

IMAGE_WIDTH = 640
CENTRE_X = IMAGE_WIDTH // 2
DEADBAND = 25
PAN_MIN, PAN_MAX = -60, 60  # relative to 90-degree servo centre
PAN_CHANNEL = 1
TILT_CHANNEL = 0
PAN_DIRECTION = -1  # if tracking moves away from the target, change to -1
PAN_STEP = 1.0  # degrees per adjustment
UPDATE_INTERVAL = 0.05  # seconds between adjustments


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


picam2 = None
pca = None
try:
    i2c = busio.I2C(SCL, SDA)
    pca = PCA9685(i2c, address=0x5F)
    pca.frequency = 50
    pan_servo = servo.Servo(
        pca.channels[PAN_CHANNEL],
        min_pulse=500, max_pulse=2400, actuation_range=180,
    )
    tilt_servo = servo.Servo(
        pca.channels[TILT_CHANNEL],
        min_pulse=500, max_pulse=2400, actuation_range=180,
    )
    pan_angle = 0.0
    pan_servo.angle = 90 + pan_angle
    tilt_servo.angle = 90  # keep tilt centred

    picam2 = Picamera2()
    config = picam2.create_preview_configuration(
        main={"size": (640, 480), "format": "RGB888"},
        transform=Transform(vflip=True, hflip=True),
    )
    picam2.configure(config)
    picam2.start()

    finder = ColorFinder(trackBar=False)
    consecutive_frames = 0
    last_update = time.monotonic()
    print("Red pan tracking started. Drive motors are disabled. Press Q to quit.")

    while True:
        frame = picam2.capture_array()
        _, mask = finder.update(frame, RED_HSV)
        mask = cv2.convertScaleAbs(mask)
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        valid = [c for c in contours if cv2.contourArea(c) > MIN_AREA]
        status = "SEARCHING (PAN HOLD)"

        if valid:
            contour = max(valid, key=cv2.contourArea)
            x, y, w, h = cv2.boundingRect(contour)
            cx = x + w // 2
            cy = y + h // 2
            consecutive_frames += 1
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)

            if consecutive_frames >= CONFIRM_FRAMES:
                error = cx - CENTRE_X
                status = "TRACKING"
                now = time.monotonic()
                if abs(error) <= DEADBAND:
                    status = "CENTRED"
                elif now - last_update >= UPDATE_INTERVAL:
                    step = PAN_STEP if error > 0 else -PAN_STEP
                    pan_angle = clamp(
                        pan_angle + PAN_DIRECTION * step, PAN_MIN, PAN_MAX
                    )
                    pan_servo.angle = 90 + pan_angle
                    last_update = now
            else:
                status = f"CONFIRMING {consecutive_frames}/{CONFIRM_FRAMES}"
        else:
            consecutive_frames = 0

        cv2.line(frame, (CENTRE_X, 0), (CENTRE_X, 479), (255, 255, 255), 1)
        cv2.putText(frame, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (0, 255, 0), 2)
        cv2.putText(frame, f"PAN: {pan_angle:+.1f} deg", (10, 65),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.imshow("D5R-014 Red Pan Tracking", frame)
        cv2.imshow("Red Mask", mask)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
except KeyboardInterrupt:
    print("Interrupted.")
finally:
    if picam2 is not None:
        picam2.stop()
        picam2.close()
    if pca is not None:
        pca.deinit()
    cv2.destroyAllWindows()
    print("Camera closed; pan/tilt PWM outputs disabled.")
