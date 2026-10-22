#!/usr/bin/env python3
"""D5R-014 Stage 4B: red pan/pivot tracking with ultrasonic display."""
import time

import cv2
from picamera2 import Picamera2
from cvzone.ColorModule import ColorFinder
from libcamera import Transform
from adafruit_motor import servo
from motor_control import MotorControl
from gpiozero import DistanceSensor

# Keep the tested red detection settings.
MIN_AREA = 800
CONFIRM_FRAMES = 5
RED_HSV = {
    "hmin": 167, "smin": 100, "vmin": 40,
    "hmax": 179, "smax": 255, "vmax": 255,
}

IMAGE_WIDTH, IMAGE_HEIGHT = 640, 480
CENTRE_X = IMAGE_WIDTH // 2
DEADBAND = 25
PAN_MIN, PAN_MAX = -60.0, 60.0
PAN_CHANNEL, TILT_CHANNEL = 1, 0
PAN_DIRECTION = -1  # user-tested: negative pan angle looks RIGHT
STEERING_DEADBAND = 10.0  # degrees; no chassis command inside this range
PAN_STEP = 1.0
TRACK_INTERVAL = 0.05

SEARCH_DELAY = 2.0       # seconds with no valid detection before sweeping
SEARCH_STEP = 1.0        # degrees per sweep movement
SEARCH_INTERVAL = 0.10  # seconds between sweep movements
MOTOR_SPEED = 0.30      # tested pivot speed; no forward movement
TRIGGER_PIN, ECHO_PIN = 23, 24  # confirm same HAT wiring as ADR-014
STOP_DISTANCE_CM = 30.0


def clamp(value, low, high):
    return max(low, min(high, value))


picam2 = None
motors = None
sensor = None
try:
    # One shared PCA9685 instance: motor outputs and pan/tilt channels.
    # MotorControl owns the I2C device and its watchdog.
    motors = MotorControl()
    pca = motors.pca
    pan_servo = servo.Servo(
        pca.channels[PAN_CHANNEL],
        min_pulse=500, max_pulse=2400, actuation_range=180,
    )
    tilt_servo = servo.Servo(
        pca.channels[TILT_CHANNEL],
        min_pulse=500, max_pulse=2400, actuation_range=180,
    )
    pan_angle = 0.0
    with motors.lock:
        pan_servo.angle = 90 + pan_angle
        tilt_servo.angle = 90

    sensor = DistanceSensor(echo=ECHO_PIN, trigger=TRIGGER_PIN, max_distance=2.0)

    picam2 = Picamera2()
    config = picam2.create_preview_configuration(
        main={"size": (IMAGE_WIDTH, IMAGE_HEIGHT), "format": "RGB888"},
        transform=Transform(vflip=True, hflip=True),
    )
    picam2.configure(config)
    picam2.start()

    finder = ColorFinder(trackBar=False)
    consecutive_frames = 0
    last_seen = time.monotonic()
    last_update = time.monotonic()
    searching = False
    sweep_direction = 1  # relative angle direction; updated by tracking
    print("Stage 4B: pivot only at 30%, ultrasonic stop at 30 cm. No forward movement. Press Q to quit.")

    while True:
        frame = picam2.capture_array()
        _, mask = finder.update(frame, RED_HSV)
        mask = cv2.convertScaleAbs(mask)
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        valid = [c for c in contours if cv2.contourArea(c) > MIN_AREA]
        now = time.monotonic()
        status = "TARGET LOST - HOLDING"

        if valid:
            # Pause search immediately on a candidate, so the same object can
            # remain in view long enough to pass the five-frame confirmation.
            searching = False
            last_seen = now
            contour = max(valid, key=cv2.contourArea)
            x, y, w, h = cv2.boundingRect(contour)
            cx, cy = x + w // 2, y + h // 2
            consecutive_frames += 1
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)

            if consecutive_frames >= CONFIRM_FRAMES:
                error = cx - CENTRE_X
                status = "TRACKING"
                if abs(error) <= DEADBAND:
                    status = "CENTRED"
                elif now - last_update >= TRACK_INTERVAL:
                    step = PAN_DIRECTION * (PAN_STEP if error > 0 else -PAN_STEP)
                    new_angle = clamp(pan_angle + step, PAN_MIN, PAN_MAX)
                    if new_angle != pan_angle:
                        pan_angle = new_angle
                        with motors.lock:
                            pan_servo.angle = 90 + pan_angle
                        sweep_direction = 1 if step > 0 else -1
                    last_update = now
            else:
                status = f"CONFIRMING {consecutive_frames}/{CONFIRM_FRAMES}"
        else:
            consecutive_frames = 0
            if now - last_seen >= SEARCH_DELAY:
                searching = True
                status = "SEARCHING - SWEEP"
                if now - last_update >= SEARCH_INTERVAL:
                    next_angle = pan_angle + sweep_direction * SEARCH_STEP
                    if next_angle >= PAN_MAX:
                        next_angle = PAN_MAX
                        sweep_direction = -1
                    elif next_angle <= PAN_MIN:
                        next_angle = PAN_MIN
                        sweep_direction = 1
                    pan_angle = next_angle
                    with motors.lock:
                        pan_servo.angle = 90 + pan_angle
                    last_update = now

        # Direction is meaningful only for a CONFIRMED target.
        # Search sweep angles must never generate a chassis command.
        chassis_direction = "STOP"
        if valid and consecutive_frames >= CONFIRM_FRAMES:
            if pan_angle < -STEERING_DEADBAND:
                chassis_direction = "RIGHT"
            elif pan_angle > STEERING_DEADBAND:
                chassis_direction = "LEFT"

        # A distance measurement does not identify the red target. Treat
        # zero/out-of-range as unverified rather than a clear path.
        try:
            distance_cm = sensor.distance * 100.0
            distance_ok = 0.0 < distance_cm < 200.0
        except Exception:
            distance_cm = None
            distance_ok = False
        too_close = distance_ok and distance_cm <= STOP_DISTANCE_CM
        if not distance_ok or too_close:
            chassis_direction = "STOP"

        # Refresh the watchdog each frame. No forward commands.
        if chassis_direction == "LEFT":
            motors.left(MOTOR_SPEED)
        elif chassis_direction == "RIGHT":
            motors.right(MOTOR_SPEED)
        else:
            motors.stop()

        distance_label = (f"DIST: {distance_cm:.1f} cm" if distance_ok
                          else "DIST: UNVERIFIED")
        if too_close:
            distance_label += "  - STOP ZONE"
        cv2.putText(frame, distance_label, (10, 135),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65,
                    (0, 0, 255) if too_close or not distance_ok else (255, 255, 255), 2)

        cv2.line(frame, (CENTRE_X, 0), (CENTRE_X, IMAGE_HEIGHT - 1),
                 (255, 255, 255), 1)
        cv2.putText(frame, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (0, 255, 0), 2)
        cv2.putText(frame, f"PAN: {pan_angle:+.1f} deg", (10, 65),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.putText(frame, f"CHASSIS: {chassis_direction} (MOTORS ACTIVE)",
                    (10, 100), cv2.FONT_HERSHEY_SIMPLEX,
                    0.65, (255, 255, 255), 2)
        cv2.imshow("D5R-014 Red Pan Motor", frame)
        cv2.imshow("Red Mask", mask)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
except KeyboardInterrupt:
    print("Interrupted.")
finally:
    if picam2 is not None:
        picam2.stop()
        picam2.close()
    if sensor is not None:
        sensor.close()
    if motors is not None:
        motors.close()
    cv2.destroyAllWindows()
    print("Motors stopped; PCA9685 closed; camera closed.")
