
#!/usr/bin/env python3

# D5R-014 - Yellow Target Following
# Stage 2: Camera + Motor Control
# First test: wheels raised off the workbench!

import cv2
from picamera2 import Picamera2
from cvzone.ColorModule import ColorFinder
from libcamera import Transform

from motor_control import MotorControl

# Detection settings
MIN_AREA = 1000
CONFIRM_FRAMES = 10

# Steering boundaries for 640-pixel image
LEFT_BOUNDARY = 240
RIGHT_BOUNDARY = 400

# Motor speed
MOTOR_SPEED = 0.30

yellow_hsv = {
    "hmin": 167,
    "smin": 100,
    "vmin": 40,
    "hmax": 179,
    "smax": 255,
    "vmax": 255
}

colour_finder = ColorFinder(trackBar=False)

picam2 = None
motors = None

consecutive_frames = 0
last_direction = "STOP"

try:
    # Initialise camera
    picam2 = Picamera2()

    config = picam2.create_preview_configuration(
        main={"size": (640, 480), "format": "RGB888"},
        transform=Transform(vflip=True, hflip=True)
    )
    picam2.configure(config)

    # Initialise motor controller
    motors = MotorControl()

    picam2.start()
    print("Camera started. Press Q to quit.")
    print("Motor control ready.")

    while True:
        frame = picam2.capture_array()

        img_colour, mask = colour_finder.update(
            frame, yellow_hsv
        )

        mask = cv2.convertScaleAbs(mask)

        contours, hierarchy = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        valid_contours = [
            c for c in contours
            if cv2.contourArea(c) > MIN_AREA
        ]

        direction = "STOP"
        status = "SEARCHING"

        if valid_contours:
            contour = max(
                valid_contours,
                key=cv2.contourArea
            )

            area = cv2.contourArea(contour)

            x, y, w, h = cv2.boundingRect(contour)
            cx = x + w // 2
            cy = y + h // 2

            consecutive_frames += 1

            if consecutive_frames >= CONFIRM_FRAMES:
                status = "TARGET CONFIRMED"

                if cx < LEFT_BOUNDARY:
                    direction = "LEFT"
                elif cx > RIGHT_BOUNDARY:
                    direction = "RIGHT"
                else:
                    direction = "FORWARD"
            else:
                status = (
                    f"CONFIRMING "
                    f"{consecutive_frames}/{CONFIRM_FRAMES}"
                )

            # Draw detection rectangle and centre dot
            colour = (
                (0, 255, 0)
                if direction != "STOP"
                else (0, 165, 255)
            )

            cv2.rectangle(
                frame,
                (x, y),
                (x + w, y + h),
                colour,
                2
            )

            cv2.circle(
                frame,
                (cx, cy),
                5,
                (0, 0, 255),
                -1
            )

            cv2.putText(
                frame,
                f"Yellow: ({cx}, {cy})",
                (x, max(y - 10, 20)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                colour,
                2
            )

        else:
            consecutive_frames = 0

        # Apply motor command
        # Commands are refreshed every processed frame.
        if direction == "LEFT":
            motors.left(MOTOR_SPEED)

        elif direction == "RIGHT":
            motors.right(MOTOR_SPEED)

        elif direction == "FORWARD":
            motors.forward(MOTOR_SPEED)

        else:
            motors.stop()

        # Display status and steering decision
        cv2.putText(
            frame,
            status,
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2
        )

        cv2.putText(
            frame,
            f"STEERING: {direction}",
            (10, 65),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (255, 255, 255),
            2
        )

        if direction != last_direction:
            print(f"Steering: {direction}")
            last_direction = direction

        cv2.imshow(
            "D5R-014 Yellow Following",
            frame
        )

        cv2.imshow(
            "Yellow Mask",
            mask
        )

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

except KeyboardInterrupt:
    print("\nInterrupted by user.")

finally:
    # Stop motors before shutting down the camera
    if motors is not None:
        motors.close()

    if picam2 is not None:
        picam2.stop()
        picam2.close()

    cv2.destroyAllWindows()
    print("Motors stopped. Camera closed.")
