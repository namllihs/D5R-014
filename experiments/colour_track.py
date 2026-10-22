#!/usr/bin/env python3
# Colour tracking on the Pi camera, steering the pan/tilt to keep the object centred.
# Needs pan_tilt.py in the same folder (uses its move() and your limits / inversion settings).
#
#   sudo apt install python3-picamera2 python3-opencv
#
# Click on the object in the video window to pick the colour to track. Press q to quit.
import time
import cv2
import numpy as np
from picamera2 import Picamera2
from libcamera import Transform
import pan_tilt
from pan_tilt import move

# ---- Settings ----------------------------------------------------------
WIDTH, HEIGHT = 640, 480
SHOW_WINDOW = True          # set False if running headless (no click-to-pick then)

# Starting colour range in HSV (OpenCV: H 0-179, S 0-255, V 0-255). This is green;
# click on your object to replace it.
HSV_LOW = np.array([35, 100, 60])
HSV_HIGH = np.array([85, 255, 255])

MIN_AREA = 500              # ignore blobs smaller than this (pixels)

GAIN = 0.02                 # degrees of correction per pixel of error
MAX_STEP = 3.0              # max degrees moved per frame
DEADBAND = 25               # pixels from centre where no correction is made

# If an axis chases the object the wrong way, flip its sign here.
PAN_DIR = 1
TILT_DIR = -1
# -----------------------------------------------------------------------

pan_angle = 0.0   # relative to centre, same convention as move()
tilt_angle = 0.0

latest_hsv = None


def pick_colour(event, x, y, flags, param):
    """Left-click sets the tracked colour from the pixel under the cursor."""
    global HSV_LOW, HSV_HIGH
    if event == cv2.EVENT_LBUTTONDOWN and latest_hsv is not None:
        h, s, v = [int(c) for c in latest_hsv[y, x]]
        HSV_LOW = np.array([max(h - 10, 0), max(s - 60, 40), max(v - 60, 40)])
        HSV_HIGH = np.array([min(h + 10, 179), 255, 255])
        print(f"Tracking HSV {HSV_LOW} to {HSV_HIGH}")


def clamp(value, low, high):
    return max(low, min(high, value))


def correction(error):
    """Turn a pixel error into a small, limited step in degrees."""
    if abs(error) < DEADBAND:
        return 0.0
    return clamp(error * GAIN, -MAX_STEP, MAX_STEP)


def find_object(frame_bgr):
    """Return (cx, cy, area) of the largest blob in the colour range, or None."""
    global latest_hsv
    blurred = cv2.GaussianBlur(frame_bgr, (11, 11), 0)
    latest_hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(latest_hsv, HSV_LOW, HSV_HIGH)
    mask = cv2.erode(mask, None, iterations=2)
    mask = cv2.dilate(mask, None, iterations=2)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    biggest = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(biggest)
    if area < MIN_AREA:
        return None
    m = cv2.moments(biggest)
    return int(m["m10"] / m["m00"]), int(m["m01"] / m["m00"]), area


def main():
    global pan_angle, tilt_angle

    picam2 = Picamera2()
    config = picam2.create_preview_configuration(main={"size": (WIDTH, HEIGHT), "format": "RGB888"},transform=Transform(vflip=True))
    picam2.configure(config)
    picam2.start()
    time.sleep(1)  # let the camera settle

    if SHOW_WINDOW:
        cv2.namedWindow("Tracking")
        cv2.setMouseCallback("Tracking", pick_colour)

    move(0, 0)
    centre_x, centre_y = WIDTH // 2, HEIGHT // 2

    try:
        while True:
            # "RGB888" from Picamera2 is already BGR byte order, which is what OpenCV expects.
            frame = picam2.capture_array()
            target = find_object(frame)

            if target is not None:
                cx, cy, area = target
                error_x = cx - centre_x   # positive = object is right of centre
                error_y = cy - centre_y   # positive = object is below centre

                pan_angle += PAN_DIR * correction(error_x)
                tilt_angle += TILT_DIR * correction(error_y)
                pan_angle = clamp(pan_angle, pan_tilt.PAN_MIN, pan_tilt.PAN_MAX)
                tilt_angle = clamp(tilt_angle, pan_tilt.TILT_MIN, pan_tilt.TILT_MAX)
                move(pan_angle, tilt_angle)

                cv2.circle(frame, (cx, cy), 10, (0, 255, 255), 2)
            # If nothing is found, hold the last position.

            if SHOW_WINDOW:
                cv2.drawMarker(frame, (centre_x, centre_y), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
                cv2.imshow("Tracking", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break

    except KeyboardInterrupt:
        pass
    finally:
        print("Centring and shutting down.")
        move(0, 0)
        time.sleep(0.5)
        pan_tilt.pca.deinit()
        picam2.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
