#!/usr/bin/env python3
# Pan/tilt control with safe limits. Angles are relative to centre (0 = servo at 90 degrees).
import time
from board import SCL, SDA
import busio
from adafruit_motor import servo
from adafruit_pca9685 import PCA9685

i2c = busio.I2C(SCL, SDA)
pca = PCA9685(i2c, address=0x5f)  # default 0x40
pca.frequency = 50

TILT = 0  # channel 0: vertical
PAN = 1   # channel 1: horizontal

CENTRE = 90

# Limits relative to centre, in degrees
TILT_MIN, TILT_MAX = -10, 80   # 10 below centre to 80 above
PAN_MIN, PAN_MAX = -60, 60     # 60 each side

# Flip to True if a servo moves the wrong way
INVERT_TILT = True
INVERT_PAN = False

servos = {
    ch: servo.Servo(pca.channels[ch], min_pulse=500, max_pulse=2400, actuation_range=180)
    for ch in (TILT, PAN)
}


def clamp(value, low, high):
    return max(low, min(high, value))


def move(pan=0, tilt=0):
    """Move to pan/tilt angles relative to centre. Positive = right / up (unless inverted)."""
    pan = clamp(pan, PAN_MIN, PAN_MAX)
    tilt = clamp(tilt, TILT_MIN, TILT_MAX)
    if INVERT_PAN:
        pan = -pan
    if INVERT_TILT:
        tilt = -tilt
    servos[PAN].angle = CENTRE + pan
    servos[TILT].angle = CENTRE + tilt


def sweep(channel_name, start, stop, step=1, delay=0.02):
    """Slow sweep of one axis so it doesn't slam into position."""
    direction = 1 if stop >= start else -1
    for a in range(start, stop + direction, step * direction):
        if channel_name == "pan":
            move(pan=a, tilt=0)
        else:
            move(pan=0, tilt=a)
        time.sleep(delay)


if __name__ == "__main__":
    try:
        move(0, 0)
        time.sleep(1)
        while True:
            sweep("pan", 0, PAN_MAX)
            sweep("pan", PAN_MAX, PAN_MIN)
            sweep("pan", PAN_MIN, 0)
            sweep("tilt", 0, TILT_MAX)
            sweep("tilt", TILT_MAX, TILT_MIN)
            sweep("tilt", TILT_MIN, 0)
    except KeyboardInterrupt:
        print("Ctrl + C detected. Centring.")
        move(0, 0)
        time.sleep(0.5)
        pca.deinit()
