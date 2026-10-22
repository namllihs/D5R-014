#!/usr/bin/env python3

# D5R-014 - Ultrasonic distance test
# Stage 4A

from gpiozero import DistanceSensor
from time import sleep

TRIGGER_PIN = 23
ECHO_PIN = 24

sensor = DistanceSensor(
    echo=ECHO_PIN,
    trigger=TRIGGER_PIN,
    max_distance=2.0
)

try:
    print("D5R-014 Ultrasonic Distance Test")
    print("Press Ctrl+C to stop.\n")

    while True:
        distance_cm = sensor.distance * 100
        print(f"Distance: {distance_cm:6.1f} cm")
        sleep(0.2)

except KeyboardInterrupt:
    print("\nTest stopped.")

finally:
    sensor.close()