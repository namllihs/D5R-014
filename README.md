# D5R-014 — Raspberry Pi 4WD Robot

A custom-built, four-wheel-drive robot featuring computer vision, target tracking, motorised camera pan/tilt and ultrasonic obstacle detection.

## Project Overview

D5R-014 was developed using a custom 3D-printed chassis and a Raspberry Pi running Python.

The project explores autonomous robot navigation through a series of progressively more complex experiments.

## Hardware

- Raspberry Pi
- Adeept Robot HAT
- Four DC drive motors
- Raspberry Pi Camera
- Pan/tilt servo assembly
- HC-SR04 ultrasonic distance sensor
- Custom 3D-printed chassis

## Software

- Python 3
- OpenCV
- Picamera2
- CVZone
- GPIO Zero

## Current Capabilities

- Detect and track a red target using computer vision
- Move the camera to follow the target
- Rotate the chassis to align with the target
- Approach the target autonomously
- Detect obstacles using an ultrasonic sensor
- Stop at a predetermined distance from an obstacle or target

## Repository Contents

- `red_pan_approach.py` — Latest autonomous target approach program
- `motor_control.py` — Motor control module
- `experiments/` — Earlier development and testing programs

## Project Status

Functional prototype. Further development and documentation are ongoing.

## Acknowledgements

Developed through hands-on experimentation with coding and troubleshooting assistance from OpenAI's ChatGPT.
