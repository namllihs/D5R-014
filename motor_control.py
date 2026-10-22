
#!/usr/bin/env python3

# D5R-014 motor control module
# PCA9685 at I2C address 0x5F
# Four-wheel differential steering

import time
import threading
import board
import busio
from adafruit_pca9685 import PCA9685

MOTORS = {
    "M1 Front Right": (15, 14, True),
    "M2 Rear Right":  (12, 13, False),
    "M3 Rear Left":   (11, 10, True),
    "M4 Front Left":  (8, 9, False),
}

COMMAND_TIMEOUT = 0.5


class MotorControl:
    def __init__(self):
        i2c = busio.I2C(board.SCL, board.SDA)
        self.pca = PCA9685(i2c, address=0x5F)
        self.pca.frequency = 50

        self.lock = threading.Lock()
        self.last_command = time.monotonic()
        self.running = True

        self.stop()

        self.watchdog = threading.Thread(
            target=self._watchdog,
            daemon=True
        )
        self.watchdog.start()

    def _drive(self, left_speed, right_speed):
        with self.lock:
            for name, (in1, in2, forward_in1) in MOTORS.items():
                speed = right_speed if "Right" in name else left_speed
                speed = max(-1.0, min(1.0, speed))

                duty = int(65535 * abs(speed))

                forward_channel = in1 if forward_in1 else in2
                reverse_channel = in2 if forward_in1 else in1

                # Switch both channels off before setting direction.
                self.pca.channels[in1].duty_cycle = 0
                self.pca.channels[in2].duty_cycle = 0

                if speed > 0:
                    self.pca.channels[forward_channel].duty_cycle = duty
                elif speed < 0:
                    self.pca.channels[reverse_channel].duty_cycle = duty

            self.last_command = time.monotonic()

    def forward(self, speed=0.30):
        self._drive(speed, speed)

    def left(self, speed=0.30):
        self._drive(-speed, speed)

    def right(self, speed=0.30):
        self._drive(speed, -speed)

    def stop(self):
        self._drive(0, 0)

    def _watchdog(self):
        while self.running:
            time.sleep(0.05)

            if time.monotonic() - self.last_command > COMMAND_TIMEOUT:
                self.stop()

    def close(self):
        self.running = False
        self.watchdog.join(timeout=1.0)
        self.stop()
        self.pca.deinit()
