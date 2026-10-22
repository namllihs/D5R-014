
#!/usr/bin/env python3

# D5R-014 motor module test
# Keep all four wheels raised.

import time
from motor_control import MotorControl

motors = MotorControl()

try:
    input("Press Enter to test FORWARD...")
    print("FORWARD")
    motors.forward(0.30)
    time.sleep(0.3)
    motors.stop()

    input("Press Enter to test LEFT...")
    print("LEFT")
    motors.left(0.30)
    time.sleep(0.3)
    motors.stop()

    input("Press Enter to test RIGHT...")
    print("RIGHT")
    motors.right(0.30)
    time.sleep(0.3)
    motors.stop()

finally:
    motors.close()
    print("All motors stopped.")
