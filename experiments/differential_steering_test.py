#!/usr/bin/env python3
"""D5R-014: standalone differential steering test (wheels raised)."""

import time
from motor_control import MotorControl

# Both sides always drive FORWARD; values are fractions of full PWM duty.
TESTS = [
    ("Straight",       0.40, 0.40),
    ("Gentle left",    0.40, 0.50),
    ("Gentle right",   0.50, 0.40),
    ("Sharper left",   0.40, 0.60),
    ("Sharper right",  0.60, 0.40),
]

RUN_SECONDS = 2.0
STOP_SECONDS = 1.0
REFRESH_SECONDS = 0.10  # Refresh commands to satisfy motor watchdog (0.5 s).


def drive_for(motors, left_speed, right_speed, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        motors._drive(left_speed, right_speed)
        time.sleep(min(REFRESH_SECONDS, max(0, end - time.monotonic())))
    motors.stop()


def main():
    print("D5R-014 differential steering test")
    print("WHEELS RAISED; keep clear of rotating wheels.")
    print("Each test runs for 2 seconds, then stops.")
    answer = input("Type YES when ready (anything else cancels): ").strip()
    if answer != "YES":
        print("Cancelled. No motors started.")
        return

    motors = None
    try:
        motors = MotorControl()
        for label, left, right in TESTS:
            print(f"\n{label}: LEFT {left:.0%}, RIGHT {right:.0%}")
            input("Press Enter to run this test, or Ctrl+C to finish... ")
            drive_for(motors, left, right, RUN_SECONDS)
            print("STOPPED")
            time.sleep(STOP_SECONDS)
        print("\nAll tests complete.")
    except KeyboardInterrupt:
        print("\nInterrupted — stopping motors.")
    finally:
        if motors is not None:
            motors.close()
        print("Motor controller closed.")


if __name__ == "__main__":
    main()
