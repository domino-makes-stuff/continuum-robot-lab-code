# python csp/csp.py
# python home_position/home_position.py

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "source"))

import motor_trial

TARGET_RAD = 6.0

# Change only one of these per test.
LOC_KP = 20.0         # Kp
VEL_KI = 0.02        # Ki

# Left at these values for the Kp and Ki tests.
VEL_KP = 1.5
MAX_SPEED = 1.5       # rad/s
MAX_ACCEL = 6.0       # rad/s^2
# 0.5 s is the lab window. Recording continues so the plot shows settling.
LAB_WINDOW_S = 0.5
CAPTURE_S = 8.0
# Mass hanging on the cable. This number is written on the sheet. It does not move the motor.
LOAD_KG = 3.0
# False runs the move and writes nothing. True writes the CSV.
COLLECT_DATA = True


if __name__ == "__main__":
    motor_trial.run_step_trial(
        mode="CSP",
        target_rad=TARGET_RAD,
        ramp_s=0.0,
        kp=LOC_KP,
        kd=VEL_KP,
        ki=VEL_KI,
        max_speed=MAX_SPEED,
        max_accel=MAX_ACCEL,
        lab_window_s=LAB_WINDOW_S,
        capture_s=CAPTURE_S,
        load_kg=LOAD_KG,
        collect_data=COLLECT_DATA,
        t_ff=0.0,
        v_ff=0.0,
    )
