# python ocm/ocm.py
# python home_position/home_position.py

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "source"))

import motor_trial

TARGET_RAD = 6.0
RAMP_TIME = 1      # s

# Spring, damper, and constant feedforward. Change only one of these per test.
KP = 20.0
KD = 15
TORQUE_FF = 1.8       # Nm

# Left at these values unless a trial needs something else.
VEL_FF = 0.0          # rad/s
# 2 s is the lab window. Recording continues so the plot shows settling.
LAB_WINDOW_S = 2.0
CAPTURE_S = 6.0
# Mass hanging on the cable. This number is written on the sheet. It does not move the motor.
LOAD_KG = 3.0
# False runs the move and writes nothing. True writes the CSV.
COLLECT_DATA = True


if __name__ == "__main__":
    motor_trial.run_step_trial(
        mode="OCM",
        target_rad=TARGET_RAD,
        ramp_s=RAMP_TIME,
        kp=KP,
        kd=KD,
        t_ff=TORQUE_FF,
        v_ff=VEL_FF,
        lab_window_s=LAB_WINDOW_S,
        capture_s=CAPTURE_S,
        load_kg=LOAD_KG,
        collect_data=COLLECT_DATA,
        ki=0.0,
        max_speed=1.5,
        max_accel=6.0,
    )
