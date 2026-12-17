"""
Three-motor bank. Edit the shared gains here, then run:

    python bank/tune.py

CAN ids are 0x01, 0x02, 0x03, in that order. The Teensy sketch must use the
same count and the same order. The port and the training limits live in
source/beginner_config.py.

All three motors use one Kp, one Kd, and one torque feedforward. Each motor
still gets its own angle command.
"""

import beginner_config as lab

TEENSEY_COMMS_PORT = lab.TEENSEY_COMMS_PORT
TEENSEY_COMMS_BAUD = lab.TEENSEY_COMMS_BAUD
MOTOR_COMS_RATE = lab.MOTOR_COMS_RATE

# Order is the Teensy order: motorIds and Can1_Ids.
MOTOR_IDS = [0x01, 0x02, 0x03]
MOTOR_TYPE = lab.MOTOR_TYPE

MIN_ANGLE = lab.TRAINING_MIN_ANGLE
MAX_ANGLE = lab.TRAINING_MAX_ANGLE
MAX_SPEED = lab.TRAINING_MAX_SPEED
MAX_ACCEL = lab.TRAINING_MAX_ACCEL
MAX_TORQUE = lab.TRAINING_MAX_TORQUE
CURRENT_LIMIT = lab.TRAINING_CURRENT_LIMIT

# Shared OCM gains. Changing one of these changes every motor.
KP = 10.0
KD = 1.0
TORQUE_FF = 0.0       # N·m
VEL_FF = 0.0          # rad/s

# Seconds to move from the current command to a new angle. 0 is a step.
RAMP_S = 1.0
