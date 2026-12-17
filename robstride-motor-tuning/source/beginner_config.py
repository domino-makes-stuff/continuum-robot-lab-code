"""
Edit this file before you run home_position, csp, or ocm.

Keep the motor powered, the Teensy uploaded, and the Teensy CAN wiring connected.
Do not use the USB-CAN Motor Studio wiring while this Python script is running.
"""

# Serial port of the TEENSY (not the USB-CAN adapter).
# If you are not sure, run train.py and it will list ports.
TEENSEY_COMMS_PORT = "COM13"
TEENSEY_COMMS_BAUD = 2_000_000

# Must match the Teensy sketch: motorIds / Can1_Ids
CAN_ID = 0x01

# Use "RS00" if you want the exact template that is already working.
# "RS05" is allowed, but its protocol limits were copied from RS00.
MOTOR_TYPE = "RS00"

# How often Python talks to the Teensy (times per second)
MOTOR_COMS_RATE = 50

# False = do not rewrite the motor's saved zero. Leave this False while learning.
SET_CURRENT_POSE_AS_ZERO = False

# Motion limits while you learn.
# Angles are in radians. 12 rad is about 1.9 turns.
# On a 3.5 cm pulley that is about 42 cm of cable travel.
TRAINING_MAX_ANGLE = 12
TRAINING_MIN_ANGLE = -12
TRAINING_MAX_SPEED = 3            # rad/s
TRAINING_MAX_ACCEL = 6.0          # rad/s^2
TRAINING_MAX_TORQUE = 2.5         # Nm
TRAINING_CURRENT_LIMIT = 6.0      # A

# Bench setup: pulley radius 3.5 cm. Clockwise (positive angle) lifts the weight.
# Gravity torque once the cable is tight: load_kg * 9.81 * PULLEY_RADIUS_M.
PULLEY_RADIUS_M = 0.035
GRAVITY_M_S2 = 9.81

# Lab windows from the task list. The capture is longer so overshoot and
# static error are still on the plot after the window ends.
CSP_LAB_WINDOW_S = 0.5
OCM_LAB_WINDOW_S = 2.0
CSP_CAPTURE_S = 3.0
OCM_CAPTURE_S = 6.0

# CSP (Cyclic Synchronous Position): motor tracks a target angle with its internal controller.
# LOC_KP = position stiffness.  Raise a little at a time if it is sluggish. Lower if it is snappy/noisy.
# VEL_KP = damping / speed loop gain.  Raise if it overshoots. Lower if it feels sticky.
# VEL_KI = integral on speed. Keep 0.0 until CSP tracking is already smooth.
CSP_LOC_KP = 20.0
CSP_VEL_KP = 1.5
CSP_VEL_KI = 0.0
CSP_VEL_FILTER = 0.1

# OCM / operation mode: each command is [angle, velocity, torque_ff, kp, kd]
# kp = spring. kd = damper. torque_ff = extra push, leave 0.0 while learning.
# Start lower than CSP. You will feel these change immediately.
OCM_KP = 10.0
OCM_KD = 1.0
OCM_TORQUE_FF = 0.0
OCM_VEL_FF = 0.0

# Sine demo: angle = AMPLITUDE * sin(2*pi*FREQ*t)
SINE_AMPLITUDE = 0.3
SINE_FREQ_HZ = 0.25
