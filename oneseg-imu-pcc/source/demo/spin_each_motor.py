"""
Turn each RS05 slowly, one at a time, then stop.

Motors 0x01, then 0x02, then 0x03. About 1 rad/s for 2 seconds each.
Nothing else is commanded. Keep hands off the rotors.

    python source/demo/spin_each_motor.py
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parents[1]
sys.path.insert(0, str(ROOT / "source" / "pkgqdd"))

from RobstrideMotorMessagesClass import MotorMessages  # noqa: E402

COM_PORT = "COM14"
MOTOR_IDS = [0x01, 0x02, 0x03]
SPEED_RAD_S = 1.0
SPIN_S = 2.0
ACCEL_RAD_S2 = 2.0


def main() -> None:
    pi = np.pi
    n = len(MOTOR_IDS)
    ctrl = MotorMessages(
        ComsPort=COM_PORT,
        Coms_Freq=400.0,
        Motor_ids=MOTOR_IDS,
        InitialAnglesOffsets=[0.0] * n,
        minAngles=[-20 * pi] * n,
        maxAngles=[20 * pi] * n,
        MotorType="RS05",
        baudrate=2_000_000,
        log_Coms_freq=False,
    )
    ctrl.communicator.verbose = False

    print("Stopping, then enabling velocity mode.", flush=True)
    ctrl.StopMotors()
    time.sleep(0.1)
    ctrl.SetControlMode("velocity")
    ctrl.Set_Vel_Mode_AccRad(ACCEL_RAD_S2)
    ctrl.StartMotors()
    time.sleep(0.2)

    try:
        for index, motor_id in enumerate(MOTOR_IDS):
            speeds = [0.0] * n
            speeds[index] = SPEED_RAD_S
            print(f"Spinning 0x{motor_id:02X} at {SPEED_RAD_S:.1f} rad/s", flush=True)
            ctrl.Set_Velocity_Mode_SpdRef(speeds)
            time.sleep(SPIN_S)
            print(f"Stopping 0x{motor_id:02X}", flush=True)
            ctrl.Set_Velocity_Mode_SpdRef([0.0] * n)
            time.sleep(0.6)
    finally:
        ctrl.Set_Velocity_Mode_SpdRef([0.0] * n)
        time.sleep(0.2)
        ctrl.StopMotors()
        print("All motors stopped.", flush=True)


if __name__ == "__main__":
    main()
