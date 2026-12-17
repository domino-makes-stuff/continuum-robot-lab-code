# python home_position/home_position.py

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np
from serial.tools import list_ports

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "source"))

import beginner_config as cfg
from RobstrideMotorMessagesClass_V6 import MotorMessages

if sys.platform.startswith("win"):
    import msvcrt
else:
    msvcrt = None

# Positive angle in this project is clockwise and lifts the weight.
TAUT_DIRECTION = 1.0
TAUT_SPEED_RAD_S = 0.6
TAUT_TORQUE_RISE_NM = 0.25
TAUT_SPIKE_SAMPLES = 5
TAUT_MIN_TRAVEL_RAD = 0.2
TAUT_MAX_TRAVEL_RAD = 4.0
TAUT_TIMEOUT_S = 20.0

HELP = """
Commands (type one, then Enter)
  status            print the angle from the saved home
  off               torque off. Turn the pulley by hand.
  on                torque on. Hold the current target.
  reset             make the CURRENT pose the home. Angle becomes 0.
  set               same as reset. Use either word.
  taut              pull clockwise until the cable goes tight, then set home
  go 0.4            move to 0.4 rad from home
  return            drive back to home (0 rad)
  home              same as return
  ports             list serial ports
  quit              stop the motor and exit

0 rad means you are at home. A different number means you are away from it.
Support the weight before reset, set, or taut. The motor goes limp for a moment.
Nothing in this file is written to Excel or CSV.
"""


def list_serial_ports() -> None:
    print("\nSerial ports on this PC:")
    ports = list(list_ports.comports())
    if not ports:
        print("  (none found)")
        return
    for port in ports:
        print(f"  {port.device:8}  {port.description}")
    print("Use the Teensy port, not the USB-CAN Motor Studio adapter.\n")


def clamp_angle(angle: float) -> float:
    return float(np.clip(angle, cfg.TRAINING_MIN_ANGLE, cfg.TRAINING_MAX_ANGLE))


class HomeCalibrator:
    def __init__(self) -> None:
        self.target = 0.0
        self.torque_on = False
        self.motor = MotorMessages(
            coms_port=cfg.TEENSEY_COMMS_PORT,
            coms_freq=cfg.MOTOR_COMS_RATE,
            motor_ids=[cfg.CAN_ID],
            min_angles=[cfg.TRAINING_MIN_ANGLE],
            max_angles=[cfg.TRAINING_MAX_ANGLE],
            serial_baudrate=cfg.TEENSEY_COMMS_BAUD,
            motor_types=[cfg.MOTOR_TYPE],
            logger=None,
        )

    def apply_hold_gains(self) -> None:
        self.motor.set_control_mode(["CSP"])
        self.motor.set_max_speed_PP([cfg.TRAINING_MAX_SPEED])
        self.motor.set_max_CSP_speed([cfg.TRAINING_MAX_SPEED])
        self.motor.set_max_accel([cfg.TRAINING_MAX_ACCEL])
        self.motor.set_max_torque([cfg.TRAINING_MAX_TORQUE])
        self.motor.set_current_limit([cfg.TRAINING_CURRENT_LIMIT])
        self.motor.set_loc_kp([cfg.CSP_LOC_KP])
        self.motor.set_vel_kp([cfg.CSP_VEL_KP])
        self.motor.set_vel_ki([cfg.CSP_VEL_KI])
        self.motor.set_vel_filter_gain([cfg.CSP_VEL_FILTER])

    def read_state(self):
        try:
            angles, vels, torques, temps, errors = self.motor.get_motor_states()
        except Exception as exc:
            print(f"Motor read failed: {exc}")
            return 0.0, 0.0, 0.0, 0.0, True
        return angles[0], vels[0], torques[0], temps[0], bool(errors and errors[0])

    def send_reference(self, threading: bool) -> None:
        self.motor.set_control_reference([self.target], threading=threading)

    def boot(self) -> None:
        print("Connecting to Teensy...")
        self.motor.stop_motors()
        self.motor.set_zero_sta_mode(0x01)
        time.sleep(0.3)
        if cfg.SET_CURRENT_POSE_AS_ZERO:
            print("SET_CURRENT_POSE_AS_ZERO is True. The startup pose becomes home.")
            self.motor.zero_motors([True])
            self.target = 0.0
        else:
            print("Saved home left as it is. Type reset, set, or taut to move it.")
            self.motor.zero_motors([False])
        self.apply_hold_gains()
        self.motor.reset_over_torque_timers()
        # The writer thread sends this buffer as soon as it starts. A blank
        # buffer is not a position command, so the shaft never moves.
        self.motor.communicator.set_data_to_send(
            list(MotorMessages._read_position_msg(cfg.CAN_ID))
        )
        self.motor.communicator.start()
        angle, error = 0.0, True
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            angle, _vel, _torque, temp, error = self.read_state()
            if not error and temp > 0.0:
                break
            time.sleep(0.05)
        if cfg.SET_CURRENT_POSE_AS_ZERO or error:
            self.target = 0.0
            if error:
                print("No motor reading yet. Holding 0 rad.")
        else:
            self.target = clamp_angle(angle)
        self.motor.start_motors()
        time.sleep(0.1)
        self.send_reference(threading=True)
        self.torque_on = True
        time.sleep(0.3)
        angle, _vel, _torque, _temp, error = self.read_state()
        err = "COMMS ERROR" if error else "ok"
        print(f"Holding {angle:+.3f} rad from the saved home. {err}")
        print("0 means this pose already is home.")
        print(HELP)

    def update_motion(self) -> None:
        if self.torque_on:
            self.send_reference(threading=True)

    def print_status(self) -> None:
        angle, vel, torque, temp, error = self.read_state()
        err = "COMMS ERROR" if error else "ok"
        state = "ON " if self.torque_on else "OFF"
        away = "AT HOME" if abs(angle) < 0.02 else "AWAY FROM HOME"
        print(
            f"{state} target={self.target:+.3f} rad  "
            f"angle={angle:+.3f} rad  {away}  "
            f"vel={vel:+.3f} rad/s  torque={torque:+.3f} Nm  "
            f"temp={temp:.1f} C  {err}"
        )

    def establish_home(self, word: str) -> None:
        angle_before, _vel, _torque, _temp, _error = self.read_state()
        print(f"Before {word}: angle from the old home is {angle_before:+.3f} rad.")
        print("Motor will go limp. Support the weight.")
        self.motor.stop_motors()
        self.torque_on = False
        time.sleep(0.2)
        self.motor.set_zero_sta_mode(0x01)
        self.motor.zero_motors([True])
        time.sleep(0.3)
        self.target = 0.0
        self.apply_hold_gains()
        self.motor.reset_over_torque_timers()
        self.motor.start_motors()
        if not self.motor.communicator.running:
            self.motor.communicator.start()
        self.send_reference(threading=True)
        self.torque_on = True
        time.sleep(0.4)
        angle_after, _vel, _torque, _temp, error = self.read_state()
        err = "COMMS ERROR" if error else "ok"
        print(f"After {word}: angle is {angle_after:+.3f} rad. This pose is home. {err}")
        print("The shaft stayed put. The motor moved its home marker onto this pose.")

    def find_taut(self) -> None:
        if not self.torque_on:
            print("Torque is off. Type on, then taut.")
            return
        angle, _vel, _torque, _temp, error = self.read_state()
        if error:
            print("No motor reading. Not moving.")
            return

        print("Holding still to read the resting torque.")
        samples: list[float] = []
        rest_until = time.monotonic() + 0.4
        while time.monotonic() < rest_until:
            _ang, _vel, torque, _temp, err = self.read_state()
            if not err:
                samples.append(torque)
            self.send_reference(threading=True)
            time.sleep(1.0 / cfg.MOTOR_COMS_RATE)
        baseline = float(np.median(samples)) if samples else 0.0
        print(
            f"Resting torque {baseline:+.3f} Nm. "
            f"Turning clockwise at {TAUT_SPEED_RAD_S:.2f} rad/s "
            f"until torque rises by {TAUT_TORQUE_RISE_NM:.2f} Nm."
        )
        print("The target number below should climb, and the shaft should turn with it.")

        self.target = angle
        start_target = angle
        streak = 0
        started = time.monotonic()
        last_print = 0.0
        period = 1.0 / cfg.MOTOR_COMS_RATE
        while True:
            step = TAUT_DIRECTION * TAUT_SPEED_RAD_S * period
            nxt = self.target + step
            self.target = clamp_angle(nxt)
            hit_limit = abs(self.target - nxt) > 1e-6
            self.send_reference(threading=True)
            ang, _vel, torque, _temp, err = self.read_state()
            rise = abs(torque) - abs(baseline)
            if not err and rise >= TAUT_TORQUE_RISE_NM:
                streak += 1
            else:
                streak = 0
            now = time.monotonic()
            traveled_now = abs(self.target - start_target)
            if now - last_print > 0.5:
                print(
                    f"  target={self.target:+.3f} rad  angle={ang:+.3f} rad  "
                    f"torque={torque:+.3f} Nm  rise={rise:+.3f} Nm"
                )
                last_print = now
            if traveled_now >= TAUT_MIN_TRAVEL_RAD and streak >= TAUT_SPIKE_SAMPLES:
                print(f"Cable loaded at {ang:+.3f} rad, torque {torque:+.3f} Nm. Setting home.")
                self.target = ang
                self.establish_home("taut")
                return
            traveled = abs(self.target - start_target)
            if traveled >= TAUT_MAX_TRAVEL_RAD or hit_limit:
                print("Search limit reached with no torque spike. Home was not changed.")
                self.target = ang
                return
            if now - started > TAUT_TIMEOUT_S:
                print("Search timed out. Home was not changed.")
                self.target = ang
                return
            time.sleep(period)

    def handle(self, line: str) -> bool:
        parts = line.strip().split()
        if not parts:
            self.print_status()
            return True
        cmd = parts[0].lower()
        arg = parts[1] if len(parts) > 1 else None

        if cmd in ("quit", "exit", "q"):
            return False
        if cmd == "help":
            print(HELP)
        elif cmd == "ports":
            list_serial_ports()
        elif cmd == "status":
            self.print_status()
        elif cmd == "off":
            self.motor.stop_motors()
            self.torque_on = False
            print("Torque off. Move the pulley by hand, then type set or reset.")
        elif cmd == "on":
            angle, _vel, _torque, _temp, error = self.read_state()
            if not error:
                self.target = angle
            self.apply_hold_gains()
            self.motor.start_motors()
            self.motor.communicator.start()
            self.send_reference(threading=False)
            self.torque_on = True
            print(f"Holding {self.target:+.3f} rad from home.")
        elif cmd in ("reset", "set"):
            if arg is not None:
                print(f"{cmd} takes no number. It makes the pose you are at into home.")
                print("To drive away from home, type:  go 0.4")
            else:
                self.establish_home(cmd)
        elif cmd == "taut":
            self.find_taut()
        elif cmd == "go":
            if arg is None:
                print("Example: go 0.4")
            else:
                try:
                    self.target = clamp_angle(float(arg))
                    print(f"Moving to {self.target:.3f} rad from home.")
                except ValueError:
                    print("Example: go 0.4")
        elif cmd in ("return", "home"):
            self.target = 0.0
            print("Returning to home, 0 rad.")
        else:
            print(f"Unknown command: {line!r}. Type help")
        return True

    def shutdown(self) -> None:
        print("\nStopping motor...")
        try:
            self.motor.stop_motors()
        except Exception as exc:
            print(f"Stop command failed: {exc}")


def command_waiting() -> bool:
    if msvcrt is not None:
        return msvcrt.kbhit()
    import select

    ready, _, _ = select.select([sys.stdin], [], [], 0)
    return bool(ready)


def main() -> None:
    print("Home position")
    print(
        f"Configured port: {cfg.TEENSEY_COMMS_PORT}   "
        f"CAN ID: {cfg.CAN_ID:#x}   type: {cfg.MOTOR_TYPE}"
    )
    list_serial_ports()
    names = [port.device for port in list_ports.comports()]
    if cfg.TEENSEY_COMMS_PORT not in names:
        print(f"WARNING: {cfg.TEENSEY_COMMS_PORT} is not plugged in right now.")
        print("Edit TEENSEY_COMMS_PORT in source/beginner_config.py, then run again.\n")

    tool = HomeCalibrator()
    try:
        tool.boot()
        last_print = 0.0
        print("Type a command, then Enter. Status prints twice a second.")
        while True:
            tool.update_motion()
            now = time.monotonic()
            if now - last_print > 0.5:
                tool.print_status()
                last_print = now
            if command_waiting():
                line = input("\ncommand> ")
                if not tool.handle(line):
                    break
            time.sleep(0.02)
    except KeyboardInterrupt:
        print("\nCtrl+C received.")
    finally:
        tool.shutdown()


if __name__ == "__main__":
    main()
