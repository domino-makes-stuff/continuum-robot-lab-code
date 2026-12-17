# python bank/tune.py

"""Hold three motors in OCM and move them one at a time.

Gains are shared. Angles are not. A later kinematics function can replace
command_angles() and return three targets. This file does not write a CSV
and does not change the saved home.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "source"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from serial.tools import list_ports

import config as bank
from RobstrideMotorMessagesClass_V6 import MotorMessages

if sys.platform.startswith("win"):
    import msvcrt
else:
    msvcrt = None

HELP = """
Commands (type one, then Enter)
  1 0.4             ramp motor 1 to 0.4 rad. Motors are 1, 2, and 3.
  2 -0.2            ramp motor 2 to -0.2 rad
  kp 15             set the shared spring. Applies to every motor.
  kd 1.5            set the shared damper
  tff 0             set the shared torque feedforward, in N·m
  hold              freeze every motor at the angle it is at now
  status            print targets, angles, and gains
  off               torque off
  on                torque on, holding the current angles
  quit              stop the motors and exit
"""


def command_waiting() -> bool:
    if msvcrt is not None:
        return msvcrt.kbhit()
    import select

    ready, _, _ = select.select([sys.stdin], [], [], 0)
    return bool(ready)


def clamp_angle(angle: float) -> float:
    return float(max(bank.MIN_ANGLE, min(bank.MAX_ANGLE, angle)))


class BankSession:
    def __init__(self) -> None:
        n = len(bank.MOTOR_IDS)
        self.n = n
        self.goal = [0.0] * n
        self.origin = [0.0] * n
        self.ramp_started = [0.0] * n
        self.torque_on = False
        self.motor = MotorMessages(
            coms_port=bank.TEENSEY_COMMS_PORT,
            coms_freq=bank.MOTOR_COMS_RATE,
            motor_ids=list(bank.MOTOR_IDS),
            min_angles=[bank.MIN_ANGLE] * n,
            max_angles=[bank.MAX_ANGLE] * n,
            serial_baudrate=bank.TEENSEY_COMMS_BAUD,
            motor_types=[bank.MOTOR_TYPE] * n,
            logger=None,
        )

    def read_state(self):
        try:
            angles, vels, torques, temps, errors = self.motor.get_motor_states()
        except Exception as exc:
            print(f"Motor read failed: {exc}")
            zeros = [0.0] * self.n
            return zeros, zeros, zeros, zeros, [True] * self.n
        flags = [bool(errors and errors[i]) for i in range(self.n)]
        return (
            [float(angles[i]) for i in range(self.n)],
            [float(vels[i]) for i in range(self.n)],
            [float(torques[i]) for i in range(self.n)],
            [float(temps[i]) for i in range(self.n)],
            flags,
        )

    def command_angles(self, now: float) -> list[float]:
        angles = []
        for i in range(self.n):
            if bank.RAMP_S <= 0.0:
                angles.append(self.goal[i])
                continue
            progress = (now - self.ramp_started[i]) / bank.RAMP_S
            if progress >= 1.0:
                angles.append(self.goal[i])
            else:
                angles.append(self.origin[i] + (self.goal[i] - self.origin[i]) * progress)
        return angles

    def reference(self, now: float):
        return [
            [angle, bank.VEL_FF, bank.TORQUE_FF, bank.KP, bank.KD]
            for angle in self.command_angles(now)
        ]

    def send(self, now: float, threading: bool) -> None:
        self.motor.set_control_reference(self.reference(now), threading=threading)

    def set_goal(self, index: int, angle: float, now: float) -> None:
        current = self.command_angles(now)[index]
        self.origin[index] = current
        self.ramp_started[index] = now
        self.goal[index] = clamp_angle(angle)

    def hold_measured(self, now: float) -> None:
        angles, _vels, _torques, _temps, errors = self.read_state()
        for i in range(self.n):
            angle = self.goal[i] if errors[i] else clamp_angle(angles[i])
            self.origin[i] = angle
            self.goal[i] = angle
            self.ramp_started[i] = now - bank.RAMP_S

    def apply_limits(self) -> None:
        n = self.n
        self.motor.set_control_mode(["operation"] * n)
        self.motor.set_max_speed_PP([bank.MAX_SPEED] * n)
        self.motor.set_max_CSP_speed([bank.MAX_SPEED] * n)
        self.motor.set_max_accel([bank.MAX_ACCEL] * n)
        self.motor.set_max_torque([bank.MAX_TORQUE] * n)
        self.motor.set_current_limit([bank.CURRENT_LIMIT] * n)

    def boot(self) -> None:
        print("Connecting. Saved homes are not changed.")
        self.motor.stop_motors()
        self.motor.set_zero_sta_mode(0x01)
        time.sleep(0.3)
        self.motor.zero_motors([False] * self.n)
        self.apply_limits()
        self.motor.reset_over_torque_timers()
        idle = []
        for motor_id in bank.MOTOR_IDS:
            idle.extend(MotorMessages._read_position_msg(motor_id))
        self.motor.communicator.set_data_to_send(idle)
        self.motor.communicator.start()

        angles = [0.0] * self.n
        errors = [True] * self.n
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            angles, _vels, _torques, temps, errors = self.read_state()
            if all(not errors[i] and temps[i] > 0.0 for i in range(self.n)):
                break
            time.sleep(0.05)

        now = time.monotonic()
        for i in range(self.n):
            angle = 0.0 if errors[i] else clamp_angle(angles[i])
            self.origin[i] = angle
            self.goal[i] = angle
            self.ramp_started[i] = now - bank.RAMP_S
            if errors[i]:
                print(f"Motor {i + 1} (CAN {bank.MOTOR_IDS[i]:#x}) has no reading. Holding 0 rad.")

        self.motor.start_motors()
        time.sleep(0.1)
        self.send(time.monotonic(), threading=True)
        self.torque_on = True
        time.sleep(0.3)
        self.print_status()
        print(
            f"Shared gains: kp={bank.KP:g}  kd={bank.KD:g}  "
            f"t_ff={bank.TORQUE_FF:g} N·m  ramp={bank.RAMP_S:g} s"
        )
        print(HELP)

    def print_status(self) -> None:
        now = time.monotonic()
        angles, vels, torques, temps, errors = self.read_state()
        commands = self.command_angles(now)
        state = "ON " if self.torque_on else "OFF"
        print(f"{state}  kp={bank.KP:g}  kd={bank.KD:g}  t_ff={bank.TORQUE_FF:g}")
        for i in range(self.n):
            err = "COMMS ERROR" if errors[i] else "ok"
            print(
                f"  motor {i + 1}  CAN {bank.MOTOR_IDS[i]:#04x}  "
                f"cmd={commands[i]:+.3f}  goal={self.goal[i]:+.3f}  "
                f"angle={angles[i]:+.3f} rad  vel={vels[i]:+.3f}  "
                f"torque={torques[i]:+.3f} Nm  temp={temps[i]:.1f} C  {err}"
            )

    def handle(self, line: str) -> bool:
        parts = line.strip().split()
        if not parts:
            self.print_status()
            return True
        cmd = parts[0].lower()
        now = time.monotonic()

        if cmd in ("quit", "exit", "q"):
            return False
        if cmd == "help":
            print(HELP)
            return True
        if cmd == "status":
            self.print_status()
            return True
        if cmd == "hold":
            self.hold_measured(now)
            if self.torque_on:
                self.send(now, threading=True)
            print("Holding the measured angles.")
            return True
        if cmd == "off":
            self.motor.stop_motors()
            self.torque_on = False
            print("Torque off.")
            return True
        if cmd == "on":
            self.hold_measured(now)
            self.apply_limits()
            self.motor.start_motors()
            if not self.motor.communicator.running:
                self.motor.communicator.start()
            self.send(time.monotonic(), threading=True)
            self.torque_on = True
            print("Torque on. Holding the measured angles.")
            return True
        if cmd == "kp" and len(parts) == 2:
            bank.KP = float(parts[1])
            print(f"kp = {bank.KP:g} on every motor")
            return True
        if cmd == "kd" and len(parts) == 2:
            bank.KD = float(parts[1])
            print(f"kd = {bank.KD:g} on every motor")
            return True
        if cmd == "tff" and len(parts) == 2:
            bank.TORQUE_FF = float(parts[1])
            print(f"t_ff = {bank.TORQUE_FF:g} N·m on every motor")
            return True
        if cmd in ("1", "2", "3") and len(parts) == 2:
            index = int(cmd) - 1
            if index >= self.n:
                print(f"This bank has {self.n} motors.")
                return True
            angle = clamp_angle(float(parts[1]))
            self.set_goal(index, angle, now)
            print(
                f"Motor {index + 1} ramping to {self.goal[index]:+.3f} rad "
                f"over {bank.RAMP_S:g} s."
            )
            return True

        print(f"Unknown command: {line!r}. Type help")
        return True

    def shutdown(self) -> None:
        print("Stopping motors...")
        try:
            self.motor.stop_motors()
        except Exception as exc:
            print(f"Stop command failed: {exc}")


def main() -> None:
    ids = ", ".join(f"{motor_id:#x}" for motor_id in bank.MOTOR_IDS)
    print("Motor bank, operation mode")
    print(f"Port {bank.TEENSEY_COMMS_PORT}   CAN {ids}   {bank.MOTOR_TYPE}")
    names = [port.device for port in list_ports.comports()]
    if bank.TEENSEY_COMMS_PORT not in names:
        print(f"{bank.TEENSEY_COMMS_PORT} is not plugged in.")
        print("Edit TEENSEY_COMMS_PORT in source/beginner_config.py.")
        for port in list_ports.comports():
            print(f"  {port.device:8}  {port.description}")
        return

    session = BankSession()
    try:
        session.boot()
        period = 1.0 / bank.MOTOR_COMS_RATE
        next_tick = time.monotonic()
        last_print = 0.0
        while True:
            now = time.monotonic()
            if session.torque_on:
                session.send(now, threading=True)
            if now - last_print > 1.0:
                session.print_status()
                last_print = now
            if command_waiting():
                line = input("\ncommand> ")
                try:
                    if not session.handle(line):
                        break
                except ValueError:
                    print("That number did not parse. Example: 1 0.4")
            next_tick += period
            pause = next_tick - time.monotonic()
            if pause > 0:
                time.sleep(pause)
            elif time.monotonic() - next_tick > period:
                next_tick = time.monotonic()
    except KeyboardInterrupt:
        print("\nCtrl+C received.")
    finally:
        session.shutdown()


if __name__ == "__main__":
    main()
