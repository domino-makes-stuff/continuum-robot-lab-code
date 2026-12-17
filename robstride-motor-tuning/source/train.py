"""
Beginner trainer for one Robstride motor over Teensy serial-CAN.

Run from the project folder:
    python source/train.py

Stop source/simple_test_motion.py first (Ctrl+C in that window).
Only one Python program can use the Teensy at a time.

CSP trials are written to data/csp/csp_trials.xlsx.
OCM trials are written to data/ocm/ocm_trials.xlsx.
The sheet plots the measured angle on top of the desired path (dashed).
"""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import numpy as np
from serial.tools import list_ports

sys.path.insert(0, str(Path(__file__).resolve().parent))

import beginner_config as cfg
import lab_excel
from RobstrideMotorMessagesClass_V6 import MotorMessages

if sys.platform.startswith("win"):
    import msvcrt
else:
    msvcrt = None

HELP = """
Commands (type one, then Enter)
  help              show this list
  ports             list serial ports
  status            print the last motor reading
  hold              hold still at the current target
  sine              slow back-and-forth
  step 0.3          move to 0.3 rad, hold, and record a trial
  trial 1.0         same as step, named for the lab sheet
  ramp 0.5 1.0      smooth move to 0.5 rad over 1.0 s, and record
  mode csp          CSP: internal position controller (lab window 0.5 s)
  mode ocm          OCM / MIT: spring-damper (lab window 2 s)
  weight 1          tag the mass: 0, 1, or 3 kg
  kp 15             CSP: LOC_KP     OCM: spring kp
  kd 1.2            CSP: VEL_KP     OCM: damper kd
  ki 0              CSP only: VEL_KI. OCM has no Ki
  speed 1.5         CSP speed limit (rad/s)
  accel 6           CSP acceleration limit (rad/s^2)
  tff 0.34          OCM torque feedforward (Nm)
  vff 0             OCM velocity feedforward (rad/s)
  amp 0.2           sine amplitude (rad)
  record drag 8     record immediately for 8 s (drag test)
  mark drag         stamp the moment you pull or let go
  log name 6        name the next step/ramp and record for 6 s
  note power off    write an observation on the Notes sheet
  autolog off       stop recording every step while you tune
  autolog on        record step/ramp/trial again
  stop              disable motor torque
  start             enable motor again
  quit              stop motor and exit

Units: angle = radians, speed = rad/s, torque = Nm.
Positive angle is clockwise from your view and lifts the weight.
0.5 rad is about 29 degrees. Change one number at a time.
Close the xlsx in data/csp or data/ocm before a trial finishes, or a second file is written.
Ctrl+C also stops the motor.
"""


def list_serial_ports() -> None:
    print("\nSerial ports on this PC:")
    ports = list(list_ports.comports())
    if not ports:
        print("  (none found)")
        return
    for p in ports:
        print(f"  {p.device:8}  {p.description}")
    print("Use the Teensy port, not the USB-CAN Motor Studio adapter.\n")


def clamp_angle(angle: float) -> float:
    return float(np.clip(angle, cfg.TRAINING_MIN_ANGLE, cfg.TRAINING_MAX_ANGLE))


def parse_float(arg: str | None, example: str) -> float | None:
    if arg is None:
        print(example)
        return None
    try:
        return float(arg)
    except ValueError:
        print(example)
        return None


class Trainer:
    def __init__(self) -> None:
        self.mode = "CSP"
        self.csp_kp = cfg.CSP_LOC_KP
        self.csp_kd = cfg.CSP_VEL_KP
        self.csp_ki = cfg.CSP_VEL_KI
        self.ocm_kp = cfg.OCM_KP
        self.ocm_kd = cfg.OCM_KD
        self.max_speed = cfg.TRAINING_MAX_SPEED
        self.sine_amp = cfg.SINE_AMPLITUDE
        self.target = 0.0
        self.motion = "hold"
        self.sine_t0 = time.monotonic()
        self.accel = cfg.TRAINING_MAX_ACCEL
        self.tff = cfg.OCM_TORQUE_FF
        self.vff = cfg.OCM_VEL_FF
        self.load_kg = 0.0
        self.autolog = True
        self.ramp = None
        self.log_armed = None
        self.log_rows: list[dict] | None = None
        self.log_end = 0.0
        self.log_t0 = 0.0
        self.log_meta: dict | None = None
        self.profile = None
        self.notes = ""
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

    def lab_window(self) -> float:
        return cfg.CSP_LAB_WINDOW_S if self.mode == "CSP" else cfg.OCM_LAB_WINDOW_S

    def capture_seconds(self) -> float:
        return cfg.CSP_CAPTURE_S if self.mode == "CSP" else cfg.OCM_CAPTURE_S

    def gains(self) -> tuple[float, float]:
        if self.mode == "CSP":
            return self.csp_kp, self.csp_kd
        return self.ocm_kp, self.ocm_kd

    def apply_mode_gains(self) -> None:
        internal_mode = "CSP" if self.mode == "CSP" else "operation"
        self.motor.set_control_mode([internal_mode])
        self.motor.set_max_speed_PP([self.max_speed])
        self.motor.set_max_CSP_speed([self.max_speed])
        self.motor.set_max_accel([self.accel])
        self.motor.set_max_torque([cfg.TRAINING_MAX_TORQUE])
        self.motor.set_current_limit([cfg.TRAINING_CURRENT_LIMIT])
        self.motor.set_loc_kp([self.csp_kp])
        self.motor.set_vel_kp([self.csp_kd])
        self.motor.set_vel_ki([self.csp_ki])
        self.motor.set_vel_filter_gain([cfg.CSP_VEL_FILTER])

    def boot(self) -> None:
        print("Connecting to Teensy...")
        self.motor.stop_motors()
        self.motor.set_zero_sta_mode(0x01)
        time.sleep(0.5)
        if cfg.SET_CURRENT_POSE_AS_ZERO:
            print("WARNING: rewriting motor zero to the current pose")
            self.motor.zero_motors([True])
        else:
            self.motor.zero_motors([False])
        self.apply_mode_gains()
        self.motor.reset_over_torque_timers()
        self.motor.start_motors()
        self.send_reference(threading=False)
        time.sleep(0.5)
        self.motor.communicator.start()
        print("Motor enabled in CSP, holding target 0 rad.")
        print("If it did not hold, check COM port, Teensy wiring, and CAN ID.")
        print(HELP)

    def build_reference(self, angle: float):
        angle = clamp_angle(angle)
        self.target = angle
        if self.mode == "CSP":
            return [angle]
        return [[angle, self.vff, self.tff, self.ocm_kp, self.ocm_kd]]

    def send_reference(self, threading: bool) -> None:
        self.motor.set_control_reference(self.build_reference(self.target), threading=threading)

    def update_motion(self) -> None:
        if self.motion == "sine":
            t = time.monotonic() - self.sine_t0
            self.target = self.sine_amp * np.sin(2 * np.pi * cfg.SINE_FREQ_HZ * t)
        elif self.motion == "ramp" and self.ramp is not None:
            a0, a1, t0, dur = self.ramp
            s = min((time.monotonic() - t0) / dur, 1.0)
            self.target = a0 + (a1 - a0) * s * s * (3 - 2 * s)
            if s >= 1.0:
                self.motion = "hold"
        self.send_reference(threading=True)
        self.log_row()

    def read_state(self):
        try:
            angles, vels, torques, temps, errors = self.motor.get_motor_states()
        except Exception as exc:
            print(f"Motor read failed: {exc}")
            return 0.0, 0.0, 0.0, 0.0, True
        return angles[0], vels[0], torques[0], temps[0], bool(errors and errors[0])

    def arm_capture(self, name: str, seconds: float, reason: str) -> None:
        self.log_armed = (name, seconds, reason)
        print(f"Armed '{name}' for {seconds:.2f} s. It starts on the next step, ramp, or record.")

    def arm_default(self, reason: str, target: float, force: bool = False) -> None:
        if self.log_armed is not None:
            name, seconds, _reason = self.log_armed
            self.log_armed = (name, seconds, reason)
            return
        if not self.autolog and not force:
            return
        kp, kd = self.gains()
        name = (
            f"{self.mode}_{reason}_to{target:.2f}"
            f"_kp{kp:g}_kd{kd:g}_ki{self.csp_ki:g}"
            f"_acc{self.accel:g}_load{self.load_kg:g}kg"
        )
        self.log_armed = (name, self.capture_seconds(), reason)

    def start_log_if_armed(self, reason: str | None = None) -> None:
        if self.log_armed is None:
            return
        if self.log_rows is not None:
            self.stop_log()
        name, seconds, armed_reason = self.log_armed
        self.log_armed = None
        if reason is not None:
            armed_reason = reason
        angle, _vel, _torque, _temp, _err = self.read_state()
        kind = "trapezoid" if armed_reason == "step" and self.mode == "CSP" else "command"
        self.profile = {
            "kind": kind,
            "start": angle,
            "goal": self.target,
        }
        self.log_rows = []
        self.log_t0 = time.monotonic()
        self.log_end = self.log_t0 + seconds
        self.notes = ""
        kp, kd = self.gains()
        self.log_meta = {
            "name": name,
            "mode": self.mode,
            "motion": armed_reason,
            "load_kg": self.load_kg,
            "gravity_torque_Nm": lab_excel.gravity_torque(self.load_kg),
            "target_rad": self.target,
            "lab_window_s": self.lab_window(),
            "capture_s": seconds,
            "kp": kp,
            "kd": kd,
            "ki": self.csp_ki,
            "t_ff": self.tff,
            "v_ff": self.vff,
            "max_speed": self.max_speed,
            "max_accel": self.accel,
            "notes": "",
        }
        print(f"Recording '{name}' for {seconds:.2f} s (lab window {self.lab_window():.2f} s)")
        self.log_row(event="start")

    def instruction_at(self, t_rel: float) -> float:
        if self.profile is None or self.profile["kind"] == "command":
            return self.target
        return lab_excel.accel_limited_angle(
            self.profile["start"],
            self.profile["goal"],
            self.max_speed,
            self.accel,
            t_rel,
        )

    def log_row(self, event: str = "") -> None:
        if self.log_rows is None or self.log_meta is None:
            return
        now = time.monotonic()
        t_rel = now - self.log_t0
        angle, vel, torque, temp, error = self.read_state()
        command = self.target
        instruction = self.instruction_at(t_rel)
        kp, kd = self.gains()
        self.log_rows.append({
            "t_s": round(t_rel, 4),
            "command_rad": command,
            "instruction_rad": instruction,
            "measured_rad": angle,
            "error_rad": angle - command,
            "vel_rad_s": vel,
            "torque_Nm": torque,
            "command_deg": math.degrees(command),
            "measured_deg": math.degrees(angle),
            "lift_cm": angle * cfg.PULLEY_RADIUS_M * 100.0,
            "temp_C": temp,
            "comms_error": int(error),
            "event": event,
            "mode": self.mode,
            "load_kg": self.load_kg,
            "kp": kp,
            "kd": kd,
            "ki": self.csp_ki,
            "t_ff": self.tff,
            "v_ff": self.vff,
            "max_speed": self.max_speed,
            "max_accel": self.accel,
        })
        if now >= self.log_end:
            self.stop_log()

    def stop_log(self) -> None:
        if self.log_rows is None or self.log_meta is None:
            return
        rows = self.log_rows
        meta = self.log_meta
        meta["notes"] = self.notes
        self.log_rows = None
        self.log_meta = None
        self.profile = None
        if not rows:
            print("Log was empty. Nothing saved.")
            return
        try:
            path, metrics, sheet = lab_excel.save_trial(rows, meta)
        except Exception as exc:
            print(f"Spreadsheet save failed: {exc}")
            return
        print(f"Saved sheet '{sheet}' in {path}")
        print(lab_excel.format_metrics(metrics, meta["lab_window_s"]))

    def mark(self, label: str) -> None:
        if self.log_rows is None:
            print("Nothing is recording. Type:  record drag 8")
            return
        self.log_row(event=label)
        if self.log_rows:
            print(f"Marked '{label}' at t={self.log_rows[-1]['t_s']:.2f} s")
        else:
            print(f"Marked '{label}' as the capture ended.")

    def print_status(self) -> None:
        angle, vel, torque, temp, error = self.read_state()
        err = "COMMS ERROR" if error else "ok"
        recording = "REC" if self.log_rows is not None else "   "
        print(
            f"{recording} mode={self.mode:3}  motion={self.motion:4}  "
            f"target={self.target:+.3f} rad  "
            f"angle={angle:+.3f} rad  "
            f"vel={vel:+.3f} rad/s  "
            f"torque={torque:+.3f} Nm  "
            f"temp={temp:.1f} C  load={self.load_kg:g} kg  {err}"
        )
        if self.mode == "CSP":
            print(
                f"  CSP gains: LOC_KP={self.csp_kp}  VEL_KP={self.csp_kd}  "
                f"VEL_KI={self.csp_ki}  speed_lim={self.max_speed}  accel_lim={self.accel}"
            )
        else:
            print(
                f"  OCM/MIT gains: kp={self.ocm_kp}  kd={self.ocm_kd}  "
                f"vel_ff={self.vff}  torque_ff={self.tff}"
            )

    def switch_mode(self, mode: str) -> None:
        mode = mode.upper()
        if mode == "OPERATION" or mode == "MIT":
            mode = "OCM"
        if mode not in ("CSP", "OCM"):
            print("Use: mode csp   or   mode ocm")
            return
        print(f"Switching to {mode}. Motor will disable briefly. Support the weight.")
        self.motor.stop_motors()
        time.sleep(0.2)
        self.mode = mode
        self.motion = "hold"
        self.apply_mode_gains()
        self.motor.reset_over_torque_timers()
        self.motor.start_motors()
        self.motor.communicator.start()
        self.send_reference(threading=False)
        print(f"Now in {mode}, holding {self.target:.3f} rad.")

    def restart_with_new_csp_gains(self) -> None:
        if self.mode != "CSP":
            return
        print("WARNING: the motor goes limp for a moment. Support the weight now.")
        self.switch_mode("CSP")

    def set_weight(self, kilograms: float) -> None:
        self.load_kg = max(0.0, kilograms)
        torque = lab_excel.gravity_torque(self.load_kg)
        print(f"Load tagged as {self.load_kg:g} kg.")
        if self.load_kg == 0:
            print("No hanging weight. Static error should stay near 0 if the cable is slack.")
        else:
            print(
                f"Once the cable is tight, gravity is about {torque:.3f} Nm. "
                f"Try tff {torque:.3f} and tff {-torque:.3f}. "
                "The sign that shrinks static error is the one that holds the weight."
            )

    def begin_move(self, reason: str, target: float, always: bool = False) -> None:
        self.arm_default(reason, target, force=always)
        self.start_log_if_armed(reason)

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
        elif cmd == "hold":
            self.motion = "hold"
            print(f"Holding {self.target:.3f} rad")
        elif cmd == "sine":
            self.motion = "sine"
            self.sine_t0 = time.monotonic()
            print(f"Sine: amp={self.sine_amp} rad, freq={cfg.SINE_FREQ_HZ} Hz. Type hold to stop.")
        elif cmd in ("step", "trial"):
            value = parse_float(arg, "Example: trial 1.0")
            if value is not None:
                self.motion = "hold"
                self.target = clamp_angle(value)
                self.begin_move("step", self.target, always=(cmd == "trial"))
                print(f"Step to {self.target:.3f} rad")
        elif cmd == "ramp":
            if len(parts) < 3:
                print("Example: ramp 0.5 1.0   (to 0.5 rad over 1.0 s)")
            else:
                goal = parse_float(parts[1], "Example: ramp 0.5 1.0")
                dur = parse_float(parts[2], "Example: ramp 0.5 1.0")
                if goal is not None and dur is not None:
                    goal = clamp_angle(goal)
                    self.arm_default("ramp", goal)
                    self.ramp = (self.target, goal, time.monotonic(), max(dur, 0.05))
                    self.motion = "ramp"
                    self.start_log_if_armed("ramp")
                    print(f"Ramp to {goal:.3f} rad over {self.ramp[3]:.2f} s")
        elif cmd == "mode":
            if arg is None:
                print(f"Current mode: {self.mode}")
            else:
                self.switch_mode(arg)
        elif cmd == "weight":
            value = parse_float(arg, "Example: weight 1")
            if value is not None:
                self.set_weight(value)
        elif cmd == "kp":
            value = parse_float(arg, "Example: kp 15")
            if value is not None:
                if self.mode == "CSP":
                    self.csp_kp = value
                    self.restart_with_new_csp_gains()
                else:
                    self.ocm_kp = value
                    print(f"OCM kp set to {value} (takes effect on the next command)")
        elif cmd == "kd":
            value = parse_float(arg, "Example: kd 1.2")
            if value is not None:
                if self.mode == "CSP":
                    self.csp_kd = value
                    self.restart_with_new_csp_gains()
                else:
                    self.ocm_kd = value
                    print(f"OCM kd set to {value} (takes effect on the next command)")
        elif cmd == "ki":
            value = parse_float(arg, "Example: ki 0.2")
            if value is not None:
                self.csp_ki = value
                if self.mode == "CSP":
                    self.restart_with_new_csp_gains()
                else:
                    print("VEL_KI is a CSP setting. OCM/MIT uses kp, kd, and t_ff. Switch to CSP to apply Ki.")
        elif cmd == "speed":
            value = parse_float(arg, "Example: speed 1.5")
            if value is not None:
                self.max_speed = value
                if self.mode == "CSP":
                    self.restart_with_new_csp_gains()
                else:
                    print("Speed limit is mainly a CSP setting. OCM uses kp/kd instead.")
        elif cmd == "accel":
            value = parse_float(arg, "Example: accel 6")
            if value is not None:
                self.accel = value
                if self.mode == "CSP":
                    self.restart_with_new_csp_gains()
                else:
                    print("accel saved. It applies next time you switch to CSP.")
        elif cmd == "tff":
            value = parse_float(arg, "Example: tff 0.34")
            if value is not None:
                self.tff = float(np.clip(value, -cfg.TRAINING_MAX_TORQUE, cfg.TRAINING_MAX_TORQUE))
                print(f"OCM t_ff = {self.tff} Nm (used on the next command)")
        elif cmd == "vff":
            value = parse_float(arg, "Example: vff 0")
            if value is not None:
                self.vff = value
                print(f"OCM v_ff = {self.vff} rad/s (used on the next command)")
        elif cmd == "amp":
            value = parse_float(arg, "Example: amp 0.2")
            if value is not None:
                self.sine_amp = min(abs(value), cfg.TRAINING_MAX_ANGLE)
                print(f"Sine amplitude set to {self.sine_amp} rad")
        elif cmd == "record":
            if len(parts) < 3:
                print("Example: record drag 8")
            else:
                seconds = parse_float(parts[2], "Example: record drag 8")
                if seconds is not None:
                    self.log_armed = (parts[1], max(seconds, 0.2), "record")
                    self.start_log_if_armed("record")
        elif cmd == "log":
            if len(parts) < 3:
                print("Example: log csp_kp10 6")
            else:
                seconds = parse_float(parts[2], "Example: log csp_kp10 6")
                if seconds is not None:
                    self.arm_capture(parts[1], max(seconds, 0.2), "armed")
        elif cmd == "mark":
            label = " ".join(parts[1:]) if len(parts) > 1 else "mark"
            self.mark(label.replace(" ", "_"))
        elif cmd == "note":
            text = " ".join(parts[1:]).strip()
            if not text:
                print("Example: note power cycled, angle still 0.42")
            else:
                angle, _v, _t, _temp, _e = self.read_state()
                if self.log_meta is not None:
                    self.notes = (self.notes + " " + text).strip()
                try:
                    path = lab_excel.append_note(self.mode, angle, self.load_kg, text)
                    print(f"Note saved in {path.name}: {text}")
                except Exception as exc:
                    print(f"Could not save the note: {exc}")
        elif cmd == "autolog":
            if arg is None or arg.lower() in ("on", "yes", "1"):
                self.autolog = True
                print("step, trial, and ramp will each write a sheet.")
            else:
                self.autolog = False
                print("Auto log off. step and ramp will not record.")
                print("trial, record, and log still write a sheet.")
        elif cmd == "stop":
            self.motor.stop_motors()
            print("Motor stopped. Type start to enable again.")
        elif cmd == "start":
            self.apply_mode_gains()
            self.motor.start_motors()
            self.motor.communicator.start()
            self.send_reference(threading=False)
            print("Motor started.")
        else:
            print(f"Unknown command: {line!r}. Type help")
        return True

    def shutdown(self) -> None:
        self.stop_log()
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
    print("Robstride beginner trainer")
    print(
        f"Configured port: {cfg.TEENSEY_COMMS_PORT}   "
        f"CAN ID: {cfg.CAN_ID:#x}   type: {cfg.MOTOR_TYPE}"
    )
    list_serial_ports()
    names = [p.device for p in list_ports.comports()]
    if cfg.TEENSEY_COMMS_PORT not in names:
        print(f"WARNING: {cfg.TEENSEY_COMMS_PORT} is not plugged in right now.")
        print("Edit TEENSEY_COMMS_PORT in beginner_config.py, then run again.")
        print("Close simple_test_motion.py first if it is still running.\n")

    trainer = Trainer()
    try:
        trainer.boot()
        last_print = 0.0
        print("Type a command at any time, then Enter. Status prints twice a second.")
        while True:
            trainer.update_motion()
            now = time.monotonic()
            if now - last_print > 0.5:
                trainer.print_status()
                last_print = now
            if command_waiting():
                line = input("\ncommand> ")
                if not trainer.handle(line):
                    break
            time.sleep(0.02)
    except KeyboardInterrupt:
        print("\nCtrl+C received.")
    finally:
        trainer.shutdown()


if __name__ == "__main__":
    main()
