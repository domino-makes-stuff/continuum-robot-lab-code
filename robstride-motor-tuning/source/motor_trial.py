"""Run one step trial and write the CSV plus the Excel chart. No command prompt."""

from __future__ import annotations

import sys
import time
from pathlib import Path

from serial.tools import list_ports

sys.path.insert(0, str(Path(__file__).resolve().parent))

import beginner_config as cfg
import lab_excel
from RobstrideMotorMessagesClass_V6 import MotorMessages


def run_step_trial(
    *,
    mode: str,
    target_rad: float,
    load_kg: float,
    kp: float,
    kd: float,
    ki: float,
    t_ff: float,
    v_ff: float,
    max_speed: float,
    max_accel: float,
    lab_window_s: float,
    capture_s: float,
    ramp_s: float = 0.0,
    collect_data: bool = True,
) -> None:
    mode = mode.upper()
    target_rad = float(max(cfg.TRAINING_MIN_ANGLE, min(cfg.TRAINING_MAX_ANGLE, target_rad)))
    names = [port.device for port in list_ports.comports()]
    print(f"{mode} step to {target_rad:.3f} rad")
    print(f"Port {cfg.TEENSEY_COMMS_PORT}   CAN {cfg.CAN_ID:#x}   {cfg.MOTOR_TYPE}")
    if cfg.TEENSEY_COMMS_PORT not in names:
        print(f"{cfg.TEENSEY_COMMS_PORT} is not plugged in.")
        print("Edit TEENSEY_COMMS_PORT in source/beginner_config.py.")
        for port in list_ports.comports():
            print(f"  {port.device:8}  {port.description}")
        return

    motor = MotorMessages(
        coms_port=cfg.TEENSEY_COMMS_PORT,
        coms_freq=cfg.MOTOR_COMS_RATE,
        motor_ids=[cfg.CAN_ID],
        min_angles=[cfg.TRAINING_MIN_ANGLE],
        max_angles=[cfg.TRAINING_MAX_ANGLE],
        serial_baudrate=cfg.TEENSEY_COMMS_BAUD,
        motor_types=[cfg.MOTOR_TYPE],
        logger=None,
    )
    internal = "CSP" if mode == "CSP" else "operation"

    def reference(angle: float):
        if mode == "CSP":
            return [angle]
        return [[angle, v_ff, t_ff, kp, kd]]

    def read_state():
        try:
            angles, vels, torques, temps, errors = motor.get_motor_states()
        except Exception as exc:
            print(f"Motor read failed: {exc}")
            return 0.0, 0.0, 0.0, 0.0, True
        return angles[0], vels[0], torques[0], temps[0], bool(errors and errors[0])

    print("Connecting. Saved home is not changed.")
    try:
        motor.stop_motors()
        motor.set_zero_sta_mode(0x01)
        time.sleep(0.3)
        motor.zero_motors([False])
        motor.set_control_mode([internal])
        motor.set_max_speed_PP([max_speed])
        motor.set_max_CSP_speed([max_speed])
        motor.set_max_accel([max_accel])
        motor.set_max_torque([cfg.TRAINING_MAX_TORQUE])
        motor.set_current_limit([cfg.TRAINING_CURRENT_LIMIT])
        motor.set_loc_kp([kp if mode == "CSP" else cfg.CSP_LOC_KP])
        motor.set_vel_kp([kd if mode == "CSP" else cfg.CSP_VEL_KP])
        motor.set_vel_ki([ki if mode == "CSP" else 0.0])
        motor.set_vel_filter_gain([cfg.CSP_VEL_FILTER])
        motor.communicator.start()

        angle, error = 0.0, True
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            angle, _vel, _torque, temp, error = read_state()
            if not error and temp > 0.0:
                break
            time.sleep(0.05)
        hold = angle if not error else 0.0
        motor.reset_over_torque_timers()
        motor.start_motors()
        motor.set_control_reference(reference(hold), threading=False)
        time.sleep(0.4)
        start_angle, _vel, _torque, _temp, error = read_state()
        if error:
            start_angle = hold
        if ramp_s > 0.0:
            print(
                f"Holding {start_angle:+.3f} rad, then ramping to "
                f"{target_rad:+.3f} rad over {ramp_s:.2f} s."
            )
        else:
            print(f"Holding {start_angle:+.3f} rad, then stepping to {target_rad:+.3f} rad.")

        def command_angle(t_rel: float) -> float:
            if ramp_s <= 0.0 or t_rel >= ramp_s:
                return target_rad
            return start_angle + (target_rad - start_angle) * (t_rel / ramp_s)

        rows: list[dict] = []
        period = 1.0 / cfg.MOTOR_COMS_RATE
        t0 = time.monotonic()
        next_tick = t0
        while True:
            now = time.monotonic()
            t_rel = now - t0
            command = command_angle(t_rel)
            if mode == "CSP" and ramp_s <= 0.0:
                instruction = lab_excel.accel_limited_angle(
                    start_angle, target_rad, max_speed, max_accel, t_rel
                )
            else:
                instruction = command
            motor.set_control_reference(reference(command), threading=True)
            measured, vel, torque, temp, err = read_state()
            if not collect_data:
                if t_rel >= capture_s:
                    break
                next_tick += period
                pause = next_tick - time.monotonic()
                if pause > 0:
                    time.sleep(pause)
                continue
            rows.append({
                "t_s": round(t_rel, 4),
                "command_rad": command,
                "instruction_rad": instruction,
                "measured_rad": measured,
                "error_rad": measured - command,
                "vel_rad_s": vel,
                "torque_Nm": torque,
                "command_deg": command * 180.0 / 3.141592653589793,
                "measured_deg": measured * 180.0 / 3.141592653589793,
                "lift_cm": measured * cfg.PULLEY_RADIUS_M * 100.0,
                "temp_C": temp,
                "comms_error": int(err),
                "event": "start" if not rows else "",
                "mode": mode,
                "load_kg": load_kg,
                "kp": kp,
                "kd": kd,
                "ki": ki,
                "t_ff": t_ff,
                "v_ff": v_ff,
                "max_speed": max_speed,
                "max_accel": max_accel,
                "ramp_s": ramp_s,
            })
            if t_rel >= capture_s:
                break
            next_tick += period
            pause = next_tick - time.monotonic()
            if pause > 0:
                time.sleep(pause)

        meta = {
            "name": (
                f"{mode}_{'ramp' if ramp_s > 0.0 else 'step'}{ramp_s:g}"
                f"_to{target_rad:.2f}_kp{kp:g}_kd{kd:g}_ki{ki:g}_tff{t_ff:g}_load{load_kg:g}kg"
            ),
            "mode": mode,
            "motion": "ramp" if ramp_s > 0.0 else "step",
            "load_kg": load_kg,
            "gravity_torque_Nm": lab_excel.gravity_torque(load_kg),
            "target_rad": target_rad,
            "lab_window_s": lab_window_s,
            "capture_s": capture_s,
            "kp": kp,
            "kd": kd,
            "ki": ki,
            "t_ff": t_ff,
            "v_ff": v_ff,
            "max_speed": max_speed,
            "max_accel": max_accel,
            "notes": "",
        }
        if not collect_data:
            print("Data collection is off. No CSV written.")
        else:
            path, metrics, sheet = lab_excel.save_trial(rows, meta)
            csv_name = meta["name"] + ".csv"
            print(f"Saved sheet '{sheet}' in {path}")
            print(f"CSV: {lab_excel.data_dir(mode) / csv_name}")
            print(lab_excel.format_metrics(metrics, lab_window_s))
            print("Close that workbook before the next run, or a second file is written.")
            try:
                import plot_sweeps
                for picture in plot_sweeps.update(mode):
                    print(f"Plot: {picture}")
            except Exception as exc:
                print(f"Plot update failed: {exc}")
    finally:
        print("Stopping motor...")
        try:
            motor.stop_motors()
        except Exception as exc:
            print(f"Stop command failed: {exc}")
