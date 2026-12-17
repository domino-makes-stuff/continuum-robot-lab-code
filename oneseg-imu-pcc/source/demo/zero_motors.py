"""
3-motor + IMU — keyboard PCC home capture
=========================================

1. Read the current encoders. That reading is the home.
2. Command that same angle (relative displacement 0) so the pulleys do not move.
3. Ramp t_ff from 0 to 0.5 N·m so the cables go taut.
4. Enter saves ``home_position.txt``. X / Esc quits without saving.

Requires firmware: Teensy_3motor_IMU.ino (52-byte replies).

Run from this folder:
  python zero_motors.py
"""

from __future__ import annotations

import ctypes
import math
import signal
import sys
import time
from pathlib import Path

import numpy as np

# =============================================================================
# USER SETTINGS
# =============================================================================

COM_PORT = "COM14"
SERIAL_BAUD = 2_000_000
COM_FREQ_HZ = 400

MOTOR_IDS = [0x01, 0x02, 0x03]

# True: zero stiffness and pretension so the tendons can be bent by hand.
# IMU lines still print. Enter will not overwrite the saved home.
SLACK_FOR_IMU_TEST = False

OPERATION_KP = 0.0 if SLACK_FOR_IMU_TEST else 10.0
OPERATION_KD = 0.0 if SLACK_FOR_IMU_TEST else 0.31
T_FF_NM = [0.5, 0.5, 0.5]
T_FF_RAMP_S = 3.0
V_SET_RAD_S = [0.0, 0.0, 0.0]

SEGMENT_LENGTH_MM = 230.0  # deformable length only
PCC_CABLE_OFFSET_MM = 8.0    # tendon hole to backbone center
PCC_R_PULLEY_MM = 14.5
SLACK_SCALE = 1.0

# Curvature rate while an arrow key is held (1/m per second).
KAPPA_RATE = 8.0
# 170 deg over SEGMENT_LENGTH_MM. Magnitude is limited, so two keys at once stay inside this.
KAPPA_LIMIT = math.radians(170.0) / (SEGMENT_LENGTH_MM * 1e-3)
TELEMETRY_WARMUP_S = 2.0
PRINT_INTERVAL_S = 0.25
SHUTDOWN_T_FF_RAMP_S = 2.0

HOME_OUTPUT_FILE = "home_position.txt"
HOME_NOTES = "Taut home, zero encoder displacement"

# =============================================================================

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parents[1]
HOME_DIR = ROOT / "home"
_LIB = ROOT / "source" / "pkgqdd"
if str(_LIB) not in sys.path:
    sys.path.insert(0, str(_LIB))

from RobstrideMotorMessagesClass import MotorMessages  # noqa: E402
from pcc_centerline import average_quaternions, reconstruct_centerline  # noqa: E402
from pcc_kinematics import PCCParameters, slack_scale_vec, target_abs_enc_from_kappa  # noqa: E402
from rs05_drive_tuning import apply_drive_tuning  # noqa: E402
from soft_t_ff_release import ramp_t_ff_to_zero  # noqa: E402
from stack import (  # noqa: E402
    build_ocm_stream,
    configure_imu_telemetry,
    latest_telemetry,
)
from three_motor_home import default_home_path, save_three_motor_home  # noqa: E402

pi = np.pi
num_motors = len(MOTOR_IDS)

# Win32 virtual-key codes (GetAsyncKeyState — works even with no stdin focus steal)
_VK = {
    "UP": 0x26,
    "DOWN": 0x28,
    "LEFT": 0x25,
    "RIGHT": 0x27,
    "R": 0x52,
    "X": 0x58,
    "ESC": 0x1B,
    "RETURN": 0x0D,
}

_t_ff = np.asarray(T_FF_NM, dtype=float).reshape(-1)
_v_set = np.asarray(V_SET_RAD_S, dtype=float).reshape(-1)
if _t_ff.size == 1:
    _t_ff = np.full(num_motors, float(_t_ff[0]))
if _v_set.size == 1:
    _v_set = np.full(num_motors, float(_v_set[0]))


class _WinKeyHeld:
    def __init__(self, vk: int) -> None:
        self._vk = int(vk)
        self._user32 = ctypes.windll.user32 if sys.platform == "win32" else None

    def down(self) -> bool:
        if self._user32 is None:
            return False
        return bool(self._user32.GetAsyncKeyState(self._vk) & 0x8000)


class _WinKeyEdge:
    def __init__(self, vk: int) -> None:
        self._held = _WinKeyHeld(vk)
        self._prev = False

    def pressed(self) -> bool:
        now = self._held.down()
        edge = now and not self._prev
        self._prev = now
        return edge


def _build_stream(
    ctrl: MotorMessages,
    pos_rad: np.ndarray,
    *,
    t_ff=None,
    kp=None,
    kd=None,
) -> list[int]:
    return build_ocm_stream(
        ctrl,
        pos_rad,
        t_ff=_t_ff if t_ff is None else t_ff,
        v_set=_v_set,
        kp=OPERATION_KP if kp is None else kp,
        kd=OPERATION_KD if kd is None else kd,
    )


def main() -> None:
    if sys.platform != "win32":
        raise SystemExit("zero_motors.py keyboard capture requires Windows (GetAsyncKeyState).")

    out_path = HOME_DIR / HOME_OUTPUT_FILE

    quit_flag = False

    def _on_sigint(_sig=None, _frame=None) -> None:
        nonlocal quit_flag
        quit_flag = True

    signal.signal(signal.SIGINT, _on_sigint)

    print("Taut home capture — no encoder displacement")
    print(f"  Motors: {[f'0x{m:02X}' for m in MOTOR_IDS]}")
    print(f"  t_ff ramps 0 → {_t_ff.tolist()} N·m   Kp={OPERATION_KP}  Kd={OPERATION_KD}")
    print(f"  Will save to: {out_path}")
    print("  Enter = save home_position.txt    X/Esc = quit without saving")
    print()

    ctrl = MotorMessages(
        ComsPort=COM_PORT,
        Coms_Freq=float(COM_FREQ_HZ),
        Motor_ids=MOTOR_IDS,
        InitialAnglesOffsets=[0.0] * num_motors,
        minAngles=[-20 * pi] * num_motors,
        maxAngles=[20 * pi] * num_motors,
        MotorType="RS05",
        baudrate=int(SERIAL_BAUD),
        log_Coms_freq=False,
    )
    ctrl.communicator.verbose = False
    configure_imu_telemetry(ctrl, n_motors=num_motors)

    last_enc = np.zeros(num_motors, dtype=np.float64)
    last_trq = np.full(num_motors, np.nan, dtype=np.float64)
    hold = np.zeros(num_motors, dtype=np.float64)
    aborted = False
    soft_done = False
    saw_telem = False

    save_edge = _WinKeyEdge(_VK["RETURN"])
    x_edge = _WinKeyEdge(_VK["X"])
    esc_edge = _WinKeyEdge(_VK["ESC"])

    def _soft_quit(hold_pose: np.ndarray) -> None:
        nonlocal soft_done
        if soft_done:
            return
        soft_done = True
        print("\nSoft-releasing t_ff…")
        try:
            ramp_t_ff_to_zero(
                ctrl,
                hold_pose,
                t_ff_start=_t_ff,
                duration_s=float(SHUTDOWN_T_FF_RAMP_S),
                com_freq_hz=float(COM_FREQ_HZ),
                build_stream=_build_stream,
            )
        except Exception as exc:
            print(f"  WARNING: soft release failed ({exc})")

    try:
        if SLACK_FOR_IMU_TEST:
            print("IMU test: motors slack (Kp=0, Kd=0, t_ff=0). Bend by hand. X quits. Enter does not save.")
        print("Enabling motors with zero torque so they do not move…")
        ctrl.StopMotors()
        time.sleep(0.05)
        ctrl.SetControlMode("operation")
        ctrl.ApplyFirmwareVelocityHeadroom()
        apply_drive_tuning(ctrl)
        ctrl.StartMotors()
        time.sleep(0.1)

        # Kp = 0 while the first samples arrive. A target of 0 must not drag the pulleys.
        ctrl.communicator.set_data_to_send(
            _build_stream(ctrl, hold, t_ff=np.zeros(num_motors), kp=0.0, kd=0.0)
        )
        ctrl.communicator.start()
        time.sleep(0.15)
        print(f"Reading encoders on {COM_PORT}…")

        dt = 1.0 / float(COM_FREQ_HZ)
        t0 = time.perf_counter()
        q0_samples: list[tuple[float, float, float, float]] = []
        enc_samples: list[np.ndarray] = []
        while time.perf_counter() - t0 < TELEMETRY_WARMUP_S:
            if quit_flag:
                break
            frame = latest_telemetry(ctrl, n_motors=num_motors)
            if frame is not None:
                last_enc[:] = frame.angles_rad
                last_trq[:] = frame.torques_nm
                enc_samples.append(last_enc.copy())
                q0_samples.append(frame.quaternion)
                saw_telem = True
            ctrl.communicator.set_data_to_send(
                _build_stream(ctrl, hold, t_ff=np.zeros(num_motors), kp=0.0, kd=0.0)
            )
            time.sleep(dt)
        if enc_samples:
            hold[:] = np.mean(np.stack(enc_samples), axis=0)
        q0 = (
            average_quaternions(q0_samples)
            if q0_samples
            else np.array([1.0, 0.0, 0.0, 0.0])
        )
        last_q = q0_samples[-1] if q0_samples else None

        if not saw_telem:
            print(
                "WARNING: no telemetry yet — check COM port, Teensy firmware "
                "(52-byte IMU reply), and MOTOR_IDS vs Teensy."
            )
        else:
            print(
                f"  Home encoder = {np.array2string(hold, precision=4)} rad"
            )
            print(
                f"  Target stays there (relative displacement 0). "
                f"Ramping t_ff 0 → {_t_ff.tolist()} N·m over {T_FF_RAMP_S:g} s."
            )

        n_steps = max(1, int(round(float(T_FF_RAMP_S) * float(COM_FREQ_HZ))))
        ramp_t0 = time.perf_counter()
        for step in range(n_steps + 1):
            if quit_flag or not saw_telem:
                break
            alpha = step / n_steps
            ctrl.communicator.set_data_to_send(
                _build_stream(ctrl, hold, t_ff=_t_ff * alpha)
            )
            frame = latest_telemetry(ctrl, n_motors=num_motors)
            if frame is not None:
                last_enc[:] = frame.angles_rad
                last_trq[:] = frame.torques_nm
                last_q = frame.quaternion
            wake = ramp_t0 + (step + 1) * (float(T_FF_RAMP_S) / n_steps)
            sleep_s = wake - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)
        if saw_telem and not quit_flag:
            print("Cables should be taut. Enter saves. X quits.")

        last_print = 0.0
        last_tick = time.perf_counter()

        while not quit_flag and saw_telem:
            if save_edge.pressed():
                print("\n  Enter — saving home.")
                break

            if x_edge.pressed() or esc_edge.pressed():
                print("\n  X/Esc — quitting without save.")
                aborted = True
                break

            ctrl.communicator.set_data_to_send(_build_stream(ctrl, hold, t_ff=_t_ff))

            frame = latest_telemetry(ctrl, n_motors=num_motors)
            if frame is not None:
                last_enc[:] = frame.angles_rad
                last_trq[:] = frame.torques_nm
                last_q = frame.quaternion
                saw_telem = True

            now = time.perf_counter()
            if now - last_print >= PRINT_INTERVAL_S:
                rel = last_enc - hold
                pose = ""
                if last_q is not None:
                    shape = reconstruct_centerline(q0, last_q, SEGMENT_LENGTH_MM, 2)
                    pose = (
                        f"  IMU θ={math.degrees(float(shape['theta'])):.1f}°"
                        f" φ={math.degrees(float(shape['phi'])):.1f}°"
                        f"  tip x={float(shape['x'][-1]):+.1f}"
                        f" y={float(shape['y'][-1]):+.1f} mm"
                    )
                print(
                    f"  rel_enc={np.array2string(rel, precision=4)} rad"
                    f"  trq={np.array2string(last_trq, precision=3)} N·m"
                    f"{pose}"
                )
                last_print = now

            wake = last_tick + dt
            sleep_s = wake - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)
            last_tick = max(wake, time.perf_counter())

        if quit_flag and not aborted:
            print("\nCtrl+C — quitting without save.")
            aborted = True

        if aborted:
            _soft_quit(last_enc.copy() if saw_telem else hold.copy())
        else:
            if not saw_telem:
                print("No encoder readings — home not saved.")
            else:
                rel = last_enc - hold
                pose_lines = ""
                if last_q is not None:
                    shape = reconstruct_centerline(q0, last_q, SEGMENT_LENGTH_MM, 2)
                    pose_lines = (
                        f"imu_quat_wxyz: {np.array2string(np.asarray(last_q), precision=6)}\n"
                        f"imu_theta_deg: {math.degrees(float(shape['theta'])):.4f}\n"
                        f"imu_phi_deg: {math.degrees(float(shape['phi'])):.4f}\n"
                        f"tip_x_mm: {float(shape['x'][-1]):.4f}\n"
                        f"tip_y_mm: {float(shape['y'][-1]):.4f}\n"
                    )
                text = (
                    f"notes: {HOME_NOTES}\n"
                    f"motor_ids: {[f'0x{m:02X}' for m in MOTOR_IDS]}\n"
                    f"abs_home_enc_rad: {hold.tolist()}\n"
                    f"encoder_at_save_rad: {last_enc.tolist()}\n"
                    f"current_rel_enc_rad: {rel.tolist()}\n"
                    f"torque_nm: {last_trq.tolist()}\n"
                    f"t_ff_nm: {_t_ff.tolist()}\n"
                    f"{pose_lines}"
                )
                out_path.write_text(text, encoding="utf-8")
                save_three_motor_home(
                    default_home_path(HOME_DIR),
                    motor_ids=MOTOR_IDS,
                    abs_home_enc_rad=hold,
                    notes=HOME_NOTES,
                    kappa1=0.0,
                    kappa2=0.0,
                )
                print(f"\nSaved home → {out_path}")
                print(f"  abs_home_enc_rad = {hold.tolist()}")
                print(f"  rel_enc_rad = {rel.tolist()}")
            _soft_quit(last_enc.copy() if saw_telem else hold.copy())

    except Exception as exc:
        print(f"\nERROR: {exc}")
        try:
            _soft_quit(last_enc.copy() if saw_telem else hold.copy())
        except Exception:
            pass
        raise
    finally:
        try:
            ctrl.communicator.running = False
        except Exception:
            pass
        time.sleep(0.1)
        try:
            ctrl.StopMotors()
        except Exception:
            pass
        try:
            ctrl.communicator.stop()
        except Exception:
            pass
        print("Done.")


if __name__ == "__main__":
    main()
