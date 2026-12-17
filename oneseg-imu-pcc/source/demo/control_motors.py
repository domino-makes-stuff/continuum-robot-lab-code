"""
3-motor + tip IMU trajectory control / telemetry
================================================

Part of ``OneSeg_IMU_PCC_Demo``. Dependencies live in ``source/pkgqdd``.

Firmware (flash once):
  source/firmware/Teensy_3motor_IMU/Teensy_3motor_IMU.ino

USB protocol (2 Mbaud) — motors and IMU on the same link:
  Host  -> Teensy: [0xAA][36 B motor OCM cmds]
  Teensy -> host:  [0xAA][36 B motor telemetry][16 B quaternion w,x,y,z LE]

This script:
  1. Loads ``home/three_motor_home.json`` (from ``zero_motors.py``) if present.
  2. Streams a **motor-position** trajectory you edit below (NOT kappa).
  3. Reads full Teensy telemetry each tick (motors + IMU) and reconstructs shape.
  4. Logs targets, encoders, torques, quaternions, and PCC (θ, φ, κ) to CSV.
  5. Always returns to saved home encoders on exit.

Edit ``build_position_trajectory()`` to send your own targets.

See ``USAGE.md`` and ``docs/PCC_MODEL.md``.

Run (from OneSeg_IMU_PCC_Demo):
  python source/demo/control_motors.py
"""

from __future__ import annotations

import csv
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

# =============================================================================
# USER SETTINGS
# =============================================================================

COM_PORT = "COM14"
SERIAL_BAUD = 2_000_000
COM_FREQ_HZ = 400

MOTOR_IDS = [0x01, 0x02, 0x03]

OPERATION_KP = 10.0
OPERATION_KD = 0.31
T_FF_NM = [1.0, 1.0, 1.0]
V_SET_RAD_S = [0.0, 0.0, 0.0]

SEGMENT_LENGTH_MM = 230.0  # deformable length only
NUM_CENTERLINE_POINTS = 40

USE_SAVED_HOME = True
HOME_FILE = None                    # None → home/three_motor_home.json
ZERO_MOTORS_ON_START = False        # only if USE_SAVED_HOME is False
RETURN_HOME_DURATION_S = 2.0
TELEMETRY_WARMUP_S = 2.0
IMU_CALIBRATION_S = 2.0
IMU_CALIBRATION_MIN_SAMPLES = 40
SAVE_CSV = True

# Demo trajectory parameters (edit / replace build_position_trajectory)
DEMO_DURATION_S = 8.0
DEMO_AMPLITUDE_RAD = 0.4            # motion on motor 0 relative to home

# =============================================================================

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parents[1]
HOME_DIR = ROOT / "home"
_LIB = ROOT / "source" / "pkgqdd"
if str(_LIB) not in sys.path:
    sys.path.insert(0, str(_LIB))

from RobstrideMotorMessagesClass import MotorMessages  # noqa: E402
from rs05_drive_tuning import apply_drive_tuning  # noqa: E402
from stack import (  # noqa: E402
    TelemetryFrame,
    build_ocm_stream,
    calibrate_q0_from_stream,
    configure_imu_telemetry,
    go_home,
    latest_telemetry,
    reconstruct_from_quat,
)
from three_motor_home import default_home_path, startup_abs_home  # noqa: E402

pi = np.pi
num_motors = len(MOTOR_IDS)

_t_ff = np.asarray(T_FF_NM, dtype=float).reshape(-1)
_v_set = np.asarray(V_SET_RAD_S, dtype=float).reshape(-1)
if _t_ff.size == 1:
    _t_ff = np.full(num_motors, float(_t_ff[0]))
if _v_set.size == 1:
    _v_set = np.full(num_motors, float(_v_set[0]))


def _build_stream(ctrl: MotorMessages, pos_rad: np.ndarray, *, t_ff=None) -> list[int]:
    return build_ocm_stream(
        ctrl,
        pos_rad,
        t_ff=_t_ff if t_ff is None else t_ff,
        v_set=_v_set,
        kp=OPERATION_KP,
        kd=OPERATION_KD,
    )


def build_position_trajectory(
    abs_home: np.ndarray,
    *,
    dt: float,
) -> tuple[np.ndarray, np.ndarray]:
    """
    Define motor target positions [rad] over time.

    Returns
    -------
    times : (N,) seconds
    targets : (N, 3) absolute encoder targets [rad]

    Replace this function with your own schedule. Targets are motor positions,
    not kappa.
    """
    duration = float(DEMO_DURATION_S)
    n = max(2, int(np.ceil(duration / dt)) + 1)
    times = np.arange(n, dtype=np.float64) * dt
    targets = np.tile(abs_home.reshape(1, -1), (n, 1))

    # Example: sinusoid on motor 0 about the saved home.
    amp = float(DEMO_AMPLITUDE_RAD)
    targets[:, 0] = abs_home[0] + amp * np.sin(2.0 * pi * times / max(duration, 1e-6))
    return times, targets


def _print_frame(
    t_s: float,
    target: np.ndarray,
    frame: TelemetryFrame | None,
    shape: dict | None,
) -> None:
    if frame is None:
        print(f"t={t_s:6.2f}  (no telemetry yet)")
        return
    q = frame.quaternion
    extra = ""
    if shape is not None:
        extra = (
            f"  θ={np.degrees(shape['theta']):.1f}° "
            f"φ={np.degrees(shape['phi']):.1f}° "
            f"κ={shape['kappa']:.5f} rad/mm"
        )
    print(
        f"t={t_s:6.2f}  "
        f"tgt={np.array2string(target, precision=3)}  "
        f"enc={np.array2string(np.asarray(frame.angles_rad), precision=3)}  "
        f"q=[{q[0]:+.3f},{q[1]:+.3f},{q[2]:+.3f},{q[3]:+.3f}]"
        f"{extra}"
    )


def main() -> None:
    home_path = Path(HOME_FILE) if HOME_FILE else default_home_path(HOME_DIR)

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

    abs_home = startup_abs_home(
        ctrl,
        use_saved_home=USE_SAVED_HOME,
        home_file=home_path,
        zero_motors_on_start=ZERO_MOTORS_ON_START,
        n_motors=num_motors,
        motor_ids=MOTOR_IDS,
        script_dir=HOME_DIR,
    )
    print(f"Home encoders [rad]: {abs_home.tolist()}")
    if USE_SAVED_HOME:
        print(f"  (loaded from {home_path})")

    dt = 1.0 / float(COM_FREQ_HZ)
    times, targets = build_position_trajectory(abs_home, dt=dt)
    print(
        f"Streaming {len(times)} ticks ({times[-1]:.1f} s) @ {COM_FREQ_HZ} Hz on {COM_PORT}"
    )

    rows: list[list[object]] = []
    q0 = None

    try:
        ctrl.StopMotors()
        time.sleep(0.05)
        ctrl.SetControlMode("operation")
        ctrl.ApplyFirmwareVelocityHeadroom()
        apply_drive_tuning(ctrl)
        ctrl.StartMotors()
        time.sleep(0.1)

        ctrl.communicator.set_data_to_send(_build_stream(ctrl, abs_home))
        ctrl.communicator.start()
        time.sleep(0.15)

        t0 = time.perf_counter()
        saw = False
        while time.perf_counter() - t0 < TELEMETRY_WARMUP_S:
            ctrl.communicator.set_data_to_send(_build_stream(ctrl, abs_home))
            if latest_telemetry(ctrl, n_motors=num_motors) is not None:
                saw = True
            time.sleep(dt)
        print("  Telemetry OK." if saw else "  WARNING: no telemetry yet.")

        print(f"IMU calibrate ({IMU_CALIBRATION_S:g} s) — hold straight/home pose...")
        q0 = calibrate_q0_from_stream(
            ctrl,
            abs_home,
            duration_s=IMU_CALIBRATION_S,
            min_samples=IMU_CALIBRATION_MIN_SAMPLES,
            com_freq_hz=COM_FREQ_HZ,
            build_stream_fn=_build_stream,
            n_motors=num_motors,
        )
        print(f"  q0 = {np.array2string(q0, precision=4)}")

        last_print = 0.0
        last_tick = time.perf_counter()
        for i, t_s in enumerate(times):
            target = targets[i]
            ctrl.communicator.set_data_to_send(_build_stream(ctrl, target))
            frame = latest_telemetry(ctrl, n_motors=num_motors)

            shape = None
            if frame is not None and q0 is not None:
                shape = reconstruct_from_quat(
                    q0,
                    frame.quaternion,
                    arc_length_mm=SEGMENT_LENGTH_MM,
                    num_points=NUM_CENTERLINE_POINTS,
                )

            now = time.perf_counter()
            if now - last_print >= 0.25:
                _print_frame(float(t_s), target, frame, shape)
                last_print = now

            if SAVE_CSV and frame is not None:
                # Wall-clock ISO-8601 + run-relative time + targets + telem + PCC
                iso = datetime.now().isoformat(timespec="milliseconds")
                row: list[object] = [iso, float(t_s)]
                row.extend(float(x) for x in target.tolist())
                row.extend(float(x) for x in frame.angles_rad)
                row.extend(float(x) for x in frame.torques_nm)
                row.extend(float(x) for x in frame.quaternion)
                if shape is not None:
                    row.extend(
                        [
                            float(shape["theta"]),
                            float(shape["phi"]),
                            float(shape["kappa"]),
                        ]
                    )
                else:
                    row.extend([float("nan")] * 3)
                rows.append(row)

            wake = last_tick + dt
            sleep_s = wake - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)
            last_tick = max(wake, time.perf_counter())

    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        try:
            go_home(
                ctrl,
                abs_home,
                t_ff=_t_ff,
                v_set=_v_set,
                kp=OPERATION_KP,
                kd=OPERATION_KD,
                duration_s=RETURN_HOME_DURATION_S,
                com_freq_hz=COM_FREQ_HZ,
            )
        except Exception as exc:
            print(f"  WARNING: return-home failed ({exc})")
        try:
            ctrl.communicator.running = False
        except Exception:
            pass
        time.sleep(0.15)
        try:
            ctrl.StopMotors()
        except Exception:
            pass
        try:
            ctrl.communicator.stop()
        except Exception:
            pass

    if SAVE_CSV and rows:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_dir = ROOT / "data" / "csv"
        csv_dir.mkdir(parents=True, exist_ok=True)
        path = csv_dir / f"colleague_run_{stamp}.csv"
        # Column order matches USAGE.md "CSV log format".
        header = [
            "timestamp_iso",   # wall-clock local time, ISO-8601 with ms
            "time_s",          # seconds since trajectory start
        ]
        header += [f"target_rad_m{m}" for m in range(num_motors)]
        header += [f"enc_rad_m{m}" for m in range(num_motors)]
        header += [f"torque_nm_m{m}" for m in range(num_motors)]
        header += ["quat_w", "quat_x", "quat_y", "quat_z"]
        header += ["pcc_theta_rad", "pcc_phi_rad", "pcc_kappa_rad_per_mm"]
        with path.open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(rows)
        print(f"Saved CSV: {path}")


if __name__ == "__main__":
    main()
