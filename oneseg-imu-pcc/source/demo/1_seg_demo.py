"""
1-segment IMU → PCC shape demo (with live 3-motor hold)
=======================================================

USB link carries **both** motor OCM commands and tip-IMU quaternions:

  Host  -> Teensy: [0xAA][36 B motor cmds]
  Teensy -> host:  [0xAA][36 B motor telemetry][16 B quat w,x,y,z LE]

This script:
  1. Holds the three RS05 motors at the saved home (or encoder zero).
  2. Calibrates straight-pose ``q0`` from the tip BNO085.
  3. Reconstructs the PCC centreline and displays it in OpenGL.

Firmware: ``firmware/Teensy_3motor_IMU/Teensy_3motor_IMU.ino``

Optional keyboard (console must have focus while the Qt window is open —
use the separate terminal focus, or run without caring about keys):
  Up/Down    : nudge kappa1
  Left/Right : nudge kappa2
  R          : reset kappa to (0, 0)
  H          : return to saved absolute home encoders
  Esc / Ctrl+C : soft-release and quit

Run (from this folder):
  python 1_seg_demo.py
"""

from __future__ import annotations

import ctypes
import math
import sys
import time
from pathlib import Path
from typing import Any, cast

import numpy as np

try:
    import pyqtgraph as pg
    import pyqtgraph.opengl as gl
    from pyqtgraph.Qt import QtCore, QtWidgets
except ImportError as e:
    raise SystemExit(
        "Missing PyQtGraph / Qt / OpenGL.\n"
        "  pip install -r requirements.txt\n"
        f"Original error: {e}"
    ) from e

# =============================================================================
# USER SETTINGS
# =============================================================================

# Leave this False until the motors are allowed to move.
# The IMU-only PCC window is imu_pcc_view.py.
MOTORS_ENABLED = True

COM_PORT = "COM14"
SERIAL_BAUD = 2_000_000
COM_FREQ_HZ = 400

MOTOR_IDS = [0x01, 0x02, 0x03]
OPERATION_KP = 10.0
OPERATION_KD = 0.31
T_FF_NM = [0.2, 0.2, 0.2]
V_SET_RAD_S = [0.0, 0.0, 0.0]

SEGMENT_LENGTH_MM = 230.0  # deformable length only
PCC_CABLE_OFFSET_MM = 8.0    # tendon hole to backbone center
NUM_CENTERLINE_POINTS = 40

USE_SAVED_HOME = True
HOME_FILE = None  # None → home/three_motor_home.json
ZERO_MOTORS_ON_START = False
IMU_CALIBRATION_S = 2.0
IMU_CALIBRATION_MIN_SAMPLES = 40
TELEMETRY_WARMUP_S = 1.5

LIVE_DISPLAY_HZ = 60.0
ENABLE_KEYBOARD_KAPPA = False
USE_JOYSTICK = True
# Local rates. Up/down changes how far it is bent. Left/right rotates that direction.
MAG_RATE = 20.0   # 1/m per second at full stick or a held arrow
PHI_RATE = 3.5    # rad/s, rotation of the bend direction
JOY_DEADZONE = 0.12
# Command cap matches the IMU cap: 160 deg over SEGMENT_LENGTH_MM.
KAPPA_LIMIT = math.radians(160.0) / (SEGMENT_LENGTH_MM * 1e-3)
MAX_IMU_BEND_DEG = 160.0

# =============================================================================

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parents[1]
HOME_DIR = ROOT / "home"
_LIB = ROOT / "source" / "pkgqdd"
if str(_LIB) not in sys.path:
    sys.path.insert(0, str(_LIB))

from RobstrideMotorMessagesClass import MotorMessages  # noqa: E402
from pcc_kinematics import PCCParameters, rel_enc_from_kappa  # noqa: E402
from rs05_drive_tuning import apply_drive_tuning  # noqa: E402
from stack import (  # noqa: E402
    TelemetryFrame,
    build_ocm_stream,
    calibrate_q0_from_stream,
    configure_imu_telemetry,
    latest_telemetry,
    reconstruct_from_quat,
)
from three_motor_home import default_home_path, startup_abs_home  # noqa: E402

# Windows key codes for optional kappa nudging
_VK = {
    "UP": 0x26,
    "DOWN": 0x28,
    "LEFT": 0x25,
    "RIGHT": 0x27,
    "W": 0x57,
    "A": 0x41,
    "S": 0x53,
    "D": 0x44,
    "R": 0x52,
    "H": 0x48,
    "ESC": 0x1B,
}


def _joy_axis(raw: int, *, invert: bool) -> float:
    """Map a 10-bit joystick reading to about -1..1, with a center deadzone."""
    v = (float(raw) - 512.0) / 512.0
    if invert:
        v = -v
    if abs(v) < JOY_DEADZONE:
        return 0.0
    sign = 1.0 if v > 0.0 else -1.0
    v = sign * (abs(v) - JOY_DEADZONE) / (1.0 - JOY_DEADZONE)
    return max(-1.0, min(1.0, v))


def _local_step(k1: float, k2: float, forward: float, turn: float, dt: float) -> tuple[float, float]:
    """Bend more along the current heading, or rotate that heading.

    forward > 0 lengthens the bend. turn rotates it. Both are about -1..1.
    Near straight, forward starts the bend along +κ1.
    """
    mag = math.hypot(k1, k2)
    phi = math.atan2(k2, k1) if mag > 0.05 else 0.0
    mag = mag + forward * MAG_RATE * dt
    mag = min(KAPPA_LIMIT, max(0.0, mag))
    if mag > 0.05:
        phi = phi + turn * PHI_RATE * dt
    return mag * math.cos(phi), mag * math.sin(phi)


def _key_down(vk: int) -> bool:
    try:
        return bool(ctypes.windll.user32.GetAsyncKeyState(vk) & 0x8000)
    except Exception:
        return False


class ViewerHandles:
    def __init__(self, app, win, view, backbone, tip_pt, status):
        self.app = app
        self.win = win
        self.view = view
        self.backbone = backbone
        self.tip_pt = tip_pt
        self.status = status


def _create_viewer(arc_length_mm: float) -> ViewerHandles:
    pg.setConfigOptions(antialias=True)
    existing = QtWidgets.QApplication.instance()
    app = (
        existing
        if isinstance(existing, QtWidgets.QApplication)
        else QtWidgets.QApplication(sys.argv)
    )
    app = cast(QtWidgets.QApplication, app)

    win = QtWidgets.QMainWindow()
    win.setWindowTitle("1-seg PCC centreline (IMU + motors)")
    win.resize(1000, 800)

    central = QtWidgets.QWidget()
    layout = QtWidgets.QVBoxLayout(central)
    layout.setContentsMargins(4, 4, 4, 4)

    status = QtWidgets.QLabel("Waiting for data...")
    status.setStyleSheet("color:#ddd; font-family:Consolas,monospace; font-size:12px;")
    layout.addWidget(status)

    view = gl.GLViewWidget()
    view.setBackgroundColor((20, 22, 28))
    opts: dict[str, Any] = view.opts
    opts["distance"] = max(float(arc_length_mm) * 2.2, 200.0)
    opts["elevation"] = 25
    opts["azimuth"] = -60
    layout.addWidget(view, stretch=1)

    grid = gl.GLGridItem()
    grid.setSize(x=arc_length_mm * 2.0, y=arc_length_mm * 2.0, z=0.0)
    grid.setSpacing(x=20.0, y=20.0, z=20.0)
    view.addItem(grid)

    axes = gl.GLAxisItem()
    axis_len = float(arc_length_mm) * 0.2
    axes.setSize(x=axis_len, y=axis_len, z=axis_len)
    view.addItem(axes)

    backbone = gl.GLLinePlotItem(
        pos=np.zeros((2, 3), dtype=np.float32),
        color=(0.20, 0.60, 0.95, 1.0),
        width=4.0,
        antialias=True,
        mode="line_strip",
    )
    view.addItem(backbone)

    tip_pt = gl.GLScatterPlotItem(
        pos=np.zeros((1, 3), dtype=np.float32),
        size=14.0,
        color=(0.90, 0.25, 0.25, 1.0),
        pxMode=True,
    )
    view.addItem(tip_pt)

    win.setCentralWidget(central)
    win.show()
    return ViewerHandles(app, win, view, backbone, tip_pt, status)


def _update_viewer(handles: ViewerHandles, result: dict[str, Any], label: str = "") -> None:
    pts = np.column_stack(
        [
            np.asarray(result["x"], dtype=np.float32),
            np.asarray(result["y"], dtype=np.float32),
            np.asarray(result["z"], dtype=np.float32),
        ]
    )
    handles.backbone.setData(pos=pts)
    handles.tip_pt.setData(pos=pts[-1:, :])
    theta_deg = float(np.degrees(result["theta"]))
    phi_deg = float(np.degrees(result["phi"]))
    kappa = float(result["kappa"])
    extra = f"  |  {label}" if label else ""
    handles.status.setText(
        f"θ={theta_deg:.1f}°   φ={phi_deg:.1f}°   κ={kappa:.5f} rad/mm{extra}"
    )
    handles.win.setWindowTitle(
        f"1-seg PCC  |  θ={theta_deg:.1f}°  φ={phi_deg:.1f}°  κ={kappa:.5f}"
    )


def main() -> None:
    if not MOTORS_ENABLED:
        raise SystemExit(
            "Motors are disabled in 1_seg_demo.py.\n"
            "Run imu_pcc_view.py to see the PCC shape from the IMU only."
        )

    n = len(MOTOR_IDS)
    pi = np.pi
    t_ff = np.asarray(T_FF_NM, dtype=float).reshape(-1)
    v_set = np.asarray(V_SET_RAD_S, dtype=float).reshape(-1)
    if t_ff.size == 1:
        t_ff = np.full(n, float(t_ff[0]))
    if v_set.size == 1:
        v_set = np.full(n, float(v_set[0]))

    home_path = Path(HOME_FILE) if HOME_FILE else default_home_path(HOME_DIR)

    ctrl = MotorMessages(
        ComsPort=COM_PORT,
        Coms_Freq=float(COM_FREQ_HZ),
        Motor_ids=MOTOR_IDS,
        InitialAnglesOffsets=[0.0] * n,
        minAngles=[-20 * pi] * n,
        maxAngles=[20 * pi] * n,
        MotorType="RS05",
        baudrate=int(SERIAL_BAUD),
        log_Coms_freq=False,
    )
    ctrl.communicator.verbose = False
    configure_imu_telemetry(ctrl, n_motors=n)

    abs_home = startup_abs_home(
        ctrl,
        use_saved_home=USE_SAVED_HOME,
        home_file=home_path,
        zero_motors_on_start=ZERO_MOTORS_ON_START,
        n_motors=n,
        motor_ids=MOTOR_IDS,
        script_dir=HOME_DIR,
    )
    print(f"Holding home encoders: {np.array2string(abs_home, precision=4)}")

    def build_stream(c, pos, t_ff_override=None):
        return build_ocm_stream(
            c,
            pos,
            t_ff=t_ff if t_ff_override is None else t_ff_override,
            v_set=v_set,
            kp=OPERATION_KP,
            kd=OPERATION_KD,
        )

    ctrl.StopMotors()
    time.sleep(0.05)
    ctrl.SetControlMode("operation")
    ctrl.ApplyFirmwareVelocityHeadroom()
    apply_drive_tuning(ctrl)
    ctrl.StartMotors()
    time.sleep(0.1)

    ctrl.communicator.set_data_to_send(build_stream(ctrl, abs_home))
    ctrl.communicator.start()
    time.sleep(0.15)

    # Warmup until telemetry arrives
    t_warm = time.perf_counter()
    while time.perf_counter() - t_warm < TELEMETRY_WARMUP_S:
        ctrl.communicator.set_data_to_send(build_stream(ctrl, abs_home))
        if latest_telemetry(ctrl, n_motors=n) is not None:
            break
        time.sleep(1.0 / COM_FREQ_HZ)

    print("Calibrating straight-pose q0 (hold robot still / straight)...")
    q0 = calibrate_q0_from_stream(
        ctrl,
        abs_home,
        duration_s=IMU_CALIBRATION_S,
        min_samples=IMU_CALIBRATION_MIN_SAMPLES,
        com_freq_hz=COM_FREQ_HZ,
        build_stream_fn=build_stream,
        n_motors=n,
    )
    print(f"q0 = [{q0[0]:+.5f}, {q0[1]:+.5f}, {q0[2]:+.5f}, {q0[3]:+.5f}]")

    # 0° stays on motor 0x01. 120° and 240° are swapped so the pull direction
    # is not the mirror of the tendon holes. That was paying motor 0x02 out.
    pcc_params = PCCParameters(
        L_seg_mm=SEGMENT_LENGTH_MM,
        cable_offset_mm=PCC_CABLE_OFFSET_MM,
        cable_angles_rad=np.deg2rad([0.0, 240.0, 120.0]),
    )
    handles = _create_viewer(SEGMENT_LENGTH_MM)
    print(
        f"Live OpenGL @ ~{LIVE_DISPLAY_HZ:.0f} Hz. "
        "Motors + IMU share one USB link. Close window to stop."
    )
    if USE_JOYSTICK:
        print(
            "Arrows and stick are local: up/down bends more or less along the "
            "current direction, left/right rotates that direction. "
            f"Releasing holds the pose. Stops adding bend at IMU θ={MAX_IMU_BEND_DEG:.0f}°. "
            "Close the window and the motors turn off."
        )

    state = {
        "kappa1": 0.0,
        "kappa2": 0.0,
        "hold": abs_home.copy(),
        "stop": False,
        "imu_theta_deg": 0.0,
        "joy_seen": False,
        "joy_missing_reported": False,
    }

    def _on_close() -> None:
        state["stop"] = True

    handles.win.destroyed.connect(_on_close)

    def _tick() -> None:
        if state["stop"] or not handles.win.isVisible():
            handles.app.quit()
            return

        if _key_down(_VK["ESC"]):
            handles.win.close()
            return

        ctrl.communicator.set_data_to_send(build_stream(ctrl, state["hold"]))
        frame: TelemetryFrame | None = latest_telemetry(ctrl, n_motors=n)
        if frame is None:
            return

        if USE_JOYSTICK and frame.joystick_present and not state["joy_seen"]:
            state["joy_seen"] = True
            print("Joystick packets are arriving.")
        forward = 0.0
        turn = 0.0
        if USE_JOYSTICK and frame.joystick_present:
            forward += _joy_axis(frame.vry, invert=True)
            turn += _joy_axis(frame.vrx, invert=False)
        if _key_down(_VK["UP"]) or _key_down(_VK["W"]):
            forward += 1.0
        if _key_down(_VK["DOWN"]) or _key_down(_VK["S"]):
            forward -= 1.0
        if _key_down(_VK["RIGHT"]) or _key_down(_VK["D"]):
            turn += 1.0
        if _key_down(_VK["LEFT"]) or _key_down(_VK["A"]):
            turn -= 1.0
        prev_mag = math.hypot(state["kappa1"], state["kappa2"])
        state["kappa1"], state["kappa2"] = _local_step(
            state["kappa1"],
            state["kappa2"],
            forward,
            turn,
            1.0 / max(LIVE_DISPLAY_HZ, 1.0),
        )
        new_mag = math.hypot(state["kappa1"], state["kappa2"])
        if state["imu_theta_deg"] >= MAX_IMU_BEND_DEG and new_mag > prev_mag > 0.0:
            scale = prev_mag / new_mag
            state["kappa1"] *= scale
            state["kappa2"] *= scale
        rel = rel_enc_from_kappa(state["kappa1"], state["kappa2"], pcc_params)
        state["hold"] = abs_home + rel

        result = reconstruct_from_quat(
            q0,
            frame.quaternion,
            arc_length_mm=SEGMENT_LENGTH_MM,
            num_points=NUM_CENTERLINE_POINTS,
        )
        state["imu_theta_deg"] = float(np.degrees(result["theta"]))
        enc = np.asarray(frame.angles_rad, dtype=float)
        if USE_JOYSTICK and not frame.joystick_present and not state["joy_missing_reported"]:
            state["joy_missing_reported"] = True
            print(
                "No joystick bytes from the Teensy. "
                "Flash firmware/Teensy_3motor_IMU/Teensy_3motor_IMU.ino, then run this again."
            )
        joy_label = (
            f"joy=({frame.vrx},{frame.vry})"
            if frame.joystick_present
            else "joy=none"
        )
        label = (
            f"κ_cmd=({state['kappa1']:.2f},{state['kappa2']:.2f})  "
            f"{joy_label}  "
            f"enc=[{enc[0]:+.3f},{enc[1]:+.3f},{enc[2]:+.3f}]"
        )
        _update_viewer(handles, result, label)

    timer = QtCore.QTimer()
    timer.timeout.connect(_tick)
    timer.start(max(1, int(round(1000.0 / max(LIVE_DISPLAY_HZ, 1.0)))))
    handles.win._imu_timer = timer  # type: ignore[attr-defined]

    try:
        exec_fn = getattr(handles.app, "exec", None) or handles.app.exec_
        exec_fn()
    finally:
        try:
            # Last streamed frames have zero torque, so a leftover packet cannot re-hold.
            ctrl.communicator.set_data_to_send(
                build_ocm_stream(
                    ctrl,
                    abs_home,
                    t_ff=[0.0] * n,
                    v_set=[0.0] * n,
                    kp=0.0,
                    kd=0.0,
                )
            )
            time.sleep(0.25)
        except Exception as exc:
            print(f"Torque-off warning: {exc}")
        try:
            ctrl.StopMotors()
        except Exception as exc:
            print(f"Stop warning: {exc}")
        try:
            ctrl.communicator.stop()
        except Exception:
            pass
        print("Motors off.")


if __name__ == "__main__":
    main()
