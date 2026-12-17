r"""
1-segment PCC demo commanded in κ1, κ2
======================================

Copy these two lines into PowerShell:

cd "C:\Users\domin\Downloads\OneSeg_IMU_PCC_Demo_Dominic\OneSeg_IMU_PCC_Demo"
python 1_seg_demo_kappa.py

κ1 and κ2 add as a 2D vector. The IMU bend direction is

    φ = atan2(κ1, κ2)

so the basis lines up with the angle on the window:

    (κ1, κ2) = ( 0, +1)  →  φ = 0°
    (κ1, κ2) = (+1,  0)  →  φ = 90°
    (κ1, κ2) = ( 0, -1)  →  φ = 180°
    (κ1, κ2) = (-1,  0)  →  φ = 270°

One pose, (κ1, κ2) in 1/m, is set below as POSE. The script starts straight,
moves to that pose, holds, then returns to straight. Esc or closing the window
turns the motors off.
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
# TUNE THESE
# =============================================================================

# Operation-mode motor gains. T_FF is feedforward torque on every motor, N·m.
KP = 12.0
KD = 0.8
T_FF = 1.75

# PCC geometry.
# LENGTH_MM is the whole tentacle. Each of the N_SEGMENTS pieces has length
# LENGTH_MM / N_SEGMENTS and the same (κ1, κ2). Tendon travel is the sum, which
# equals one segment of length LENGTH_MM. R_OFFSET_MM is the cable radius.
LENGTH_MM = 230.0
R_OFFSET_MM = 8.0
N_SEGMENTS = 50
# Drawn arm: full tentacle, 20 mm thick. Motor commands still use LENGTH_MM.
DISPLAY_LENGTH_MM = 265.0
DISPLAY_WIDTH_MM = 20.0

# One pose, (κ1, κ2) in 1/m. The script starts straight, moves here, holds
# for POSE_HOLD_S, then returns to straight. (0, 0) is straight.
POSE = (14.0, 0.0) #10 is about 90 degrees
POSE_HOLD_S = 3.0
# How fast κ moves from one pose to the next, in 1/m per second.
MOVE_RATE = 2.0
# Cap on |κ| = sqrt(κ1² + κ2²).
MAX_BEND_DEG = 175.0

# =============================================================================
# CONNECTION
# =============================================================================

COM_PORT = "COM14"
SERIAL_BAUD = 2_000_000
COM_FREQ_HZ = 400
MOTOR_IDS = [0x01, 0x02, 0x03]

USE_SAVED_HOME = True
HOME_FILE = None  # None → home/three_motor_home.json
ZERO_MOTORS_ON_START = False
IMU_CALIBRATION_S = 2.0
IMU_CALIBRATION_MIN_SAMPLES = 40
TELEMETRY_WARMUP_S = 1.5
LIVE_DISPLAY_HZ = 60.0
NUM_CENTERLINE_POINTS = 40
JOY_DEADZONE = 0.12

# 0° stays on motor 0x01. 120° and 240° are swapped so the pull matches the holes.
CABLE_ANGLES_DEG = [0.0, 240.0, 120.0]
# (κ1, κ2)=(+1, 0) should read φ=90°.
# offset -43° → 78.8°, offset -27° → 92.2°. -29.6° takes the last 2°.
PHI_OFFSET_DEG = -29.6

# =============================================================================

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parents[1]
HOME_DIR = ROOT / "home"
_LIB = ROOT / "source" / "pkgqdd"
if str(_LIB) not in sys.path:
    sys.path.insert(0, str(_LIB))

from RobstrideMotorMessagesClass import MotorMessages  # noqa: E402
from pcc_kinematics import (  # noqa: E402
    PCCParameters,
    quantize_rel_enc,
    rel_enc_from_kappa,
)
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

KAPPA_LIMIT = math.radians(MAX_BEND_DEG) / (LENGTH_MM * 1e-3)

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
    "ESC": 0x1B,
}


def _key_down(vk: int) -> bool:
    try:
        return bool(ctypes.windll.user32.GetAsyncKeyState(vk) & 0x8000)
    except Exception:
        return False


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


def _clamp_kappa(k1: float, k2: float) -> tuple[float, float]:
    mag = math.hypot(k1, k2)
    if mag > KAPPA_LIMIT > 0.0:
        scale = KAPPA_LIMIT / mag
        return k1 * scale, k2 * scale
    return k1, k2


def _slew(current: float, target: float, max_step: float) -> float:
    delta = target - current
    if abs(delta) <= max_step:
        return target
    return current + math.copysign(max_step, delta)


def _kappa_step(k1: float, k2: float, rate1: float, rate2: float, dt: float) -> tuple[float, float]:
    """Integrate the two curvature components, then cap the vector magnitude."""
    k1 = k1 + rate1 * MOVE_RATE * dt
    k2 = k2 + rate2 * MOVE_RATE * dt
    mag = math.hypot(k1, k2)
    if mag > KAPPA_LIMIT > 0.0:
        scale = KAPPA_LIMIT / mag
        k1 *= scale
        k2 *= scale
    return k1, k2


def arm_mesh(pts: np.ndarray, width_mm: float, sides: int = 12):
    """Triangle mesh of a tube with the given outer width, in millimetres."""
    radius = width_mm / 2.0
    tangents = np.gradient(pts, axis=0)
    tangents /= np.clip(np.linalg.norm(tangents, axis=1, keepdims=True), 1e-6, None)
    normals = np.cross(tangents, np.array([0.0, 1.0, 0.0]))
    weak = np.linalg.norm(normals, axis=1) < 1e-6
    normals[weak] = np.cross(tangents[weak], np.array([1.0, 0.0, 0.0]))
    normals /= np.clip(np.linalg.norm(normals, axis=1, keepdims=True), 1e-6, None)
    binormals = np.cross(tangents, normals)
    theta = np.linspace(0.0, 2.0 * np.pi, sides, endpoint=False)
    ring = (
        normals[:, None, :] * (radius * np.cos(theta))[None, :, None]
        + binormals[:, None, :] * (radius * np.sin(theta))[None, :, None]
    )
    verts = (pts[:, None, :] + ring).reshape(-1, 3).astype(np.float32)
    n = pts.shape[0]
    faces = []
    for i in range(n - 1):
        for j in range(sides):
            a = i * sides + j
            b = i * sides + (j + 1) % sides
            c = (i + 1) * sides + j
            d = (i + 1) * sides + (j + 1) % sides
            faces.append((a, c, b))
            faces.append((b, c, d))
    return verts, np.asarray(faces, dtype=np.uint32)


def _kappa_for_cables(kappa1: float, kappa2: float) -> tuple[float, float]:
    """Turn the command frame into the cable frame.

    Commanded φ = atan2(κ1, κ2): (0,+1)→0°, (+1,0)→90°, (0,-1)→180°, (-1,0)→270°.
    PHI_OFFSET_DEG rotates that command before the cable map. Positive offset
    increased the IMU reading, so the fitted value is negative.
    """
    offset = math.radians(PHI_OFFSET_DEG)
    c, s = math.cos(offset), math.sin(offset)
    # φ' = φ - offset, with κ1 = r sin φ and κ2 = r cos φ.
    k1 = kappa1 * c - kappa2 * s
    k2 = kappa2 * c + kappa1 * s
    return k2, -k1


def commanded_rel_enc(kappa1: float, kappa2: float) -> np.ndarray:
    """Relative motor radians for one (κ1, κ2) on every segment.

    Segment length is LENGTH_MM / N_SEGMENTS. N copies with the same curvature
    add, so the cables move as they would for one segment of length LENGTH_MM.
    """
    if N_SEGMENTS < 1:
        raise ValueError("N_SEGMENTS must be >= 1")
    k1, k2 = _kappa_for_cables(kappa1, kappa2)
    params = PCCParameters(
        L_seg_mm=LENGTH_MM / N_SEGMENTS,
        cable_offset_mm=R_OFFSET_MM,
        cable_angles_rad=np.deg2rad(CABLE_ANGLES_DEG),
    )
    one = rel_enc_from_kappa(k1, k2, params, quantize=False)
    return quantize_rel_enc(one * N_SEGMENTS)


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
    win.setWindowTitle("1-seg PCC  κ1 / κ2")
    win.resize(1000, 800)

    central = QtWidgets.QWidget()
    layout = QtWidgets.QVBoxLayout(central)
    layout.setContentsMargins(4, 4, 4, 4)

    status = QtWidgets.QLabel("Waiting for data...")
    status.setStyleSheet("color:#ddd; font-family:Consolas,monospace; font-size:12px;")
    layout.addWidget(status)

    view = gl.GLViewWidget()
    view.setBackgroundColor((20, 22, 28))
    # Arrow keys command κ. They must not orbit this view.
    view.noRepeatKeys = []
    view.keysPressed = {}
    view.keyTimer.stop()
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

    backbone = gl.GLMeshItem(
        vertexes=np.zeros((3, 3), dtype=np.float32),
        faces=np.zeros((1, 3), dtype=np.uint32),
        smooth=True,
        color=(0.20, 0.60, 0.95, 1.0),
        shader="shaded",
        drawEdges=False,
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


def _update_viewer(handles: ViewerHandles, result: dict[str, Any], label: str) -> None:
    # Negate x so the drawn bend matches the tentacle's left-right.
    pts = np.column_stack(
        [
            -np.asarray(result["x"], dtype=np.float32),
            np.asarray(result["y"], dtype=np.float32),
            np.asarray(result["z"], dtype=np.float32),
        ]
    )
    verts, faces = arm_mesh(pts, DISPLAY_WIDTH_MM)
    handles.backbone.setMeshData(vertexes=verts, faces=faces)
    handles.tip_pt.setData(pos=pts[-1:, :])
    theta_deg = float(np.degrees(result["theta"]))
    phi_deg = float(np.degrees(result["phi"]))
    handles.status.setText(
        f"θ={theta_deg:.1f}°   φ={phi_deg:.1f}°   {label}"
    )
    handles.win.setWindowTitle(
        f"θ={theta_deg:.1f}°  φ={phi_deg:.1f}°  |  {label}"
    )


def main() -> None:
    if N_SEGMENTS < 1:
        raise SystemExit("N_SEGMENTS must be an integer >= 1.")
    if LENGTH_MM <= 0.0 or R_OFFSET_MM <= 0.0:
        raise SystemExit("LENGTH_MM and R_OFFSET_MM must be > 0.")

    n = len(MOTOR_IDS)
    pi = np.pi
    t_ff = np.full(n, float(T_FF))
    v_set = np.zeros(n)
    home_path = Path(HOME_FILE) if HOME_FILE else default_home_path(HOME_DIR)

    print(
        f"OCM  Kp={KP:.3f}  Kd={KD:.3f}  tff={T_FF:.3f} N·m\n"
        f"PCC  L={LENGTH_MM:.1f} mm  r={R_OFFSET_MM:.2f} mm  N={N_SEGMENTS}\n"
        f"κ cap |κ|={KAPPA_LIMIT:.3f} 1/m  ({MAX_BEND_DEG:.0f}° over L)"
    )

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
            kp=KP,
            kd=KD,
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

    t_warm = time.perf_counter()
    while time.perf_counter() - t_warm < TELEMETRY_WARMUP_S:
        ctrl.communicator.set_data_to_send(build_stream(ctrl, abs_home))
        if latest_telemetry(ctrl, n_motors=n) is not None:
            break
        time.sleep(1.0 / COM_FREQ_HZ)

    print("Calibrating straight-pose q0 (hold the robot straight)...")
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

    handles = _create_viewer(DISPLAY_LENGTH_MM)
    pose_list = [
        _clamp_kappa(float(POSE[0]), float(POSE[1])),
        (0.0, 0.0),
    ]
    print(
        f"Straight, then κ1={pose_list[0][0]:+.3f} κ2={pose_list[0][1]:+.3f} "
        f"for {POSE_HOLD_S:g} s, then straight again. "
        "Close the window and the motors turn off."
    )

    state = {
        "kappa1": 0.0,
        "kappa2": 0.0,
        "hold": abs_home.copy(),
        "stop": False,
        "imu_theta_deg": 0.0,
        "pose_i": 0,
        "held_since": None,
    }

    def _request_stop() -> None:
        state["stop"] = True
        try:
            timer.stop()
        except Exception:
            pass
        handles.app.quit()

    def _on_close() -> None:
        state["stop"] = True

    handles.win.destroyed.connect(_on_close)

    def _tick() -> None:
        try:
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

            tgt1, tgt2 = pose_list[state["pose_i"]]
            step = MOVE_RATE / max(LIVE_DISPLAY_HZ, 1.0)
            state["kappa1"] = _slew(state["kappa1"], tgt1, step)
            state["kappa2"] = _slew(state["kappa2"], tgt2, step)
            arrived = (
                abs(state["kappa1"] - tgt1) < 1e-3
                and abs(state["kappa2"] - tgt2) < 1e-3
            )
            now = time.perf_counter()
            if arrived:
                if state["held_since"] is None:
                    state["held_since"] = now
                    idx = state["pose_i"]
                    name = "straight" if idx == len(pose_list) - 1 else "pose"
                    print(f"Holding {name}: κ1={tgt1:+.3f}  κ2={tgt2:+.3f}")
                elif (
                    state["pose_i"] < len(pose_list) - 1
                    and now - state["held_since"] >= POSE_HOLD_S
                ):
                    state["pose_i"] += 1
                    state["held_since"] = None

            rel = commanded_rel_enc(state["kappa1"], state["kappa2"])
            state["hold"] = abs_home + rel

            result = reconstruct_from_quat(
                q0,
                frame.quaternion,
                arc_length_mm=DISPLAY_LENGTH_MM,
                num_points=NUM_CENTERLINE_POINTS,
            )
            state["imu_theta_deg"] = float(np.degrees(result["theta"]))
            mag = math.hypot(state["kappa1"], state["kappa2"])
            shown = state["pose_i"] + 1
            label = (
                f"pose {shown}/{len(pose_list)}  "
                f"κ1={state['kappa1']:+.2f}  κ2={state['kappa2']:+.2f}  "
                f"|κ|={mag:.2f} 1/m"
            )
            _update_viewer(handles, result, label)
        except KeyboardInterrupt:
            _request_stop()

    timer = QtCore.QTimer()
    timer.timeout.connect(_tick)
    timer.start(max(1, int(round(1000.0 / max(LIVE_DISPLAY_HZ, 1.0)))))
    handles.win._imu_timer = timer  # type: ignore[attr-defined]

    try:
        exec_fn = getattr(handles.app, "exec", None) or handles.app.exec_
        exec_fn()
    except KeyboardInterrupt:
        print("\nCtrl+C — motors turning off.")
    finally:
        try:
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
