"""
PCC centreline from the Orientation_Plotter sketch. Does not command the motors.

The plotter sketch prints lines like:
    roll:1.20,pitch:-3.40,yaw:10.00

Close the Arduino Serial Plotter before running this. It holds the COM port.

Hold the IMU still for the first two seconds. That pose is the straight
segment. Then tilt it and the centreline should bend.

    python source/demo/imu_pcc_view.py
"""

from __future__ import annotations

import re
import sys
import time
from pathlib import Path

import numpy as np
import serial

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

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parents[1]
sys.path.insert(0, str(ROOT / "source" / "pkgqdd"))

from pcc_centerline import average_quaternions, reconstruct_centerline  # noqa: E402

COM_PORT = "COM14"
BAUD = 115200
SEGMENT_LENGTH_MM = 230.0
SEGMENT_WIDTH_MM = 20.0
NUM_POINTS = 40
CALIBRATION_S = 2.0
MIN_SAMPLES = 20

LINE = re.compile(
    r"roll:\s*([+-]?\d+(?:\.\d+)?)\s*,\s*pitch:\s*([+-]?\d+(?:\.\d+)?)\s*,\s*yaw:\s*([+-]?\d+(?:\.\d+)?)"
)


def euler_deg_to_quat(roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[float, float, float, float]:
    """Inverse of the ZYX conversion in Orientation_Plotter.ino."""
    roll, pitch, yaw = np.radians([roll_deg, pitch_deg, yaw_deg])
    cr, sr = np.cos(roll / 2.0), np.sin(roll / 2.0)
    cp, sp = np.cos(pitch / 2.0), np.sin(pitch / 2.0)
    cy, sy = np.cos(yaw / 2.0), np.sin(yaw / 2.0)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return float(w), float(x), float(y), float(z)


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


def read_quaternion(ser: serial.Serial):
    """Return the newest plotter sample. Older buffered lines are discarded."""
    waiting = ser.in_waiting
    if waiting <= 0:
        raw = ser.readline().decode("utf-8", errors="ignore")
    else:
        raw = ser.read(waiting).decode("utf-8", errors="ignore")
    found = list(LINE.finditer(raw))
    if not found:
        return None
    match = found[-1]
    roll, pitch, yaw = (float(match.group(i)) for i in (1, 2, 3))
    return euler_deg_to_quat(roll, pitch, yaw)


def main() -> None:
    try:
        ser = serial.Serial(COM_PORT, BAUD, timeout=0.02)
    except serial.SerialException as exc:
        raise SystemExit(
            f"Could not open {COM_PORT}. Close the Arduino Serial Plotter, then run this again.\n{exc}"
        ) from exc
    time.sleep(1.5)
    ser.reset_input_buffer()

    print("Hold the IMU still. Capturing the straight pose for 2 seconds.", flush=True)
    samples = []
    t_end = time.perf_counter() + CALIBRATION_S
    hard_stop = t_end + 4.0
    next_note = time.perf_counter() + 1.0
    while time.perf_counter() < hard_stop and (
        time.perf_counter() < t_end or len(samples) < MIN_SAMPLES
    ):
        q = read_quaternion(ser)
        if q is not None:
            samples.append(q)
        now = time.perf_counter()
        if now >= next_note:
            print(f"  IMU samples so far: {len(samples)}", flush=True)
            next_note = now + 1.0
    ser.close()

    if len(samples) < MIN_SAMPLES:
        raise SystemExit(
            f"Only {len(samples)} IMU samples from {COM_PORT}. "
            "Close the Serial Plotter and leave Orientation_Plotter running on the Teensy."
        )

    q0 = average_quaternions(samples)
    print(f"Straight pose q0 = [{q0[0]:+.4f}, {q0[1]:+.4f}, {q0[2]:+.4f}, {q0[3]:+.4f}]")
    print("Tilt the IMU. Close the window when you are done. Motors are not commanded.")

    ser = serial.Serial(COM_PORT, BAUD, timeout=0)
    time.sleep(0.3)
    ser.reset_input_buffer()

    pg.setConfigOptions(antialias=True)
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv)
    win = QtWidgets.QMainWindow()
    win.setWindowTitle("PCC from IMU only")
    win.resize(1000, 800)
    central = QtWidgets.QWidget()
    layout = QtWidgets.QVBoxLayout(central)
    status = QtWidgets.QLabel("Waiting for IMU...")
    status.setStyleSheet("color:#ddd; font-family:Consolas,monospace; font-size:12px;")
    layout.addWidget(status)
    view = gl.GLViewWidget()
    view.setBackgroundColor((20, 22, 28))
    view.opts["distance"] = SEGMENT_LENGTH_MM * 2.2
    view.opts["elevation"] = 25
    view.opts["azimuth"] = -60
    layout.addWidget(view, stretch=1)
    grid = gl.GLGridItem()
    grid.setSize(x=SEGMENT_LENGTH_MM * 2, y=SEGMENT_LENGTH_MM * 2, z=0)
    grid.setSpacing(x=20, y=20, z=20)
    view.addItem(grid)
    arm = gl.GLMeshItem(
        vertexes=np.zeros((3, 3), dtype=np.float32),
        faces=np.zeros((1, 3), dtype=np.uint32),
        smooth=True,
        color=(0.20, 0.60, 0.95, 1.0),
        shader="shaded",
        drawEdges=False,
    )
    tip = gl.GLScatterPlotItem(
        pos=np.zeros((1, 3), dtype=np.float32),
        size=14,
        color=(0.90, 0.25, 0.25, 1.0),
        pxMode=True,
    )
    view.addItem(arm)
    view.addItem(tip)
    win.setCentralWidget(central)
    win.show()

    def tick() -> None:
        q = read_quaternion(ser)
        if q is None:
            return
        result = reconstruct_centerline(q0, q, SEGMENT_LENGTH_MM, NUM_POINTS)
        pts = np.column_stack(
            [
                np.asarray(result["x"], dtype=np.float32),
                np.asarray(result["y"], dtype=np.float32),
                np.asarray(result["z"], dtype=np.float32),
            ]
        )
        verts, faces = arm_mesh(pts, SEGMENT_WIDTH_MM)
        arm.setMeshData(vertexes=verts, faces=faces)
        tip.setData(pos=pts[-1:, :])
        theta = float(np.degrees(result["theta"]))
        phi = float(np.degrees(result["phi"]))
        kappa = float(result["kappa"])
        status.setText(f"θ={theta:.1f}°   φ={phi:.1f}°   κ={kappa:.5f} rad/mm")

    timer = QtCore.QTimer()
    timer.timeout.connect(tick)
    timer.start(16)
    win._timer = timer

    try:
        app.exec()
    finally:
        timer.stop()
        ser.close()
        print("Stopped. No motor commands were sent.")


if __name__ == "__main__":
    main()
