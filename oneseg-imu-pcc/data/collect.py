"""
Random κ1, κ2 data collection.

Ramps to the last saved home, checks that the motors and IMU answer, holds
home so the live view can be framed, then for COLLECTION_TIME_S draws random
curvatures. Each pose ramps in a random time and holds. A separate window
draws the IMU centerline the same way as the demos. Logs one CSV and one JPG
per run. Older runs stay numbered 1, 2, 3, ...

Run from anywhere:
  python data/collect.py
"""

from __future__ import annotations

import csv
import sys
import time
from pathlib import Path

import numpy as np

# =============================================================================
# ROBOT
# =============================================================================

LENGTH_MM = 230.0           # tentacle length used by the PCC model, mm
HOLE_RADIUS_MM = 8.0        # tendon hole to backbone center, mm
DIAMETER_MM = 20.0          # outer diameter of the tentacle, mm
PULLEY_RADIUS_MM = 14.5     # turns cable length into encoder angle, mm
# 0° on motor 0x01. 120° and 240° are swapped so the pull matches the holes.
CABLE_ANGLES_DEG = [0.0, 240.0, 120.0]
# -1 rotates both curvature commands 180° so +κ matches the tentacle.
BEND_SIGN = -1.0

# =============================================================================
# MOTORS
# =============================================================================

COM_PORT = "COM14"
SERIAL_BAUD = 2_000_000
MOTOR_IDS = [0x01, 0x02, 0x03]
KP = 12.0 # was 12.0, run 12: 25, run 13: 35, run 14: 50,
KD = 0.8
T_FF = 1.75     # N·m. Run 1 was 1.75, 2 was 2.00, 3 was 2.5, 11 at 0.0
# 16 at 1.0, 17 at 0.5
# Angles below home feed cable out. Those motors read ~0 N·m and the tendon
# goes slack. None is no limit, which is run 1. 0 keeps every command at or
# above the saved home angle.
# Runs 4 and 5 used -0.1, 6 used -0.05, 7 used -0.01, 8 used -0.005,
# 9 used -0.001, 10 and 11–14 used -0.0025, 15–23 used 0.0.
MAX_PAYOUT_RAD = None 

# =============================================================================
# DATA COLLECTION
# =============================================================================

KAPPA_MIN = -13.28          # 1/m, drawn independently for κ1 and for κ2
KAPPA_MAX = 13.28
RAMP_TIME_MIN_S = 0.5
RAMP_TIME_MAX_S = 1.0
HOLD_TIME_S = 3.0
SAMPLE_HZ = 400             # command and log rate
COLLECTION_TIME_S = 30.0    # starts after the response check
HOME_RAMP_S = 2.0           # current encoders -> saved home
PREVIEW_S = 5.0             # hold home after the check, before the first random ramp
RETURN_HOME_S = 4.0         # after the files are saved, last pose -> saved home, then torque off
CHECK_S = 2.0               # confirm motors and IMU, kept short
# Drawn tube matches the demos. Motor math stays on LENGTH_MM.
DISPLAY_LENGTH_MM = 265.0
DISPLAY_WIDTH_MM = 20.0
LIVE_DISPLAY_HZ = 60.0

# Graph window inside the 30 s trial. GRAPH_START_S = -1 centers that window.
GRAPH_WINDOW_S = 30.0
GRAPH_START_S = 0.0

# =============================================================================

DATA_DIR = Path(__file__).resolve().parent
ROOT = DATA_DIR.parent
PKG = ROOT / "source" / "pkgqdd"
HOME_TXT = ROOT / "home" / "home_position.txt"
CSV_DIR = DATA_DIR / "csv"
GRAPH_DIR = DATA_DIR / "graphs"
if str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

from pcc_centerline import average_quaternions, reconstruct_centerline  # noqa: E402
from pcc_kinematics import PCCParameters, rel_enc_from_kappa  # noqa: E402
from RobstrideMotorMessagesClass import MotorMessages  # noqa: E402
from rs05_drive_tuning import apply_drive_tuning  # noqa: E402
from soft_t_ff_release import ramp_t_ff_to_zero  # noqa: E402
from stack import (  # noqa: E402
    build_ocm_stream,
    configure_imu_telemetry,
    latest_telemetry,
    reconstruct_from_quat,
)

CSV_HEADER = [
    "t_s",
    "phase",
    "k1_target",
    "k2_target",
    "k1_real",
    "k2_real",
    "target_rad_m1",
    "target_rad_m2",
    "target_rad_m3",
    "enc_rad_m1",
    "enc_rad_m2",
    "enc_rad_m3",
    "torque_nm_m1",
    "torque_nm_m2",
    "torque_nm_m3",
    "quat_w",
    "quat_x",
    "quat_y",
    "quat_z",
]


def load_home(path: Path) -> np.ndarray:
    if not path.is_file():
        raise SystemExit(
            f"No home file at {path}\n"
            "Pose the tentacle and run:  python home/home_position.py"
        )
    enc = None
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("abs_home_enc_rad:"):
            enc = np.array([float(x) for x in line.split(":", 1)[1].split(",")], dtype=float)
    if enc is None or enc.size != len(MOTOR_IDS):
        raise SystemExit(f"{path} has no abs_home_enc_rad for {len(MOTOR_IDS)} motors.")
    return enc


def next_run_id() -> int:
    GRAPH_DIR.mkdir(parents=True, exist_ok=True)
    ids = [int(p.stem) for p in GRAPH_DIR.glob("*.jpg") if p.stem.isdigit()]
    return max(ids, default=0) + 1


def graph_bounds() -> tuple[float, float]:
    window = min(float(GRAPH_WINDOW_S), float(COLLECTION_TIME_S))
    if float(GRAPH_START_S) < 0.0:
        start = max(0.0, 0.5 * (float(COLLECTION_TIME_S) - window))
    else:
        start = float(GRAPH_START_S)
    start = min(start, max(0.0, float(COLLECTION_TIME_S) - window))
    return start, start + window


def build_schedule() -> tuple[list[tuple], list[tuple[float, float]]]:
    """Random poses until COLLECTION_TIME_S. Returns segments and ramp intervals."""
    rng = np.random.default_rng()
    segments: list[tuple] = []
    ramps: list[tuple[float, float]] = []
    t = 0.0
    k = (0.0, 0.0)
    while t < float(COLLECTION_TIME_S) - 1e-9:
        remain = float(COLLECTION_TIME_S) - t
        if remain < float(RAMP_TIME_MIN_S):
            segments.append(("hold", t, float(COLLECTION_TIME_S), k, k))
            break
        ramp = float(rng.uniform(float(RAMP_TIME_MIN_S), min(float(RAMP_TIME_MAX_S), remain)))
        new_k = (
            float(rng.uniform(float(KAPPA_MIN), float(KAPPA_MAX))),
            float(rng.uniform(float(KAPPA_MIN), float(KAPPA_MAX))),
        )
        t1 = t + ramp
        ramps.append((t, t1))
        segments.append(("ramp", t, t1, k, new_k))
        t = t1
        k = new_k
        hold_end = min(float(COLLECTION_TIME_S), t + float(HOLD_TIME_S))
        segments.append(("hold", t, hold_end, k, k))
        t = hold_end
    return segments, ramps


def kappa_at(local_s: float, duration: float, k0: tuple[float, float], k1: tuple[float, float]):
    if duration <= 1e-9:
        return k1
    a = min(1.0, max(0.0, local_s / duration))
    return (k0[0] + a * (k1[0] - k0[0]), k0[1] + a * (k1[1] - k0[1]))


def _stream(ctrl, pos, t_ff):
    n = len(MOTOR_IDS)
    return build_ocm_stream(
        ctrl,
        pos,
        t_ff=np.full(n, float(t_ff)),
        v_set=np.zeros(n),
        kp=KP,
        kd=KD,
    )


def encoders_for(home: np.ndarray, k1: float, k2: float) -> np.ndarray:
    params = PCCParameters(
        L_seg_mm=LENGTH_MM,
        cable_offset_mm=HOLE_RADIUS_MM,
        R_pulley_mm=PULLEY_RADIUS_MM,
        cable_angles_rad=np.deg2rad(CABLE_ANGLES_DEG),
    )
    rel = rel_enc_from_kappa(BEND_SIGN * k1, BEND_SIGN * k2, params, quantize=True)
    if MAX_PAYOUT_RAD is not None:
        rel = np.maximum(rel, -float(MAX_PAYOUT_RAD))
    return np.asarray(home, dtype=float) + rel


def real_kappa(q0: np.ndarray | None, quat) -> tuple[float, float]:
    if q0 is None or quat is None:
        return float("nan"), float("nan")
    q = np.asarray(quat, dtype=float)
    if q.size != 4 or float(np.linalg.norm(q)) < 0.5:
        return float("nan"), float("nan")
    shape = reconstruct_centerline(q0, q, LENGTH_MM, 2)
    kappa = float(shape["theta"]) / (LENGTH_MM * 1e-3)
    phi = float(shape["phi"])
    return kappa * float(np.cos(phi)), kappa * float(np.sin(phi))


def _blank_row(t_s: float, phase: str, k1: float, k2: float, target: np.ndarray) -> dict:
    row = {
        "t_s": t_s,
        "phase": phase,
        "k1_target": k1,
        "k2_target": k2,
        "k1_real": float("nan"),
        "k2_real": float("nan"),
        "quat": None,
    }
    for i in range(3):
        row[f"target_rad_m{i+1}"] = float(target[i])
        row[f"enc_rad_m{i+1}"] = float("nan")
        row[f"torque_nm_m{i+1}"] = float("nan")
    for name in ("quat_w", "quat_x", "quat_y", "quat_z"):
        row[name] = float("nan")
    return row


def _fill_frame(row: dict, frame, q0) -> None:
    if frame is None:
        return
    enc = np.asarray(frame.angles_rad, dtype=float)
    trq = np.asarray(frame.torques_nm, dtype=float)
    q = np.asarray(frame.quaternion, dtype=float)
    for i in range(3):
        row[f"enc_rad_m{i+1}"] = float(enc[i])
        row[f"torque_nm_m{i+1}"] = float(trq[i])
    row["quat_w"], row["quat_x"], row["quat_y"], row["quat_z"] = (float(v) for v in q)
    row["quat"] = q
    k1, k2 = real_kappa(q0, q)
    row["k1_real"] = k1
    row["k2_real"] = k2


class LivePcc:
    """Separate window with the same tube the kappa demo draws. Mouse orbit stays on."""

    def __init__(self) -> None:
        import pyqtgraph as pg
        import pyqtgraph.opengl as gl
        from pyqtgraph.Qt import QtWidgets

        self._gl = gl
        self._QtWidgets = QtWidgets
        pg.setConfigOptions(antialias=True)
        existing = QtWidgets.QApplication.instance()
        self.app = existing if isinstance(existing, QtWidgets.QApplication) else QtWidgets.QApplication(sys.argv)
        self.win = QtWidgets.QMainWindow()
        self.win.setWindowTitle("1-seg PCC")
        self.win.resize(1000, 800)
        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        layout.setContentsMargins(4, 4, 4, 4)
        self.status = QtWidgets.QLabel("Waiting for IMU...")
        self.status.setStyleSheet("color:#ddd; font-family:Consolas,monospace; font-size:12px;")
        layout.addWidget(self.status)
        self.view = gl.GLViewWidget()
        self.view.setBackgroundColor((20, 22, 28))
        opts = self.view.opts
        opts["distance"] = max(float(DISPLAY_LENGTH_MM) * 2.2, 200.0)
        opts["elevation"] = 25
        opts["azimuth"] = -60
        layout.addWidget(self.view, stretch=1)
        grid = gl.GLGridItem()
        grid.setSize(x=DISPLAY_LENGTH_MM * 2.0, y=DISPLAY_LENGTH_MM * 2.0, z=0.0)
        grid.setSpacing(x=20.0, y=20.0, z=20.0)
        self.view.addItem(grid)
        axes = gl.GLAxisItem()
        axis_len = float(DISPLAY_LENGTH_MM) * 0.2
        axes.setSize(x=axis_len, y=axis_len, z=axis_len)
        self.view.addItem(axes)
        self.backbone = gl.GLMeshItem(
            vertexes=np.zeros((3, 3), dtype=np.float32),
            faces=np.zeros((1, 3), dtype=np.uint32),
            smooth=True,
            color=(0.20, 0.60, 0.95, 1.0),
            shader="shaded",
            drawEdges=False,
        )
        self.view.addItem(self.backbone)
        self.tip_pt = gl.GLScatterPlotItem(
            pos=np.zeros((1, 3), dtype=np.float32),
            size=14.0,
            color=(0.90, 0.25, 0.25, 1.0),
            pxMode=True,
        )
        self.view.addItem(self.tip_pt)
        self.win.setCentralWidget(central)
        self.q0 = None
        self.win.show()
        self.app.processEvents()

    def show_quat(self, quat, label: str) -> None:
        q = None if quat is None else np.asarray(quat, dtype=float)
        if q is None or q.size != 4 or float(np.linalg.norm(q)) < 0.5:
            self.app.processEvents()
            return
        base = q if self.q0 is None else self.q0
        result = reconstruct_from_quat(base, q, arc_length_mm=DISPLAY_LENGTH_MM, num_points=40)
        pts = np.column_stack(
            [
                -np.asarray(result["x"], dtype=np.float32),
                np.asarray(result["y"], dtype=np.float32),
                np.asarray(result["z"], dtype=np.float32),
            ]
        )
        verts, faces = _arm_mesh(pts, DISPLAY_WIDTH_MM)
        self.backbone.setMeshData(vertexes=verts, faces=faces)
        self.tip_pt.setData(pos=pts[-1:, :])
        theta_deg = float(np.degrees(result["theta"]))
        phi_deg = float(np.degrees(result["phi"]))
        text = f"θ={theta_deg:.1f}°   φ={phi_deg:.1f}°   {label}"
        self.status.setText(text)
        self.win.setWindowTitle(f"θ={theta_deg:.1f}°  φ={phi_deg:.1f}°  |  {label}")
        self.app.processEvents()

    def close(self) -> None:
        self.win.close()
        self.app.processEvents()


def _arm_mesh(pts: np.ndarray, width_mm: float, sides: int = 12):
    """Tube mesh in millimetres, copied from the kappa demo."""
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


def _hold_home(ctrl, home: np.ndarray, duration: float, view: LivePcc, q0) -> None:
    """Keep commanding home without logging, so the view can be framed."""
    dt = 1.0 / float(SAMPLE_HZ)
    steps = max(1, int(round(float(duration) * float(SAMPLE_HZ))))
    every = max(1, int(round(float(SAMPLE_HZ) / float(LIVE_DISPLAY_HZ))))
    wall0 = time.perf_counter()
    for i in range(steps):
        ctrl.communicator.set_data_to_send(_stream(ctrl, home, T_FF))
        frame = latest_telemetry(ctrl, n_motors=len(MOTOR_IDS))
        quat = None if frame is None else frame.quaternion
        left = max(0.0, float(duration) - (time.perf_counter() - wall0))
        if i % every == 0 or i == steps - 1:
            view.show_quat(quat, f"home  {left:.1f} s")
        delay = wall0 + (i + 1) * dt - time.perf_counter()
        if delay > 0:
            time.sleep(delay)


def sample_loop(
    ctrl,
    rows,
    *,
    t_collect0: float,
    duration: float,
    phase: str,
    pose_fn,
    kappa_fn,
    q0,
    t_ff: float,
    view=None,
):
    """Command and log at SAMPLE_HZ. t_collect0 is this segment's t_s origin."""
    dt = 1.0 / float(SAMPLE_HZ)
    steps = max(1, int(round(float(duration) * float(SAMPLE_HZ))))
    every = max(1, int(round(float(SAMPLE_HZ) / float(LIVE_DISPLAY_HZ))))
    wall0 = time.perf_counter()
    for i in range(steps):
        local = min(float(duration), i * dt)
        k1, k2 = kappa_fn(local)
        target = np.asarray(pose_fn(local), dtype=float)
        ctrl.communicator.set_data_to_send(_stream(ctrl, target, t_ff))
        row = _blank_row(t_collect0 + local, phase, k1, k2, target)
        _fill_frame(row, latest_telemetry(ctrl, n_motors=len(MOTOR_IDS)), q0)
        rows.append(row)
        if view is not None and (i % every == 0 or i == steps - 1):
            view.show_quat(row.get("quat"), f"{phase}  κ=({k1:+.2f}, {k2:+.2f})")
        wake = wall0 + (i + 1) * dt
        delay = wake - time.perf_counter()
        if delay > 0:
            time.sleep(delay)


def fill_real_from_q0(rows: list[dict], q0: np.ndarray) -> None:
    for row in rows:
        k1, k2 = real_kappa(q0, row.get("quat"))
        row["k1_real"] = k1
        row["k2_real"] = k2


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_HEADER, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def save_graph(path: Path, rows: list[dict], ramps: list[tuple[float, float]], run_id: int) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t0, t1 = graph_bounds()
    window = [
        r for r in rows
        if r["phase"] in ("ramp", "hold") and t0 - 1e-9 <= r["t_s"] <= t1 + 1e-9
    ]
    if not window:
        raise RuntimeError(f"No samples between {t0:.2f} s and {t1:.2f} s to plot.")

    t = np.array([r["t_s"] for r in window], dtype=float)
    fig, axes = plt.subplots(5, 1, sharex=True, figsize=(11, 14))
    motor_names = [f"0x{m:02X}" for m in MOTOR_IDS]
    for i, ax in enumerate(axes[:3]):
        ax2 = ax.twinx()
        target = np.array([r[f"target_rad_m{i+1}"] for r in window])
        enc = np.array([r[f"enc_rad_m{i+1}"] for r in window])
        torque = np.array([r[f"torque_nm_m{i+1}"] for r in window])
        ax.plot(t, target, ls="--", color="black", lw=1.2, label="target angle")
        ax.plot(t, enc, color="C0", lw=1.2, label="angle")
        ax2.plot(t, torque, color="C3", lw=1.0, label="torque")
        ax.set_ylabel(f"{motor_names[i]} angle (rad)")
        ax2.set_ylabel("torque (N·m)")
        h1, l1 = ax.get_legend_handles_labels()
        h2, l2 = ax2.get_legend_handles_labels()
        ax.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=8)
        ax.grid(True, alpha=0.3)

    axk = axes[3]
    for name, color in (("k1", "C0"), ("k2", "C1")):
        axk.plot(t, [r[f"{name}_target"] for r in window], ls="--", color=color, lw=1.2, label=f"{name} target")
        axk.plot(t, [r[f"{name}_real"] for r in window], color=color, lw=1.2, label=f"{name} real")
    axk.set_ylabel("curvature (1/m)")
    axk.legend(loc="upper right", fontsize=8, ncol=2)
    axk.grid(True, alpha=0.3)

    axq = axes[4]
    for name, label in (("quat_w", "w"), ("quat_x", "x"), ("quat_y", "y"), ("quat_z", "z")):
        axq.plot(t, [r[name] for r in window], lw=1.1, label=label)
    axq.set_ylabel("quaternion")
    axq.set_xlabel("time since trial start (s)")
    axq.legend(loc="upper right", fontsize=8, ncol=4)
    axq.grid(True, alpha=0.3)

    for ax in axes:
        for a, b in ramps:
            if t0 <= a <= t1:
                ax.axvline(a, color="0.35", ls="--", lw=0.8)
            if t0 <= b <= t1:
                ax.axvline(b, color="0.35", ls="--", lw=0.8)
        ax.set_xlim(t0, t1)

    fig.suptitle(
        f"run {run_id}   window {t0:.1f}–{t1:.1f} s   "
        f"L={LENGTH_MM:.0f} mm  hole r={HOLE_RADIUS_MM:.1f} mm  D={DIAMETER_MM:.0f} mm",
        fontsize=12,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=120, format="jpg")
    plt.close(fig)


def collect() -> None:
    if RAMP_TIME_MIN_S <= 0 or RAMP_TIME_MAX_S < RAMP_TIME_MIN_S:
        raise SystemExit("Ramp time range is invalid.")
    if SAMPLE_HZ < 1 or COLLECTION_TIME_S <= 0 or CHECK_S <= 0:
        raise SystemExit("SAMPLE_HZ, COLLECTION_TIME_S, and CHECK_S must be positive.")

    home = load_home(HOME_TXT)
    segments, ramps = build_schedule()
    n = len(MOTOR_IDS)
    pi = np.pi
    rows: list[dict] = []
    run_id = next_run_id()
    payout = "none (run 1)" if MAX_PAYOUT_RAD is None else f"{float(MAX_PAYOUT_RAD):.4f} rad"
    print(
        f"Run {run_id}\n"
        f"  KP {KP:g}   KD {KD:g}   T_FF {T_FF:g} N·m   payout {payout}\n"
        f"  L {LENGTH_MM:g} mm   hole {HOLE_RADIUS_MM:g} mm   pulley {PULLEY_RADIUS_MM:g} mm\n"
        f"  cables {CABLE_ANGLES_DEG}   BEND_SIGN {BEND_SIGN:g}\n"
        f"  κ [{KAPPA_MIN:g}, {KAPPA_MAX:g}]   ramp {RAMP_TIME_MIN_S:g}–{RAMP_TIME_MAX_S:g} s   "
        f"hold {HOLD_TIME_S:g} s   {SAMPLE_HZ:g} Hz   {COLLECTION_TIME_S:g} s\n"
        f"  home {np.array2string(home, precision=4)}\n"
        f"  {len(ramps)} random poses over {COLLECTION_TIME_S:g} s\n"
        f"  {PREVIEW_S:g} s at home after the check, before the first ramp\n"
        f"  graph {graph_bounds()[0]:.1f}–{graph_bounds()[1]:.1f} s"
    )

    ctrl = MotorMessages(
        ComsPort=COM_PORT,
        Coms_Freq=float(SAMPLE_HZ),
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
    q0 = None
    released = False
    returned = False
    streaming = False
    view = None

    def _return_home(k_from: tuple[float, float], *, log: bool) -> None:
        nonlocal returned
        if returned or not streaming or float(RETURN_HOME_S) <= 0:
            returned = True
            return
        k0 = (float(k_from[0]), float(k_from[1]))
        if abs(k0[0]) < 1e-6 and abs(k0[1]) < 1e-6:
            returned = True
            return
        print(f"Ramping back to home over {float(RETURN_HOME_S):.1f} s.")
        sample_loop(
            ctrl,
            rows if log else [],
            t_collect0=float(COLLECTION_TIME_S),
            duration=float(RETURN_HOME_S),
            phase="return_home",
            pose_fn=lambda local: encoders_for(
                home, *kappa_at(local, float(RETURN_HOME_S), k0, (0.0, 0.0))
            ),
            kappa_fn=lambda local: kappa_at(local, float(RETURN_HOME_S), k0, (0.0, 0.0)),
            q0=q0,
            t_ff=T_FF,
            view=view,
        )
        returned = True

    def _release(pose: np.ndarray) -> None:
        nonlocal released
        if released:
            return
        released = True
        try:
            ramp_t_ff_to_zero(
                ctrl,
                pose,
                t_ff_start=np.full(n, float(T_FF)),
                duration_s=1.5,
                com_freq_hz=float(SAMPLE_HZ),
                build_stream=lambda c, pos, t_ff=None: _stream(
                    c, pos, 0.0 if t_ff is None else float(np.mean(t_ff))
                ),
            )
        except Exception as exc:
            print(f"Soft-release warning: {exc}")
        try:
            ctrl.StopMotors()
        except Exception as exc:
            print(f"Stop warning: {exc}")
        try:
            ctrl.communicator.stop()
        except Exception:
            pass

    try:
        view = LivePcc()
        ctrl.StopMotors()
        time.sleep(0.05)
        ctrl.SetControlMode("operation")
        ctrl.ApplyFirmwareVelocityHeadroom()
        apply_drive_tuning(ctrl)
        ctrl.StartMotors()
        time.sleep(0.1)
        ctrl.communicator.set_data_to_send(_stream(ctrl, home, 0.0))
        ctrl.communicator.start()
        streaming = True
        time.sleep(0.15)

        dt = 1.0 / float(SAMPLE_HZ)
        enc_samples = []
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < 0.4:
            frame = latest_telemetry(ctrl, n_motors=n)
            if frame is not None:
                enc_samples.append(np.asarray(frame.angles_rad, dtype=float))
            ctrl.communicator.set_data_to_send(_stream(ctrl, home, 0.0))
            time.sleep(dt)
        if not enc_samples:
            raise SystemExit("No motor telemetry. Close any other program on COM14 and check the Teensy.")
        start_enc = np.mean(np.stack(enc_samples), axis=0)
        print(f"Ramping from {np.array2string(start_enc, precision=3)} to home over {HOME_RAMP_S:.1f} s.")

        # t_s is negative until the random trial starts. Fill it after the check.
        def home_pose(local: float) -> np.ndarray:
            a = 0.0 if HOME_RAMP_S <= 0 else min(1.0, local / float(HOME_RAMP_S))
            return (1.0 - a) * start_enc + a * home

        sample_loop(
            ctrl,
            rows,
            t_collect0=0.0,
            duration=float(HOME_RAMP_S),
            phase="home_ramp",
            pose_fn=home_pose,
            kappa_fn=lambda _local: (0.0, 0.0),
            q0=None,
            t_ff=T_FF,
            view=view,
        )
        check_quats = []
        check_motors = 0

        def note_check(local: float):
            return home

        # Count responses during the check by inspecting rows appended in this call.
        check_start = len(rows)
        sample_loop(
            ctrl,
            rows,
            t_collect0=0.0,
            duration=float(CHECK_S),
            phase="check",
            pose_fn=note_check,
            kappa_fn=lambda _local: (0.0, 0.0),
            q0=None,
            t_ff=T_FF,
            view=view,
        )
        for row in rows[check_start:]:
            if np.isfinite(row["enc_rad_m1"]):
                check_motors += 1
            if row.get("quat") is not None and float(np.linalg.norm(row["quat"])) > 0.5:
                check_quats.append(row["quat"])
        if check_motors < int(SAMPLE_HZ * 0.25) or len(check_quats) < 10:
            raise SystemExit(
                f"Response check failed: {check_motors} motor frames, {len(check_quats)} IMU frames. "
                "The Teensy is not answering with both."
            )
        q0 = average_quaternions(check_quats)
        view.q0 = q0
        print(
            f"Motors and IMU are answering ({check_motors} motor frames, {len(check_quats)} IMU frames). "
            f"q0 = {np.array2string(q0, precision=4)}"
        )
        print(f"Holding home for {PREVIEW_S:.0f} s. Adjust the view, then the random ramps start.")
        _hold_home(ctrl, home, float(PREVIEW_S), view, q0)

        trial_start = len(rows)
        for phase, t_a, t_b, k_a, k_b in segments:
            dur = t_b - t_a
            if dur <= 0:
                continue
            sample_loop(
                ctrl,
                rows,
                t_collect0=t_a,
                duration=dur,
                phase=phase,
                pose_fn=lambda local, d=dur, a=k_a, b=k_b: encoders_for(
                    home, *kappa_at(local, d, a, b)
                ),
                kappa_fn=lambda local, d=dur, a=k_a, b=k_b: kappa_at(local, d, a, b),
                q0=q0,
                t_ff=T_FF,
                view=view,
            )
            print(f"  {phase:4s} {t_a:5.2f}–{t_b:5.2f} s   κ=({k_b[0]:+.2f}, {k_b[1]:+.2f})")

        # Home ramp and check sit before t = 0.
        pre_n = trial_start
        pre_dt = (float(HOME_RAMP_S) + float(CHECK_S)) / max(pre_n, 1)
        for i, row in enumerate(rows[:trial_start]):
            row["t_s"] = -float(HOME_RAMP_S) - float(CHECK_S) + i * pre_dt

        fill_real_from_q0(rows, q0)
        csv_path = CSV_DIR / f"{run_id}.csv"
        jpg_path = GRAPH_DIR / f"{run_id}.jpg"
        write_csv(csv_path, rows)
        save_graph(jpg_path, rows, ramps, run_id)
        print(f"Saved {csv_path}")
        print(f"Saved {jpg_path}")

        end_k = segments[-1][4] if segments else (0.0, 0.0)
        _return_home(end_k, log=False)
    finally:
        if not returned and streaming and rows:
            try:
                _return_home((rows[-1]["k1_target"], rows[-1]["k2_target"]), log=False)
            except Exception as exc:
                print(f"Return-home warning: {exc}")
        _release(home)
        if view is not None:
            view.close()


if __name__ == "__main__":
    collect()
