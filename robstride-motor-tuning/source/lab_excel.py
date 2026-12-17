"""Write lab trials into one Excel workbook and plot desired vs measured angle."""

from __future__ import annotations

import csv
import math
import re
from datetime import datetime
from pathlib import Path

from openpyxl import Workbook, load_workbook
from openpyxl.chart import ScatterChart, Reference, Series
from openpyxl.chart.marker import Marker
from openpyxl.chart.shapes import GraphicalProperties
from openpyxl.drawing.line import LineProperties
from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
from openpyxl.utils import get_column_letter

import beginner_config as cfg

PROJECT = Path(__file__).resolve().parents[1]
DATA_DIR = PROJECT / "data"

DATA_HEADER_ROW = 34
HEADERS = [
    "t_s",
    "command_rad",
    "instruction_rad",
    "measured_rad",
    "error_rad",
    "vel_rad_s",
    "torque_Nm",
    "command_deg",
    "measured_deg",
    "lift_cm",
    "temp_C",
    "comms_error",
    "event",
    "mode",
    "load_kg",
    "kp",
    "kd",
    "ki",
    "t_ff",
    "v_ff",
    "max_speed",
    "max_accel",
    "ramp_s",
]

# Column indexes on the trial sheet (1-based), matching HEADERS.
COL_T = 1
COL_COMMAND = 2
COL_INSTRUCTION = 3
COL_MEASURED = 4
COL_TORQUE = 7

NAVY = "1F4E79"
ORANGE = "C65911"
GREEN = "548235"
GOLD = "BF8F00"
HEADER_FILL = PatternFill("solid", fgColor="1F4E79")
HEADER_FONT = Font(color="FFFFFF", bold=True)
LABEL_FONT = Font(bold=True, color="1F4E79")
THIN = Border(
    left=Side(style="thin", color="D9E2F3"),
    right=Side(style="thin", color="D9E2F3"),
    top=Side(style="thin", color="D9E2F3"),
    bottom=Side(style="thin", color="D9E2F3"),
)

SUMMARY_HEADERS = [
    "trial",
    "saved_at",
    "sheet",
    "mode",
    "motion",
    "load_kg",
    "gravity_torque_Nm",
    "target_rad",
    "lab_window_s",
    "capture_s",
    "kp",
    "kd",
    "ki",
    "t_ff",
    "v_ff",
    "max_speed_rad_s",
    "max_accel_rad_s2",
    "start_rad",
    "rotation_in_window_rad",
    "rotation_in_window_deg",
    "instruction_in_window_rad",
    "window_tracking_error_rad",
    "overshoot_rad",
    "overshoot_pct",
    "static_error_rad",
    "settling_time_s",
    "recovery_time_s",
    "peak_abs_torque_Nm",
    "fault_or_shutdown",
    "csv",
    "notes",
]


def gravity_torque(load_kg: float) -> float:
    return float(load_kg) * cfg.GRAVITY_M_S2 * cfg.PULLEY_RADIUS_M


def accel_limited_angle(start: float, goal: float, vmax: float, amax: float, t: float) -> float:
    """Angle at time t for a trapezoid that obeys |v| <= vmax and |a| <= amax."""
    t = max(0.0, t)
    dist = goal - start
    if abs(dist) < 1e-9 or vmax <= 0.0 or amax <= 0.0:
        return goal if vmax > 0.0 and amax > 0.0 else start
    sign = 1.0 if dist > 0.0 else -1.0
    distance = abs(dist)
    vmax = abs(vmax)
    amax = abs(amax)
    accel_distance = vmax * vmax / (2.0 * amax)
    if 2.0 * accel_distance >= distance:
        t_acc = math.sqrt(distance / amax)
        if t >= 2.0 * t_acc:
            return goal
        if t <= t_acc:
            return start + sign * 0.5 * amax * t * t
        t_dec = t - t_acc
        v_peak = amax * t_acc
        return start + sign * (
            0.5 * amax * t_acc * t_acc + v_peak * t_dec - 0.5 * amax * t_dec * t_dec
        )
    t_acc = vmax / amax
    t_cruise = (distance - 2.0 * accel_distance) / vmax
    if t >= 2.0 * t_acc + t_cruise:
        return goal
    if t < t_acc:
        return start + sign * 0.5 * amax * t * t
    if t < t_acc + t_cruise:
        return start + sign * (accel_distance + vmax * (t - t_acc))
    t_dec = t - t_acc - t_cruise
    return start + sign * (
        accel_distance + vmax * t_cruise + vmax * t_dec - 0.5 * amax * t_dec * t_dec
    )


def _sheet_title(trial_number: int, mode: str, name: str) -> str:
    raw = f"{trial_number:02d}_{mode}_{name}"
    clean = re.sub(r"[\[\]\:\*\?\/\\]", "_", raw)
    return clean[:31]


def _unique_title(workbook, title: str) -> str:
    if title not in workbook.sheetnames:
        return title
    stem = title[:28]
    n = 2
    while True:
        candidate = f"{stem}_{n}"[:31]
        if candidate not in workbook.sheetnames:
            return candidate
        n += 1


def analyze(rows: list[dict], horizon_s: float) -> dict:
    """Metrics the lab sheet asks for: rotation, overshoot, static error, recovery."""
    empty = {
        "start_rad": None,
        "rotation_in_window_rad": None,
        "rotation_in_window_deg": None,
        "instruction_in_window_rad": None,
        "window_tracking_error_rad": None,
        "overshoot_rad": None,
        "overshoot_pct": None,
        "static_error_rad": None,
        "settling_time_s": None,
        "recovery_time_s": None,
        "drag_marked": False,
        "peak_abs_torque_Nm": None,
        "fault_or_shutdown": "no",
    }
    if not rows:
        return empty

    t = [float(r["t_s"]) for r in rows]
    meas = [float(r["measured_rad"]) for r in rows]
    cmd = [float(r["command_rad"]) for r in rows]
    instr = [float(r["instruction_rad"]) for r in rows]
    torque = [float(r["torque_Nm"]) for r in rows]
    errors = [int(r["comms_error"]) for r in rows]
    start = meas[0]
    final = cmd[-1]
    move = final - start
    direction = 0.0 if abs(move) < 1e-6 else math.copysign(1.0, move)

    in_window = [i for i, ti in enumerate(t) if ti <= horizon_s + 1e-9]
    if not in_window:
        in_window = [0]
    last_w = in_window[-1]
    rotation = max(abs(meas[i] - start) for i in in_window)
    instr_move = instr[last_w] - start

    # Overshoot is travel past the final command, in the direction of the move.
    # A hold / drag trial has no move direction, so overshoot is the peak |error|.
    if direction == 0.0:
        overshoot = max(abs(meas[i] - cmd[i]) for i in range(len(rows)))
        overshoot_pct = None
    else:
        overshoot = max(0.0, max((meas[i] - final) * direction for i in range(len(rows))))
        overshoot_pct = 100.0 * overshoot / abs(move) if abs(move) > 1e-6 else None

    tail_n = max(1, len(rows) // 5)
    static_error = sum(meas[i] - cmd[i] for i in range(len(rows) - tail_n, len(rows))) / tail_n

    band = max(0.03, 0.05 * abs(move))
    settling = _first_time_inside_and_stays(t, meas, cmd, band, t[0])

    drag_t = None
    for r in rows:
        event = str(r.get("event") or "")
        if event.startswith("drag"):
            drag_t = float(r["t_s"])
            break
    recovery = None
    if drag_t is not None:
        recovery = _first_time_inside_and_stays(t, meas, cmd, band, drag_t)
        if recovery is not None:
            recovery = recovery - drag_t

    peak_torque = max(abs(tq) for tq in torque)
    shutdown = _shutdown_flag(t, meas, cmd, torque, errors, band)

    return {
        "start_rad": start,
        "rotation_in_window_rad": rotation,
        "rotation_in_window_deg": math.degrees(rotation),
        "instruction_in_window_rad": instr_move,
        "window_tracking_error_rad": meas[last_w] - instr[last_w],
        "overshoot_rad": overshoot,
        "overshoot_pct": overshoot_pct,
        "static_error_rad": static_error,
        "settling_time_s": settling,
        "recovery_time_s": recovery,
        "drag_marked": drag_t is not None,
        "peak_abs_torque_Nm": peak_torque,
        "fault_or_shutdown": shutdown,
    }


def _first_time_inside_and_stays(t, meas, cmd, band, t_after) -> float | None:
    for i, ti in enumerate(t):
        if ti < t_after:
            continue
        if all(abs(meas[j] - cmd[j]) <= band for j in range(i, len(t))):
            return ti
    return None


def _shutdown_flag(t, meas, cmd, torque, errors, band) -> str:
    if any(errors):
        return "comms error"
    # Torque was doing real work, then collapsed while the angle was still off.
    hot = [i for i, tq in enumerate(torque) if abs(tq) > 0.3]
    if not hot:
        return "no"
    after = hot[0]
    span = 0.0
    prev = None
    for i in range(after, len(t)):
        collapsed = abs(torque[i]) < 0.05 and abs(meas[i] - cmd[i]) > max(0.25, band)
        if collapsed:
            if prev is None:
                prev = t[i]
                span = 0.0
            else:
                span = t[i] - prev
            if span >= 0.3:
                return "torque collapsed while off target"
        else:
            prev = None
            span = 0.0
    return "no"


def data_dir(mode: str) -> Path:
    key = mode.upper()
    if key == "CSP":
        folder = "csp"
    elif key in ("OCM", "OPERATION", "MIT"):
        folder = "ocm"
    else:
        folder = "home"
    path = DATA_DIR / folder
    path.mkdir(parents=True, exist_ok=True)
    return path


def workbook_path(mode: str) -> Path:
    key = mode.upper()
    if key == "CSP":
        name = "csp_trials.xlsx"
    elif key in ("OCM", "OPERATION", "MIT"):
        name = "ocm_trials.xlsx"
    else:
        name = "home_position.xlsx"
    return data_dir(mode) / name


def _load_or_create(path: Path):
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        workbook = load_workbook(path)
    else:
        workbook = Workbook()
        guide = workbook.active
        guide.title = "Guide"
        _write_guide(guide)
        summary = workbook.create_sheet("Summary")
        _write_header_row(summary, SUMMARY_HEADERS)
        notes = workbook.create_sheet("Notes")
        _write_header_row(notes, ["saved_at", "mode", "angle_rad", "load_kg", "note"])
    for name, headers in (
        ("Summary", SUMMARY_HEADERS),
        ("Notes", ["saved_at", "mode", "angle_rad", "load_kg", "note"]),
    ):
        if name not in workbook.sheetnames:
            _write_header_row(workbook.create_sheet(name), headers)
    if "Guide" not in workbook.sheetnames:
        _write_guide(workbook.create_sheet("Guide", 0))
    return workbook


def _write_header_row(sheet, headers: list[str]) -> None:
    for col, text in enumerate(headers, start=1):
        cell = sheet.cell(1, col, text)
        cell.fill = HEADER_FILL
        cell.font = HEADER_FONT
        cell.alignment = Alignment(wrap_text=True, vertical="center")
    sheet.auto_filter.ref = f"A1:{get_column_letter(len(headers))}1"
    sheet.freeze_panes = "A2"
    sheet.row_dimensions[1].height = 30


def _write_guide(sheet) -> None:
    sheet["A1"] = "Robstride lab sheet — what the numbers mean"
    sheet["A1"].font = Font(bold=True, size=16, color=NAVY)
    sheet.merge_cells("A1:B1")
    lines = [
        ("Setup",
         "Pulley radius is 3.5 cm. Positive angle is clockwise from your point of view, "
         "which winds the cable and lifts the weight. The weight can sit on the floor, "
         "so gravity only loads the motor after the cable goes tight. "
         "Once it is tight, holding torque is about load_kg × 9.81 × 0.035 N·m "
         "(0.34 N·m at 1 kg, 1.03 N·m at 3 kg)."),
        ("abs_enc",
         "Raw absolute encoder count. Turning the shaft changes it. "
         "Setting zero does not change it. Switching the power supply off does not erase it, "
         "because the encoder is absolute and the motor restores this count."),
        ("home_enc",
         "The abs_enc value that means angle = 0. "
         "Power kept on: a zero command copies the current abs_enc into home_enc, so the reported angle jumps to 0. "
         "Power switched off with the zero saved (this script sets that mode, and it does not rewrite zero): "
         "home_enc is loaded back from the motor, so the angle comes back. "
         "Power switched off with the zero not saved: home_enc is lost or replaced, so the reported angle changes even if the shaft did not."),
        ("rel_enc",
         "abs_enc minus home_enc. This is the angle printed as `angle` and plotted as measured_rad. "
         "This Python link cannot read the raw abs_enc and home_enc registers. "
         "To show the power-cycle result: note the angle, switch the supply off and on, run train.py again, type status, "
         "and record it with:  note power cycled, angle was ..."),
        ("Desired path",
         "Dashed orange line. It is the angle command sent to the motor at each sample. "
         "On a step, that command jumps to the new target and stays there."),
        ("Accel-limit instruction",
         "Dashed green line, CSP only. It is the path the motor should take if it obeys "
         "max speed and max acceleration from the angle where the step started. "
         "Compare this with the measured points. That is the 'compare with the instruction (max acc)' item. "
         "The lab window is 0.5 s in CSP and 2 s in OCM. The capture keeps going after that so you can see settling."),
        ("Overshoot",
         "How far the measured angle travels past the final command, in the direction of the move. "
         "0 means it never went past the target."),
        ("Static error",
         "Average of (measured − command) over the last 20% of the capture, after the move should have settled. "
         "A hanging weight sags negative if positive angle is up and Ki / t_ff are not holding it. "
         "CSP: raising Ki is what removes that leftover error. Raising Kp (LOC_KP) makes it stiffer but does not cancel a constant load by itself. "
         "OCM / MIT has kp, kd, and t_ff. It has no Ki. Use t_ff to cancel the weight. The sign that shrinks static error is the one that lifts."),
        ("OCM is MIT",
         "OCM here is operation mode: each command is [angle, velocity, torque_ff, kp, kd]. "
         "That is the MIT impedance controller. kd is the damper. The task list's 'KI' belongs to CSP (VEL_KI), not to this mode."),
        ("Drag test",
         "In OCM, hold a target, then:  record drag 8. Pull the weight by hand, let go, and type:  mark drag. "
         "recovery_time_s is how long the angle takes to stay near the command after that mark. "
         "fault_or_shutdown is 'comms error' or 'torque collapsed while off target' if the motor gives up."),
        ("Commands",
         "weight 1    tag 0, 1, or 3 kg.   trial 1.0    step and record.   "
         "kp / kd / ki / accel / tff / vff change one number.   "
         "CSP sheets go in data/csp/csp_trials.xlsx. OCM sheets go in data/ocm/ocm_trials.xlsx. "
         "Home notes go in data/home/home_position.xlsx. "
         "Close the file in Excel before the next trial, or the script writes a second file."),
    ]
    for i, (label, text) in enumerate(lines, start=3):
        sheet.cell(i, 1, label).font = LABEL_FONT
        sheet.cell(i, 1).alignment = Alignment(vertical="top")
        cell = sheet.cell(i, 2, text)
        cell.alignment = Alignment(wrap_text=True, vertical="top")
        sheet.row_dimensions[i].height = 48
    sheet.column_dimensions["A"].width = 28
    sheet.column_dimensions["B"].width = 120
    sheet.page_setup.orientation = "landscape"
    sheet.page_setup.fitToPage = True
    sheet.page_setup.fitToWidth = 1
    sheet.page_setup.fitToHeight = 1
    sheet.sheet_properties.pageSetUpPr.fitToPage = True


def _style_series(series, color: str, dash: str, with_markers: bool) -> None:
    series.graphicalProperties = GraphicalProperties(
        ln=LineProperties(solidFill=color, w=22000, prstDash=dash)
    )
    if with_markers:
        series.marker = Marker(symbol="circle", size=6)
        series.marker.graphicalProperties = GraphicalProperties(
            solidFill=color,
            ln=LineProperties(solidFill=color, w=8000),
        )
    else:
        series.marker = Marker(symbol="none")


def _series(sheet, col: int, last_row: int, xvalues, title: str) -> Series:
    values = Reference(sheet, min_col=col, min_row=DATA_HEADER_ROW + 1, max_row=last_row)
    return Series(values, xvalues, title=title)


def _angle_chart(sheet, last_row: int, title: str, include_instruction: bool) -> ScatterChart:
    chart = ScatterChart()
    chart.title = title
    chart.x_axis.title = "time (s)"
    chart.y_axis.title = "angle (rad)"
    chart.style = 10
    chart.legend.position = "b"
    chart.x_axis.scaling.min = 0
    chart.x_axis.numFmt = "0.00"
    chart.y_axis.numFmt = "0.00"
    chart.y_axis.majorGridlines = None
    xvalues = Reference(sheet, min_col=COL_T, min_row=DATA_HEADER_ROW + 1, max_row=last_row)

    measured = _series(sheet, COL_MEASURED, last_row, xvalues, "measured angle")
    command = _series(sheet, COL_COMMAND, last_row, xvalues, "desired path")
    _style_series(measured, NAVY, "solid", with_markers=True)
    _style_series(command, ORANGE, "dash", with_markers=False)
    chart.series.append(measured)
    chart.series.append(command)
    if include_instruction:
        instruction = _series(sheet, COL_INSTRUCTION, last_row, xvalues, "accel-limit instruction")
        _style_series(instruction, GREEN, "lgDash", with_markers=False)
        chart.series.append(instruction)
    chart.width = 18
    chart.height = 8
    return chart


def _torque_chart(sheet, last_row: int) -> ScatterChart:
    chart = ScatterChart()
    chart.title = "Torque"
    chart.x_axis.title = "time (s)"
    chart.y_axis.title = "torque (N·m)"
    chart.style = 12
    chart.legend = None
    chart.x_axis.scaling.min = 0
    chart.x_axis.numFmt = "0.00"
    chart.y_axis.numFmt = "0.00"
    xvalues = Reference(sheet, min_col=COL_T, min_row=DATA_HEADER_ROW + 1, max_row=last_row)
    series = _series(sheet, COL_TORQUE, last_row, xvalues, "torque")
    _style_series(series, GOLD, "solid", with_markers=False)
    chart.series.append(series)
    chart.width = 18
    chart.height = 6
    return chart


def _put_metrics_block(sheet, meta: dict, metrics: dict) -> None:
    sheet["A1"] = meta["name"]
    sheet["A1"].font = Font(bold=True, size=14, color=NAVY)
    sheet.merge_cells("A1:C1")
    pairs = [
        ("Mode", meta["mode"]),
        ("Load", f"{meta['load_kg']:g} kg"),
        ("Gravity torque once cable is tight", f"{meta['gravity_torque_Nm']:.3f} N·m"),
        ("Target", f"{meta['target_rad']:.3f} rad"),
        ("Lab window", f"{meta['lab_window_s']:.2f} s"),
        ("Kp / Kd / Ki", f"{meta['kp']:g} / {meta['kd']:g} / {meta['ki']:g}"),
        ("t_ff / v_ff", f"{meta['t_ff']:g} / {meta['v_ff']:g}"),
        ("Speed limit / accel limit", f"{meta['max_speed']:g} rad/s  /  {meta['max_accel']:g} rad/s²"),
        ("Rotation during the lab window", _fmt_rad(metrics["rotation_in_window_rad"])),
        ("Instruction rotation in that window", _fmt_rad(metrics["instruction_in_window_rad"])),
        ("Measured − instruction at window end", _fmt_rad(metrics["window_tracking_error_rad"])),
        ("Overshoot", _fmt_overshoot(metrics)),
        ("Static error (last 20% of capture)", _fmt_rad(metrics["static_error_rad"])),
        ("Settling time", _fmt_s(metrics["settling_time_s"])),
        ("Recovery time after mark drag", _fmt_recovery(metrics)),
        ("Peak |torque|", _fmt_nm(metrics["peak_abs_torque_Nm"])),
        ("Fault or sudden shutdown", metrics["fault_or_shutdown"]),
    ]
    for i, (label, value) in enumerate(pairs, start=2):
        sheet.cell(i, 1, label).font = LABEL_FONT
        sheet.cell(i, 2, value)
        sheet.cell(i, 1).border = THIN
        sheet.cell(i, 2).border = THIN
    sheet.column_dimensions["A"].width = 42
    sheet.column_dimensions["B"].width = 28
    sheet.column_dimensions["C"].width = 22


def _fmt_rad(value) -> str:
    if value is None:
        return "-"
    return f"{value:+.3f} rad   ({math.degrees(value):+.1f} deg)"


def _fmt_s(value) -> str:
    if value is None:
        return "did not settle inside the band"
    return f"{value:.2f} s"


def _fmt_recovery(metrics: dict) -> str:
    if not metrics.get("drag_marked"):
        return "no drag marked"
    return _fmt_s(metrics["recovery_time_s"])


def _fmt_nm(value) -> str:
    if value is None:
        return "-"
    return f"{value:.3f} N·m"


def _fmt_overshoot(metrics: dict) -> str:
    if metrics["overshoot_rad"] is None:
        return "-"
    text = f"{metrics['overshoot_rad']:.3f} rad"
    if metrics["overshoot_pct"] is not None:
        text += f"   ({metrics['overshoot_pct']:.1f}% of the move)"
    return text


def _write_rows(sheet, rows: list[dict]) -> int:
    for col, text in enumerate(HEADERS, start=1):
        cell = sheet.cell(DATA_HEADER_ROW, col, text)
        cell.fill = HEADER_FILL
        cell.font = HEADER_FONT
    for r_i, row in enumerate(rows):
        excel_row = DATA_HEADER_ROW + 1 + r_i
        for c_i, key in enumerate(HEADERS, start=1):
            value = row.get(key, "")
            cell = sheet.cell(excel_row, c_i, value)
            if isinstance(value, float):
                cell.number_format = "0.0000"
    last = DATA_HEADER_ROW + len(rows)
    sheet.auto_filter.ref = f"A{DATA_HEADER_ROW}:{get_column_letter(len(HEADERS))}{last}"
    sheet.freeze_panes = f"A{DATA_HEADER_ROW + 1}"
    for col in range(1, len(HEADERS) + 1):
        if col > 2:
            sheet.column_dimensions[get_column_letter(col)].width = 16
    return last


def _next_trial_number(workbook) -> int:
    summary = workbook["Summary"]
    number = 0
    for row in summary.iter_rows(min_row=2, max_col=1, values_only=True):
        if isinstance(row[0], int):
            number = max(number, row[0])
    return number + 1


def save_trial(rows: list[dict], meta: dict) -> tuple[Path, dict, str]:
    """Append one trial. Returns workbook path, metrics, and the sheet name."""
    folder = data_dir(meta["mode"])
    csv_path = folder / f"{_safe_filename(meta['name'])}.csv"
    _write_csv(csv_path, rows)

    metrics = analyze(rows, float(meta["lab_window_s"]))
    path = workbook_path(meta["mode"])
    workbook = _load_or_create(path)
    trial_number = _next_trial_number(workbook)
    title = _unique_title(workbook, _sheet_title(trial_number, meta["mode"], meta["motion"]))
    sheet = workbook.create_sheet(title)
    _put_metrics_block(sheet, meta, metrics)
    last_row = _write_rows(sheet, rows)
    if last_row > DATA_HEADER_ROW:
        sheet.add_chart(
            _angle_chart(sheet, last_row, _chart_title(meta), include_instruction=meta["mode"] == "CSP"),
            "D2",
        )
        sheet.add_chart(_torque_chart(sheet, last_row), "D18")

    summary = workbook["Summary"]
    summary.append([
        trial_number,
        datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        title,
        meta["mode"],
        meta["motion"],
        meta["load_kg"],
        round(meta["gravity_torque_Nm"], 4),
        meta["target_rad"],
        meta["lab_window_s"],
        meta["capture_s"],
        meta["kp"],
        meta["kd"],
        meta["ki"],
        meta["t_ff"],
        meta["v_ff"],
        meta["max_speed"],
        meta["max_accel"],
        _round(metrics["start_rad"]),
        _round(metrics["rotation_in_window_rad"]),
        _round(metrics["rotation_in_window_deg"]),
        _round(metrics["instruction_in_window_rad"]),
        _round(metrics["window_tracking_error_rad"]),
        _round(metrics["overshoot_rad"]),
        _round(metrics["overshoot_pct"]),
        _round(metrics["static_error_rad"]),
        _round(metrics["settling_time_s"]),
        _round(metrics["recovery_time_s"]),
        _round(metrics["peak_abs_torque_Nm"]),
        metrics["fault_or_shutdown"],
        str(csv_path.name),
        meta.get("notes") or "",
    ])
    saved = _save_workbook(workbook, path)
    return saved, metrics, title


def append_note(mode: str, angle: float, load_kg: float, text: str) -> Path:
    path = workbook_path("HOME")
    workbook = _load_or_create(path)
    workbook["Notes"].append([
        datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        mode,
        round(float(angle), 4),
        load_kg,
        text,
    ])
    return _save_workbook(workbook, path)


def append_home_event(action: str, angle_before: float, angle_after: float, note: str = "") -> Path:
    path = workbook_path("HOME")
    workbook = _load_or_create(path)
    if "Events" not in workbook.sheetnames:
        _write_header_row(
            workbook.create_sheet("Events", 0),
            ["saved_at", "action", "angle_before_rad", "angle_after_rad", "note"],
        )
    workbook["Events"].append([
        datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        action,
        round(float(angle_before), 4),
        round(float(angle_after), 4),
        note,
    ])
    return _save_workbook(workbook, path)


def _chart_title(meta: dict) -> str:
    return (
        f"{meta['mode']}  target {meta['target_rad']:.2f} rad  "
        f"{meta['load_kg']:g} kg  Kp {meta['kp']:g}"
    )


def _round(value):
    if value is None:
        return None
    return round(float(value), 4)


def _safe_filename(name: str) -> str:
    clean = re.sub(r"[^\w.\-]+", "_", name.strip())
    return clean[:80] or "trial"


def _write_csv(path: Path, rows: list[dict]) -> None:
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=HEADERS, restval="")
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key, "") for key in HEADERS})


def _save_workbook(workbook, path: Path) -> Path:
    try:
        workbook.save(path)
        return path
    except PermissionError:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        fallback = path.with_name(f"{path.stem}_{stamp}{path.suffix}")
        workbook.save(fallback)
        print(f"Could not write {path.name} because it is open in Excel.")
        print(f"Wrote {fallback.name} instead. Close the spreadsheet, then run the next trial.")
        return fallback


def format_metrics(metrics: dict, horizon_s: float) -> str:
    rot = metrics["rotation_in_window_rad"]
    instr = metrics["instruction_in_window_rad"]
    lines = [
        f"  rotation in {horizon_s:.2f}s: {_fmt_rad(rot)}",
        f"  accel-limit instruction in that window: {_fmt_rad(instr)}",
        f"  measured - instruction: {_fmt_rad(metrics['window_tracking_error_rad'])}",
        f"  overshoot: {_fmt_overshoot(metrics)}",
        f"  static error: {_fmt_rad(metrics['static_error_rad'])}",
        f"  settling: {_fmt_s(metrics['settling_time_s'])}",
    ]
    if metrics.get("drag_marked"):
        lines.append(f"  recovery after drag: {_fmt_recovery(metrics)}")
    lines.append(f"  fault/shutdown: {metrics['fault_or_shutdown']}")
    return "\n".join(lines)
