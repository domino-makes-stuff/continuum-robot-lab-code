"""
Overlay the trials where one number changed.

    python source/plot_sweeps.py

Reads the CSVs in data/ocm and data/csp. Writes one PNG per sweep into
data/ocm/plots and data/csp/plots. A CSV is only the numbers. The PNG is the graph.
"""

from __future__ import annotations

import csv
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
DATA_DIR = PROJECT / "data"

# Trials belong on the same graph when every field except this one matches.
OCM_SWEEPS = (
    ("kp", "Kp", "Kp = {value:g}"),
    ("kd", "Kd", "Kd = {value:g}"),
    ("t_ff", "torque feedforward", "t_ff = {value:g} N·m"),
    ("ramp_s", "ramp time", "ramp = {value:g} s"),
)
CSP_SWEEPS = (
    ("kp", "Kp", "Kp = {value:g}"),
    ("ki", "Ki", "Ki = {value:g}"),
)
FIELDS = (
    "target_rad",
    "kp",
    "kd",
    "ki",
    "t_ff",
    "v_ff",
    "ramp_s",
    "load_kg",
    "max_speed",
    "max_accel",
)


def update(mode: str) -> list[Path]:
    mode = mode.upper()
    folder = DATA_DIR / ("ocm" if mode == "OCM" else "csp")
    sweeps = OCM_SWEEPS if mode == "OCM" else CSP_SWEEPS
    trials = _load_trials(folder)
    written: list[Path] = []
    out = folder / "plots"
    for field, title, label in sweeps:
        groups: dict[tuple, list[dict]] = {}
        for trial in trials:
            if trial["values"].get(field) is None:
                continue
            key = tuple(
                (name, trial["values"].get(name))
                for name in FIELDS
                if name != field
            )
            groups.setdefault(key, []).append(trial)
        for members in groups.values():
            newest: dict[float, dict] = {}
            for trial in members:
                value = trial["values"][field]
                if _replaced(field, value):
                    continue
                newest[value] = trial
            if len(newest) < 2:
                continue
            ordered = [newest[value] for value in sorted(newest)]
            out.mkdir(parents=True, exist_ok=True)
            path = out / _filename(mode, field, ordered[0]["values"], field)
            _draw(path, f"{mode}: changing {title}", label, ordered, field)
            written.append(path)
    return written


def _load_trials(folder: Path) -> list[dict]:
    trials = []
    if not folder.is_dir():
        return trials
    for path in sorted(folder.glob("*.csv"), key=lambda item: item.stat().st_mtime):
        with path.open(newline="") as handle:
            reader = csv.DictReader(handle)
            if reader.fieldnames is None or "ramp_s" not in reader.fieldnames:
                continue
            if "measured_rad" not in reader.fieldnames or "t_s" not in reader.fieldnames:
                continue
            rows = [row for row in reader if row.get("t_s") and row.get("measured_rad")]
        if len(rows) < 2:
            continue
        first = rows[0]
        values = {}
        for name in FIELDS:
            if name == "target_rad":
                values[name] = _number(rows[-1].get("command_rad"))
            else:
                values[name] = _number(first.get(name))
        trials.append({
            "path": path,
            "values": values,
            "t": [_number(row["t_s"]) for row in rows],
            "measured": [_number(row["measured_rad"]) for row in rows],
            "command": [_number(row["command_rad"]) for row in rows],
        })
    return trials


def _paint_order(count: int) -> list[int]:
    indexes = list(range(count))
    green = [i for i in indexes if i % 10 == 2]
    orange = [i for i in indexes if i % 10 == 1]
    rest = [i for i in indexes if i % 10 not in (1, 2)]
    return green + rest + orange


def _replaced(field: str, value: float) -> bool:
    # Kp 10 and 40 are being replaced by 1 and 100. t_ff 1 and 1.8 by 10 and 25.
    old = {"kp": (10, 40), "t_ff": (1, 1.8)}
    return any(abs(value - item) < 1e-4 for item in old.get(field, ()))


def _held(trials: list[dict], field: str) -> str:
    names = {
        "target_rad": ("target", " rad"),
        "kp": ("Kp", ""),
        "kd": ("Kd", ""),
        "ki": ("Ki", ""),
        "t_ff": ("t_ff", " N·m"),
        "v_ff": ("v_ff", ""),
        "ramp_s": ("ramp", " s"),
        "load_kg": ("load", " kg"),
    }
    parts = []
    for key, (name, unit) in names.items():
        if key == field:
            continue
        values = [trial["values"].get(key) for trial in trials]
        if any(item is None for item in values):
            continue
        if len({f"{item:g}" for item in values}) != 1:
            continue
        parts.append(f"{name} = {values[0]:g}{unit}")
    if not parts:
        return ""
    return "held constant:  " + "   ·   ".join(parts)


def _draw(path: Path, title: str, label: str, trials: list[dict], field: str) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FormatStrFormatter, MaxNLocator

    same_reference = _same_command(trials)
    fig, ax = plt.subplots(figsize=(10, 5.8))
    order = _paint_order(len(trials))
    measured = []
    for layer, index in enumerate(order):
        trial = trials[index]
        color = f"C{index % 10}"
        value = _label_value(label, trial)
        line, = ax.plot(
            trial["t"],
            trial["measured"],
            color=color,
            linewidth=2.0,
            label=label.format(value=value),
            zorder=2 + layer,
        )
        measured.append((index, line))
        if not same_reference:
            ax.plot(
                trial["t"],
                trial["command"],
                color=color,
                linewidth=1.2,
                linestyle="--",
                zorder=1,
            )
    reference = None
    if same_reference:
        reference, = ax.plot(
            trials[0]["t"],
            trials[0]["command"],
            color="black",
            linewidth=1.4,
            linestyle="--",
            label="reference",
            zorder=2 + len(order),
        )
    ax.set_title(title + "\nsolid = measured,  dashed = reference", pad=12)
    ax.set_xlabel("time (s)", labelpad=8)
    ax.set_ylabel("angle (rad)", labelpad=8)
    ax.xaxis.set_major_locator(MaxNLocator(nbins=6, min_n_ticks=4))
    ax.yaxis.set_major_locator(MaxNLocator(nbins=6))
    ax.xaxis.set_major_formatter(FormatStrFormatter("%.2f"))
    ax.yaxis.set_major_formatter(FormatStrFormatter("%.2f"))
    ax.grid(True, color="#e6e6e6", linewidth=0.7)
    ax.margins(x=0.02, y=0.08)
    handles = [line for _index, line in sorted(measured)]
    if reference is not None:
        handles.append(reference)
    ax.legend(
        handles,
        [handle.get_label() for handle in handles],
        loc="upper center",
        bbox_to_anchor=(0.5, -0.18),
        ncol=min(3, len(trials) + (1 if same_reference else 0)),
        frameon=False,
    )
    held = _held(trials, field)
    if held:
        ax.text(
            0.5,
            -0.36,
            held,
            transform=ax.transAxes,
            ha="center",
            va="top",
            fontsize=10,
            color="#333333",
            clip_on=False,
        )
    fig.tight_layout()
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def _label_value(label: str, trial: dict) -> float:
    if label.startswith("Kp"):
        return trial["values"]["kp"]
    if label.startswith("Kd"):
        return trial["values"]["kd"]
    if label.startswith("Ki"):
        return trial["values"]["ki"]
    if label.startswith("t_ff"):
        return trial["values"]["t_ff"]
    return trial["values"]["ramp_s"]


def _same_command(trials: list[dict]) -> bool:
    base_t = trials[0]["t"]
    base_c = trials[0]["command"]
    for trial in trials[1:]:
        for t, command in zip(trial["t"], trial["command"]):
            expected = _at_time(base_t, base_c, t)
            if expected is None or abs(command - expected) > 0.02:
                return False
    return True


def _at_time(times: list[float], values: list[float], t: float) -> float | None:
    if t < times[0] - 1e-6 or t > times[-1] + 1e-6:
        return None
    for index in range(1, len(times)):
        if times[index] >= t:
            span = times[index] - times[index - 1]
            if span <= 0:
                return values[index]
            mix = (t - times[index - 1]) / span
            return values[index - 1] + mix * (values[index] - values[index - 1])
    return values[-1]


def _filename(mode: str, field: str, values: dict, skip: str) -> str:
    bits = [mode.lower(), field]
    for name in ("target_rad", "kp", "kd", "ki", "t_ff", "ramp_s", "load_kg"):
        if name == skip or values.get(name) is None:
            continue
        bits.append(f"{name}{values[name]:g}")
    return "_".join(bits) + ".png"


def _number(text) -> float | None:
    if text is None or text == "":
        return None
    return round(float(text), 5)


def main() -> None:
    pictures = update("OCM") + update("CSP")
    if not pictures:
        print("No overlay yet. Run at least two trials that change only one number.")
        return
    for picture in pictures:
        print(picture)


if __name__ == "__main__":
    main()
