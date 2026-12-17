# python graphs/make_graphs.py

"""Overlay the rows in data/trials.csv that share a graph name."""

from __future__ import annotations

import csv
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
DATA = PROJECT / "data"
LIST = DATA / "trials.csv"
OUT = Path(__file__).resolve().parent

# Shown under the legend when every trial on the graph has the same value.
HELD = (
    ("target_rad", "target", " rad"),
    ("kp", "Kp", ""),
    ("kd", "Kd", ""),
    ("ki", "Ki", ""),
    ("t_ff", "t_ff", " N·m"),
    ("v_ff", "v_ff", ""),
    ("ramp_s", "ramp", " s"),
    ("load_kg", "load", " kg"),
)


def main() -> None:
    groups: dict[str, list[dict]] = {}
    with LIST.open(newline="") as handle:
        for row in csv.DictReader(handle):
            if row.get("use", "").strip().lower() not in ("yes", "y", "1", "true"):
                continue
            name = row.get("graph", "").strip()
            if not name:
                continue
            groups.setdefault(name, []).append(row)
    if not groups:
        print(f"No rows selected in {LIST}")
        return
    for name, rows in groups.items():
        missing = [row["file"] for row in rows if not (DATA / row["file"]).is_file()]
        if missing:
            print(f"waiting on data for {name}:")
            for item in missing:
                print(f"  {item}")
            continue
        trials = [_load(row) for row in rows]
        title = name.replace("_", " ")
        angle = OUT / f"{name}.png"
        torque = OUT / f"{name}_torque.png"
        _draw_angle(angle, title, trials)
        _draw_torque(torque, title, trials)
        print(angle)
        print(torque)


def _load(row: dict) -> dict:
    path = DATA / row["file"]
    with path.open(newline="") as handle:
        raw = list(csv.DictReader(handle))
    params = {}
    first = raw[0]
    for key, _name, _unit in HELD:
        params[key] = row.get(key) or first.get(key) or ""
    return {
        "label": row["label"].strip(),
        "t": [float(item["t_s"]) for item in raw],
        "measured": [float(item["measured_rad"]) for item in raw],
        "command": [float(item["command_rad"]) for item in raw],
        "torque": [float(item["torque_Nm"]) for item in raw],
        "params": params,
    }


def _draw_angle(path: Path, title: str, trials: list[dict]) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FormatStrFormatter, MaxNLocator

    same_reference = _same_command(trials)
    fig, ax = plt.subplots(figsize=(10, 5.8))
    measured = []
    order = _paint_order(len(trials))
    for layer, index in enumerate(order):
        trial = trials[index]
        color = f"C{index % 10}"
        line, = ax.plot(
            trial["t"],
            trial["measured"],
            color=color,
            linewidth=2.0,
            label=trial["label"],
            zorder=2 + layer,
        )
        measured.append((index, line))
        if not same_reference:
            ax.plot(trial["t"], trial["command"], color=color, linewidth=1.2, linestyle="--", zorder=1)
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
    _key(ax, min(3, len(trials) + (1 if same_reference else 0)), _held(trials), handles)
    fig.tight_layout()
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def _paint_order(count: int) -> list[int]:
    # Green (C2) is drawn first, so it sits behind. Orange (C1) is drawn last.
    indexes = list(range(count))
    green = [i for i in indexes if i % 10 == 2]
    orange = [i for i in indexes if i % 10 == 1]
    rest = [i for i in indexes if i % 10 not in (1, 2)]
    return green + rest + orange


def _draw_torque(path: Path, title: str, trials: list[dict]) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FormatStrFormatter, MaxNLocator

    fig, ax = plt.subplots(figsize=(10, 5.8))
    measured = []
    order = _paint_order(len(trials))
    for layer, index in enumerate(order):
        trial = trials[index]
        line, = ax.plot(
            trial["t"],
            trial["torque"],
            color=f"C{index % 10}",
            linewidth=1.6,
            label=trial["label"],
            zorder=2 + layer,
        )
        measured.append((index, line))
    ax.set_title(title + "\nmeasured torque", pad=12)
    ax.set_xlabel("time (s)", labelpad=8)
    ax.set_ylabel("torque (N·m)", labelpad=8)
    ax.xaxis.set_major_locator(MaxNLocator(nbins=6, min_n_ticks=4))
    ax.yaxis.set_major_locator(MaxNLocator(nbins=6))
    ax.xaxis.set_major_formatter(FormatStrFormatter("%.2f"))
    ax.yaxis.set_major_formatter(FormatStrFormatter("%.2f"))
    ax.grid(True, color="#e6e6e6", linewidth=0.7)
    ax.margins(x=0.02, y=0.08)
    handles = [line for _index, line in sorted(measured)]
    _key(ax, min(3, len(trials)), _held(trials), handles)
    fig.tight_layout()
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def _held(trials: list[dict]) -> str:
    parts = []
    for key, name, unit in HELD:
        values = []
        for trial in trials:
            text = str(trial["params"].get(key, "")).strip()
            if text == "":
                continue
            values.append(f"{float(text):g}")
        if len(values) != len(trials) or len(set(values)) != 1:
            continue
        parts.append(f"{name} = {values[0]}{unit}")
    if not parts:
        return ""
    return "held constant:  " + "   ·   ".join(parts)


def _key(ax, ncol: int, held: str, handles=None) -> None:
    labels = [handle.get_label() for handle in handles] if handles else None
    ax.legend(
        handles,
        labels,
        loc="upper center",
        bbox_to_anchor=(0.5, -0.18),
        ncol=ncol,
        frameon=False,
    )
    if not held:
        return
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


if __name__ == "__main__":
    main()
