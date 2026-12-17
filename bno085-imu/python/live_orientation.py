"""
Live roll / pitch / yaw from Orientation_Plotter.ino.

Close the Arduino Serial Monitor and Serial Plotter first. They hold the port.

    python live_orientation.py COM8

Tilt the IMU. Close the window when you are done.
A CSV and a PNG are written to python/captures/.
"""

from __future__ import annotations

import csv
import re
import sys
import time
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import serial
from matplotlib.animation import FuncAnimation
from serial.tools import list_ports

BAUD = 115200
WINDOW_S = 15.0
LINE = re.compile(
    r"roll:\s*([+-]?\d+(?:\.\d+)?)\s*,\s*pitch:\s*([+-]?\d+(?:\.\d+)?)\s*,\s*yaw:\s*([+-]?\d+(?:\.\d+)?)"
)

HERE = Path(__file__).resolve().parent
CAPTURES = HERE / "captures"


def list_com_ports() -> None:
    ports = list(list_ports.comports())
    if not ports:
        print("No COM ports found. Plug in the Teensy.")
        return
    print("COM ports:")
    for port in ports:
        print(f"  {port.device}  {port.description}")


def main() -> None:
    if len(sys.argv) != 2:
        print("Usage: python live_orientation.py COM8")
        list_com_ports()
        sys.exit(1)

    port_name = sys.argv[1]
    ser = serial.Serial(port_name, BAUD, timeout=0.05)
    time.sleep(2.0)
    ser.reset_input_buffer()

    t0 = time.perf_counter()
    samples: list[tuple[float, float, float, float]] = []

    fig, ax = plt.subplots(figsize=(9, 4.5))
    roll_line, = ax.plot([], [], label="roll")
    pitch_line, = ax.plot([], [], label="pitch")
    yaw_line, = ax.plot([], [], label="yaw")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("angle (deg)")
    ax.set_title("BNO085 orientation — Game RV")
    ax.legend(loc="upper right")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()

    def update(_frame: int):
        while ser.in_waiting:
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            match = LINE.search(raw)
            if not match:
                continue
            now = time.perf_counter() - t0
            roll, pitch, yaw = (float(match.group(i)) for i in (1, 2, 3))
            samples.append((now, roll, pitch, yaw))

        shown = [row for row in samples if row[0] >= (samples[-1][0] - WINDOW_S)] if samples else []
        if not shown:
            return roll_line, pitch_line, yaw_line

        xs = [row[0] for row in shown]
        roll_line.set_data(xs, [row[1] for row in shown])
        pitch_line.set_data(xs, [row[2] for row in shown])
        yaw_line.set_data(xs, [row[3] for row in shown])
        ax.set_xlim(xs[0], max(xs[-1], xs[0] + 1.0))
        ymin = min(min(row[1], row[2], row[3]) for row in shown)
        ymax = max(max(row[1], row[2], row[3]) for row in shown)
        pad = max(5.0, 0.1 * (ymax - ymin))
        ax.set_ylim(ymin - pad, ymax + pad)
        return roll_line, pitch_line, yaw_line

    def save_and_close(_event=None) -> None:
        if not samples:
            print("No orientation lines received. Check the sketch and the COM port.")
            return
        CAPTURES.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = CAPTURES / f"orientation_{stamp}.csv"
        png_path = CAPTURES / f"orientation_{stamp}.png"
        with csv_path.open("w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["t_s", "roll_deg", "pitch_deg", "yaw_deg"])
            writer.writerows(samples)
        fig.savefig(png_path, dpi=150)
        print(f"Saved {csv_path}")
        print(f"Saved {png_path}")

    fig.canvas.mpl_connect("close_event", save_and_close)
    animation = FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
    try:
        plt.show()
    finally:
        animation.event_source.stop()
        ser.close()


if __name__ == "__main__":
    main()
