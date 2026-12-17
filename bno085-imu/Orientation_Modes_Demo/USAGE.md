# Usage — Orientation Modes Demo

Sketch: `Orientation_Modes_Demo.ino`

Streams orientation from one BNO085 on **Teensy 4.1 Serial2** and lets you
**switch fusion modes** from the Serial Monitor.

## Prerequisites

See [`../README.md`](../README.md) for Arduino IDE, Teensyduino, and
**Adafruit BNO08x**.

For Absolute / Geomagnetic / ARVR-absolute modes, calibrate first:
[`../BNO085_UART_Calibration/`](../BNO085_UART_Calibration/).

## Wiring (Serial2)

| BNO085 | Teensy 4.1 |
|---|---|
| GND | GND |
| VIN | 3.3 V or 5 V |
| **P1** | **3.3 V** (UART) |
| SCL | Pin **8** (TX2) |
| SDA | Pin **7** (RX2) |

## Steps

1. Wire one BNO085 to Serial2.
2. Open `Orientation_Modes_Demo.ino` → Board **Teensy 4.1** → **Upload**.
3. Serial Monitor at **115200** baud.
4. Confirm `BNO08x found on Serial2.`
5. Switch modes by typing a digit and pressing Enter.

## Mode commands

| Key | Mode | Sensors | Notes |
|---|---|---|---|
| **`1`** | Absolute RV | accel + gyro + **mag** | North-referenced yaw; mag noise can jump heading |
| **`2`** | Game RV | accel + gyro | Smooth; **yaw drifts** over time (no mag) |
| **`3`** | Geomagnetic RV | accel + mag | More mag-dependent; weaker dynamics |
| **`4`** | AR/VR Stabilized Absolute RV | stabilized absolute | Smoother absolute-style output |
| **`5`** | AR/VR Stabilized Game RV | stabilized game | Smoother game-style output (no mag) |
| **`h`** | Help | — | Reprint command list |

Default at boot: **Absolute RV** (`1`).

## What to look for

- Tilt the board: roll/pitch should track in every mode.
- Spin in yaw under Absolute (`1`): heading should settle near a compass direction.
- Spin in yaw under Game (`2`): motion is smooth, but heading can slowly walk if left still.
- Near motors / steel: Absolute yaw may jump; Game usually stays smoother.

Example line:

```text
[Game RV] quat w=+0.99 x=+0.01 y=-0.04 z=+0.12 | R= +1.4 P= -5.2 Y=+13.8 deg | status=3 | ~100 Hz
```

## Troubleshooting

| Symptom | Check |
|---|---|
| `Failed to find BNO08x` | P1→3.3V; TX2→SCL, RX2←SDA; GND |
| Mode enable failed | Power-cycle; re-upload; try mode `1` again |
| Absolute yaw jumps | Mag disturbance; run calibration; try Game RV (`2`) |
| `Telemetry stale` | Loose UART wire; power |

## Related

- Calibration: [`../BNO085_UART_Calibration/`](../BNO085_UART_Calibration/)
- Kit overview: [`../README.md`](../README.md)
