# Usage — BNO085 UART Calibration

Sketch: `BNO085_UART_Calibration.ino`

Calibrates one BNO085 over **Teensy 4.1 Serial2**, then saves Dynamic
Calibration Data (**DCD**) into **that module’s flash**.

This is **sensor intrinsic calibration** (accel / gyro / mag). It is **not**:

- robot home / straight-pose `q0`
- IMU-to-robot axis mapping
- OptiTrack world alignment

## Prerequisites

See the kit root [`README.md`](../README.md) for Arduino IDE, Teensyduino, and
**Adafruit BNO08x** library install.

## Wiring (Serial2 only)

| BNO085 | Teensy 4.1 |
|---|---|
| GND | GND |
| VIN | 3.3 V or 5 V (Adafruit breakout) |
| **P1** | **3.3 V** (UART mode) |
| SCL | Pin **8** (TX2) |
| SDA | Pin **7** (RX2) |

## Steps

1. Connect **one** BNO085 to Serial2 as above.
2. In Arduino IDE: Board = **Teensy 4.1**, open this `.ino`, **Upload**.
3. Open **Serial Monitor** at **115200** baud.
4. Confirm `BNO08x found on Serial2.`
5. Follow the printed procedure (and the physical steps below).
6. When the monitor shows `READY TO SAVE`, type **`s`** and press Enter.
7. Wait for `DCD saved successfully`, wait ≥1 s, then power-cycle.

Calibrate **each physical module separately**, then label it. DCD lives on
the BNO085, not on the Teensy.

## Physical calibration procedure

Accuracy printed as `MAG=` and `ROT=`:

| Value | Meaning |
|---|---|
| 0 | unreliable |
| 1 | low |
| 2 | medium |
| 3 | high |

### 1. Gyro

- Leave the IMU **completely still** on a rigid surface for 5–10+ seconds.

### 2. Accelerometer

Hold each of the **six faces** upward for 3–5 seconds (slow, no slamming).

### 3. Magnetometer

- Move away from steel tables, tools, magnets, speakers, and high-current wires.
- Slow figure-eights and rotations about **all three axes**.
- Spinning only about vertical is not enough.

### 4. Save

Keep moving until **MAG ≥ 2** and **ROT ≥ 2** (prefer 3) for ≥10 seconds, then
send **`s`**.

## Verify after power cycle

1. Power-cycle the BNO085 / Teensy.
2. Re-upload or just re-open this sketch (or the Absolute Orientation Demo).
3. Status should reach medium/high faster than a cold uncalibrated sensor.
4. While still, yaw/pitch/roll should not wander wildly.

## Troubleshooting

| Symptom | Check |
|---|---|
| `Failed to find BNO08x` | P1→3.3V, TX/RX direction, GND, power |
| MAG stuck at 0–1 | Magnetic environment; broader figure-eights |
| Save rejected | Need MAG and ROT both ≥ 2 |
| Module resets often | Do not enable extra reports in this sketch |

## Related

After a successful save, use
[`../Orientation_Modes_Demo/`](../Orientation_Modes_Demo/) to stream
orientation and compare Absolute vs Game RV (and other modes).
