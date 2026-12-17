# BNO085 Intro — Dominic

Arduino IDE kit for one **Teensy 4.1** + one **Adafruit BNO085** on
**Serial2** (UART / SHTP).

## Hardware wiring (Serial2)

| BNO085 | Teensy 4.1 | Notes |
|---|---|---|
| **GND** | GND | Common ground |
| **VIN** | 3.3 V or 5 V | Adafruit breakout |
| **P1** | **3.3 V** | **Required** for UART mode |
| **SCL** | Pin **8** (TX2) | Teensy TX → BNO RX |
| **SDA** | Pin **7** (RX2) | Teensy RX ← BNO TX |

```text
  Teensy 4.1                         BNO085
  ----------                         ------
  3.3V  ---------------------------  P1
  3.3V or 5V ---------------------  VIN
  GND  ---------------------------  GND
  Pin 8 (TX2) --------------------  SCL
  Pin 7 (RX2) --------------------  SDA
```

## Folder map

| Folder | Purpose | Guide |
|---|---|---|
| [`BNO085_UART_Calibration/`](BNO085_UART_Calibration/) | Calibrate accel/gyro/mag and **save DCD** (`s`) | [`USAGE.md`](BNO085_UART_Calibration/USAGE.md) |
| [`Orientation_Modes_Demo/`](Orientation_Modes_Demo/) | Stream quat + Euler; **switch modes** (Absolute / Game / …) live | [`USAGE.md`](Orientation_Modes_Demo/USAGE.md) |

**Suggested order**

1. Wire Serial2.
2. Upload **Orientation Modes Demo** — confirm UART works (default Absolute RV).
3. Try keys **`1`–`5`** to compare Absolute vs Game vs other RVs.
4. Run **Calibration**, save with **`s`**, power-cycle.
5. Re-run the demo (especially Absolute / Geomagnetic modes).

## Orientation modes (demo)

In the Serial Monitor (115200), send:

| Key | Mode |
|---|---|
| `1` | Absolute Rotation Vector (mag on) |
| `2` | Game Rotation Vector (no mag) |
| `3` | Geomagnetic Rotation Vector |
| `4` | AR/VR Stabilized Absolute RV |
| `5` | AR/VR Stabilized Game RV |
| `h` | Help |

## Software dependencies (Arduino IDE)

1. **Arduino IDE** 2.x (or 1.8.x) — [arduino.cc](https://www.arduino.cc/en/software)
2. **Teensyduino** — [pjrc.com/teensy/td_download.html](https://www.pjrc.com/teensy/td_download.html)
   - Board: **Teensy 4.1**
   - USB Type: **Serial**
3. Libraries via **Library Manager**:
   - **Adafruit BNO08x** (required)
   - **Adafruit BusIO** (usually auto-installed)
   - **Adafruit Unified Sensor** (if the IDE prompts)

SH-2 headers used by calibration (`sh2.h`) ship with Adafruit BNO08x — no
separate install.

## Opening a sketch

Open the `.ino` **inside its own folder** → select Teensy 4.1 + port → Upload →
Serial Monitor at **115200**.

## Serial cheat sheet

| Sketch | Baud | Commands |
|---|---|---|
| Calibration | 115200 | `s` = save DCD when MAG & ROT ≥ 2 |
| Orientation Modes Demo | 115200 | `1`–`5` = mode, `h` = help |
