# Usage — OneSeg IMU PCC Demo

## 0. One-time setup

```bash
cd OneSeg_IMU_PCC_Demo
pip install -r source/requirements.txt
```

Flash `source/teensy/data_collection/data_collection.ino` (Arduino IDE + Teensyduino,
Adafruit BNO08x, FlexCAN_T4).

`COM_PORT` in each script is `"COM14"`. Change it if Device Manager shows a different port.

Motor CAN IDs default to **`0x01, 0x02, 0x03`** (must match firmware).

---

## 1. Capture home encoders

```bash
python source/demo/zero_motors.py
```

| Key | Action |
|-----|--------|
| ↑ / ↓ | κ1 ± |
| → / ← | κ2 ± |
| `R` | κ → (0,0) |
| **Enter** | save `home/home_position.txt` and `home/three_motor_home.json` |
| `X` / Esc | quit without saving |

Console must have keyboard focus (Win32 key state).

---

## 2. Live shape demo (motors + IMU + OpenGL)

```bash
python source/demo/1_seg_demo.py
```

What happens:

1. Motors enter OCM and hold saved home.  
2. Tip IMU streams on the same USB replies.  
3. Straight-pose `q0` is averaged for ~2 s.  
4. OpenGL shows the reconstructed PCC centreline.  

Optional keys (Windows):

| Key | Action |
|-----|--------|
| ↑↓←→ | Nudge commanded \((\kappa_1,\kappa_2)\) → motor targets |
| `R` | Reset κ command |
| `H` | Snap targets back to saved home encoders |
| Esc / close window | Soft return home and stop |

---

## 3. Scripted motor trajectories + CSV log

```bash
python source/demo/control_motors.py
```

Edit `build_position_trajectory()` inside that file (absolute encoder radians).

CSV columns (when `SAVE_CSV=True`): targets, encoders, torques, quaternion, PCC θ/φ/κ.
See comments at the top of `control_motors.py` and the lab colleague USAGE notes.

---

## Protocol reminder

Every tick:

- **Send** motor commands (36 B after `0xAA`)  
- **Receive** motor telemetry (36 B) **and** tip quaternion (16 B)  

Implementation: `source/pkgqdd/stack.py` + `source/pkgqdd/MotorSerialCommunicator.py`.

---

## PCC explanation

Read [`docs/PCC_MODEL.md`](docs/PCC_MODEL.md).
