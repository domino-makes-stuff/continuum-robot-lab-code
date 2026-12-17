# One-segment IMU → PCC shape demo (+ 3-motor control)

Self-contained kit for the **single-segment** continuum robot:

- Tip **BNO085** orientation → **PCC centreline** reconstruction + OpenGL view  
- **3× RS05** motors commanded on the **same USB link** as the IMU  
- Teensy firmware that multiplexes motor CAN + IMU UART  

## Folder map

```text
OneSeg_IMU_PCC_Demo/
  source/
    README.md               ← you are here
    requirements.txt
    USAGE.md
    demo/                   ← 1_seg_demo, control_motors, zero_motors, …
    pkgqdd/                 ← motor and PCC libraries
    teensy/                 ← IMU calibration and data-collection sketches
    firmware/               ← original Teensy_3motor_IMU sketch
    docs/PCC_MODEL.md
  home/
    home_position.py
    home_position.txt
    three_motor_home.json
  data/
    collect.py
    csv/
    graphs/
```

## Host ↔ robot communication (one serial port)

Baud **2_000_000**. Sync byte `0xAA`.

| Direction | Payload |
|-----------|---------|
| PC → Teensy | `[0xAA]` + **36 bytes** (3 × 12-byte RS05 OCM motor frames) |
| Teensy → PC | `[0xAA]` + **36 bytes** motor telemetry + **16 bytes** tip quaternion `w,x,y,z` float32 LE |

So every control tick both **commands motors** and **receives IMU + encoder/torque feedback**.

### Hardware (summary)

| Device | Interface |
|--------|-----------|
| Teensy 4.0 / 4.1 | USB to PC |
| RS05 motors `0x01, 0x02, 0x03` | CAN1 @ 1 Mbps |
| Tip BNO085 | UART Serial2: TX2 pin8 → SCL, RX2 pin7 ← SDA, **P1 → 3.3 V** |

## Dependencies

### Python

```bash
cd OneSeg_IMU_PCC_Demo
pip install -r source/requirements.txt
```

| Package | Used for |
|---------|----------|
| `numpy` | Quaternions, PCC, trajectories |
| `pyserial` | USB framed protocol (`source/pkgqdd/MotorSerialCommunicator.py`) |
| `pyqtgraph`, `PyQt5`, `PyOpenGL` | Live centreline view in `1_seg_demo.py` |

Robot modules live in `source/pkgqdd`. The scripts add that folder to the path themselves.

### Arduino / Teensy firmware

1. Arduino IDE + **Teensyduino**
2. Libraries:
   - **Adafruit BNO08x** (+ BusIO)
   - **FlexCAN_T4** (Teensy CAN)
3. Open `source/teensy/data_collection/data_collection.ino` (or `source/firmware/Teensy_3motor_IMU/Teensy_3motor_IMU.ino`) → Board **Teensy 4.1** (or 4.0) → Upload

## Suggested workflow

1. Flash firmware.  
2. `python home/home_position.py` → hold the pose → **Enter** saves `home/home_position.txt`.  
3. `python source/demo/1_seg_demo_kappa.py` → live κ1 / κ2 demo.  
4. `python data/collect.py` → 30 s random-bend trial, CSV and JPG.

## PCC model

See [`docs/PCC_MODEL.md`](docs/PCC_MODEL.md) for:

- Centreline equations \((x,y,z)(s)\)
- IMU relative quaternion → \((\theta, \phi, \kappa)\)
- \((\kappa_1,\kappa_2)\) → three tendon / encoder deltas

Code:

- `lib/pcc_centerline.py` — IMU → shape  
- `lib/pcc_kinematics.py` — κ → motor relative encoders  

## Related lab code (source of this pack)

- `IMU_Shape_Reconstruction/1-seg-demo.py` (IMU-only OpenGL ancestor)  
- `IMU_Shape_Reconstruction/Colleague_3motor_IMU/` (motor+IMU stack)  
