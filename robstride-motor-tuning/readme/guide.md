# Lab guide

Run every command from the project folder.

```text
python home_position/home_position.py
python ocm/ocm.py
python csp/csp.py
python graphs/make_graphs.py
python bank/tune.py
```

The Teensy port and motor type are in `source/beginner_config.py`. The single-motor CAN id is there too. The bank uses `0x01`, `0x02`, and `0x03`, listed in `bank/config.py`. Only one program can use the Teensy. Leave Motor Studio unplugged while Python is running. Close `data/ocm/ocm_trials.xlsx` or `data/csp/csp_trials.xlsx` before a run if that file is open.

`bank/tune.py` needs the Teensy sketch flashed with `numMotors = 3`. `home_position`, `ocm`, and `csp` need the one-motor sketch. The frame size has to match, or the motors will not answer.

## Bank

Edit the shared gains at the top of `bank/config.py`, save, and run `python bank/tune.py`. Kp, Kd, and torque feedforward are one value for all three motors. Each motor still has its own angle.

The program holds the angles it reads at startup. It does not rewrite home and it does not write a CSV. Type a command and press Enter:

- `1 0.4` ramps motor 1 to 0.4 rad. `2` and `3` are the other two. The ramp time is `RAMP_S`.
- `kp 15`, `kd 1.5`, and `tff 0` change the shared gains while the motors are running.
- `hold` freezes every motor at its measured angle. `off` drops torque. `on` holds again. `quit` stops.

## Home

`home_position/home_position.py` does not record data. Home is the pose the motor calls 0 rad.

- `reset` or `set` marks the current shaft pose as 0. The shaft stays still and the printed angle jumps to 0.
- `taut` turns clockwise until the cable tightens, then stores that pose as home.
- `go 0.4` moves to 0.4 rad from home. `return` drives back to 0.
- `off` turns torque off so the pulley can be turned by hand. `on` holds the current target.
- `quit` stops the motor.

`SET_CURRENT_POSE_AS_ZERO` in `source/beginner_config.py` rewrites home on startup when it is True. Leave it False unless that is intentional.

## OCM

Edit the numbers at the top of `ocm/ocm.py`, save, and run `python ocm/ocm.py`. `COLLECT_DATA = True` writes a CSV in `data/ocm`. False still moves the motor and writes nothing.

OCM sends this list every tick:

```text
[angle_command, VEL_FF, TORQUE_FF, KP, KD]
```

`angle_command` is the dashed reference. It moves from the held angle to `TARGET_RAD` in `RAMP_TIME` seconds. A ramp time of 0 is a step.

```text
progress = 1                         if RAMP_TIME is 0 or time is past the ramp
progress = time / RAMP_TIME          otherwise
angle_command = held_angle + (TARGET_RAD - held_angle) * progress
```

The motor turns that command into torque:

```text
angle_error = angle_command - measured_angle
speed_error = VEL_FF - measured_speed
torque = KP * angle_error + KD * speed_error + TORQUE_FF
```

`KP` is the spring. A larger angle error makes a larger torque. `KD` is the damper. It pushes back against speed. `TORQUE_FF` is a constant extra push. Positive torque lifts the weight. `LOAD_KG` is only a label for the hanging mass. It does not move the motor.

The saved 6 rad OCM runs use a 3 kg load. Kp was 10, 20, and 40. Kd was 0.5, 1, and 2. Torque feedforward was 0, 1, and 1.8 N·m. Ramp time was 0.25, 0.5, and 1 s. One number changed in each series.

## CSP

Edit the numbers at the top of `csp/csp.py`, save, and run `python csp/csp.py`. There is no ramp time. Python sends only the target angle, and the motor's own controller goes there:

```text
[TARGET_RAD]
```

Inside the motor:

```text
speed_command = LOC_KP * (TARGET_RAD - measured_angle)
speed_error = speed_command - measured_speed
torque = VEL_KP * speed_error + VEL_KI * (integral of speed_error)
```

`LOC_KP` is Kp, the position stiffness. A larger angle error asks for more speed. `VEL_KP` is damping on the speed loop. `VEL_KI` is Ki. It keeps adding torque while a speed error remains, which is what removes a small leftover error. Speed and acceleration limits are `MAX_SPEED` and `MAX_ACCEL`.

The saved 6 rad CSP runs use a 3 kg load, `VEL_KP = 1.5`, `MAX_SPEED = 1.5` rad/s, and an 8 s recording. Kp was 10, 20, and 40 with Ki held at 0.02. Ki was 0, 0.02, and 0.1 with Kp held at 20.

## Choosing rows for a graph

`data/trials.csv` is the list. One row is one recorded run. The same run can appear on more than one row when it belongs on more than one picture.

- `use`: `yes` includes the row. Anything else leaves it out.
- `graph`: rows with the same name are drawn on one picture. The picture is saved as `graphs/<name>.png`.
- `label`: the words in the legend.
- `file`: the CSV under `data`.
- The remaining columns are the settings, so a row can be checked without opening the recording.

To compare a different set, put the same new name in `graph` on those rows, set `use` to `yes`, save the list, and run:

```text
python graphs/make_graphs.py
```

Each selected name writes two pictures. `graphs/<name>.png` is measured angle versus time, with the reference dashed. `graphs/<name>_torque.png` is measured torque versus time. The six names already filled in are `ocm_kp`, `ocm_kd`, `ocm_tff`, `ocm_ramp`, `csp_kp`, and `csp_ki`.
