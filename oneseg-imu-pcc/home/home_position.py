"""
Save the tentacle's home without driving it to another pose.

The script reads the encoder angles where the pulleys already are and holds
those angles. Pretension ramps up. Press Enter to write home_position.txt in
this folder. X or Esc quits without saving.

Run from anywhere:
  python home/home_position.py
"""

from __future__ import annotations

import ctypes
import signal
import sys
import time
from pathlib import Path

import numpy as np

# =============================================================================
# HOME
# =============================================================================

COM_PORT = "COM14"
SERIAL_BAUD = 2_000_000
COM_FREQ_HZ = 400
MOTOR_IDS = [0x01, 0x02, 0x03]

KP = 12.0
KD = 0.8
T_FF = 1.75                 # N·m, same pretension on all three motors
T_FF_RAMP_S = 3.0

# =============================================================================

HOME_DIR = Path(__file__).resolve().parent
PKG = HOME_DIR.parent / "source" / "pkgqdd"
if str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

from RobstrideMotorMessagesClass import MotorMessages  # noqa: E402
from pcc_centerline import average_quaternions  # noqa: E402
from rs05_drive_tuning import apply_drive_tuning  # noqa: E402
from soft_t_ff_release import ramp_t_ff_to_zero  # noqa: E402
from stack import build_ocm_stream, configure_imu_telemetry, latest_telemetry  # noqa: E402

HOME_TXT = HOME_DIR / "home_position.txt"
_VK_RETURN = 0x0D
_VK_X = 0x58
_VK_ESC = 0x1B


class _KeyEdge:
    def __init__(self, vk: int) -> None:
        self._vk = vk
        self._user32 = ctypes.windll.user32
        self._prev = False

    def pressed(self) -> bool:
        now = bool(self._user32.GetAsyncKeyState(self._vk) & 0x8000)
        edge = now and not self._prev
        self._prev = now
        return edge


def _stream(ctrl, pos, t_ff, kp, kd):
    n = len(MOTOR_IDS)
    t = np.full(n, float(t_ff))
    return build_ocm_stream(
        ctrl,
        pos,
        t_ff=t,
        v_set=np.zeros(n),
        kp=kp,
        kd=kd,
    )


def _write_home(path: Path, enc: np.ndarray, quat: np.ndarray) -> None:
    ids = ", ".join(f"0x{m:02X}" for m in MOTOR_IDS)
    q = ", ".join(f"{float(v):.8f}" for v in quat)
    e = ", ".join(f"{float(v):.8f}" for v in enc)
    path.write_text(
        "notes: home pose, encoders held at the angle they were already at\n"
        f"motor_ids: {ids}\n"
        f"abs_home_enc_rad: {e}\n"
        f"imu_quat_wxyz: {q}\n",
        encoding="utf-8",
    )


def main() -> None:
    if sys.platform != "win32":
        raise SystemExit("home_position.py needs Windows for the Enter key.")

    n = len(MOTOR_IDS)
    pi = np.pi
    ctrl = MotorMessages(
        ComsPort=COM_PORT,
        Coms_Freq=float(COM_FREQ_HZ),
        Motor_ids=MOTOR_IDS,
        InitialAnglesOffsets=[0.0] * n,
        minAngles=[-20 * pi] * n,
        maxAngles=[20 * pi] * n,
        MotorType="RS05",
        baudrate=int(SERIAL_BAUD),
        log_Coms_freq=False,
    )
    ctrl.communicator.verbose = False
    configure_imu_telemetry(ctrl, n_motors=n)

    print("Home capture. The tentacle is held where it already is.")
    print(f"  Enter saves {HOME_TXT.name}    X or Esc quits without saving")

    quit_flag = False

    def _stop(_sig=None, _frame=None) -> None:
        nonlocal quit_flag
        quit_flag = True

    signal.signal(signal.SIGINT, _stop)
    enter_edge = _KeyEdge(_VK_RETURN)
    x_edge = _KeyEdge(_VK_X)
    esc_edge = _KeyEdge(_VK_ESC)

    hold = np.zeros(n)
    last_enc = np.zeros(n)
    released = False

    def _release(pose: np.ndarray) -> None:
        nonlocal released
        if released:
            return
        released = True
        try:
            ramp_t_ff_to_zero(
                ctrl,
                pose,
                t_ff_start=np.full(n, float(T_FF)),
                duration_s=2.0,
                com_freq_hz=float(COM_FREQ_HZ),
                build_stream=lambda c, pos, t_ff=None: _stream(
                    c, pos, 0.0 if t_ff is None else float(np.mean(t_ff)), KP, KD
                ),
            )
        except Exception as exc:
            print(f"Soft-release warning: {exc}")
        try:
            ctrl.StopMotors()
        except Exception as exc:
            print(f"Stop warning: {exc}")
        try:
            ctrl.communicator.stop()
        except Exception:
            pass

    saved = False
    try:
        ctrl.StopMotors()
        time.sleep(0.05)
        ctrl.SetControlMode("operation")
        ctrl.ApplyFirmwareVelocityHeadroom()
        apply_drive_tuning(ctrl)
        ctrl.StartMotors()
        time.sleep(0.1)

        dt = 1.0 / float(COM_FREQ_HZ)
        ctrl.communicator.set_data_to_send(_stream(ctrl, hold, 0.0, 0.0, 0.0))
        ctrl.communicator.start()
        time.sleep(0.15)

        enc_samples = []
        quat_samples = []
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < 1.5 and not quit_flag:
            frame = latest_telemetry(ctrl, n_motors=n)
            if frame is not None:
                last_enc[:] = frame.angles_rad
                enc_samples.append(last_enc.copy())
                quat_samples.append(np.asarray(frame.quaternion, dtype=float))
            ctrl.communicator.set_data_to_send(_stream(ctrl, hold, 0.0, 0.0, 0.0))
            time.sleep(dt)
        if not enc_samples:
            raise SystemExit("No motor telemetry. Check COM14 and the data-collection firmware.")
        hold[:] = np.mean(np.stack(enc_samples), axis=0)
        print(f"Holding encoders {np.array2string(hold, precision=4)} rad")
        print(f"Ramping pretension to {T_FF:.2f} N·m over {T_FF_RAMP_S:.1f} s.")

        n_steps = max(1, int(round(T_FF_RAMP_S * COM_FREQ_HZ)))
        ramp_t0 = time.perf_counter()
        recent: list[tuple[float, np.ndarray]] = []
        for step in range(n_steps + 1):
            if quit_flag:
                break
            alpha = step / n_steps
            ctrl.communicator.set_data_to_send(_stream(ctrl, hold, T_FF * alpha, KP, KD))
            frame = latest_telemetry(ctrl, n_motors=n)
            if frame is not None:
                last_enc[:] = frame.angles_rad
                recent.append((time.perf_counter(), np.asarray(frame.quaternion, dtype=float)))
            wake = ramp_t0 + (step + 1) * (T_FF_RAMP_S / n_steps)
            delay = wake - time.perf_counter()
            if delay > 0:
                time.sleep(delay)

        print("Pretension is on. Press Enter to save this pose.")
        while not quit_flag:
            if enter_edge.pressed():
                saved = True
                break
            if x_edge.pressed() or esc_edge.pressed():
                print("Quit without saving.")
                break
            ctrl.communicator.set_data_to_send(_stream(ctrl, hold, T_FF, KP, KD))
            frame = latest_telemetry(ctrl, n_motors=n)
            if frame is not None:
                last_enc[:] = frame.angles_rad
                recent.append((time.perf_counter(), np.asarray(frame.quaternion, dtype=float)))
            time.sleep(dt)

        if saved:
            now = time.perf_counter()
            window = [q for t, q in recent if now - t <= 1.0]
            quat = average_quaternions(window) if window else np.array([1.0, 0.0, 0.0, 0.0])
            _write_home(HOME_TXT, hold, quat)
            print(f"Saved {HOME_TXT}")
            print(f"  encoders rad: {hold.tolist()}")
            print(f"  IMU wxyz: {quat.tolist()}")
    finally:
        _release(hold if saved else last_enc)


if __name__ == "__main__":
    main()
