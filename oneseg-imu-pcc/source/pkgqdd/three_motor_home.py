"""
Saved encoder home for the 3-motor single-segment continuum robot.

After ``zero_motors.py``, other scripts load ``abs_home_enc_rad`` and return
to these encoder values on shutdown.
"""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

DEFAULT_HOME_FILENAME = "three_motor_home.json"


def default_home_path(script_dir: Path | None = None) -> Path:
    if script_dir is None:
        script_dir = Path(__file__).resolve().parent.parent
    return Path(script_dir) / DEFAULT_HOME_FILENAME


def save_three_motor_home(
    path: Path | str,
    *,
    motor_ids: list[int],
    abs_home_enc_rad: np.ndarray | list[float],
    notes: str = "",
    kappa1: float | None = None,
    kappa2: float | None = None,
) -> Path:
    enc = np.asarray(abs_home_enc_rad, dtype=np.float64).reshape(-1)
    if enc.size != len(motor_ids):
        raise ValueError("abs_home_enc_rad length must match motor_ids")

    payload: dict = {
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "motor_ids": [f"0x{m:02X}" for m in motor_ids],
        "abs_home_enc_rad": enc.tolist(),
        "abs_home_enc_deg": np.degrees(enc).tolist(),
        "notes": notes,
    }
    if kappa1 is not None and kappa2 is not None:
        payload["kappa_cmd_1_per_m"] = [float(kappa1), float(kappa2)]

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    return path


def load_three_motor_home(
    path: Path | str,
    *,
    n_motors: int = 3,
    motor_ids: list[int] | None = None,
) -> np.ndarray:
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"Home file not found: {path}")

    data = json.loads(path.read_text(encoding="utf-8"))
    enc = np.asarray(data["abs_home_enc_rad"], dtype=np.float64).reshape(-1)
    if enc.size != n_motors:
        raise ValueError(f"Home file has {enc.size} motors, expected {n_motors}")

    if motor_ids is not None and "motor_ids" in data:
        file_ids = [
            int(s, 16) if isinstance(s, str) and str(s).startswith("0x") else int(s)
            for s in data["motor_ids"]
        ]
        if file_ids != list(motor_ids):
            raise ValueError(
                f"Home file motor IDs {file_ids} do not match script MOTOR_IDS {list(motor_ids)}"
            )

    return enc


def startup_abs_home(
    ctrl,
    *,
    use_saved_home: bool,
    home_file: Path | str | None,
    zero_motors_on_start: bool,
    n_motors: int,
    motor_ids: list[int],
    script_dir: Path | None = None,
) -> np.ndarray:
    """
    - use_saved_home=True: load file (does not call ZeroMotors).
    - else if zero_motors_on_start: ZeroMotors and home = 0.
    - else: home = 0 without zeroing.
    """
    if use_saved_home:
        path = Path(home_file) if home_file is not None else default_home_path(script_dir)
        if not path.is_file():
            raise FileNotFoundError(
                f"Home file not found: {path}\n"
                "  Capture a home pose first:\n"
                "    python zero_motors.py\n"
                "  (arrow keys to shape, Enter to save). Or set USE_SAVED_HOME = False."
            )
        return load_three_motor_home(path, n_motors=n_motors, motor_ids=motor_ids)

    if zero_motors_on_start:
        ctrl.ZeroMotors()
        import time

        time.sleep(0.2)
    return np.zeros(n_motors, dtype=np.float64)
