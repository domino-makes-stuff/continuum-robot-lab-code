"""Real-time keyboard control for the mounted SO-101 follower.

Run from the lerobot environment:

    python keyboard_control.py

The arm holds its current pose when the script starts. Hold a key to move
that joint. Space cuts torque immediately. Esc quits and turns the motors off.
The camera window is only a view. Keys still move the arm while it is in front.
Nothing from the camera is saved.
"""

from __future__ import annotations

import argparse
import ctypes
import logging
import time
from threading import Event, Lock, Thread

import cv2
import tkinter as tk
from PIL import Image, ImageTk
from pynput import keyboard

from lerobot.motors.motors_bus import MotorNormMode
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

# (joint, decrease key, increase key, speed per second)
# Arm speeds are degrees. Gripper speed is points on the 0-100 scale.
JOINTS: tuple[tuple[str, str, str, float], ...] = (
    ("shoulder_pan", "q", "a", 40.0),
    ("shoulder_lift", "w", "s", 40.0),
    ("elbow_flex", "e", "d", 40.0),
    ("wrist_flex", "r", "f", 50.0),
    ("wrist_roll", "t", "g", 80.0),
    ("gripper", "y", "h", 80.0),
)

# One control tick cannot jump farther than this, even if the loop stalls.
RELATIVE_CAP = {
    "shoulder_pan": 16.0,
    "shoulder_lift": 16.0,
    "elbow_flex": 16.0,
    "wrist_flex": 16.0,
    "wrist_roll": 24.0,
    "gripper": 30.0,
}

LOOP_HZ = 30.0
# Open by DirectShow name so a replug cannot swap this with the laptop webcam.
WRIST_CAMERA = "Innomaker-U20CAM-1080p-S1"
BOOST = 2.0
ENCODER_STEPS = 4096
# Wrist roll is calibrated as a full turn. Margins are measured in from each
# original end. Counterclockwise, looking at the motor, is the increasing-angle end.
WRIST_ROLL_CLOCKWISE_MARGIN_DEG = 11.0
WRIST_ROLL_COUNTERCLOCKWISE_MARGIN_DEG = 14.0


def calibration_limits(robot: SO101Follower) -> dict[str, tuple[float, float]]:
    """User-unit limits from the saved calibration file."""
    limits: dict[str, tuple[float, float]] = {}
    for name, calibration in robot.calibration.items():
        if robot.bus.motors[name].norm_mode is MotorNormMode.RANGE_0_100:
            limits[name] = (0.0, 100.0)
            continue
        midpoint = (calibration.range_min + calibration.range_max) / 2
        counts_per_degree = (ENCODER_STEPS - 1) / 360
        low = (calibration.range_min - midpoint) / counts_per_degree
        high = (calibration.range_max - midpoint) / counts_per_degree
        low, high = min(low, high), max(low, high)
        if name == "wrist_roll":
            low += WRIST_ROLL_CLOCKWISE_MARGIN_DEG
            high -= WRIST_ROLL_COUNTERCLOCKWISE_MARGIN_DEG
        limits[name] = (low, high)
    return limits


def step_toward(current: float, delta: float, low: float, high: float) -> float:
    """Apply a key delta without dragging a joint back inside the limit."""
    updated = current + delta
    if updated < low and updated < current:
        return current if current < low else low
    if updated > high and updated > current:
        return current if current > high else high
    return updated


def boost_active() -> bool:
    """True while either Shift key is held or Caps Lock is latched on."""
    user32 = ctypes.windll.user32
    shift_down = bool(user32.GetAsyncKeyState(0x10) & 0x8000)
    caps_on = bool(user32.GetKeyState(0x14) & 1)
    return shift_down or caps_on


def print_help() -> None:
    print(
        """
Hold a key to move. The first key of each pair decreases, the second increases.

  Q / A   shoulder pan
  W / S   shoulder lift
  E / D   elbow
  R / F   wrist flex
  T / G   wrist roll
  Y / H   gripper      (0 closed, 100 open)
  [ / ]   slower / faster
  Shift or Caps Lock   2x speed while Shift is held, or while Caps Lock is on
  Space   torque off
  C       torque back on, holding the pose the arm is in now
  Esc     quit
"""
    )


def camera_index(camera: int | str) -> tuple[int, str]:
    """Resolve a DirectShow name to the index Windows assigned this session."""
    if isinstance(camera, int):
        return camera, str(camera)
    from pygrabber.dshow_graph import FilterGraph

    names = FilterGraph().get_input_devices()
    for index, name in enumerate(names):
        if camera.lower() in name.lower():
            return index, name
    listed = ", ".join(names) if names else "none"
    raise SystemExit(f"Could not find camera {camera}. Connected cameras: {listed}")


def open_camera(camera: int | str) -> tuple[cv2.VideoCapture, str]:
    """Open a camera by DirectShow name, or by index when camera is an int."""
    index, label = camera_index(camera)
    capture = cv2.VideoCapture(index, cv2.CAP_DSHOW)
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not capture.isOpened():
        raise SystemExit(
            f"Could not open {label}. Close any other preview first, then retry."
        )
    return capture, label


def show_camera(camera: int | str, stop: Event) -> None:
    """Live view on the main thread. Closing the window stops the arm loop."""
    capture, label = open_camera(camera)

    root = tk.Tk()
    root.title(f"{label}  |  keys still move the arm  |  Esc to quit")
    label = tk.Label(root)
    label.pack()

    def close(_event=None) -> None:
        stop.set()
        root.quit()

    root.bind("<Escape>", close)
    root.protocol("WM_DELETE_WINDOW", close)

    def tick() -> None:
        if stop.is_set():
            root.quit()
            return
        ok, frame = capture.read()
        if not ok:
            stop.set()
            root.quit()
            return
        image = ImageTk.PhotoImage(Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)))
        label.configure(image=image)
        label.image = image
        root.after(15, tick)

    print(f"Showing {label}. Press Esc to quit.")
    try:
        tick()
        root.mainloop()
    finally:
        stop.set()
        capture.release()
        root.destroy()


def main() -> None:
    parser = argparse.ArgumentParser(description="Keyboard control for the SO-101 follower")
    parser.add_argument("--port", default="COM17")
    parser.add_argument("--id", default="follower_arm")
    parser.add_argument(
        "--camera",
        default=WRIST_CAMERA,
        help="DirectShow camera name, or an index such as 0. Default is the wrist camera.",
    )
    parser.add_argument("--no-camera", action="store_true", help="Drive the arm with no camera window")
    args = parser.parse_args()

    logging.getLogger("lerobot").setLevel(logging.ERROR)

    robot = SO101Follower(
        SO101FollowerConfig(
            port=args.port,
            id=args.id,
            max_relative_target=RELATIVE_CAP,
        )
    )
    pressed: set[str | keyboard.Key] = set()
    pressed_lock = Lock()
    stop = Event()
    speed_scale = 1.0

    def on_press(key: keyboard.Key | keyboard.KeyCode | None) -> None:
        nonlocal speed_scale
        token: str | keyboard.Key | None
        token = key.char.lower() if isinstance(key, keyboard.KeyCode) and key.char else key
        if token == "]":
            speed_scale = min(3.0, speed_scale + 0.25)
            print(f"\nspeed {speed_scale:.2f}x")
            return
        if token == "[":
            speed_scale = max(0.25, speed_scale - 0.25)
            print(f"\nspeed {speed_scale:.2f}x")
            return
        if token is not None:
            with pressed_lock:
                pressed.add(token)

    def on_release(key: keyboard.Key | keyboard.KeyCode | None) -> None:
        token: str | keyboard.Key | None
        token = key.char.lower() if isinstance(key, keyboard.KeyCode) and key.char else key
        if token is not None:
            with pressed_lock:
                pressed.discard(token)

    def run_arm() -> None:
        print(f"Connecting to {args.port}. The arm will stiffen and hold.")
        robot.connect()
        try:
            limits = calibration_limits(robot)
            target = robot.get_observation()
            torque_on = True
            last_print = 0.0
            previous = time.perf_counter()

            while listener.is_alive() and not stop.is_set():
                now = time.perf_counter()
                dt = min(now - previous, 0.1)
                previous = now

                with pressed_lock:
                    snapshot = set(pressed)

                if keyboard.Key.esc in snapshot:
                    break

                if keyboard.Key.space in snapshot and torque_on:
                    robot.bus.disable_torque()
                    torque_on = False
                    print("\ntorque off")

                if "c" in snapshot and not torque_on:
                    target = robot.get_observation()
                    robot.bus.enable_torque()
                    torque_on = True
                    print("\ntorque on")

                boosted = boost_active()
                rate = speed_scale * (BOOST if boosted else 1.0)
                if torque_on:
                    for name, down_key, up_key, speed in JOINTS:
                        delta = 0.0
                        if down_key in snapshot:
                            delta -= speed * rate * dt
                        if up_key in snapshot:
                            delta += speed * rate * dt
                        low, high = limits[name]
                        key_name = f"{name}.pos"
                        target[key_name] = step_toward(target[key_name], delta, low, high)
                    robot.send_action(target)

                if now - last_print > 0.2:
                    state = "LIMP" if not torque_on else "FAST" if boosted else "HOLD"
                    parts = [f"{name} {target[f'{name}.pos']:+7.1f}" for name, *_ in JOINTS]
                    print(f"\r{state}  " + "  ".join(parts) + "   ", end="", flush=True)
                    last_print = now

                time.sleep(1 / LOOP_HZ)
        finally:
            stop.set()
            print("\nTurning torque off.")
            robot.disconnect()
            listener.stop()

    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()
    print_help()

    if args.no_camera:
        run_arm()
        return

    camera: int | str = int(args.camera) if args.camera.isdigit() else args.camera
    arm_thread = Thread(target=run_arm, name="arm-control", daemon=True)
    arm_thread.start()
    try:
        show_camera(camera, stop)
    finally:
        stop.set()
        arm_thread.join()


if __name__ == "__main__":
    main()
