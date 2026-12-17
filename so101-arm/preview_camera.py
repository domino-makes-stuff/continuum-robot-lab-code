"""Show a live camera view. Nothing is saved.

    python preview_camera.py
    python preview_camera.py --camera 0

Press Esc to close the window. The default is the wrist camera by name,
so a replug cannot swap it with the laptop webcam.
"""

import argparse

import cv2
import tkinter as tk
from PIL import Image, ImageTk

WRIST_CAMERA = "Innomaker-U20CAM-1080p-S1"


def main() -> None:
    parser = argparse.ArgumentParser(description="Live camera preview")
    parser.add_argument("--camera", default=WRIST_CAMERA)
    args = parser.parse_args()

    camera: int | str = int(args.camera) if args.camera.isdigit() else args.camera
    if isinstance(camera, int):
        index, label = camera, str(camera)
    else:
        from pygrabber.dshow_graph import FilterGraph

        names = FilterGraph().get_input_devices()
        matches = [item for item in enumerate(names) if camera.lower() in item[1].lower()]
        if not matches:
            listed = ", ".join(names) if names else "none"
            raise SystemExit(f"Could not find camera {camera}. Connected cameras: {listed}")
        index, label = matches[0]
    capture = cv2.VideoCapture(index, cv2.CAP_DSHOW)
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not capture.isOpened():
        raise SystemExit(f"Could not open {label}")

    root = tk.Tk()
    root.title(f"{label}  |  Esc to close")
    label = tk.Label(root)
    label.pack()

    def close(_event=None) -> None:
        root.quit()

    root.bind("<Escape>", close)
    root.protocol("WM_DELETE_WINDOW", close)

    def tick() -> None:
        ok, frame = capture.read()
        if not ok:
            root.quit()
            return
        image = ImageTk.PhotoImage(Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)))
        label.configure(image=image)
        label.image = image
        root.after(15, tick)

    print(f"Showing {label}. Press Esc to close.")
    try:
        tick()
        root.mainloop()
    finally:
        capture.release()
        root.destroy()


if __name__ == "__main__":
    main()
