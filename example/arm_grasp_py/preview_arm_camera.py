#!/usr/bin/env python3
"""Lightweight preview for the RoArm-mounted camera.

This script only opens the camera stream. It does not open the RoArm serial
port and does not send any arm motion commands.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from typing import Any

import cv2


DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "config" / "aruco_grasp_params.json"


def load_config(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as stream:
        return json.load(stream)


def apply_camera_controls(cap: cv2.VideoCapture, camera_config: dict[str, Any]) -> None:
    controls = camera_config.get("controls", {})
    if not isinstance(controls, dict):
        raise RuntimeError("camera.controls must be an object if provided.")

    property_map = {
        "auto_exposure": getattr(cv2, "CAP_PROP_AUTO_EXPOSURE", None),
        "exposure": getattr(cv2, "CAP_PROP_EXPOSURE", None),
        "gain": getattr(cv2, "CAP_PROP_GAIN", None),
        "brightness": getattr(cv2, "CAP_PROP_BRIGHTNESS", None),
        "contrast": getattr(cv2, "CAP_PROP_CONTRAST", None),
        "saturation": getattr(cv2, "CAP_PROP_SATURATION", None),
        "gamma": getattr(cv2, "CAP_PROP_GAMMA", None),
        "sharpness": getattr(cv2, "CAP_PROP_SHARPNESS", None),
    }
    for name, prop_id in property_map.items():
        if name not in controls:
            continue
        if prop_id is None:
            print(f"[camera] control {name} is not supported by this OpenCV build")
            continue
        value = float(controls[name])
        ok = cap.set(prop_id, value)
        actual = cap.get(prop_id)
        print(f"[camera] control {name} requested={value} actual={actual} ok={ok}")


def open_camera(device: str, camera_config: dict[str, Any]) -> cv2.VideoCapture:
    width = int(camera_config.get("width", 1280))
    height = int(camera_config.get("height", 720))
    fps = int(camera_config.get("fps", 30))
    fourcc = str(camera_config.get("fourcc", "MJPG"))
    buffer_size = int(camera_config.get("buffer_size", 1))

    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        cap = cv2.VideoCapture(device)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open arm camera: {device}")

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, max(1, buffer_size))
    if len(fourcc) == 4:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    apply_camera_controls(cap, camera_config)

    ok, frame = cap.read()
    if not ok or frame is None:
        cap.release()
        raise RuntimeError(f"Opened camera but could not read a frame: {device}")

    actual_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    actual_fps = cap.get(cv2.CAP_PROP_FPS)
    print(
        f"[camera] opened {device} at {actual_width}x{actual_height} "
        f"fps={actual_fps:.1f} requested={width}x{height}@{fps}"
    )
    return cap


def make_aruco_detector(dictionary_name: str):
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("cv2.aruco is unavailable. Install opencv-contrib-python.")
    if not hasattr(cv2.aruco, dictionary_name):
        raise RuntimeError(f"Unsupported ArUco dictionary: {dictionary_name}")

    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        return lambda image: detector.detectMarkers(image)

    parameters = cv2.aruco.DetectorParameters_create()
    return lambda image: cv2.aruco.detectMarkers(image, dictionary, parameters=parameters)


def draw_overlay(frame, fps: float, device: str) -> None:
    text = f"Arm camera | {fps:4.1f} FPS | q/Esc quit | s save"
    cv2.putText(
        frame,
        text,
        (16, 32),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75,
        (0, 255, 0),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        frame,
        device,
        (16, 64),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (0, 255, 0),
        1,
        cv2.LINE_AA,
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Preview the RoArm-mounted camera only.")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--device", default=None, help="Override camera_device from config.")
    parser.add_argument("--window", default="RoArm Camera Preview")
    parser.add_argument("--aruco", action="store_true", help="Draw detected ArUco markers.")
    parser.add_argument("--no-overlay", action="store_true", help="Do not draw FPS/help text.")
    parser.add_argument("--save-dir", type=Path, default=Path("."))
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    config = load_config(args.config)
    camera_config = dict(config.get("camera", {}))
    marker_config = dict(config.get("marker", {}))
    device = args.device or str(config.get("camera_device", ""))
    if not device:
        raise RuntimeError("No camera device provided. Set camera_device in config or pass --device.")

    detector = None
    if args.aruco:
        detector = make_aruco_detector(str(marker_config.get("dictionary", "DICT_4X4_50")))

    cap = open_camera(device, camera_config)
    args.save_dir.mkdir(parents=True, exist_ok=True)

    print("[preview] press q or Esc to quit; press s to save current frame")
    last_time = time.monotonic()
    fps = 0.0
    frame_count = 0

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                print("[preview] failed to read frame")
                time.sleep(0.05)
                continue

            now = time.monotonic()
            dt = now - last_time
            last_time = now
            if dt > 0.0:
                instant_fps = 1.0 / dt
                fps = instant_fps if fps <= 0.0 else (0.9 * fps + 0.1 * instant_fps)

            if detector is not None:
                corners, ids, _ = detector(frame)
                if ids is not None and len(ids) > 0:
                    cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            if not args.no_overlay:
                draw_overlay(frame, fps, device)

            cv2.imshow(args.window, frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
            if key == ord("s"):
                frame_count += 1
                output = args.save_dir / f"arm_camera_{int(time.time())}_{frame_count:02d}.jpg"
                cv2.imwrite(str(output), frame)
                print(f"[preview] saved {output}")
    finally:
        cap.release()
        cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
