#!/usr/bin/env python3
"""Hardware-free checks for the RoArm grasp/place worker."""

from __future__ import annotations

import json
import math
import sys
import types
from pathlib import Path
from typing import Any

import numpy as np

try:
    import cv2 as _cv2
except ImportError:
    _cv2 = types.ModuleType("cv2")

if not hasattr(_cv2, "cvtColor"):
    _cv2.COLOR_BGR2GRAY = 1
    _cv2.COLOR_BGR2HSV = 2
    _cv2.FONT_HERSHEY_SIMPLEX = 0

    def _cvt_color(image: np.ndarray, code: int) -> np.ndarray:
        gray = image.mean(axis=2).astype(np.uint8) if image.ndim == 3 else image.copy()
        if code == _cv2.COLOR_BGR2GRAY:
            return gray
        if code == _cv2.COLOR_BGR2HSV:
            hsv = np.zeros((*gray.shape, 3), dtype=np.uint8)
            hsv[:, :, 2] = gray
            return hsv
        raise ValueError(f"unsupported test cvtColor code: {code}")

    _cv2.cvtColor = _cvt_color
    _cv2.polylines = lambda image, *args, **kwargs: image
    _cv2.rectangle = lambda image, *args, **kwargs: image
    _cv2.putText = lambda image, *args, **kwargs: image
    _cv2.imwrite = lambda *args, **kwargs: True
    sys.modules["cv2"] = _cv2

import roarm_grasp_worker as worker


class FakeRobot:
    def __init__(self, lines: list[str]) -> None:
        self.lines = lines
        self.commands: list[dict[str, Any]] = []

    def send(self, payload: dict[str, Any]) -> None:
        self.commands.append(payload)

    def read_lines(self, _timeout_s: float) -> list[str]:
        lines, self.lines = self.lines, []
        return lines


class FakeCapture:
    def __init__(self, frame: np.ndarray) -> None:
        self._frame = frame

    def read(self) -> tuple[bool, np.ndarray]:
        return True, self._frame.copy()


class SequencedFeedbackRobot(FakeRobot):
    def read_lines(self, _timeout_s: float) -> list[str]:
        if not self.lines:
            return []
        return [self.lines.pop(0)]


def expect_close(actual: np.ndarray, expected: list[float]) -> None:
    if not np.allclose(actual, np.asarray(expected), atol=1e-6):
        raise AssertionError(f"expected {expected}, got {actual.tolist()}")


def main() -> int:
    config_path = Path(sys.argv[1])
    config = worker.load_config(config_path)
    target_config = worker.section(config, "target")

    identity = np.eye(4, dtype=np.float64)
    marker = np.eye(4, dtype=np.float64)
    marker[:3, 3] = [10.0, 20.0, 30.0]
    point = worker.marker_in_base((0.0, 0.0, 0.0, 1.57), identity, marker)
    expect_close(point, [40.0, 20.0, 266.82])

    scan = worker.section(config, "scan")
    assert worker.scan_command(scan, 1)["cmd"] == 2
    assert worker.scan_command(scan, -1)["cmd"] == 1
    assert worker.scan_command(scan, 0)["cmd"] == 0

    fake = FakeRobot(
        [
            '{"T":122,"b":0,"s":0,"e":120}',
            'prefix {"T":1051,"b":0.1,"s":0.2,"e":0.3,"t":1.57}',
        ]
    )
    feedback = worker.read_feedback(fake, 0.01, 1)
    assert feedback == (0.1, 0.2, 0.3, 1.57)
    assert fake.commands == [{"T": 105}]

    motion = worker.section(config, "motion")
    motion["post_grasp_lift_elbow_delta_deg"] = 8.0
    motion["post_place_lift_elbow_delta_deg"] = -12.0
    motion["post_place_lift_speed"] = 18
    motion["post_place_lift_acc"] = 19
    initial = worker.initial_pose_command(motion)
    initial_pose = worker.section(motion, "initial_pose_deg")
    assert initial == {
        "T": 122,
        "b": float(initial_pose["base"]),
        "s": float(initial_pose["shoulder"]),
        "e": float(initial_pose["elbow"]),
        "h": float(initial_pose["hand"]),
        "spd": int(initial_pose["speed"]),
        "acc": int(initial_pose["acc"]),
    }
    errors_deg = worker.initial_pose_error_deg(
        initial,
        (
            math.radians(float(initial_pose["base"])),
            math.radians(float(initial_pose["shoulder"])),
            math.radians(float(initial_pose["elbow"])),
            math.radians(float(initial_pose["hand"])),
        ),
    )
    assert all(math.isclose(value, 0.0, abs_tol=1e-9) for value in errors_deg)

    home = worker.home_pose_command(motion, 123.0)
    home_pose = worker.section(motion, "home_pose_deg")
    assert home == {
        "T": 122,
        "b": float(home_pose["base"]),
        "s": float(home_pose["shoulder"]),
        "e": float(home_pose["elbow"]),
        "h": 123.0,
        "spd": int(home_pose["speed"]),
        "acc": int(home_pose["acc"]),
    }

    place_settle_motion = dict(motion)
    place_settle_motion["place_release_min_wait_s"] = 0.0
    place_settle_motion["place_release_timeout_s"] = 5.0
    place_settle_motion["place_release_stable_frames"] = 2
    place_settle_motion["place_release_stable_tolerance_deg"] = 2.0
    place_settle_motion["place_release_poll_interval_s"] = 0.0
    place_settle_localization = dict(worker.section(config, "localization"))
    place_settle_localization["feedback_timeout_s"] = 0.01
    place_settle_localization["feedback_retries"] = 1
    place_settle_robot = SequencedFeedbackRobot(
        [
            '{"T":1051,"b":0.000,"s":0.000,"e":0.000,"t":1.57}',
            '{"T":1051,"b":0.500,"s":0.200,"e":0.100,"t":1.57}',
            '{"T":1051,"b":0.520,"s":0.220,"e":0.110,"t":1.57}',
            '{"T":1051,"b":0.521,"s":0.221,"e":0.111,"t":1.57}',
        ]
    )
    sleeps: list[float] = []
    original_sleep_checked = worker.sleep_checked
    worker.sleep_checked = lambda seconds, on_tick=None: sleeps.append(float(seconds))
    try:
        worker.wait_for_place_release_settle(
            place_settle_robot,
            place_settle_motion,
            place_settle_localization,
        )
    finally:
        worker.sleep_checked = original_sleep_checked
    feedback_polls = [command for command in place_settle_robot.commands if command == {"T": 105}]
    assert len(feedback_polls) == 4
    assert sleeps == [0.0, 0.0, 0.0]

    plan_config = json.loads(json.dumps(config))
    plan_config["plan_place_pose_deg"] = {
        "base": -179.0,
        "shoulder": 20.04,
        "elbow": 120.0,
        "speed": 30,
        "acc": 30,
    }
    plan_target_config = worker.section(plan_config, "target")
    try:
        worker.move_to_plan_place_pose(
            FakeRobot([]),
            plan_config,
            motion,
            worker.section(config, "localization"),
            hand_deg=None,
        )
    except RuntimeError as exc:
        assert "preserved hand angle" in str(exc)
    else:
        raise AssertionError("plan_place_pose should require a preserved hand angle")

    offset_config = {
        "offset_b_mm": [1.0, 2.0, 3.0],
        "grasp_offset_b_mm": [-10.0, -30.0, -40.0],
        "place_offset_b_mm": [0.0, 0.0, 0.0],
        "place_offset_left_b_mm": [4.0, 5.0, 6.0],
        "place_offset_right_b_mm": [-4.0, -5.0, -6.0],
    }
    fallback_offset = worker.target_offset({"offset_b_mm": [1.0, 2.0, 3.0]}, "missing_offset_b_mm")
    expect_close(fallback_offset, [1.0, 2.0, 3.0])
    grasp_offset = worker.target_offset(offset_config, "grasp_offset_b_mm")
    expect_close(grasp_offset, [-10.0, -30.0, -40.0])
    place_offset = worker.target_offset(offset_config, "place_offset_b_mm")
    expect_close(place_offset, [0.0, 0.0, 0.0])
    left_place_offset = worker.plan_place_side_offset(offset_config, "left")
    right_place_offset = worker.plan_place_side_offset(offset_config, "right")
    expect_close(left_place_offset, [4.0, 5.0, 6.0])
    expect_close(right_place_offset, [-4.0, -5.0, -6.0])
    vertical_align = worker.plan_place_vertical_align_config(plan_config)
    raw_vertical_align = plan_config.get("plan_place_vertical_align", {})
    assert vertical_align["enabled"] is bool(raw_vertical_align.get("enabled", True))
    assert math.isclose(
        float(vertical_align["target_y_ratio"]),
        float(raw_vertical_align.get("target_y_ratio", 0.35)),
        abs_tol=1e-9,
    )
    assert math.isclose(
        float(vertical_align["tolerance_px"]),
        float(raw_vertical_align.get("tolerance_px", 35.0)),
        abs_tol=1e-9,
    )
    assert int(vertical_align["stable_frames"]) == int(raw_vertical_align.get("stable_frames", 5))
    assert math.isclose(
        float(vertical_align["shoulder_step_deg"]),
        float(raw_vertical_align.get("shoulder_step_deg", 2.0)),
        abs_tol=1e-9,
    )
    state06_grid = worker.grid_search_config(plan_config)
    assert state06_grid["enabled"] is True
    assert state06_grid["shoulder_offsets_deg"]
    assert float(state06_grid["base_sweep_s"]) > 0.0
    invalid_grid_config = json.loads(json.dumps(plan_config))
    invalid_grid_config["grid_search"]["shoulder_offsets_deg"] = []
    try:
        worker.grid_search_config(invalid_grid_config)
    except RuntimeError as exc:
        assert "shoulder_offsets_deg" in str(exc)
    else:
        raise AssertionError("empty grid_search.shoulder_offsets_deg should be rejected")

    frame = np.zeros((240, 320, 3), dtype=np.uint8)
    observation = worker.MarkerObservation(
        frame=frame,
        corners_list=[np.array([[[100.0, 80.0]], [[140.0, 80.0]], [[140.0, 120.0]], [[100.0, 120.0]]])],
        ids=np.array([[1]]),
        transform_c_marker=np.eye(4, dtype=np.float64),
        center_x=120.0,
        center_y=100.0,
        marker_corners=np.array([[100.0, 80.0], [140.0, 80.0], [140.0, 120.0], [100.0, 120.0]]),
    )
    plan = worker.plan_safe_place_from_observation(
        plan_config,
        observation,
        30.0,
        np.array([0.0, 0.0, 0.0]),
    )
    assert "selected" in plan
    assert len(plan["candidates"]) == 2
    assert plan["selected"]["side"] in {"left", "right"}

    plan_target_config["place_offset_b_mm"] = [7.0, -8.0, 9.0]
    plan_target_config["place_offset_left_b_mm"] = [-11.0, 0.0, 1.0]
    plan_target_config["place_offset_right_b_mm"] = [13.0, 0.0, -2.0]
    selected_place_target = np.asarray(plan["selected"]["place_target_mm"], dtype=np.float64)
    side_offset = worker.plan_place_side_offset(plan_target_config, plan["selected"]["side"])
    separated_place_target = selected_place_target + worker.target_offset(
        plan_target_config,
        "place_offset_b_mm",
    ) + side_offset
    if plan["selected"]["side"] == "left":
        expected = selected_place_target + np.asarray([7.0, -8.0, 9.0], dtype=np.float64) + np.asarray([-11.0, 0.0, 1.0], dtype=np.float64)
    else:
        expected = selected_place_target + np.asarray([7.0, -8.0, 9.0], dtype=np.float64) + np.asarray([13.0, 0.0, -2.0], dtype=np.float64)
    expect_close(
        separated_place_target,
        expected.tolist(),
    )

    class GridRobot(FakeRobot):
        pass

    class GridCapture(FakeCapture):
        pass

    grid_config = json.loads(json.dumps(plan_config))
    grid_config["grid_search"]["enabled"] = True
    grid_config["grid_search"]["max_s"] = 1.0
    grid_config["grid_search"]["base_sweep_s"] = 0.001
    grid_config["grid_search"]["layer_settle_s"] = 0.001
    grid_config["scan"]["enabled"] = False
    grid_config["preview"]["enabled"] = False

    calls: list[dict[str, Any]] = []

    def fake_is_visible(*_args: Any, **_kwargs: Any) -> bool:
        calls.append({"kind": "visible"})
        return True

    original_is_visible = worker.is_target_marker_visible
    worker.is_target_marker_visible = fake_is_visible
    try:
        worker.grid_search_until_visible(
            GridRobot([]),
            GridCapture(frame),
            None,
            grid_config,
            np.eye(3, dtype=np.float64),
            np.zeros(5, dtype=np.float64),
            hand_deg=1.23,
            use_plan_place_pose=True,
        )
    finally:
        worker.is_target_marker_visible = original_is_visible

    assert calls

    lift = worker.post_grasp_lift_command(
        motion,
        (
            math.radians(5.0),
            math.radians(15.0),
            math.radians(120.0),
            math.radians(90.0),
        ),
        88.0,
    )
    assert lift is not None
    assert lift["T"] == 122
    assert math.isclose(float(lift["b"]), 5.0, abs_tol=1e-6)
    assert math.isclose(float(lift["s"]), 15.0, abs_tol=1e-6)
    assert math.isclose(
        float(lift["e"]),
        120.0 + float(motion["post_grasp_lift_elbow_delta_deg"]),
        abs_tol=1e-6,
    )
    assert math.isclose(float(lift["h"]), 88.0, abs_tol=1e-6)
    if "post_grasp_lift_speed" in motion:
        assert lift["spd"] == int(motion["post_grasp_lift_speed"])
    if "post_grasp_lift_acc" in motion:
        assert lift["acc"] == int(motion["post_grasp_lift_acc"])

    place_lift = worker.post_place_lift_command(
        motion,
        (
            math.radians(-30.0),
            math.radians(10.0),
            math.radians(100.0),
            math.radians(180.0),
        ),
        180.0,
    )
    assert place_lift is not None
    assert place_lift["T"] == 122
    assert math.isclose(float(place_lift["b"]), -30.0, abs_tol=1e-6)
    assert math.isclose(float(place_lift["s"]), 10.0, abs_tol=1e-6)
    assert math.isclose(
        float(place_lift["e"]),
        100.0 + float(motion["post_place_lift_elbow_delta_deg"]),
        abs_tol=1e-6,
    )
    assert math.isclose(float(place_lift["h"]), 180.0, abs_tol=1e-6)
    assert place_lift["spd"] == int(motion["post_place_lift_speed"])
    assert place_lift["acc"] == int(motion["post_place_lift_acc"])

    disabled_motion = dict(motion)
    disabled_motion.pop("post_grasp_lift_elbow_delta_deg", None)
    assert worker.post_grasp_lift_command(disabled_motion, (0.0, 0.0, 0.0, None), 88.0) is None
    disabled_motion.pop("post_place_lift_elbow_delta_deg", None)
    assert worker.post_place_lift_command(disabled_motion, (0.0, 0.0, 0.0, None), 180.0) is None

    errors = worker.workspace_errors(
        config,
        np.array([200.0, 0.0, 100.0]),
        np.array([1.0, 2.0, 3.0]),
    )
    assert errors == []
    errors = worker.workspace_errors(
        config,
        np.array([20.0, 0.0, 100.0]),
        np.array([1.0, 2.0, 3.0]),
    )
    assert errors == []
    strict_threshold_config = json.loads(json.dumps(config))
    strict_threshold_config["localization"]["max_center_std_mm"] = 18.0
    errors = worker.workspace_errors(
        strict_threshold_config,
        np.array([200.0, 0.0, 100.0]),
        np.array([1.0, 2.0, 19.0]),
    )
    assert errors
    threshold_config = json.loads(json.dumps(config))
    threshold_config["localization"]["max_center_std_mm"] = 20.0
    errors = worker.workspace_errors(
        threshold_config,
        np.array([200.0, 0.0, 100.0]),
        np.array([1.0, 2.0, 19.0]),
    )
    assert errors == []

    camera_transform = worker.measured_camera_transform(config)
    expect_close(camera_transform[:3, 3], [-62.0, 0.0, 174.5])
    assert math.isclose(float(np.linalg.det(camera_transform[:3, :3])), 1.0, abs_tol=1e-6)

    print(json.dumps({"status": "ok", "test": "RoArmGraspPythonPureLogic"}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
