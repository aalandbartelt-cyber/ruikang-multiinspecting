#!/usr/bin/env python3
"""Hardware-free regression tests for the dual-slot timed-assumption flow."""

from __future__ import annotations

import argparse
import copy
import json
import math
import os
from contextlib import contextmanager
from pathlib import Path
from typing import Any, Iterator

import numpy as np

import roarm_grasp_worker as worker


ROOT = Path(__file__).resolve().parents[1]


def grasp_config() -> dict[str, Any]:
    config = json.loads(
        (ROOT / "config" / "aruco_grasp_params.json").read_text(encoding="utf-8")
    )
    config["serial_device"] = "fake-serial"
    config["serial_startup_settle_s"] = 0.11
    return config


def enabled_cargo_config() -> dict[str, Any]:
    raw: dict[str, Any] = {
        "schema": "ruikang.cargo_storage.v6",
        "enabled": True,
        "coordinate_frame": "dog_logical",
        "heartbeat_interval_s": 0.5,
        "retries": 1,
        "global": {
            "slot_clearance_target_mm": [0.0, -180.0, 140.0],
            "destination_clearance_target_mm": [180.0, 0.0, 140.0],
            "stow_pose_deg": {
                "base": 0.0,
                "shoulder": 45.0,
                "elbow": 80.0,
                "speed": 20,
                "acc": 20,
            },
        },
        "slots": {
            "A": {
                "pickup_open_hand_rad": 1.0472,
                "pre_pick_target_mm": [40.0, -175.0, 120.0],
                "pick_target_mm": [40.0, -175.0, 80.0],
                "lift_target_mm": [40.0, -175.0, 125.0],
                "pre_place_target_mm": [40.0, -180.0, 120.0],
                "place_target_mm": [40.0, -180.0, 80.0],
                "retreat_target_mm": [40.0, -180.0, 125.0],
            },
            "B": {
                "pickup_open_hand_rad": 1.57,
                "pre_pick_target_mm": [-40.0, -175.0, 120.0],
                "pick_target_mm": [-40.0, -175.0, 80.0],
                "lift_target_mm": [-40.0, -175.0, 125.0],
                "pre_place_target_mm": [-40.0, -180.0, 120.0],
                "place_target_mm": [-40.0, -180.0, 80.0],
                "retreat_target_mm": [-40.0, -180.0, 125.0],
            },
        },
        "state06": {
            "fallback_place_target_mm": [-250.0, 0.0, 50.0],
            "vacated_target_height_compensation_mm": 7.0,
            "slot_action_settle_s": 1.5,
            "slot_precision_settle_s": 3.0,
            "platform_release_settle_s": 4.0,
            "post_release_vertical_lift_mm": 60.0,
        },
        "state08": {
            "platform_release_hand_rad": math.pi / 2.0,
            "platform_release_settle_s": 0.6,
            "post_release_vertical_lift_mm": 60.0,
            "post_release_lift_settle_s": 0.35,
        },
        "platforms": {
            "1": {"target_mm": [210.0, 70.0, 60.0], "tool_angle_rad": 0.25},
            "2": {"target_mm": [210.0, -70.0, 60.0], "tool_angle_rad": -0.25},
        },
        "motion": {
            "speed": 18.0,
            "empty_hand_rad": 1.55,
            "pickup_hand_rad": 2.05,
            "waypoint_settle_s": 0.25,
            "grip_settle_s": 0.5,
            "place_target_settle_s": 0.65,
            "stow_settle_s": 0.75,
        },
    }
    return worker.validate_cargo_config(raw)


def cargo_args(**overrides: Any) -> argparse.Namespace:
    values: dict[str, Any] = {
        "task_id": "cargo-test-1",
        "slot": "A",
        "marker_id": None,
        "place_target_mm": None,
        "platform_id": None,
        "capture_vacated_target": False,
    }
    values.update(overrides)
    return argparse.Namespace(**values)


def reset_context(context: worker.CargoStatusContext | None = None) -> None:
    worker.CARGO_STATUS_CONTEXT = context
    worker.RESULT_PATH = None
    worker.STOP_REQUESTED = False


class ManualClock:
    def __init__(self, stop_after_wait: int | None = None) -> None:
        self.elapsed_s = 0.0
        self.waits: list[float] = []
        self.stop_after_wait = stop_after_wait

    def sleep_checked(self, duration_s: float, _on_tick: Any = None) -> None:
        worker.check_stop()
        duration = max(0.0, float(duration_s))
        self.waits.append(duration)
        self.elapsed_s += duration
        if self.stop_after_wait == len(self.waits):
            worker.STOP_REQUESTED = True


class FakeSerial:
    commands: list[dict[str, Any]] = []
    fail_at_send: int | None = None
    instances_created = 0
    enter_count = 0
    exit_count = 0

    def __init__(self, _port: str, _baudrate: int) -> None:
        FakeSerial.instances_created += 1

    def __enter__(self) -> "FakeSerial":
        FakeSerial.enter_count += 1
        return self

    def __exit__(self, _exc_type: Any, _exc: Any, _tb: Any) -> None:
        FakeSerial.exit_count += 1
        return None

    def send(self, payload: dict[str, Any]) -> None:
        FakeSerial.commands.append(copy.deepcopy(payload))
        if FakeSerial.fail_at_send == len(FakeSerial.commands):
            raise RuntimeError("scripted serial write failure")

    def read_lines(self, _timeout_s: float) -> list[str]:
        return []


@contextmanager
def fake_hardware(clock: ManualClock, fail_at_send: int | None = None) -> Iterator[None]:
    old_serial = worker.RoArmSerial
    old_resolve = worker.resolve_device
    old_sleep = worker.sleep_checked
    FakeSerial.commands = []
    FakeSerial.fail_at_send = fail_at_send
    FakeSerial.instances_created = 0
    FakeSerial.enter_count = 0
    FakeSerial.exit_count = 0
    worker.RoArmSerial = FakeSerial  # type: ignore[assignment]
    worker.resolve_device = lambda *_args, **_kwargs: "fake-serial"  # type: ignore[assignment]
    worker.sleep_checked = clock.sleep_checked  # type: ignore[assignment]
    try:
        yield
    finally:
        worker.RoArmSerial = old_serial
        worker.resolve_device = old_resolve
        worker.sleep_checked = old_sleep
        FakeSerial.fail_at_send = None
        worker.STOP_REQUESTED = False


def command_types() -> list[int]:
    return [int(command["T"]) for command in FakeSerial.commands]


def command_target_mm(command: dict[str, Any]) -> np.ndarray:
    return np.asarray(
        [float(command["x"]), float(command["y"]), float(command["z"])],
        dtype=np.float64,
    )


def test_config_contract() -> None:
    config = enabled_cargo_config()
    assert config["schema"] == "ruikang.cargo_storage.v6"
    assert config["coordinate_frame"] == "dog_logical"
    assert "verification" not in config
    assert "clearance_target_mm" not in config["global"]
    for slot in config["slots"].values():
        assert "check_target_mm" not in slot
        assert "camera_roi_px" not in slot

    v5 = copy.deepcopy(config)
    v5["schema"] = "ruikang.cargo_storage.v5"
    try:
        worker.validate_cargo_config(v5)
        raise AssertionError("schema v5 config must be rejected")
    except worker.CargoConfigError as exc:
        assert "v6" in str(exc)

    legacy_deadlines = copy.deepcopy(config)
    legacy_deadlines["task_deadlines_s"] = {
        "external_to_slot": 90.0,
        "slot_to_place": 60.0,
    }
    try:
        worker.validate_cargo_config(legacy_deadlines)
        raise AssertionError("legacy cargo task deadlines must be rejected")
    except worker.CargoConfigError as exc:
        assert "task_deadlines_s" in str(exc)

    missing_frame = copy.deepcopy(config)
    del missing_frame["coordinate_frame"]
    try:
        worker.validate_cargo_config(missing_frame)
        raise AssertionError("missing coordinate frame must be rejected")
    except worker.CargoConfigError as exc:
        assert "coordinate_frame" in str(exc)

    unsupported_frame = copy.deepcopy(config)
    unsupported_frame["coordinate_frame"] = "arm_base"
    try:
        worker.validate_cargo_config(unsupported_frame)
        raise AssertionError("unsupported coordinate frame must be rejected")
    except worker.CargoConfigError as exc:
        assert "dog_logical" in str(exc)

    legacy_clearance = copy.deepcopy(config)
    del legacy_clearance["global"]["slot_clearance_target_mm"]
    del legacy_clearance["global"]["destination_clearance_target_mm"]
    legacy_clearance["global"]["clearance_target_mm"] = [180.0, 0.0, 140.0]
    try:
        worker.validate_cargo_config(legacy_clearance)
        raise AssertionError("legacy clearance field must be rejected")
    except worker.CargoConfigError as exc:
        assert "clearance_target_mm" in str(exc)

    for required_clearance in (
        "slot_clearance_target_mm",
        "destination_clearance_target_mm",
    ):
        missing_clearance = copy.deepcopy(config)
        del missing_clearance["global"][required_clearance]
        try:
            worker.validate_cargo_config(missing_clearance)
            raise AssertionError(f"missing {required_clearance} must be rejected")
        except worker.CargoConfigError as exc:
            assert required_clearance in str(exc)

    old_verifier = copy.deepcopy(config)
    old_verifier["verification"] = {}
    try:
        worker.validate_cargo_config(old_verifier)
        raise AssertionError("legacy verification config must be rejected")
    except worker.CargoConfigError as exc:
        assert "verification" in str(exc)

    shipped = json.loads(
        (ROOT / "config" / "cargo_storage_params.json").read_text(encoding="utf-8")
    )
    assert shipped["schema"] == "ruikang.cargo_storage.v6"
    assert "task_deadlines_s" not in shipped
    assert shipped["enabled"] is True
    assert shipped["coordinate_frame"] == "dog_logical"
    assert "verification" not in shipped
    assert "clearance_target_mm" not in shipped["global"]
    assert not any(value is None for value in shipped["motion"].values())
    assert math.isclose(shipped["slots"]["A"]["pickup_open_hand_rad"], 1.57)
    assert math.isclose(shipped["slots"]["B"]["pickup_open_hand_rad"], 1.57)
    assert math.isclose(shipped["state06"]["slot_action_settle_s"], 1.5)
    assert math.isclose(shipped["state06"]["slot_precision_settle_s"], 3.0)
    assert math.isclose(shipped["state06"]["platform_release_settle_s"], 4.0)
    assert math.isclose(shipped["state06"]["post_release_vertical_lift_mm"], 60.0)
    assert math.isclose(shipped["state08"]["platform_release_hand_rad"], math.pi / 2.0)
    assert math.isclose(shipped["state08"]["platform_release_settle_s"], 4.0)
    assert math.isclose(shipped["state08"]["post_release_vertical_lift_mm"], 60.0)
    assert math.isclose(shipped["state08"]["post_release_lift_settle_s"], 5.0)
    worker.validate_cargo_config(shipped)

    enabled_but_uncalibrated = copy.deepcopy(shipped)
    enabled_but_uncalibrated["slots"]["A"]["pick_target_mm"] = None
    try:
        worker.validate_cargo_config(enabled_but_uncalibrated)
        raise AssertionError("enabled config with null calibration must be rejected")
    except worker.CargoConfigError as exc:
        assert "null" in str(exc).lower() or "number" in str(exc).lower()

    for slot_name in ("A", "B"):
        missing_open = copy.deepcopy(config)
        del missing_open["slots"][slot_name]["pickup_open_hand_rad"]
        try:
            worker.validate_cargo_config(missing_open)
            raise AssertionError("missing pickup_open_hand_rad must be rejected")
        except worker.CargoConfigError as exc:
            assert "pickup_open_hand_rad" in str(exc)

    invalid_open = copy.deepcopy(config)
    invalid_open["slots"]["A"]["pickup_open_hand_rad"] = math.pi + 0.01
    try:
        worker.validate_cargo_config(invalid_open)
        raise AssertionError("pickup opening above pi must be rejected")
    except worker.CargoConfigError as exc:
        assert "pickup_open_hand_rad" in str(exc)

    for key in (
        "slot_action_settle_s",
        "slot_precision_settle_s",
        "platform_release_settle_s",
        "post_release_vertical_lift_mm",
    ):
        invalid_state06 = copy.deepcopy(config)
        invalid_state06["state06"][key] = 0.0
        try:
            worker.validate_cargo_config(invalid_state06)
            raise AssertionError(f"non-positive {key} must be rejected")
        except worker.CargoConfigError as exc:
            assert key in str(exc)

    missing_state08 = copy.deepcopy(config)
    del missing_state08["state08"]
    try:
        worker.validate_cargo_config(missing_state08)
        raise AssertionError("missing state08 config must be rejected")
    except worker.CargoConfigError as exc:
        assert "state08" in str(exc)

    invalid_state08_angle = copy.deepcopy(config)
    invalid_state08_angle["state08"]["platform_release_hand_rad"] = math.pi + 0.01
    try:
        worker.validate_cargo_config(invalid_state08_angle)
        raise AssertionError("State08 release angle above pi must be rejected")
    except worker.CargoConfigError as exc:
        assert "platform_release_hand_rad" in str(exc)

    invalid_state08_lift = copy.deepcopy(config)
    invalid_state08_lift["state08"]["post_release_vertical_lift_mm"] = 0.0
    try:
        worker.validate_cargo_config(invalid_state08_lift)
        raise AssertionError("non-positive State08 lift must be rejected")
    except worker.CargoConfigError as exc:
        assert "post_release_vertical_lift_mm" in str(exc)

    invalid_state08_settle = copy.deepcopy(config)
    invalid_state08_settle["state08"]["platform_release_settle_s"] = 0.0
    try:
        worker.validate_cargo_config(invalid_state08_settle)
        raise AssertionError("non-positive State08 release settle must be rejected")
    except worker.CargoConfigError as exc:
        assert "platform_release_settle_s" in str(exc)

    invalid_state08_lift_settle = copy.deepcopy(config)
    invalid_state08_lift_settle["state08"]["post_release_lift_settle_s"] = 0.0
    try:
        worker.validate_cargo_config(invalid_state08_lift_settle)
        raise AssertionError("non-positive State08 lift settle must be rejected")
    except worker.CargoConfigError as exc:
        assert "post_release_lift_settle_s" in str(exc)


def test_shipped_front_slot_coordinate_mapping() -> None:
    grasp = grasp_config()
    cargo = worker.load_cargo_config(ROOT / "config" / "cargo_storage_params.json")
    assert grasp["arm_mount"]["base_yaw_deg"] == -90.0

    def actual(point: list[float]) -> np.ndarray:
        return worker.logical_to_arm_point(
            grasp,
            np.asarray(point, dtype=np.float64),
        )

    assert cargo["global"]["slot_clearance_target_mm"] == [0.0, -180.0, 160.0]
    assert cargo["global"]["destination_clearance_target_mm"] == [180.0, 0.0, 160.0]
    np.testing.assert_allclose(
        actual(cargo["global"]["slot_clearance_target_mm"]),
        [180.0, 0.0, 160.0],
        atol=1e-9,
    )
    np.testing.assert_allclose(
        actual(cargo["global"]["destination_clearance_target_mm"]),
        [0.0, 180.0, 160.0],
        atol=1e-9,
    )

    expected_logical = {
        "A": {
            "pre_pick_target_mm": [90.0, -170.0, 70.0],
            "pick_target_mm": [90.0, -170.0, -140.0],
            "lift_target_mm": [90.0, -170.0, 70.0],
            "pre_place_target_mm": [90.0, -190.0, 70.0],
            "place_target_mm": [90.0, -190.0, -130.0],
            "retreat_target_mm": [90.0, -190.0, 70.0],
        },
        "B": {
            "pre_pick_target_mm": [-60.0, -180.0, 70.0],
            "pick_target_mm": [-60.0, -180.0, -130.0],
            "lift_target_mm": [-60.0, -180.0, 70.0],
            "pre_place_target_mm": [-60.0, -100.0, 0.0],
            "place_target_mm": [-60.0, -200.0, -100.0],
            "retreat_target_mm": [-60.0, -200.0, 100.0],
        },
    }
    expected_actual = {
        "A": {
            "pre_pick_target_mm": [170.0, 90.0, 70.0],
            "pick_target_mm": [170.0, 90.0, -140.0],
            "lift_target_mm": [170.0, 90.0, 70.0],
            "pre_place_target_mm": [190.0, 90.0, 70.0],
            "place_target_mm": [190.0, 90.0, -130.0],
            "retreat_target_mm": [190.0, 90.0, 70.0],
        },
        "B": {
            "pre_pick_target_mm": [180.0, -60.0, 70.0],
            "pick_target_mm": [180.0, -60.0, -130.0],
            "lift_target_mm": [180.0, -60.0, 70.0],
            "pre_place_target_mm": [100.0, -60.0, 0.0],
            "place_target_mm": [200.0, -60.0, -100.0],
            "retreat_target_mm": [200.0, -60.0, 100.0],
        },
    }
    for slot_name, route in expected_actual.items():
        for key, expected in route.items():
            assert cargo["slots"][slot_name][key] == expected_logical[slot_name][key]
            np.testing.assert_allclose(
                actual(cargo["slots"][slot_name][key]),
                expected,
                atol=1e-9,
            )
    assert math.isclose(cargo["slots"]["A"]["pickup_open_hand_rad"], 1.57)
    assert math.isclose(cargo["slots"]["B"]["pickup_open_hand_rad"], 1.57)
    assert math.isclose(cargo["state06"]["slot_action_settle_s"], 1.5)
    assert math.isclose(cargo["state06"]["slot_precision_settle_s"], 3.0)
    assert math.isclose(cargo["state06"]["platform_release_settle_s"], 4.0)
    assert math.isclose(cargo["state06"]["post_release_vertical_lift_mm"], 60.0)
    assert math.isclose(cargo["state08"]["platform_release_hand_rad"], math.pi / 2.0)
    assert math.isclose(cargo["state08"]["platform_release_settle_s"], 4.0)
    assert math.isclose(cargo["state08"]["post_release_vertical_lift_mm"], 60.0)
    assert math.isclose(cargo["state08"]["post_release_lift_settle_s"], 5.0)
    assert cargo["state06"]["fallback_place_target_mm"] == [-250.0, 0.0, 50.0]

    a_pick = actual(cargo["slots"]["A"]["pick_target_mm"])
    b_pick = actual(cargo["slots"]["B"]["pick_target_mm"])
    assert a_pick[0] > 0.0 and a_pick[1] > 0.0
    assert b_pick[0] > 0.0 and b_pick[1] < 0.0
    assert math.isclose(float(a_pick[1] - b_pick[1]), 150.0, abs_tol=1e-9)

    np.testing.assert_allclose(
        actual(cargo["platforms"]["1"]["target_mm"]),
        [0.0, 320.0, -125.0],
        atol=1e-9,
    )
    np.testing.assert_allclose(
        actual(cargo["platforms"]["2"]["target_mm"]),
        [0.0, -320.0, -125.0],
        atol=1e-9,
    )
    assert cargo["global"]["stow_pose_deg"] == {
        "base": -90.0,
        "shoulder": -70.0,
        "elbow": 175.0,
        "speed": 20,
        "acc": 20,
    }


def test_state06_cli_route_contract() -> None:
    store = worker.cargo_context_from_args(
        cargo_args(slot="B", capture_vacated_target=True),
        "external_to_slot",
    )
    assert store.slot == "B"
    assert store.capture_vacated_target is True
    assert store.destination == "back_slot_b"

    try:
        worker.cargo_context_from_args(
            cargo_args(slot="A", capture_vacated_target=True),
            "external_to_slot",
        )
        raise AssertionError("State06 capture must use slot B")
    except RuntimeError as exc:
        assert "slot B" in str(exc)

    place = worker.cargo_context_from_args(
        cargo_args(
            slot="A",
            place_target_mm=[205.0, 5.0, 55.0],
        ),
        "slot_to_place",
    )
    assert place.slot == "A"
    assert place.destination == "state06_platform"

    try:
        worker.cargo_context_from_args(
            cargo_args(
                slot="B",
                place_target_mm=[205.0, 5.0, 55.0],
            ),
            "slot_to_place",
        )
        raise AssertionError("State06 runtime placement must use slot A")
    except RuntimeError as exc:
        assert "slot A" in str(exc)

    for mode, args in (
        ("external_to_slot", cargo_args(marker_id=2)),
        (
            "slot_to_place",
            cargo_args(
                marker_id=2,
                place_target_mm=[205.0, 5.0, 55.0],
            ),
        ),
    ):
        try:
            worker.cargo_context_from_args(args, mode)
            raise AssertionError("cargo marker override must be rejected")
        except RuntimeError as exc:
            assert "any-marker" in str(exc)


def test_cargo_any_marker_configuration_and_center_selection() -> None:
    config = grasp_config()
    assert config["marker"]["candidate_ids"] == [1, 2]
    previous_env = os.environ.get("RUIKANG_COMPETITION_MARKER_IDS")
    os.environ["RUIKANG_COMPETITION_MARKER_IDS"] = "3,4"
    try:
        worker.configure_cargo_marker_ids(config)
    finally:
        if previous_env is None:
            os.environ.pop("RUIKANG_COMPETITION_MARKER_IDS", None)
        else:
            os.environ["RUIKANG_COMPETITION_MARKER_IDS"] = previous_env
    assert worker.active_marker_ids(config) == [1, 2, 3, 4]
    assert config["marker"]["_marker_id_source"] == "cargo any-marker localization"

    # external_to_slot executes its camera grasp through the legacy execute
    # runner. That nested runner must preserve the cargo any-marker selection
    # instead of re-validating the four IDs as the legacy two-candidate field.
    worker.configure_marker_ids(config)
    assert worker.active_marker_ids(config) == [1, 2, 3, 4]
    assert config["marker"]["_cargo_any_marker"] is True

    class FakeCap:
        def read(self) -> tuple[bool, np.ndarray]:
            return True, np.zeros((100, 100, 3), dtype=np.uint8)

    def square(center_x: float, center_y: float) -> np.ndarray:
        return np.asarray(
            [[[
                [center_x - 5.0, center_y - 5.0],
                [center_x + 5.0, center_y - 5.0],
                [center_x + 5.0, center_y + 5.0],
                [center_x - 5.0, center_y + 5.0],
            ]]],
            dtype=np.float64,
        ).reshape(1, 4, 2)

    first_corners = [square(10.0, 10.0), square(51.0, 49.0), square(85.0, 85.0)]
    first_ids = np.asarray([[1], [4], [3]], dtype=np.int32)
    second_corners = [square(50.0, 50.0), square(90.0, 90.0)]
    second_ids = np.asarray([[1], [4]], dtype=np.int32)
    detections = iter(
        [
            (first_corners, first_ids, []),
            (second_corners, second_ids, []),
        ]
    )

    cv2_names = (
        "solvePnP",
        "Rodrigues",
        "cvtColor",
        "COLOR_BGR2GRAY",
        "SOLVEPNP_IPPE_SQUARE",
        "SOLVEPNP_ITERATIVE",
    )
    old_cv2 = {
        name: getattr(worker.cv2, name) for name in cv2_names if hasattr(worker.cv2, name)
    }
    worker.cv2.solvePnP = lambda *_args, **_kwargs: (  # type: ignore[assignment]
        True,
        np.zeros((3, 1), dtype=np.float64),
        np.asarray([[0.0], [0.0], [100.0]], dtype=np.float64),
    )
    worker.cv2.Rodrigues = lambda _rvec: (  # type: ignore[assignment]
        np.eye(3, dtype=np.float64),
        None,
    )
    worker.cv2.cvtColor = lambda frame, _code: frame  # type: ignore[assignment]
    worker.cv2.COLOR_BGR2GRAY = 0
    worker.cv2.SOLVEPNP_IPPE_SQUARE = 0
    worker.cv2.SOLVEPNP_ITERATIVE = 1
    try:
        first = worker.detect_marker(
            FakeCap(),
            lambda _gray: next(detections),
            worker.active_marker_ids(config),
            20.0,
            np.eye(3, dtype=np.float64),
            np.zeros(5, dtype=np.float64),
        )
        assert first.marker_id == 4
        worker.lock_observed_marker_id(config, first, "unit test")
        assert worker.active_marker_ids(config) == [4]

        second = worker.detect_marker(
            FakeCap(),
            lambda _gray: next(detections),
            worker.active_marker_ids(config),
            20.0,
            np.eye(3, dtype=np.float64),
            np.zeros(5, dtype=np.float64),
        )
        assert second.marker_id == 4
    finally:
        for name in cv2_names:
            if name in old_cv2:
                setattr(worker.cv2, name, old_cv2[name])
            elif hasattr(worker.cv2, name):
                delattr(worker.cv2, name)

    generic = grasp_config()
    worker.configure_marker_ids(generic)
    assert worker.active_marker_ids(generic) == [1, 2]


def test_status_schema_v3_without_marker_identity() -> None:
    context = worker.CargoStatusContext(
        task_id="cargo-status",
        mode="external_to_slot",
        slot="A",
        destination="back_slot_a",
    )
    running = context.payload("running")
    expected = {
        "schema_version",
        "task_id",
        "status",
        "mode",
        "phase",
        "slot",
        "state_basis",
        "destination",
        "destination_assumed",
        "source_empty_assumed",
        "gripper_state_assumed",
        "arm_safe_for_locomotion_assumed",
        "cargo_motion_started",
        "heartbeat_unix_ms",
        "message",
    }
    assert set(running) == expected
    assert running["schema_version"] == 3
    assert "marker_id" not in running
    assert running["state_basis"] == "timed_assumption"

    context.update(
        phase="COMPLETE",
        destination_assumed=True,
        gripper_state_assumed="empty",
        arm_safe_for_locomotion_assumed=True,
        cargo_motion_started=True,
    )
    success = context.payload("success")
    worker.validate_cargo_status_payload(success)

    v2 = copy.deepcopy(success)
    v2["schema_version"] = 2
    try:
        worker.validate_cargo_status_payload(v2)
        raise AssertionError("schema v2 result must be rejected")
    except RuntimeError as exc:
        assert "3" in str(exc)

    identity_field = copy.deepcopy(success)
    identity_field["marker_id"] = 2
    try:
        worker.validate_cargo_status_payload(identity_field)
        raise AssertionError("v3 cargo result must reject marker identity")
    except RuntimeError as exc:
        assert "extra" in str(exc)

    legacy = copy.deepcopy(success)
    legacy["destination_verified"] = True
    try:
        worker.validate_cargo_status_payload(legacy)
        raise AssertionError("legacy verified field must be rejected")
    except RuntimeError as exc:
        assert "extra" in str(exc)

    bad_error = copy.deepcopy(running)
    bad_error["status"] = "error"
    try:
        worker.validate_cargo_status_payload(bad_error)
        raise AssertionError("terminal errors require a message")
    except RuntimeError as exc:
        assert "message" in str(exc)

    state06_context = worker.CargoStatusContext(
        task_id="cargo-state06-handoff",
        mode="external_to_slot",
        slot="B",
        destination="back_slot_b",
        capture_vacated_target=True,
    )
    state06_context.update(
        phase="COMPLETE",
        destination_assumed=True,
        gripper_state_assumed="empty",
        arm_safe_for_locomotion_assumed=False,
        cargo_motion_started=True,
        vacated_place_target_mm=[200.0, 10.0, 47.0],
    )
    state06_success = state06_context.payload("success")
    assert state06_success["arm_safe_for_locomotion_assumed"] is False
    worker.validate_cargo_status_payload(
        state06_success,
        require_vacated_place_target=True,
    )
    falsely_safe = copy.deepcopy(state06_success)
    falsely_safe["arm_safe_for_locomotion_assumed"] = True
    try:
        worker.validate_cargo_status_payload(
            falsely_safe,
            require_vacated_place_target=True,
        )
        raise AssertionError("State06 handoff must not claim locomotion safety")
    except RuntimeError as exc:
        assert "false" in str(exc)

    regressing = worker.CargoStatusContext(
        task_id="cargo-monotonic",
        mode="slot_to_place",
        slot="B",
        destination="final_platform_1",
    )
    regressing.update(
        cargo_motion_started=True,
        destination_assumed=True,
        source_empty_assumed=True,
        gripper_state_assumed="empty",
    )
    try:
        regressing.update(destination_assumed=False)
        raise AssertionError("committed destination must be monotonic")
    except RuntimeError as exc:
        assert "cannot regress" in str(exc)

    invalid_combination = copy.deepcopy(running)
    invalid_combination["mode"] = "slot_to_place"
    invalid_combination["destination"] = "final_platform_1"
    invalid_combination["cargo_motion_started"] = True
    invalid_combination["source_empty_assumed"] = True
    try:
        worker.validate_cargo_status_payload(invalid_combination)
        raise AssertionError("source-empty without destination commit must be rejected")
    except RuntimeError as exc:
        assert "destination_assumed=true" in str(exc)


def test_store_pickup_stow_command_order_and_waits() -> None:
    grasp = grasp_config()
    cargo = enabled_cargo_config()
    slot_clearance = worker.logical_to_arm_point(
        grasp,
        np.asarray(cargo["global"]["slot_clearance_target_mm"], dtype=np.float64),
    )
    destination_clearance = worker.logical_to_arm_point(
        grasp,
        np.asarray(
            cargo["global"]["destination_clearance_target_mm"],
            dtype=np.float64,
        ),
    )

    reset_context(
        worker.CargoStatusContext(
            "store-A", "external_to_slot", "A", "back_slot_a"
        )
    )
    store_clock = ManualClock()
    with fake_hardware(store_clock):
        result = worker.perform_cargo_slot_motion(
            grasp, cargo, "A", "store", math.radians(82.0)
        )
    assert result["gripper_state_assumed"] == "empty"
    assert command_types() == [104, 104, 104, 106, 104, 104, 122]
    assert 105 not in command_types()
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[0]), slot_clearance, atol=1e-9
    )
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[5]), slot_clearance, atol=1e-9
    )
    assert not any(
        np.allclose(command_target_mm(command), destination_clearance)
        for command in FakeSerial.commands
        if command["T"] == 104
    )
    assert store_clock.waits == [0.11, 0.25, 0.25, 0.25, 0.5, 0.25, 0.25, 0.75]
    assert worker.CARGO_STATUS_CONTEXT.cargo_motion_started is True

    reset_context(
        worker.CargoStatusContext(
            "store-state06-B",
            "external_to_slot",
            "B",
            "back_slot_b",
            capture_vacated_target=True,
        )
    )
    state06_store_clock = ManualClock()
    with fake_hardware(state06_store_clock):
        result = worker.perform_cargo_slot_motion(
            grasp, cargo, "B", "store", math.radians(82.0)
        )
    assert result["gripper_state_assumed"] == "empty"
    assert command_types() == [104, 104, 104, 106, 104, 104]
    assert 122 not in command_types()
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[-1]), slot_clearance, atol=1e-9
    )
    assert state06_store_clock.waits == [
        1.5,
        1.5,
        3.0,
        3.0,
        1.5,
        1.5,
        1.5,
    ]

    reset_context(
        worker.CargoStatusContext(
            "pickup-B", "slot_to_place", "B", "final_platform_1"
        )
    )
    pickup_clock = ManualClock()
    with fake_hardware(pickup_clock):
        result = worker.perform_cargo_slot_motion(grasp, cargo, "B", "pickup", None)
    assert result == {"gripper_state_assumed": "holding", "hand_rad": 2.05}
    assert command_types() == [106, 104, 104, 104, 106, 104, 104, 104]
    assert 122 not in command_types()
    assert 105 not in command_types()
    assert math.isclose(float(FakeSerial.commands[0]["cmd"]), 1.57)
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[1]), slot_clearance, atol=1e-9
    )
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[7]), slot_clearance, atol=1e-9
    )
    assert not any(
        np.allclose(command_target_mm(command), destination_clearance)
        for command in FakeSerial.commands
        if command["T"] == 104
    )
    assert pickup_clock.waits == [
        0.11,
        0.5,
        0.25,
        0.25,
        0.25,
        0.5,
        0.25,
        0.25,
        0.25,
    ]

    reset_context(
        worker.CargoStatusContext(
            "pickup-state06-A", "slot_to_place", "A", "state06_platform"
        )
    )
    state06_pickup_clock = ManualClock()
    with fake_hardware(state06_pickup_clock):
        result = worker.perform_cargo_slot_motion(grasp, cargo, "A", "pickup", None)
    assert result == {"gripper_state_assumed": "holding", "hand_rad": 2.05}
    assert command_types() == [106, 104, 104, 104, 106, 104, 104, 104]
    assert 122 not in command_types()
    assert math.isclose(float(FakeSerial.commands[0]["cmd"]), 1.0472)
    assert all(
        math.isclose(float(FakeSerial.commands[index]["t"]), 1.0472)
        for index in (1, 2, 3)
    )
    assert math.isclose(float(FakeSerial.commands[4]["cmd"]), 2.05)
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[-1]), slot_clearance, atol=1e-9
    )
    assert state06_pickup_clock.waits == [
        1.5,
        1.5,
        1.5,
        3.0,
        3.0,
        1.5,
        1.5,
        1.5,
        1.5,
    ]

    reset_context(
        worker.CargoStatusContext(
            "stow-A", "external_to_slot", "A", "back_slot_a"
        )
    )
    stow_clock = ManualClock()
    with fake_hardware(stow_clock):
        result = worker.perform_cargo_slot_motion(grasp, cargo, "A", "stow_empty")
    assert result["gripper_state_assumed"] == "empty"
    assert command_types() == [104, 122]
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[0]), slot_clearance, atol=1e-9
    )
    assert not np.allclose(
        command_target_mm(FakeSerial.commands[0]),
        destination_clearance,
    )
    assert stow_clock.waits == [0.11, 0.25, 0.75]


def test_timed_place_command_order_and_platform_tool_angle() -> None:
    grasp = grasp_config()
    cargo = enabled_cargo_config()
    slot_clearance = worker.logical_to_arm_point(
        grasp,
        np.asarray(cargo["global"]["slot_clearance_target_mm"], dtype=np.float64),
    )
    destination_clearance = worker.logical_to_arm_point(
        grasp,
        np.asarray(
            cargo["global"]["destination_clearance_target_mm"],
            dtype=np.float64,
        ),
    )
    reset_context(
        worker.CargoStatusContext(
            "place-1", "slot_to_place", "B", "final_platform_1"
        )
    )
    clock = ManualClock()
    with fake_hardware(clock):
        result = worker.perform_cargo_place_motion(
            grasp,
            cargo,
            cargo["platforms"]["1"]["target_mm"],
            cargo["motion"]["pickup_hand_rad"],
            cargo["platforms"]["1"]["tool_angle_rad"],
        )
    assert result["gripper_state_assumed"] == "empty"
    assert command_types() == [104, 106, 104, 122]
    assert 105 not in command_types()
    assert not math.isclose(
        float(cargo["platforms"]["1"]["tool_angle_rad"]),
        float(cargo["motion"]["pickup_hand_rad"]),
    )
    assert math.isclose(
        float(FakeSerial.commands[0]["t"]),
        float(cargo["motion"]["pickup_hand_rad"]),
    )
    expected_state08_lift = np.asarray(
        cargo["platforms"]["1"]["target_mm"], dtype=np.float64
    ).copy()
    expected_state08_lift[2] += float(
        cargo["state08"]["post_release_vertical_lift_mm"]
    )
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[2]),
        worker.logical_to_arm_point(grasp, expected_state08_lift),
        atol=1e-9,
    )
    assert math.isclose(
        float(FakeSerial.commands[1]["cmd"]),
        float(cargo["state08"]["platform_release_hand_rad"]),
        abs_tol=1e-6,
    )
    assert math.isclose(
        float(FakeSerial.commands[2]["t"]),
        float(cargo["state08"]["platform_release_hand_rad"]),
        abs_tol=1e-6,
    )
    assert not np.allclose(command_target_mm(FakeSerial.commands[2]), slot_clearance)
    assert not np.allclose(command_target_mm(FakeSerial.commands[2]), destination_clearance)
    assert math.isclose(float(FakeSerial.commands[3]["h"]), 90.0)
    assert clock.waits == [0.11, 0.65, 0.6, 0.35, 0.75]

    reset_context(
        worker.CargoStatusContext(
            "place-state06", "slot_to_place", "A", "state06_platform"
        )
    )
    state06_clock = ManualClock()
    with fake_hardware(state06_clock):
        result = worker.perform_cargo_place_motion(
            grasp,
            cargo,
            [205.0, 5.0, 55.0],
            cargo["motion"]["pickup_hand_rad"],
        )
    assert result["gripper_state_assumed"] == "empty"
    assert command_types() == [104, 106, 104, 122]
    assert math.isclose(
        float(FakeSerial.commands[0]["t"]),
        float(cargo["motion"]["pickup_hand_rad"]),
    )
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[2]),
        worker.logical_to_arm_point(
            grasp,
            np.asarray([205.0, 5.0, 115.0], dtype=np.float64),
        ),
        atol=1e-9,
    )
    assert math.isclose(float(FakeSerial.commands[1]["cmd"]), 1.55)
    assert not np.allclose(
        command_target_mm(FakeSerial.commands[2]), destination_clearance
    )
    assert not np.allclose(command_target_mm(FakeSerial.commands[2]), slot_clearance)
    assert state06_clock.waits == [0.11, 0.65, 4.0, 0.25, 0.75]

    limited_workspace = grasp_config()
    limited_workspace["workspace"]["z_max_mm"] = 100.0
    reset_context(
        worker.CargoStatusContext(
            "place-state06-outside",
            "slot_to_place",
            "A",
            "state06_platform",
        )
    )
    with fake_hardware(ManualClock()):
        try:
            worker.perform_cargo_place_motion(
                limited_workspace,
                cargo,
                [205.0, 5.0, 55.0],
                cargo["motion"]["pickup_hand_rad"],
            )
            raise AssertionError("out-of-workspace State06 lift must be rejected")
        except worker.CargoConfigError as exc:
            assert "vertical lift" in str(exc)
    assert FakeSerial.commands == []

    limited_state08_workspace = grasp_config()
    limited_state08_workspace["workspace"]["z_max_mm"] = 100.0
    reset_context(
        worker.CargoStatusContext(
            "place-state08-outside",
            "slot_to_place",
            "B",
            "final_platform_1",
        )
    )
    with fake_hardware(ManualClock()):
        try:
            worker.perform_cargo_place_motion(
                limited_state08_workspace,
                cargo,
                cargo["platforms"]["1"]["target_mm"],
                cargo["motion"]["pickup_hand_rad"],
                cargo["platforms"]["1"]["tool_angle_rad"],
            )
            raise AssertionError("out-of-workspace State08 lift must be rejected")
        except worker.CargoConfigError as exc:
            assert "State08 post-release vertical lift" in str(exc)
    assert FakeSerial.commands == []


def test_external_to_slot_composite_assumptions() -> None:
    grasp = grasp_config()
    cargo = enabled_cargo_config()
    context = worker.CargoStatusContext(
        "external-state06-B",
        "external_to_slot",
        "B",
        "back_slot_b",
        capture_vacated_target=True,
    )
    reset_context(context)
    calls: list[tuple[str, str, float | None]] = []

    def legacy_runner(config: dict[str, Any]) -> dict[str, Any]:
        assert config["mode"] == "execute"
        return {
            "marker_id": 2,
            "target_mm": [200.0, 10.0, 40.0],
            "home_hand_deg": 81.0,
        }

    def slot_runner(
        _grasp: dict[str, Any],
        _cargo: dict[str, Any],
        slot: str,
        operation: str,
        hand_rad: float | None,
    ) -> dict[str, Any]:
        calls.append((slot, operation, hand_rad))
        return {"gripper_state_assumed": "empty", "hand_rad": 1.55}

    result = worker.run_cargo_task(
        grasp,
        cargo,
        legacy_runner=legacy_runner,
        slot_motion_runner=slot_runner,
    )
    assert "marker_id" not in result
    assert result["vacated_place_target_mm"] == [200.0, 10.0, 47.0]
    assert len(calls) == 1 and calls[0][:2] == ("B", "store")
    assert math.isclose(float(calls[0][2]), math.radians(81.0))
    payload = context.payload("success")
    assert payload["destination_assumed"] is True
    assert payload["source_empty_assumed"] is False
    assert payload["gripper_state_assumed"] == "empty"
    assert payload["arm_safe_for_locomotion_assumed"] is False
    assert payload["cargo_motion_started"] is True


def test_external_cargo_accepts_ids_1_to_4_without_persisting_identity() -> None:
    cargo = enabled_cargo_config()
    previous_env = os.environ.get("RUIKANG_COMPETITION_MARKER_IDS")
    os.environ["RUIKANG_COMPETITION_MARKER_IDS"] = "invalid-for-cargo"
    try:
        for detected_id in worker.CARGO_MARKER_IDS:
            grasp = grasp_config()
            grasp["marker"].pop("candidate_ids", None)
            grasp["marker"]["id"] = 99
            context = worker.CargoStatusContext(
                f"external-any-{detected_id}",
                "external_to_slot",
                "A",
                "back_slot_a",
            )
            reset_context(context)

            def legacy_runner(config: dict[str, Any]) -> dict[str, Any]:
                assert worker.active_marker_ids(config) == [1, 2, 3, 4]
                return {
                    "marker_id": detected_id,
                    "target_mm": [200.0, 10.0, 40.0],
                    "home_hand_deg": 81.0,
                }

            def slot_runner(
                _grasp: dict[str, Any],
                _cargo: dict[str, Any],
                _slot: str,
                _operation: str,
                _hand_rad: float | None,
            ) -> dict[str, Any]:
                return {"gripper_state_assumed": "empty", "hand_rad": 1.55}

            result = worker.run_cargo_task(
                grasp,
                cargo,
                legacy_runner=legacy_runner,
                slot_motion_runner=slot_runner,
            )
            assert result == {}
            assert "marker_id" not in context.payload("success")
    finally:
        if previous_env is None:
            os.environ.pop("RUIKANG_COMPETITION_MARKER_IDS", None)
        else:
            os.environ["RUIKANG_COMPETITION_MARKER_IDS"] = previous_env


def test_slot_to_state06_and_final_platform_composites() -> None:
    grasp = grasp_config()
    cargo = enabled_cargo_config()

    for target_kind in ("state06", "platform_2"):
        if target_kind == "state06":
            grasp["runtime_place_target_mm"] = [205.0, 5.0, 55.0]
            grasp.pop("cargo_platform_id", None)
            destination = "state06_platform"
            expected_tool = None
            expected_slot = "A"
        else:
            grasp.pop("runtime_place_target_mm", None)
            grasp["cargo_platform_id"] = 2
            destination = "final_platform_2"
            expected_tool = -0.25
            expected_slot = "B"
        context = worker.CargoStatusContext(
            f"slot-{target_kind}",
            "slot_to_place",
            expected_slot,
            destination,
        )
        reset_context(context)
        calls: list[tuple[Any, ...]] = []

        def slot_runner(
            _grasp: dict[str, Any],
            _cargo: dict[str, Any],
            slot: str,
            operation: str,
            hand_rad: float | None,
        ) -> dict[str, Any]:
            calls.append((slot, operation, hand_rad))
            return {"gripper_state_assumed": "holding", "hand_rad": 2.05}

        def place_runner(
            _grasp: dict[str, Any],
            _cargo: dict[str, Any],
            target: np.ndarray,
            hand_rad: float,
            tool_angle: float | None,
        ) -> dict[str, Any]:
            calls.append((target.tolist(), hand_rad, tool_angle))
            return {"gripper_state_assumed": "empty", "hand_rad": 1.55}

        def forbidden_legacy(_config: dict[str, Any]) -> dict[str, Any]:
            raise AssertionError("slot_to_place must not reuse legacy place")

        result = worker.run_cargo_task(
            grasp,
            cargo,
            legacy_runner=forbidden_legacy,
            slot_motion_runner=slot_runner,
            place_motion_runner=place_runner,
        )
        assert result == {"mode": "slot_to_place"}
        assert calls[0] == (expected_slot, "pickup", None)
        assert math.isclose(float(calls[1][1]), 2.05)
        assert calls[1][2] == expected_tool
        payload = context.payload("success")
        assert payload["destination_assumed"] is True
        assert payload["source_empty_assumed"] is True
        assert payload["arm_safe_for_locomotion_assumed"] is True


def test_state06_composite_keeps_one_serial_session() -> None:
    grasp = grasp_config()
    cargo = enabled_cargo_config()
    grasp["runtime_place_target_mm"] = [205.0, 5.0, 55.0]
    grasp.pop("cargo_platform_id", None)
    context = worker.CargoStatusContext(
        "state06-one-serial",
        "slot_to_place",
        "A",
        "state06_platform",
    )
    reset_context(context)
    clock = ManualClock()
    with fake_hardware(clock):
        result = worker.run_cargo_task(grasp, cargo)

    assert result == {"mode": "slot_to_place"}
    assert FakeSerial.instances_created == 1
    assert FakeSerial.enter_count == 1
    assert FakeSerial.exit_count == 1
    assert command_types() == [
        106,
        104,
        104,
        104,
        106,
        104,
        104,
        104,
        104,
        106,
        104,
        122,
    ]
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[7]),
        worker.logical_to_arm_point(
            grasp,
            np.asarray(cargo["global"]["slot_clearance_target_mm"], dtype=np.float64),
        ),
        atol=1e-9,
    )
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[8]),
        worker.logical_to_arm_point(
            grasp,
            np.asarray(grasp["runtime_place_target_mm"], dtype=np.float64),
        ),
        atol=1e-9,
    )
    assert sum(math.isclose(wait, 1.5) for wait in clock.waits) == 7
    assert sum(math.isclose(wait, 3.0) for wait in clock.waits) == 2
    assert sum(math.isclose(wait, 0.11) for wait in clock.waits) == 0
    assert context.destination_assumed is True
    assert context.source_empty_assumed is True
    assert context.arm_safe_for_locomotion_assumed is True

    failed_context = worker.CargoStatusContext(
        "state06-one-serial-failure",
        "slot_to_place",
        "A",
        "state06_platform",
    )
    reset_context(failed_context)
    with fake_hardware(ManualClock(), fail_at_send=9):
        try:
            worker.run_cargo_task(grasp, cargo)
            raise AssertionError("State06 platform send failure must propagate")
        except RuntimeError as exc:
            assert "serial write" in str(exc)
    assert FakeSerial.enter_count == 1
    assert FakeSerial.exit_count == 1
    assert failed_context.cargo_motion_started is True
    assert failed_context.destination_assumed is False
    assert failed_context.source_empty_assumed is False
    assert failed_context.arm_safe_for_locomotion_assumed is False

    limited_grasp = grasp_config()
    limited_grasp["runtime_place_target_mm"] = [205.0, 5.0, 100.0]
    limited_grasp["workspace"]["z_max_mm"] = 150.0
    invalid_lift_context = worker.CargoStatusContext(
        "state06-invalid-lift-before-connect",
        "slot_to_place",
        "A",
        "state06_platform",
    )
    reset_context(invalid_lift_context)
    with fake_hardware(ManualClock()):
        try:
            worker.run_cargo_task(limited_grasp, cargo)
            raise AssertionError("invalid State06 lift must fail before serial connect")
        except worker.CargoConfigError as exc:
            assert "vertical lift" in str(exc)
    assert FakeSerial.instances_created == 0
    assert FakeSerial.enter_count == 0
    assert FakeSerial.exit_count == 0
    assert FakeSerial.commands == []
    assert invalid_lift_context.cargo_motion_started is False


def test_state08_composite_skips_intermediate_stow_and_reconnect() -> None:
    grasp = grasp_config()
    cargo = enabled_cargo_config()
    grasp.pop("runtime_place_target_mm", None)
    grasp["cargo_platform_id"] = 2
    context = worker.CargoStatusContext(
        "state08-direct-platform",
        "slot_to_place",
        "B",
        "final_platform_2",
    )
    reset_context(context)
    clock = ManualClock()
    with fake_hardware(clock):
        result = worker.run_cargo_task(grasp, cargo)

    assert result == {"mode": "slot_to_place"}
    assert FakeSerial.instances_created == 1
    assert FakeSerial.enter_count == 1
    assert FakeSerial.exit_count == 1
    assert command_types() == [
        106,
        104,
        104,
        104,
        106,
        104,
        104,
        104,
        104,
        106,
        104,
        122,
    ]
    assert command_types().count(122) == 1
    assert math.isclose(
        float(FakeSerial.commands[4]["cmd"]),
        float(cargo["motion"]["pickup_hand_rad"]),
        abs_tol=1e-6,
    )
    for command_index in (5, 6, 7, 8):
        assert math.isclose(
            float(FakeSerial.commands[command_index]["t"]),
            float(cargo["motion"]["pickup_hand_rad"]),
        )
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[7]),
        worker.logical_to_arm_point(
            grasp,
            np.asarray(cargo["global"]["slot_clearance_target_mm"], dtype=np.float64),
        ),
        atol=1e-9,
    )
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[8]),
        worker.logical_to_arm_point(
            grasp,
            np.asarray(cargo["platforms"]["2"]["target_mm"], dtype=np.float64),
        ),
        atol=1e-9,
    )
    expected_lift = np.asarray(
        cargo["platforms"]["2"]["target_mm"], dtype=np.float64
    ).copy()
    expected_lift[2] += float(cargo["state08"]["post_release_vertical_lift_mm"])
    np.testing.assert_allclose(
        command_target_mm(FakeSerial.commands[10]),
        worker.logical_to_arm_point(grasp, expected_lift),
        atol=1e-9,
    )
    destination_clearance = worker.logical_to_arm_point(
        grasp,
        np.asarray(
            cargo["global"]["destination_clearance_target_mm"],
            dtype=np.float64,
        ),
    )
    assert not any(
        np.allclose(command_target_mm(command), destination_clearance)
        for command in FakeSerial.commands
        if command["T"] == 104
    )
    assert math.isclose(
        float(FakeSerial.commands[8]["t"]),
        float(cargo["motion"]["pickup_hand_rad"]),
    )
    assert math.isclose(
        float(FakeSerial.commands[9]["cmd"]),
        float(cargo["state08"]["platform_release_hand_rad"]),
        abs_tol=1e-6,
    )
    assert math.isclose(
        float(FakeSerial.commands[10]["t"]),
        float(cargo["state08"]["platform_release_hand_rad"]),
        abs_tol=1e-6,
    )
    assert math.isclose(float(FakeSerial.commands[11]["h"]), 90.0)
    assert sum(math.isclose(wait, 0.11) for wait in clock.waits) == 1
    assert context.destination_assumed is True
    assert context.source_empty_assumed is True
    assert context.arm_safe_for_locomotion_assumed is True

    limited_grasp = grasp_config()
    limited_grasp.pop("runtime_place_target_mm", None)
    limited_grasp["cargo_platform_id"] = 2
    limited_grasp["workspace"]["z_max_mm"] = 150.0
    limited_cargo = copy.deepcopy(cargo)
    limited_cargo["platforms"]["2"]["target_mm"][2] = 100.0
    invalid_lift_context = worker.CargoStatusContext(
        "state08-invalid-lift-before-connect",
        "slot_to_place",
        "B",
        "final_platform_2",
    )
    reset_context(invalid_lift_context)
    with fake_hardware(ManualClock()):
        try:
            worker.run_cargo_task(limited_grasp, limited_cargo)
            raise AssertionError("invalid State08 lift must fail before serial connect")
        except worker.CargoConfigError as exc:
            assert "State08 post-release vertical lift" in str(exc)
    assert FakeSerial.instances_created == 0
    assert FakeSerial.enter_count == 0
    assert FakeSerial.exit_count == 0
    assert FakeSerial.commands == []
    assert invalid_lift_context.cargo_motion_started is False


def test_failure_and_cancellation_motion_flag() -> None:
    grasp = grasp_config()
    cargo = enabled_cargo_config()

    before = worker.CargoStatusContext(
        "cancel-before", "external_to_slot", "A", "back_slot_a"
    )
    reset_context(before)
    worker.STOP_REQUESTED = True
    with fake_hardware(ManualClock()):
        try:
            worker.perform_cargo_slot_motion(
                grasp, cargo, "A", "store", math.radians(80.0)
            )
            raise AssertionError("pre-motion cancellation must fail")
        except RuntimeError as exc:
            assert "stopped" in str(exc)
    assert before.cargo_motion_started is False

    serial_failure = worker.CargoStatusContext(
        "serial-failure", "external_to_slot", "A", "back_slot_a"
    )
    reset_context(serial_failure)
    with fake_hardware(ManualClock(), fail_at_send=1):
        try:
            worker.perform_cargo_slot_motion(
                grasp, cargo, "A", "store", math.radians(80.0)
            )
            raise AssertionError("serial write failure must propagate")
        except RuntimeError as exc:
            assert "serial write" in str(exc)
    assert serial_failure.cargo_motion_started is True
    assert serial_failure.destination_assumed is False

    during = worker.CargoStatusContext(
        "cancel-during", "slot_to_place", "B", "final_platform_1"
    )
    reset_context(during)
    with fake_hardware(ManualClock(stop_after_wait=2)):
        try:
            worker.perform_cargo_slot_motion(grasp, cargo, "B", "pickup")
            raise AssertionError("mid-motion cancellation must fail")
        except RuntimeError as exc:
            assert "stopped" in str(exc)
    assert during.cargo_motion_started is True
    assert during.destination_assumed is False
    assert during.arm_safe_for_locomotion_assumed is False


def test_release_milestones_survive_post_release_failure() -> None:
    grasp = grasp_config()
    cargo = enabled_cargo_config()

    store = worker.CargoStatusContext(
        "store-post-release-failure", "external_to_slot", "A", "back_slot_a"
    )
    reset_context(store)
    with fake_hardware(ManualClock(), fail_at_send=5):
        try:
            worker.perform_cargo_slot_motion(
                grasp,
                cargo,
                "A",
                "store",
                float(cargo["motion"]["pickup_hand_rad"]),
            )
            raise AssertionError("post-release store failure must propagate")
        except RuntimeError as exc:
            assert "serial write" in str(exc)
    assert store.destination_assumed is True
    assert store.source_empty_assumed is False
    assert store.gripper_state_assumed == "empty"
    assert store.cargo_motion_started is True
    assert store.arm_safe_for_locomotion_assumed is False

    place = worker.CargoStatusContext(
        "place-post-release-failure",
        "slot_to_place",
        "B",
        "final_platform_2",
    )
    reset_context(place)
    with fake_hardware(ManualClock(), fail_at_send=3):
        try:
            worker.perform_cargo_place_motion(
                grasp,
                cargo,
                cargo["platforms"]["2"]["target_mm"],
                float(cargo["motion"]["pickup_hand_rad"]),
                float(cargo["platforms"]["2"]["tool_angle_rad"]),
            )
            raise AssertionError("post-release place failure must propagate")
        except RuntimeError as exc:
            assert "serial write" in str(exc)
    assert place.destination_assumed is True
    assert place.source_empty_assumed is True
    assert place.gripper_state_assumed == "empty"
    assert place.cargo_motion_started is True
    assert place.arm_safe_for_locomotion_assumed is False


def test_cargo_stow_recovery_releases_holding_before_empty_stow() -> None:
    cargo = enabled_cargo_config()
    grasp = grasp_config()

    for hand_state in ("empty", "holding"):
        reset_context()
        config = copy.deepcopy(grasp)
        config["mode"] = "cargo_stow"
        config["_cargo_config"] = cargo
        config["_cargo_stow_hand_state"] = hand_state
        clock = ManualClock()

        with fake_hardware(clock):
            result = worker.run(config)

        expected_hand_deg = math.degrees(float(cargo["motion"]["empty_hand_rad"]))
        assert result == {
            "mode": "cargo_stow",
            "home_hand_deg": round(expected_hand_deg, 3),
        }
        if hand_state == "empty":
            assert command_types() == [122]
            assert math.isclose(float(FakeSerial.commands[0]["h"]), expected_hand_deg)
            assert clock.waits == [0.11, 0.75]
        else:
            assert command_types() == [122, 106, 122]
            release_pose = FakeSerial.commands[0]
            assert math.isclose(
                float(release_pose["b"]),
                worker.logical_to_arm_base_deg(grasp, -160.0),
            )
            assert math.isclose(float(release_pose["s"]), 62.5)
            assert math.isclose(float(release_pose["e"]), 76.5)
            assert int(release_pose["spd"]) == 30
            assert int(release_pose["acc"]) == 30
            assert math.isclose(
                float(FakeSerial.commands[0]["h"]),
                math.degrees(float(cargo["motion"]["pickup_hand_rad"])),
            )
            assert math.isclose(
                float(FakeSerial.commands[1]["cmd"]),
                float(cargo["motion"]["empty_hand_rad"]),
            )
            assert math.isclose(float(FakeSerial.commands[2]["h"]), expected_hand_deg)
            assert clock.waits == [0.11, 0.75, 0.5, 0.75]
        assert FakeSerial.instances_created == 1
        assert FakeSerial.enter_count == 1
        assert FakeSerial.exit_count == 1

    missing_state = copy.deepcopy(grasp)
    missing_state["mode"] = "cargo_stow"
    missing_state["_cargo_config"] = cargo
    try:
        worker.run(missing_state)
        raise AssertionError("cargo_stow without a hand state must be rejected")
    except RuntimeError as exc:
        assert "--stow-hand-state" in str(exc)


def test_no_slot_camera_or_feedback_verifier_api() -> None:
    for name in (
        "cargo_dark_ratio",
        "SlotVerifier",
        "ArmCameraSlotVerifier",
        "verify_cargo_slot",
        "verify_cargo_gripper_feedback",
    ):
        assert not hasattr(worker, name), name
    for name in (
        "CargoDeadlineError",
        "CARGO_DEADLINE_MONOTONIC",
        "CARGO_DEADLINE_MODE",
    ):
        assert not hasattr(worker, name), name


def main() -> None:
    tests = (
        test_config_contract,
        test_shipped_front_slot_coordinate_mapping,
        test_state06_cli_route_contract,
        test_cargo_any_marker_configuration_and_center_selection,
        test_status_schema_v3_without_marker_identity,
        test_store_pickup_stow_command_order_and_waits,
        test_timed_place_command_order_and_platform_tool_angle,
        test_external_to_slot_composite_assumptions,
        test_external_cargo_accepts_ids_1_to_4_without_persisting_identity,
        test_slot_to_state06_and_final_platform_composites,
        test_state06_composite_keeps_one_serial_session,
        test_state08_composite_skips_intermediate_stow_and_reconnect,
        test_failure_and_cancellation_motion_flag,
        test_release_milestones_survive_post_release_failure,
        test_cargo_stow_recovery_releases_holding_before_empty_stow,
        test_no_slot_camera_or_feedback_verifier_api,
    )
    try:
        for test in tests:
            test()
    finally:
        reset_context()
    print(json.dumps({"status": "ok", "test": "CargoTimedAssumption"}))


if __name__ == "__main__":
    main()
