#!/usr/bin/env python3
# -*- coding: latin-1 -*-
"""State05/06/08 RoArm grasp/place worker using opencv-contrib-python.

Supports legacy grasp/place modes plus cargo composites:
  execute (default): grasp ??open hand ??move to target ??close grip ??return
  place:            place  ??move to target with closed hand ??open (release) ??return
  plan_place:       observe target marker and choose a safe nearby black ROI for placing
  discard:          move to discard pose with closed hand ??open hand to drop
  external_to_slot: grasp one external marker and store it in calibrated slot A/B
  slot_to_place:    pick from calibrated slot A/B and place at a requested destination
  cargo_stow:       recovery-only T122 stow using a configured empty/holding hand angle
"""

from __future__ import annotations

import argparse
import copy
import glob
import json
import math
import os
import signal
import sys
import threading
import time
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Optional

import numpy as np

try:
    import cv2
except ImportError as exc:
    raise SystemExit(
        "OpenCV Python is not installed. Run: python3 -m pip install opencv-contrib-python"
    ) from exc

try:
    import serial
except ImportError:
    serial = None


STOP_REQUESTED = False
RESULT_PATH: Path | None = None
STATUS_WRITE_LOCK = threading.RLock()
CARGO_STATUS_CONTEXT: Any = None
CARGO_SUBTASK_ACTIVE = False

CARGO_SCHEMA_VERSION = 3
CARGO_MODES = {"external_to_slot", "slot_to_place"}
CARGO_MARKER_IDS = (1, 2, 3, 4)
INTERNAL_CARGO_STOW_MODE = "cargo_stow"
CARGO_STOW_HAND_STATES = {"empty", "holding"}
CARGO_STATUSES = {"running", "success", "error", "uncertain"}
CARGO_GRIPPER_STATES = {"empty", "holding", "unknown"}
CARGO_SLOTS = {"A", "B"}
CARGO_DESTINATIONS = {
    "back_slot_a",
    "back_slot_b",
    "state06_platform",
    "final_platform_1",
    "final_platform_2",
}
CARGO_CONFIG_SCHEMA = "ruikang.cargo_storage.v6"
CARGO_STATE_BASIS = "timed_assumption"
CARGO_TASK_ID_CHARS = frozenset(
    "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._:-"
)
DEFAULT_CARGO_CONFIG_PATH = (
    Path(__file__).resolve().parents[1] / "config" / "cargo_storage_params.json"
)

DEFAULT_GRID_SEARCH = {
    "enabled": True,
    "shoulder_offsets_deg": [0.0, 3.0, -3.0, 6.0, -6.0, 9.0, -9.0],
    "base_sweep_s": 0.75,
    "layer_settle_s": 0.4,
    "check_period_s": 0.03,
    "pose_speed": 25,
    "pose_acc": 25,
    "max_s": 12.0,
}

DEFAULT_PLAN_PLACE_VERTICAL_ALIGN = {
    "enabled": True,
    "target_y_ratio": 0.35,
    "tolerance_px": 35.0,
    "stable_frames": 5,
    "shoulder_step_deg": 2.0,
    "max_steps": 6,
    "settle_s": 0.5,
    "speed": 15,
    "acc": 15,
}


@dataclass
class MarkerObservation:
    frame: Any
    corners_list: Any
    ids: Any
    marker_id: int | None = None
    transform_c_marker: np.ndarray | None = None
    center_x: float | None = None
    center_y: float | None = None
    marker_corners: np.ndarray | None = None
    rvec: np.ndarray | None = None
    tvec: np.ndarray | None = None


@dataclass
class CargoStatusContext:
    task_id: str
    mode: str
    slot: str
    destination: str
    phase: str = "VALIDATE"
    state_basis: str = CARGO_STATE_BASIS
    destination_assumed: bool = False
    source_empty_assumed: bool = False
    gripper_state_assumed: str = "unknown"
    arm_safe_for_locomotion_assumed: bool = False
    cargo_motion_started: bool = False
    message: str = ""
    heartbeat_unix_ms: int = 0
    vacated_place_target_mm: list[float] | None = None
    capture_vacated_target: bool = False

    def update(self, **fields: Any) -> None:
        with STATUS_WRITE_LOCK:
            monotonic_flags = {
                "cargo_motion_started",
                "destination_assumed",
                "source_empty_assumed",
                "arm_safe_for_locomotion_assumed",
            }
            for name, value in fields.items():
                if not hasattr(self, name):
                    raise RuntimeError(f"Unsupported cargo status field: {name}")
                if name in monotonic_flags and bool(getattr(self, name)) and not bool(value):
                    raise RuntimeError(
                        f"Cargo status field {name} cannot regress from true to false."
                    )
                if name == "vacated_place_target_mm" and self.vacated_place_target_mm is not None:
                    if value is None or list(value) != list(self.vacated_place_target_mm):
                        raise RuntimeError(
                            "Cargo vacated_place_target_mm cannot change after publication."
                        )
                setattr(self, name, value)

    def payload(self, status: str, message: str | None = None) -> dict[str, Any]:
        heartbeat = max(int(time.time() * 1000), int(self.heartbeat_unix_ms) + 1)
        self.heartbeat_unix_ms = heartbeat
        if message is not None:
            self.message = str(message)
        payload: dict[str, Any] = {
            "schema_version": CARGO_SCHEMA_VERSION,
            "task_id": self.task_id,
            "status": status,
            "mode": self.mode,
            "phase": self.phase,
            "slot": self.slot,
            "state_basis": self.state_basis,
            "destination": self.destination,
            "destination_assumed": bool(self.destination_assumed),
            "source_empty_assumed": bool(self.source_empty_assumed),
            "gripper_state_assumed": self.gripper_state_assumed,
            "arm_safe_for_locomotion_assumed": bool(
                self.arm_safe_for_locomotion_assumed
            ),
            "cargo_motion_started": bool(self.cargo_motion_started),
            "heartbeat_unix_ms": heartbeat,
            "message": self.message,
        }
        if self.vacated_place_target_mm is not None:
            payload["vacated_place_target_mm"] = [
                round(float(value), 3) for value in self.vacated_place_target_mm
            ]
        validate_cargo_status_payload(
            payload,
            require_vacated_place_target=self.capture_vacated_target,
        )
        return payload


class CargoHeartbeat:
    def __init__(self, interval_s: float) -> None:
        if not math.isfinite(float(interval_s)) or float(interval_s) <= 0.0:
            raise RuntimeError("cargo heartbeat_interval_s must be positive.")
        self._interval_s = float(interval_s)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def _loop(self) -> None:
        while not self._stop.wait(self._interval_s):
            if CARGO_STATUS_CONTEXT is None:
                continue
            try:
                write_status("running")
            except Exception as exc:
                print(f"[cargo][heartbeat] could not write heartbeat: {exc}", flush=True)

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=max(1.0, self._interval_s * 2.0))


class LatestFrameCamera:
    """Continuously drain V4L2 buffers so consumers receive the newest frame."""

    def __init__(self, cap: cv2.VideoCapture, first_frame: Any) -> None:
        self._cap = cap
        self._condition = threading.Condition()
        self._latest_frame = first_frame
        self._sequence = 1
        self._last_read_sequence = 0
        self._stop_requested = False
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

    def _capture_loop(self) -> None:
        while True:
            with self._condition:
                if self._stop_requested:
                    return
            ok, frame = self._cap.read()
            if not ok or frame is None:
                time.sleep(0.01)
                continue
            with self._condition:
                self._latest_frame = frame
                self._sequence += 1
                self._condition.notify_all()

    def read(self, timeout_s: float = 1.0) -> tuple[bool, Any]:
        deadline = time.monotonic() + max(0.0, timeout_s)
        with self._condition:
            while (
                self._sequence <= self._last_read_sequence
                and not self._stop_requested
            ):
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return False, None
                self._condition.wait(remaining)
            if self._stop_requested or self._latest_frame is None:
                return False, None
            self._last_read_sequence = self._sequence
            return True, self._latest_frame.copy()

    def release(self) -> None:
        with self._condition:
            self._stop_requested = True
            self._condition.notify_all()
        self._cap.release()
        self._thread.join(timeout=1.0)


def request_stop(_signum: int, _frame: Any) -> None:
    global STOP_REQUESTED
    STOP_REQUESTED = True


def check_stop() -> None:
    if STOP_REQUESTED:
        raise RuntimeError("Python grasp worker was stopped.")


def sleep_checked(duration_s: float, on_tick: Callable[[], None] | None = None) -> None:
    deadline = time.monotonic() + max(0.0, float(duration_s))
    while time.monotonic() < deadline:
        check_stop()
        if on_tick is not None:
            on_tick()
        time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))


def validate_cargo_status_payload(
    payload: dict[str, Any],
    *,
    require_vacated_place_target: bool = False,
) -> None:
    required = {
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
    allowed = required | {"vacated_place_target_mm"}
    missing = sorted(required - set(payload))
    extra = sorted(set(payload) - allowed)
    if missing or extra:
        raise RuntimeError(
            f"Invalid cargo result fields: missing={missing}, extra={extra}"
        )
    if (
        isinstance(payload["schema_version"], bool)
        or not isinstance(payload["schema_version"], int)
        or payload["schema_version"] != CARGO_SCHEMA_VERSION
    ):
        raise RuntimeError("cargo schema_version must be 3.")
    task_id = payload["task_id"]
    if (
        not isinstance(task_id, str)
        or not task_id
        or len(task_id) > 128
        or any(character not in CARGO_TASK_ID_CHARS for character in task_id)
    ):
        raise RuntimeError(
            "cargo task_id must contain 1..128 ASCII letters, digits, '.', '_', ':' or '-'."
        )
    if payload["status"] not in CARGO_STATUSES:
        raise RuntimeError(f"Invalid cargo status: {payload['status']}")
    if payload["mode"] not in CARGO_MODES:
        raise RuntimeError(f"Invalid cargo mode: {payload['mode']}")
    if not isinstance(payload["phase"], str) or not payload["phase"].strip():
        raise RuntimeError("cargo phase must be a non-empty string.")
    if payload["slot"] not in CARGO_SLOTS:
        raise RuntimeError("cargo slot must be A or B.")
    if payload["state_basis"] != CARGO_STATE_BASIS:
        raise RuntimeError(
            f"cargo state_basis must be {CARGO_STATE_BASIS!r}."
        )
    if payload["gripper_state_assumed"] not in CARGO_GRIPPER_STATES:
        raise RuntimeError(
            "Invalid cargo gripper_state_assumed: "
            f"{payload['gripper_state_assumed']}"
        )
    if payload["destination"] not in CARGO_DESTINATIONS:
        raise RuntimeError(f"Invalid cargo destination: {payload['destination']}")
    for name in (
        "destination_assumed",
        "source_empty_assumed",
        "arm_safe_for_locomotion_assumed",
        "cargo_motion_started",
    ):
        if not isinstance(payload[name], bool):
            raise RuntimeError(f"cargo {name} must be boolean.")
    if (
        isinstance(payload["heartbeat_unix_ms"], bool)
        or not isinstance(payload["heartbeat_unix_ms"], int)
        or payload["heartbeat_unix_ms"] < 0
    ):
        raise RuntimeError("cargo heartbeat_unix_ms must be a non-negative integer.")
    if not isinstance(payload["message"], str):
        raise RuntimeError("cargo message must be a string.")
    if payload["status"] in {"error", "uncertain"} and not payload["message"]:
        raise RuntimeError("cargo error/uncertain status requires a non-empty message.")

    vacated = payload.get("vacated_place_target_mm")
    if vacated is not None:
        if (
            not isinstance(vacated, list)
            or len(vacated) != 3
            or any(
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(float(value))
                for value in vacated
            )
        ):
            raise RuntimeError("vacated_place_target_mm must contain three finite numbers.")

    if (
        payload["destination_assumed"]
        or payload["source_empty_assumed"]
        or payload["arm_safe_for_locomotion_assumed"]
    ) and not payload["cargo_motion_started"]:
        raise RuntimeError(
            "cargo assumed completion fields require cargo_motion_started=true."
        )
    if payload["destination_assumed"]:
        if payload["state_basis"] != CARGO_STATE_BASIS:
            raise RuntimeError(
                "committed cargo destination requires state_basis='timed_assumption'."
            )
        if payload["gripper_state_assumed"] != "empty":
            raise RuntimeError(
                "committed cargo destination requires gripper_state_assumed=empty."
            )
        if payload["mode"] == "slot_to_place" and not payload["source_empty_assumed"]:
            raise RuntimeError(
                "committed slot_to_place destination requires source_empty_assumed=true."
            )
        if payload["mode"] == "external_to_slot" and payload["source_empty_assumed"]:
            raise RuntimeError(
                "committed external_to_slot destination requires source_empty_assumed=false."
            )
        if require_vacated_place_target and vacated is None:
            raise RuntimeError(
                "committed State06 external_to_slot destination requires "
                "vacated_place_target_mm."
            )
    if payload["source_empty_assumed"] and not payload["destination_assumed"]:
        raise RuntimeError(
            "source_empty_assumed=true requires destination_assumed=true."
        )
    if payload["arm_safe_for_locomotion_assumed"] and not payload["destination_assumed"]:
        raise RuntimeError(
            "arm_safe_for_locomotion_assumed=true requires destination_assumed=true."
        )
    if payload["status"] == "success":
        if payload["gripper_state_assumed"] != "empty":
            raise RuntimeError(
                "successful cargo task must finish with gripper_state_assumed=empty."
            )
        if not payload["destination_assumed"]:
            raise RuntimeError(
                "successful cargo task requires destination_assumed=true."
            )
        state06_unsafe_handoff = (
            require_vacated_place_target
            and payload["mode"] == "external_to_slot"
            and payload["slot"] == "B"
            and payload["destination"] == "back_slot_b"
        )
        if state06_unsafe_handoff:
            if payload["arm_safe_for_locomotion_assumed"]:
                raise RuntimeError(
                    "successful State06 external_to_slot handoff requires "
                    "arm_safe_for_locomotion_assumed=false."
                )
        elif not payload["arm_safe_for_locomotion_assumed"]:
            raise RuntimeError(
                "successful cargo task requires "
                "arm_safe_for_locomotion_assumed=true."
            )
        if not payload["cargo_motion_started"]:
            raise RuntimeError(
                "successful cargo task requires cargo_motion_started=true."
            )
        if payload["mode"] == "external_to_slot":
            if payload["source_empty_assumed"]:
                raise RuntimeError(
                    "external_to_slot source_empty_assumed must remain false."
                )
            if require_vacated_place_target and vacated is None:
                raise RuntimeError(
                    "external_to_slot success requested a vacated target but did not return it."
                )
        elif not payload["source_empty_assumed"]:
            raise RuntimeError(
                "slot_to_place success requires source_empty_assumed=true."
            )


def write_status(status: str, **fields: Any) -> None:
    if RESULT_PATH is None:
        return
    with STATUS_WRITE_LOCK:
        if CARGO_STATUS_CONTEXT is not None:
            effective_status = status
            if CARGO_SUBTASK_ACTIVE and status == "success":
                effective_status = "running"
            message = fields.get("message")
            payload = CARGO_STATUS_CONTEXT.payload(effective_status, message)
        else:
            payload = {"status": status, "time_s": time.time(), **fields}
        temporary = RESULT_PATH.with_suffix(RESULT_PATH.suffix + ".tmp")
        temporary.write_text(json.dumps(payload, separators=(",", ":")), encoding="utf-8")
        temporary.replace(RESULT_PATH)


def load_config(path: Path) -> dict[str, Any]:
    try:
        config = json.loads(path.read_text(encoding="utf-8"))
    except OSError as exc:
        raise RuntimeError(f"Could not read grasp config: {path}: {exc}") from exc
    except json.JSONDecodeError as exc:
        raise RuntimeError(f"Invalid JSON grasp config: {path}: {exc}") from exc
    if not isinstance(config, dict):
        raise RuntimeError("Grasp config root must be a JSON object.")
    return config


class CargoConfigError(RuntimeError):
    pass


def _cargo_exact_keys(
    mapping: dict[str, Any],
    expected: set[str],
    source: str,
    optional: set[str] | None = None,
) -> None:
    optional = optional or set()
    missing = sorted(expected - set(mapping))
    extra = sorted(set(mapping) - expected - optional)
    if missing or extra:
        raise CargoConfigError(
            f"{source} fields are invalid: missing={missing}, extra={extra}."
        )


def _cargo_number(
    mapping: dict[str, Any],
    key: str,
    *,
    minimum: float | None = None,
    maximum: float | None = None,
    strictly_positive: bool = False,
) -> float:
    value = mapping.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise CargoConfigError(f"cargo config field '{key}' must be a number.")
    value = float(value)
    if not math.isfinite(value):
        raise CargoConfigError(f"cargo config field '{key}' must be finite.")
    if strictly_positive and value <= 0.0:
        raise CargoConfigError(f"cargo config field '{key}' must be positive.")
    if minimum is not None and value < minimum:
        raise CargoConfigError(f"cargo config field '{key}' must be >= {minimum}.")
    if maximum is not None and value > maximum:
        raise CargoConfigError(f"cargo config field '{key}' must be <= {maximum}.")
    return value


def _cargo_int(
    mapping: dict[str, Any],
    key: str,
    *,
    minimum: int = 1,
) -> int:
    value = mapping.get(key)
    if isinstance(value, bool) or not isinstance(value, int):
        raise CargoConfigError(f"cargo config field '{key}' must be an integer.")
    if value < minimum:
        raise CargoConfigError(
            f"cargo config field '{key}' must be an integer >= {minimum}."
        )
    return value


def _cargo_vector(mapping: dict[str, Any], key: str, length: int) -> list[float]:
    value = mapping.get(key)
    if not isinstance(value, list) or len(value) != length:
        raise CargoConfigError(
            f"cargo config field '{key}' must contain {length} finite numbers."
        )
    if any(isinstance(item, bool) or not isinstance(item, (int, float)) for item in value):
        raise CargoConfigError(
            f"cargo config field '{key}' must contain {length} finite numbers."
        )
    result = [float(item) for item in value]
    if not all(math.isfinite(item) for item in result):
        raise CargoConfigError(f"cargo config field '{key}' contains a non-finite value.")
    return result


def _cargo_object(
    mapping: dict[str, Any],
    key: str,
    expected: set[str],
    source: str,
) -> dict[str, Any]:
    value = mapping.get(key)
    if not isinstance(value, dict):
        raise CargoConfigError(f"{source} must be an object.")
    _cargo_exact_keys(value, expected, source)
    return value


def validate_cargo_config(raw: dict[str, Any]) -> dict[str, Any]:
    if not isinstance(raw, dict):
        raise CargoConfigError("Cargo config root must be a JSON object.")
    config = copy.deepcopy(raw)
    if config.get("schema") != CARGO_CONFIG_SCHEMA:
        raise CargoConfigError(
            f"cargo config schema must be {CARGO_CONFIG_SCHEMA!r}."
        )
    if not isinstance(config.get("enabled"), bool):
        raise CargoConfigError("cargo config enabled must be boolean.")
    _cargo_exact_keys(
        config,
        {
            "schema",
            "enabled",
            "coordinate_frame",
            "heartbeat_interval_s",
            "retries",
            "global",
            "slots",
            "state06",
            "state08",
            "platforms",
            "motion",
        },
        "cargo config",
        optional={"_safety_note"},
    )
    if config["coordinate_frame"] != "dog_logical":
        raise CargoConfigError(
            "cargo config coordinate_frame must be 'dog_logical'."
        )

    global_config = _cargo_object(
        config,
        "global",
        {
            "slot_clearance_target_mm",
            "destination_clearance_target_mm",
            "stow_pose_deg",
        },
        "cargo global",
    )
    stow_pose = _cargo_object(
        global_config,
        "stow_pose_deg",
        {"base", "shoulder", "elbow", "speed", "acc"},
        "cargo global.stow_pose_deg",
    )
    slots = config.get("slots")
    if not isinstance(slots, dict) or set(slots) != CARGO_SLOTS:
        raise CargoConfigError("cargo config slots must contain exactly A and B.")
    for slot_name in sorted(CARGO_SLOTS):
        slot = slots[slot_name]
        if not isinstance(slot, dict):
            raise CargoConfigError(f"cargo slot {slot_name} must be an object.")
        _cargo_exact_keys(
            slot,
            {
                "pre_pick_target_mm",
                "pick_target_mm",
                "lift_target_mm",
                "pre_place_target_mm",
                "place_target_mm",
                "retreat_target_mm",
                "pickup_open_hand_rad",
            },
            f"cargo slot {slot_name}",
        )

    state06 = _cargo_object(
        config,
        "state06",
        {
            "fallback_place_target_mm",
            "vacated_target_height_compensation_mm",
            "slot_action_settle_s",
            "slot_precision_settle_s",
            "platform_release_settle_s",
            "post_release_vertical_lift_mm",
        },
        "cargo state06",
    )
    state08 = _cargo_object(
        config,
        "state08",
        {
            "platform_release_hand_rad",
            "platform_release_settle_s",
            "post_release_vertical_lift_mm",
            "post_release_lift_settle_s",
        },
        "cargo state08",
    )
    platforms = config.get("platforms")
    if not isinstance(platforms, dict) or set(platforms) != {"1", "2"}:
        raise CargoConfigError("cargo platforms must contain exactly string keys '1' and '2'.")
    for platform_id in ("1", "2"):
        platform = platforms[platform_id]
        if not isinstance(platform, dict):
            raise CargoConfigError(f"cargo platform {platform_id} must be an object.")
        _cargo_exact_keys(
            platform,
            {"target_mm", "tool_angle_rad"},
            f"cargo platform {platform_id}",
        )

    motion = _cargo_object(
        config,
        "motion",
        {
            "speed",
            "empty_hand_rad",
            "waypoint_settle_s",
            "grip_settle_s",
            "place_target_settle_s",
            "stow_settle_s",
            "pickup_hand_rad",
        },
        "cargo motion",
    )

    if not config["enabled"]:
        raise CargoConfigError(
            "Cargo storage is disabled. Complete every null physical calibration and set enabled=true."
        )

    config["heartbeat_interval_s"] = _cargo_number(
        config, "heartbeat_interval_s", strictly_positive=True
    )
    config["retries"] = _cargo_int(config, "retries", minimum=1)
    if config["retries"] != 1:
        raise CargoConfigError(
            "cargo retries must be exactly 1; retry execution is owned by the C++ supervisor."
        )
    for key in (
        "slot_clearance_target_mm",
        "destination_clearance_target_mm",
    ):
        global_config[key] = _cargo_vector(global_config, key, 3)
    for key in ("base", "shoulder", "elbow"):
        stow_pose[key] = _cargo_number(
            stow_pose,
            key,
            minimum=-360.0,
            maximum=360.0,
        )
    for key in ("speed", "acc"):
        stow_pose[key] = _cargo_int(stow_pose, key)
    route_keys = (
        "pre_pick_target_mm",
        "pick_target_mm",
        "lift_target_mm",
        "pre_place_target_mm",
        "place_target_mm",
        "retreat_target_mm",
    )
    for slot_name in sorted(CARGO_SLOTS):
        slot = slots[slot_name]
        for key in route_keys:
            slot[key] = _cargo_vector(slot, key, 3)
        slot["pickup_open_hand_rad"] = _cargo_number(
            slot,
            "pickup_open_hand_rad",
            minimum=0.0,
            maximum=math.pi,
        )

    state06["fallback_place_target_mm"] = _cargo_vector(
        state06, "fallback_place_target_mm", 3
    )
    state06["vacated_target_height_compensation_mm"] = _cargo_number(
        state06, "vacated_target_height_compensation_mm"
    )
    state06["slot_action_settle_s"] = _cargo_number(
        state06,
        "slot_action_settle_s",
        strictly_positive=True,
    )
    state06["slot_precision_settle_s"] = _cargo_number(
        state06,
        "slot_precision_settle_s",
        strictly_positive=True,
    )
    state06["platform_release_settle_s"] = _cargo_number(
        state06,
        "platform_release_settle_s",
        strictly_positive=True,
    )
    state06["post_release_vertical_lift_mm"] = _cargo_number(
        state06,
        "post_release_vertical_lift_mm",
        strictly_positive=True,
    )
    state08["platform_release_hand_rad"] = _cargo_number(
        state08,
        "platform_release_hand_rad",
        minimum=0.0,
        maximum=math.pi,
    )
    state08["platform_release_settle_s"] = _cargo_number(
        state08,
        "platform_release_settle_s",
        strictly_positive=True,
    )
    state08["post_release_vertical_lift_mm"] = _cargo_number(
        state08,
        "post_release_vertical_lift_mm",
        strictly_positive=True,
    )
    state08["post_release_lift_settle_s"] = _cargo_number(
        state08,
        "post_release_lift_settle_s",
        strictly_positive=True,
    )
    for platform_id in ("1", "2"):
        platform = platforms[platform_id]
        platform["target_mm"] = _cargo_vector(platform, "target_mm", 3)
        platform["tool_angle_rad"] = _cargo_number(
            platform,
            "tool_angle_rad",
            minimum=-math.pi,
            maximum=math.pi,
        )

    motion["speed"] = _cargo_number(motion, "speed", strictly_positive=True)
    motion["waypoint_settle_s"] = _cargo_number(
        motion, "waypoint_settle_s", minimum=0.0
    )
    motion["grip_settle_s"] = _cargo_number(motion, "grip_settle_s", minimum=0.0)
    motion["place_target_settle_s"] = _cargo_number(
        motion, "place_target_settle_s", minimum=0.0
    )
    motion["stow_settle_s"] = _cargo_number(
        motion, "stow_settle_s", minimum=0.0
    )
    motion["empty_hand_rad"] = _cargo_number(
        motion, "empty_hand_rad", minimum=0.0, maximum=math.pi
    )
    motion["pickup_hand_rad"] = _cargo_number(
        motion, "pickup_hand_rad", minimum=0.0, maximum=math.pi
    )
    return config


def load_cargo_config(path: Path) -> dict[str, Any]:
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except OSError as exc:
        raise CargoConfigError(f"Could not read cargo config: {path}: {exc}") from exc
    except json.JSONDecodeError as exc:
        raise CargoConfigError(f"Invalid JSON cargo config: {path}: {exc}") from exc
    return validate_cargo_config(raw)


def section(config: dict[str, Any], name: str) -> dict[str, Any]:
    value = config.get(name)
    if not isinstance(value, dict):
        raise RuntimeError(f"Config field '{name}' must be a JSON object.")
    return value


def validate_marker_id(value: Any, source: str) -> int:
    try:
        marker_id = int(value)
    except (TypeError, ValueError) as exc:
        raise RuntimeError(f"{source} must be an integer marker id in range 1..4.") from exc
    if marker_id < 1 or marker_id > 4:
        raise RuntimeError(f"{source}={marker_id} is outside the allowed range 1..4.")
    return marker_id


def validate_candidate_ids(value: Any, source: str) -> list[int]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise RuntimeError(f"{source} must contain exactly two marker ids.")
    ids = [validate_marker_id(item, f"{source}[{index}]") for index, item in enumerate(value)]
    if ids[0] == ids[1]:
        raise RuntimeError(f"{source} must contain two different marker ids.")
    return ids


def parse_candidate_ids_csv(value: str, source: str) -> list[int]:
    parts = [part.strip() for part in value.split(",")]
    return validate_candidate_ids(parts, source)


def configure_marker_ids(config: dict[str, Any], marker_id_override: int | None = None) -> None:
    marker = section(config, "marker")
    if marker.get("_marker_ids_configured") and marker_id_override is None:
        return

    marker.pop("_locked_id", None)
    marker.pop("_cargo_any_marker", None)
    if marker_id_override is not None:
        marker_id = validate_marker_id(marker_id_override, "CLI --marker-id")
        marker["id"] = marker_id
        marker["candidate_ids"] = [marker_id]
        marker["_locked_id"] = marker_id
        marker["_marker_id_source"] = "CLI --marker-id"
        marker["_marker_ids_configured"] = True
        print(f"[config] CLI --marker-id override: {marker_id}", flush=True)
        return

    env_value = os.getenv("RUIKANG_COMPETITION_MARKER_IDS", "").strip()
    if env_value:
        ids = parse_candidate_ids_csv(env_value, "RUIKANG_COMPETITION_MARKER_IDS")
        marker["id"] = ids[0]
        marker["candidate_ids"] = ids
        marker["_marker_id_source"] = "RUIKANG_COMPETITION_MARKER_IDS"
        marker["_marker_ids_configured"] = True
        print(f"[config] competition marker ids from env: {ids}", flush=True)
        return

    if "candidate_ids" in marker:
        ids = validate_candidate_ids(marker["candidate_ids"], "marker.candidate_ids")
        marker["id"] = ids[0]
        marker["candidate_ids"] = ids
        marker["_marker_id_source"] = "marker.candidate_ids"
        marker["_marker_ids_configured"] = True
        print(f"[config] competition marker ids from JSON marker.candidate_ids: {ids}", flush=True)
        return

    marker_id = validate_marker_id(marker.get("id"), "marker.id")
    marker["id"] = marker_id
    marker["candidate_ids"] = [marker_id]
    marker["_marker_id_source"] = "marker.id"
    marker["_marker_ids_configured"] = True
    print(f"[config] legacy marker id from JSON marker.id: {marker_id}", flush=True)


def configure_cargo_marker_ids(config: dict[str, Any]) -> None:
    """Select any supported cargo marker without consulting identity config."""
    marker = section(config, "marker")
    if (
        marker.get("_cargo_any_marker")
        and marker.get("_marker_ids_configured")
        and marker.get("_locked_id") is None
    ):
        return
    marker.pop("_locked_id", None)
    marker["id"] = CARGO_MARKER_IDS[0]
    marker["candidate_ids"] = list(CARGO_MARKER_IDS)
    marker["_marker_id_source"] = "cargo any-marker localization"
    marker["_marker_ids_configured"] = True
    marker["_cargo_any_marker"] = True
    print(
        "[config][cargo] marker identity disabled; accepting any cargo ArUcoTag",
        flush=True,
    )


def active_marker_ids(config: dict[str, Any]) -> list[int]:
    marker = section(config, "marker")
    locked_id = marker.get("_locked_id")
    if locked_id is not None:
        return [validate_marker_id(locked_id, "locked marker id")]
    return [validate_marker_id(value, "active marker id") for value in marker["candidate_ids"]]


def marker_label(config: dict[str, Any]) -> str:
    if bool(section(config, "marker").get("_cargo_any_marker")):
        return "any cargo marker"
    ids = active_marker_ids(config)
    return f"target id {ids[0]}" if len(ids) == 1 else f"candidate ids {ids}"


def lock_observed_marker_id(config: dict[str, Any], observation: MarkerObservation, source: str) -> None:
    if observation.transform_c_marker is None or observation.marker_id is None:
        return
    marker = section(config, "marker")
    marker_id = validate_marker_id(observation.marker_id, "observed marker id")
    locked_id = marker.get("_locked_id")
    if locked_id is not None:
        if int(locked_id) != marker_id:
            raise RuntimeError(
                f"{source} observed marker_id={marker_id}, but marker_id={int(locked_id)} is already locked."
            )
        return
    marker["_locked_id"] = marker_id
    marker["id"] = marker_id
    if bool(marker.get("_cargo_any_marker")):
        print(f"[marker][cargo] locked localization target from {source}", flush=True)
    else:
        print(f"[marker] locked marker_id={marker_id} from {source}", flush=True)


def vec(config: dict[str, Any], key: str, length: int) -> np.ndarray:
    value = config.get(key)
    if not isinstance(value, list) or len(value) != length:
        raise RuntimeError(f"Config field '{key}' must contain {length} numbers.")
    result = np.asarray(value, dtype=np.float64)
    if not np.all(np.isfinite(result)):
        raise RuntimeError(f"Config field '{key}' contains a non-finite value.")
    return result


def optional_vec(
    config: dict[str, Any],
    key: str,
    length: int,
    default: Any = None,
) -> np.ndarray:
    if key not in config:
        if default is None:
            return np.zeros(length, dtype=np.float64)
        result = np.asarray(default, dtype=np.float64)
        if result.shape != (length,):
            raise RuntimeError(f"Default for '{key}' must contain {length} numbers.")
        if not np.all(np.isfinite(result)):
            raise RuntimeError(f"Default for '{key}' contains a non-finite value.")
        return result
    return vec(config, key, length)


def target_offset(target_config: dict[str, Any], primary_key: str) -> np.ndarray:
    if primary_key in target_config:
        return vec(target_config, primary_key, 3)
    return vec(target_config, "offset_b_mm", 3)


def plan_place_side_offset(target_config: dict[str, Any], side: str) -> np.ndarray:
    if side == "left":
        return optional_vec(target_config, "place_offset_left_b_mm", 3)
    if side == "right":
        return optional_vec(target_config, "place_offset_right_b_mm", 3)
    raise RuntimeError(f"Unsupported plan_place ROI side: {side}")


def resolve_device(
    configured: str,
    primary_patterns: list[str],
    fallback_patterns: list[str],
    label: str,
) -> str:
    if configured:
        if not Path(configured).exists():
            raise RuntimeError(f"Configured {label} device does not exist: {configured}")
        print(f"[device] using configured {label}: {configured}", flush=True)
        return configured

    candidates = sorted({path for pattern in primary_patterns for path in glob.glob(pattern)})
    if not candidates:
        candidates = sorted({path for pattern in fallback_patterns for path in glob.glob(pattern)})
    listing = ", ".join(candidates) if candidates else "<none>"
    print(f"[device] auto-discovered {label} candidates: {listing}", flush=True)
    if len(candidates) != 1:
        raise RuntimeError(
            f"Expected exactly one {label} device, found {len(candidates)}: {listing}. "
            f"Set {label}_device in aruco_grasp_params.json."
        )
    return candidates[0]


class RoArmSerial:
    def __init__(self, port: str, baudrate: int) -> None:
        self._port = port
        self._baudrate = baudrate
        self._serial: serial.Serial | None = None
        self._rx_buffer = bytearray()

    def __enter__(self) -> "RoArmSerial":
        if serial is None:
            raise RuntimeError("pyserial is not installed. Run: python3 -m pip install pyserial")
        connection = serial.Serial()
        connection.port = self._port
        connection.baudrate = self._baudrate
        connection.timeout = 0.05
        connection.write_timeout = 1.0
        connection.dtr = False
        connection.rts = False
        connection.open()
        connection.reset_input_buffer()
        connection.reset_output_buffer()
        self._serial = connection
        print(f"[serial] connected: {self._port} @ {self._baudrate}", flush=True)
        return self

    def __exit__(self, _exc_type: Any, _exc: Any, _traceback: Any) -> None:
        if self._serial is not None and self._serial.is_open:
            self._serial.close()
            print("[serial] closed", flush=True)

    def send(self, payload: dict[str, Any]) -> None:
        if self._serial is None:
            raise RuntimeError("Serial port is not open.")
        if (
            CARGO_STATUS_CONTEXT is not None
            and CARGO_SUBTASK_ACTIVE
            and payload.get("T") != 105
        ):
            _mark_cargo_motion_started()
        line = json.dumps(payload, separators=(",", ":")) + "\n"
        print(f"[serial] -> {line.strip()}", flush=True)
        self._serial.write(line.encode("ascii"))
        self._serial.flush()

    def read_lines(self, timeout_s: float) -> list[str]:
        if self._serial is None:
            raise RuntimeError("Serial port is not open.")
        deadline = time.monotonic() + max(0.0, timeout_s)
        while time.monotonic() < deadline:
            check_stop()
            waiting = self._serial.in_waiting
            chunk = self._serial.read(waiting or 1)
            if chunk:
                self._rx_buffer.extend(chunk)
            else:
                time.sleep(0.01)

        lines: list[str] = []
        while b"\n" in self._rx_buffer:
            raw_line, _, remainder = self._rx_buffer.partition(b"\n")
            self._rx_buffer = bytearray(remainder)
            line = raw_line.decode("utf-8", errors="replace").strip()
            if line:
                print(f"[serial] <- {line}", flush=True)
                lines.append(line)
        return lines


def parse_json_line(line: str) -> dict[str, Any] | None:
    start = line.find("{")
    end = line.rfind("}")
    if start < 0 or end <= start:
        return None
    try:
        payload = json.loads(line[start : end + 1])
    except json.JSONDecodeError:
        return None
    return payload if isinstance(payload, dict) else None


def read_feedback(
    robot: RoArmSerial,
    timeout_s: float,
    retries: int,
) -> tuple[float, float, float, float | None]:
    last_lines: list[str] = []
    for _attempt in range(max(1, retries)):
        robot.send({"T": 105})
        for line in robot.read_lines(timeout_s):
            last_lines.append(line)
            last_lines = last_lines[-5:]
            payload = parse_json_line(line)
            if payload is None or int(payload.get("T", -1)) != 1051:
                continue
            if all(name in payload for name in ("b", "s", "e")):
                hand = float(payload["t"]) if "t" in payload else None
                return float(payload["b"]), float(payload["s"]), float(payload["e"]), hand
    suffix = ""
    if last_lines:
        suffix = " Last serial lines: " + " | ".join(last_lines)
    raise RuntimeError(
        "Could not read T=1051 feedback containing b/s/e from RoArm serial "
        f"(timeout_s={timeout_s}, retries={retries}).{suffix}"
    )


def rotation_x(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=np.float64)


def rotation_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=np.float64)


def rotation_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=np.float64)


def normalize_degrees(value: float) -> float:
    if not math.isfinite(float(value)):
        raise RuntimeError("Angle must be finite.")
    normalized = (float(value) + 180.0) % 360.0 - 180.0
    if normalized <= -180.0 + 1e-9:
        normalized += 360.0
    return normalized


def arm_mount_base_yaw_deg(config: Optional[dict[str, Any]]) -> float:
    if config is None:
        return 0.0
    raw = config.get("arm_mount", {})
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise RuntimeError("Config field 'arm_mount' must be a JSON object.")
    value = float(raw.get("base_yaw_deg", 0.0))
    if not math.isfinite(value):
        raise RuntimeError("arm_mount.base_yaw_deg must be finite.")
    return value


def rotate_point_z_mm(point: np.ndarray, angle_deg: float) -> np.ndarray:
    value = np.asarray(point, dtype=np.float64)
    if value.shape != (3,):
        raise RuntimeError("Point rotation expects exactly three coordinates.")
    return rotation_z(math.radians(float(angle_deg))) @ value


def logical_to_arm_point(config: Optional[dict[str, Any]], point: np.ndarray) -> np.ndarray:
    return rotate_point_z_mm(point, -arm_mount_base_yaw_deg(config))


def arm_to_logical_point(config: Optional[dict[str, Any]], point: np.ndarray) -> np.ndarray:
    return rotate_point_z_mm(point, arm_mount_base_yaw_deg(config))


def logical_to_arm_base_deg(config: Optional[dict[str, Any]], base_deg: float) -> float:
    return normalize_degrees(float(base_deg) - arm_mount_base_yaw_deg(config))


def arm_to_logical_base_deg(config: Optional[dict[str, Any]], base_deg: float) -> float:
    return normalize_degrees(float(base_deg) + arm_mount_base_yaw_deg(config))


def transform(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    output = np.eye(4, dtype=np.float64)
    output[:3, :3] = rotation
    output[:3, 3] = np.asarray(translation, dtype=np.float64).reshape(3)
    return output


def measured_camera_transform(config: dict[str, Any]) -> np.ndarray:
    mount = section(config, "camera_mount")
    base_rotation = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], dtype=np.float64)
    correction = (
        rotation_z(math.radians(float(mount["roll_correction_deg"])))
        @ rotation_y(math.radians(float(mount["yaw_correction_deg"])))
        @ rotation_x(math.radians(float(mount["pitch_correction_deg"])))
    )
    return transform(base_rotation @ correction, vec(mount, "offset_e_mm", 3))


def forearm_mount_pose(base: float, shoulder: float, elbow: float) -> np.ndarray:
    l2a_mm = 236.82
    l2b_mm = 30.0
    l2_mm = math.hypot(l2a_mm, l2b_mm)
    t2_rad = math.atan2(l2b_mm, l2a_mm)
    radius = l2_mm * math.cos((math.pi / 2.0) - (shoulder + t2_rad))
    z_mm = l2_mm * math.sin((math.pi / 2.0) - (shoulder + t2_rad))
    elbow_position = rotation_z(base) @ np.array([radius, 0.0, z_mm], dtype=np.float64)
    return transform(rotation_z(base) @ rotation_y(shoulder + elbow), elbow_position)


def marker_in_base(
    feedback: tuple[float, float, float, float | None],
    t_e_c: np.ndarray,
    t_c_marker: np.ndarray,
) -> np.ndarray:
    base, shoulder, elbow, _hand = feedback
    return (forearm_mount_pose(base, shoulder, elbow) @ t_e_c @ t_c_marker)[:3, 3]


def make_detector(dictionary_name: str) -> Any:
    if not hasattr(cv2, "aruco"):
        raise RuntimeError(
            "This Python OpenCV build has no cv2.aruco module. "
            "Install opencv-contrib-python instead of opencv-python."
        )
    if not hasattr(cv2.aruco, dictionary_name):
        raise RuntimeError(f"Unsupported ArUco dictionary: {dictionary_name}")
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        return detector.detectMarkers
    parameters = cv2.aruco.DetectorParameters_create()
    return lambda image: cv2.aruco.detectMarkers(image, dictionary, parameters=parameters)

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
            print(f"[camera] control {name} is not supported by this OpenCV build", flush=True)
            continue
        value = float(controls[name])
        ok = cap.set(prop_id, value)
        actual = cap.get(prop_id)
        print(
            f"[camera] control {name} requested={value} actual={actual} ok={ok}",
            flush=True,
        )


def open_camera(
    device: str,
    width: int,
    height: int,
    fps: int,
    fourcc: str,
    buffer_size: int,
    camera_config: dict[str, Any] | None = None,
) -> LatestFrameCamera:
    if fps <= 0:
        raise RuntimeError("camera.fps must be positive.")
    if buffer_size <= 0:
        raise RuntimeError("camera.buffer_size must be positive.")
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        cap = cv2.VideoCapture(device)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open arm camera: {device}")
    if len(fourcc) != 4:
        cap.release()
        raise RuntimeError("camera.fourcc must contain exactly four characters.")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, buffer_size)
    if camera_config is not None:
        apply_camera_controls(cap, camera_config)
    ok, frame = cap.read()
    if not ok or frame is None:
        cap.release()
        raise RuntimeError(f"Could not read a frame from arm camera: {device}")
    actual_height, actual_width = frame.shape[:2]
    if actual_width != width or actual_height != height:
        cap.release()
        raise RuntimeError(
            f"Arm camera resolution is {actual_width}x{actual_height}; "
            f"calibration requires {width}x{height}."
        )
    actual_fps = cap.get(cv2.CAP_PROP_FPS)
    actual_fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    actual_fourcc_text = "".join(chr((actual_fourcc >> (8 * index)) & 0xFF) for index in range(4))
    print(
        "[camera] opened low-latency stream: "
        f"{actual_width}x{actual_height} @ {actual_fps:.1f} FPS, "
        f"FOURCC={actual_fourcc_text!r}, requested buffer={buffer_size}",
        flush=True,
    )
    return LatestFrameCamera(cap, frame)


def draw_status(
    frame: Any,
    lines: list[str],
    color: tuple[int, int, int] = (0, 255, 0),
) -> None:
    y = 30
    for line in lines:
        cv2.putText(
            frame,
            line,
            (16, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.68,
            color,
            2,
            cv2.LINE_AA,
        )
        y += 28


def show_preview(config: dict[str, Any], frame: Any, window_name: str) -> None:
    preview = section(config, "preview")
    if not bool(preview["enabled"]):
        return
    if os.name != "nt" and not (
        os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
    ):
        raise RuntimeError(
            "Arm-camera preview is enabled, but no graphical display is available. "
            "Start from a desktop session or SSH with X11 forwarding, "
            "or set preview.enabled=false."
        )
    try:
        cv2.imshow(window_name, frame)
        key = cv2.waitKey(max(1, int(preview["wait_key_ms"]))) & 0xFF
    except cv2.error as exc:
        raise RuntimeError(
            "Could not open the arm-camera preview window. "
            "Use a desktop session or SSH X11 forwarding, or set preview.enabled=false."
        ) from exc
    if key in (ord("q"), 27):
        raise RuntimeError("Arm-camera preview was cancelled by the user.")


def show_startup_preview(
    cap: cv2.VideoCapture,
    detector: Any,
    config: dict[str, Any],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    phase: str,
) -> None:
    marker = section(config, "marker")
    observation = detect_marker(
        cap,
        detector,
        active_marker_ids(config),
        float(marker["length_mm"]),
        camera_matrix,
        distortion,
    )
    lock_observed_marker_id(config, observation, f"startup preview {phase}")
    frame = observation.frame
    if observation.ids is not None and len(observation.ids) > 0:
        cv2.aruco.drawDetectedMarkers(frame, observation.corners_list, observation.ids)
    frame_center_x = frame.shape[1] * 0.5
    cv2.line(
        frame,
        (int(frame_center_x), 0),
        (int(frame_center_x), frame.shape[0]),
        (255, 255, 0),
        1,
    )
    detected = observation.transform_c_marker is not None
    draw_status(
        frame,
        [
            f"phase: {phase}",
            f"{marker_label(config)}: " + ("detected" if detected else "not detected"),
        ],
    )
    show_preview(config, frame, "ArUco startup scan")


def detect_marker(
    cap: cv2.VideoCapture,
    detector: Any,
    marker_ids: int | list[int] | tuple[int, ...],
    marker_length_mm: float,
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
) -> MarkerObservation:
    if isinstance(marker_ids, int):
        ordered_marker_ids = [validate_marker_id(marker_ids, "marker id")]
    else:
        ordered_marker_ids = [
            validate_marker_id(marker_id, f"marker_ids[{index}]")
            for index, marker_id in enumerate(marker_ids)
        ]
    if not ordered_marker_ids:
        raise RuntimeError("No marker ids configured for detection.")

    ok, frame = cap.read()
    if not ok or frame is None:
        raise RuntimeError("Failed to read arm camera frame.")
    corners_list, ids, _rejected = detector(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
    if ids is None:
        return MarkerObservation(frame=frame, corners_list=corners_list, ids=ids)
    detections = list(zip(corners_list, ids.flatten()))
    ordered_detections: list[tuple[int, Any]] = []
    if tuple(ordered_marker_ids) == CARGO_MARKER_IDS:
        frame_center_x = float(frame.shape[1]) / 2.0
        frame_center_y = float(frame.shape[0]) / 2.0
        centered: list[tuple[float, int, Any]] = []
        for corners, detected_id in detections:
            marker_id = int(detected_id)
            if marker_id not in CARGO_MARKER_IDS:
                continue
            points = np.asarray(corners, dtype=np.float64).reshape(4, 2)
            center_x = float(points[:, 0].mean())
            center_y = float(points[:, 1].mean())
            distance_squared = (
                (center_x - frame_center_x) ** 2
                + (center_y - frame_center_y) ** 2
            )
            centered.append((distance_squared, marker_id, corners))
        centered.sort(key=lambda item: (item[0], item[1]))
        ordered_detections = [
            (marker_id, corners) for _distance, marker_id, corners in centered
        ]
    else:
        for marker_id in ordered_marker_ids:
            for corners, detected_id in detections:
                if int(detected_id) == marker_id:
                    ordered_detections.append((marker_id, corners))
                    break

    for marker_id, matching_corners in ordered_detections:
        half = marker_length_mm / 2.0
        object_points = np.array(
            [[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]],
            dtype=np.float64,
        )
        image_points = np.asarray(matching_corners, dtype=np.float64).reshape(4, 2)
        solved, rvec, tvec = cv2.solvePnP(
            object_points,
            image_points,
            camera_matrix,
            distortion,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )
        if not solved:
            solved, rvec, tvec = cv2.solvePnP(
                object_points,
                image_points,
                camera_matrix,
                distortion,
                flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not solved:
            return MarkerObservation(frame=frame, corners_list=corners_list, ids=ids)
        rotation, _jacobian = cv2.Rodrigues(rvec)
        return MarkerObservation(
            frame=frame,
            corners_list=corners_list,
            ids=ids,
            marker_id=marker_id,
            transform_c_marker=transform(rotation, tvec),
            center_x=float(image_points[:, 0].mean()),
            center_y=float(image_points[:, 1].mean()),
            marker_corners=image_points,
            rvec=rvec,
            tvec=tvec,
        )
    return MarkerObservation(frame=frame, corners_list=corners_list, ids=ids)


def scan_command(scan: dict[str, Any], direction: int) -> dict[str, Any]:
    effective_direction = -direction if bool(scan["invert_base"]) else direction
    command = 0 if direction == 0 else (1 if effective_direction > 0 else 2)
    return {"T": 123, "m": 0, "axis": 1, "cmd": command, "spd": int(scan["base_speed"])}


def pose_command(
    motion: dict[str, Any],
    pose_key: str,
    hand_deg: float | None = None,
    base_deg: float | None = None,
    shoulder_deg: float | None = None,
    elbow_deg: float | None = None,
    speed: float | None = None,
    acc: float | None = None,
) -> dict[str, Any]:
    pose = section(motion, pose_key)
    return {
        "T": 122,
        "b": float(pose["base"] if base_deg is None else base_deg),
        "s": float(pose["shoulder"] if shoulder_deg is None else shoulder_deg),
        "e": float(pose["elbow"] if elbow_deg is None else elbow_deg),
        "h": float(pose["hand"] if hand_deg is None else hand_deg),
        "spd": int(pose["speed"] if speed is None else speed),
        "acc": int(pose["acc"] if acc is None else acc),
    }


def initial_pose_command(
    motion: dict[str, Any],
    hand_deg: float | None = None,
    base_deg: float | None = None,
    shoulder_deg: float | None = None,
    elbow_deg: float | None = None,
    speed: float | None = None,
    acc: float | None = None,
) -> dict[str, Any]:
    return pose_command(
        motion,
        "initial_pose_deg",
        hand_deg,
        base_deg,
        shoulder_deg,
        elbow_deg,
        speed,
        acc,
    )


def mounted_initial_pose_command(
    config: dict[str, Any],
    motion: dict[str, Any],
    hand_deg: float | None = None,
    base_deg: float | None = None,
    shoulder_deg: float | None = None,
    elbow_deg: float | None = None,
    speed: float | None = None,
    acc: float | None = None,
) -> dict[str, Any]:
    pose = section(motion, "initial_pose_deg")
    logical_base_deg = float(pose["base"] if base_deg is None else base_deg)
    return initial_pose_command(
        motion,
        hand_deg,
        base_deg=logical_to_arm_base_deg(config, logical_base_deg),
        shoulder_deg=shoulder_deg,
        elbow_deg=elbow_deg,
        speed=speed,
        acc=acc,
    )


def home_pose_command(motion: dict[str, Any], hand_deg: float | None = None) -> dict[str, Any]:
    return pose_command(motion, "home_pose_deg", hand_deg)


def mounted_home_pose_command(
    config: dict[str, Any],
    motion: dict[str, Any],
    hand_deg: float | None = None,
) -> dict[str, Any]:
    pose = section(motion, "home_pose_deg")
    return pose_command(
        motion,
        "home_pose_deg",
        hand_deg,
        base_deg=logical_to_arm_base_deg(config, float(pose["base"])),
    )


def discard_pose_command(motion: dict[str, Any], hand_deg: float | None = None) -> dict[str, Any]:
    if "discard_pose_deg" not in motion:
        print(
            "[discard][warning] motion.discard_pose_deg missing; falling back to motion.home_pose_deg",
            flush=True,
        )
        return home_pose_command(motion, hand_deg)
    return pose_command(motion, "discard_pose_deg", hand_deg)


def mounted_discard_pose_command(
    config: dict[str, Any],
    motion: dict[str, Any],
    hand_deg: float | None = None,
) -> dict[str, Any]:
    if "discard_pose_deg" not in motion:
        print(
            "[discard][warning] motion.discard_pose_deg missing; falling back to motion.home_pose_deg",
            flush=True,
        )
        return mounted_home_pose_command(config, motion, hand_deg)
    pose = section(motion, "discard_pose_deg")
    return pose_command(
        motion,
        "discard_pose_deg",
        hand_deg,
        base_deg=logical_to_arm_base_deg(config, float(pose["base"])),
    )


def target_move_command(
    config: dict[str, Any],
    target_logical_mm: np.ndarray,
    hand_rad: float,
    speed: float,
    tool_angle_rad: float | None = None,
) -> dict[str, Any]:
    target_arm_mm = logical_to_arm_point(config, np.asarray(target_logical_mm, dtype=np.float64))
    tool_angle = float(hand_rad) if tool_angle_rad is None else float(tool_angle_rad)
    if not math.isfinite(tool_angle) or tool_angle < -math.pi or tool_angle > math.pi:
        raise RuntimeError("target tool angle must be finite and inside [-pi, pi].")
    return {
        "T": 104,
        "x": round(float(target_arm_mm[0]), 3),
        "y": round(float(target_arm_mm[1]), 3),
        "z": round(float(target_arm_mm[2]), 3),
        "t": round(tool_angle, 6),
        "spd": float(speed),
    }


def post_lift_delta_deg(motion: dict[str, Any], key: str) -> float | None:
    if key not in motion:
        return None
    delta_deg = float(motion[key])
    if not math.isfinite(delta_deg):
        raise RuntimeError(f"motion.{key} must be finite.")
    if abs(delta_deg) < 1e-9:
        return None
    return delta_deg


def post_elbow_lift_command(
    motion: dict[str, Any],
    feedback: tuple[float, float, float, float | None],
    hand_deg: float,
    delta_key: str,
    speed_key: str,
    acc_key: str,
) -> dict[str, Any] | None:
    delta_deg = post_lift_delta_deg(motion, delta_key)
    if delta_deg is None:
        return None

    initial_pose = section(motion, "initial_pose_deg")
    base_deg = math.degrees(feedback[0])
    shoulder_deg = math.degrees(feedback[1])
    elbow_deg = math.degrees(feedback[2])
    return initial_pose_command(
        motion,
        hand_deg,
        base_deg=base_deg,
        shoulder_deg=shoulder_deg,
        elbow_deg=elbow_deg + delta_deg,
        speed=float(motion.get(speed_key, initial_pose["speed"])),
        acc=float(motion.get(acc_key, initial_pose["acc"])),
    )


def post_grasp_lift_delta_deg(motion: dict[str, Any]) -> float | None:
    return post_lift_delta_deg(motion, "post_grasp_lift_elbow_delta_deg")


def post_grasp_lift_command(
    motion: dict[str, Any],
    feedback: tuple[float, float, float, float | None],
    hand_deg: float,
) -> dict[str, Any] | None:
    return post_elbow_lift_command(
        motion,
        feedback,
        hand_deg,
        "post_grasp_lift_elbow_delta_deg",
        "post_grasp_lift_speed",
        "post_grasp_lift_acc",
    )


def post_place_lift_delta_deg(motion: dict[str, Any]) -> float | None:
    return post_lift_delta_deg(motion, "post_place_lift_elbow_delta_deg")


def post_place_lift_command(
    motion: dict[str, Any],
    feedback: tuple[float, float, float, float | None],
    hand_deg: float,
) -> dict[str, Any] | None:
    return post_elbow_lift_command(
        motion,
        feedback,
        hand_deg,
        "post_place_lift_elbow_delta_deg",
        "post_place_lift_speed",
        "post_place_lift_acc",
    )


def place_target_for_base(base_target_deg: float | None) -> np.ndarray | None:
    if base_target_deg is None:
        return None
    normalized = float(base_target_deg) % 360.0
    if abs(normalized - 360.0) < 1e-3 or abs(normalized) < 1e-3:
        return np.asarray([300.0, 0.0, -100.0], dtype=np.float64)
    if abs(normalized - 180.0) < 1e-3:
        return np.asarray([-300.0, 0.0, -100.0], dtype=np.float64)
    return None


def black_ratio_for_roi(frame: Any, roi: tuple[int, int, int, int]) -> float:
    x1, y1, x2, y2 = roi
    patch = frame[y1:y2, x1:x2]
    if patch.size == 0:
        return 0.0
    gray = cv2.cvtColor(patch, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
    value = hsv[:, :, 2]
    saturation = hsv[:, :, 1]
    black_mask = (gray < 75) & (value < 95) & (saturation < 130)
    return float(np.count_nonzero(black_mask)) / float(black_mask.size)


def plan_safe_place_from_observation(
    config: dict[str, Any],
    observation: MarkerObservation,
    marker_length_mm: float,
    target_mm: np.ndarray,
) -> dict[str, Any]:
    if observation.transform_c_marker is None:
        raise RuntimeError("Cannot plan place target without a detected marker pose.")
    if observation.marker_corners is None:
        raise RuntimeError("Cannot plan place target without marker corners.")

    frame = observation.frame
    height, width = frame.shape[:2]
    marker_corners = np.asarray(observation.marker_corners, dtype=np.float64).reshape(4, 2)

    min_x = float(marker_corners[:, 0].min())
    max_x = float(marker_corners[:, 0].max())
    min_y = float(marker_corners[:, 1].min())
    max_y = float(marker_corners[:, 1].max())
    bbox_w = max(1.0, max_x - min_x)
    bbox_h = max(1.0, max_y - min_y)
    center_x = (min_x + max_x) * 0.5
    center_y = (min_y + max_y) * 0.5

    target_arm_mm = logical_to_arm_point(config, np.asarray(target_mm, dtype=np.float64))
    roi_w = bbox_w * 1.2
    roi_h = bbox_h * 1.2
    gap = bbox_w * 0.4
    margin = 10.0
    candidates: list[dict[str, Any]] = []
    for side, sign in (("left", -1.0), ("right", 1.0)):
        roi_cx = center_x + sign * (bbox_w + gap)
        roi_cy = center_y
        x1 = int(round(roi_cx - roi_w * 0.5))
        x2 = int(round(roi_cx + roi_w * 0.5))
        y1 = int(round(roi_cy - roi_h * 0.5))
        y2 = int(round(roi_cy + roi_h * 0.5))
        in_bounds = (
            x1 >= margin
            and y1 >= margin
            and x2 <= width - margin
            and y2 <= height - margin
        )
        ratio = black_ratio_for_roi(frame, (x1, y1, x2, y2)) if in_bounds else 0.0
        delta_px = np.asarray([roi_cx - center_x, roi_cy - center_y, 0.0], dtype=np.float64)
        mm_per_px_x = marker_length_mm / bbox_w
        mm_per_px_y = marker_length_mm / bbox_h
        place_target_arm = target_arm_mm.copy()
        place_target_arm[0] += float(delta_px[0]) * mm_per_px_x
        place_target_arm[1] += float(delta_px[1]) * mm_per_px_y
        place_target = arm_to_logical_point(config, place_target_arm)
        candidates.append(
            {
                "side": side,
                "in_bounds": in_bounds,
                "black_ratio": ratio,
                "roi": [x1, y1, x2, y2],
                "place_target_mm": [round(float(value), 3) for value in place_target],
            }
        )

    debug_frame = frame.copy()
    cv2.polylines(debug_frame, [marker_corners.astype(np.int32)], True, (0, 255, 255), 3)
    for candidate in candidates:
        x1, y1, x2, y2 = candidate["roi"]
        color = (0, 255, 0) if float(candidate["black_ratio"]) >= 0.70 else (0, 0, 255)
        cv2.rectangle(debug_frame, (x1, y1), (x2, y2), color, 3)
        cv2.putText(
            debug_frame,
            f'{candidate["side"]} black={float(candidate["black_ratio"]):.3f}',
            (x1, max(20, y1 - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            color,
            2,
        )
    cv2.imwrite("/tmp/plan_place_roi_debug.jpg", debug_frame)

    valid = [
        candidate
        for candidate in candidates
        if bool(candidate["in_bounds"])
    ]
    if not valid:
        raise RuntimeError(
            "No in-bounds placement ROI found. candidates="
            + json.dumps(candidates, ensure_ascii=False)
        )

    # Prefer the blacker area; for ties, prefer the candidate closer to image center.
    valid.sort(
        key=lambda item: (
            float(item["black_ratio"]),
            -abs(((item["roi"][0] + item["roi"][2]) * 0.5) - width * 0.5),
        ),
        reverse=True,
    )
    selected = valid[0]
    if float(selected["black_ratio"]) < 0.02:
        print(
            "[plan_place][warning] selected ROI is only weakly black: "
            f'{selected["side"]} black={float(selected["black_ratio"]):.3f}',
            flush=True,
        )

    selected_color = (0, 255, 255)
    x1, y1, x2, y2 = selected["roi"]
    cv2.rectangle(debug_frame, (x1, y1), (x2, y2), selected_color, 4)
    cv2.putText(
        debug_frame,
        f'selected {selected["side"]}',
        (x1, max(20, y1 - 8)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        selected_color,
        2,
    )
    show_preview(config, debug_frame, "ArUco plan place ROI")
    return {
        "selected": selected,
        "candidates": candidates,
        "bbox_px": [
            round(min_x, 3),
            round(min_y, 3),
            round(max_x, 3),
            round(max_y, 3),
        ],
    }


def initial_pose_error_deg(
    command: dict[str, Any],
    feedback: tuple[float, float, float, float | None],
) -> tuple[float, float, float]:
    actual_deg = tuple(math.degrees(value) for value in feedback[:3])
    return tuple(
        abs(actual - float(command[key]))
        for actual, key in zip(actual_deg, ("b", "s", "e"))
    )


def move_to_initial_pose(
    robot: RoArmSerial,
    motion: dict[str, Any],
    localization: dict[str, Any],
    on_tick: Callable[[], None] | None = None,
    hand_deg: float | None = None,
    config: dict[str, Any] | None = None,
) -> None:
    command = (
        mounted_initial_pose_command(config, motion, hand_deg)
        if config is not None
        else initial_pose_command(motion, hand_deg)
    )
    retries = int(motion.get("initial_pose_retries", 2))
    max_error_deg = float(motion.get("initial_pose_max_error_deg", 8.0))
    if retries < 1:
        raise RuntimeError("motion.initial_pose_retries must be at least 1.")
    if not math.isfinite(max_error_deg) or max_error_deg <= 0.0:
        raise RuntimeError("motion.initial_pose_max_error_deg must be a positive number.")

    for attempt in range(1, retries + 1):
        print(
            f"[init] sending T=122 initial pose attempt {attempt}/{retries}: {command}",
            flush=True,
        )
        robot.send(command)
        sleep_checked(float(motion["initial_settle_s"]), on_tick)
        try:
            feedback = read_feedback(
                robot,
                float(localization["feedback_timeout_s"]),
                int(localization["feedback_retries"]),
            )
        except RuntimeError as exc:
            print(f"[init][warning] could not confirm T=122: {exc}", flush=True)
            if attempt == retries:
                raise RuntimeError(
                    "Initial pose command was sent, but RoArm feedback could not be read."
                ) from exc
            continue

        actual_deg = tuple(math.degrees(value) for value in feedback[:3])
        errors_deg = initial_pose_error_deg(command, feedback)
        print(
            "[init] T=1051 feedback deg: "
            f"b={actual_deg[0]:.2f}, s={actual_deg[1]:.2f}, e={actual_deg[2]:.2f}; "
            "absolute error deg: "
            f"b={errors_deg[0]:.2f}, s={errors_deg[1]:.2f}, e={errors_deg[2]:.2f}",
            flush=True,
        )
        if max(errors_deg) <= max_error_deg:
            print("[init] initial pose confirmed", flush=True)
            return
        if attempt < retries:
            print("[init][warning] initial pose mismatch; resending T=122", flush=True)

    raise RuntimeError(
        "Initial pose feedback does not match motion.initial_pose_deg "
        f"within {max_error_deg:.2f} degrees."
    )


def move_to_plan_place_pose(
    robot: RoArmSerial,
    config: dict[str, Any],
    motion: dict[str, Any],
    localization: dict[str, Any],
    on_tick: Callable[[], None] | None = None,
    hand_deg: float | None = None,
) -> None:
    pose = config.get("plan_place_pose_deg")
    if pose is None:
        print("[plan_place_pose] plan_place_pose_deg not configured; using initial_pose_deg", flush=True)
        move_to_initial_pose(robot, motion, localization, on_tick, hand_deg, config)
        return
    if not isinstance(pose, dict):
        raise RuntimeError("plan_place_pose_deg must be a JSON object.")
    if hand_deg is None:
        raise RuntimeError(
            "plan_place requires the preserved hand angle from State05; "
            "no current hand angle was provided."
        )

    command = initial_pose_command(
        motion,
        hand_deg,
        base_deg=logical_to_arm_base_deg(config, float(pose["base"])),
        shoulder_deg=float(pose["shoulder"]),
        elbow_deg=float(pose["elbow"]),
        speed=float(pose.get("speed", section(motion, "initial_pose_deg")["speed"])),
        acc=float(pose.get("acc", section(motion, "initial_pose_deg")["acc"])),
    )
    retries = int(motion.get("initial_pose_retries", 2))
    max_error_deg = float(motion.get("initial_pose_max_error_deg", 8.0))
    if retries < 1:
        raise RuntimeError("motion.initial_pose_retries must be at least 1.")
    if not math.isfinite(max_error_deg) or max_error_deg <= 0.0:
        raise RuntimeError("motion.initial_pose_max_error_deg must be a positive number.")

    for attempt in range(1, retries + 1):
        print(
            "[plan_place_pose] sending observe pose "
            f"attempt {attempt}/{retries}: {command}",
            flush=True,
        )
        robot.send(command)
        sleep_checked(float(motion["initial_settle_s"]), on_tick)
        try:
            feedback = read_feedback(
                robot,
                float(localization["feedback_timeout_s"]),
                int(localization["feedback_retries"]),
            )
        except RuntimeError as exc:
            print(f"[plan_place_pose][warning] could not confirm observe pose: {exc}", flush=True)
            if attempt == retries:
                raise RuntimeError(
                    "plan_place observe pose was sent, but RoArm feedback could not be read."
                ) from exc
            continue

        actual_deg = tuple(math.degrees(value) for value in feedback[:3])
        errors_deg = initial_pose_error_deg(command, feedback)
        print(
            "[plan_place_pose] T=1051 feedback deg: "
            f"b={actual_deg[0]:.2f}, s={actual_deg[1]:.2f}, e={actual_deg[2]:.2f}; "
            "absolute error deg: "
            f"b={errors_deg[0]:.2f}, s={errors_deg[1]:.2f}, e={errors_deg[2]:.2f}",
            flush=True,
        )
        if max(errors_deg) <= max_error_deg:
            print("[plan_place_pose] observe pose confirmed", flush=True)
            return
        if attempt < retries:
            print("[plan_place_pose][warning] observe pose mismatch; resending T=122", flush=True)

    raise RuntimeError(
        "plan_place observe pose feedback does not match plan_place_pose_deg "
        f"within {max_error_deg:.2f} degrees."
    )


def move_to_home_pose(
    robot: RoArmSerial,
    motion: dict[str, Any],
    localization: dict[str, Any],
    home_hand_deg: float | None = None,
    config: dict[str, Any] | None = None,
) -> dict[str, Any]:
    command = (
        mounted_home_pose_command(config, motion, home_hand_deg)
        if config is not None
        else home_pose_command(motion, home_hand_deg)
    )
    retries = int(motion.get("home_pose_retries", 2))
    max_error_deg = float(motion.get("home_pose_max_error_deg", 8.0))
    if retries < 1:
        raise RuntimeError("motion.home_pose_retries must be at least 1.")
    if not math.isfinite(max_error_deg) or max_error_deg <= 0.0:
        raise RuntimeError("motion.home_pose_max_error_deg must be a positive number.")

    for attempt in range(1, retries + 1):
        print(
            f"[home] sending T=122 home pose attempt {attempt}/{retries}: {command}",
            flush=True,
        )
        robot.send(command)
        sleep_checked(float(motion.get("home_settle_s", motion["return_settle_s"])))
        try:
            feedback = read_feedback(
                robot,
                max(float(localization["feedback_timeout_s"]), 1.0),
                max(int(localization["feedback_retries"]), 5),
            )
        except RuntimeError as exc:
            print(f"[home][warning] could not confirm home pose: {exc}", flush=True)
            if attempt == retries:
                raise RuntimeError(
                    "Home pose command was sent, but RoArm feedback could not be read."
                ) from exc
            continue

        actual_deg = tuple(math.degrees(value) for value in feedback[:3])
        errors_deg = initial_pose_error_deg(command, feedback)
        print(
            "[home] T=1051 feedback deg: "
            f"b={actual_deg[0]:.2f}, s={actual_deg[1]:.2f}, e={actual_deg[2]:.2f}; "
            "absolute error deg: "
            f"b={errors_deg[0]:.2f}, s={errors_deg[1]:.2f}, e={errors_deg[2]:.2f}",
            flush=True,
        )
        if max(errors_deg) <= max_error_deg:
            print("[home] home pose confirmed", flush=True)
            return command
        if attempt < retries:
            print("[home][warning] home pose mismatch; resending T=122", flush=True)

    raise RuntimeError(
        "Home pose feedback does not match motion.home_pose_deg "
        f"within {max_error_deg:.2f} degrees."
    )


def move_to_discard_pose(
    robot: RoArmSerial,
    motion: dict[str, Any],
    localization: dict[str, Any],
    discard_hand_deg: float,
    config: dict[str, Any] | None = None,
) -> dict[str, Any]:
    command = (
        mounted_discard_pose_command(config, motion, discard_hand_deg)
        if config is not None
        else discard_pose_command(motion, discard_hand_deg)
    )
    retries = int(motion.get("discard_pose_retries", motion.get("home_pose_retries", 2)))
    max_error_deg = float(
        motion.get("discard_pose_max_error_deg", motion.get("home_pose_max_error_deg", 8.0))
    )
    settle_s = float(motion.get("discard_settle_s", motion.get("home_settle_s", motion["return_settle_s"])))
    if retries < 1:
        raise RuntimeError("motion.discard_pose_retries must be at least 1.")
    if not math.isfinite(max_error_deg) or max_error_deg <= 0.0:
        raise RuntimeError("motion.discard_pose_max_error_deg must be a positive number.")
    if not math.isfinite(settle_s) or settle_s < 0.0:
        raise RuntimeError("motion.discard_settle_s must be a non-negative number.")

    for attempt in range(1, retries + 1):
        print(
            f"[discard] sending T=122 discard pose attempt {attempt}/{retries}: {command}",
            flush=True,
        )
        robot.send(command)
        sleep_checked(settle_s)
        try:
            feedback = read_feedback(
                robot,
                max(float(localization["feedback_timeout_s"]), 1.0),
                max(int(localization["feedback_retries"]), 5),
            )
        except RuntimeError as exc:
            print(f"[discard][warning] could not confirm discard pose: {exc}", flush=True)
            if attempt == retries:
                raise RuntimeError(
                    "Discard pose command was sent, but RoArm feedback could not be read."
                ) from exc
            continue

        actual_deg = tuple(math.degrees(value) for value in feedback[:3])
        errors_deg = initial_pose_error_deg(command, feedback)
        print(
            "[discard] T=1051 feedback deg: "
            f"b={actual_deg[0]:.2f}, s={actual_deg[1]:.2f}, e={actual_deg[2]:.2f}; "
            "absolute error deg: "
            f"b={errors_deg[0]:.2f}, s={errors_deg[1]:.2f}, e={errors_deg[2]:.2f}",
            flush=True,
        )
        if max(errors_deg) <= max_error_deg:
            print("[discard] discard pose confirmed", flush=True)
            return command
        if attempt < retries:
            print("[discard][warning] discard pose mismatch; resending T=122", flush=True)

    raise RuntimeError(
        "Discard pose feedback does not match motion.discard_pose_deg "
        f"within {max_error_deg:.2f} degrees."
    )


def open_hand_command(motion: dict[str, Any]) -> dict[str, Any]:
    return {"T": 106, "cmd": float(motion["open_hand_rad"]), "spd": 0, "acc": 0}


def wait_for_place_release_settle(
    robot: RoArmSerial,
    motion: dict[str, Any],
    localization: dict[str, Any],
) -> None:
    min_wait_s = float(motion.get("place_release_min_wait_s", motion["target_move_settle_s"]))
    timeout_s = float(motion.get("place_release_timeout_s", max(8.0, min_wait_s + 6.0)))
    stable_frames = int(motion.get("place_release_stable_frames", 3))
    stable_tolerance_deg = float(motion.get("place_release_stable_tolerance_deg", 1.5))
    poll_interval_s = float(motion.get("place_release_poll_interval_s", 0.15))

    if not math.isfinite(min_wait_s) or min_wait_s < 0.0:
        raise RuntimeError("motion.place_release_min_wait_s must be a non-negative number.")
    if not math.isfinite(timeout_s) or timeout_s <= 0.0:
        raise RuntimeError("motion.place_release_timeout_s must be a positive number.")
    if timeout_s < min_wait_s:
        raise RuntimeError("motion.place_release_timeout_s must be >= place_release_min_wait_s.")
    if stable_frames <= 0:
        raise RuntimeError("motion.place_release_stable_frames must be positive.")
    if not math.isfinite(stable_tolerance_deg) or stable_tolerance_deg <= 0.0:
        raise RuntimeError("motion.place_release_stable_tolerance_deg must be positive.")
    if not math.isfinite(poll_interval_s) or poll_interval_s < 0.0:
        raise RuntimeError("motion.place_release_poll_interval_s must be non-negative.")

    start = time.monotonic()
    deadline = start + timeout_s
    if min_wait_s > 0.0:
        print(
            f"[place] waiting {min_wait_s:.2f}s before release-settle feedback checks",
            flush=True,
        )
        sleep_checked(min_wait_s)

    last_feedback_deg: tuple[float, float, float] | None = None
    stable_count = 0
    last_error = ""
    while True:
        remaining_s = deadline - time.monotonic()
        if remaining_s <= 0.0:
            suffix = f" Last feedback error: {last_error}" if last_error else ""
            raise RuntimeError(
                "Place target motion did not settle before opening the gripper "
                f"(timeout_s={timeout_s:.2f}, stable_frames={stable_frames}, "
                f"tolerance_deg={stable_tolerance_deg:.2f}).{suffix}"
            )

        try:
            feedback = read_feedback(
                robot,
                max(float(localization["feedback_timeout_s"]), 0.05),
                max(int(localization["feedback_retries"]), 1),
            )
        except RuntimeError as exc:
            last_error = str(exc)
        else:
            current_feedback_deg = (
                math.degrees(feedback[0]),
                math.degrees(feedback[1]),
                math.degrees(feedback[2]),
            )
            if last_feedback_deg is not None:
                max_delta_deg = max(
                    abs(current - previous)
                    for current, previous in zip(current_feedback_deg, last_feedback_deg)
                )
                if max_delta_deg <= stable_tolerance_deg:
                    stable_count += 1
                    if stable_count >= stable_frames:
                        print(
                            "[place] target motion settled before release: "
                            f"max_delta_deg={max_delta_deg:.2f}, "
                            f"stable={stable_count}/{stable_frames}",
                            flush=True,
                        )
                        return
                else:
                    stable_count = 0
            last_feedback_deg = current_feedback_deg

        sleep_checked(min(poll_interval_s, max(0.0, deadline - time.monotonic())))


def grid_search_config(config: dict[str, Any]) -> dict[str, Any]:
    raw = config.get("grid_search", {})
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise RuntimeError("Config field 'grid_search' must be a JSON object.")
    merged = dict(DEFAULT_GRID_SEARCH)
    merged.update(raw)

    offsets = merged.get("shoulder_offsets_deg")
    if not isinstance(offsets, list) or not offsets:
        raise RuntimeError("grid_search.shoulder_offsets_deg must be a non-empty list.")
    merged["shoulder_offsets_deg"] = [float(value) for value in offsets]

    for key in ("base_sweep_s", "layer_settle_s", "check_period_s", "max_s"):
        value = float(merged[key])
        if not math.isfinite(value) or value <= 0.0:
            raise RuntimeError(f"grid_search.{key} must be a positive number.")
        merged[key] = value

    for key in ("pose_speed", "pose_acc"):
        value = float(merged[key])
        if not math.isfinite(value) or value <= 0.0:
            raise RuntimeError(f"grid_search.{key} must be a positive number.")
        merged[key] = value

    merged["enabled"] = bool(merged["enabled"])
    return merged


def plan_place_vertical_align_config(config: dict[str, Any]) -> dict[str, Any]:
    raw = config.get("plan_place_vertical_align", {})
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise RuntimeError("Config field 'plan_place_vertical_align' must be a JSON object.")
    merged = dict(DEFAULT_PLAN_PLACE_VERTICAL_ALIGN)
    merged.update(raw)

    for key in ("target_y_ratio", "tolerance_px", "shoulder_step_deg", "settle_s"):
        value = float(merged[key])
        if not math.isfinite(value):
            raise RuntimeError(f"plan_place_vertical_align.{key} must be finite.")
        merged[key] = value
    if merged["target_y_ratio"] <= 0.0 or merged["target_y_ratio"] >= 1.0:
        raise RuntimeError("plan_place_vertical_align.target_y_ratio must be between 0 and 1.")
    if merged["tolerance_px"] <= 0.0:
        raise RuntimeError("plan_place_vertical_align.tolerance_px must be positive.")
    if merged["shoulder_step_deg"] == 0.0:
        raise RuntimeError("plan_place_vertical_align.shoulder_step_deg must be non-zero.")
    if merged["settle_s"] < 0.0:
        raise RuntimeError("plan_place_vertical_align.settle_s must be non-negative.")

    for key in ("stable_frames", "max_steps", "speed", "acc"):
        value = int(merged[key])
        if value <= 0:
            raise RuntimeError(f"plan_place_vertical_align.{key} must be positive.")
        merged[key] = value

    merged["enabled"] = bool(merged["enabled"])
    return merged


def is_target_marker_visible(
    cap: cv2.VideoCapture,
    detector: Any,
    config: dict[str, Any],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    phase: str = "grid search",
) -> bool:
    marker = section(config, "marker")
    observation = detect_marker(
        cap,
        detector,
        active_marker_ids(config),
        float(marker["length_mm"]),
        camera_matrix,
        distortion,
    )
    lock_observed_marker_id(config, observation, phase)
    frame = observation.frame
    detected = observation.transform_c_marker is not None
    if observation.ids is not None and len(observation.ids) > 0:
        cv2.aruco.drawDetectedMarkers(frame, observation.corners_list, observation.ids)
    if detected and observation.rvec is not None and observation.tvec is not None:
        cv2.drawFrameAxes(
            frame,
            camera_matrix,
            distortion,
            observation.rvec,
            observation.tvec,
            float(marker["length_mm"]) * 0.5,
        )
    draw_status(
        frame,
        [
            f"phase: {phase}",
            f"{marker_label(config)}: " + ("detected" if detected else "not detected"),
        ],
        (0, 255, 0) if detected else (0, 0, 255),
    )
    show_preview(config, frame, "ArUco grid search")
    return detected


def grid_search_until_visible(
    robot: RoArmSerial,
    cap: cv2.VideoCapture,
    detector: Any,
    config: dict[str, Any],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    hand_deg: float | None = None,
    use_plan_place_pose: bool = False,
) -> None:
    grid = grid_search_config(config)
    scan = section(config, "scan")
    motion = section(config, "motion")
    if use_plan_place_pose:
        pose = config.get("plan_place_pose_deg")
        if pose is None:
            print(
                "[grid] plan_place_pose_deg not configured; using motion.initial_pose_deg",
                flush=True,
            )
            pose = section(motion, "initial_pose_deg")
        elif not isinstance(pose, dict):
            raise RuntimeError("plan_place_pose_deg must be a JSON object.")
    else:
        pose = section(motion, "initial_pose_deg")

    base_deg = float(pose["base"])
    shoulder_deg = float(pose["shoulder"])
    elbow_deg = float(pose["elbow"])
    scan_hand_deg = float(hand_deg) if hand_deg is not None else math.degrees(float(motion["open_hand_rad"]))
    deadline = time.monotonic() + float(grid["max_s"])

    def sweep_base_for_marker(direction: int, duration_s: float, phase: str) -> bool:
        duration_s = min(float(duration_s), max(0.0, deadline - time.monotonic()))
        if duration_s <= 0.0:
            return False
        robot.send(scan_command(scan, direction))
        try:
            segment_deadline = time.monotonic() + duration_s
            while time.monotonic() < segment_deadline:
                check_stop()
                if is_target_marker_visible(
                    cap,
                    detector,
                    config,
                    camera_matrix,
                    distortion,
                    phase,
                ):
                    robot.send(scan_command(scan, 0))
                    sleep_checked(float(scan["settle_s"]))
                    print("[grid] target marker entered view; entering scan_and_center", flush=True)
                    return True
                sleep_checked(float(grid["check_period_s"]))
            return False
        finally:
            robot.send(scan_command(scan, 0))

    print(
        "[grid] target not visible at initial pose; starting full-row snake search",
        flush=True,
    )
    try:
        for layer_index, shoulder_offset_deg in enumerate(grid["shoulder_offsets_deg"]):
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                break

            target_shoulder_deg = shoulder_deg + float(shoulder_offset_deg)
            print(
                "[grid] layer "
                f"{layer_index + 1}/{len(grid['shoulder_offsets_deg'])}: "
                f"shoulder={target_shoulder_deg:.1f}deg "
                f"(offset={shoulder_offset_deg:+.1f}deg)",
                flush=True,
            )
            row_direction = 1 if layer_index % 2 == 0 else -1
            start_direction = -row_direction
            robot.send(
                mounted_initial_pose_command(
                    config,
                    motion,
                    scan_hand_deg,
                    base_deg=base_deg,
                    shoulder_deg=target_shoulder_deg,
                    elbow_deg=elbow_deg,
                    speed=float(grid["pose_speed"]),
                    acc=float(grid["pose_acc"]),
                )
            )
            sleep_checked(min(float(grid["layer_settle_s"]), max(0.0, remaining)))
            if time.monotonic() >= deadline:
                break

            if is_target_marker_visible(
                cap,
                detector,
                config,
                camera_matrix,
                distortion,
                f"grid layer {layer_index + 1} center check",
            ):
                print("[grid] target marker entered view; entering scan_and_center", flush=True)
                return

            print(
                f"[grid] layer {layer_index + 1}: moving to row start dir={start_direction}",
                flush=True,
            )
            if sweep_base_for_marker(
                start_direction,
                float(grid["base_sweep_s"]),
                f"grid layer {layer_index + 1} row start",
            ):
                return

            print(
                f"[grid] layer {layer_index + 1}: full horizontal sweep dir={row_direction}",
                flush=True,
            )
            if sweep_base_for_marker(
                row_direction,
                float(grid["base_sweep_s"]) * 2.0,
                f"grid layer {layer_index + 1} full sweep",
            ):
                return
            robot.send(scan_command(scan, 0))

    finally:
        try:
            robot.send(scan_command(scan, 0))
        except Exception as exc:
            print(f"[grid][cleanup] could not stop base scan: {exc}", flush=True)

    raise RuntimeError("Grid search timed out before target marker entered the view.")


def prepare_marker_for_scan(
    robot: RoArmSerial,
    cap: cv2.VideoCapture,
    detector: Any,
    config: dict[str, Any],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    hand_deg: float | None = None,
    use_plan_place_pose: bool = False,
) -> None:
    grid = grid_search_config(config)
    if not bool(grid["enabled"]):
        print("[grid] disabled; entering scan_and_center directly", flush=True)
        return

    if is_target_marker_visible(
        cap,
        detector,
        config,
        camera_matrix,
        distortion,
        "initial pose check",
    ):
        print("[grid] target visible at initial pose; entering scan_and_center", flush=True)
        return

    grid_search_until_visible(
        robot,
        cap,
        detector,
        config,
        camera_matrix,
        distortion,
        hand_deg,
        use_plan_place_pose,
    )


def scan_and_center(
    robot: RoArmSerial,
    cap: cv2.VideoCapture,
    detector: Any,
    config: dict[str, Any],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
) -> None:
    scan = section(config, "scan")
    if not bool(scan["enabled"]):
        return
    marker = section(config, "marker")
    deadline = time.monotonic() + float(scan["max_s"])
    search_direction = 1
    current_direction: int | None = None
    last_switch = time.monotonic()
    stable_frames = 0
    print("[scan] searching and centering marker", flush=True)
    try:
        while time.monotonic() < deadline:
            check_stop()
            observation = detect_marker(
                cap,
                detector,
                active_marker_ids(config),
                float(marker["length_mm"]),
                camera_matrix,
                distortion,
            )
            lock_observed_marker_id(config, observation, "scan_and_center")
            frame = observation.frame
            if observation.ids is not None and len(observation.ids) > 0:
                cv2.aruco.drawDetectedMarkers(frame, observation.corners_list, observation.ids)

            frame_center_x = frame.shape[1] * 0.5
            cv2.line(
                frame,
                (int(frame_center_x), 0),
                (int(frame_center_x), frame.shape[0]),
                (255, 255, 0),
                1,
            )

            if observation.transform_c_marker is None or observation.center_x is None:
                stable_frames = 0
                if time.monotonic() - last_switch >= float(scan["sweep_s"]):
                    search_direction *= -1
                    last_switch = time.monotonic()
                direction = search_direction
                status_lines = [
                    "scan: searching",
                    f"{marker_label(config)}: not detected",
                    f"base dir {search_direction}",
                ]
            else:
                error_px = observation.center_x - frame_center_x
                if abs(error_px) <= float(scan["center_tolerance_px"]):
                    stable_frames += 1
                    direction = 0
                else:
                    stable_frames = 0
                    direction = 1 if error_px > 0 else -1
                print(
                    f"[scan][debug] center_x={observation.center_x:.1f} "
                    f"frame_center_x={frame_center_x:.1f} "
                    f"error_px={error_px:.1f} direction={direction} "
                    f"stable={stable_frames}/{int(scan['center_stable_frames'])}",
                    flush=True,
                )
                status_lines = [
                    "scan: centering",
                    f"{marker_label(config)}: detected",
                    f"error x {error_px:.1f}px",
                    f"stable {stable_frames}/{int(scan['center_stable_frames'])}",
                ]
                if stable_frames >= int(scan["center_stable_frames"]):
                    robot.send(scan_command(scan, 0))
                    sleep_checked(float(scan["settle_s"]))
                    print("[scan] marker centered", flush=True)
                    return
            if current_direction != direction:
                robot.send(scan_command(scan, direction))
                current_direction = direction
            draw_status(frame, status_lines)
            show_preview(config, frame, "ArUco startup scan")
            sleep_checked(0.03)
    finally:
        robot.send(scan_command(scan, 0))
    raise RuntimeError("Target scan timed out before centering the marker.")


def plan_place_vertical_align(
    robot: RoArmSerial,
    cap: cv2.VideoCapture,
    detector: Any,
    config: dict[str, Any],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    hand_deg: float,
) -> None:
    align = plan_place_vertical_align_config(config)
    if not bool(align["enabled"]):
        print("[vertical_align] disabled", flush=True)
        return

    marker = section(config, "marker")
    motion = section(config, "motion")
    localization = section(config, "localization")
    stable_frames = 0
    steps_taken = 0

    feedback = read_feedback(
        robot,
        max(float(localization["feedback_timeout_s"]), 1.0),
        max(int(localization["feedback_retries"]), 5),
    )
    base_deg = math.degrees(feedback[0])
    shoulder_deg = math.degrees(feedback[1])
    elbow_deg = math.degrees(feedback[2])

    while steps_taken <= int(align["max_steps"]):
        check_stop()
        observation = detect_marker(
            cap,
            detector,
            active_marker_ids(config),
            float(marker["length_mm"]),
            camera_matrix,
            distortion,
        )
        lock_observed_marker_id(config, observation, "plan_place_vertical_align")
        frame = observation.frame
        target_y = frame.shape[0] * float(align["target_y_ratio"])
        cv2.line(
            frame,
            (0, int(round(target_y))),
            (frame.shape[1], int(round(target_y))),
            (0, 255, 255),
            2,
        )
        if observation.ids is not None and len(observation.ids) > 0:
            cv2.aruco.drawDetectedMarkers(frame, observation.corners_list, observation.ids)

        if observation.transform_c_marker is None or observation.center_y is None:
            stable_frames = 0
            draw_status(
                frame,
                [
                    "vertical align: searching",
                    f"{marker_label(config)}: not detected",
                ],
                (0, 0, 255),
            )
            show_preview(config, frame, "ArUco plan place vertical align")
            sleep_checked(0.03)
            continue

        error_y = float(observation.center_y) - target_y
        print(
            "[vertical_align] "
            f"target_y={target_y:.1f} center_y={observation.center_y:.1f} "
            f"error_y={error_y:.1f} stable={stable_frames}/{int(align['stable_frames'])} "
            f"shoulder={shoulder_deg:.2f} steps={steps_taken}/{int(align['max_steps'])}",
            flush=True,
        )
        draw_status(
            frame,
            [
                "vertical align",
                f"target y {target_y:.1f}px",
                f"center y {observation.center_y:.1f}px",
                f"error y {error_y:.1f}px",
                f"stable {stable_frames}/{int(align['stable_frames'])}",
            ],
            (0, 255, 0) if abs(error_y) <= float(align["tolerance_px"]) else (0, 0, 255),
        )
        show_preview(config, frame, "ArUco plan place vertical align")

        if abs(error_y) <= float(align["tolerance_px"]):
            stable_frames += 1
            if stable_frames >= int(align["stable_frames"]):
                print("[vertical_align] confirmed", flush=True)
                return
            sleep_checked(0.03)
            continue

        stable_frames = 0
        direction = -1.0 if error_y > 0.0 else 1.0
        shoulder_deg += direction * float(align["shoulder_step_deg"])
        robot.send(
            initial_pose_command(
                motion,
                hand_deg,
                base_deg=base_deg,
                shoulder_deg=shoulder_deg,
                elbow_deg=elbow_deg,
                speed=float(align["speed"]),
                acc=float(align["acc"]),
            )
        )
        steps_taken += 1
        sleep_checked(float(align["settle_s"]))

    raise RuntimeError(
        "plan_place vertical align failed before ArUco reached target y "
        f"(target_y_ratio={float(align['target_y_ratio']):.3f}, "
        f"max_steps={int(align['max_steps'])})."
    )


def workspace_errors(config: dict[str, Any], target: np.ndarray, stddev: np.ndarray) -> list[str]:
    localization = section(config, "localization")
    workspace = section(config, "workspace")
    errors: list[str] = []
    if not np.all(np.isfinite(target)) or not np.all(np.isfinite(stddev)):
        return ["Target or standard deviation contains a non-finite value."]
    max_std_limit = localization.get("max_center_std_mm")
    if max_std_limit is not None:
        max_std_limit = float(max_std_limit)
        if max_std_limit > 0.0:
            max_std = float(np.max(stddev))
            if max_std > max_std_limit:
                errors.append(f"max std {max_std:.2f} mm exceeds {max_std_limit:.2f} mm")
    radius = math.hypot(float(target[0]), float(target[1]))
    if radius < float(workspace["min_radius_mm"]) or radius > float(workspace["max_radius_mm"]):
        errors.append(f"XY radius {radius:.2f} mm is outside the configured workspace")
    if float(target[2]) < float(workspace["z_min_mm"]) or float(target[2]) > float(
        workspace["z_max_mm"]
    ):
        errors.append(f"Z {float(target[2]):.2f} mm is outside the configured workspace")
    return errors


def localize(
    robot: RoArmSerial,
    cap: cv2.VideoCapture,
    detector: Any,
    config: dict[str, Any],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, float | None]:
    marker = section(config, "marker")
    localization = section(config, "localization")
    target_config = section(config, "target")
    grasp_offset = target_offset(target_config, "grasp_offset_b_mm")
    t_e_c = measured_camera_transform(config)
    samples: list[np.ndarray] = []
    camera_x_samples: list[float] = []
    last_hand: float | None = None
    last_validation_error: str | None = None
    required = int(localization["confirm_frames"])
    deadline = time.monotonic() + float(localization["timeout_s"])
    while time.monotonic() < deadline:
        check_stop()
        observation = detect_marker(
            cap,
            detector,
            active_marker_ids(config),
            float(marker["length_mm"]),
            camera_matrix,
            distortion,
        )
        lock_observed_marker_id(config, observation, "localize")
        frame = observation.frame
        status_lines = [
            f"samples {len(samples)}/{required}",
            f"{marker_label(config)}: not detected",
        ]
        if observation.ids is not None and len(observation.ids) > 0:
            cv2.aruco.drawDetectedMarkers(frame, observation.corners_list, observation.ids)

        if observation.transform_c_marker is not None:
            t_c_marker = observation.transform_c_marker
            if observation.rvec is not None and observation.tvec is not None:
                cv2.drawFrameAxes(
                    frame,
                    camera_matrix,
                    distortion,
                    observation.rvec,
                    observation.tvec,
                    float(marker["length_mm"]) * 0.5,
                )
            feedback = read_feedback(
                robot,
                float(localization["feedback_timeout_s"]),
                int(localization["feedback_retries"]),
            )
            last_hand = feedback[3]
            marker_arm_mm = marker_in_base(feedback, t_e_c, t_c_marker)
            marker_logical_mm = arm_to_logical_point(config, marker_arm_mm)
            samples.append(marker_logical_mm)
            camera_x_samples.append(float(t_c_marker[0, 3]))
            print(
                "[localize] sample "
                f"{len(samples)}/{required}: logical={samples[-1].round(3).tolist()} "
                f"arm={marker_arm_mm.round(3).tolist()}",
                flush=True,
            )
            status_lines = [
                f"samples {len(samples)}/{required}",
                f"p_C x mm: {float(t_c_marker[0, 3]):.1f}",
                "p_logical marker mm: "
                f"x={samples[-1][0]:.1f}, y={samples[-1][1]:.1f}, z={samples[-1][2]:.1f}",
                "hand t rad: " + ("none" if last_hand is None else f"{last_hand:.3f}"),
            ]
            write_status("running", phase="LOCALIZE", samples=len(samples), required=required)
            if len(samples) >= required:
                array = np.asarray(samples[-required:], dtype=np.float64)
                target = array.mean(axis=0) + grasp_offset
                camera_x_mean = float(np.asarray(camera_x_samples[-required:]).mean())
                target[1] += float(target_config["side_y_compensation_gain"]) * (
                    camera_x_mean - float(target_config["side_y_center_x_mm"])
                )
                stddev = array.std(axis=0)
                errors = workspace_errors(config, target, stddev)
                if errors:
                    message = "; ".join(errors)
                    std_only = all(error.startswith("max std ") for error in errors)
                    if not std_only:
                        raise RuntimeError("Target validation failed: " + message)
                    last_validation_error = message
                    print(
                        "[localize][warning] unstable target window; "
                        f"{message}; dropping oldest sample and continuing",
                        flush=True,
                    )
                    status_lines.append("unstable target; resampling")
                    samples.pop(0)
                    camera_x_samples.pop(0)
                else:
                    print(f"[localize] target mm: {target.round(3).tolist()}", flush=True)
                    print(f"[localize] stddev mm: {stddev.round(3).tolist()}", flush=True)
                    return target, stddev, last_hand
        draw_status(frame, status_lines)
        show_preview(config, frame, "ArUco grasp to center")
        sleep_checked(0.03)
    if last_validation_error is not None:
        raise RuntimeError(
            "Localization timed out waiting for a stable target: " + last_validation_error
        )
    raise RuntimeError("Localization timed out before enough valid samples were collected.")


def cargo_update(phase: str, **fields: Any) -> None:
    check_stop()
    if CARGO_STATUS_CONTEXT is None:
        raise RuntimeError("Cargo status context is not initialized.")
    CARGO_STATUS_CONTEXT.update(phase=str(phase), **fields)
    write_status("running")


def validate_cargo_slot_workspace(
    grasp_config: dict[str, Any],
    cargo_config: dict[str, Any],
    slot: str,
) -> None:
    slot_config = cargo_config["slots"][slot]
    zero_stddev = np.zeros(3, dtype=np.float64)
    waypoint_groups = [
        (
            "global",
            cargo_config["global"],
            ("slot_clearance_target_mm",),
        ),
        (
            f"slot {slot}",
            slot_config,
            (
                "pre_pick_target_mm",
                "pick_target_mm",
                "lift_target_mm",
                "pre_place_target_mm",
                "place_target_mm",
                "retreat_target_mm",
            ),
        ),
    ]
    for source, mapping, keys in waypoint_groups:
        for key in keys:
            point = np.asarray(mapping[key], dtype=np.float64)
            errors = workspace_errors(grasp_config, point, zero_stddev)
            if errors:
                raise CargoConfigError(
                    f"cargo {source} {key} is outside the configured workspace: "
                    + "; ".join(errors)
                )


def validate_cargo_platform_workspace(
    grasp_config: dict[str, Any],
    cargo_config: dict[str, Any],
    platform_id: int,
) -> np.ndarray:
    platform = cargo_config["platforms"][str(platform_id)]
    point = np.asarray(platform["target_mm"], dtype=np.float64)
    errors = workspace_errors(grasp_config, point, np.zeros(3, dtype=np.float64))
    if errors:
        raise CargoConfigError(
            f"cargo platform {platform_id} target_mm is outside the configured workspace: "
            + "; ".join(errors)
        )
    return point


def validate_cargo_destination_clearance_workspace(
    grasp_config: dict[str, Any],
    cargo_config: dict[str, Any],
) -> np.ndarray:
    point = np.asarray(
        cargo_config["global"]["destination_clearance_target_mm"],
        dtype=np.float64,
    )
    errors = workspace_errors(grasp_config, point, np.zeros(3, dtype=np.float64))
    if errors:
        raise CargoConfigError(
            "cargo global destination_clearance_target_mm is outside the configured "
            "workspace: " + "; ".join(errors)
        )
    return point


def _cargo_hand_angle(value: Any, source: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise CargoConfigError(f"{source} must be a finite number in [0, pi].")
    angle = float(value)
    if not math.isfinite(angle) or angle < 0.0 or angle > math.pi:
        raise CargoConfigError(f"{source} must be a finite number in [0, pi].")
    return angle


def _mark_cargo_motion_started() -> None:
    if CARGO_STATUS_CONTEXT is not None:
        CARGO_STATUS_CONTEXT.update(cargo_motion_started=True)


def _is_state06_store_handoff() -> bool:
    context = CARGO_STATUS_CONTEXT
    return bool(
        context is not None
        and context.mode == "external_to_slot"
        and context.slot == "B"
        and context.destination == "back_slot_b"
        and context.capture_vacated_target
    )


def _is_state06_platform_exchange() -> bool:
    context = CARGO_STATUS_CONTEXT
    return bool(
        context is not None
        and context.mode == "slot_to_place"
        and context.slot == "A"
        and context.destination == "state06_platform"
    )


def _is_state08_final_delivery() -> bool:
    context = CARGO_STATUS_CONTEXT
    return bool(
        context is not None
        and context.mode == "slot_to_place"
        and context.slot == "B"
        and context.destination in {"final_platform_1", "final_platform_2"}
    )


def _is_continuous_slot_to_place() -> bool:
    return _is_state06_platform_exchange() or _is_state08_final_delivery()


def _cargo_send(robot: RoArmSerial, payload: dict[str, Any]) -> None:
    check_stop()
    _mark_cargo_motion_started()
    robot.send(payload)


def _cargo_move_waypoint(
    robot: RoArmSerial,
    grasp_config: dict[str, Any],
    cargo_config: dict[str, Any],
    target: list[float] | np.ndarray,
    hand_rad: float,
    phase: str,
    *,
    tool_angle_rad: float | None = None,
    settle_s: float | None = None,
) -> None:
    check_stop()
    cargo_update(phase)
    _cargo_send(
        robot,
        target_move_command(
            grasp_config,
            np.asarray(target, dtype=np.float64),
            hand_rad,
            float(cargo_config["motion"]["speed"]),
            tool_angle_rad=tool_angle_rad,
        )
    )
    wait_s = (
        float(cargo_config["motion"]["waypoint_settle_s"])
        if settle_s is None
        else float(settle_s)
    )
    sleep_checked(wait_s)


def cargo_stow_pose_command(
    grasp_config: dict[str, Any],
    cargo_config: dict[str, Any],
    current_hand_rad: float,
) -> dict[str, Any]:
    pose = cargo_config["global"]["stow_pose_deg"]
    if not math.isfinite(float(current_hand_rad)):
        raise CargoConfigError("Cargo stow requires a finite commanded hand angle.")
    return {
        "T": 122,
        "b": float(logical_to_arm_base_deg(grasp_config, float(pose["base"]))),
        "s": float(pose["shoulder"]),
        "e": float(pose["elbow"]),
        "h": math.degrees(float(current_hand_rad)),
        "spd": int(pose["speed"]),
        "acc": int(pose["acc"]),
    }


def cargo_recovery_release_pose_command(
    grasp_config: dict[str, Any],
    current_hand_rad: float,
) -> dict[str, Any]:
    """Move a holding/unknown gripper to the calibrated public release pose."""
    motion = section(grasp_config, "motion")
    pose = motion.get("discard_pose_deg")
    if not isinstance(pose, dict):
        # Public recovery default from the commissioned State06 discard pose.
        pose = {
            "base": -160.0,
            "shoulder": 62.5,
            "elbow": 76.5,
            "speed": 30,
            "acc": 30,
        }
    required = {"base", "shoulder", "elbow", "speed", "acc"}
    if not required.issubset(pose):
        raise CargoConfigError(
            "motion.discard_pose_deg must define base, shoulder, elbow, speed and acc."
        )
    if not math.isfinite(float(current_hand_rad)):
        raise CargoConfigError("Cargo recovery release requires a finite hand angle.")
    return {
        "T": 122,
        "b": float(logical_to_arm_base_deg(grasp_config, float(pose["base"]))),
        "s": float(pose["shoulder"]),
        "e": float(pose["elbow"]),
        "h": math.degrees(float(current_hand_rad)),
        "spd": int(pose["speed"]),
        "acc": int(pose["acc"]),
    }


def _cargo_move_to_stow_pose(
    robot: RoArmSerial,
    grasp_config: dict[str, Any],
    cargo_config: dict[str, Any],
    current_hand_rad: float,
    phase: str,
) -> dict[str, Any]:
    check_stop()
    cargo_update(phase)
    command = cargo_stow_pose_command(
        grasp_config,
        cargo_config,
        current_hand_rad,
    )
    _cargo_send(robot, command)
    sleep_checked(float(cargo_config["motion"]["stow_settle_s"]))
    return command


@contextmanager
def _cargo_serial_scope(
    grasp_config: dict[str, Any],
    shared_robot: RoArmSerial | None = None,
    *,
    startup_settle_s: float | None = None,
):
    """Yield an initialized cargo serial connection.

    State06 and State08 continuous slot_to_place paths pass one shared connection
    through both pickup and placement. Reopening the ESP32 serial port between
    those stages can reset the controller and briefly command the power-on hand
    angle (near fully closed), even though no such T106 appears in the sequence.
    """
    if shared_robot is not None:
        yield shared_robot
        return

    serial_device = resolve_device(
        str(grasp_config.get("serial_device", "")),
        ["/dev/serial/by-id/*"],
        ["/dev/ttyUSB*", "/dev/ttyACM*"],
        "serial",
    )
    with RoArmSerial(serial_device, int(grasp_config["serial_baudrate"])) as robot:
        startup_s = (
            float(grasp_config.get("serial_startup_settle_s", 2.0))
            if startup_settle_s is None
            else float(startup_settle_s)
        )
        sleep_checked(startup_s)
        robot.read_lines(0.05)
        yield robot


def run_cargo_stow(
    grasp_config: dict[str, Any],
    cargo_config: dict[str, Any],
    hand_state: str,
) -> dict[str, Any]:
    """Run the recovery-only stow command without camera or feedback access."""
    if hand_state not in CARGO_STOW_HAND_STATES:
        raise RuntimeError(
            "cargo_stow requires --stow-hand-state empty or holding."
        )
    motion = cargo_config["motion"]
    empty_hand = _cargo_hand_angle(motion["empty_hand_rad"], "cargo motion.empty_hand_rad")
    holding_hand = _cargo_hand_angle(
        motion["pickup_hand_rad"], "cargo motion.pickup_hand_rad"
    )
    command = cargo_stow_pose_command(grasp_config, cargo_config, empty_hand)

    print(
        "[cargo_stow] recovery stow: "
        f"hand_state={hand_state}, final_hand={float(command['h']):.3f}deg",
        flush=True,
    )
    with _cargo_serial_scope(grasp_config) as robot:
        check_stop()
        if hand_state == "holding":
            release_pose = cargo_recovery_release_pose_command(
                grasp_config,
                holding_hand,
            )
            print(
                "[cargo_stow] holding/unknown -> public release pose -> open -> stow",
                flush=True,
            )
            robot.send(release_pose)
            sleep_checked(float(motion["stow_settle_s"]))
            robot.send(
                {"T": 106, "cmd": round(empty_hand, 6), "spd": 0, "acc": 0}
            )
            sleep_checked(float(motion["grip_settle_s"]))
        robot.send(command)
        sleep_checked(float(motion["stow_settle_s"]))

    return {
        "mode": INTERNAL_CARGO_STOW_MODE,
        "home_hand_deg": round(float(command["h"]), 3),
    }


def perform_cargo_slot_motion(
    grasp_config: dict[str, Any],
    cargo_config: dict[str, Any],
    slot: str,
    operation: str,
    commanded_hand_rad: float | None = None,
    *,
    shared_robot: RoArmSerial | None = None,
) -> dict[str, Any]:
    if operation not in {"stow_empty", "store", "pickup"}:
        raise RuntimeError(f"Unsupported cargo slot operation: {operation}")
    validate_cargo_slot_workspace(grasp_config, cargo_config, slot)
    slot_config = cargo_config["slots"][slot]
    global_config = cargo_config["global"]
    cargo_motion = cargo_config["motion"]
    empty_hand = _cargo_hand_angle(cargo_motion["empty_hand_rad"], "empty_hand_rad")
    pickup_hand = _cargo_hand_angle(cargo_motion["pickup_hand_rad"], "pickup_hand_rad")
    state06_slot_flow = (
        operation == "store" and _is_state06_store_handoff()
    ) or (
        operation == "pickup" and _is_state06_platform_exchange()
    )
    slot_action_settle_s = (
        float(cargo_config["state06"]["slot_action_settle_s"])
        if state06_slot_flow
        else None
    )
    slot_precision_settle_s = (
        float(cargo_config["state06"]["slot_precision_settle_s"])
        if state06_slot_flow
        else None
    )

    with _cargo_serial_scope(
        grasp_config,
        shared_robot,
        startup_settle_s=slot_action_settle_s,
    ) as robot:
        if operation == "stow_empty":
            _cargo_move_waypoint(
                robot, grasp_config, cargo_config,
                global_config["slot_clearance_target_mm"], empty_hand, "STOW_CLEARANCE",
            )
            _cargo_move_to_stow_pose(
                robot,
                grasp_config,
                cargo_config,
                empty_hand,
                "STOW_SAFE",
            )
            return {"gripper_state_assumed": "empty", "hand_rad": empty_hand}

        if operation == "store":
            current_hand = _cargo_hand_angle(
                commanded_hand_rad,
                "external_to_slot captured hand angle",
            )
            for target, phase in (
                (global_config["slot_clearance_target_mm"], "STORE_CLEARANCE"),
                (slot_config["pre_place_target_mm"], "STORE_PRE_PLACE"),
                (slot_config["place_target_mm"], "STORE_PLACE"),
            ):
                _cargo_move_waypoint(
                    robot,
                    grasp_config,
                    cargo_config,
                    target,
                    current_hand,
                    phase,
                    settle_s=(
                        slot_precision_settle_s
                        if phase in {"STORE_PRE_PLACE", "STORE_PLACE"}
                        else slot_action_settle_s
                    ),
                )
            cargo_update(
                "STORE_RELEASE",
                gripper_state_assumed="unknown",
            )
            _cargo_send(
                robot,
                {"T": 106, "cmd": round(empty_hand, 6), "spd": 0, "acc": 0},
            )
            sleep_checked(
                float(cargo_motion["grip_settle_s"])
                if slot_action_settle_s is None
                else slot_action_settle_s
            )
            cargo_update(
                "STORE_RELEASE_COMMITTED",
                destination_assumed=True,
                source_empty_assumed=False,
                gripper_state_assumed="empty",
                arm_safe_for_locomotion_assumed=False,
            )
            for target, phase in (
                (slot_config["retreat_target_mm"], "STORE_RETREAT"),
                (global_config["slot_clearance_target_mm"], "STORE_CLEARANCE_RETURN"),
            ):
                _cargo_move_waypoint(
                    robot,
                    grasp_config,
                    cargo_config,
                    target,
                    empty_hand,
                    phase,
                    settle_s=slot_action_settle_s,
                )
            if not _is_state06_store_handoff():
                _cargo_move_to_stow_pose(
                    robot,
                    grasp_config,
                    cargo_config,
                    empty_hand,
                    "STORE_STOW",
                )
            return {"gripper_state_assumed": "empty", "hand_rad": empty_hand}

        pickup_open_hand = _cargo_hand_angle(
            slot_config["pickup_open_hand_rad"],
            f"slot {slot} pickup_open_hand_rad",
        )
        _cargo_send(
            robot,
            {
                "T": 106,
                "cmd": round(pickup_open_hand, 6),
                "spd": 0,
                "acc": 0,
            },
        )
        sleep_checked(
            float(cargo_motion["grip_settle_s"])
            if slot_action_settle_s is None
            else slot_action_settle_s
        )
        for target, phase in (
            (global_config["slot_clearance_target_mm"], "PICKUP_CLEARANCE"),
            (slot_config["pre_pick_target_mm"], "PICKUP_PRE_PICK"),
            (slot_config["pick_target_mm"], "PICKUP_AT_SLOT"),
        ):
            _cargo_move_waypoint(
                robot,
                grasp_config,
                cargo_config,
                target,
                pickup_open_hand,
                phase,
                settle_s=(
                    slot_precision_settle_s
                    if phase in {"PICKUP_PRE_PICK", "PICKUP_AT_SLOT"}
                    else slot_action_settle_s
                ),
            )
        cargo_update(
            "PICKUP_GRIP",
            gripper_state_assumed="unknown",
        )
        _cargo_send(
            robot,
            {"T": 106, "cmd": round(pickup_hand, 6), "spd": 0, "acc": 0},
        )
        sleep_checked(
            float(cargo_motion["grip_settle_s"])
            if slot_action_settle_s is None
            else slot_action_settle_s
        )
        for target, phase in (
            (slot_config["lift_target_mm"], "PICKUP_LIFT"),
            (slot_config["retreat_target_mm"], "PICKUP_RETREAT"),
            (global_config["slot_clearance_target_mm"], "PICKUP_CLEARANCE_RETURN"),
        ):
            _cargo_move_waypoint(
                robot,
                grasp_config,
                cargo_config,
                target,
                pickup_hand,
                phase,
                settle_s=slot_action_settle_s,
            )
        if not _is_continuous_slot_to_place():
            _cargo_move_to_stow_pose(
                robot,
                grasp_config,
                cargo_config,
                pickup_hand,
                "PICKUP_STOW",
            )
        return {"gripper_state_assumed": "holding", "hand_rad": pickup_hand}


def validate_state06_post_release_lift_workspace(
    grasp_config: dict[str, Any],
    cargo_config: dict[str, Any],
    target_mm: list[float] | np.ndarray,
) -> np.ndarray:
    lift_target = np.asarray(target_mm, dtype=np.float64).copy()
    if lift_target.shape != (3,) or not np.all(np.isfinite(lift_target)):
        raise CargoConfigError(
            "State06 post-release lift requires three finite target coordinates."
        )
    lift_target[2] += float(
        cargo_config["state06"]["post_release_vertical_lift_mm"]
    )
    lift_errors = workspace_errors(
        grasp_config,
        lift_target,
        np.zeros(3, dtype=np.float64),
    )
    if lift_errors:
        raise CargoConfigError(
            "State06 post-release vertical lift is outside the configured workspace: "
            + "; ".join(lift_errors)
        )
    return lift_target


def validate_state08_post_release_lift_workspace(
    grasp_config: dict[str, Any],
    cargo_config: dict[str, Any],
    target_mm: list[float] | np.ndarray,
) -> np.ndarray:
    lift_target = np.asarray(target_mm, dtype=np.float64).copy()
    if lift_target.shape != (3,) or not np.all(np.isfinite(lift_target)):
        raise CargoConfigError(
            "State08 post-release lift requires three finite target coordinates."
        )
    lift_target[2] += float(
        cargo_config["state08"]["post_release_vertical_lift_mm"]
    )
    lift_errors = workspace_errors(
        grasp_config,
        lift_target,
        np.zeros(3, dtype=np.float64),
    )
    if lift_errors:
        raise CargoConfigError(
            "State08 post-release vertical lift is outside the configured workspace: "
            + "; ".join(lift_errors)
        )
    return lift_target


def perform_cargo_place_motion(
    grasp_config: dict[str, Any],
    cargo_config: dict[str, Any],
    target_mm: list[float] | np.ndarray,
    commanded_hand_rad: float,
    tool_angle_rad: float | None = None,
    *,
    shared_robot: RoArmSerial | None = None,
) -> dict[str, Any]:
    target = np.asarray(target_mm, dtype=np.float64)
    if target.shape != (3,) or not np.all(np.isfinite(target)):
        raise CargoConfigError("cargo place target must contain three finite coordinates.")
    errors = workspace_errors(grasp_config, target, np.zeros(3, dtype=np.float64))
    if errors:
        raise CargoConfigError(
            "cargo place target is outside the configured workspace: "
            + "; ".join(errors)
        )
    state06_exchange = _is_state06_platform_exchange()
    state08_delivery = _is_state08_final_delivery()
    destination_clearance: np.ndarray | None = None
    state06_post_release_lift: np.ndarray | None = None
    state08_post_release_lift: np.ndarray | None = None
    if state06_exchange:
        state06_post_release_lift = validate_state06_post_release_lift_workspace(
            grasp_config,
            cargo_config,
            target,
        )
    elif state08_delivery:
        if tool_angle_rad is None:
            raise CargoConfigError(
                "State08 final delivery requires a configured platform tool angle."
            )
        state08_post_release_lift = validate_state08_post_release_lift_workspace(
            grasp_config,
            cargo_config,
            target,
        )
    else:
        destination_clearance = validate_cargo_destination_clearance_workspace(
            grasp_config,
            cargo_config,
        )
    cargo_motion = cargo_config["motion"]
    holding_hand = _cargo_hand_angle(commanded_hand_rad, "cargo place hand angle")
    empty_hand = _cargo_hand_angle(cargo_motion["empty_hand_rad"], "empty_hand_rad")
    release_hand = (
        _cargo_hand_angle(
            cargo_config["state08"]["platform_release_hand_rad"],
            "state08 platform_release_hand_rad",
        )
        if state08_delivery
        else empty_hand
    )
    # RoArm's T104.t drives the same clamp/wrist EOAT joint as T106.cmd.
    # State08 must therefore keep the configured gripping angle while carrying
    # cargo to the final platform instead of applying the platform tool angle,
    # which would partially open the clamp before release.
    place_eoat_rad = holding_hand if state08_delivery else tool_angle_rad
    with _cargo_serial_scope(grasp_config, shared_robot) as robot:
        cargo_update("PLACE_DESTINATION")
        if state08_delivery:
            print(
                "[cargo][state08] final-platform holding move: "
                f"eoat_rad={holding_hand:.6f}, "
                f"configured_platform_tool_angle_rad={float(tool_angle_rad):.6f}",
                flush=True,
            )
        _cargo_send(
            robot,
            target_move_command(
                grasp_config,
                target,
                holding_hand,
                float(cargo_motion["speed"]),
                tool_angle_rad=place_eoat_rad,
            ),
        )
        sleep_checked(float(cargo_motion["place_target_settle_s"]))
        cargo_update("PLACE_RELEASE", gripper_state_assumed="unknown")
        _cargo_send(
            robot,
            {"T": 106, "cmd": round(release_hand, 6), "spd": 0, "acc": 0},
        )
        release_settle_s = (
            float(cargo_config["state06"]["platform_release_settle_s"])
            if state06_exchange
            else (
                float(cargo_config["state08"]["platform_release_settle_s"])
                if state08_delivery
                else float(cargo_motion["grip_settle_s"])
            )
        )
        sleep_checked(release_settle_s)
        cargo_update(
            "PLACE_RELEASE_COMMITTED",
            destination_assumed=True,
            source_empty_assumed=True,
            gripper_state_assumed="empty",
            arm_safe_for_locomotion_assumed=False,
        )
        if state06_exchange:
            if state06_post_release_lift is None:
                raise RuntimeError("State06 post-release lift target was not initialized.")
            _cargo_move_waypoint(
                robot,
                grasp_config,
                cargo_config,
                state06_post_release_lift,
                empty_hand,
                "PLACE_VERTICAL_LIFT",
            )
        elif state08_delivery:
            if state08_post_release_lift is None:
                raise RuntimeError("State08 post-release lift target was not initialized.")
            state08_lift_settle_s = float(
                cargo_config["state08"]["post_release_lift_settle_s"]
            )
            print(
                "[cargo][state08] post-release vertical lift: "
                f"logical_target_mm={state08_post_release_lift.tolist()}, "
                "delta_z_mm="
                f"{cargo_config['state08']['post_release_vertical_lift_mm']}, "
                f"eoat_rad={release_hand:.6f}, "
                f"hand_rad={release_hand:.6f}, "
                f"settle_s={state08_lift_settle_s:.2f}",
                flush=True,
            )
            _cargo_move_waypoint(
                robot,
                grasp_config,
                cargo_config,
                state08_post_release_lift,
                release_hand,
                "PLACE_VERTICAL_LIFT",
                # Keep the clamp at the release angle during the lift.  Passing
                # the platform tool angle here would close it again.
                tool_angle_rad=release_hand,
                settle_s=state08_lift_settle_s,
            )
            print(
                "[cargo][state08] vertical-lift wait complete; "
                "starting 90-degree-hand stow",
                flush=True,
            )
        else:
            if destination_clearance is None:
                raise RuntimeError("Cargo destination clearance was not initialized.")
            _cargo_move_waypoint(
                robot,
                grasp_config,
                cargo_config,
                destination_clearance,
                empty_hand,
                "PLACE_CLEARANCE",
            )
        _cargo_move_to_stow_pose(
            robot,
            grasp_config,
            cargo_config,
            release_hand,
            "PLACE_STOW",
        )
    return {"gripper_state_assumed": "empty", "hand_rad": release_hand}


def _run_legacy_cargo_subtask(
    config: dict[str, Any],
    legacy_runner: Callable[[dict[str, Any]], dict[str, Any]] | None,
) -> dict[str, Any]:
    global CARGO_SUBTASK_ACTIVE
    runner = legacy_runner or run
    previous = CARGO_SUBTASK_ACTIVE
    CARGO_SUBTASK_ACTIVE = True
    try:
        return runner(config)
    finally:
        CARGO_SUBTASK_ACTIVE = previous


def _cargo_target_from_result(result: dict[str, Any], key: str) -> list[float]:
    value = np.asarray(result.get(key), dtype=np.float64)
    if value.shape != (3,) or not np.all(np.isfinite(value)):
        raise RuntimeError(f"Cargo subtask result {key} must contain three finite numbers.")
    return [float(item) for item in value]


def run_cargo_task(
    grasp_config: dict[str, Any],
    cargo_config: dict[str, Any],
    *,
    legacy_runner: Callable[[dict[str, Any]], dict[str, Any]] | None = None,
    slot_motion_runner: Callable[
        [dict[str, Any], dict[str, Any], str, str, float | None], dict[str, Any]
    ]
    | None = None,
    place_motion_runner: Callable[
        [dict[str, Any], dict[str, Any], np.ndarray, float, float | None],
        dict[str, Any],
    ]
    | None = None,
) -> dict[str, Any]:
    if CARGO_STATUS_CONTEXT is None:
        raise RuntimeError("Cargo status context is required for cargo modes.")
    configure_cargo_marker_ids(grasp_config)
    context = CARGO_STATUS_CONTEXT
    print(
        f"[cargo] mode={context.mode} task_deadline=disabled; "
        f"configured retries={int(cargo_config['retries'])} are supervisor-owned",
        flush=True,
    )
    return _run_cargo_task_impl(
        grasp_config,
        cargo_config,
        legacy_runner=legacy_runner,
        slot_motion_runner=slot_motion_runner,
        place_motion_runner=place_motion_runner,
    )


def _run_cargo_task_impl(
    grasp_config: dict[str, Any],
    cargo_config: dict[str, Any],
    *,
    legacy_runner: Callable[[dict[str, Any]], dict[str, Any]] | None = None,
    slot_motion_runner: Callable[
        [dict[str, Any], dict[str, Any], str, str, float | None], dict[str, Any]
    ]
    | None = None,
    place_motion_runner: Callable[
        [dict[str, Any], dict[str, Any], np.ndarray, float, float | None],
        dict[str, Any],
    ]
    | None = None,
) -> dict[str, Any]:
    if CARGO_STATUS_CONTEXT is None:
        raise RuntimeError("Cargo status context is required for cargo modes.")
    context = CARGO_STATUS_CONTEXT
    slot = context.slot
    slot_runner = slot_motion_runner or perform_cargo_slot_motion
    place_runner = place_motion_runner or perform_cargo_place_motion
    validate_cargo_slot_workspace(grasp_config, cargo_config, slot)
    destination_target: np.ndarray | None = None
    destination_tool_angle: float | None = None
    if context.mode == "slot_to_place":
        runtime_target = grasp_config.get("runtime_place_target_mm")
        platform_id = grasp_config.get("cargo_platform_id")
        if runtime_target is not None:
            destination_target = np.asarray(runtime_target, dtype=np.float64)
        elif platform_id is not None:
            if isinstance(platform_id, bool) or int(platform_id) not in (1, 2):
                raise CargoConfigError("cargo_platform_id must be 1 or 2.")
            platform_id = int(platform_id)
            destination_target = validate_cargo_platform_workspace(
                grasp_config,
                cargo_config,
                platform_id,
            )
            destination_tool_angle = float(
                cargo_config["platforms"][str(platform_id)]["tool_angle_rad"]
            )
        else:
            raise CargoConfigError("slot_to_place has no destination target.")
        if (
            destination_target is None
            or destination_target.shape != (3,)
            or not np.all(np.isfinite(destination_target))
        ):
            raise CargoConfigError(
                "slot_to_place destination must contain three finite coordinates."
            )
        destination_errors = workspace_errors(
            grasp_config,
            destination_target,
            np.zeros(3, dtype=np.float64),
        )
        if destination_errors:
            raise CargoConfigError(
                "slot_to_place destination is outside the configured workspace: "
                + "; ".join(destination_errors)
            )
        if _is_state06_platform_exchange():
            validate_state06_post_release_lift_workspace(
                grasp_config,
                cargo_config,
                destination_target,
            )
        elif _is_state08_final_delivery():
            validate_state08_post_release_lift_workspace(
                grasp_config,
                cargo_config,
                destination_target,
            )

    cargo_update(
        "ASSUME_SLOT_EMPTY"
        if context.mode == "external_to_slot"
        else "ASSUME_SLOT_OCCUPIED",
        gripper_state_assumed="empty",
        arm_safe_for_locomotion_assumed=False,
    )

    if context.mode == "external_to_slot":
        cargo_update(
            "CAPTURE_EXTERNAL",
            gripper_state_assumed="unknown",
            arm_safe_for_locomotion_assumed=False,
        )
        capture_config = copy.deepcopy(grasp_config)
        capture_config["mode"] = "execute"
        capture_result = _run_legacy_cargo_subtask(capture_config, legacy_runner)
        _mark_cargo_motion_started()
        validate_marker_id(
            capture_result.get("marker_id", 0),
            "external_to_slot returned marker_id",
        )
        vacated_target: list[float] | None = None
        if context.capture_vacated_target:
            vacated_target = _cargo_target_from_result(capture_result, "target_mm")
            vacated_target[2] += float(
                cargo_config["state06"]["vacated_target_height_compensation_mm"]
            )
        if "home_hand_deg" not in capture_result:
            raise RuntimeError("external_to_slot capture did not return home_hand_deg.")
        captured_hand_rad = _cargo_hand_angle(
            math.radians(float(capture_result["home_hand_deg"])),
            "external_to_slot home_hand_deg",
        )
        context.update(
            vacated_place_target_mm=vacated_target,
            gripper_state_assumed="holding",
        )
        cargo_update(
            "STORE_SLOT",
            gripper_state_assumed="holding",
            arm_safe_for_locomotion_assumed=False,
        )
        slot_result = slot_runner(
            grasp_config,
            cargo_config,
            slot,
            "store",
            captured_hand_rad,
        )
        if slot_result.get("gripper_state_assumed") != "empty":
            raise RuntimeError(
                "Cargo slot store did not finish with gripper_state_assumed=empty."
            )
        context.update(
            phase="COMPLETE",
            gripper_state_assumed="empty",
            destination_assumed=True,
            source_empty_assumed=False,
            arm_safe_for_locomotion_assumed=not _is_state06_store_handoff(),
            message="",
        )
        result: dict[str, Any] = {}
        if vacated_target is not None:
            result["vacated_place_target_mm"] = vacated_target
        return result

    cargo_update(
        "PICKUP_SLOT",
        gripper_state_assumed="empty",
        arm_safe_for_locomotion_assumed=False,
    )
    use_shared_serial = (
        slot_motion_runner is None
        and place_motion_runner is None
        and _is_continuous_slot_to_place()
    )
    with ExitStack() as serial_stack:
        shared_robot: RoArmSerial | None = None
        if use_shared_serial:
            shared_startup_settle_s = (
                float(cargo_config["state06"]["slot_action_settle_s"])
                if _is_state06_platform_exchange()
                else None
            )
            shared_robot = serial_stack.enter_context(
                _cargo_serial_scope(
                    grasp_config,
                    startup_settle_s=shared_startup_settle_s,
                )
            )
            print(
                "[cargo][serial] keeping one connection open for slot pickup and place",
                flush=True,
            )
            pickup_result = perform_cargo_slot_motion(
                grasp_config,
                cargo_config,
                slot,
                "pickup",
                None,
                shared_robot=shared_robot,
            )
        else:
            pickup_result = slot_runner(
                grasp_config,
                cargo_config,
                slot,
                "pickup",
                None,
            )
        _mark_cargo_motion_started()
        if pickup_result.get("gripper_state_assumed") != "holding":
            raise RuntimeError(
                "Cargo slot pickup did not finish with gripper_state_assumed=holding."
            )
        pickup_hand = _cargo_hand_angle(
            pickup_result.get("hand_rad"),
            "cargo slot pickup hand_rad",
        )
        cargo_update(
            "PLACE_DESTINATION",
            gripper_state_assumed="holding",
            arm_safe_for_locomotion_assumed=False,
        )
        if destination_target is None:
            raise RuntimeError("slot_to_place has no destination target.")
        if use_shared_serial:
            if shared_robot is None:
                raise RuntimeError("Shared cargo serial connection was not initialized.")
            place_result = perform_cargo_place_motion(
                grasp_config,
                cargo_config,
                destination_target,
                pickup_hand,
                destination_tool_angle,
                shared_robot=shared_robot,
            )
        else:
            place_result = place_runner(
                grasp_config,
                cargo_config,
                destination_target,
                pickup_hand,
                destination_tool_angle,
            )
        if place_result.get("gripper_state_assumed") != "empty":
            raise RuntimeError(
                "Cargo timed place did not finish with gripper_state_assumed=empty."
            )
    context.update(
        phase="COMPLETE",
        gripper_state_assumed="empty",
        destination_assumed=True,
        source_empty_assumed=True,
        arm_safe_for_locomotion_assumed=True,
        message="",
    )
    return {"mode": context.mode}


def run(config: dict[str, Any]) -> dict[str, Any]:
    requested_mode = str(config.get("mode", "execute"))
    if requested_mode == INTERNAL_CARGO_STOW_MODE:
        cargo_config = config.get("_cargo_config")
        if not isinstance(cargo_config, dict):
            raise CargoConfigError(
                "Validated cargo config was not supplied to cargo_stow mode."
            )
        return run_cargo_stow(
            config,
            cargo_config,
            str(config.get("_cargo_stow_hand_state", "")),
        )
    if requested_mode in CARGO_MODES:
        cargo_config = config.get("_cargo_config")
        if not isinstance(cargo_config, dict):
            raise CargoConfigError("Validated cargo config was not supplied to cargo mode.")
        return run_cargo_task(config, cargo_config)
    if requested_mode not in {
        "observe_only",
        "localize_only",
        "execute",
        "grasp",
        "place",
        "plan_place",
        "discard",
        "home",
    }:
        raise RuntimeError(
            "Unsupported mode: "
            f"{requested_mode}. Valid: execute, grasp, place, plan_place, discard, "
            "localize_only, observe_only, home, cargo_stow"
        )
    mode = "execute" if requested_mode == "grasp" else requested_mode
    is_place = mode == "place"
    is_plan_place = mode == "plan_place"
    is_discard = mode == "discard"
    is_home = mode == "home"
    skips_camera = is_place or is_discard or is_home
    configure_marker_ids(config)
    marker = section(config, "marker")
    camera = section(config, "camera")
    motion = section(config, "motion")
    localization = section(config, "localization")
    target_config = section(config, "target")
    mount_yaw_deg = arm_mount_base_yaw_deg(config)
    place_offset = target_offset(target_config, "place_offset_b_mm")
    close_delta = float(motion["grip_close_delta_deg"])
    base_turn_deg = float(config.get("base_turn_deg", 0.0))
    base_target_deg = config.get("base_target_deg")
    if base_target_deg is not None:
        base_target_deg = float(base_target_deg)
    home_hand_deg = config.get("home_hand_deg")
    if home_hand_deg is not None:
        home_hand_deg = float(home_hand_deg)
    post_grasp_pose = config.get("post_grasp_pose_deg")
    if post_grasp_pose is not None:
        if not isinstance(post_grasp_pose, (list, tuple)) or len(post_grasp_pose) != 5:
            raise RuntimeError("post_grasp_pose_deg must contain base, shoulder, elbow, speed, acc.")
        post_grasp_pose = [float(value) for value in post_grasp_pose]
    place_target = None
    if is_place:
        if "runtime_place_target_mm" in config:
            place_target = np.asarray(config["runtime_place_target_mm"], dtype=np.float64)
            if place_target.shape != (3,) or not np.all(np.isfinite(place_target)):
                raise RuntimeError("--place-target-mm must contain three finite numbers.")
            print(f"[place] target selected from CLI --place-target-mm: {place_target.tolist()}", flush=True)
        else:
            place_target = place_target_for_base(base_target_deg)
            if place_target is not None:
                print(
                    f"[place] target selected from base_target_deg={base_target_deg:.1f}: "
                    f"{place_target.tolist()}",
                    flush=True,
                )
            else:
                if "place_target_mm" not in target_config:
                    raise RuntimeError(
                        "target.place_target_mm is required when base_target_deg is not 0 or 180."
                    )
                place_target = vec(target_config, "place_target_mm", 3)
    if close_delta < 0.0 or close_delta > float(motion["max_safe_grip_close_delta_deg"]):
        raise RuntimeError("Configured gripper close delta is outside its safe range.")
    serial_startup_settle_s = float(config.get("serial_startup_settle_s", 2.0))
    if not math.isfinite(serial_startup_settle_s) or serial_startup_settle_s < 0.0:
        raise RuntimeError("serial_startup_settle_s must be a non-negative number.")

    print("[stage 5] resolving devices", flush=True)
    camera_device = "<skipped>"
    if not skips_camera:
        camera_device = resolve_device(
            str(config.get("camera_device", "")),
            ["/dev/v4l/by-id/*-video-index0"],
            ["/dev/video*"],
            "camera",
        )
    serial_device = resolve_device(
        str(config.get("serial_device", "")),
        ["/dev/serial/by-id/*"],
        ["/dev/ttyUSB*", "/dev/ttyACM*"],
        "serial",
    )
    camera_matrix = None
    distortion = None
    detector = None
    cap = None
    if skips_camera:
        if is_home:
            reason = "home pose"
        elif is_discard:
            reason = "timeout discard"
        else:
            reason = "direct placement"
        print(f"[stage 6] {mode} mode: skipping arm camera for {reason}", flush=True)
        print(f"[startup] mode={mode} camera=<skipped> serial={serial_device}", flush=True)
    else:
        camera_matrix = vec(camera, "matrix", 9).reshape(3, 3)
        distortion = vec(camera, "distortion", 5)
        detector = make_detector(str(marker["dictionary"]))
        print(f"[stage 6] opening arm camera: {camera_device}", flush=True)
        cap = open_camera(
            camera_device,
            int(camera["width"]),
            int(camera["height"]),
            int(camera.get("fps", 30)),
            str(camera.get("fourcc", "MJPG")),
            int(camera.get("buffer_size", 1)),
            camera,
        )
        print(f"[startup] mode={mode} camera={camera_device} serial={serial_device}", flush=True)
    print(f"[config] arm_mount.base_yaw_deg={mount_yaw_deg:.3f}", flush=True)
    print(f"[config] initial_pose_deg={section(motion, 'initial_pose_deg')}", flush=True)
    if is_home:
        print(f"[config] home_pose_deg={section(motion, 'home_pose_deg')}", flush=True)
    if is_discard:
        if "discard_pose_deg" in motion:
            print(f"[config] discard_pose_deg={section(motion, 'discard_pose_deg')}", flush=True)
        else:
            print("[config][warning] discard_pose_deg missing; home_pose_deg will be used", flush=True)
    if not skips_camera:
        print("[preview] arm camera opened; preparing startup preview", flush=True)

    def refresh_startup_preview(phase: str) -> Callable[[], None]:
        if cap is None or detector is None or camera_matrix is None or distortion is None:
            return lambda: None
        return lambda: show_startup_preview(
            cap,
            detector,
            config,
            camera_matrix,
            distortion,
            phase,
        )

    sends_motion = mode != "observe_only"
    place_hand: float | None = None
    final_home_hand_deg: float | None = None
    try:
        if not skips_camera:
            print("[stage 6] opening arm-camera startup preview", flush=True)
            show_startup_preview(
                cap,
                detector,
                config,
                camera_matrix,
                distortion,
                "camera ready",
            )
        print(f"[stage 7] opening RoArm serial: {serial_device}", flush=True)
        with RoArmSerial(serial_device, int(config["serial_baudrate"])) as robot:
            try:
                write_status("running", phase="INIT", mode=mode)
                if serial_startup_settle_s > 0.0:
                    print(
                        "[serial] waiting "
                        f"{serial_startup_settle_s:.2f}s for the ESP32 UART to become ready",
                        flush=True,
                    )
                    sleep_checked(
                        serial_startup_settle_s,
                        refresh_startup_preview("waiting for ESP32 UART"),
                    )
                    robot.read_lines(0.05)
                if is_home:
                    command = move_to_home_pose(robot, motion, localization, home_hand_deg, config)
                    result = {
                        "mode": mode,
                        "home_hand_deg": round(float(command["h"]), 3),
                    }
                    write_status("success", **result)
                    print("[result] home pose worker completed successfully", flush=True)
                    return result

                if is_discard:
                    print("[stage 8] preserving current hand angle for discard", flush=True)
                    feedback = read_feedback(
                        robot,
                        max(float(localization["feedback_timeout_s"]), 1.0),
                        max(int(localization["feedback_retries"]), 10),
                    )
                    current_hand = feedback[3]
                    if current_hand is None:
                        raise RuntimeError(
                            "Discard mode requires hand feedback to preserve the held item before release."
                        )
                    current_hand_deg = math.degrees(current_hand)
                    print(
                        "[discard] current hand angle "
                        f"{current_hand_deg:.2f}deg; moving to discard pose before release",
                        flush=True,
                    )
                    move_to_discard_pose(robot, motion, localization, current_hand_deg, config)
                    print("[discard] opening hand to drop item", flush=True)
                    robot.send(open_hand_command(motion))
                    sleep_checked(float(motion["grip_settle_s"]))
                    open_hand_deg = math.degrees(float(motion["open_hand_rad"]))
                    result = {
                        "mode": mode,
                        "home_hand_deg": round(float(open_hand_deg), 3),
                    }
                    write_status("success", **result)
                    print("[result] discard worker completed successfully", flush=True)
                    return result

                if sends_motion:
                    if is_place:
                        print("[stage 8] preserving current grasp pose for place", flush=True)
                        feedback_timeout_s = max(float(localization["feedback_timeout_s"]), 1.0)
                        feedback_retries = max(int(localization["feedback_retries"]), 10)
                        feedback = read_feedback(
                            robot,
                            feedback_timeout_s,
                            feedback_retries,
                        )
                        current_base_deg = math.degrees(feedback[0])
                        current_logical_base_deg = arm_to_logical_base_deg(config, current_base_deg)
                        current_shoulder_deg = math.degrees(feedback[1])
                        current_elbow_deg = math.degrees(feedback[2])
                        place_hand = feedback[3]
                        if place_hand is None:
                            raise RuntimeError(
                                "Place mode requires hand feedback to preserve the closed gripper."
                            )
                        current_hand_deg = math.degrees(place_hand)
                        print(
                            "[place] current grasp pose deg: "
                            f"b_arm={current_base_deg:.2f}, b_logical={current_logical_base_deg:.2f}, "
                            f"s={current_shoulder_deg:.2f}, "
                            f"e={current_elbow_deg:.2f}, h={current_hand_deg:.2f}",
                            flush=True,
                        )
                        if base_target_deg is not None or base_turn_deg != 0.0:
                            if base_target_deg is None:
                                base_target_deg = current_logical_base_deg + base_turn_deg
                            command = initial_pose_command(
                                motion,
                                current_hand_deg,
                                base_deg=logical_to_arm_base_deg(config, base_target_deg),
                                shoulder_deg=current_shoulder_deg,
                                elbow_deg=current_elbow_deg,
                            )
                            print(
                                f"[place] rotating base while preserving grasp pose: "
                                f"base_target_logical_deg={base_target_deg:.1f}, "
                                f"base_target_arm_deg={float(command['b']):.1f}, "
                                f"s={current_shoulder_deg:.1f}, e={current_elbow_deg:.1f}, "
                                f"h={current_hand_deg:.1f}",
                                flush=True,
                            )
                            robot.send(command)
                            sleep_checked(float(motion["initial_settle_s"]))
                    else:
                        if cap is None or detector is None or camera_matrix is None or distortion is None:
                            raise RuntimeError("Arm camera is required outside place mode.")
                        preserve_hand_deg = None
                        if is_plan_place:
                            feedback = read_feedback(
                                robot,
                                max(float(localization["feedback_timeout_s"]), 1.0),
                                max(int(localization["feedback_retries"]), 5),
                            )
                            if feedback[3] is None:
                                raise RuntimeError("plan_place requires hand feedback to preserve the held item.")
                            preserve_hand_deg = math.degrees(feedback[3])
                            print(
                                f"[plan_place] preserving current hand angle {preserve_hand_deg:.2f}deg",
                                flush=True,
                            )
                        if is_plan_place:
                            print("[stage 8] sending and confirming plan_place observe pose", flush=True)
                            move_to_plan_place_pose(
                                robot,
                                config,
                                motion,
                                localization,
                                refresh_startup_preview("moving to plan_place observe pose"),
                                preserve_hand_deg,
                            )
                        else:
                            print("[stage 8] sending and confirming initial pose", flush=True)
                            move_to_initial_pose(
                                robot,
                                motion,
                                localization,
                                refresh_startup_preview("moving to initial pose"),
                                preserve_hand_deg,
                                config,
                            )
                        if not is_plan_place:
                            robot.send(open_hand_command(motion))
                            sleep_checked(float(motion["open_hand_settle_s"]))
                        if mode == "execute":
                            prepare_marker_for_scan(
                                robot,
                                cap,
                                detector,
                                config,
                                camera_matrix,
                                distortion,
                                preserve_hand_deg,
                            )
                        elif is_plan_place:
                            prepare_marker_for_scan(
                                robot,
                                cap,
                                detector,
                                config,
                                camera_matrix,
                                distortion,
                                preserve_hand_deg,
                                True,
                            )
                        if is_plan_place:
                            if preserve_hand_deg is None:
                                raise RuntimeError("plan_place vertical align requires preserved hand angle.")
                            plan_place_vertical_align(
                                robot,
                                cap,
                                detector,
                                config,
                                camera_matrix,
                                distortion,
                                preserve_hand_deg,
                            )
                        scan_and_center(robot, cap, detector, config, camera_matrix, distortion)
                else:
                    print("[mode] observe_only: no arm movement commands will be sent", flush=True)

                if is_place:
                    target = np.asarray(place_target, dtype=np.float64)
                    stddev = np.zeros(3, dtype=np.float64)
                    errors = workspace_errors(config, target, stddev)
                    if errors:
                        raise RuntimeError("Direct place target validation failed: " + "; ".join(errors))
                    if place_hand is not None:
                        hand = place_hand
                    else:
                        try:
                            hand = read_feedback(
                                robot,
                                float(localization["feedback_timeout_s"]),
                                int(localization["feedback_retries"]),
                            )[3]
                        except RuntimeError as exc:
                            print(f"[place][warning] could not read hand feedback: {exc}", flush=True)
                            hand = None
                    print(f"[place] direct target mm: {target.round(3).tolist()}", flush=True)
                else:
                    target, stddev, hand = localize(
                        robot, cap, detector, config, camera_matrix, distortion
                    )

                if is_plan_place:
                    marker_length_mm = float(marker["length_mm"])
                    observation = None
                    for retry_index in range(20):
                        candidate_observation = detect_marker(
                            cap,
                            detector,
                            active_marker_ids(config),
                            marker_length_mm,
                            camera_matrix,
                            distortion,
                        )
                        lock_observed_marker_id(config, candidate_observation, "plan_place re-detect")
                        if candidate_observation.transform_c_marker is not None:
                            observation = candidate_observation
                            if retry_index > 0:
                                print(
                                    f"[plan_place] re-detected target marker after {retry_index + 1} frames",
                                    flush=True,
                                )
                            break
                        sleep_checked(0.03)
                    if observation is None:
                        raise RuntimeError("plan_place could not re-detect target marker after localization.")
                    # localize() returns the grasp target (marker center + configured grasp offset).
                    # For safe placement, plan around the observed object's marker center instead.
                    marker_center_target = target - target_offset(target_config, "grasp_offset_b_mm")
                    plan = plan_safe_place_from_observation(
                        config,
                        observation,
                        marker_length_mm,
                        marker_center_target,
                    )
                    selected = plan["selected"]
                    place_target = np.asarray(selected["place_target_mm"], dtype=np.float64)
                    place_target += place_offset
                    place_target += plan_place_side_offset(target_config, str(selected["side"]))
                    result = {
                        "marker_id": int(marker["id"]),
                        "target_mm": [round(float(value), 3) for value in target],
                        "stddev_mm": [round(float(value), 3) for value in stddev],
                        "mode": mode,
                        "place_target_mm": [round(float(value), 3) for value in place_target],
                        "place_side": selected["side"],
                        "black_ratio": round(float(selected["black_ratio"]), 4),
                        "place_plan": plan,
                    }
                    write_status("success", **result)
                    print(
                        "[plan_place] selected "
                        f"{selected['side']} ROI black={float(selected['black_ratio']):.3f} "
                        f"target={[round(float(value), 3) for value in place_target]}",
                        flush=True,
                    )
                    return result

                if mode in ("execute", "place"):
                    # ??place mode: hand stays closed (holding item), no open_hand before move
                    if not is_place:
                        robot.send(open_hand_command(motion))
                        sleep_checked(float(motion["open_hand_settle_s"]))
                        try:
                            refreshed_hand = read_feedback(
                                robot,
                                float(localization["feedback_timeout_s"]),
                                3,
                            )[3]
                            if refreshed_hand is not None:
                                hand = refreshed_hand
                        except RuntimeError:
                            pass
                    if hand is None:
                        hand = float(motion["open_hand_rad"])
                    if is_place:
                        runtime_tool_angle = config.get("runtime_tool_angle_rad")
                        if runtime_tool_angle is not None:
                            runtime_tool_angle = float(runtime_tool_angle)
                        command = target_move_command(
                            config,
                            target,
                            float(hand),
                            float(motion["speed"]),
                            tool_angle_rad=runtime_tool_angle,
                        )
                        print(
                            "[place] sending target move: "
                            f"logical={target.round(3).tolist()} "
                            f"arm={[command['x'], command['y'], command['z']]}",
                            flush=True,
                        )
                        robot.send(command)
                        wait_for_place_release_settle(robot, motion, localization)
                        # Place mode: release only after the target motion has settled.
                        print("[place] opening hand to release item", flush=True)
                        robot.send(open_hand_command(motion))
                        sleep_checked(float(motion["grip_settle_s"]))
                        open_hand_deg = math.degrees(float(motion["open_hand_rad"]))
                        final_home_hand_deg = open_hand_deg
                        if post_place_lift_delta_deg(motion) is not None:
                            feedback = read_feedback(
                                robot,
                                max(float(localization["feedback_timeout_s"]), 1.0),
                                max(int(localization["feedback_retries"]), 5),
                            )
                            lift_command = post_place_lift_command(
                                motion,
                                feedback,
                                open_hand_deg,
                            )
                            if lift_command is not None:
                                current_elbow_deg = math.degrees(feedback[2])
                                print(
                                    "[place] post-place lift: "
                                    f"current e={current_elbow_deg:.1f}, "
                                    f"target e={float(lift_command['e']):.1f}, "
                                    f"delta={float(lift_command['e']) - current_elbow_deg:.1f}; "
                                    "gripper stays open",
                                    flush=True,
                                )
                                robot.send(lift_command)
                                sleep_checked(float(motion.get("post_place_lift_settle_s", 1.0)))
                    else:
                        command = target_move_command(
                            config,
                            target,
                            float(hand),
                            float(motion["speed"]),
                        )
                        print(
                            "[execute] sending target move: "
                            f"logical={target.round(3).tolist()} "
                            f"arm={[command['x'], command['y'], command['z']]}",
                            flush=True,
                        )
                        robot.send(command)
                        sleep_checked(float(motion["target_move_settle_s"]))
                        # execute mode: close hand to GRIP item
                        grip_hand = float(hand) + math.radians(close_delta)
                        if grip_hand < 0.0 or grip_hand > math.pi:
                            raise RuntimeError(
                                "Gentle grip target is outside the safe hand range [0, pi]."
                            )
                        robot.send({"T": 106, "cmd": round(grip_hand, 6), "spd": 0, "acc": 0})
                        sleep_checked(float(motion["grip_settle_s"]))
                        final_home_hand_deg = math.degrees(grip_hand)
                        if post_grasp_pose is not None:
                            base_deg, shoulder_deg, elbow_deg, speed, acc = post_grasp_pose
                            print(
                                "[execute] moving to post-grasp pose: "
                                f"b={base_deg:.1f}, s={shoulder_deg:.1f}, e={elbow_deg:.1f}, "
                                f"spd={speed:.0f}, acc={acc:.0f}; gripper stays closed",
                                flush=True,
                            )
                            robot.send(
                                mounted_initial_pose_command(
                                    config,
                                    motion,
                                    math.degrees(grip_hand),
                                    base_deg=base_deg,
                                    shoulder_deg=shoulder_deg,
                                    elbow_deg=elbow_deg,
                                    speed=speed,
                                    acc=acc,
                                )
                            )
                            sleep_checked(float(motion["return_settle_s"]))
                        elif post_grasp_lift_delta_deg(motion) is not None:
                            feedback = read_feedback(
                                robot,
                                max(float(localization["feedback_timeout_s"]), 1.0),
                                max(int(localization["feedback_retries"]), 5),
                            )
                            lift_command = post_grasp_lift_command(
                                motion,
                                feedback,
                                math.degrees(grip_hand),
                            )
                            if lift_command is not None:
                                current_elbow_deg = math.degrees(feedback[2])
                                print(
                                    "[execute] post-grasp lift: "
                                    f"current e={current_elbow_deg:.1f}, "
                                    f"target e={float(lift_command['e']):.1f}, "
                                    f"delta={float(lift_command['e']) - current_elbow_deg:.1f}; "
                                    "gripper stays closed",
                                    flush=True,
                                )
                                robot.send(lift_command)
                                sleep_checked(float(motion.get("post_grasp_lift_settle_s", 1.0)))
                elif mode == "localize_only":
                    open_hand = float(motion["open_hand_rad"])
                    robot.send(open_hand_command(motion))
                    robot.send(mounted_initial_pose_command(config, motion, math.degrees(open_hand)))
                    sleep_checked(float(motion["return_settle_s"]))

                result = {
                    "marker_id": int(marker["id"]),
                    "target_mm": [round(float(value), 3) for value in target],
                    "stddev_mm": [round(float(value), 3) for value in stddev],
                    "mode": mode,
                }
                if final_home_hand_deg is not None:
                    result["home_hand_deg"] = round(float(final_home_hand_deg), 3)
                write_status("success", **result)
                print("[result] grasp worker completed successfully", flush=True)
                return result
            finally:
                if sends_motion:
                    try:
                        robot.send(scan_command(section(config, "scan"), 0))
                    except Exception as exc:
                        print(f"[cleanup] could not send base stop: {exc}", flush=True)
    finally:
        if cap is not None:
            cap.release()
            if bool(section(config, "preview")["enabled"]):
                cv2.destroyAllWindows()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--result", required=True, type=Path)
    parser.add_argument(
        "--mode",
        default=None,
        choices=[
            "execute",
            "grasp",
            "place",
            "plan_place",
            "discard",
            "localize_only",
            "observe_only",
            "home",
            "external_to_slot",
            "slot_to_place",
            "cargo_stow",
        ],
        help=(
            "Override config mode. 'place' = release item at target; "
            "'execute'/'grasp' = grip item at target; "
            "'plan_place' = find a safe black ROI for placement; "
            "'discard' = move to discard pose, then open hand; "
            "'home' = move to motion.home_pose_deg; "
            "cargo composite modes require --task-id, --cargo-config and --slot; "
            "'cargo_stow' requires --cargo-config and --stow-hand-state."
        ),
    )
    parser.add_argument("--task-id", default=None,
                        help="Required unique task id for cargo composite modes.")
    parser.add_argument("--cargo-config", type=Path, default=DEFAULT_CARGO_CONFIG_PATH,
                        help="Cargo storage calibration JSON for composite modes.")
    parser.add_argument("--slot", choices=["A", "B"], default=None,
                        help="Cargo storage slot for composite modes.")
    parser.add_argument("--platform-id", choices=[1, 2], default=None, type=int,
                        help="Final platform destination for slot_to_place.")
    parser.add_argument("--capture-vacated-target", action="store_true",
                        help="Return the height-compensated vacated target for State06 external_to_slot.")
    parser.add_argument("--base-turn-deg", default=0.0, type=float,
                        help="Extra base angle in degrees before place-mode localization.")
    parser.add_argument("--base-target-deg", default=None, type=float,
                        help="Absolute base angle in degrees before place-mode localization.")
    parser.add_argument("--marker-id", default=None, type=int,
                        help="Runtime override for marker.id without editing the shared config.")
    parser.add_argument("--place-target-mm", nargs=3, type=float, default=None,
                        metavar=("X", "Y", "Z"),
                        help="Runtime direct place target in base-frame millimeters.")
    parser.add_argument("--post-grasp-pose-deg", nargs=5, type=float, default=None,
                        metavar=("BASE", "SHOULDER", "ELBOW", "SPEED", "ACC"),
                        help="Optional execute-mode post-grasp pose in degrees plus speed/acc.")
    parser.add_argument("--post-grasp-lift-elbow-delta-deg", default=None, type=float,
                        help="Optional execute-mode relative elbow lift after closing the gripper.")
    parser.add_argument("--home-hand-deg", default=None, type=float,
                        help="Optional hand angle override for --mode home.")
    parser.add_argument(
        "--stow-hand-state",
        choices=["empty", "holding"],
        default=None,
        help=(
            "Required by --mode cargo_stow. Select empty_hand_rad or "
            "pickup_hand_rad from the cargo configuration."
        ),
    )
    return parser.parse_args()


def cargo_context_from_args(args: argparse.Namespace, mode: str) -> CargoStatusContext:
    task_id = "" if args.task_id is None else str(args.task_id).strip()
    if not task_id:
        raise RuntimeError(f"{mode} requires --task-id.")
    if len(task_id) > 128 or any(
        character not in CARGO_TASK_ID_CHARS for character in task_id
    ):
        raise RuntimeError(
            "--task-id must be at most 128 characters using letters, digits, '.', '_', ':' or '-'."
        )
    if args.slot not in CARGO_SLOTS:
        raise RuntimeError(f"{mode} requires --slot A or --slot B.")

    if mode == "external_to_slot":
        capture_vacated_target = bool(getattr(args, "capture_vacated_target", False))
        if capture_vacated_target and args.slot != "B":
            raise RuntimeError(
                "--capture-vacated-target is reserved for State06 external_to_slot --slot B."
            )
        if args.marker_id is not None:
            raise RuntimeError(
                "Cargo modes use any-marker localization and do not accept --marker-id."
            )
        if args.place_target_mm is not None or args.platform_id is not None:
            raise RuntimeError("external_to_slot does not accept a placement destination.")
        destination = "back_slot_a" if args.slot == "A" else "back_slot_b"
    else:
        capture_vacated_target = False
        if bool(getattr(args, "capture_vacated_target", False)):
            raise RuntimeError("--capture-vacated-target is only valid for external_to_slot.")
        if args.marker_id is not None:
            raise RuntimeError(
                "Cargo modes use any-marker localization and do not accept --marker-id."
            )
        has_point = args.place_target_mm is not None
        has_platform = args.platform_id is not None
        if has_point == has_platform:
            raise RuntimeError(
                "slot_to_place requires exactly one of --place-target-mm or --platform-id."
            )
        if has_point:
            if args.slot != "A":
                raise RuntimeError(
                    "--place-target-mm is reserved for State06 slot_to_place --slot A."
                )
            point = np.asarray(args.place_target_mm, dtype=np.float64)
            if point.shape != (3,) or not np.all(np.isfinite(point)):
                raise RuntimeError("--place-target-mm must contain three finite numbers.")
        destination = (
            "state06_platform"
            if has_point
            else f"final_platform_{int(args.platform_id)}"
        )

    return CargoStatusContext(
        task_id=task_id,
        mode=mode,
        slot=args.slot,
        destination=destination,
        capture_vacated_target=capture_vacated_target,
    )


def main() -> int:
    global RESULT_PATH, CARGO_STATUS_CONTEXT
    args = parse_args()
    RESULT_PATH = args.result
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    heartbeat: CargoHeartbeat | None = None
    try:
        config = load_config(args.config)
        if args.mode is not None:
            config["mode"] = args.mode
            print(f"[config] CLI --mode override: {args.mode}", flush=True)
        selected_mode = str(config.get("mode", "execute"))
        if selected_mode == INTERNAL_CARGO_STOW_MODE:
            if args.stow_hand_state not in CARGO_STOW_HAND_STATES:
                raise RuntimeError(
                    "cargo_stow requires --stow-hand-state empty or holding."
                )
            cargo_config = load_cargo_config(args.cargo_config)
            config["_cargo_config"] = cargo_config
            config["_cargo_stow_hand_state"] = args.stow_hand_state
        elif selected_mode in CARGO_MODES:
            if args.stow_hand_state is not None:
                raise RuntimeError(
                    "--stow-hand-state is only valid for cargo_stow."
                )
            CARGO_STATUS_CONTEXT = cargo_context_from_args(args, selected_mode)
            write_status("running")
            cargo_config = load_cargo_config(args.cargo_config)
            config["_cargo_config"] = cargo_config
            heartbeat = CargoHeartbeat(float(cargo_config["heartbeat_interval_s"]))
            heartbeat.start()
        elif args.stow_hand_state is not None:
            raise RuntimeError("--stow-hand-state is only valid for cargo_stow.")
        if selected_mode in CARGO_MODES:
            configure_cargo_marker_ids(config)
        else:
            configure_marker_ids(config, args.marker_id)
        config["base_turn_deg"] = args.base_turn_deg
        if args.base_target_deg is not None:
            config["base_target_deg"] = args.base_target_deg
        if args.place_target_mm is not None:
            config["runtime_place_target_mm"] = [float(value) for value in args.place_target_mm]
        if args.platform_id is not None:
            config["cargo_platform_id"] = int(args.platform_id)
        if args.post_grasp_pose_deg is not None:
            config["post_grasp_pose_deg"] = args.post_grasp_pose_deg
        if args.post_grasp_lift_elbow_delta_deg is not None:
            motion = section(config, "motion")
            motion["post_grasp_lift_elbow_delta_deg"] = args.post_grasp_lift_elbow_delta_deg
        if args.home_hand_deg is not None:
            config["home_hand_deg"] = args.home_hand_deg
        print(f"[config] loaded: {args.config.resolve()}", flush=True)
        result = run(config)
        if heartbeat is not None:
            heartbeat.close()
            heartbeat = None
        write_status("success", **result)
        print("[result] grasp worker completed successfully", flush=True)
        return 0
    except Exception as exc:
        if heartbeat is not None:
            heartbeat.close()
            heartbeat = None
        if CARGO_STATUS_CONTEXT is not None:
            CARGO_STATUS_CONTEXT.update(message=str(exc))
        write_status("error", message=str(exc))
        print(f"[ERROR] {exc}", file=sys.stderr, flush=True)
        return 1
    finally:
        if heartbeat is not None:
            heartbeat.close()
        CARGO_STATUS_CONTEXT = None


if __name__ == "__main__":
    raise SystemExit(main())
