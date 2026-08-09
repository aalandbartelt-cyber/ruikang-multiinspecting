#!/usr/bin/env python3
"""Minimal strict-protocol worker used only by ArmTaskClient CTest."""

import argparse
import json
import os
import time
from pathlib import Path


def write_atomic(path: Path, payload: dict) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(payload), encoding="utf-8")
    os.replace(str(temporary), str(path))


def main() -> int:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config")
    parser.add_argument("--mode", required=True)
    parser.add_argument("--task-id", required=True)
    parser.add_argument("--result", type=Path, required=True)
    parser.add_argument("--cargo-config")
    parser.add_argument("--slot", required=True)
    args, _unknown = parser.parse_known_args()

    destination = "back_slot_a" if args.slot == "A" else "back_slot_b"
    write_atomic(
        args.result,
        {
            "schema_version": 3,
            "task_id": args.task_id,
            "status": "running",
            "mode": args.mode,
            "phase": "STALL_AFTER_FIRST_HEARTBEAT",
            "slot": args.slot,
            "destination": destination,
            "state_basis": "unknown",
            "destination_assumed": False,
            "source_empty_assumed": False,
            "gripper_state_assumed": "unknown",
            "arm_safe_for_locomotion_assumed": False,
            "cargo_motion_started": False,
            "heartbeat_unix_ms": int(time.time() * 1000),
            "message": "",
        },
    )
    if args.task_id.startswith("monotonic-regression:"):
        committed = {
            "schema_version": 3,
            "task_id": args.task_id,
            "status": "running",
            "mode": args.mode,
            "phase": "RELEASE_COMMITTED",
            "slot": args.slot,
            "destination": destination,
            "state_basis": "timed_assumption",
            "destination_assumed": True,
            "source_empty_assumed": False,
            "gripper_state_assumed": "empty",
            "arm_safe_for_locomotion_assumed": True,
            "cargo_motion_started": True,
            "heartbeat_unix_ms": int(time.time() * 1000) + 1,
            "message": "",
        }
        write_atomic(args.result, committed)
        time.sleep(0.25)
        committed.update(
            phase="REGRESSED",
            destination_assumed=False,
            gripper_state_assumed="unknown",
            arm_safe_for_locomotion_assumed=False,
            heartbeat_unix_ms=int(time.time() * 1000) + 2,
        )
        write_atomic(args.result, committed)
        time.sleep(2.0)
        return 0
    time.sleep(30.0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
