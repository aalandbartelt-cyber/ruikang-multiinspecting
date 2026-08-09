# Local Check Checklist

Run these commands from `0728/example` unless a command says otherwise.

## Python Worker Checks

- Run the hardware-free worker and cargo-flow tests after any arm change:

  ```powershell
  python -m py_compile arm_grasp_py\roarm_grasp_worker.py arm_grasp_py\test_cargo_grasp_worker.py
  python arm_grasp_py\test_cargo_grasp_worker.py
  python arm_grasp_py\test_roarm_grasp_worker.py config\aruco_grasp_params.json
  ```

- Use this Python 3.8 executable for syntax checks on this Windows machine:

  ```powershell
  $env:PYTHONIOENCODING='utf-8'
  $env:PYTHONUTF8='1'
  & 'C:\Program Files\NVIDIA Corporation\Nsight Systems 2023.4.4\host-windows-x64\python\bin\python.exe' -m py_compile '.\arm_grasp_py\roarm_grasp_worker.py'
  ```

- Do not use the default `python` here for `roarm_grasp_worker.py` checks:
  - `python --version` is `Python 3.6.1`.
  - The worker already uses newer annotation syntax, so Python 3.6 fails before checking edited logic.

- Always set UTF-8 env vars before using the NVIDIA Python. Without them it can fail on this workspace path with:

  ```text
  LookupError: unknown encoding: cp936
  ```

- The NVIDIA Python 3.8 bundled here has no `pip` and no `numpy`, so use it for `py_compile` only, not for importing/running the worker.

## JSON Config Checks

- Validate the grasp config JSON files with PowerShell:

  ```powershell
  Get-Content -Raw -LiteralPath '.\config\aruco_grasp_params.json' | ConvertFrom-Json
  Get-Content -Raw -LiteralPath '.\config\aruco_grasp_params_state06_debug.json' | ConvertFrom-Json
  Get-Content -Raw -LiteralPath '.\config\cargo_storage_params.json' | ConvertFrom-Json
  ```

- For the rotated arm mount change, confirm both configs contain:

  ```json
  "arm_mount": {
    "base_yaw_deg": -90.0
  }
  ```

## C++ Checks

- This Windows environment currently does not have `cmake` on PATH. Running `cmake --build ...` fails with:

  ```text
  cmake : The term 'cmake' is not recognized
  ```

- Treat local C++ build verification as unavailable here unless CMake is installed or the check is run on the robot/Linux build environment.
- Worker/config paths are resolved relative to the `example` directory through `cpp_core/include/common/path_utils.hpp`. This prevents `/tmp/ruikang_state6_plan_place.log` errors like:

  ```text
  Could not read grasp config: config/aruco_grasp_params_state06_debug.json: [Errno 2] No such file or directory
  ```

- On the robot/Linux environment, rebuild after C++ path changes:

  ```bash
  cd 0720/example/cpp_core
  mkdir -p build
  cd build
  cmake ..
  make -j$(nproc)
  ctest --output-on-failure
  ```

- If State06 reaches State07 without moving the arm, first inspect:

  ```bash
  grep -E "STATE_05|STATE_06|marker_identity|DEGRADED|TIMEOUT|ERROR|ARM_CARGO_STOW" /tmp/ruikang_cpp.log
  tail -n 100 /tmp/ruikang_state06_external_b.log
  tail -n 100 /tmp/ruikang_state06_slot_a_platform.log
  tail -n 100 /tmp/ruikang_arm_cargo_stow.log
  ```

- The C++ FSM always uses the dual-slot cargo flow. `RUIKANG_CARGO_FLOW` is ignored, so neither direct `RobotMain` startup nor `run_robot.sh` can switch back to the removed legacy FSM path.
- `DEGRADED_CONTINUE` is diagnostic state, not a global arm-task ban. State06 computes B and A eligibility independently; State08 depends only on committed B cargo, a valid platform tag, and successful shared-arm recovery.
- At the State06 arm station, attempt B first without consulting `candidate_ids`. Cargo capture accepts ArUco IDs 1–4 for localization only, chooses the detection nearest the image center, and never persists the observed ID as cargo identity.
- Run the State06 A branch whenever A is committed in slot A. Use B's `vacated_place_target_mm` only after B's release milestone is committed; otherwise use `state06.fallback_place_target_mm` (currently `[-250, 0, 50]`). Never use an uncommitted transient vacancy coordinate.
- State06's 180-second timeout stops the flow only before the arm-work stage. After arm-work begins, eligible branches finish under independent budgets: 120 seconds for `external_to_slot`, 60 seconds for `slot_to_place`.
- A release milestone is persistent after open-gripper settling: destination is committed, the gripper is empty, and `slot_to_place` also commits an empty source. A later lift/retreat/stow failure must not clear that cargo location.
- Recovery has two paths: known-empty goes directly to empty stow; holding/unknown preserves the holding angle, moves to the public release pose `[-160, 62.5, 76.5]` degrees, opens, then performs empty stow. Only complete recovery success may set the shared gripper/arm to empty/safe.
- State08 runs the eligible B-to-final arm task before aligning to the black line. A shared-arm recovery required before the task returns to the eligible B-to-final branch when recovery succeeds. After the arm task completes, State08 performs line alignment; alignment completion or timeout enters State09. Recovery preserves every already committed cargo location.
- State08 final delivery opens the gripper to `state08.platform_release_hand_rad` (90 degrees), waits for `state08.platform_release_settle_s` without arm motion, then lifts straight up by `state08.post_release_vertical_lift_mm` (60 mm) while preserving the platform tool angle. It waits `state08.post_release_lift_settle_s` before issuing the 90-degree-hand stow command, skips the destination-clearance waypoint, and leaves the gripper at 90 degrees for the remaining states.
- `config/cargo_storage_params.json` contains enabled, low-speed commissioning seed values; they are not measurements of the finished cargo rack. Cargo config schema v6 uses `coordinate_frame=dog_logical`, places A/B at the head-front, and requires the State08 release/lift safety parameters. The strict worker result uses `schema_version=3`, omits `marker_id`, and records `state_basis=timed_assumption`: it does not check slot occupancy, gripper feedback, release feedback, or the real stow pose. For supervised commissioning, support the robot with the emergency stop ready and inspect the strict task result plus `/tmp/ruikang_state05_external_to_slot_a_attempt_*.log`, `/tmp/ruikang_state06_external_b.log`, `/tmp/ruikang_state06_slot_a_platform.log`, and `/tmp/ruikang_state08_dual.log`.
- Commission the front cargo route in this order: clearance points with no cargo, empty A, empty B, loaded A, loaded B, then the complete State05-to-State08 flow. Keep motion slow and the physical emergency stop within reach throughout.
- Before a full run, separately verify the fixed State06 fallback point and the public recovery-release pose at low speed with the dog supported and the emergency stop ready.

## Mechanical Arm Rotation Review Points

- State08 passes logical base targets `0` and `180`; the Python worker applies `arm_mount.base_yaw_deg`. Do not change State08 to `90/270` unless the Python compensation is removed.
- State05/06/07 contain indirect positioning logic for putting the platform into the arm workspace. They do not directly send RoArm coordinates, but field validation should re-check:
  - State05 post-grasp shift/turn and front-camera platform alignment.
  - State06 `SIDE_ALIGN` and `SIDE_SHIFT_RIGHT`.
  - State07 final position before State08 placement.
