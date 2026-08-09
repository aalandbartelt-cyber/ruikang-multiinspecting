// State08: move the State06 transfer cargo from slot B to the final platform,
// then align the dog to the black line before entering State09. Eligibility is
// local to B, the memorized platform tag and the recoverable shared arm; the
// informational global degraded flag never gates this branch.
#include "fsm/states/state_08_place_plat.hpp"

#include "common/cargo_state.hpp"
#include "common/config.hpp"
#include "common/path_utils.hpp"
#include "fsm/state_machine.hpp"
#include "fsm/states/state_09_end_obs.hpp"

#include <fstream>
#include <iostream>
#include <string>

namespace ruikang {
namespace fsm {

namespace {

constexpr float kSlotToPlaceBudgetSeconds = 60.0f;

bool isValidPlatformTag(int tag) {
    return tag == 1 || tag == 2;
}

int loadPlatformOverride(const std::string& path, bool& valid_file) {
    valid_file = false;
    std::ifstream stream(path);
    if (!stream) {
        return 0;
    }

    int value = 0;
    std::string trailing;
    if (!(stream >> value) || (stream >> trailing) ||
        (value != 0 && value != 1 && value != 2)) {
        return 0;
    }

    valid_file = true;
    return value;
}

} // namespace

State08PlacePlat::~State08PlacePlat() {
    cargo_task_.cancelAndWait(nullptr);
}

void State08PlacePlat::enter(StateMachine* sm) {
    std::cout << "\n[FSM] >>> enter STATE_08: place platform"
              << " cargo flow=dual_slot (fixed)" << std::endl;

    retry_count_ = 0;
    task_started_ = false;
    task_pre_gripper_empty_ = false;
    task_pre_arm_safe_ = false;
    task_cancel_requested_ = false;
    recovery_known_empty_ = false;
    recovery_resume_task_ = false;
    phase_ = Phase::MOVE_B_TO_FINAL;
    phase_start_ = std::chrono::steady_clock::now();
    align_cycle_start_ = phase_start_;
    align_turning_ = false;
    align_dir_ = 0.0f;

    if (!sm || !sm->robot_driver) return;
    sm->robot_driver->move(0, 0, 0);

    // Field override is deliberately consumed only when State08 starts.  State05
    // still performs its normal alignment/voting, while a value of 1 or 2 can
    // replace that result before any State08 branch or arm task reads it.
    const int vision_tag = sm->memorized_tag;
    const std::string override_path =
        common::resolveExamplePath("platform_override.txt");
    bool override_file_valid = false;
    const int platform_override =
        loadPlatformOverride(override_path, override_file_valid);
    if (!override_file_valid) {
        std::cerr << "[STATE_08][PLATFORM_OVERRIDE] missing/invalid file: "
                  << override_path << "; fallback to 0(auto)" << std::endl;
    }
    if (platform_override == 1 || platform_override == 2) {
        sm->memorized_tag = platform_override;
    }
    std::cout << "[STATE_08][PLATFORM_SELECT] override=" << platform_override
              << " vision=" << vision_tag
              << " effective=" << sm->memorized_tag
              << " source="
              << ((platform_override == 1 || platform_override == 2)
                      ? "manual_override" : "vision")
              << std::endl;

    std::cout << "[FSM] memorized_tag=" << sm->memorized_tag
              << " (" << (sm->memorized_tag == 1 ? "tag1/left" :
                           sm->memorized_tag == 2 ? "tag2/right" : "unknown")
              << ")" << std::endl;

    const auto& item = sm->cargo.state6_item;
    const bool b_eligible =
        item.basis == common::CargoStateBasis::TIMED_ASSUMPTION &&
        item.location == common::CargoLocation::BACK_SLOT_B;
    const bool tag_eligible = isValidPlatformTag(sm->memorized_tag);
    if (!b_eligible || !tag_eligible) {
        std::cerr << "[FSM][STATE_08] B branch ineligible: B="
                  << (b_eligible ? "valid" : "absent/unknown")
                  << " tag=" << (tag_eligible ? "valid" : "invalid")
                  << std::endl;
        if (!sm->cargo.gripper_empty_assumed ||
            !sm->cargo.arm_safe_for_locomotion_assumed) {
            beginRecovery(
                sm,
                "ineligible B branch still requires shared-arm recovery",
                sm->cargo.gripper_empty_assumed,
                false
            );
        } else {
            enterAlignment();
        }
        return;
    }

    if (!sm->cargo.gripper_empty_assumed ||
        !sm->cargo.arm_safe_for_locomotion_assumed) {
        beginRecovery(
            sm,
            "valid B cargo requires shared-arm recovery before final placement",
            sm->cargo.gripper_empty_assumed,
            true
        );
        return;
    }

    std::cout << "[FSM][STATE_08] slot B -> final platform "
              << sm->memorized_tag << " marker_identity=disabled" << std::endl;
}

void State08PlacePlat::execute(StateMachine* sm) {
    if (!sm || !sm->robot_driver) return;

    const auto now = std::chrono::steady_clock::now();

    if (phase_ == Phase::MOVE_B_TO_FINAL) {
        sm->robot_driver->move(0, 0, 0);

        if (!task_started_) {
            if (!startFinalTask(sm)) {
                if (retry_count_ < 1) {
                    ++retry_count_;
                    std::cerr << "[FSM][STATE_08] task start failed; retrying once"
                              << std::endl;
                } else {
                    beginRecovery(
                        sm,
                        "could not start slot B to final platform task",
                        sm->cargo.gripper_empty_assumed,
                        false
                    );
                }
            }
            return;
        }

        const common::ArmTaskPoll poll = cargo_task_.poll();
        if (poll.status == common::ArmTaskPollStatus::RUNNING ||
            poll.status == common::ArmTaskPollStatus::CANCEL_PENDING) {
            const float task_elapsed =
                std::chrono::duration<float>(now - task_started_at_).count();
            if (!task_cancel_requested_ &&
                task_elapsed >= kSlotToPlaceBudgetSeconds) {
                task_cancel_requested_ = true;
                common::degradeCargoFlow(sm->cargo);
                cargo_task_.requestCancel(nullptr);
                std::cerr << "[FSM][STATE_08][B_TIMEOUT] " << task_elapsed
                          << "s; requesting bounded cancellation" << std::endl;
            }
            return;
        }

        task_started_ = false;
        const common::ArmTaskResult* result =
            poll.result.has_value() ? &*poll.result : nullptr;
        const bool committed_milestone =
            result && common::armTaskDestinationCommitted(*result) &&
            result->mode == "slot_to_place" && result->slot == "B" &&
            result->destination ==
                std::string("final_platform_") +
                    std::to_string(sm->memorized_tag);

        if (committed_milestone) {
            if (!common::commitAssumedCargoTransition(
                    sm->cargo.state6_item,
                    common::CargoRole::STATE6_TRANSFER,
                    common::finalPlatformLocation(sm->memorized_tag))) {
                beginRecovery(
                    sm,
                    "illegal State08 cargo transition from slot B",
                    true,
                    false
                );
                return;
            }

            sm->cargo.gripper_empty_assumed = true;
            sm->cargo.arm_safe_for_locomotion_assumed =
                result->arm_safe_for_locomotion_assumed;
            if (!common::cargoManifestInvariantHolds(sm->cargo)) {
                beginRecovery(
                    sm,
                    "cargo manifest invariant failed after State08 placement",
                    true,
                    false
                );
                return;
            }

            const bool full_success =
                poll.status == common::ArmTaskPollStatus::SUCCESS &&
                result->status == common::ArmTaskStatus::SUCCESS &&
                result->arm_safe_for_locomotion_assumed;
            if (full_success) {
                std::cout << "[FSM][STATE_08] cargo placed on platform "
                          << sm->memorized_tag
                          << " state_basis=timed_assumption -> line alignment"
                          << std::endl;
                enterAlignment();
            } else {
                common::degradeCargoFlow(sm->cargo);
                beginRecovery(
                    sm,
                    "B was committed at final release, but post-release motion failed: " +
                        poll.message,
                    true,
                    false
                );
            }
            return;
        }

        const bool trusted_pre_motion_error =
            poll.status == common::ArmTaskPollStatus::ERROR &&
            poll.result.has_value() &&
            poll.result->status == common::ArmTaskStatus::ERROR &&
            !poll.result->cargo_motion_started;

        if (trusted_pre_motion_error) {
            // startFinalTask locks locomotion pessimistically.  A strict
            // pre-motion result proves that the prior arm assumptions remain
            // valid, so restore them before retry/recovery.
            sm->cargo.gripper_empty_assumed = task_pre_gripper_empty_;
            sm->cargo.arm_safe_for_locomotion_assumed = task_pre_arm_safe_;
            if (!task_cancel_requested_ && retry_count_ < 1) {
                ++retry_count_;
                cargo_task_.cancelAndWait(nullptr);
                std::cerr << "[FSM][STATE_08] task failed before cargo motion; "
                             "retrying once: "
                          << poll.message << std::endl;
                return;
            }
        }

        if (!trusted_pre_motion_error) {
            common::markCargoUncertain(sm->cargo.state6_item);
        }
        beginRecovery(
            sm,
            std::string("slot B to final platform failed (") +
                common::armTaskPollStatusName(poll.status) + "): " + poll.message,
            trusted_pre_motion_error && task_pre_gripper_empty_,
            false
        );
        return;
    }

    if (phase_ == Phase::RECOVERY_STOW) {
        sm->robot_driver->move(0, 0, 0);
        const float elapsed =
            std::chrono::duration<float>(now - phase_start_).count();

        if (sm->armHomePoseSucceeded() && !sm->armHomeWorkerRunning()) {
            // Full cargo_stow success proves both outcomes, including the
            // holding/unknown public-release path.
            sm->cargo.gripper_empty_assumed = true;
            sm->cargo.arm_safe_for_locomotion_assumed = true;
            finishRecovery(sm, "cargo recovery completed", true);
            return;
        }

        if (sm->armHomePoseFailed() && !sm->armHomeWorkerRunning()) {
            finishRecovery(
                sm,
                std::string("cargo recovery failed: ") + sm->armHomeError(),
                false
            );
            return;
        }

        if (elapsed >= config::cargo::DEGRADED_STOW_TIMEOUT) {
            sm->stopArmHomeWorker();
            finishRecovery(sm, "cargo recovery timed out", false);
            return;
        }

        if (!sm->armHomeWorkerRunning()) {
            finishRecovery(
                sm,
                "cargo recovery worker stopped without a result",
                false
            );
        }
        return;
    }

    if (phase_ == Phase::ALIGN_TO_LINE) {
        const float dt_phase =
            std::chrono::duration<float>(now - phase_start_).count();
        if (dt_phase > config::s08::ALIGN_TIMEOUT) {
            std::cout << "[FSM][STATE_08] alignment timeout offset="
                      << sm->vision_data.line_offset
                      << " -> State09" << std::endl;
            sm->robot_driver->move(0, 0, 0);
            sm->changeState(new State09EndObs());
            return;
        }

        const float accept_lo =
            config::s08::ALIGN_BIAS_PX - config::s08::ALIGN_TOL_PX;
        const float accept_hi = config::s08::ALIGN_SKIP_PX;
        const float cycle_elapsed =
            std::chrono::duration<float>(now - align_cycle_start_).count();

        if (align_turning_) {
            if (cycle_elapsed < config::s08::ALIGN_TURN_TIME) {
                sm->robot_driver->move(
                    0, 0, align_dir_ * config::s08::ALIGN_VYAW
                );
                return;
            }
            align_turning_ = false;
            align_cycle_start_ = now;
            sm->robot_driver->move(0, 0, 0);
            return;
        }

        sm->robot_driver->move(0, 0, 0);
        if (cycle_elapsed < config::s08::ALIGN_SETTLE_TIME) return;

        const float offset = sm->vision_data.line_offset;
        if (offset >= accept_lo && offset <= accept_hi) {
            std::cout << "[FSM][STATE_08] alignment complete offset=" << offset
                      << " in [" << accept_lo << "," << accept_hi
                      << "] -> State09" << std::endl;
            sm->robot_driver->move(0, 0, 0);
            sm->changeState(new State09EndObs());
            return;
        }

        align_dir_ = (offset > accept_hi) ? -1.0f : 1.0f;
        std::cout << "[FSM][STATE_08] alignment correction offset=" << offset
                  << (align_dir_ < 0 ? " -> turn right" : " -> turn left")
                  << std::endl;
        align_turning_ = true;
        align_cycle_start_ = now;
        sm->robot_driver->move(0, 0, align_dir_ * config::s08::ALIGN_VYAW);
    }
}

void State08PlacePlat::exit(StateMachine* sm) {
    if (sm && sm->robot_driver) sm->robot_driver->move(0, 0, 0);
    if (sm && phase_ == Phase::RECOVERY_STOW) sm->stopArmHomeWorker();
    cargo_task_.cancelAndWait(nullptr);
    task_started_ = false;
    std::cout << "[FSM] <<< exit STATE_08" << std::endl;
}

bool State08PlacePlat::startFinalTask(StateMachine* sm) {
    if (!sm || !isValidPlatformTag(sm->memorized_tag)) {
        return false;
    }

    const std::string worker_path = common::envOrExamplePath(
        "RUIKANG_GRASP_WORKER", "arm_grasp_py/roarm_grasp_worker.py"
    );
    const std::string grasp_config = common::envOrExamplePath(
        "RUIKANG_GRASP_CONFIG", "config/aruco_grasp_params.json"
    );
    const std::string cargo_config = common::envOrExamplePath(
        "RUIKANG_CARGO_CONFIG", "config/cargo_storage_params.json"
    );
    const std::string task_id = common::makeArmTaskId("state08-slot-b-final");

    common::ArmTaskRequest request;
    request.worker_path = worker_path;
    request.config_path = grasp_config;
    request.result_path = "/tmp/ruikang_" + task_id + ".json";
    request.log_path = "/tmp/ruikang_state08_dual.log";
    request.mode = "slot_to_place";
    request.task_id = task_id;
    request.extra_args = {
        "--cargo-config", cargo_config,
        "--slot", "B",
        "--platform-id", std::to_string(sm->memorized_tag),
    };
    request.expectation.slot = "B";
    request.expectation.destination =
        std::string("final_platform_") + std::to_string(sm->memorized_tag);

    std::string error;
    if (!cargo_task_.start(request, &error)) {
        std::cerr << "[FSM][STATE_08] " << error << std::endl;
        return false;
    }

    task_pre_gripper_empty_ = sm->cargo.gripper_empty_assumed;
    task_pre_arm_safe_ = sm->cargo.arm_safe_for_locomotion_assumed;
    common::inhibitLocomotion(sm->cargo);
    task_started_ = true;
    task_cancel_requested_ = false;
    task_started_at_ = std::chrono::steady_clock::now();
    std::cout << "[FSM][STATE_08] task_id=" << task_id
              << " slot=B platform=" << sm->memorized_tag
              << " marker_identity=disabled" << std::endl;
    return true;
}

void State08PlacePlat::beginRecovery(
    StateMachine* sm,
    const std::string& message,
    bool gripper_known_empty,
    bool resume_task_after_success
) {
    cargo_task_.cancelAndWait(nullptr);
    task_started_ = false;
    if (!sm) return;

    common::degradeCargoFlow(sm->cargo);
    common::inhibitLocomotion(sm->cargo);
    if (sm->robot_driver) sm->robot_driver->move(0, 0, 0);

    recovery_known_empty_ = gripper_known_empty;
    recovery_resume_task_ = resume_task_after_success;
    phase_ = Phase::RECOVERY_STOW;
    phase_start_ = std::chrono::steady_clock::now();

    std::cerr << "[FSM][STATE_08][RECOVERY] " << message << "; "
              << (recovery_known_empty_ ? "empty stow" : "public release then stow")
              << std::endl;
    if (!sm->startArmCargoStow("State08 recovery: " + message,
                               recovery_known_empty_)) {
        finishRecovery(sm, "could not start cargo recovery worker", false);
    }
}

void State08PlacePlat::finishRecovery(
    StateMachine* sm,
    const std::string& outcome,
    bool succeeded
) {
    if (sm) sm->stopArmHomeWorker();
    const bool resume_delivery = succeeded && recovery_resume_task_ && sm &&
        sm->cargo.state6_item.basis == common::CargoStateBasis::TIMED_ASSUMPTION &&
        sm->cargo.state6_item.location == common::CargoLocation::BACK_SLOT_B &&
        isValidPlatformTag(sm->memorized_tag);
    recovery_resume_task_ = false;
    std::cerr << "[FSM][STATE_08][RECOVERY] " << outcome;
    if (resume_delivery) {
        std::cerr << "; resuming B-to-final branch" << std::endl;
        retry_count_ = 0;
        task_started_ = false;
        task_cancel_requested_ = false;
        phase_ = Phase::MOVE_B_TO_FINAL;
        phase_start_ = std::chrono::steady_clock::now();
        return;
    }
    std::cerr << "; continuing to line alignment" << std::endl;
    enterAlignment();
}

void State08PlacePlat::enterAlignment() {
    const auto now = std::chrono::steady_clock::now();
    align_turning_ = false;
    align_dir_ = 0.0f;
    align_cycle_start_ = now;
    phase_ = Phase::ALIGN_TO_LINE;
    phase_start_ = now;
}

} // namespace fsm
} // namespace ruikang
