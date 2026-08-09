// State06: dependency-driven transfer-platform flow.
// Navigation and docking are unchanged. At the arm station the B-store and
// A-to-platform tasks are independent branches: B always runs first, while A
// runs whenever slot A is valid. Cargo marker numbers are not identities.
#include "fsm/states/state_06_transfer.hpp"
#include "fsm/states/state_07_detection.hpp"
#include "fsm/state_machine.hpp"
#include "common/cargo_state.hpp"
#include "common/config.hpp"
#include "common/json.hpp"
#include "common/path_utils.hpp"

#include <array>
#include <exception>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <cmath>

namespace ruikang {
namespace fsm {

namespace {

using json = nlohmann::json;


constexpr float kExternalToSlotBudgetSeconds = 120.0f;
constexpr float kSlotToPlaceBudgetSeconds = 60.0f;

std::string state06ConfigPath() {
    return common::envOrExamplePath("RUIKANG_STATE06_GRASP_CONFIG", "config/aruco_grasp_params_state06_debug.json");
}

std::array<double, 3> loadFallbackPlaceTarget(const std::string& config_path) {
    std::ifstream stream(config_path);
    if (!stream) {
        throw std::runtime_error("Could not read cargo config: " + config_path);
    }
    json config;
    stream >> config;
    if (!config.contains("state06") || !config.at("state06").is_object() ||
        !config.at("state06").contains("fallback_place_target_mm")) {
        throw std::runtime_error(
            config_path + " state06.fallback_place_target_mm is required."
        );
    }
    const json& value = config.at("state06").at("fallback_place_target_mm");
    if (!value.is_array() || value.size() != 3) {
        throw std::runtime_error(
            config_path + " state06.fallback_place_target_mm must contain three numbers."
        );
    }
    std::array<double, 3> target{};
    for (std::size_t index = 0; index < target.size(); ++index) {
        if (!value.at(index).is_number()) {
            throw std::runtime_error(
                config_path + " state06.fallback_place_target_mm must contain numbers."
            );
        }
        target[index] = value.at(index).get<double>();
        if (!std::isfinite(target[index])) {
            throw std::runtime_error(
                config_path + " state06.fallback_place_target_mm must be finite."
            );
        }
    }
    return target;
}

bool isTrackedAt(
    const common::CargoItemState& item,
    common::CargoLocation location
) {
    return item.basis == common::CargoStateBasis::TIMED_ASSUMPTION &&
           item.location == location;
}

} // namespace

State06Transfer::~State06Transfer() {
    cargo_task_.cancelAndWait(nullptr);
}

void State06Transfer::enter(StateMachine* sm) {
    std::cout << "\n[FSM] >>> 进入 STATE_06: 中转平台" << std::endl;
    std::cout << "[FSM] flow: APPROACH + right turn "
              << config::s06::SHARP_TURN_TARGET * 180.0f / 3.14159f
              << " deg -> TO_PLATFORM -> DOCK -> dual-slot exchange -> exit turn "
              << config::s06::EXIT_TURN_TARGET * 180.0f / 3.14159f
              << " deg -> State07" << std::endl;

    phase_                = Phase::APPROACH;
    accumulated_yaw_      = 0.0f;
    sharpturn_confirm_cnt_ = 0;
    sharpturn_handled_    = false;
    platform_confirm_cnt_  = 0;
    dock_stable_cnt_       = 0;
    side_align_gait_switched_ = false;
    error_message_.clear();
    dual_retry_count_     = 0;
    dual_task_started_    = false;
    task_cancel_requested_ = false;
    total_timeout_noted_ = false;
    arm_work_started_ = false;
    state06_handoff_ready_ = false;
    exit_shift_pose_initialized_ = false;
    exit_shift_actual_left_ = 0.0f;
    exit_shift_last_pose_sequence_ = 0;
    task_pre_gripper_empty_ = false;
    task_pre_arm_safe_ = false;
    recovery_known_empty_ = false;
    recovery_resume_after_success_ = false;
    recovery_resume_phase_ = Phase::TURN_EXIT;
    vacated_place_target_mm_ = {{0.0, 0.0, 0.0}};
    vacated_place_target_valid_ = false;
    fallback_place_target_mm_ = {{-250.0, 0.0, 50.0}};
    fallback_place_target_valid_ = false;
    selected_place_target_mm_ = {{0.0, 0.0, 0.0}};
    selected_place_target_valid_ = false;
    log_tick_             = 0;
    phase_start_          = std::chrono::steady_clock::now();
    state_enter_time_     = phase_start_;

    const bool source_a_valid = isTrackedAt(
        sm->cargo.state5_item,
        common::CargoLocation::BACK_SLOT_A
    );

    try {
        const std::string cargo_config = common::envOrExamplePath(
            "RUIKANG_CARGO_CONFIG", "config/cargo_storage_params.json"
        );
        fallback_place_target_mm_ = loadFallbackPlaceTarget(cargo_config);
        fallback_place_target_valid_ = true;
    } catch (const std::exception& exc) {
        fallback_place_target_valid_ = false;
        setError(std::string("Invalid State06 fallback target: ") + exc.what());
    }

    sm->vel_ctrl.reset();
    std::cout << "[FSM][STATE_06] cargo branches=independent state5_slot_a="
              << (source_a_valid ? "ready" : "unavailable")
              << " marker_identity=disabled" << std::endl;
    if (!sm->cargo.gripper_empty_assumed ||
        !sm->cargo.arm_safe_for_locomotion_assumed) {
        beginRecovery(
            sm,
            "shared arm is unavailable before State06 navigation",
            sm->cargo.gripper_empty_assumed,
            Phase::APPROACH,
            true
        );
    }
}

void State06Transfer::execute(StateMachine* sm) {
    if (!sm->robot_driver) return;

    auto now = std::chrono::steady_clock::now();
    if (phase_ == Phase::RECOVERY_STOW) {
        pollRecoveryStow(sm, now);
        return;
    }

    const bool navigation_phase =
        phase_ == Phase::APPROACH || phase_ == Phase::SHARP_TURN ||
        phase_ == Phase::TO_PLATFORM || phase_ == Phase::DOCK_ALIGN ||
        phase_ == Phase::SIDE_ALIGN || phase_ == Phase::SIDE_SHIFT_RIGHT;
    if (navigation_phase &&
        (!sm->cargo.gripper_empty_assumed ||
         !sm->cargo.arm_safe_for_locomotion_assumed)) {
        beginRecovery(
            sm,
            "shared arm became unavailable during State06 navigation",
            sm->cargo.gripper_empty_assumed,
            phase_,
            true
        );
        return;
    }

    float total_elapsed = std::chrono::duration<float>(now - state_enter_time_).count();

    // The 180s state timeout ends navigation only. Once the arm station has
    // been reached, each eligible branch owns its independent task budget.
    if (!total_timeout_noted_ &&
        total_elapsed > config::s06::TOTAL_TIMEOUT) {
        total_timeout_noted_ = true;
        if (arm_work_started_) {
            std::cerr << "[FSM][STATE_06][TIMEOUT] " << total_elapsed
                      << "s after arm-work entry; eligible branches continue under "
                         "120s/60s task budgets" << std::endl;
        } else if (phase_ != Phase::TURN_EXIT) {
            sm->robot_driver->move(0, 0, 0);
            std::cerr << "[FSM][STATE_06][TIMEOUT] " << total_elapsed
                      << "s before arm-work entry -> exit without starting arm tasks"
                      << std::endl;
            common::degradeCargoFlow(sm->cargo);
            beginTurnExit(sm, now);
            return;
        }
    }

    float dt_phase    = std::chrono::duration<float>(now - phase_start_).count();
    float line_offset = sm->vision_data.line_offset;

    // ================================================================
    // Stage 1: line follow, sharp-turn detection and curve compensation.
    // ================================================================
    if (phase_ == Phase::APPROACH) {
        if (dt_phase > config::s06::APPROACH_DURATION) {
            std::cout << "[FSM][STATE_06] APPROACH timeout -> TO_PLATFORM" << std::endl;
            phase_       = Phase::TO_PLATFORM;
            phase_start_ = now;
            return;
        }

        // Start sharp-turn detection after the slow approach window.
        if (!sharpturn_handled_ && dt_phase >= config::s06::APPROACH_SLOW_DURATION) {
            if (sm->vision_data.is_sharp_turn) {
                sharpturn_confirm_cnt_++;
            } else {
                sharpturn_confirm_cnt_ = 0;
            }
            if (sharpturn_confirm_cnt_ >= config::s06::SHARP_TURN_CONFIRM_FRAMES) {
                std::cout << "[FSM][STATE_06] sharp turn confirmed -> SHARP_TURN" << std::endl;
                phase_                = Phase::SHARP_TURN;
                accumulated_yaw_      = 0.0f;
                sharpturn_confirm_cnt_ = 0;
                phase_start_          = now;
                sm->robot_driver->move(0, 0, 0);
                return;
            }
        }

        float vyaw = sm->vel_ctrl.computeYaw(line_offset);

        float vy = 0.0f;
        if (sm->vision_data.turn_trend < config::s06::LEFT_TURN_TREND_THRESHOLD) {
            vy = config::s06::LEFT_TURN_VY;
        }

        float vx = (dt_phase < config::s06::APPROACH_SLOW_DURATION)
                   ? config::s06::APPROACH_SLOW_VX
                   : config::s06::APPROACH_VX;
        // 纠偏越猛越减速，抑制 7s 后那段直线巡线的左右摆动
        // Match the curve slow-down behavior used by normal line tracking.
        if (std::abs(vyaw) > 0.4f)      vx *= 0.5f;
        else if (std::abs(vyaw) > 0.2f) vx *= 0.7f;
        sm->robot_driver->move(vx, vy, vyaw);

        if (++log_tick_ % 50 == 0) {
            std::cout << "[中转][APPROACH] " << dt_phase << "s"
                      << " vx=" << vx
                      << " offset=" << line_offset
                      << " sharp=" << (sm->vision_data.is_sharp_turn ? "Y" : "n")
                      << " sharp_cnt=" << sharpturn_confirm_cnt_
                      << "/" << config::s06::SHARP_TURN_CONFIRM_FRAMES << std::endl;
        }
        return;
    }

    // ================================================================
    // Stage 2: blind approach followed by the configured right turn.
    // ================================================================
    if (phase_ == Phase::SHARP_TURN) {
        if (dt_phase < config::s06::SHARP_TURN_BLIND_TIME) {
            sm->robot_driver->move(config::s06::SHARP_TURN_BLIND_VX, 0, 0);
            if (++log_tick_ % 10 == 0) {
                std::cout << "[中转][TURN] 盲走靠近... " << dt_phase << "s / "
                          << config::s06::SHARP_TURN_BLIND_TIME << "s" << std::endl;
            }
            return;
        }

        float vyaw_mag = config::s06::SHARP_TURN_VYAW;
        float turn_t = dt_phase - config::s06::SHARP_TURN_BLIND_TIME;
        accumulated_yaw_ = turn_t * vyaw_mag;

        if (accumulated_yaw_ >= config::s06::SHARP_TURN_TARGET) {
            std::cout << "[FSM][STATE_06] sharp turn complete -> TO_PLATFORM" << std::endl;
            sm->robot_driver->move(0, 0, 0);
            sm->vel_ctrl.reset();
            sharpturn_handled_ = true;
            phase_       = Phase::TO_PLATFORM;
            phase_start_ = now;
            return;
        }

        sm->robot_driver->move(0, 0, -vyaw_mag);
        if (++log_tick_ % 10 == 0) {
            std::cout << "[中转][TURN] 右转 " << (accumulated_yaw_ * 180.0f / 3.14159f) << "° / 90°" << std::endl;
        }
        return;
    }

    // ================================================================
    // Stage 3: follow the line until the transfer platform is detected.
    // ================================================================
    if (phase_ == Phase::TO_PLATFORM) {
        float d = sm->vision_data.depth_front;
        bool sees_platform = (d < 9.0f) && (d < config::s06::PLATFORM_TRIGGER_DIST);

        if (sees_platform) {
            platform_confirm_cnt_++;
        } else {
            platform_confirm_cnt_ = 0;
        }

        if (platform_confirm_cnt_ >= config::s06::PLATFORM_CONFIRM_FRAMES) {
            std::cout << "[FSM][STATE_06] transfer platform detected at " << d
                      << "m -> DOCK_ALIGN" << std::endl;
            sm->robot_driver->move(0, 0, 0);
            phase_                = Phase::DOCK_ALIGN;
            dock_stable_cnt_      = 0;
            platform_confirm_cnt_  = 0;
            phase_start_          = now;
            return;
        }

        // Use only a clamped line correction while approaching the platform.
        float vyaw = sm->vel_ctrl.computeYaw(line_offset);
        if (vyaw > config::s06::TO_PLATFORM_MAX_VYAW) vyaw = config::s06::TO_PLATFORM_MAX_VYAW;
        if (vyaw < -config::s06::TO_PLATFORM_MAX_VYAW) vyaw = -config::s06::TO_PLATFORM_MAX_VYAW;
        sm->robot_driver->move(config::s06::TO_PLATFORM_VX, 0, vyaw);

        if (++log_tick_ % 30 == 0) {
            std::cout << "[中转][TO_PLAT] d=" << d << " offset=" << line_offset
                      << " vyaw=" << vyaw
                      << " plat_cnf=" << platform_confirm_cnt_ << std::endl;
        }
        return;
    }

    // ================================================================
    // Stage 4: depth and line closed-loop docking.
    // ================================================================
    if (phase_ == Phase::DOCK_ALIGN) {
        const float d = sm->vision_data.depth_front;
        const bool valid_depth = (d > 0.05f && d < 9.0f);
        const float depth_error = valid_depth ? (d - config::s06::DOCK_TARGET_DIST) : 0.0f;
        const bool depth_ok = valid_depth && std::abs(depth_error) <= config::s06::DOCK_DIST_TOL;
        const bool line_ok = std::abs(line_offset) <= config::s06::DOCK_LINE_TOL_PX;

        if (depth_ok && line_ok) {
            dock_stable_cnt_++;
        } else {
            dock_stable_cnt_ = 0;
        }

        if (dock_stable_cnt_ >= config::s06::DOCK_STABLE_FRAMES || dt_phase > config::s06::DOCK_TIMEOUT) {
            if (dock_stable_cnt_ >= config::s06::DOCK_STABLE_FRAMES) {
                std::cout << "[FSM][STATE_06] DOCK stable d=" << d
                          << " offset=" << line_offset
                          << " -> SIDE_ALIGN" << std::endl;
            } else {
                std::cout << "[FSM][STATE_06] DOCK timeout d=" << d
                          << " offset=" << line_offset
                          << " -> SIDE_ALIGN" << std::endl;
            }
            sm->robot_driver->move(0, 0, 0);
            phase_       = Phase::SIDE_ALIGN;
            phase_start_ = now;
            side_align_gait_switched_ = false;
            return;
        }

        float vx = 0.0f;
        if (valid_depth) {
            if (depth_error > config::s06::DOCK_DIST_TOL) {
                vx = config::s06::DOCK_VX;
            } else if (depth_error < -config::s06::DOCK_DIST_TOL) {
                vx = -config::s06::DOCK_VX;
            }
        }
        float vyaw = sm->vel_ctrl.computeYaw(line_offset);
        if (vyaw > config::s06::DOCK_MAX_VYAW) vyaw = config::s06::DOCK_MAX_VYAW;
        if (vyaw < -config::s06::DOCK_MAX_VYAW) vyaw = -config::s06::DOCK_MAX_VYAW;
        sm->robot_driver->move(vx, 0, vyaw);

        if (++log_tick_ % 20 == 0) {
            std::cout << "[中转][DOCK] d=" << d << " err=" << depth_error
                      << " offset=" << line_offset << " stable="
                      << dock_stable_cnt_ << "/" << config::s06::DOCK_STABLE_FRAMES << std::endl;
        }
        return;
    }

    // ================================================================
    // Stage 5: SIDE_ALIGN - put the platform into the right-side arm workspace
    // ================================================================
    if (phase_ == Phase::SIDE_ALIGN) {
        if (!side_align_gait_switched_) {
            sm->robot_driver->move(0, 0, 0);
            sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_CLASSIC);
            side_align_gait_switched_ = true;
            std::cout << "[FSM][STATE_06] SIDE_ALIGN running" << std::endl;
        }

        if (dt_phase >= config::s06::SIDE_ALIGN_DURATION) {
            sm->robot_driver->move(0, 0, 0);
            std::cout << "[FSM][STATE_06] SIDE_ALIGN complete vx="
                      << config::s06::SIDE_ALIGN_VX
                      << " vyaw=" << config::s06::SIDE_ALIGN_VYAW
                      << " duration=" << config::s06::SIDE_ALIGN_DURATION
                      << "s; SIDE_ALIGN complete -> SIDE_SHIFT_RIGHT" << std::endl;
            phase_       = Phase::SIDE_SHIFT_RIGHT;
            phase_start_ = now;
            return;
        }

        sm->robot_driver->move(
            config::s06::SIDE_ALIGN_VX,
            0,
            config::s06::SIDE_ALIGN_VYAW
        );
        if (++log_tick_ % 10 == 0) {
            std::cout << "[STATE_06][SIDE_ALIGN] " << dt_phase << "s / "
                      << config::s06::SIDE_ALIGN_DURATION
                      << " vx=" << config::s06::SIDE_ALIGN_VX
                      << " vyaw=" << config::s06::SIDE_ALIGN_VYAW << std::endl;
        }
        return;
    }

    // ================================================================
    // Stage 5b: SIDE_SHIFT_RIGHT - short right shift after side alignment
    // ================================================================
    if (phase_ == Phase::SIDE_SHIFT_RIGHT) {
        if (dt_phase >= config::s06::SIDE_SHIFT_RIGHT_DURATION) {
            sm->robot_driver->move(0, 0, 0);
            sm->stopArmHomeWorker();
            arm_work_started_ = true;
            dual_retry_count_ = 0;
            dual_task_started_ = false;
            task_cancel_requested_ = false;
            if (isTrackedAt(
                    sm->cargo.state6_item,
                    common::CargoLocation::BACK_SLOT_B)) {
                std::cout << "[FSM][STATE_06] B already committed; skip B branch"
                          << std::endl;
                sm->cargo.gripper_empty_assumed = true;
                scheduleSourceABranch(sm, now);
            } else {
                phase_ = Phase::DUAL_STORE_TRANSFER_TO_B;
                phase_start_ = now;
                std::cout << "[FSM][STATE_06] SIDE_SHIFT_RIGHT complete -> "
                          << "independent B STORE branch" << std::endl;
            }
            return;
        }

        sm->robot_driver->move(
            0,
            config::s06::SIDE_SHIFT_RIGHT_VY,
            0
        );
        if (++log_tick_ % 10 == 0) {
            std::cout << "[STATE_06][SIDE_SHIFT_RIGHT] " << dt_phase << "s / "
                      << config::s06::SIDE_SHIFT_RIGHT_DURATION
                      << " vy=" << config::s06::SIDE_SHIFT_RIGHT_VY << std::endl;
        }
        return;
    }

    if (phase_ == Phase::DUAL_STORE_TRANSFER_TO_B) {
        sm->robot_driver->move(0, 0, 0);

        if (!dual_task_started_) {
            task_pre_gripper_empty_ = sm->cargo.gripper_empty_assumed;
            task_pre_arm_safe_ = sm->cargo.arm_safe_for_locomotion_assumed;
            if (!startDualStoreTransferTask()) {
                if (dual_retry_count_++ == 0) {
                    std::cerr << "[FSM][STATE_06] retrying independent B launch"
                              << std::endl;
                    return;
                }
                common::degradeCargoFlow(sm->cargo);
                sm->cargo.gripper_empty_assumed = true;
                sm->cargo.arm_safe_for_locomotion_assumed = true;
                std::cerr << "[FSM][STATE_06] B launch failed; A branch remains eligible"
                          << std::endl;
                scheduleSourceABranch(sm, now);
                return;
            }
            dual_task_started_ = true;
            common::inhibitLocomotion(sm->cargo);
            task_started_at_ = now;
            task_cancel_requested_ = false;
            return;
        }

        const common::ArmTaskPoll poll = cargo_task_.poll();
        if (poll.status == common::ArmTaskPollStatus::RUNNING ||
            poll.status == common::ArmTaskPollStatus::CANCEL_PENDING) {
            const float task_elapsed =
                std::chrono::duration<float>(now - task_started_at_).count();
            if (!task_cancel_requested_ &&
                task_elapsed >= kExternalToSlotBudgetSeconds) {
                task_cancel_requested_ = true;
                common::degradeCargoFlow(sm->cargo);
                cargo_task_.requestCancel(nullptr);
                std::cerr << "[FSM][STATE_06][B_TIMEOUT] " << task_elapsed
                          << "s; requesting bounded cancellation" << std::endl;
            }
            return;
        }
        dual_task_started_ = false;

        const common::ArmTaskResult* result =
            poll.result.has_value() ? &*poll.result : nullptr;
        const bool committed_milestone =
            result && common::armTaskDestinationCommitted(*result) &&
            result->mode == "external_to_slot" && result->slot == "B" &&
            result->destination == "back_slot_b" &&
            result->vacated_place_target_mm.has_value();

        if (committed_milestone) {
            if (!common::commitAssumedCargoTransition(
                    sm->cargo.state6_item,
                    common::CargoRole::STATE6_TRANSFER,
                    common::CargoLocation::BACK_SLOT_B)) {
                common::markCargoUncertain(sm->cargo.state6_item);
                common::degradeCargoFlow(sm->cargo);
                beginRecovery(
                    sm,
                    "B release milestone could not be committed to the manifest.",
                    true,
                    Phase::DUAL_MOVE_SOURCE_A_TO_PLATFORM,
                    true
                );
                return;
            }
            // Dynamic coordinates become eligible only after the B manifest
            // commit succeeds. A transient worker coordinate is never used.
            vacated_place_target_mm_ = *result->vacated_place_target_mm;
            vacated_place_target_valid_ = true;
            sm->cargo.gripper_empty_assumed = true;
            sm->cargo.arm_safe_for_locomotion_assumed =
                result->arm_safe_for_locomotion_assumed;
            if (!common::cargoManifestInvariantHolds(sm->cargo)) {
                common::degradeCargoFlow(sm->cargo);
                beginRecovery(
                    sm,
                    "Cargo manifest invariant failed after B release commit.",
                    true,
                    Phase::DUAL_MOVE_SOURCE_A_TO_PLATFORM,
                    true
                );
                return;
            }

            const bool full_success =
                poll.status == common::ArmTaskPollStatus::SUCCESS &&
                result->status == common::ArmTaskStatus::SUCCESS &&
                !result->arm_safe_for_locomotion_assumed;
            if (full_success) {
                state06_handoff_ready_ = true;
                std::cout << "[FSM][STATE_06] B committed target=["
                          << vacated_place_target_mm_[0] << ","
                          << vacated_place_target_mm_[1] << ","
                          << vacated_place_target_mm_[2]
                          << "]; scheduling independent A branch" << std::endl;
                scheduleSourceABranch(sm, now);
            } else {
                state06_handoff_ready_ = false;
                common::degradeCargoFlow(sm->cargo);
                beginRecovery(
                    sm,
                    "B was committed at release, but post-release motion failed: " +
                        poll.message,
                    true,
                    Phase::DUAL_MOVE_SOURCE_A_TO_PLATFORM,
                    true
                );
            }
            return;
        }

        const bool pre_motion_error =
            poll.status == common::ArmTaskPollStatus::ERROR &&
            result && result->status == common::ArmTaskStatus::ERROR &&
            !result->cargo_motion_started;
        if (pre_motion_error && !task_cancel_requested_ && dual_retry_count_++ == 0) {
            cargo_task_.cancelAndWait(nullptr);
            sm->cargo.gripper_empty_assumed = task_pre_gripper_empty_;
            sm->cargo.arm_safe_for_locomotion_assumed = task_pre_arm_safe_;
            std::cerr << "[FSM][STATE_06] B failed before cargo motion; retrying once: "
                      << poll.message << std::endl;
            return;
        }

        common::degradeCargoFlow(sm->cargo);
        if (pre_motion_error) {
            sm->cargo.gripper_empty_assumed = task_pre_gripper_empty_;
            sm->cargo.arm_safe_for_locomotion_assumed = task_pre_arm_safe_;
            std::cerr << "[FSM][STATE_06] B not committed; continuing to independent A"
                      << std::endl;
            scheduleSourceABranch(sm, now);
        } else {
            common::markCargoUncertain(sm->cargo.state6_item);
            beginRecovery(
                sm,
                "B failed without a committed release milestone: " + poll.message,
                false,
                Phase::DUAL_MOVE_SOURCE_A_TO_PLATFORM,
                true
            );
        }
        return;
    }

    if (phase_ == Phase::DUAL_MOVE_SOURCE_A_TO_PLATFORM) {
        sm->robot_driver->move(0, 0, 0);
        if (!selected_place_target_valid_) {
            common::degradeCargoFlow(sm->cargo);
            std::cerr << "[FSM][STATE_06] A branch skipped: no dynamic or fallback target"
                      << std::endl;
            finishArmBranches(sm, now);
            return;
        }

        if (!dual_task_started_) {
            task_pre_gripper_empty_ = sm->cargo.gripper_empty_assumed;
            task_pre_arm_safe_ = sm->cargo.arm_safe_for_locomotion_assumed;
            if (!startDualPlaceSourceTask()) {
                if (dual_retry_count_++ == 0) {
                    std::cerr << "[FSM][STATE_06] retrying MOVE_SOURCE_A_TO_PLATFORM launch"
                              << std::endl;
                    return;
                }
                common::degradeCargoFlow(sm->cargo);
                sm->cargo.gripper_empty_assumed = task_pre_gripper_empty_;
                sm->cargo.arm_safe_for_locomotion_assumed = task_pre_arm_safe_;
                std::cerr << "[FSM][STATE_06] A launch failed; preserving B and exiting"
                          << std::endl;
                finishArmBranches(sm, now);
                return;
            }
            dual_task_started_ = true;
            common::inhibitLocomotion(sm->cargo);
            task_started_at_ = now;
            task_cancel_requested_ = false;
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
                std::cerr << "[FSM][STATE_06][A_TIMEOUT] " << task_elapsed
                          << "s; requesting bounded cancellation" << std::endl;
            }
            return;
        }
        dual_task_started_ = false;
        const common::ArmTaskResult* result =
            poll.result.has_value() ? &*poll.result : nullptr;
        const bool committed_milestone =
            result && common::armTaskDestinationCommitted(*result) &&
            result->mode == "slot_to_place" && result->slot == "A" &&
            result->destination == "state06_platform";
        if (committed_milestone) {
            if (!common::commitAssumedCargoTransition(
                    sm->cargo.state5_item,
                    common::CargoRole::STATE5_SOURCE,
                    common::CargoLocation::STATE6_PLATFORM)) {
                common::markCargoUncertain(sm->cargo.state5_item);
                common::degradeCargoFlow(sm->cargo);
                beginRecovery(
                    sm,
                    "Illegal State05-cargo transition from slot A to platform.",
                    true,
                    Phase::TURN_EXIT,
                    false
                );
                return;
            }
            sm->cargo.gripper_empty_assumed = true;
            sm->cargo.arm_safe_for_locomotion_assumed =
                result->arm_safe_for_locomotion_assumed;
            if (!common::cargoManifestInvariantHolds(sm->cargo)) {
                common::degradeCargoFlow(sm->cargo);
                beginRecovery(
                    sm,
                    "Cargo manifest invariant failed after State06 placement.",
                    true,
                    Phase::TURN_EXIT,
                    false
                );
                return;
            }
            const bool full_success =
                poll.status == common::ArmTaskPollStatus::SUCCESS &&
                result->status == common::ArmTaskStatus::SUCCESS &&
                result->arm_safe_for_locomotion_assumed;
            if (full_success) {
                std::cout << "[FSM][STATE_06] A committed on transfer platform"
                          << std::endl;
                finishArmBranches(sm, now);
            } else {
                common::degradeCargoFlow(sm->cargo);
                beginRecovery(
                    sm,
                    "A was committed at release, but post-release motion failed: " +
                        poll.message,
                    true,
                    Phase::TURN_EXIT,
                    false
                );
            }
            return;
        }

        const bool pre_motion_error =
            poll.status == common::ArmTaskPollStatus::ERROR &&
            result && result->status == common::ArmTaskStatus::ERROR &&
            !result->cargo_motion_started;
        if (pre_motion_error && !task_cancel_requested_ && dual_retry_count_++ == 0) {
            cargo_task_.cancelAndWait(nullptr);
            sm->cargo.gripper_empty_assumed = task_pre_gripper_empty_;
            sm->cargo.arm_safe_for_locomotion_assumed = task_pre_arm_safe_;
            std::cerr << "[FSM][STATE_06] MOVE_SOURCE_A_TO_PLATFORM failed before "
                         "cargo motion; "
                      << "retrying once: " << poll.message << std::endl;
            return;
        }

        common::degradeCargoFlow(sm->cargo);
        if (pre_motion_error) {
            sm->cargo.gripper_empty_assumed = task_pre_gripper_empty_;
            sm->cargo.arm_safe_for_locomotion_assumed = task_pre_arm_safe_;
            std::cerr << "[FSM][STATE_06] A not committed; B state is preserved"
                      << std::endl;
            finishArmBranches(sm, now);
        } else {
            common::markCargoUncertain(sm->cargo.state5_item);
            beginRecovery(
                sm,
                "A failed without a committed release milestone: " + poll.message,
                false,
                Phase::TURN_EXIT,
                false
            );
        }
        return;
    }

    if (phase_ == Phase::EXIT_SHIFT_LEFT) {
        float position_x = 0.0f;
        float position_y = 0.0f;
        float measured_yaw = 0.0f;
        std::uint64_t pose_sequence = 0;
        const bool pose_fresh = sm->robot_driver->getPose(
            position_x, position_y, measured_yaw, pose_sequence, 0.30f
        );

        if (pose_fresh && !exit_shift_pose_initialized_) {
            exit_shift_pose_initialized_ = true;
            exit_shift_start_x_ = position_x;
            exit_shift_start_y_ = position_y;
            exit_shift_start_yaw_ = measured_yaw;
            exit_shift_last_pose_sequence_ = pose_sequence;
            exit_shift_actual_left_ = 0.0f;
            sm->robot_driver->move(0, 0, 0);
            std::cout << "[FSM][STATE_06] exit left shift odometry locked; target="
                      << config::s06::EXIT_SHIFT_LEFT_TARGET * 100.0f << "cm"
                      << std::endl;
            return;
        }

        if (pose_fresh && exit_shift_pose_initialized_ &&
            pose_sequence != exit_shift_last_pose_sequence_) {
            exit_shift_last_pose_sequence_ = pose_sequence;
            const float delta_x = position_x - exit_shift_start_x_;
            const float delta_y = position_y - exit_shift_start_y_;
            exit_shift_actual_left_ =
                -std::sin(exit_shift_start_yaw_) * delta_x +
                 std::cos(exit_shift_start_yaw_) * delta_y;
        }

        const bool target_reached =
            exit_shift_pose_initialized_ &&
            exit_shift_actual_left_ >=
                config::s06::EXIT_SHIFT_LEFT_TARGET -
                config::s06::EXIT_SHIFT_LEFT_TOL;
        const bool odom_timeout =
            exit_shift_pose_initialized_ &&
            dt_phase >= config::s06::EXIT_SHIFT_LEFT_TIMEOUT;
        const bool timed_fallback_done =
            !exit_shift_pose_initialized_ &&
            dt_phase >= config::s06::EXIT_SHIFT_LEFT_FALLBACK_DURATION;

        if (target_reached || odom_timeout || timed_fallback_done) {
            sm->robot_driver->move(0, 0, 0);
            phase_ = Phase::TURN_EXIT;
            accumulated_yaw_ = 0.0f;
            phase_start_ = now;
            log_tick_ = 0;
            std::cout << "[FSM][STATE_06] exit left shift complete -> exit turn; "
                      << "mode="
                      << (target_reached ? "odom_target" :
                          odom_timeout ? "odom_timeout_continue" :
                                         "timed_fallback")
                      << " actual=" << exit_shift_actual_left_ * 100.0f
                      << "cm elapsed=" << dt_phase << "s"
                      << std::endl;
            return;
        }
        sm->robot_driver->move(0, config::s06::EXIT_SHIFT_LEFT_VY, 0);
        if (++log_tick_ % 10 == 0) {
            std::cout << "[STATE_06][EXIT_SHIFT_LEFT] actual="
                      << exit_shift_actual_left_ * 100.0f << "cm / "
                      << config::s06::EXIT_SHIFT_LEFT_TARGET * 100.0f
                      << "cm vy=" << config::s06::EXIT_SHIFT_LEFT_VY
                      << " pose="
                      << (exit_shift_pose_initialized_ ? "locked" : "fallback")
                      << std::endl;
        }
        return;
    }

    if (phase_ == Phase::TURN_EXIT) {
        if ((!sm->cargo.gripper_empty_assumed ||
             !sm->cargo.arm_safe_for_locomotion_assumed) && log_tick_ == 0) {
            std::cerr << "[FSM][STATE_06][RECOVERY_FAILED] exiting with unknown/unsafe "
                         "shared arm state; committed A/B item states are preserved"
                      << std::endl;
        }
        accumulated_yaw_ = dt_phase * config::s06::EXIT_TURN_VYAW;
        if (accumulated_yaw_ >= config::s06::EXIT_TURN_TARGET) {
            std::cout << "[FSM][STATE_06] exit turn complete -> State07" << std::endl;
            sm->robot_driver->move(0, 0, 0);
            restoreGait(sm);
            sm->changeState(new State07Detection());
            return;
        }
        sm->robot_driver->move(0, 0, config::s06::EXIT_TURN_VYAW);
        if (++log_tick_ % 10 == 0) {
            std::cout << "[中转][EXIT] 左转 " << (accumulated_yaw_ * 180.0f / 3.14159f) << "° / 90°" << std::endl;
        }
        return;
    }
}

void State06Transfer::exit(StateMachine* sm) {
    if (sm->robot_driver) {
        sm->robot_driver->move(0, 0, 0);
    }
    cargo_task_.cancelAndWait(nullptr);
    sm->stopArmHomeWorker();
    restoreGait(sm);
    std::cout << "[FSM] <<< Exit STATE_06" << std::endl;
}

void State06Transfer::restoreGait(StateMachine* sm) {
    if (!side_align_gait_switched_ || !sm || !sm->robot_driver) return;
    sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_AGILE);
    side_align_gait_switched_ = false;
    std::cout << "[FSM][STATE_06] gait restored to AGILE" << std::endl;
}

bool State06Transfer::startDualStoreTransferTask() {
    const std::string worker_path =
        common::envOrExamplePath("RUIKANG_GRASP_WORKER", "arm_grasp_py/roarm_grasp_worker.py");
    const std::string cargo_config =
        common::envOrExamplePath("RUIKANG_CARGO_CONFIG", "config/cargo_storage_params.json");
    const std::string task_id = common::makeArmTaskId("state06-external-b");

    common::ArmTaskRequest request;
    request.worker_path = worker_path;
    request.config_path = state06ConfigPath();
    request.result_path = "/tmp/ruikang_" + task_id + ".json";
    request.log_path = "/tmp/ruikang_state06_external_b.log";
    request.mode = "external_to_slot";
    request.task_id = task_id;
    request.extra_args = {
        "--cargo-config", cargo_config,
        "--slot", "B",
        "--capture-vacated-target",
    };
    request.expectation.slot = "B";
    request.expectation.destination = "back_slot_b";
    request.expectation.require_vacated_place_target = true;
    request.expectation.expected_arm_safe_for_locomotion_assumed = false;

    std::string error;
    if (!cargo_task_.start(request, &error)) {
        std::cerr << "[FSM][STATE_06][DUAL] " << error << std::endl;
        return false;
    }
    std::cout << "[FSM][STATE_06][DUAL] task_id=" << task_id
              << " external any-marker -> slot B" << std::endl;
    return true;
}

bool State06Transfer::startDualPlaceSourceTask() {
    if (!selected_place_target_valid_) {
        return false;
    }

    const std::string worker_path =
        common::envOrExamplePath("RUIKANG_GRASP_WORKER", "arm_grasp_py/roarm_grasp_worker.py");
    const std::string cargo_config =
        common::envOrExamplePath("RUIKANG_CARGO_CONFIG", "config/cargo_storage_params.json");
    const std::string task_id = common::makeArmTaskId("state06-slot-a-platform");

    common::ArmTaskRequest request;
    request.worker_path = worker_path;
    request.config_path = state06ConfigPath();
    request.result_path = "/tmp/ruikang_" + task_id + ".json";
    request.log_path = "/tmp/ruikang_state06_slot_a_platform.log";
    request.mode = "slot_to_place";
    request.task_id = task_id;
    request.extra_args = {
        "--cargo-config", cargo_config,
        "--slot", "A",
        "--place-target-mm",
        std::to_string(selected_place_target_mm_[0]),
        std::to_string(selected_place_target_mm_[1]),
        std::to_string(selected_place_target_mm_[2]),
    };
    request.expectation.slot = "A";
    request.expectation.destination = "state06_platform";
    request.expectation.expected_arm_safe_for_locomotion_assumed = true;

    std::string error;
    if (!cargo_task_.start(request, &error)) {
        std::cerr << "[FSM][STATE_06][DUAL] " << error << std::endl;
        return false;
    }
    std::cout << "[FSM][STATE_06][DUAL] task_id=" << task_id
              << " slot A -> State06 target=[" << selected_place_target_mm_[0] << ","
              << selected_place_target_mm_[1] << ","
              << selected_place_target_mm_[2] << "]" << std::endl;
    return true;
}

void State06Transfer::scheduleSourceABranch(
    StateMachine* sm,
    const std::chrono::steady_clock::time_point& now
) {
    if (!sm) return;
    cargo_task_.cancelAndWait(nullptr);
    dual_task_started_ = false;
    task_cancel_requested_ = false;
    dual_retry_count_ = 0;

    if (!isTrackedAt(
            sm->cargo.state5_item,
            common::CargoLocation::BACK_SLOT_A)) {
        std::cout << "[FSM][STATE_06] A branch skipped: slot A is not committed"
                  << std::endl;
        finishArmBranches(sm, now);
        return;
    }
    const bool b_committed = isTrackedAt(
        sm->cargo.state6_item,
        common::CargoLocation::BACK_SLOT_B
    );
    if (b_committed && vacated_place_target_valid_) {
        selected_place_target_mm_ = vacated_place_target_mm_;
        selected_place_target_valid_ = true;
        std::cout << "[FSM][STATE_06] A target source=committed B dynamic vacancy"
                  << std::endl;
    } else if (fallback_place_target_valid_) {
        selected_place_target_mm_ = fallback_place_target_mm_;
        selected_place_target_valid_ = true;
        std::cout << "[FSM][STATE_06] A target source=fallback_place_target_mm"
                  << std::endl;
    } else {
        selected_place_target_valid_ = false;
        common::degradeCargoFlow(sm->cargo);
        std::cerr << "[FSM][STATE_06] A branch skipped: fallback target unavailable"
                  << std::endl;
        finishArmBranches(sm, now);
        return;
    }

    const bool arm_can_chain =
        sm->cargo.gripper_empty_assumed &&
        (sm->cargo.arm_safe_for_locomotion_assumed || state06_handoff_ready_);
    if (!arm_can_chain) {
        beginRecovery(
            sm,
            "shared gripper/arm must be recovered before independent A branch",
            sm->cargo.gripper_empty_assumed,
            Phase::DUAL_MOVE_SOURCE_A_TO_PLATFORM,
            true
        );
        return;
    }

    phase_ = Phase::DUAL_MOVE_SOURCE_A_TO_PLATFORM;
    phase_start_ = now;
    std::cout << "[FSM][STATE_06] starting independent A branch" << std::endl;
}

void State06Transfer::finishArmBranches(
    StateMachine* sm,
    const std::chrono::steady_clock::time_point& now
) {
    if (!sm) return;
    cargo_task_.cancelAndWait(nullptr);
    dual_task_started_ = false;
    task_cancel_requested_ = false;
    if (sm->cargo.gripper_empty_assumed &&
        sm->cargo.arm_safe_for_locomotion_assumed) {
        beginTurnExit(sm, now);
        return;
    }
    beginRecovery(
        sm,
        "arm branches finished with a non-stowed shared arm",
        sm->cargo.gripper_empty_assumed,
        Phase::TURN_EXIT,
        false
    );
}

void State06Transfer::beginRecovery(
    StateMachine* sm,
    const std::string& message,
    bool known_empty,
    Phase resume_phase,
    bool resume_after_success
) {
    cargo_task_.cancelAndWait(nullptr);
    dual_task_started_ = false;
    task_cancel_requested_ = false;
    setError(message);
    if (!sm) return;
    sm->stopArmHomeWorker();
    common::degradeCargoFlow(sm->cargo);
    common::inhibitLocomotion(sm->cargo);
    if (sm->robot_driver) sm->robot_driver->move(0, 0, 0);
    recovery_known_empty_ = known_empty;
    recovery_resume_phase_ = resume_phase;
    recovery_resume_after_success_ = resume_after_success;
    state06_handoff_ready_ = false;
    phase_ = Phase::RECOVERY_STOW;
    phase_start_ = std::chrono::steady_clock::now();
    std::cerr << "[FSM][STATE_06][RECOVERY] " << message
              << "; " << (known_empty ? "empty stow" : "public release then stow")
              << std::endl;
    if (!sm->startArmCargoStow("state06 branch recovery: " + message, known_empty)) {
        std::cerr << "[FSM][STATE_06][RECOVERY] worker could not start; branches stop"
                  << std::endl;
        beginTurnExit(sm, phase_start_);
    }
}

void State06Transfer::beginTurnExit(
    StateMachine* sm,
    const std::chrono::steady_clock::time_point& now
) {
    if (sm && sm->robot_driver) sm->robot_driver->move(0, 0, 0);
    phase_ = Phase::EXIT_SHIFT_LEFT;
    accumulated_yaw_ = 0.0f;
    exit_shift_pose_initialized_ = false;
    exit_shift_actual_left_ = 0.0f;
    exit_shift_last_pose_sequence_ = 0;
    phase_start_ = now;
    log_tick_ = 0;
    std::cout << "[FSM][STATE_06] exit left shift 4cm before exit turn"
              << std::endl;
}

void State06Transfer::pollRecoveryStow(
    StateMachine* sm,
    const std::chrono::steady_clock::time_point& now
) {
    if (!sm) return;
    if (sm->robot_driver) sm->robot_driver->move(0, 0, 0);
    const float elapsed = std::chrono::duration<float>(now - phase_start_).count();

    if (sm->armHomePoseSucceeded() && !sm->armHomeWorkerRunning()) {
        // cargo_stow success means either an empty stow completed or a
        // holding/unknown item was released at the public point first.
        sm->cargo.gripper_empty_assumed = true;
        sm->cargo.arm_safe_for_locomotion_assumed = true;
        const Phase resume = recovery_resume_phase_;
        const bool resume_branch = recovery_resume_after_success_;
        recovery_resume_after_success_ = false;
        std::cout << "[FSM][STATE_06][RECOVERY] completed"
                  << (resume_branch ? "; resuming eligible branch" : "; exiting")
                  << std::endl;
        if (resume_branch) {
            dual_retry_count_ = 0;
            dual_task_started_ = false;
            task_cancel_requested_ = false;
            if (resume == Phase::DUAL_MOVE_SOURCE_A_TO_PLATFORM) {
                scheduleSourceABranch(sm, now);
            } else {
                phase_ = resume;
                phase_start_ = now;
            }
        } else {
            beginTurnExit(sm, now);
        }
        return;
    }

    if (sm->armHomePoseFailed() || elapsed >= config::cargo::DEGRADED_STOW_TIMEOUT) {
        std::cerr << "[FSM][STATE_06][RECOVERY] cargo recovery "
                  << (sm->armHomePoseFailed() ? "failed" : "timed out")
                  << " after " << elapsed
                  << "s; no empty/safe state is fabricated" << std::endl;
        sm->stopArmHomeWorker();
        recovery_resume_after_success_ = false;
        beginTurnExit(sm, now);
    }
}

void State06Transfer::setError(const std::string& message) {
    if (error_message_.empty()) {
        error_message_ = message;
        std::cerr << "[FSM][STATE_06][ERROR] " << error_message_ << std::endl;
    }
}

} // namespace fsm
} // namespace ruikang
