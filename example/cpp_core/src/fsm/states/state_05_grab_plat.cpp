#include "fsm/states/state_05_grab_plat.hpp"

#include "common/cargo_state.hpp"
#include "common/config.hpp"
#include "common/path_utils.hpp"
#include "fsm/state_machine.hpp"
#include "fsm/states/state_06_transfer.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <iostream>
#include <sstream>
#include <string>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

namespace ruikang {
namespace fsm {

namespace {

constexpr int DUAL_SLOT_MAX_ATTEMPTS = 2;

void sendRoundTagReset() {
    const int sock = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        std::cerr << "[STATE_05] round-tag reset socket failed" << std::endl;
        return;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(8081);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    const char* payload =
        "{\"go2_tag_mode\":\"round_only\",\"round_tag_session\":\"reset\"}";
    const ssize_t sent = ::sendto(
        sock,
        payload,
        std::strlen(payload),
        0,
        reinterpret_cast<const sockaddr*>(&addr),
        sizeof(addr)
    );
    ::close(sock);
    if (sent < 0) {
        std::cerr << "[STATE_05] round-tag session reset send failed"
                  << std::endl;
    } else {
        std::cout << "[STATE_05] round-tag history/session reset requested"
                  << std::endl;
    }
}

} // namespace

State05GrabPlat::~State05GrabPlat() {
    stopAllWorkers();
}

void State05GrabPlat::enter(StateMachine* sm) {
    std::cout << "\n[FSM] >>> Enter STATE_05: fixed dual_slot cargo flow" << std::endl;
    sendGo2TagMode("round_only");
    phase_ = Phase::GRASPING;
    dual_attempt_ = 0;
    recovery_gripper_known_empty_ = false;
    accumulated_yaw_ = 0.0f;
    error_message_.clear();
    result_path_.clear();
    log_tick_ = 0;
    phase_start_ = std::chrono::steady_clock::now();
    resetArucoSearch(phase_start_);
    round_session_floor_ = 0;
    round_last_frame_id_ = -1;
    round_vote_tag1_ = 0;
    round_vote_tag2_ = 0;
    round_vote_valid_frames_ = 0;
    round_vote_total_frames_ = 0;
    round_align_step_ = RoundTagAlignStep::INITIAL_SETTLE;
    round_align_stable_frames_ = 0;
    round_align_lost_frames_ = 0;
    round_align_pulse_count_ = 0;
    round_align_last_direction_ = 1.0f;
    round_align_pulse_vy_ = 0.0f;
    round_align_pulse_vyaw_ = 0.0f;
    round_align_start_ = phase_start_;
    round_align_step_start_ = phase_start_;

    if (sm->robot_driver) {
        sm->robot_driver->move(0.0f, 0.0f, 0.0f);
    }
    sm->stopArmHomeWorker();

    std::cout << "[FSM][STATE_05] cargo flow=dual_slot (fixed)" << std::endl;

    if (canSafelySkipDualTask(sm)) {
        phase_ = Phase::POST_SHIFT;
        phase_start_ = std::chrono::steady_clock::now();
        std::cout << "[FSM][STATE_05] slot A already contains the assumed State05 cargo; "
                     "skipping the idempotent transfer."
                  << std::endl;
        return;
    }

    common::markCargoUncertain(sm->cargo.state5_item);
    common::inhibitLocomotion(sm->cargo);
    std::string launch_error;
    if (!startDualSlotAttempt(launch_error)) {
        handleDualStartFailure(sm, launch_error);
    }
}

void State05GrabPlat::execute(StateMachine* sm) {
    if (!sm->robot_driver) return;

    const auto now = std::chrono::steady_clock::now();
    const float dt_phase = std::chrono::duration<float>(now - phase_start_).count();

    if (phase_ == Phase::RECOVERY_STOW) {
        sm->robot_driver->move(0.0f, 0.0f, 0.0f);
        pollRecoveryStow(sm, now);
        return;
    }

    if (!common::cargoFlowDegraded(sm->cargo) && phase_ != Phase::GRASPING &&
        (sm->cargo.state5_item.basis != common::CargoStateBasis::TIMED_ASSUMPTION ||
         sm->cargo.state5_item.location != common::CargoLocation::BACK_SLOT_A ||
         !sm->cargo.gripper_empty_assumed ||
         !sm->cargo.arm_safe_for_locomotion_assumed)) {
        const bool gripper_known_empty = sm->cargo.gripper_empty_assumed;
        beginRecoveryStow(
            sm,
            "Cargo/arm interlock rejected State05 locomotion.",
            true,
            gripper_known_empty
        );
        return;
    }

    if (phase_ == Phase::GRASPING) {
        sm->robot_driver->move(0.0f, 0.0f, 0.0f);
        pollDualSlotWorker(sm);
        return;
    }

    if (phase_ == Phase::POST_SHIFT) {
        if (dt_phase > config::s05::POST_GRASP_SHIFT_DURATION) {
            std::cout << "[FSM][STATE_05] POST_SHIFT complete -> POST_TURN" << std::endl;
            sm->robot_driver->move(0.0f, 0.0f, 0.0f);
            phase_ = Phase::POST_TURN;
            accumulated_yaw_ = 0.0f;
            phase_start_ = now;
            return;
        }
        sm->robot_driver->move(0.0f, config::s05::POST_GRASP_SHIFT_VY, 0.0f);
        if (++log_tick_ % 30 == 0) {
            std::cout << "[STATE_05][SHIFT] " << dt_phase << "s / "
                      << config::s05::POST_GRASP_SHIFT_DURATION << "s" << std::endl;
        }
        return;
    }

    if (phase_ == Phase::POST_TURN) {
        accumulated_yaw_ = dt_phase * config::s05::POST_GRASP_TURN_VYAW;
        if (accumulated_yaw_ >= config::s05::POST_GRASP_TURN_TARGET) {
            std::cout << "[FSM][STATE_05] POST_TURN complete -> ARUCO_ALIGN" << std::endl;
            sm->robot_driver->move(0.0f, 0.0f, 0.0f);
            phase_ = Phase::ARUCO_ALIGN;
            phase_start_ = now;
            round_search_start_ = now;
            resetArucoSearch(now);
            // 固定旋转完成、正式开始扫描时才清空圆码历史，避免抓取、
            // 侧移和旋转期间积累的旧稳定编号被立即采用。
            sm->memorized_tag = 0;
            round_session_floor_ =
                sm->vision_data.round_tag_session_id;
            round_last_frame_id_ =
                sm->vision_data.round_tag_frame_id;
            round_vote_tag1_ = 0;
            round_vote_tag2_ = 0;
            round_vote_valid_frames_ = 0;
            round_vote_total_frames_ = 0;
            sendRoundTagReset();
            std::cout
                << "[STATE_05][TAG_SESSION] 已清空旧编号；session_floor="
                << round_session_floor_
                << " frame_floor=" << round_last_frame_id_
                << "，保持原左右扫描；首次稳定看到圆码后停车多帧投票"
                << std::endl;
            return;
        }
        sm->robot_driver->move(0.0f, 0.0f, config::s05::POST_GRASP_TURN_VYAW);
        if (++log_tick_ % 10 == 0) {
            std::cout << "[STATE_05][TURN] "
                      << (accumulated_yaw_ * 180.0f / 3.14159f)
                      << " deg / 90 deg" << std::endl;
        }
        return;
    }

    if (phase_ == Phase::ARUCO_ALIGN) {
        const float cx = sm->vision_data.aruco_center_x;
        const float round_search_elapsed = std::chrono::duration<float>(
            now - round_search_start_).count();

        if (round_search_elapsed > config::s05::ARUCO_ALIGN_TIMEOUT) {
            std::cout << "[FSM][STATE_05] platform-tag alignment timed out -> State06"
                      << std::endl;
            sm->robot_driver->move(0.0f, 0.0f, 0.0f);
            sm->changeState(new State06Transfer());
            return;
        }

        const int session_id = sm->vision_data.round_tag_session_id;
        const int frame_id = sm->vision_data.round_tag_frame_id;
        const bool fresh_session = session_id > round_session_floor_;
        const bool fresh_frame =
            fresh_session &&
            frame_id >= 0 &&
            frame_id != round_last_frame_id_;

        if (fresh_frame) {
            round_last_frame_id_ = frame_id;
            const int platform_tag = sm->vision_data.platform_tag;
            const bool valid_platform =
                cx >= 0.0f && (platform_tag == 1 || platform_tag == 2);

            std::cout << "[STATE_05][TAG_FRESH] session=" << session_id
                      << " frame=" << frame_id
                      << " platform_tag=" << platform_tag
                      << " cx=" << cx
                      << std::endl;

            if (valid_platform) {
                // 这一帧只负责触发停车，不参与最终投票。重新开圆码会话，
                // 排除扫描运动期间已经积累的模糊帧和历史稳定结果。
                last_search_vyaw_ = 0.0f;
                sm->robot_driver->move(0.0f, 0.0f, 0.0f);
                sm->memorized_tag = 0;
                phase_ = Phase::ROUND_TAG_ALIGN;
                phase_start_ = now;
                round_align_start_ = now;
                round_align_step_start_ = now;
                round_align_step_ = RoundTagAlignStep::INITIAL_SETTLE;
                round_align_stable_frames_ = 0;
                round_align_lost_frames_ = 0;
                round_align_pulse_count_ = 0;
                round_align_last_direction_ =
                    cx < config::s05::ROUND_TAG_ALIGN_TARGET_CX ? 1.0f : -1.0f;
                round_align_pulse_vy_ = 0.0f;
                round_align_pulse_vyaw_ = 0.0f;
                round_session_floor_ = session_id;
                round_last_frame_id_ = frame_id;
                round_vote_tag1_ = 0;
                round_vote_tag2_ = 0;
                round_vote_valid_frames_ = 0;
                round_vote_total_frames_ = 0;
                sendRoundTagReset();
                std::cout << "[STATE_05][ROUND_ALIGN_START] trigger_tag="
                          << platform_tag << " cx=" << cx
                          << "; trigger/history discarded, starting pulse alignment"
                          << std::endl;
                return;
            }
        }

        // 保留老版本运动：等待新会话、新帧及连续编号期间始终左右扫描。
        const float vyaw = nextArucoSearchVyaw(now);
        sm->robot_driver->move(0.0f, 0.0f, vyaw);
        if (++log_tick_ % 20 == 0) {
            std::cout << "[STATE_05][TAG] searching dt=" << dt_phase
                      << "s yaw_offset="
                      << (search_yaw_offset_ * 180.0f / 3.14159f)
                      << " deg dir=" << (search_direction_ > 0.0f ? "L" : "R")
                      << " session=" << session_id
                      << " floor=" << round_session_floor_
                      << " frame=" << frame_id
                      << " cx=" << cx
                      << " platform_tag=" << sm->vision_data.platform_tag
                      << std::endl;
        }
        return;
    }

    if (phase_ == Phase::ROUND_TAG_ALIGN) {
        const float align_elapsed = std::chrono::duration<float>(
            now - round_align_start_).count();
        const float step_elapsed = std::chrono::duration<float>(
            now - round_align_step_start_).count();

        const bool pulse_budget_exhausted =
            round_align_step_ == RoundTagAlignStep::MEASURE &&
            round_align_pulse_count_ >= config::s05::ROUND_TAG_ALIGN_MAX_PULSES;
        if (align_elapsed >= config::s05::ROUND_TAG_ALIGN_TIMEOUT ||
            pulse_budget_exhausted) {
            beginRoundTagConfirm(
                sm,
                now,
                align_elapsed >= config::s05::ROUND_TAG_ALIGN_TIMEOUT
                    ? "alignment timeout; use current best pose"
                    : "maximum alignment pulses reached; use current best pose"
            );
            return;
        }

        if (round_align_step_ == RoundTagAlignStep::INITIAL_SETTLE) {
            sm->robot_driver->move(0.0f, 0.0f, 0.0f);
            if (step_elapsed >= config::s05::ROUND_TAG_ALIGN_INITIAL_SETTLE_TIME) {
                round_align_step_ = RoundTagAlignStep::MEASURE;
                round_align_step_start_ = now;
            }
            return;
        }

        if (round_align_step_ == RoundTagAlignStep::PULSE) {
            if (step_elapsed < config::s05::ROUND_TAG_ALIGN_PULSE_TIME) {
                sm->robot_driver->move(
                    0.0f,
                    round_align_pulse_vy_,
                    round_align_pulse_vyaw_
                );
            } else {
                sm->robot_driver->move(0.0f, 0.0f, 0.0f);
                round_align_step_ = RoundTagAlignStep::SETTLE;
                round_align_step_start_ = now;
            }
            return;
        }

        if (round_align_step_ == RoundTagAlignStep::SETTLE) {
            sm->robot_driver->move(0.0f, 0.0f, 0.0f);
            if (step_elapsed >= config::s05::ROUND_TAG_ALIGN_SETTLE_TIME) {
                round_align_step_ = RoundTagAlignStep::MEASURE;
                round_align_step_start_ = now;
            }
            return;
        }

        sm->robot_driver->move(0.0f, 0.0f, 0.0f);
        const int session_id = sm->vision_data.round_tag_session_id;
        const int frame_id = sm->vision_data.round_tag_frame_id;
        const bool fresh_frame =
            session_id > round_session_floor_ &&
            frame_id >= 0 &&
            frame_id != round_last_frame_id_;
        if (!fresh_frame) {
            return;
        }

        round_last_frame_id_ = frame_id;
        const float cx = sm->vision_data.aruco_center_x;
        // aruco_center_x is intentionally retained by the vision process between
        // frames. Gate it with the current stable detection flag so a stale
        // centre cannot drive another lateral pulse after the tag leaves view.
        if (sm->vision_data.aruco_detected && cx >= 0.0f) {
            round_align_lost_frames_ = 0;
            const float error_px = cx - config::s05::ROUND_TAG_ALIGN_TARGET_CX;
            if (std::fabs(error_px) <= config::s05::ROUND_TAG_ALIGN_TOL_PX) {
                ++round_align_stable_frames_;
                std::cout << "[STATE_05][ROUND_ALIGN_OK] cx=" << cx
                          << " error=" << error_px << "px stable="
                          << round_align_stable_frames_ << "/"
                          << config::s05::ROUND_TAG_ALIGN_STABLE_FRAMES
                          << std::endl;
                if (round_align_stable_frames_ >=
                    config::s05::ROUND_TAG_ALIGN_STABLE_FRAMES) {
                    beginRoundTagConfirm(sm, now, "tag centered on 3 fresh frames");
                }
                return;
            }

            round_align_stable_frames_ = 0;
            // Tag left in image: move/turn left. Tag right: move/turn right.
            const float direction = error_px < 0.0f ? 1.0f : -1.0f;
            round_align_last_direction_ = direction;
            round_align_pulse_vy_ =
                direction * config::s05::ROUND_TAG_ALIGN_PULSE_VY;
            round_align_pulse_vyaw_ =
                direction * config::s05::ROUND_TAG_ALIGN_PULSE_VYAW;
            ++round_align_pulse_count_;
            round_align_step_ = RoundTagAlignStep::PULSE;
            round_align_step_start_ = now;
            std::cout << "[STATE_05][ROUND_ALIGN_PULSE] cx=" << cx
                      << " error=" << error_px << "px pulse="
                      << round_align_pulse_count_ << "/"
                      << config::s05::ROUND_TAG_ALIGN_MAX_PULSES
                      << " cmd(vy=" << round_align_pulse_vy_
                      << ",yaw=" << round_align_pulse_vyaw_ << ")"
                      << std::endl;
            return;
        }

        round_align_stable_frames_ = 0;
        ++round_align_lost_frames_;
        if (round_align_lost_frames_ >=
            config::s05::ROUND_TAG_ALIGN_LOST_FRAMES_BEFORE_HEAD_PULSE) {
            // Lost tag: head-only pulse; do not add lateral drift.
            round_align_pulse_vy_ = 0.0f;
            round_align_pulse_vyaw_ = round_align_last_direction_
                * config::s05::ROUND_TAG_ALIGN_PULSE_VYAW;
            round_align_lost_frames_ = 0;
            ++round_align_pulse_count_;
            round_align_step_ = RoundTagAlignStep::PULSE;
            round_align_step_start_ = now;
            std::cout << "[STATE_05][ROUND_ALIGN_LOST] head-only pulse="
                      << round_align_pulse_count_ << "/"
                      << config::s05::ROUND_TAG_ALIGN_MAX_PULSES
                      << " yaw=" << round_align_pulse_vyaw_ << std::endl;
        }
        return;
    }

    if (phase_ == Phase::ROUND_TAG_CONFIRM) {
        sm->robot_driver->move(0.0f, 0.0f, 0.0f);

        const float round_search_elapsed = std::chrono::duration<float>(
            now - round_search_start_).count();
        if (round_search_elapsed > config::s05::ARUCO_ALIGN_TIMEOUT) {
            std::cout << "[FSM][STATE_05] round-tag voting timed out -> State06"
                      << std::endl;
            sm->changeState(new State06Transfer());
            return;
        }

        const int session_id = sm->vision_data.round_tag_session_id;
        const int frame_id = sm->vision_data.round_tag_frame_id;
        const float cx = sm->vision_data.aruco_center_x;
        const bool fresh_frame =
            session_id > round_session_floor_ &&
            frame_id >= 0 &&
            frame_id != round_last_frame_id_;

        if (fresh_frame) {
            round_last_frame_id_ = frame_id;
            if (dt_phase >= config::s05::ROUND_TAG_STOP_SETTLE_TIME) {
                ++round_vote_total_frames_;
                const int platform_tag = sm->vision_data.platform_tag;
                const bool valid_platform =
                    cx >= 0.0f && (platform_tag == 1 || platform_tag == 2);
                if (valid_platform) {
                    ++round_vote_valid_frames_;
                    if (platform_tag == 1) {
                        ++round_vote_tag1_;
                    } else {
                        ++round_vote_tag2_;
                    }
                }

                if ((round_vote_total_frames_ % 5) == 0) {
                    std::cout << "[STATE_05][ROUND_VOTE] elapsed="
                              << dt_phase << "s frame=" << frame_id
                              << " current=" << platform_tag
                              << " votes(1=" << round_vote_tag1_
                              << ",2=" << round_vote_tag2_
                              << ",valid=" << round_vote_valid_frames_
                              << ",total=" << round_vote_total_frames_
                              << ")" << std::endl;
                }
            }
        }

        const int winning_tag =
            round_vote_tag1_ >= round_vote_tag2_ ? 1 : 2;
        const int winning_votes = std::max(
            round_vote_tag1_, round_vote_tag2_);
        const int losing_votes = std::min(
            round_vote_tag1_, round_vote_tag2_);
        const float winning_ratio = round_vote_valid_frames_ > 0
            ? static_cast<float>(winning_votes)
                / static_cast<float>(round_vote_valid_frames_)
            : 0.0f;
        const bool observation_complete =
            dt_phase >= config::s05::ROUND_TAG_STOP_SETTLE_TIME
                + config::s05::ROUND_TAG_VOTE_DURATION;
        const bool vote_decisive =
            round_vote_valid_frames_
                >= config::s05::ROUND_TAG_MIN_VALID_FRAMES &&
            winning_votes - losing_votes
                >= config::s05::ROUND_TAG_MIN_VOTE_MARGIN &&
            winning_ratio >= config::s05::ROUND_TAG_MIN_WIN_RATIO;

        if (observation_complete && vote_decisive) {
            sm->memorized_tag = winning_tag;
            std::cout << "[FSM][STATE_05][ROUND_DECISION] platform_tag="
                      << sm->memorized_tag
                      << " votes(1=" << round_vote_tag1_
                      << ",2=" << round_vote_tag2_
                      << ") valid=" << round_vote_valid_frames_
                      << " ratio=" << winning_ratio
                      << " -> FINAL_ANGLE" << std::endl;
            phase_ = Phase::FINAL_ANGLE;
            accumulated_yaw_ = 0.0f;
            phase_start_ = now;
            return;
        }

        if (dt_phase >= config::s05::ROUND_TAG_MAX_CONFIRM_TIME) {
            // 不在1/2证据接近或有效帧过少时猜编号。恢复原左右扫描，
            // 但保留State05全局60秒上限，避免一直停住。
            std::cout << "[STATE_05][ROUND_RESCAN] 投票不足，votes(1="
                      << round_vote_tag1_ << ",2=" << round_vote_tag2_
                      << ") valid=" << round_vote_valid_frames_
                      << " ratio=" << winning_ratio
                      << "；恢复左右扫描重新寻找" << std::endl;
            phase_ = Phase::ARUCO_ALIGN;
            phase_start_ = now;
            resetArucoSearch(now);
            round_session_floor_ = session_id;
            round_last_frame_id_ = frame_id;
            round_vote_tag1_ = 0;
            round_vote_tag2_ = 0;
            round_vote_valid_frames_ = 0;
            round_vote_total_frames_ = 0;
            sendRoundTagReset();
            return;
        }
        return;
    }

    if (phase_ == Phase::FINAL_ANGLE) {
        accumulated_yaw_ = dt_phase * config::s05::FINAL_TURN_VYAW;
        if (accumulated_yaw_ >= config::s05::FINAL_RIGHT_ANGLE) {
            std::cout << "[FSM][STATE_05] FINAL_ANGLE complete -> State06" << std::endl;
            sm->robot_driver->move(0.0f, 0.0f, 0.0f);
            sm->changeState(new State06Transfer());
            return;
        }
        sm->robot_driver->move(0.0f, 0.0f, -config::s05::FINAL_TURN_VYAW);
    }
}

void State05GrabPlat::exit(StateMachine* sm) {
    if (sm->robot_driver) {
        sm->robot_driver->move(0.0f, 0.0f, 0.0f);
    }
    stopAllWorkers();
    sendGo2TagMode("mixed");
    std::cout << "[FSM] <<< Exit STATE_05" << std::endl;
}

bool State05GrabPlat::startDualSlotAttempt(std::string& error) {
    ++dual_attempt_;

    common::ArmTaskRequest request;
    request.worker_path =
        common::envOrExamplePath("RUIKANG_GRASP_WORKER", "arm_grasp_py/roarm_grasp_worker.py");
    request.config_path =
        common::envOrExamplePath("RUIKANG_GRASP_CONFIG", "config/aruco_grasp_params.json");
    const std::string cargo_config =
        common::envOrExamplePath("RUIKANG_CARGO_CONFIG", "config/cargo_storage_params.json");
    result_path_ = "/tmp/ruikang_state5_external_to_slot_a_" +
                   std::to_string(::getpid()) + "_attempt_" +
                   std::to_string(dual_attempt_) + ".json";
    request.result_path = result_path_;
    request.log_path = "/tmp/ruikang_state5_external_to_slot_a_attempt_" +
                       std::to_string(dual_attempt_) + ".log";
    request.mode = "external_to_slot";
    request.task_id = common::makeArmTaskId(
        "state05_external_to_slot_a_attempt_" + std::to_string(dual_attempt_)
    );
    request.extra_args = {"--cargo-config", cargo_config, "--slot", "A"};
    request.expectation.slot = std::string("A");
    request.expectation.destination = std::string("back_slot_a");

    if (!arm_task_client_.start(request, &error)) {
        if (error.empty()) error = "ArmTaskClient rejected the external_to_slot request.";
        return false;
    }

    error.clear();
    error_message_.clear();
    phase_start_ = std::chrono::steady_clock::now();
    std::cout << "[FSM][STATE_05][dual_slot] started external_to_slot slot=A attempt="
              << dual_attempt_ << "/" << DUAL_SLOT_MAX_ATTEMPTS
              << " task_id=" << request.task_id
              << " cargo_config=" << cargo_config
              << " log=" << request.log_path << std::endl;
    return true;
}

void State05GrabPlat::pollDualSlotWorker(StateMachine* sm) {
    const common::ArmTaskPoll poll = arm_task_client_.poll();
    if (poll.status != common::ArmTaskPollStatus::RUNNING &&
        poll.status != common::ArmTaskPollStatus::CANCEL_PENDING &&
        poll.result.has_value() &&
        common::armTaskDestinationCommitted(*poll.result)) {
        // A release milestone is persistent even when a later lift/stow
        // command changes the terminal task status to ERROR.
        completeDualTask(sm, *poll.result);
        return;
    }
    switch (poll.status) {
        case common::ArmTaskPollStatus::RUNNING:
        case common::ArmTaskPollStatus::CANCEL_PENDING:
            return;

        case common::ArmTaskPollStatus::SUCCESS:
            if (!poll.result.has_value()) {
                beginRecoveryStow(
                    sm,
                    "Strict arm task returned SUCCESS without a result.",
                    true,
                    false
                );
                return;
            }
            completeDualTask(sm, *poll.result);
            return;

        case common::ArmTaskPollStatus::ERROR:
            if (canRetryBeforeCargoMotion(poll)) {
                if (dual_attempt_ < DUAL_SLOT_MAX_ATTEMPTS) {
                    std::cerr << "[FSM][STATE_05][dual_slot] attempt " << dual_attempt_
                              << " failed before cargo motion started: " << poll.message
                              << "; retrying once." << std::endl;
                    arm_task_client_.cancelAndWait(nullptr);
                    std::string launch_error;
                    if (!startDualSlotAttempt(launch_error)) {
                        handleDualStartFailure(sm, launch_error);
                    }
                    return;
                }
                beginRecoveryStow(
                    sm,
                    "external_to_slot A failed again after its single safe retry: " +
                        poll.message,
                    false,
                    true
                );
                return;
            }
            beginRecoveryStow(
                sm,
                "external_to_slot A failed after cargo motion started or without a trusted "
                "pre-motion error result: " + poll.message,
                true,
                false
            );
            return;

        case common::ArmTaskPollStatus::UNCERTAIN:
        case common::ArmTaskPollStatus::HEARTBEAT_TIMEOUT:
        case common::ArmTaskPollStatus::PROTOCOL_ERROR:
        case common::ArmTaskPollStatus::PROCESS_EXITED:
        case common::ArmTaskPollStatus::CANCELLED:
        case common::ArmTaskPollStatus::IDLE:
            beginRecoveryStow(
                sm,
                std::string("external_to_slot A stopped with ") +
                    common::armTaskPollStatusName(poll.status) +
                    (poll.message.empty() ? std::string() : ": " + poll.message),
                true,
                false
            );
            return;
    }
}

void State05GrabPlat::handleDualStartFailure(
    StateMachine* sm,
    const std::string& message
) {
    std::cerr << "[FSM][STATE_05][dual_slot] attempt " << dual_attempt_
              << " could not start: " << message << std::endl;
    if (dual_attempt_ < DUAL_SLOT_MAX_ATTEMPTS) {
        std::string retry_error;
        if (startDualSlotAttempt(retry_error)) return;
        beginRecoveryStow(
            sm,
            "external_to_slot A could not start on either attempt; final error: " +
                retry_error,
            false,
            true
        );
        return;
    }
    beginRecoveryStow(
        sm,
        "external_to_slot A could not start after one retry: " + message,
        false,
        true
    );
}

void State05GrabPlat::beginRecoveryStow(
    StateMachine* sm,
    const std::string& message,
    bool invalidate_cargo,
    bool gripper_known_empty
) {
    stopAllWorkers();
    if (invalidate_cargo) {
        common::markCargoUncertain(sm->cargo.state5_item);
    }
    common::degradeCargoFlow(sm->cargo);
    common::inhibitLocomotion(sm->cargo);
    recovery_gripper_known_empty_ = gripper_known_empty;

    if (sm->robot_driver) {
        sm->robot_driver->move(0.0f, 0.0f, 0.0f);
    }

    phase_ = Phase::RECOVERY_STOW;
    phase_start_ = std::chrono::steady_clock::now();
    setError("DEGRADED_CONTINUE: " + message);

    const bool started = sm->startArmCargoStow(
        "state05 degraded recovery: " + message,
        gripper_known_empty
    );
    if (!started) {
        std::cerr << "[FSM][STATE_05][RECOVERY_STOW] recovery worker could not start: "
                  << sm->armHomeError() << std::endl;
    } else {
        std::cout << "[FSM][STATE_05][RECOVERY_STOW] started; deadline="
                  << config::cargo::DEGRADED_STOW_TIMEOUT
                  << "s gripper_known_empty=" << (gripper_known_empty ? "true" : "false")
                  << std::endl;
    }
}

void State05GrabPlat::pollRecoveryStow(
    StateMachine* sm,
    const std::chrono::steady_clock::time_point& now
) {
    const float elapsed = std::chrono::duration<float>(now - phase_start_).count();
    if (!sm->armHomeWorkerRunning() && sm->armHomePoseSucceeded()) {
        finishRecoveryStow(sm, "T122 stow completed");
        return;
    }
    if (!sm->armHomeWorkerRunning() && sm->armHomePoseFailed()) {
        finishRecoveryStow(sm, "T122 stow failed: " + sm->armHomeError());
        return;
    }
    if (elapsed >= config::cargo::DEGRADED_STOW_TIMEOUT) {
        sm->stopArmHomeWorker();
        finishRecoveryStow(
            sm,
            "cargo recovery exceeded the configured recovery deadline"
        );
    }
}

void State05GrabPlat::finishRecoveryStow(
    StateMachine* sm,
    const std::string& outcome
) {
    const bool arm_stowed = sm->armHomePoseSucceeded();
    if (arm_stowed) {
        // cargo_stow success proves empty/safe for both the known-empty path
        // and the holding/unknown public-release path.
        sm->cargo.gripper_empty_assumed = true;
        sm->cargo.arm_safe_for_locomotion_assumed = true;
    }

    phase_ = Phase::POST_SHIFT;
    phase_start_ = std::chrono::steady_clock::now();
    std::cerr << "[FSM][STATE_05][DEGRADED] " << outcome
              << "; continuing with POST_SHIFT."
              << std::endl;
}

bool State05GrabPlat::canSafelySkipDualTask(const StateMachine* sm) const {
    if (!sm) return false;
    const common::CargoItemState& item = sm->cargo.state5_item;
    return item.basis == common::CargoStateBasis::TIMED_ASSUMPTION &&
           item.location == common::CargoLocation::BACK_SLOT_A &&
           sm->cargo.gripper_empty_assumed &&
           sm->cargo.arm_safe_for_locomotion_assumed;
}

bool State05GrabPlat::canRetryBeforeCargoMotion(const common::ArmTaskPoll& poll) const {
    if (poll.status != common::ArmTaskPollStatus::ERROR || !poll.result.has_value()) {
        return false;
    }
    const common::ArmTaskResult& result = *poll.result;
    return result.status == common::ArmTaskStatus::ERROR &&
           !result.cargo_motion_started;
}

void State05GrabPlat::completeDualTask(
    StateMachine* sm,
    const common::ArmTaskResult& result
) {
    const bool release_committed =
        common::armTaskDestinationCommitted(result) &&
        result.mode == "external_to_slot" &&
        result.slot == "A" &&
        result.destination == "back_slot_a" &&
        result.state_basis == "timed_assumption" &&
        result.destination_assumed &&
        !result.source_empty_assumed &&
        result.gripper_state_assumed == common::ArmGripperState::EMPTY;
    if (!release_committed) {
        beginRecoveryStow(
            sm,
            "ArmTaskClient yielded a non-conforming external_to_slot success; cargo unchanged.",
            result.cargo_motion_started,
            !result.cargo_motion_started
        );
        return;
    }

    common::CargoItemState& item = sm->cargo.state5_item;
    if (!common::commitAssumedCargoTransition(
            item,
            common::CargoRole::STATE5_SOURCE,
            common::CargoLocation::BACK_SLOT_A)) {
        beginRecoveryStow(
            sm,
            "Illegal State05 cargo transition to slot A.",
            true,
            true
        );
        return;
    }
    sm->cargo.gripper_empty_assumed = true;
    sm->cargo.arm_safe_for_locomotion_assumed =
        result.arm_safe_for_locomotion_assumed;
    if (!common::cargoManifestInvariantHolds(sm->cargo)) {
        beginRecoveryStow(
            sm,
            "Cargo manifest invariant failed after State05 transfer.",
            false,
            true
        );
        return;
    }

    const bool full_success =
        result.status == common::ArmTaskStatus::SUCCESS &&
        result.arm_safe_for_locomotion_assumed;
    if (!full_success) {
        beginRecoveryStow(
            sm,
            "State05 cargo was committed at release, but post-release motion failed.",
            false,
            true
        );
        return;
    }

    error_message_.clear();
    phase_ = Phase::POST_SHIFT;
    phase_start_ = std::chrono::steady_clock::now();

    std::cout << "[FSM][STATE_05][dual_slot] strict success "
              << "destination=back_slot_a state_basis=timed_assumption -> POST_SHIFT"
              << std::endl;
}

void State05GrabPlat::stopAllWorkers() {
    std::string cleanup_error;
    if (!arm_task_client_.cancelAndWait(&cleanup_error) && !cleanup_error.empty()) {
        std::cerr << "[FSM][STATE_05] ArmTaskClient cleanup failed: "
                  << cleanup_error << std::endl;
    }
}

void State05GrabPlat::setError(const std::string& message) {
    if (error_message_.empty()) {
        error_message_ = message;
        std::cerr << "[FSM][STATE_05][ERROR] " << error_message_ << std::endl;
    }
}

void State05GrabPlat::beginRoundTagConfirm(
    StateMachine* sm,
    const std::chrono::steady_clock::time_point& now,
    const std::string& reason
) {
    sm->robot_driver->move(0.0f, 0.0f, 0.0f);
    sm->memorized_tag = 0;
    phase_ = Phase::ROUND_TAG_CONFIRM;
    phase_start_ = now;
    round_session_floor_ = sm->vision_data.round_tag_session_id;
    round_last_frame_id_ = sm->vision_data.round_tag_frame_id;
    round_vote_tag1_ = 0;
    round_vote_tag2_ = 0;
    round_vote_valid_frames_ = 0;
    round_vote_total_frames_ = 0;
    sendRoundTagReset();
    std::cout << "[STATE_05][ROUND_CONFIRM_START] " << reason
              << "; alignment observations cleared, settle="
              << config::s05::ROUND_TAG_STOP_SETTLE_TIME
              << "s vote=" << config::s05::ROUND_TAG_VOTE_DURATION
              << "s" << std::endl;
}

void State05GrabPlat::resetArucoSearch(
    const std::chrono::steady_clock::time_point& now
) {
    search_yaw_offset_ = 0.0f;
    search_direction_ = 1.0f;
    last_search_vyaw_ = 0.0f;
    search_last_update_ = now;
}

float State05GrabPlat::nextArucoSearchVyaw(
    const std::chrono::steady_clock::time_point& now
) {
    const float dt = std::chrono::duration<float>(now - search_last_update_).count();
    if (dt > 0.0f) {
        search_yaw_offset_ += last_search_vyaw_ * dt;
    }
    search_last_update_ = now;

    const float half_range = std::abs(config::s05::ARUCO_SEARCH_HALF_RANGE);
    const float speed = std::abs(config::s05::ARUCO_SEARCH_VYAW);
    if (half_range <= 0.0f || speed <= 0.0f) {
        search_yaw_offset_ = 0.0f;
        search_direction_ = 0.0f;
        last_search_vyaw_ = 0.0f;
        return 0.0f;
    }

    if (search_yaw_offset_ >= half_range) {
        search_yaw_offset_ = half_range;
        search_direction_ = -1.0f;
    } else if (search_yaw_offset_ <= -half_range) {
        search_yaw_offset_ = -half_range;
        search_direction_ = 1.0f;
    }

    last_search_vyaw_ = search_direction_ * speed;
    return last_search_vyaw_;
}

} // namespace fsm
} // namespace ruikang
