// State03：恢复原版路线，保留五框观测，转角改为 IMU 闭环。
// 路线时序仍为：左180° -> 右180° -> 左约86° -> State04。

#include "fsm/states/state_03_avoidance.hpp"
#include "fsm/states/state_04_stairs.hpp"
#include "fsm/state_machine.hpp"
#include "common/config.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>

namespace ruikang {
namespace fsm {

namespace {

static_assert(config::s03::SECOND_WALL_STOP_SAMPLE_FRAMES == 3,
              "second-wall sample storage expects exactly three frames");

bool validDepth(float distance) {
    return distance >= config::s03::DEPTH_MIN_VALID
        && distance <= config::s03::DEPTH_MAX_VALID;
}

float zoneHazardWithThresholds(
        float distance,
        float occupancy,
        float active_distance,
        float active_occupancy) {
    if (!validDepth(distance)
            || distance >= active_distance
            || occupancy < active_occupancy) {
        return 0.0f;
    }

    const float distance_score = std::clamp(
        (active_distance - distance)
            / (active_distance - config::s03::D5_DANGER_DIST),
        0.0f, 1.0f
    );
    const float occupancy_score = std::clamp(
        (occupancy - active_occupancy)
            / (1.0f - active_occupancy),
        0.0f, 1.0f
    );
    return 0.40f * distance_score + 0.60f * occupancy_score;
}

float zoneHazard(float distance, float occupancy) {
    return zoneHazardWithThresholds(
        distance,
        occupancy,
        config::s03::D5_ACTIVE_DIST,
        config::s03::D5_ACTIVE_OCCUPANCY
    );
}

float recenterZoneHazard(float distance, float occupancy) {
    return zoneHazardWithThresholds(
        distance,
        occupancy,
        config::s03::D5_RECENTER_ACTIVE_DIST,
        config::s03::D5_RECENTER_ACTIVE_OCCUPANCY
    );
}

bool frontWallZoneValid(float distance, float occupancy) {
    return validDepth(distance)
        && distance <= config::s03::D5_FRONT_WALL_MAX_DIST
        && occupancy >= config::s03::D5_FRONT_WALL_MIN_OCCUPANCY;
}

bool fullFrontWallVisible(const VisionData& vision) {
    return frontWallZoneValid(
               vision.depth_far_left, vision.depth_occ_far_left)
        && frontWallZoneValid(
               vision.depth_left, vision.depth_occ_left)
        && frontWallZoneValid(
               vision.depth_front, vision.depth_occ_front)
        && frontWallZoneValid(
               vision.depth_right, vision.depth_occ_right)
        && frontWallZoneValid(
               vision.depth_far_right, vision.depth_occ_far_right);
}

bool frontWallCoreVisible(const VisionData& vision) {
    return frontWallZoneValid(
               vision.depth_left, vision.depth_occ_left)
        && frontWallZoneValid(
               vision.depth_front, vision.depth_occ_front)
        && frontWallZoneValid(
               vision.depth_right, vision.depth_occ_right);
}

struct WallErrorEstimate {
    float error = 0.0f;
    float inner_error = 0.0f;
    float outer_error = 0.0f;
    bool outer_used = false;
};

WallErrorEstimate frontWallSymmetryError(const VisionData& vision) {
    WallErrorEstimate estimate;
    estimate.inner_error = vision.depth_right - vision.depth_left;
    estimate.outer_error = vision.depth_far_right - vision.depth_far_left;

    const bool outer_measurement_valid = frontWallZoneValid(
            vision.depth_far_left, vision.depth_occ_far_left)
        && frontWallZoneValid(
            vision.depth_far_right, vision.depth_occ_far_right);
    estimate.outer_used = outer_measurement_valid
        && std::fabs(estimate.outer_error - estimate.inner_error)
            <= config::s03::D5_ALIGN_OUTER_INNER_MAX_DIFF;
    estimate.error = estimate.outer_used
        ? 0.5f * (estimate.inner_error + estimate.outer_error)
        : estimate.inner_error;
    return estimate;
}

float wrapAngle(float angle) {
    constexpr float PI = 3.14159265358979323846f;
    constexpr float TWO_PI = 2.0f * PI;
    while (angle > PI) angle -= TWO_PI;
    while (angle < -PI) angle += TWO_PI;
    return angle;
}

} // namespace

void State03Avoidance::beginClosedLoopTurn(
        std::chrono::steady_clock::time_point now) {
    accumulated_yaw_ = 0.0f;
    last_measured_yaw_ = 0.0f;
    last_yaw_sequence_ = 0;
    turn_feedback_initialized_ = false;
    yaw_loss_active_ = false;
    turn_d5_lateral_active_ = false;
    turn_d5_lateral_direction_ = 0.0f;
    turn_d5_candidate_direction_ = 0.0f;
    turn_d5_confirm_frames_ = 0;
    turn_d5_release_frames_ = 0;
    turn_d5_commanded_shift_ = 0.0f;
    turn_d5_shift_limit_reached_ = false;
    second_turn_sweep_zone_logged_ = false;
    second_turn_d5_log_frames_ = 0;
    turn_settle_frames_ = 0;
    best_turn_progress_ = 0.0f;
    turn_d5_last_update_ = now;
    yaw_loss_start_ = now;
    turn_command_start_ = now;
    turn_progress_time_ = now;
    log_tick_ = 0;
}

State03Avoidance::TurnResult State03Avoidance::driveClosedLoopTurn(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        float direction,
        float target_angle,
        float forward_vx,
        float max_vyaw,
        float translation_slow_angle,
        float translation_stop_angle,
        float translation_slow_vx,
        const VisionData& vision,
        bool new_depth_frame,
        bool enable_d5_lateral_correction,
        const char* label) {
    float measured_yaw = 0.0f;
    std::uint64_t yaw_sequence = 0;
    const bool yaw_fresh = sm->robot_driver->getYaw(
        measured_yaw, yaw_sequence, config::s03::YAW_MAX_AGE
    );

    if (!yaw_fresh) {
        sm->robot_driver->move(0, 0, 0);
        if (!yaw_loss_active_) {
            yaw_loss_active_ = true;
            yaw_loss_start_ = now;
            std::cout << "[迷宫][Yaw停车] " << label
                      << " 姿态数据丢失，等待恢复" << std::endl;
        }

        const float loss_time = std::chrono::duration<float>(
            now - yaw_loss_start_
        ).count();
        if (loss_time > config::s03::YAW_LOSS_TIMEOUT) {
            std::cout << "[迷宫][Yaw故障] 连续 " << loss_time
                      << "s 没有新姿态，终止避障实验" << std::endl;
            return TurnResult::FAILED;
        }
        return TurnResult::RUNNING;
    }

    if (yaw_loss_active_) {
        // 不把等待反馈的时间计入转弯超时。
        turn_command_start_ += now - yaw_loss_start_;
        turn_progress_time_ += now - yaw_loss_start_;
        yaw_loss_active_ = false;
        std::cout << "[迷宫][Yaw恢复] " << label
                  << " 继续真实角度闭环" << std::endl;
    }

    if (!turn_feedback_initialized_) {
        turn_feedback_initialized_ = true;
        last_measured_yaw_ = measured_yaw;
        last_yaw_sequence_ = yaw_sequence;
        turn_command_start_ = now;
        turn_progress_time_ = now;
        sm->robot_driver->move(0, 0, 0);
        std::cout << "[迷宫][Yaw闭环] " << label
                  << " 起始 yaw=" << measured_yaw
                  << " rad，目标=" << target_angle * 180.0f / 3.14159265f
                  << "°" << std::endl;
        return TurnResult::RUNNING;
    }

    bool new_yaw_sample = false;
    if (yaw_sequence != last_yaw_sequence_) {
        new_yaw_sample = true;
        const float delta = wrapAngle(measured_yaw - last_measured_yaw_);
        last_measured_yaw_ = measured_yaw;
        last_yaw_sequence_ = yaw_sequence;

        if (std::abs(delta) > config::s03::YAW_MAX_SAMPLE_JUMP) {
            sm->robot_driver->move(0, 0, 0);
            std::cout << "[迷宫][Yaw故障] 检测到异常跳变 "
                      << delta * 180.0f / 3.14159265f
                      << "°，为避免误转已停车" << std::endl;
            return TurnResult::FAILED;
        }

        // direction=+1 左转，-1 右转。增量解包裹后，180°跨越 ±pi 也不会突变。
        accumulated_yaw_ += direction * delta;
        if (accumulated_yaw_ > best_turn_progress_ + 0.02f) {
            best_turn_progress_ = accumulated_yaw_;
            turn_progress_time_ = now;
        }

        if (accumulated_yaw_ < -config::s03::YAW_WRONG_DIRECTION_LIMIT) {
            sm->robot_driver->move(0, 0, 0);
            std::cout << "[迷宫][Yaw故障] 实际偏航与指令方向相反，已停车"
                      << std::endl;
            return TurnResult::FAILED;
        }
    }

    const float turn_time = std::chrono::duration<float>(
        now - turn_command_start_
    ).count();
    if (turn_time > config::s03::CLOSED_LOOP_TURN_TIMEOUT) {
        sm->robot_driver->move(0, 0, 0);
        std::cout << "[迷宫][Yaw故障] " << label << " 闭环转弯超时，实际转过 "
                  << accumulated_yaw_ * 180.0f / 3.14159265f << "°" << std::endl;
        return TurnResult::FAILED;
    }

    const float error = target_angle - accumulated_yaw_;
    const float no_progress_time = std::chrono::duration<float>(
        now - turn_progress_time_
    ).count();
    if (std::abs(error) > config::s03::TURN_ANGLE_TOLERANCE
            && no_progress_time > config::s03::YAW_PROGRESS_TIMEOUT) {
        sm->robot_driver->move(0, 0, 0);
        std::cout << "[迷宫][Yaw故障] 连续 " << no_progress_time
                  << "s 没有实际转角进展，已停车" << std::endl;
        return TurnResult::FAILED;
    }
    if (std::abs(error) <= config::s03::TURN_ANGLE_TOLERANCE) {
        sm->robot_driver->move(0, 0, 0);
        if (new_yaw_sample) ++turn_settle_frames_;
        if (turn_settle_frames_ >= config::s03::TURN_SETTLE_FRAMES) {
            return TurnResult::COMPLETED;
        }
        return TurnResult::RUNNING;
    }

    turn_settle_frames_ = 0;
    const float yaw_magnitude = std::clamp(
        config::s03::TURN_YAW_KP * std::abs(error),
        config::s03::TURN_MIN_VYAW,
        max_vyaw
    );
    const float correction_direction = error >= 0.0f ? direction : -direction;

    float turn_vy = 0.0f;
    if (enable_d5_lateral_correction) {
        const bool turn_depth_fresh = have_fresh_depth_
            && vision.depth_valid
            && std::chrono::duration<float>(
                now - last_depth_update_).count() <= config::s03::DEPTH_STALE_TIMEOUT;
        const bool turn_d5_angle_enabled =
            accumulated_yaw_ >= config::s03::FIRST_TURN_D5_ENABLE_ANGLE_START
            && accumulated_yaw_ <= config::s03::FIRST_TURN_D5_ENABLE_ANGLE_END;

        if (!turn_depth_fresh || !turn_d5_angle_enabled) {
            turn_d5_lateral_active_ = false;
            turn_d5_lateral_direction_ = 0.0f;
            turn_d5_candidate_direction_ = 0.0f;
            turn_d5_confirm_frames_ = 0;
            turn_d5_release_frames_ = 0;
        } else {
            const float left_hazard =
                config::s03::D5_OUTER_WEIGHT * zoneHazard(
                    vision.depth_far_left, vision.depth_occ_far_left)
                + zoneHazard(vision.depth_left, vision.depth_occ_left);
            const float right_hazard =
                zoneHazard(vision.depth_right, vision.depth_occ_right)
                + config::s03::D5_OUTER_WEIGHT * zoneHazard(
                    vision.depth_far_right, vision.depth_occ_far_right);
            const float imbalance = left_hazard - right_hazard;
            const float dominance = std::fabs(imbalance)
                / (left_hazard + right_hazard + 0.05f);

            if (new_depth_frame) {
                if (!turn_d5_lateral_active_) {
                    if (std::fabs(imbalance)
                                >= config::s03::FIRST_TURN_D5_START_IMBALANCE
                            && dominance
                                >= config::s03::FIRST_TURN_D5_START_DOMINANCE) {
                        const float candidate_direction =
                            imbalance > 0.0f ? -1.0f : 1.0f;
                        if (candidate_direction
                                == turn_d5_candidate_direction_) {
                            ++turn_d5_confirm_frames_;
                        } else {
                            turn_d5_candidate_direction_ = candidate_direction;
                            turn_d5_confirm_frames_ = 1;
                        }
                    } else {
                        turn_d5_candidate_direction_ = 0.0f;
                        turn_d5_confirm_frames_ = 0;
                    }

                    if (turn_d5_confirm_frames_
                            >= config::s03::FIRST_TURN_D5_CONFIRM_FRAMES) {
                        turn_d5_lateral_active_ = true;
                        turn_d5_lateral_direction_ =
                            turn_d5_candidate_direction_;
                        turn_d5_release_frames_ = 0;
                        std::cout
                            << "[迷宫][第一左转D5横移介入] "
                            << (turn_d5_lateral_direction_ < 0.0f
                                    ? "左侧偏近，向右轻移"
                                    : "右侧偏近，向左轻移")
                            << "；H(L=" << left_hazard
                            << ",R=" << right_hazard
                            << ") dominance=" << dominance << std::endl;
                    }
                } else {
                    const bool released = turn_d5_lateral_direction_ < 0.0f
                        ? imbalance <=
                            config::s03::FIRST_TURN_D5_RELEASE_IMBALANCE
                        : imbalance >=
                            -config::s03::FIRST_TURN_D5_RELEASE_IMBALANCE;
                    if (released) {
                        ++turn_d5_release_frames_;
                    } else {
                        turn_d5_release_frames_ = 0;
                    }

                    if (turn_d5_release_frames_
                            >= config::s03::FIRST_TURN_D5_RELEASE_FRAMES) {
                        std::cout
                            << "[迷宫][第一左转D5横移释放] H(L="
                            << left_hazard << ",R=" << right_hazard
                            << ") dominance=" << dominance
                            << std::endl;
                        turn_d5_lateral_active_ = false;
                        turn_d5_lateral_direction_ = 0.0f;
                        turn_d5_candidate_direction_ = 0.0f;
                        turn_d5_confirm_frames_ = 0;
                        turn_d5_release_frames_ = 0;
                    }
                }
            }
        }

        if (turn_d5_lateral_active_) {
            turn_vy = turn_d5_lateral_direction_
                * config::s03::FIRST_TURN_D5_MAX_VY;
        }
    } else if (direction < 0.0f) {
        // Second-turn-only rear-leg sweep protection. Never stop yaw here.
        const bool sweep_angle_enabled =
            accumulated_yaw_ >= config::s03::SECOND_TURN_SWEEP_ANGLE_START
            && accumulated_yaw_ <= config::s03::SECOND_TURN_SWEEP_ANGLE_END;
        const bool turn_depth_fresh = have_fresh_depth_
            && vision.depth_valid
            && std::chrono::duration<float>(
                now - last_depth_update_).count() <= config::s03::DEPTH_STALE_TIMEOUT;

        if (sweep_angle_enabled && !second_turn_sweep_zone_logged_) {
            second_turn_sweep_zone_logged_ = true;
            std::cout << "[迷宫][第二右转后腿扫掠保护] 进入55°~125°区间，"
                      << "弧线vx上限=" << config::s03::SECOND_TURN_SWEEP_VX
                      << "，IMU右转持续" << std::endl;
        }

        if (!sweep_angle_enabled || !turn_depth_fresh
                || turn_d5_shift_limit_reached_) {
            turn_d5_lateral_active_ = false;
            turn_d5_lateral_direction_ = 0.0f;
            turn_d5_candidate_direction_ = 0.0f;
            turn_d5_confirm_frames_ = 0;
            turn_d5_release_frames_ = 0;
        } else {
            const float left_hazard =
                config::s03::D5_OUTER_WEIGHT * zoneHazard(
                    vision.depth_far_left, vision.depth_occ_far_left)
                + zoneHazard(vision.depth_left, vision.depth_occ_left);
            const float right_hazard =
                zoneHazard(vision.depth_right, vision.depth_occ_right)
                + config::s03::D5_OUTER_WEIGHT * zoneHazard(
                    vision.depth_far_right, vision.depth_occ_far_right);
            const float imbalance = left_hazard - right_hazard;
            const float dominance = std::fabs(imbalance)
                / (left_hazard + right_hazard + 0.05f);

            if (new_depth_frame) {
                if (!turn_d5_lateral_active_) {
                    if (std::fabs(imbalance)
                                >= config::s03::SECOND_TURN_D5_START_IMBALANCE
                            && dominance
                                >= config::s03::SECOND_TURN_D5_START_DOMINANCE) {
                        const float candidate_direction =
                            imbalance > 0.0f ? -1.0f : 1.0f;
                        if (candidate_direction
                                == turn_d5_candidate_direction_) {
                            ++turn_d5_confirm_frames_;
                        } else {
                            turn_d5_candidate_direction_ = candidate_direction;
                            turn_d5_confirm_frames_ = 1;
                        }
                    } else {
                        turn_d5_candidate_direction_ = 0.0f;
                        turn_d5_confirm_frames_ = 0;
                    }

                    if (turn_d5_confirm_frames_
                            >= config::s03::SECOND_TURN_D5_CONFIRM_FRAMES) {
                        turn_d5_lateral_active_ = true;
                        turn_d5_lateral_direction_ =
                            turn_d5_candidate_direction_;
                        turn_d5_release_frames_ = 0;
                        std::cout << "[迷宫][第二右转D5横移介入] "
                                  << (turn_d5_lateral_direction_ < 0.0f
                                          ? "左侧近板，向右轻移"
                                          : "右侧近板，向左轻移")
                                  << "；H(L=" << left_hazard
                                  << ",R=" << right_hazard
                                  << ") dominance=" << dominance << std::endl;
                    }
                } else {
                    const bool released = turn_d5_lateral_direction_ < 0.0f
                        ? imbalance <=
                            config::s03::SECOND_TURN_D5_RELEASE_IMBALANCE
                        : imbalance >=
                            -config::s03::SECOND_TURN_D5_RELEASE_IMBALANCE;
                    if (released) {
                        ++turn_d5_release_frames_;
                    } else {
                        turn_d5_release_frames_ = 0;
                    }

                    if (turn_d5_release_frames_
                            >= config::s03::SECOND_TURN_D5_RELEASE_FRAMES) {
                        std::cout << "[迷宫][第二右转D5横移释放] H(L="
                                  << left_hazard << ",R=" << right_hazard
                                  << ") dominance=" << dominance << std::endl;
                        turn_d5_lateral_active_ = false;
                        turn_d5_lateral_direction_ = 0.0f;
                        turn_d5_candidate_direction_ = 0.0f;
                        turn_d5_confirm_frames_ = 0;
                        turn_d5_release_frames_ = 0;
                    }
                }

                if (++second_turn_d5_log_frames_ % 5 == 0) {
                    std::cout << "[迷宫][第二右转D5观察] angle="
                              << accumulated_yaw_ * 180.0f / 3.14159265f
                              << "° D5=[" << vision.depth_far_left << ","
                              << vision.depth_left << "," << vision.depth_front
                              << "," << vision.depth_right << ","
                              << vision.depth_far_right << "] H(L="
                              << left_hazard << ",R=" << right_hazard
                              << ") active=" << turn_d5_lateral_active_
                              << " shift<=" << turn_d5_commanded_shift_
                              << "m" << std::endl;
                }
            }

            if (turn_d5_lateral_active_) {
                const float command_dt = std::clamp(
                    std::chrono::duration<float>(
                        now - turn_d5_last_update_).count(),
                    0.0f, 0.10f);
                turn_vy = turn_d5_lateral_direction_
                    * config::s03::SECOND_TURN_D5_MAX_VY;
                turn_d5_commanded_shift_ += std::fabs(turn_vy) * command_dt;
                if (turn_d5_commanded_shift_
                        >= config::s03::SECOND_TURN_D5_MAX_SHIFT) {
                    turn_vy = 0.0f;
                    turn_d5_lateral_active_ = false;
                    turn_d5_shift_limit_reached_ = true;
                    std::cout << "[迷宫][第二右转D5横移限幅] 已达到"
                              << config::s03::SECOND_TURN_D5_MAX_SHIFT
                              << "m安全上限；取消横移但继续IMU右转"
                              << std::endl;
                }
            }
        }
        turn_d5_last_update_ = now;
    }

    // 各转弯独立决定末段是否先减速、再取消弧线前进；
    // 不论 vx 处于哪一档，IMU 转向始终继续完成。
    float turn_vx = error > translation_slow_angle
        ? forward_vx
        : (error > translation_stop_angle ? translation_slow_vx : 0.0f);
    if (!enable_d5_lateral_correction && direction < 0.0f
            && accumulated_yaw_ >= config::s03::SECOND_TURN_SWEEP_ANGLE_START
            && accumulated_yaw_ <= config::s03::SECOND_TURN_SWEEP_ANGLE_END) {
        turn_vx = std::min(
            turn_vx,
            turn_d5_lateral_active_
                ? config::s03::SECOND_TURN_D5_RISK_VX
                : config::s03::SECOND_TURN_SWEEP_VX
        );
    }
    sm->robot_driver->move(
        turn_vx, turn_vy, correction_direction * yaw_magnitude
    );

    if (new_yaw_sample && (++log_tick_ % 10 == 0)) {
        std::cout << "[迷宫][Yaw闭环][" << label << "] actual="
                  << accumulated_yaw_ * 180.0f / 3.14159265f
                  << "° target=" << target_angle * 180.0f / 3.14159265f
                  << "° error=" << error * 180.0f / 3.14159265f
                  << "° cmd(vx=" << turn_vx << ", vy=" << turn_vy
                  << ", yaw=" << correction_direction * yaw_magnitude << ")"
                  << std::endl;
    }
    return TurnResult::RUNNING;
}

void State03Avoidance::continueAfterFrontWallAlignFailure(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason) {
    sm->robot_driver->move(0, 0, 0);
    confirm_ticks_ = 0;
    front_wall_confirm_frames_ = 0;
    std::cout << "[迷宫][前墙校正降级继续] " << reason
              << "；不再原地结束，按当前路线进入转弯" << std::endl;

    if (event_count_ < 2) {
        phase_ = Phase::PRE_TURN_BUFFER;
        phase_start_ = now;
    } else {
        phase_ = Phase::FINAL_TURN;
        beginClosedLoopTurn(now);
        phase_start_ = now;
    }
}

void State03Avoidance::beginClosedLoopShift(
        std::chrono::steady_clock::time_point now) {
    shift_feedback_initialized_ = false;
    shift_pose_loss_active_ = false;
    shift_start_x_ = 0.0f;
    shift_start_y_ = 0.0f;
    shift_start_yaw_ = 0.0f;
    shifted_lateral_distance_ = 0.0f;
    last_shift_pose_sequence_ = 0;
    shift_settle_frames_ = 0;
    shift_start_time_ = now;
    shift_pose_loss_start_ = now;
    log_tick_ = 0;
}

State03Avoidance::ShiftResult State03Avoidance::driveClosedLoopShift(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        float target_lateral_distance,
        const VisionData& vision,
        const char* label) {
    float position_x = 0.0f;
    float position_y = 0.0f;
    float measured_yaw = 0.0f;
    std::uint64_t pose_sequence = 0;
    const bool pose_fresh = sm->robot_driver->getPose(
        position_x, position_y, measured_yaw, pose_sequence,
        config::s03::YAW_MAX_AGE
    );

    if (!pose_fresh) {
        sm->robot_driver->move(0, 0, 0);
        if (!shift_pose_loss_active_) {
            shift_pose_loss_active_ = true;
            shift_pose_loss_start_ = now;
            std::cout << "[迷宫][侧移停车] " << label
                      << " 里程计数据丢失，等待恢复" << std::endl;
        }
        const float loss_time = std::chrono::duration<float>(
            now - shift_pose_loss_start_
        ).count();
        if (loss_time > config::s03::YAW_LOSS_TIMEOUT) {
            std::cout << "[迷宫][侧移故障] 里程计连续丢失 "
                      << loss_time << "s，已停车" << std::endl;
            return ShiftResult::FAILED;
        }
        return ShiftResult::RUNNING;
    }

    if (shift_pose_loss_active_) {
        shift_start_time_ += now - shift_pose_loss_start_;
        shift_pose_loss_active_ = false;
        std::cout << "[迷宫][侧移恢复] " << label
                  << " 继续里程计闭环" << std::endl;
    }

    if (!shift_feedback_initialized_) {
        shift_feedback_initialized_ = true;
        shift_start_x_ = position_x;
        shift_start_y_ = position_y;
        shift_start_yaw_ = measured_yaw;
        last_shift_pose_sequence_ = pose_sequence;
        shift_start_time_ = now;
        sm->robot_driver->move(0, 0, 0);
        std::cout << "[迷宫][侧移闭环] " << label
                  << " 目标=" << target_lateral_distance * 100.0f
                  << "cm（正=左，负=右）" << std::endl;
        return ShiftResult::RUNNING;
    }

    const bool new_pose_sample = pose_sequence != last_shift_pose_sequence_;
    if (new_pose_sample) {
        last_shift_pose_sequence_ = pose_sequence;
        const float delta_x = position_x - shift_start_x_;
        const float delta_y = position_y - shift_start_y_;
        // 将世界坐标位移投影到侧移起始时的机身左方向。
        shifted_lateral_distance_ = -std::sin(shift_start_yaw_) * delta_x
                                  +  std::cos(shift_start_yaw_) * delta_y;
    }

    const bool moving_right = target_lateral_distance < 0.0f;
    const float guard_outer_distance = moving_right
        ? vision.depth_far_right : vision.depth_far_left;
    const float guard_inner_distance = moving_right
        ? vision.depth_right : vision.depth_left;
    const float guard_outer_occupancy = moving_right
        ? vision.depth_occ_far_right : vision.depth_occ_far_left;
    const float guard_inner_occupancy = moving_right
        ? vision.depth_occ_right : vision.depth_occ_left;
    const bool guard_blocked =
        (validDepth(guard_outer_distance)
            && guard_outer_distance < config::s03::SHIFT_GUARD_DIST
            && guard_outer_occupancy >= config::s03::SHIFT_GUARD_OCCUPANCY)
        || (validDepth(guard_inner_distance)
            && guard_inner_distance < config::s03::SHIFT_GUARD_DIST
            && guard_inner_occupancy >= config::s03::SHIFT_GUARD_OCCUPANCY);
    if (guard_blocked) {
        sm->robot_driver->move(0, 0, 0);
        std::cout << "[迷宫][侧移故障] " << label
                  << " 目标侧五框过近，已停车" << std::endl;
        return ShiftResult::FAILED;
    }

    const float shift_time = std::chrono::duration<float>(
        now - shift_start_time_
    ).count();
    if (shift_time > config::s03::SHIFT_TIMEOUT) {
        sm->robot_driver->move(0, 0, 0);
        std::cout << "[迷宫][侧移故障] " << label
                  << " 超时，实际=" << shifted_lateral_distance_ * 100.0f
                  << "cm" << std::endl;
        return ShiftResult::FAILED;
    }

    const float position_error = target_lateral_distance
                               - shifted_lateral_distance_;
    if (std::abs(position_error) <= config::s03::SHIFT_POSITION_TOLERANCE) {
        sm->robot_driver->move(0, 0, 0);
        if (new_pose_sample) ++shift_settle_frames_;
        if (shift_settle_frames_ >= config::s03::SHIFT_SETTLE_FRAMES) {
            return ShiftResult::COMPLETED;
        }
        return ShiftResult::RUNNING;
    }

    shift_settle_frames_ = 0;
    const float vy_command = position_error > 0.0f
        ? config::s03::CLOSED_LOOP_SHIFT_VY
        : -config::s03::CLOSED_LOOP_SHIFT_VY;
    const float yaw_error = wrapAngle(shift_start_yaw_ - measured_yaw);
    const float yaw_command = std::clamp(
        config::s03::SHIFT_YAW_KP * yaw_error,
        -config::s03::SHIFT_MAX_VYAW,
        config::s03::SHIFT_MAX_VYAW
    );
    sm->robot_driver->move(0, vy_command, yaw_command);

    if (new_pose_sample && (++log_tick_ % 5 == 0)) {
        std::cout << "[迷宫][侧移闭环][" << label << "] actual="
                  << shifted_lateral_distance_ * 100.0f
                  << "cm target=" << target_lateral_distance * 100.0f
                  << "cm cmd(vy=" << vy_command
                  << ", yaw=" << yaw_command << ")" << std::endl;
    }
    return ShiftResult::RUNNING;
}

void State03Avoidance::beginD5Recenter(
        std::chrono::steady_clock::time_point now) {
    beginClosedLoopShift(now);
    d5_recenter_active_ = false;
    d5_recenter_pending_ = false;
    d5_recenter_direction_ = 0.0f;
    d5_recenter_trigger_frames_ = 0;
    d5_recenter_need_latched_ = false;
    d5_recenter_latched_direction_ = 0.0f;
    d5_recenter_latched_imbalance_ = 0.0f;
    d5_recenter_confirm_frames_ = 0;
    d5_recenter_skip_frames_ = 0;
    d5_recenter_settling_ = false;
    d5_recenter_settle_attempts_ = 0;
    d5_recenter_measure_frames_ = 0;
    d5_recenter_front_wall_frames_ = 0;
    d5_recenter_left_hazard_sum_ = 0.0f;
    d5_recenter_right_hazard_sum_ = 0.0f;
    d5_recenter_round_start_distance_ = 0.0f;
    d5_recenter_settle_start_ = now;
}

State03Avoidance::ShiftResult State03Avoidance::driveD5Recenter(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const VisionData& vision,
        bool new_depth_frame) {
    float position_x = 0.0f;
    float position_y = 0.0f;
    float measured_yaw = 0.0f;
    std::uint64_t pose_sequence = 0;
    const bool pose_fresh = sm->robot_driver->getPose(
        position_x, position_y, measured_yaw, pose_sequence,
        config::s03::YAW_MAX_AGE
    );

    if (!pose_fresh) {
        sm->robot_driver->move(0, 0, 0);
        if (!shift_pose_loss_active_) {
            shift_pose_loss_active_ = true;
            shift_pose_loss_start_ = now;
            std::cout << "[迷宫][D5侧移停车] 里程计/航向数据丢失，等待恢复"
                      << std::endl;
        }
        const float loss_time = std::chrono::duration<float>(
            now - shift_pose_loss_start_).count();
        if (loss_time > config::s03::YAW_LOSS_TIMEOUT) {
            std::cout << "[迷宫][D5侧移故障] 位姿连续丢失 " << loss_time
                      << "s，已停车" << std::endl;
            return ShiftResult::FAILED;
        }
        return ShiftResult::RUNNING;
    }

    if (shift_pose_loss_active_) {
        shift_start_time_ += now - shift_pose_loss_start_;
        shift_pose_loss_active_ = false;
        std::cout << "[迷宫][D5侧移恢复] 位姿恢复" << std::endl;
    }

    if (!shift_feedback_initialized_) {
        shift_feedback_initialized_ = true;
        shift_start_x_ = position_x;
        shift_start_y_ = position_y;
        shift_start_yaw_ = measured_yaw;
        shifted_lateral_distance_ = 0.0f;
        last_shift_pose_sequence_ = pose_sequence;
        shift_start_time_ = now;
        sm->robot_driver->move(0, 0, 0);
        std::cout << "[迷宫][D5侧移] 开始测量左右危险度；正vy=左，负vy=右"
                  << std::endl;
        return ShiftResult::RUNNING;
    }

    const bool new_pose_sample = pose_sequence != last_shift_pose_sequence_;
    if (new_pose_sample) {
        last_shift_pose_sequence_ = pose_sequence;
        const float delta_x = position_x - shift_start_x_;
        const float delta_y = position_y - shift_start_y_;
        shifted_lateral_distance_ = -std::sin(shift_start_yaw_) * delta_x
                                  +  std::cos(shift_start_yaw_) * delta_y;
    }

    const float hazard_l2 = recenterZoneHazard(
        vision.depth_far_left, vision.depth_occ_far_left);
    const float hazard_l1 = recenterZoneHazard(
        vision.depth_left, vision.depth_occ_left);
    const float hazard_r1 = recenterZoneHazard(
        vision.depth_right, vision.depth_occ_right);
    const float hazard_r2 = recenterZoneHazard(
        vision.depth_far_right, vision.depth_occ_far_right);
    const float left_hazard = config::s03::D5_OUTER_WEIGHT * hazard_l2
                            + hazard_l1;
    const float right_hazard = hazard_r1
                             + config::s03::D5_OUTER_WEIGHT * hazard_r2;
    const float imbalance = left_hazard - right_hazard;

    if (!d5_recenter_active_) {
        if (new_depth_frame) {
            if (std::fabs(imbalance)
                    >= config::s03::D5_RECENTER_START_IMBALANCE) {
                ++d5_recenter_confirm_frames_;
                d5_recenter_skip_frames_ = 0;
            } else {
                d5_recenter_confirm_frames_ = 0;
                ++d5_recenter_skip_frames_;
            }
        }

        if (d5_recenter_confirm_frames_
                >= config::s03::D5_RECENTER_CONFIRM_FRAMES) {
            d5_recenter_direction_ = imbalance > 0.0f ? -1.0f : 1.0f;
            d5_recenter_active_ = true;
            d5_recenter_round_start_distance_ = 0.0f;
            std::cout << "[迷宫][D5侧移启动] H(L=" << left_hazard
                      << ",R=" << right_hazard << ") imbalance="
                      << imbalance << "，向"
                      << (d5_recenter_direction_ < 0.0f ? "右" : "左")
                      << "闭环侧移" << std::endl;
        } else if (d5_recenter_skip_frames_
                >= config::s03::D5_RECENTER_SKIP_FRAMES) {
            sm->robot_driver->move(0, 0, 0);
            std::cout << "[迷宫][D5侧移跳过] 左右危险度无需侧移，H(L="
                      << left_hazard << ",R=" << right_hazard << ")"
                      << std::endl;
            return ShiftResult::COMPLETED;
        } else {
            sm->robot_driver->move(0, 0, 0);
            return ShiftResult::RUNNING;
        }
    }

    const float directed_shift =
        d5_recenter_direction_ * shifted_lateral_distance_;
    const bool moving_right = d5_recenter_direction_ < 0.0f;
    const float guard_outer_distance = moving_right
        ? vision.depth_far_right : vision.depth_far_left;
    const float guard_inner_distance = moving_right
        ? vision.depth_right : vision.depth_left;
    const float guard_outer_occupancy = moving_right
        ? vision.depth_occ_far_right : vision.depth_occ_far_left;
    const float guard_inner_occupancy = moving_right
        ? vision.depth_occ_right : vision.depth_occ_left;
    const bool guard_blocked =
        (validDepth(guard_outer_distance)
            && guard_outer_distance < config::s03::SHIFT_GUARD_DIST
            && guard_outer_occupancy >= config::s03::SHIFT_GUARD_OCCUPANCY)
        || (validDepth(guard_inner_distance)
            && guard_inner_distance < config::s03::SHIFT_GUARD_DIST
            && guard_inner_occupancy >= config::s03::SHIFT_GUARD_OCCUPANCY);
    if (guard_blocked) {
        sm->robot_driver->move(0, 0, 0);
        std::cout << "[迷宫][D5侧移故障] 目标侧挡板过近，已停车；D="
                  << guard_outer_distance << "/" << guard_inner_distance
                  << "m" << std::endl;
        return ShiftResult::FAILED;
    }

    const float shift_time = std::chrono::duration<float>(
        now - shift_start_time_).count();
    if (shift_time > config::s03::D5_RECENTER_TIMEOUT) {
        sm->robot_driver->move(0, 0, 0);
        std::cout << "[迷宫][D5侧移故障] 总超时，settled/live="
                  << directed_shift * 100.0f
                  << "cm attempts=" << d5_recenter_settle_attempts_
                  << "，降级继续原流程" << std::endl;
        return ShiftResult::FAILED;
    }

    // 每轮完成后先充分停车，再只使用停车后的新深度帧复测。运动帧和
    // 刚停车时的摆动画面都不参与判断。
    if (d5_recenter_settling_) {
        sm->robot_driver->move(0, 0, 0);
        const float settle_time = std::chrono::duration<float>(
            now - d5_recenter_settle_start_).count();
        if (settle_time < config::s03::D5_RECENTER_SETTLE_TIME) {
            return ShiftResult::RUNNING;
        }

        if (new_depth_frame
                && d5_recenter_measure_frames_
                    < config::s03::D5_RECENTER_MEASURE_FRAMES) {
            ++d5_recenter_measure_frames_;
            d5_recenter_left_hazard_sum_ += left_hazard;
            d5_recenter_right_hazard_sum_ += right_hazard;
            if (fullFrontWallVisible(vision)) {
                ++d5_recenter_front_wall_frames_;
            }
            std::cout << "[迷宫][D5侧移停车测量] round="
                      << d5_recenter_settle_attempts_ << "/"
                      << config::s03::D5_RECENTER_MAX_SETTLE_ATTEMPTS
                      << " frame=" << d5_recenter_measure_frames_ << "/"
                      << config::s03::D5_RECENTER_MEASURE_FRAMES
                      << " H(L=" << left_hazard << ",R=" << right_hazard
                      << ") full_wall=" << fullFrontWallVisible(vision)
                      << std::endl;
        }

        if (d5_recenter_measure_frames_
                < config::s03::D5_RECENTER_MEASURE_FRAMES) {
            if (settle_time
                    > config::s03::D5_RECENTER_SETTLE_TIME
                        + config::s03::D5_RECENTER_MEASURE_TIMEOUT) {
                std::cout << "[迷宫][D5侧移测量超时] 停稳后未收到足够新深度帧，"
                          << "降级继续原流程" << std::endl;
                return ShiftResult::FAILED;
            }
            return ShiftResult::RUNNING;
        }

        const float measure_count =
            static_cast<float>(d5_recenter_measure_frames_);
        const float average_left =
            d5_recenter_left_hazard_sum_ / measure_count;
        const float average_right =
            d5_recenter_right_hazard_sum_ / measure_count;
        const float average_dominance =
            (average_left - average_right)
            / (average_left + average_right + 1.0e-3f);
        const float remaining_side_dominance = moving_right
            ? average_dominance : -average_dominance;
        const bool full_front_wall_confirmed =
            d5_recenter_front_wall_frames_
                >= config::s03::D5_RECENTER_FRONT_WALL_FRAMES;
        const bool has_hazard_evidence =
            average_left + average_right
                >= config::s03::D5_RECENTER_MIN_HAZARD_EVIDENCE;
        const bool enough_empty_rounds =
            d5_recenter_settle_attempts_
                >= config::s03::D5_RECENTER_MIN_EMPTY_RELEASE_ROUNDS;
        const bool side_released = has_hazard_evidence
            ? remaining_side_dominance
                <= config::s03::D5_RECENTER_RELEASE_DOMINANCE
            : enough_empty_rounds;

        if (side_released || full_front_wall_confirmed) {
            std::cout << "[迷宫][D5侧移视觉完成] round="
                      << d5_recenter_settle_attempts_
                      << " avgH(L=" << average_left << ",R=" << average_right
                      << ") dominance=" << average_dominance
                      << " evidence=" << has_hazard_evidence
                      << " full_wall=" << full_front_wall_confirmed
                      << " odom=" << directed_shift * 100.0f
                      << "cm；"
                      << (full_front_wall_confirmed
                            ? "完整前墙出现，转交前墙对正"
                            : (has_hazard_evidence
                                ? "原危险侧已释放"
                                : "无近板证据且已完成至少两轮"))
                      << std::endl;
            return ShiftResult::COMPLETED;
        }

        if (d5_recenter_settle_attempts_
                >= config::s03::D5_RECENTER_MAX_SETTLE_ATTEMPTS) {
            std::cout << "[迷宫][D5侧移三轮完成] avgH(L="
                      << average_left << ",R=" << average_right
                      << ") dominance=" << average_dominance
                      << "，达到4/2/1.5cm三轮上限，降级继续原流程"
                      << std::endl;
            return ShiftResult::FAILED;
        }

        std::cout << "[迷宫][D5侧移下一轮] avgH(L="
                  << average_left << ",R=" << average_right
                  << ") dominance=" << average_dominance
                  << " evidence=" << has_hazard_evidence
                  << "，"
                  << (has_hazard_evidence
                        ? "原危险侧仍明显"
                        : "第一轮后无近板证据但转弯余量尚未确认")
                  << "，下一轮继续向"
                  << (moving_right ? "右" : "左")
                  << "小幅横移" << std::endl;
        d5_recenter_settling_ = false;
        // 用停车后的稳定位置作为下一轮零点，避免把回弹算入下一轮距离。
        d5_recenter_round_start_distance_ = directed_shift;
        d5_recenter_measure_frames_ = 0;
        d5_recenter_front_wall_frames_ = 0;
        d5_recenter_left_hazard_sum_ = 0.0f;
        d5_recenter_right_hazard_sum_ = 0.0f;
        return ShiftResult::RUNNING;
    }

    const int round_index = std::clamp(
        d5_recenter_settle_attempts_,
        0,
        config::s03::D5_RECENTER_MAX_SETTLE_ATTEMPTS - 1
    );
    const float round_target =
        config::s03::D5_RECENTER_ROUND_DISTANCE[round_index];
    const float round_progress =
        std::max(0.0f, directed_shift - d5_recenter_round_start_distance_);
    if (round_progress >= round_target) {
        sm->robot_driver->move(0, 0, 0);
        d5_recenter_settling_ = true;
        d5_recenter_settle_start_ = now;
        ++d5_recenter_settle_attempts_;
        d5_recenter_measure_frames_ = 0;
        d5_recenter_front_wall_frames_ = 0;
        d5_recenter_left_hazard_sum_ = 0.0f;
        d5_recenter_right_hazard_sum_ = 0.0f;
        std::cout << "[迷宫][D5侧移停车复测] "
                  << "round=" << d5_recenter_settle_attempts_ << "/"
                  << config::s03::D5_RECENTER_MAX_SETTLE_ATTEMPTS
                  << " progress=" << round_progress * 100.0f
                  << "cm target=" << round_target * 100.0f
                  << "cm total_odom=" << directed_shift * 100.0f
                  << "cm；先完全停车"
                  << config::s03::D5_RECENTER_SETTLE_TIME
                  << "s，再采"
                  << config::s03::D5_RECENTER_MEASURE_FRAMES
                  << "张新深度帧" << std::endl;
        return ShiftResult::RUNNING;
    }

    const float yaw_error = wrapAngle(shift_start_yaw_ - measured_yaw);
    const float yaw_command = std::clamp(
        config::s03::D5_RECENTER_HEADING_KP * yaw_error,
        -config::s03::D5_RECENTER_MAX_VYAW,
        config::s03::D5_RECENTER_MAX_VYAW
    );
    const float vy_command = d5_recenter_direction_
                           * config::s03::D5_RECENTER_VY;
    sm->robot_driver->move(0, vy_command, yaw_command);

    if (new_pose_sample && (++log_tick_ % 5 == 0)) {
        std::cout << "[迷宫][D5侧移] actual="
                  << shifted_lateral_distance_ * 100.0f
                  << "cm H(L=" << left_hazard << ",R=" << right_hazard
                  << ") imbalance=" << imbalance << " cmd(vy="
                  << vy_command << ",yaw=" << yaw_command << ")"
                  << std::endl;
    }
    return ShiftResult::RUNNING;
}

void State03Avoidance::enter(StateMachine* sm) {
    std::cout << "\n[FSM] >>> 进入 STATE_03（原路线 + IMU转角闭环）" << std::endl;
    std::cout << "[迷宫] 原版直行 vx=" << config::s03::CRUISE_VX
              << "m/s，中框转弯触发=" << config::s03::TURN_TRIGGER_DIST
              << "m 确认=" << config::s03::CONFIRM_FRAMES
              << "张独立深度帧；左右四框柔和修正上限="
              << config::s03::D5_MAX_AVOID_VYAW << "rad/s" << std::endl;

    phase_ = Phase::FORWARD;
    event_count_ = 0;
    confirm_ticks_ = 0;
    beginClosedLoopTurn(std::chrono::steady_clock::now());
    log_tick_ = 0;
    last_depth_frame_id_ = -1;
    have_fresh_depth_ = false;
    stale_stop_active_ = false;
    forward_yaw_ref_valid_ = false;
    forward_yaw_ref_ = 0.0f;
    filtered_avoid_yaw_ = 0.0f;
    d5_correction_active_ = false;
    d5_hazard_confirm_frames_ = 0;
    d5_clear_frames_ = 0;
    second_wall_approach_latched_ = false;
    second_wall_approach_disabled_ = false;
    second_wall_approach_confirm_frames_ = 0;
    second_wall_stop_sampling_ = false;
    second_wall_stop_sample_count_ = 0;
    second_wall_stop_wall_votes_ = 0;
    second_wall_stop_attempts_ = 0;
    second_wall_stop_depth_samples_[0] = 0.0f;
    second_wall_stop_depth_samples_[1] = 0.0f;
    second_wall_stop_depth_samples_[2] = 0.0f;
    align_step_ = AlignStep::MEASURE;
    front_wall_confirm_frames_ = 0;
    align_measure_frames_ = 0;
    align_stable_frames_ = 0;
    align_wall_lost_frames_ = 0;
    align_pulse_count_ = 0;
    filtered_wall_error_ = 0.0f;
    align_pulse_direction_ = 0.0f;
    align_error_filter_valid_ = false;
    align_estimator_mode_valid_ = false;
    align_outer_used_last_ = false;
    d5_recenter_active_ = false;
    d5_recenter_pending_ = false;
    d5_recenter_direction_ = 0.0f;
    d5_recenter_trigger_frames_ = 0;
    d5_recenter_confirm_frames_ = 0;
    d5_recenter_need_latched_ = false;
    d5_recenter_latched_direction_ = 0.0f;
    d5_recenter_latched_imbalance_ = 0.0f;
    d5_recenter_skip_frames_ = 0;
    d5_recenter_settling_ = false;
    d5_recenter_settle_attempts_ = 0;
    d5_recenter_measure_frames_ = 0;
    d5_recenter_front_wall_frames_ = 0;
    d5_recenter_left_hazard_sum_ = 0.0f;
    d5_recenter_right_hazard_sum_ = 0.0f;
    d5_recenter_round_start_distance_ = 0.0f;
    phase_start_ = std::chrono::steady_clock::now();
    d5_recenter_settle_start_ = phase_start_;
    state_enter_ = phase_start_;
    last_depth_update_ = phase_start_;
    align_start_ = phase_start_;
    align_step_start_ = phase_start_;
    second_wall_stop_sample_start_ = phase_start_;
    second_wall_stop_retry_start_ = phase_start_;
}

void State03Avoidance::execute(StateMachine* sm) {
    if (!sm->robot_driver) return;

    const auto now = std::chrono::steady_clock::now();
    const VisionData& vision = sm->vision_data;

    if (phase_ == Phase::FINISHED) {
        sm->robot_driver->move(0, 0, 0);
        return;
    }

    const float dt_state = std::chrono::duration<float>(now - state_enter_).count();
    if (dt_state > config::s03::NEW_TOTAL_TIMEOUT) {
        sm->robot_driver->move(0, 0, 0);
        std::cout << "[迷宫] ⚠️ 避障区超时 " << dt_state
                  << "s，强制切 State04" << std::endl;
        sm->changeState(new State04Stairs());
        return;
    }

    const bool new_depth_frame = vision.depth_valid
        && vision.depth_frame_id >= 0
        && vision.depth_frame_id != last_depth_frame_id_;
    if (new_depth_frame) {
        last_depth_frame_id_ = vision.depth_frame_id;
        last_depth_update_ = now;
        have_fresh_depth_ = true;
    }
    const float depth_age = std::chrono::duration<float>(now - last_depth_update_).count();

    // 深度只决定“何时开始转”，因此仅 FORWARD 阶段因深度失联停车。
    // 转弯由 IMU 自主完成，不再被相机抖动/丢帧卡死。
    const bool depth_stale = !have_fresh_depth_ || !vision.depth_valid
        || depth_age > config::s03::DEPTH_STALE_TIMEOUT;
    const bool depth_required = phase_ == Phase::FORWARD
        || phase_ == Phase::FRONT_WALL_ALIGN
        || phase_ == Phase::D5_FIRST_RECENTER;
    if (depth_required && depth_stale) {
        sm->robot_driver->move(0, 0, 0);
        confirm_ticks_ = 0;
        front_wall_confirm_frames_ = 0;
        if (!stale_stop_active_) {
            std::cout << "[迷宫][安全停车] 深度无效或超过 "
                      << config::s03::DEPTH_STALE_TIMEOUT
                      << "s 未更新，frame=" << vision.depth_frame_id << std::endl;
            stale_stop_active_ = true;
        }
        return;
    }
    if (depth_required && stale_stop_active_) {
        std::cout << "[迷宫] ✅ 深度恢复，继续原路线直行，frame="
                  << vision.depth_frame_id << std::endl;
        stale_stop_active_ = false;
    }

    // ================================================================
    // FORWARD：五框只做小幅柔和修正，IMU 负责障碍消失后回到本段原航向。
    // ================================================================
    if (phase_ == Phase::FORWARD) {
        float measured_yaw = 0.0f;
        std::uint64_t yaw_sequence = 0;
        if (!sm->robot_driver->getYaw(
                measured_yaw, yaw_sequence, config::s03::YAW_MAX_AGE)) {
            sm->robot_driver->move(0, 0, 0);
            if (++log_tick_ % 100 == 1) {
                std::cout << "[迷宫][D5停车] 无新鲜 yaw，暂停直行修正"
                          << std::endl;
            }
            return;
        }
        if (!forward_yaw_ref_valid_) {
            forward_yaw_ref_ = measured_yaw;
            forward_yaw_ref_valid_ = true;
            filtered_avoid_yaw_ = 0.0f;
            d5_correction_active_ = false;
            d5_hazard_confirm_frames_ = 0;
            d5_clear_frames_ = 0;
            std::cout << "[迷宫][D5] 记录本段直行航向 yaw_ref="
                      << forward_yaw_ref_ << " rad" << std::endl;
        }

        const float hazard_l2 = zoneHazard(
            vision.depth_far_left, vision.depth_occ_far_left);
        const float hazard_l1 = zoneHazard(
            vision.depth_left, vision.depth_occ_left);
        const float hazard_r1 = zoneHazard(
            vision.depth_right, vision.depth_occ_right);
        const float hazard_r2 = zoneHazard(
            vision.depth_far_right, vision.depth_occ_far_right);
        const float left_hazard = config::s03::D5_OUTER_WEIGHT * hazard_l2
                                + hazard_l1;
        const float right_hazard = hazard_r1
                                 + config::s03::D5_OUTER_WEIGHT * hazard_r2;
        const float side_hazard = std::max(left_hazard, right_hazard);
        // 第二次右转前的横移使用独立的低占比阈值。它只决定是否进入
        // 最大5cm的里程计闭环侧移，不改变当前直行避障的转向量。
        const float recenter_left_hazard =
            config::s03::D5_OUTER_WEIGHT * recenterZoneHazard(
                vision.depth_far_left, vision.depth_occ_far_left)
            + recenterZoneHazard(
                vision.depth_left, vision.depth_occ_left);
        const float recenter_right_hazard =
            recenterZoneHazard(
                vision.depth_right, vision.depth_occ_right)
            + config::s03::D5_OUTER_WEIGHT * recenterZoneHazard(
                vision.depth_far_right, vision.depth_occ_far_right);
        const float recenter_side_imbalance =
            recenter_left_hazard - recenter_right_hazard;

        // Preserve side-board evidence before the second-wall/full-wall
        // transition can make both halves look equally occupied. Normal
        // evidence still needs two frames; one very strong frame can latch
        // the direction. Motion remains the existing bounded D5 recenter.
        if (event_count_ == 1 && d5_recenter_pending_ && new_depth_frame) {
            if (std::fabs(recenter_side_imbalance)
                    >= config::s03::D5_RECENTER_START_IMBALANCE) {
                ++d5_recenter_trigger_frames_;
            } else {
                d5_recenter_trigger_frames_ = 0;
            }

            const bool confirmed_side_need =
                d5_recenter_trigger_frames_
                    >= config::s03::D5_RECENTER_CONFIRM_FRAMES;
            const bool strong_side_need =
                std::fabs(recenter_side_imbalance)
                    >= config::s03::D5_RECENTER_STRONG_LATCH_IMBALANCE;
            if (!d5_recenter_need_latched_
                    && (confirmed_side_need || strong_side_need)) {
                d5_recenter_need_latched_ = true;
                d5_recenter_latched_direction_ =
                    recenter_side_imbalance > 0.0f ? -1.0f : 1.0f;
                d5_recenter_latched_imbalance_ = recenter_side_imbalance;
                std::cout << "[迷宫][D5侧移需求锁存] "
                          << (recenter_side_imbalance > 0.0f
                                ? "左板偏近，等待向右修正"
                                : "右板偏近，等待向左修正")
                          << " H6(L=" << recenter_left_hazard
                          << ",R=" << recenter_right_hazard
                          << ") imbalance=" << recenter_side_imbalance
                          << " evidence="
                          << (strong_side_need ? "single-strong"
                                               : "two-frame")
                          << std::endl;
            }
        }

        if (new_depth_frame) {
            if (side_hazard > 0.0f) {
                ++d5_hazard_confirm_frames_;
                d5_clear_frames_ = 0;
                if (d5_hazard_confirm_frames_ >= config::s03::D5_CONFIRM_FRAMES) {
                    d5_correction_active_ = true;
                }
            } else {
                d5_hazard_confirm_frames_ = 0;
                if (d5_correction_active_) {
                    ++d5_clear_frames_;
                    if (d5_clear_frames_ >= config::s03::D5_RELEASE_FRAMES) {
                        d5_correction_active_ = false;
                        d5_clear_frames_ = 0;
                    }
                }
            }

            const float raw_avoid_yaw = d5_correction_active_
                ? std::clamp(
                    -config::s03::D5_AVOID_KP * (left_hazard - right_hazard),
                    -config::s03::D5_MAX_AVOID_VYAW,
                    config::s03::D5_MAX_AVOID_VYAW
                  )
                : 0.0f;
            const float low_pass_target = filtered_avoid_yaw_
                + config::s03::D5_FILTER_ALPHA
                    * (raw_avoid_yaw - filtered_avoid_yaw_);
            filtered_avoid_yaw_ += std::clamp(
                low_pass_target - filtered_avoid_yaw_,
                -config::s03::D5_MAX_YAW_STEP_PER_FRAME,
                config::s03::D5_MAX_YAW_STEP_PER_FRAME
            );
        }

        const float heading_error = wrapAngle(forward_yaw_ref_ - measured_yaw);
        const float heading_yaw = std::clamp(
            config::s03::D5_HEADING_KP * heading_error,
            -config::s03::D5_MAX_HEADING_VYAW,
            config::s03::D5_MAX_HEADING_VYAW
        );
        const float yaw_command = std::clamp(
            filtered_avoid_yaw_ + heading_yaw,
            -config::s03::D5_MAX_TOTAL_VYAW,
            config::s03::D5_MAX_TOTAL_VYAW
        );

        float vx_command = config::s03::CRUISE_VX;
        if (d5_correction_active_
                && side_hazard >= config::s03::D5_STRONG_HAZARD) {
            vx_command = config::s03::D5_STRONG_VX;
        } else if (d5_correction_active_
                && side_hazard >= config::s03::D5_MODERATE_HAZARD) {
            vx_command = config::s03::D5_MODERATE_VX;
        }

        const bool center_valid = validDepth(vision.depth_front);
        const bool below_trigger = center_valid
            && vision.depth_front < config::s03::TURN_TRIGGER_DIST;
        const bool full_front_wall = fullFrontWallVisible(vision);
        // 第三面墙独立使用中框距离决定何时开始最终左转；前两面墙保持原五框条件。
        const bool final_turn_distance_reached = event_count_ >= 2
            && center_valid
            && vision.depth_front <= config::s03::FINAL_TURN_TRIGGER_DIST;
        const bool front_wall_ready = full_front_wall
            && (event_count_ < 2 || final_turn_distance_reached);

        const bool second_wall_approach_candidate =
            event_count_ == 1
            && !second_wall_approach_disabled_
            && center_valid
            && vision.depth_front < config::s03::SECOND_WALL_APPROACH_DIST
            && vision.depth_occ_front
                >= config::s03::SECOND_WALL_APPROACH_MIN_OCCUPANCY;

        if (new_depth_frame && event_count_ == 1
                && !second_wall_approach_latched_
                && !second_wall_approach_disabled_) {
            if (second_wall_approach_candidate) {
                ++second_wall_approach_confirm_frames_;
            } else {
                second_wall_approach_confirm_frames_ = 0;
            }

            if (second_wall_approach_confirm_frames_
                    >= config::s03::SECOND_WALL_APPROACH_CONFIRM_FRAMES) {
                if (d5_recenter_pending_ && d5_recenter_need_latched_) {
                    const float latched_direction =
                        d5_recenter_latched_direction_;
                    const float latched_imbalance =
                        d5_recenter_latched_imbalance_;
                    sm->robot_driver->move(0, 0, 0);
                    second_wall_approach_confirm_frames_ = 0;
                    front_wall_confirm_frames_ = 0;
                    confirm_ticks_ = 0;
                    d5_recenter_pending_ = false;
                    d5_recenter_trigger_frames_ = 0;
                    std::cout << "[迷宫][D5侧移补触发] 第二面墙减速条件先到，"
                              << "沿用前段锁存证据；imbalance="
                              << latched_imbalance << "，向"
                              << (latched_direction < 0.0f ? "右" : "左")
                              << "执行原五框闭环侧移" << std::endl;
                    beginD5Recenter(now);
                    d5_recenter_direction_ = latched_direction;
                    d5_recenter_active_ = true;
                    phase_ = Phase::D5_FIRST_RECENTER;
                    phase_start_ = now;
                    return;
                }

                second_wall_approach_latched_ = true;
                second_wall_approach_confirm_frames_ = 0;
                second_wall_stop_attempts_ = 0;
                front_wall_confirm_frames_ = 0;
                confirm_ticks_ = 0;

                // Close to the second wall, a new lateral manoeuvre changes
                // both the stopping point and the camera view. Preserve any
                // recenter already completed, but do not start another one.
                if (d5_recenter_pending_) {
                    d5_recenter_pending_ = false;
                    d5_recenter_trigger_frames_ = 0;
                    std::cout << "[迷宫][第二面墙减速锁存] 临近第二面墙，取消尚未触发的D5侧移；"
                              << "C=" << vision.depth_front
                              << "m occ=" << vision.depth_occ_front
                              << std::endl;
                } else {
                    std::cout << "[迷宫][第二面墙减速锁存] C="
                              << vision.depth_front << "m occ="
                              << vision.depth_occ_front << std::endl;
                }
            }
        }

        if (second_wall_approach_latched_) {
            const float second_wall_vx = second_wall_stop_attempts_ > 0
                ? config::s03::SECOND_WALL_STOP_RETRY_VX
                : config::s03::SECOND_WALL_APPROACH_VX;
            vx_command = std::min(vx_command, second_wall_vx);
        } else if (center_valid
                && vision.depth_front < config::s03::D5_FRONT_APPROACH_DIST
                && vision.depth_occ_front
                    >= config::s03::D5_FRONT_APPROACH_MIN_OCCUPANCY) {
            vx_command = std::min(
                vx_command, config::s03::D5_FRONT_APPROACH_VX);
        }

        // 只对新的相机帧累计确认，避免同一帧被100Hz控制循环重复计数。
        if (new_depth_frame) {
            if (front_wall_ready) {
                ++front_wall_confirm_frames_;
            } else {
                front_wall_confirm_frames_ = 0;
            }

            if (below_trigger) {
                ++confirm_ticks_;
            } else {
                confirm_ticks_ = 0;
            }
        }

        // Second wall only: once low-speed approach is latched, hold back the
        // old competing triggers. Stop on the first near observation and use
        // three new frames captured after braking to decide the old next step.
        if (event_count_ == 1 && second_wall_approach_latched_) {
            d5_recenter_pending_ = false;
            d5_recenter_trigger_frames_ = 0;

            if (second_wall_stop_sampling_) {
                sm->robot_driver->move(0, 0, 0);

                if (new_depth_frame && center_valid
                        && second_wall_stop_sample_count_
                            < config::s03::SECOND_WALL_STOP_SAMPLE_FRAMES) {
                    second_wall_stop_depth_samples_[
                        second_wall_stop_sample_count_] = vision.depth_front;
                    ++second_wall_stop_sample_count_;
                    if (full_front_wall) {
                        ++second_wall_stop_wall_votes_;
                    }
                }

                const float sample_elapsed =
                    std::chrono::duration<float>(
                        now - second_wall_stop_sample_start_).count();
                if (second_wall_stop_sample_count_
                        >= config::s03::SECOND_WALL_STOP_SAMPLE_FRAMES) {
                    float ordered_depths[3] = {
                        second_wall_stop_depth_samples_[0],
                        second_wall_stop_depth_samples_[1],
                        second_wall_stop_depth_samples_[2]
                    };
                    std::sort(ordered_depths, ordered_depths + 3);
                    const float median_depth = ordered_depths[1];
                    const bool wall_vote_confirmed =
                        second_wall_stop_wall_votes_ >= 2;
                    const bool sample_confirmed = wall_vote_confirmed
                        || median_depth
                            <= config::s03::SECOND_WALL_STOP_ACCEPT_DIST;

                    second_wall_stop_sampling_ = false;
                    second_wall_stop_retry_start_ = now;

                    if (sample_confirmed) {
                        second_wall_approach_latched_ = false;
                        second_wall_approach_disabled_ = true;
                        d5_recenter_pending_ = false;
                        confirm_ticks_ = 0;
                        front_wall_confirm_frames_ = 0;

                        std::cout << "[迷宫][第二面墙停车复测确认] attempt="
                                  << second_wall_stop_attempts_
                                  << " median=" << median_depth
                                  << "m full_wall_votes="
                                  << second_wall_stop_wall_votes_ << "/3"
                                  << std::endl;

                        if (wall_vote_confirmed) {
                            phase_ = Phase::FRONT_WALL_ALIGN;
                            align_step_ = AlignStep::SETTLE;
                            align_start_ = now;
                            align_step_start_ = now;
                            align_measure_frames_ = 0;
                            align_stable_frames_ = 0;
                            align_wall_lost_frames_ = 0;
                            align_pulse_count_ = 0;
                            filtered_wall_error_ = 0.0f;
                            align_pulse_direction_ = 0.0f;
                            align_error_filter_valid_ = false;
                            align_estimator_mode_valid_ = false;
                            log_tick_ = 0;
                            std::cout << "[迷宫][第二面墙停车复测确认] 完整前墙成立，"
                                      << "沿用原五框前墙对正后右转" << std::endl;
                        } else {
                            phase_ = Phase::PRE_TURN_BUFFER;
                            phase_start_ = now;
                            std::cout << "[迷宫][第二面墙停车复测确认] 中框距离成立，"
                                      << "沿用原停车缓冲后右转" << std::endl;
                        }
                        return;
                    }

                    std::cout << "[迷宫][第二面墙停车复测未通过] attempt="
                              << second_wall_stop_attempts_
                              << " median=" << median_depth
                              << "m full_wall_votes="
                              << second_wall_stop_wall_votes_ << "/3";
                    if (second_wall_stop_attempts_
                            >= config::s03::SECOND_WALL_STOP_MAX_ATTEMPTS) {
                        second_wall_approach_latched_ = false;
                        second_wall_approach_disabled_ = true;
                        std::cout << "；达到复测上限，恢复原触发逻辑继续前进"
                                  << std::endl;
                    } else {
                        std::cout << "；以低速继续并再次复测" << std::endl;
                    }
                    return;
                }

                if (sample_elapsed
                        >= config::s03::SECOND_WALL_STOP_SAMPLE_TIMEOUT) {
                    second_wall_stop_sampling_ = false;
                    second_wall_stop_retry_start_ = now;
                    std::cout << "[迷宫][第二面墙停车复测超时] attempt="
                              << second_wall_stop_attempts_ << " frames="
                              << second_wall_stop_sample_count_ << "/"
                              << config::s03::SECOND_WALL_STOP_SAMPLE_FRAMES;
                    if (second_wall_stop_attempts_
                            >= config::s03::SECOND_WALL_STOP_MAX_ATTEMPTS) {
                        second_wall_approach_latched_ = false;
                        second_wall_approach_disabled_ = true;
                        std::cout << "；达到复测上限，恢复原触发逻辑继续前进"
                                  << std::endl;
                    } else {
                        std::cout << "；恢复低速前进，稍后重试" << std::endl;
                    }
                    return;
                }
                return;
            }

            const float retry_elapsed = std::chrono::duration<float>(
                now - second_wall_stop_retry_start_).count();
            if (center_valid
                    && vision.depth_front
                        <= config::s03::SECOND_WALL_STOP_SAMPLE_DIST
                    && retry_elapsed
                        >= config::s03::SECOND_WALL_STOP_RETRY_DELAY) {
                sm->robot_driver->move(0, 0, 0);
                second_wall_stop_sampling_ = true;
                second_wall_stop_sample_count_ = 0;
                second_wall_stop_wall_votes_ = 0;
                ++second_wall_stop_attempts_;
                second_wall_stop_sample_start_ = now;
                std::cout << "[迷宫][第二面墙停车复测启动] attempt="
                          << second_wall_stop_attempts_ << "/"
                          << config::s03::SECOND_WALL_STOP_MAX_ATTEMPTS
                          << " C=" << vision.depth_front << "m occ="
                          << vision.depth_occ_front
                          << "；停车后采3张新深度帧" << std::endl;
                return;
            }
        }

        // 第一次左转后先向前观察：左板进入五框并连续确认后，再停车执行右移。
        // 该判断优先于第二面前墙校正，避免尚未完成横向修正就进入右转流程。
        if (event_count_ == 1 && d5_recenter_pending_ && new_depth_frame) {
            if (vision.depth_frame_id >= 0
                    && vision.depth_frame_id % 3 == 0) {
                std::cout << "[迷宫][D5动态侧移观察] D5=["
                          << vision.depth_far_left << ","
                          << vision.depth_left << ","
                          << vision.depth_front << ","
                          << vision.depth_right << ","
                          << vision.depth_far_right << "] occ=["
                          << vision.depth_occ_far_left << ","
                          << vision.depth_occ_left << ","
                          << vision.depth_occ_front << ","
                          << vision.depth_occ_right << ","
                          << vision.depth_occ_far_right << "] H6(L="
                          << recenter_left_hazard << ",R="
                          << recenter_right_hazard << ") imbalance="
                          << recenter_side_imbalance << " confirm="
                          << d5_recenter_trigger_frames_ << "/"
                          << config::s03::D5_RECENTER_CONFIRM_FRAMES
                          << std::endl;
            }

            if (d5_recenter_need_latched_
                    && d5_recenter_trigger_frames_
                        >= config::s03::D5_RECENTER_CONFIRM_FRAMES) {
                sm->robot_driver->move(0, 0, 0);
                const float recenter_direction =
                    d5_recenter_latched_direction_;
                const float latched_imbalance =
                    d5_recenter_latched_imbalance_;
                std::cout << "[迷宫][D5动态侧移触发] 第二段前进中检测到"
                          << (recenter_direction < 0.0f
                                  ? "左板偏近，向右移"
                                  : "右板偏近，向左移")
                          << "H6(L=" << recenter_left_hazard << ",R="
                          << recenter_right_hazard
                          << ") locked_imbalance=" << latched_imbalance
                          << "，锁定方向后立即闭环侧移" << std::endl;
                d5_recenter_pending_ = false;
                d5_recenter_trigger_frames_ = 0;
                beginD5Recenter(now);
                d5_recenter_direction_ = recenter_direction;
                d5_recenter_active_ = true;
                phase_ = Phase::D5_FIRST_RECENTER;
                phase_start_ = now;
                return;
            }
        }

        if (!second_wall_approach_latched_
                && new_depth_frame && front_wall_confirm_frames_
                >= config::s03::D5_FRONT_WALL_CONFIRM_FRAMES) {
            sm->robot_driver->move(0, 0, 0);
            if (event_count_ == 1 && d5_recenter_pending_
                    && d5_recenter_need_latched_) {
                const float latched_direction =
                    d5_recenter_latched_direction_;
                const float latched_imbalance =
                    d5_recenter_latched_imbalance_;
                std::cout << "[迷宫][D5侧移补触发] 第二面完整前墙先确认，"
                          << "沿用前段锁存证据；imbalance="
                          << latched_imbalance << "，向"
                          << (latched_direction < 0.0f ? "右" : "左")
                          << "执行原五框闭环侧移" << std::endl;
                d5_recenter_pending_ = false;
                d5_recenter_trigger_frames_ = 0;
                front_wall_confirm_frames_ = 0;
                confirm_ticks_ = 0;
                beginD5Recenter(now);
                d5_recenter_direction_ = latched_direction;
                d5_recenter_active_ = true;
                phase_ = Phase::D5_FIRST_RECENTER;
                phase_start_ = now;
                return;
            }
            if (event_count_ == 1 && d5_recenter_pending_) {
                std::cout << "[迷宫][D5动态侧移跳过] 已到第二面墙但双向侧移未触发，"
                          << "按原路线继续前墙对正和第二次右转；D5=["
                          << vision.depth_far_left << ","
                          << vision.depth_left << ","
                          << vision.depth_front << ","
                          << vision.depth_right << ","
                          << vision.depth_far_right << "] occ=["
                          << vision.depth_occ_far_left << ","
                          << vision.depth_occ_left << ","
                          << vision.depth_occ_front << ","
                          << vision.depth_occ_right << ","
                          << vision.depth_occ_far_right << "] H6(L="
                          << recenter_left_hazard << ",R="
                          << recenter_right_hazard << ") imbalance="
                          << recenter_side_imbalance << std::endl;
                d5_recenter_pending_ = false;
            }
            // 第三面墙只负责确认转弯点，按当前路线直接进入左转；
            // 第一、二面墙仍使用下面完整的五框前墙对正流程。
            if (event_count_ >= 2) {
                front_wall_confirm_frames_ = 0;
                std::cout << "[迷宫] ▶️ 第三面墙确认，跳过前墙对正，"
                          << "直接开始第3次 IMU 左转" << std::endl;
                phase_ = Phase::FINAL_TURN;
                beginClosedLoopTurn(now);
                phase_start_ = now;
                return;
            }
            phase_ = Phase::FRONT_WALL_ALIGN;
            // 先完全停车再采样，避免把前进制动时的俯仰/深度变化当成墙面角度。
            align_step_ = AlignStep::SETTLE;
            align_start_ = now;
            align_step_start_ = now;
            align_measure_frames_ = 0;
            align_stable_frames_ = 0;
            align_wall_lost_frames_ = 0;
            align_pulse_count_ = 0;
            filtered_wall_error_ = 0.0f;
            align_pulse_direction_ = 0.0f;
            align_error_filter_valid_ = false;
            align_estimator_mode_valid_ = false;
            confirm_ticks_ = 0;
            log_tick_ = 0;
            std::cout << "[迷宫][前墙校正] 五框连续确认完整前墙，停车开始闭环；D5=["
                      << vision.depth_far_left << ", " << vision.depth_left << ", "
                      << vision.depth_front << ", " << vision.depth_right << ", "
                      << vision.depth_far_right << "]" << std::endl;
            return;
        }

        if (!second_wall_approach_latched_
                && confirm_ticks_ >= config::s03::CONFIRM_FRAMES) {
            confirm_ticks_ = 0;
            sm->robot_driver->move(0, 0, 0);

            if (event_count_ < 2) {
                std::cout << "[迷宫] 🛑 第 " << (event_count_ + 1)
                          << " 次转弯触发：C=" << vision.depth_front
                          << "m occ=" << vision.depth_occ_front
                          << " → 停车缓冲" << std::endl;
                phase_ = Phase::PRE_TURN_BUFFER;
                phase_start_ = now;
            } else {
                std::cout << "[迷宫] 🛑 第3次转弯触发：C="
                          << vision.depth_front << "m occ="
                          << vision.depth_occ_front << std::endl;
                phase_ = Phase::FINAL_TURN;
                beginClosedLoopTurn(now);
                phase_start_ = now;
            }
            return;
        }

        sm->robot_driver->move(vx_command, 0, yaw_command);

        if (config::debug::VERBOSE_LOG && (++log_tick_ % 50 == 0)) {
            std::cout << "[迷宫][D5] ["
                      << vision.depth_far_left << ", " << vision.depth_left << ", "
                      << vision.depth_front << ", " << vision.depth_right << ", "
                      << vision.depth_far_right << "] occ=["
                      << vision.depth_occ_far_left << ", " << vision.depth_occ_left << ", "
                      << vision.depth_occ_front << ", " << vision.depth_occ_right << ", "
                      << vision.depth_occ_far_right << "] cmd(vx="
                      << vx_command << ", yaw=" << yaw_command
                      << ") H(L=" << left_hazard << ",R=" << right_hazard
                      << ") avoid=" << filtered_avoid_yaw_
                      << " heading=" << heading_yaw
                      << " active=" << d5_correction_active_
                      << " confirm=" << confirm_ticks_
                      << "/" << config::s03::CONFIRM_FRAMES
                      << " age=" << depth_age << "s event=" << event_count_ << "/3"
                      << std::endl;
        }
        return;
    }

    // ================================================================
    // FRONT_WALL_ALIGN：完整前墙提供绝对方向基准；短转、停车、重测，避免过调。
    // error>0 表示右侧更远（狗头偏右），下发正 yaw 左转。
    // ================================================================
    if (phase_ == Phase::FRONT_WALL_ALIGN) {
        sm->robot_driver->move(0, 0, 0);

        const float align_elapsed =
            std::chrono::duration<float>(now - align_start_).count();
        if (align_elapsed > config::s03::D5_ALIGN_TIMEOUT) {
            continueAfterFrontWallAlignFailure(sm, now, "对正超时");
            return;
        }

        float measured_yaw = 0.0f;
        std::uint64_t yaw_sequence = 0;
        if (!sm->robot_driver->getYaw(
                measured_yaw, yaw_sequence, config::s03::YAW_MAX_AGE)) {
            if (++log_tick_ % 100 == 1) {
                std::cout << "[迷宫][前墙校正停车] 无新鲜 yaw，等待姿态恢复"
                          << std::endl;
            }
            return;
        }

        if (align_step_ == AlignStep::PULSE) {
            const float pulse_elapsed =
                std::chrono::duration<float>(now - align_step_start_).count();
            if (pulse_elapsed < config::s03::D5_ALIGN_PULSE_TIME) {
                sm->robot_driver->move(
                    0, 0,
                    align_pulse_direction_ * config::s03::D5_ALIGN_PULSE_VYAW
                );
                return;
            }

            sm->robot_driver->move(0, 0, 0);
            align_step_ = AlignStep::SETTLE;
            align_step_start_ = now;
            return;
        }

        if (align_step_ == AlignStep::SETTLE) {
            const float settle_elapsed =
                std::chrono::duration<float>(now - align_step_start_).count();
            if (settle_elapsed < config::s03::D5_ALIGN_SETTLE_TIME) {
                return;
            }

            align_step_ = AlignStep::MEASURE;
            align_step_start_ = now;
            align_measure_frames_ = 0;
            align_stable_frames_ = 0;
            filtered_wall_error_ = 0.0f;
            align_error_filter_valid_ = false;
            align_estimator_mode_valid_ = false;
            return;
        }

        if (!new_depth_frame) {
            return;
        }

        if (!frontWallCoreVisible(vision)) {
            align_measure_frames_ = 0;
            align_stable_frames_ = 0;
            align_error_filter_valid_ = false;
            align_estimator_mode_valid_ = false;
            ++align_wall_lost_frames_;
            if (align_wall_lost_frames_
                    >= config::s03::D5_ALIGN_MAX_LOST_FRAMES) {
                continueAfterFrontWallAlignFailure(sm, now, "前墙核心丢失");
            }
            return;
        }

        align_wall_lost_frames_ = 0;
        const WallErrorEstimate wall_estimate =
            frontWallSymmetryError(vision);
        if (!align_estimator_mode_valid_
                || wall_estimate.outer_used != align_outer_used_last_) {
            align_measure_frames_ = 0;
            align_stable_frames_ = 0;
            align_error_filter_valid_ = false;
            align_estimator_mode_valid_ = true;
            align_outer_used_last_ = wall_estimate.outer_used;
            std::cout << "[迷宫][前墙校正估计器] "
                      << (wall_estimate.outer_used
                            ? "内外框一致，融合五框"
                            : "外框疑似墙角/侧板，只用L1/R1")
                      << "，inner=" << wall_estimate.inner_error * 1000.0f
                      << "mm outer=" << wall_estimate.outer_error * 1000.0f
                      << "mm" << std::endl;
        }
        const float raw_wall_error = wall_estimate.error;
        if (!align_error_filter_valid_) {
            filtered_wall_error_ = raw_wall_error;
            align_error_filter_valid_ = true;
        } else {
            filtered_wall_error_ += config::s03::D5_ALIGN_FILTER_ALPHA
                * (raw_wall_error - filtered_wall_error_);
        }
        ++align_measure_frames_;

        const bool wall_error_in_tolerance =
            std::fabs(filtered_wall_error_)
                <= config::s03::D5_ALIGN_TOLERANCE;
        if (wall_error_in_tolerance) {
            ++align_stable_frames_;
        } else {
            align_stable_frames_ = 0;
        }

        const int align_max_pulses = event_count_ >= 2
            ? config::s03::D5_FINAL_ALIGN_MAX_PULSES
            : config::s03::D5_ALIGN_MAX_PULSES;
        std::cout << "[迷宫][前墙校正测量] raw="
                  << raw_wall_error * 1000.0f << "mm filtered="
                  << filtered_wall_error_ * 1000.0f << "mm stable="
                  << align_stable_frames_ << "/"
                  << config::s03::D5_ALIGN_STABLE_FRAMES
                  << " pulse=" << align_pulse_count_
                  << "/" << align_max_pulses
                  << " inner=" << wall_estimate.inner_error * 1000.0f
                  << "mm outer=" << wall_estimate.outer_error * 1000.0f
                  << "mm source="
                  << (wall_estimate.outer_used ? "fused" : "inner")
                  << " D5=[" << vision.depth_far_left << ", "
                  << vision.depth_left << ", " << vision.depth_front << ", "
                  << vision.depth_right << ", " << vision.depth_far_right << "]"
                  << std::endl;

        if (align_stable_frames_ >= config::s03::D5_ALIGN_STABLE_FRAMES) {
            forward_yaw_ref_ = measured_yaw;
            forward_yaw_ref_valid_ = true;
            front_wall_confirm_frames_ = 0;
            sm->robot_driver->move(0, 0, 0);
            std::cout << "[迷宫][前墙校正完成] 鲁棒墙面误差="
                      << filtered_wall_error_ * 1000.0f
                      << "mm，更新 yaw_ref=" << forward_yaw_ref_
                      << "rad，共 " << align_pulse_count_ << " 次短脉冲"
                      << std::endl;

            phase_ = event_count_ < 2
                ? Phase::PRE_TURN_BUFFER
                : Phase::FINAL_TURN;
            phase_start_ = now;
            if (phase_ == Phase::FINAL_TURN) {
                beginClosedLoopTurn(now);
            }
            return;
        }

        // 已进容差时必须保持静止继续收集稳定帧，不能因为尚未凑满3帧又发脉冲。
        if (wall_error_in_tolerance) {
            return;
        }

        if (align_measure_frames_ < config::s03::D5_ALIGN_MEASURE_FRAMES) {
            return;
        }

        if (align_pulse_count_ >= align_max_pulses) {
            continueAfterFrontWallAlignFailure(sm, now, "已达最大对正脉冲次数");
            return;
        }

        align_pulse_direction_ = filtered_wall_error_ > 0.0f ? 1.0f : -1.0f;
        ++align_pulse_count_;
        align_step_ = AlignStep::PULSE;
        align_step_start_ = now;
        std::cout << "[迷宫][前墙校正脉冲] 第 " << align_pulse_count_
                  << " 次，方向="
                  << (align_pulse_direction_ > 0.0f ? "左转" : "右转")
                  << "，vyaw="
                  << align_pulse_direction_ * config::s03::D5_ALIGN_PULSE_VYAW
                  << "rad/s，持续=" << config::s03::D5_ALIGN_PULSE_TIME
                  << "s" << std::endl;
        return;
    }

    // ================================================================
    // PRE_TURN_BUFFER：前两次180°转弯前停车稳住。
    // ================================================================
    if (phase_ == Phase::PRE_TURN_BUFFER) {
        const float dt = std::chrono::duration<float>(now - phase_start_).count();
        if (event_count_ == 0) {
            // 第一次左转前：原地停稳 → 后退远离前墙 → 再停稳，避免掉头位移把后腿推向后板。
            const float t_back_start = config::s03::FIRST_TURN_BACKOFF_HOLD_TIME;
            const float t_back_end = t_back_start
                + config::s03::FIRST_TURN_BACKOFF_TIME;
            const float t_settle_end = t_back_end
                + config::s03::FIRST_TURN_BACKOFF_SETTLE_TIME;
            if (dt < t_back_start) {
                sm->robot_driver->move(0, 0, 0);
                return;
            }
            if (dt < t_back_end) {
                sm->robot_driver->move(
                    -config::s03::FIRST_TURN_BACKOFF_VX, 0, 0);
                return;
            }
            if (dt < t_settle_end) {
                sm->robot_driver->move(0, 0, 0);
                return;
            }
        } else {
            if (dt < config::s03::TURN_BUFFER_TIME) {
                sm->robot_driver->move(0, 0, 0);
                return;
            }
        }
        std::cout << "[迷宫] ▶️ 开始第 " << (event_count_ + 1)
                  << " 次180°" << (config::s03::SHARP_TURN_DIR[event_count_] > 0 ? "左转" : "右转")
                  << std::endl;
        phase_ = Phase::SHARP_TURN;
        beginClosedLoopTurn(now);
        phase_start_ = now;
        return;
    }

    // ================================================================
    // SHARP_TURN：恢复原版弧线参数，转角改用真实 IMU yaw 闭环。
    // ================================================================
    if (phase_ == Phase::SHARP_TURN) {
        const float dir = config::s03::SHARP_TURN_DIR[event_count_];
        const TurnResult turn_result = driveClosedLoopTurn(
            sm,
            now,
            dir,
            config::s03::SHARP_TURN_ANGLE[event_count_],
            config::s03::SHARP_TURN_VX[event_count_],
            config::s03::SHARP_TURN_VYAW[event_count_],
            config::s03::SHARP_TURN_TRANSLATION_SLOW_ANGLE[event_count_],
            config::s03::SHARP_TURN_TRANSLATION_STOP_ANGLE[event_count_],
            config::s03::SHARP_TURN_SLOW_VX[event_count_],
            vision,
            new_depth_frame,
            event_count_ == 0,
            event_count_ == 0 ? "180-left" : "180-right"
        );

        if (turn_result == TurnResult::FAILED) {
            sm->robot_driver->move(0, 0, 0);
            phase_ = Phase::FINISHED;
            return;
        }

        if (turn_result == TurnResult::COMPLETED) {
            sm->robot_driver->move(0, 0, 0);
            std::cout << "[迷宫] ✅ 第 " << (event_count_ + 1)
                      << " 次180°闭环完成，实际="
                      << accumulated_yaw_ * 180.0f / 3.14159265f << "°" << std::endl;
            if (event_count_ == 0) {
                event_count_ = 1;
                phase_ = Phase::POST_FIRST_TURN_BUFFER;
                phase_start_ = now;
                confirm_ticks_ = 0;
                log_tick_ = 0;
                forward_yaw_ref_valid_ = false;
            } else {
                event_count_ = 2;
                phase_ = Phase::POST_TURN_BUFFER;
                phase_start_ = now;
            }
            return;
        }
        return;
    }

    if (phase_ == Phase::POST_FIRST_TURN_BUFFER) {
        const float dt = std::chrono::duration<float>(now - phase_start_).count();
        const float fwd_start = config::s03::POST_FIRST_TURN_HOLD_TIME;
        const float fwd_end = config::s03::POST_FIRST_TURN_BUFFER_TIME;
        if (dt < fwd_start) {
            sm->robot_driver->move(0, 0, 0);
            return;
        }
        if (dt < fwd_end) {
            // 转完后先向前走一小段，远离身后的第一面墙，再进入第二段前进。
            sm->robot_driver->move(config::s03::POST_FIRST_TURN_FWD_VX, 0, 0);
            return;
        }
        sm->robot_driver->move(0, 0, 0);
        if (config::s03::ENABLE_FIXED_SIDE_SHIFTS) {
            std::cout << "[迷宫] 第一次180°后稳定完成，开始固定目标里程计侧移"
                      << std::endl;
            beginClosedLoopShift(now);
            phase_ = Phase::FIRST_SIDE_SHIFT;
        } else {
            std::cout << "[迷宫] 第一次180°后稳定完成，进入第二段前进；"
                      << "挂起双侧近板检测，左近右移、右近左移"
                      << std::endl;
            d5_recenter_pending_ = true;
            d5_recenter_trigger_frames_ = 0;
            d5_recenter_need_latched_ = false;
            d5_recenter_latched_direction_ = 0.0f;
            d5_recenter_latched_imbalance_ = 0.0f;
            second_wall_approach_latched_ = false;
            second_wall_approach_disabled_ = false;
            second_wall_approach_confirm_frames_ = 0;
            second_wall_stop_sampling_ = false;
            second_wall_stop_sample_count_ = 0;
            second_wall_stop_wall_votes_ = 0;
            second_wall_stop_attempts_ = 0;
            second_wall_stop_retry_start_ = now;
            phase_ = Phase::FORWARD;
            confirm_ticks_ = 0;
            front_wall_confirm_frames_ = 0;
            log_tick_ = 0;
            forward_yaw_ref_valid_ = false;
            filtered_avoid_yaw_ = 0.0f;
            d5_correction_active_ = false;
            d5_hazard_confirm_frames_ = 0;
            d5_clear_frames_ = 0;
        }
        phase_start_ = now;
        return;
    }

    if (phase_ == Phase::D5_FIRST_RECENTER) {
        const ShiftResult recenter_result = driveD5Recenter(
            sm, now, vision, new_depth_frame);
        if (recenter_result == ShiftResult::FAILED) {
            sm->robot_driver->move(0, 0, 0);
            // 五框侧移只是第一弯后的微调，不允许其失败把整段避障停死。
            std::cout << "[迷宫][D5侧移降级继续] 微调未完成，保持当前姿态继续寻找第二面墙"
                      << std::endl;
            d5_recenter_pending_ = false;
            phase_ = Phase::FORWARD;
            phase_start_ = now;
            confirm_ticks_ = 0;
            front_wall_confirm_frames_ = 0;
            log_tick_ = 0;
            forward_yaw_ref_valid_ = false;
            filtered_avoid_yaw_ = 0.0f;
            d5_correction_active_ = false;
            d5_hazard_confirm_frames_ = 0;
            d5_clear_frames_ = 0;
            return;
        }
        if (recenter_result == ShiftResult::COMPLETED) {
            sm->robot_driver->move(0, 0, 0);
            d5_recenter_pending_ = false;
            std::cout << "[迷宫] ✅ 第一弯后五框反馈侧移结束，继续直行"
                      << std::endl;
            phase_ = Phase::FORWARD;
            phase_start_ = now;
            confirm_ticks_ = 0;
            log_tick_ = 0;
            forward_yaw_ref_valid_ = false;
            filtered_avoid_yaw_ = 0.0f;
            d5_correction_active_ = false;
            d5_hazard_confirm_frames_ = 0;
            d5_clear_frames_ = 0;
        }
        return;
    }

    if (phase_ == Phase::FIRST_SIDE_SHIFT) {
        const ShiftResult shift_result = driveClosedLoopShift(
            sm,
            now,
            config::s03::FIRST_SHIFT_TARGET,
            vision,
            "after-first-right"
        );
        if (shift_result == ShiftResult::FAILED) {
            sm->robot_driver->move(0, 0, 0);
            std::cout << "[迷宫][固定侧移降级继续] 侧移未完成，继续前进"
                      << std::endl;
            phase_ = Phase::FORWARD;
            phase_start_ = now;
            confirm_ticks_ = 0;
            front_wall_confirm_frames_ = 0;
            log_tick_ = 0;
            forward_yaw_ref_valid_ = false;
            return;
        }
        if (shift_result == ShiftResult::COMPLETED) {
            sm->robot_driver->move(0, 0, 0);
            std::cout << "[迷宫] ✅ 第一弯后右移闭环完成，实际="
                      << shifted_lateral_distance_ * 100.0f
                      << "cm，继续直行" << std::endl;
            phase_ = Phase::FORWARD;
            phase_start_ = now;
            confirm_ticks_ = 0;
            log_tick_ = 0;
        }
        return;
    }

    if (phase_ == Phase::POST_TURN_BUFFER) {
        const float dt = std::chrono::duration<float>(now - phase_start_).count();
        if (dt >= config::s03::POST_TURN_BUFFER_TIME) {
            std::cout << "[迷宫] ▶️ 两次180°完成，按老版参数左侧移后进入第三段"
                      << std::endl;
            phase_ = Phase::SIDE_SHIFT;
            phase_start_ = now;
            return;
        }
        sm->robot_driver->move(0, 0, 0);
        return;
    }

    if (phase_ == Phase::SIDE_SHIFT) {
        const float dt = std::chrono::duration<float>(now - phase_start_).count();
        if (dt >= config::s03::SIDE_SHIFT_TIME) {
            sm->robot_driver->move(0, 0, 0);
            phase_ = Phase::FORWARD;
            phase_start_ = now;
            confirm_ticks_ = 0;
            log_tick_ = 0;
            forward_yaw_ref_valid_ = false;
            return;
        }
        sm->robot_driver->move(0, config::s03::SIDE_SHIFT_VY, 0);
        return;
    }

    // ================================================================
    // FINAL_TURN：原版约86°左转路线 + IMU yaw 闭环。
    // ================================================================
    if (phase_ == Phase::FINAL_TURN) {
        const TurnResult turn_result = driveClosedLoopTurn(
            sm,
            now,
            config::s03::FINAL_TURN_DIR,
            config::s03::FINAL_TURN_TARGET,
            config::s03::FINAL_TURN_VX,
            config::s03::FINAL_TURN_VYAW,
            config::s03::TURN_TRANSLATION_STOP_ANGLE,
            config::s03::TURN_TRANSLATION_STOP_ANGLE,
            config::s03::FINAL_TURN_VX,
            vision,
            new_depth_frame,
            false,
            "final-left"
        );

        if (turn_result == TurnResult::FAILED) {
            sm->robot_driver->move(0, 0, 0);
            phase_ = Phase::FINISHED;
            return;
        }

        if (turn_result == TurnResult::COMPLETED) {
            sm->robot_driver->move(0, 0, 0);
            std::cout << "[迷宫] ✅ 第3次闭环转弯完成，实际="
                      << accumulated_yaw_ * 180.0f / 3.14159265f
                      << "°，开始右侧移" << std::endl;
            phase_ = Phase::FINAL_SIDE_SHIFT;
            phase_start_ = now;
            return;
        }
        return;
    }

    if (phase_ == Phase::FINAL_SIDE_SHIFT) {
        const float dt = std::chrono::duration<float>(now - phase_start_).count();
        if (dt >= config::s03::FINAL_SHIFT_TIME) {
            sm->robot_driver->move(0, 0, 0);
            sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_AGILE);
            phase_ = Phase::EXIT_BUFFER;
            phase_start_ = now;
            return;
        }
        sm->robot_driver->move(0, config::s03::FINAL_SHIFT_VY, 0);
        return;
    }

    if (phase_ == Phase::EXIT_BUFFER) {
        const float dt = std::chrono::duration<float>(now - phase_start_).count();
        if (dt >= config::s03::EXIT_BUFFER_DURATION) {
            sm->robot_driver->move(0, 0, 0);
            std::cout << "[迷宫] 🎉 避障区完成 → State04" << std::endl;
            sm->changeState(new State04Stairs());
            return;
        }
        sm->robot_driver->move(0, 0, 0);
        return;
    }

    sm->robot_driver->move(0, 0, 0);
}

void State03Avoidance::exit(StateMachine* sm) {
    if (sm->robot_driver) sm->robot_driver->move(0, 0, 0);
    std::cout << "[FSM] <<< 退出 STATE_03（原路线 + IMU转角闭环）" << std::endl;
}

} // namespace fsm
} // namespace ruikang
