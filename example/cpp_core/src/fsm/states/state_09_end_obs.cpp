// State09: white-bar-triggered jump followed by blue-zone smart parking.
//
// The jump trigger and jump action are unchanged.  After landing, reliable
// RGB-D blue-zone samples are transformed into the SportModeState world frame.
// The robot then:
//   1. drives its body/turn center to the computed parking point,
//   2. aligns to the blue rectangle long axis with IMU feedback,
//   3. trims world-frame position at low speed,
//   4. enters State10.
//
// If no reliable blue lock is acquired, the old post-jump open-loop route is
// retained as a finite fallback so State09 cannot wait forever.

#include "fsm/states/state_09_end_obs.hpp"
#include "fsm/states/state_10_finish.hpp"
#include "fsm/state_machine.hpp"
#include "common/config.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <unistd.h>

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kHalfPi = 0.5f * kPi;

float wrapAngle(float angle) {
    constexpr float kTwoPi = 2.0f * kPi;
    while (angle > kPi) angle -= kTwoPi;
    while (angle < -kPi) angle += kTwoPi;
    return angle;
}

float shapedLinearCommand(float error,
                          float kp,
                          float max_speed,
                          float min_speed,
                          float tolerance) {
    if (std::fabs(error) <= tolerance) return 0.0f;
    float magnitude = std::clamp(
        kp * std::fabs(error),
        min_speed,
        max_speed
    );
    return std::copysign(magnitude, error);
}

float shapedYawCommand(float error,
                       float kp,
                       float max_speed,
                       float min_speed,
                       float tolerance) {
    if (std::fabs(error) <= tolerance) return 0.0f;
    float magnitude = std::clamp(
        kp * std::fabs(error),
        min_speed,
        max_speed
    );
    return std::copysign(magnitude, error);
}

const char* phaseName(int phase) {
    switch (phase) {
        case 0: return "ALIGN_LINE_HEADING";
        case 1: return "CRUISE";
        case 2: return "JUMPING";
        case 3: return "POST_JUMP";
        case 4: return "EXIT_TURN";
        case 5: return "FINAL_PARK";
        default: return "UNKNOWN";
    }
}

} // namespace

namespace ruikang {
namespace fsm {

void State09EndObs::finishEntryHeadingAlignment(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason) {
    float yaw = 0.0f;
    std::uint64_t sequence = 0;
    pre_jump_heading_ref_valid_ = sm->robot_driver->getYaw(
        yaw,
        sequence,
        config::s04::HEADING_YAW_MAX_AGE
    );
    if (pre_jump_heading_ref_valid_) {
        pre_jump_heading_ref_ = yaw;
        std::cout << "[终点][入场黑线航向完成] " << reason
                  << "；锁存IMU yaw_ref=" << pre_jump_heading_ref_
                  << "rad" << std::endl;
    } else {
        std::cout << "[终点][入场黑线航向降级] " << reason
                  << "；IMU暂不可用，仍继续白条流程" << std::endl;
    }

    sm->robot_driver->move(0.0f, 0.0f, 0.0f);
    phase_ = Phase::CRUISE;
    phase_start_ = now;
    last_tick_ = now;
    traveled_dist_ = 0.0f;
    current_vx_ = 0.0f;
    white_bar_confirm_frames_ = 0;
    white_bar_recent_mask_ = 0;
    last_white_bar_frame_id_ = -1;
    log_tick_ = 0;
}

float State09EndObs::computePreJumpHeadingHold(StateMachine* sm) {
    last_pre_jump_heading_error_ = 0.0f;
    if (!pre_jump_heading_ref_valid_) return 0.0f;

    float yaw = 0.0f;
    std::uint64_t sequence = 0;
    if (!sm->robot_driver->getYaw(
            yaw,
            sequence,
            config::s04::HEADING_YAW_MAX_AGE)) {
        return 0.0f;
    }

    last_pre_jump_heading_error_ =
        wrapAngle(pre_jump_heading_ref_ - yaw);
    if (std::fabs(last_pre_jump_heading_error_)
            <= config::s04::APPROACH_HEADING_DEADBAND) {
        return 0.0f;
    }
    return std::clamp(
        config::s04::APPROACH_HEADING_KP
            * last_pre_jump_heading_error_,
        -config::s04::APPROACH_HEADING_MAX_VYAW,
        config::s04::APPROACH_HEADING_MAX_VYAW
    );
}

void State09EndObs::enter(StateMachine* sm) {
    std::cout << "\n[FSM] >>> 进入 STATE_09: 终点障碍跳跃" << std::endl;
    std::cout << "[终点] 白条确认后盲走 "
              << config::s09::WHITE_BAR_BLIND_DISTANCE
              << "m 跳跃；跳后优先使用蓝区世界坐标 + 里程计 + IMU 智能回停"
              << std::endl;

    phase_ = config::s04::LINE_HEADING_ALIGN_ENABLED
        ? Phase::ALIGN_LINE_HEADING
        : Phase::CRUISE;
    heading_align_step_ = HeadingAlignStep::MEASURE;
    last_line_heading_frame_id_ = -1;
    heading_stable_frames_ = 0;
    heading_invalid_frames_ = 0;
    heading_pulse_count_ = 0;
    heading_pulse_direction_ = 0.0f;
    pre_jump_heading_ref_valid_ = false;
    pre_jump_heading_ref_ = 0.0f;
    last_pre_jump_heading_error_ = 0.0f;
    traveled_dist_ = 0.0f;
    current_vx_ = 0.0f;
    white_bar_confirmed_ = false;
    white_bar_search_stopped_ = false;
    white_bar_confirm_frames_ = 0;
    white_bar_recent_mask_ = 0;
    last_white_bar_frame_id_ = -1;

    last_blue_zone_frame_id_ = -1;
    blue_zone_new_frames_ = 0;
    last_blue_zone_usable_ = false;
    blue_lock_samples_ = 0;
    blue_world_x_sum_ = 0.0f;
    blue_world_y_sum_ = 0.0f;
    blue_axis_cos2_sum_ = 0.0f;
    blue_axis_sin2_sum_ = 0.0f;
    smart_park_active_ = false;
    fallback_open_loop_ = false;
    post_mode_decided_ = false;
    blue_world_x_ = 0.0f;
    blue_world_y_ = 0.0f;
    approach_yaw_ref_ = 0.0f;
    final_yaw_target_ = 0.0f;
    park_target_x_ = 0.0f;
    park_target_y_ = 0.0f;

    jump_sub_ticks_ = 0;
    jump_triggered_ = false;
    post_jump_ticks_ = 0;
    accumulated_yaw_ = 0.0f;

    last_pose_sequence_ = 0;
    position_settle_frames_ = 0;
    turn_settle_frames_ = 0;
    pose_loss_active_ = false;

    log_tick_ = 0;
    last_tick_ = std::chrono::steady_clock::now();
    phase_start_ = last_tick_;
    heading_step_start_ = last_tick_;
    pose_loss_start_ = last_tick_;
    sm->vel_ctrl.reset();

    std::cout << "[终点] 入场先沿用State04黑线航向对正；"
              << "不横移，对正后IMU保持直行至跳跃" << std::endl;
}

void State09EndObs::recordBlueSample(StateMachine* sm) {
    const VisionData& blue = sm->vision_data;
    const bool new_frame = blue.blue_zone_frame_id >= 0
        && blue.blue_zone_frame_id != last_blue_zone_frame_id_;
    if (!new_frame) return;

    last_blue_zone_frame_id_ = blue.blue_zone_frame_id;
    ++blue_zone_new_frames_;

    const bool usable_changed =
        blue.blue_zone_usable != last_blue_zone_usable_;
    last_blue_zone_usable_ = blue.blue_zone_usable;
    if (usable_changed || blue_zone_new_frames_ % 5 == 0) {
        std::cout << "[终点][蓝区遥测]["
                  << phaseName(static_cast<int>(phase_)) << "]"
                  << " frame=" << blue.blue_zone_frame_id
                  << " valid=" << blue.blue_zone_valid
                  << " candidate=" << blue.blue_zone_candidate
                  << " usable=" << blue.blue_zone_usable
                  << " full=" << blue.blue_zone_full
                  << " conf=" << blue.blue_zone_confidence
                  << " Fcam=" << blue.blue_zone_forward_m
                  << "m Lbody=" << blue.blue_zone_left_body_m
                  << "m axis=" << blue.blue_zone_axis_deg
                  << "deg observed="
                  << blue.blue_zone_observed_length_m << "x"
                  << blue.blue_zone_observed_width_m << "m"
                  << " visible="
                  << blue.blue_zone_length_visible_ratio << "/"
                  << blue.blue_zone_width_visible_ratio
                  << " uncertainty="
                  << blue.blue_zone_completion_uncertainty_m << "m"
                  << " complete=" << blue.blue_zone_completion_mode
                  << " clip=" << blue.blue_zone_clip_edges
                  << std::endl;
    }

    // Only post-action landing/recovery frames may define the parking target.
    const bool acquisition_phase =
        (phase_ == Phase::CRUISE && white_bar_confirmed_)
        || (phase_ == Phase::JUMPING && jump_triggered_)
        || phase_ == Phase::POST_JUMP;
    if (!acquisition_phase || post_mode_decided_) return;

    const bool reliable =
        blue.blue_zone_valid
        && blue.blue_zone_confidence
            >= config::s09::BLUE_LOCK_MIN_CONFIDENCE
        && blue.blue_zone_completion_uncertainty_m
            <= config::s09::BLUE_LOCK_MAX_UNCERTAINTY
        && blue.blue_zone_length_visible_ratio
            >= config::s09::BLUE_LOCK_MIN_LENGTH_VISIBLE
        && blue.blue_zone_width_visible_ratio
            >= config::s09::BLUE_LOCK_MIN_WIDTH_VISIBLE;
    if (!reliable) return;

    float position_x = 0.0f;
    float position_y = 0.0f;
    float yaw = 0.0f;
    std::uint64_t sequence = 0;
    if (!sm->robot_driver->getPose(
            position_x,
            position_y,
            yaw,
            sequence,
            config::s09::BLUE_POSE_MAX_AGE)) {
        std::cout << "[终点][蓝区锁存跳过] 蓝区帧可靠，但没有新鲜里程计位姿"
                  << std::endl;
        return;
    }

    const float forward_body =
        blue.blue_zone_forward_m
        + config::s09::BLUE_CAMERA_FORWARD_OFFSET;
    const float left_body = blue.blue_zone_left_body_m;
    const float cos_yaw = std::cos(yaw);
    const float sin_yaw = std::sin(yaw);
    const float zone_world_x =
        position_x + cos_yaw * forward_body - sin_yaw * left_body;
    const float zone_world_y =
        position_y + sin_yaw * forward_body + cos_yaw * left_body;

    const float axis_world =
        yaw + blue.blue_zone_axis_deg * kPi / 180.0f;
    blue_world_x_sum_ += zone_world_x;
    blue_world_y_sum_ += zone_world_y;
    blue_axis_cos2_sum_ += std::cos(2.0f * axis_world);
    blue_axis_sin2_sum_ += std::sin(2.0f * axis_world);
    ++blue_lock_samples_;

    std::cout << "[终点][蓝区锁存] sample=" << blue_lock_samples_
              << " frame=" << blue.blue_zone_frame_id
              << " world=(" << zone_world_x << "," << zone_world_y << ")"
              << " Fbody=" << forward_body
              << "m Lbody=" << left_body
              << "m axis_world=" << axis_world * 180.0f / kPi << "deg"
              << std::endl;
}

bool State09EndObs::initializeSmartPark(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now) {
    if (blue_lock_samples_ < config::s09::BLUE_LOCK_MIN_FRAMES) return false;

    float position_x = 0.0f;
    float position_y = 0.0f;
    float yaw = 0.0f;
    std::uint64_t sequence = 0;
    if (!sm->robot_driver->getPose(
            position_x,
            position_y,
            yaw,
            sequence,
            config::s09::BLUE_POSE_MAX_AGE)) {
        return false;
    }

    blue_world_x_ = blue_world_x_sum_ / blue_lock_samples_;
    blue_world_y_ = blue_world_y_sum_ / blue_lock_samples_;
    approach_yaw_ref_ = yaw;

    // Rectangle long-axis orientation has a 180-degree ambiguity.  Select the
    // equivalent direction closest to a left 90-degree turn from approach yaw.
    const float axis_mod_pi =
        0.5f * std::atan2(blue_axis_sin2_sum_, blue_axis_cos2_sum_);
    const float preferred = approach_yaw_ref_ + kHalfPi;
    const float k = std::round((preferred - axis_mod_pi) / kPi);
    final_yaw_target_ = axis_mod_pi + k * kPi;

    // Pull the target body center backward along the final heading.  The
    // measured failure was the left-front foot crossing the final front edge.
    park_target_x_ =
        blue_world_x_
        - config::s09::BLUE_FINAL_FRONT_SAFETY_BIAS
            * std::cos(final_yaw_target_);
    park_target_y_ =
        blue_world_y_
        - config::s09::BLUE_FINAL_FRONT_SAFETY_BIAS
            * std::sin(final_yaw_target_);

    const float target_distance = std::hypot(
        park_target_x_ - position_x,
        park_target_y_ - position_y
    );
    if (!std::isfinite(target_distance) || target_distance > 1.50f) {
        std::cout << "[终点][蓝区智能回停拒绝] 计算目标距离异常 "
                  << target_distance << "m，降级旧路线" << std::endl;
        return false;
    }

    smart_park_active_ = true;
    fallback_open_loop_ = false;
    post_mode_decided_ = true;
    last_pose_sequence_ = sequence;
    position_settle_frames_ = 0;
    turn_settle_frames_ = 0;
    pose_loss_active_ = false;
    phase_start_ = now;
    log_tick_ = 0;

    std::cout << "[终点][蓝区智能回停启动] samples=" << blue_lock_samples_
              << " zone_world=(" << blue_world_x_ << "," << blue_world_y_
              << ") target_world=(" << park_target_x_ << "," << park_target_y_
              << ") approach_yaw=" << approach_yaw_ref_ * 180.0f / kPi
              << "deg final_yaw=" << final_yaw_target_ * 180.0f / kPi
              << "deg target_distance=" << target_distance
              << "m front_safety_bias="
              << config::s09::BLUE_FINAL_FRONT_SAFETY_BIAS * 100.0f
              << "cm" << std::endl;
    return true;
}

void State09EndObs::enterTurnPhase(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason) {
    sm->robot_driver->move(0, 0, 0);
    phase_ = Phase::EXIT_TURN;
    phase_start_ = now;
    accumulated_yaw_ = 0.0f;
    turn_settle_frames_ = 0;
    last_pose_sequence_ = 0;
    pose_loss_active_ = false;
    log_tick_ = 0;
    std::cout << "[终点][进入转向] " << reason
              << (smart_park_active_
                  ? "；使用IMU闭环对齐蓝区长轴"
                  : "；使用旧固定时间左转降级")
              << std::endl;
}

void State09EndObs::finishState09(StateMachine* sm, const char* reason) {
    sm->robot_driver->move(0, 0, 0);
    std::cout << "[终点][智能回停完成] " << reason
              << " → State10" << std::endl;
    sm->changeState(new State10Finish());
}

void State09EndObs::execute(StateMachine* sm) {
    if (!sm->robot_driver) return;
    const auto now = std::chrono::steady_clock::now();

    // Reuse the proven State04 bird's-eye line-heading alignment.  This phase
    // never uses line_offset and never commands lateral motion.
    if (phase_ == Phase::ALIGN_LINE_HEADING) {
        const float phase_elapsed =
            std::chrono::duration<float>(now - phase_start_).count();
        if (phase_elapsed >= config::s04::LINE_HEADING_TIMEOUT) {
            finishEntryHeadingAlignment(
                sm,
                now,
                "达到State04同款2s上限，按当前姿态继续"
            );
            return;
        }

        const float step_elapsed = std::chrono::duration<float>(
            now - heading_step_start_).count();
        if (heading_align_step_ == HeadingAlignStep::PULSE) {
            if (step_elapsed < config::s04::LINE_HEADING_PULSE_TIME) {
                sm->robot_driver->move(
                    0.0f,
                    0.0f,
                    heading_pulse_direction_
                        * config::s04::LINE_HEADING_PULSE_VYAW
                );
            } else {
                sm->robot_driver->move(0.0f, 0.0f, 0.0f);
                heading_align_step_ = HeadingAlignStep::SETTLE;
                heading_step_start_ = now;
            }
            return;
        }

        if (heading_align_step_ == HeadingAlignStep::SETTLE) {
            sm->robot_driver->move(0.0f, 0.0f, 0.0f);
            if (step_elapsed
                    >= config::s04::LINE_HEADING_SETTLE_TIME) {
                heading_align_step_ = HeadingAlignStep::MEASURE;
                heading_step_start_ = now;
            }
            return;
        }

        sm->robot_driver->move(0.0f, 0.0f, 0.0f);
        const VisionData& vision = sm->vision_data;
        const bool new_heading_frame =
            vision.line_heading_frame_id >= 0
            && vision.line_heading_frame_id
                != last_line_heading_frame_id_;
        if (!new_heading_frame) return;

        last_line_heading_frame_id_ = vision.line_heading_frame_id;
        const bool heading_valid =
            vision.line_heading_valid
            && vision.line_heading_confidence
                >= config::s04::LINE_HEADING_MIN_CONFIDENCE;
        if (!heading_valid) {
            heading_stable_frames_ = 0;
            ++heading_invalid_frames_;
            if (heading_invalid_frames_ == 1
                    || heading_invalid_frames_ % 10 == 0) {
                std::cout << "[终点][入场黑线航向测量] 无效帧 frame="
                          << vision.line_heading_frame_id
                          << " conf=" << vision.line_heading_confidence
                          << "；继续限时等待" << std::endl;
            }
            return;
        }

        heading_invalid_frames_ = 0;
        const float error_deg = vision.line_heading_error_deg;
        if (std::fabs(error_deg)
                <= config::s04::LINE_HEADING_TOLERANCE_DEG) {
            ++heading_stable_frames_;
            std::cout << "[终点][入场黑线航向测量] error="
                      << error_deg << "deg conf="
                      << vision.line_heading_confidence
                      << " stable=" << heading_stable_frames_ << "/"
                      << config::s04::LINE_HEADING_STABLE_FRAMES
                      << std::endl;
            if (heading_stable_frames_
                    >= config::s04::LINE_HEADING_STABLE_FRAMES) {
                finishEntryHeadingAlignment(
                    sm,
                    now,
                    "方向误差连续稳定"
                );
            }
            return;
        }

        heading_stable_frames_ = 0;
        if (heading_pulse_count_
                >= config::s04::LINE_HEADING_MAX_PULSES) {
            finishEntryHeadingAlignment(
                sm,
                now,
                "短脉冲达到State04同款安全上限"
            );
            return;
        }

        heading_pulse_direction_ = error_deg > 0.0f
            ? config::s04::LINE_HEADING_YAW_SIGN
            : -config::s04::LINE_HEADING_YAW_SIGN;
        ++heading_pulse_count_;
        heading_align_step_ = HeadingAlignStep::PULSE;
        heading_step_start_ = now;
        std::cout << "[终点][入场黑线航向脉冲] error="
                  << error_deg << "deg conf="
                  << vision.line_heading_confidence
                  << " cmd_yaw="
                  << heading_pulse_direction_
                        * config::s04::LINE_HEADING_PULSE_VYAW
                  << " pulse=" << heading_pulse_count_ << "/"
                  << config::s04::LINE_HEADING_MAX_PULSES
                  << std::endl;
        return;
    }

    recordBlueSample(sm);

    // -----------------------------------------------------------------
    // 1. White-bar search and short blind approach (unchanged behavior).
    // -----------------------------------------------------------------
    if (phase_ == Phase::CRUISE) {
        const float dt =
            std::chrono::duration<float>(now - last_tick_).count();
        last_tick_ = now;
        traveled_dist_ += current_vx_ * dt;

        const VisionData& vision = sm->vision_data;
        const bool new_white_bar_frame =
            vision.white_bar_frame_id >= 0
            && vision.white_bar_frame_id != last_white_bar_frame_id_;
        if (new_white_bar_frame) {
            last_white_bar_frame_id_ = vision.white_bar_frame_id;
            if (!white_bar_confirmed_) {
                const bool white_bar_hit =
                    vision.white_bar_detected
                    && vision.white_bar_confidence
                        >= config::s09::WHITE_BAR_MIN_CONFIDENCE;
                const unsigned window_mask =
                    (1u << config::s09::WHITE_BAR_CONFIRM_WINDOW) - 1u;
                white_bar_recent_mask_ = static_cast<std::uint8_t>(
                    ((static_cast<unsigned>(white_bar_recent_mask_) << 1u)
                        | (white_bar_hit ? 1u : 0u))
                    & window_mask);

                int hit_count = 0;
                unsigned recent =
                    static_cast<unsigned>(white_bar_recent_mask_);
                while (recent != 0u) {
                    hit_count += static_cast<int>(recent & 1u);
                    recent >>= 1u;
                }
                white_bar_confirm_frames_ = hit_count;

                if (white_bar_hit || hit_count > 0) {
                    std::cout << "[终点][白条候选] frame="
                              << vision.white_bar_frame_id
                              << " detected=" << white_bar_hit
                              << " confidence="
                              << vision.white_bar_confidence
                              << " center_y="
                              << vision.white_bar_center_y
                              << " hits=" << hit_count << "/"
                              << config::s09::WHITE_BAR_CONFIRM_WINDOW
                              << std::endl;
                }

                if (white_bar_confirm_frames_
                        >= config::s09::WHITE_BAR_CONFIRM_FRAMES) {
                    white_bar_confirmed_ = true;
                    traveled_dist_ = 0.0f;
                    std::cout << "[终点][白条确认] 最近 "
                              << config::s09::WHITE_BAR_CONFIRM_WINDOW
                              << " 帧命中 "
                              << white_bar_confirm_frames_
                              << " 帧，center_y="
                              << vision.white_bar_center_y
                              << " confidence="
                              << vision.white_bar_confidence
                              << "；继续 " << config::s09::WHITE_BAR_BLIND_DISTANCE
                              << "m 后跳跃" << std::endl;
                }
            }
        }

        if (!white_bar_confirmed_
                && traveled_dist_
                    >= config::s09::WHITE_BAR_SEARCH_MAX_DISTANCE) {
            sm->robot_driver->move(0, 0, 0);
            if (!white_bar_search_stopped_) {
                white_bar_search_stopped_ = true;
                std::cout << "[终点][白条未识别停车] 已直行 "
                          << traveled_dist_
                          << "m；不会按固定里程跳跃" << std::endl;
            }
            return;
        }

        if (white_bar_confirmed_
                && traveled_dist_
                    >= config::s09::WHITE_BAR_BLIND_DISTANCE) {
            std::cout << "[FSM] 到达白条后跳跃位置，traveled="
                      << traveled_dist_ << "m" << std::endl;
            phase_ = Phase::JUMPING;
            jump_sub_ticks_ = 0;
            jump_triggered_ = false;
            phase_start_ = now;
            return;
        }

        const float target_vx = config::s09::CRUISE_VX;
        if (current_vx_ < target_vx - 0.006f) {
            current_vx_ += 0.005f;
        } else if (current_vx_ > target_vx + 0.016f) {
            current_vx_ -= 0.015f;
        } else {
            current_vx_ = target_vx;
        }
        const float hold_vyaw = computePreJumpHeadingHold(sm);
        sm->robot_driver->move(current_vx_, 0.0f, hold_vyaw);
        if (++log_tick_ % 30 == 0) {
            std::cout << "[终点][白条前直行航向保持] vx="
                      << current_vx_
                      << " error="
                      << last_pre_jump_heading_error_ * 180.0f / kPi
                      << "deg cmd_yaw=" << hold_vyaw
                      << std::endl;
        }
        return;
    }

    // -----------------------------------------------------------------
    // 2. Existing jump action.
    // -----------------------------------------------------------------
    if (phase_ == Phase::JUMPING) {
        ++jump_sub_ticks_;
        const int brake_ticks =
            static_cast<int>(config::s09::BRAKE_BEFORE_JUMP * 100.0f);
        const int recover_ticks =
            static_cast<int>(config::s09::RECOVER_AFTER_JUMP * 100.0f);

        if (jump_sub_ticks_ <= brake_ticks) {
            sm->robot_driver->move(0, 0, 0);
            return;
        }

        if (!jump_triggered_) {
            jump_triggered_ = true;
            if (config::debug::DRY_RUN_NO_JUMP) {
                std::cout << "[FSM] DRY_RUN：只刹车不跳跃" << std::endl;
            } else {
                std::cout << "[FSM] ACTION: JUMP!" << std::endl;
                usleep(50000);
                sm->robot_driver->jump();
            }
            sm->robot_driver->move(0, 0, 0);
            return;
        }

        if (jump_sub_ticks_ <= brake_ticks + 1 + recover_ticks) {
            sm->robot_driver->move(0, 0, 0);
            return;
        }

        std::cout << "[FSM] 跳跃完成 → 经典步态 → 蓝区锁存/回停"
                  << std::endl;
        sm->robot_driver->setGait(
            ruikang::control::GaitType::GAIT_CLASSIC
        );
        phase_ = Phase::POST_JUMP;
        post_jump_ticks_ = 0;
        phase_start_ = now;
        pose_loss_start_ = now;
        log_tick_ = 0;
        sm->vel_ctrl.reset();
        return;
    }

    // -----------------------------------------------------------------
    // 3. Acquire blue lock and drive body/turn center to the parking target.
    // -----------------------------------------------------------------
    if (phase_ == Phase::POST_JUMP) {
        ++post_jump_ticks_;
        const float phase_time =
            std::chrono::duration<float>(now - phase_start_).count();

        if (!post_mode_decided_) {
            sm->robot_driver->move(0, 0, 0);

            const bool brake_complete =
                post_jump_ticks_ > config::s09::POST_JUMP_BRAKE_TICKS;
            if (brake_complete
                    && blue_lock_samples_
                        >= config::s09::BLUE_LOCK_MIN_FRAMES
                    && initializeSmartPark(sm, now)) {
                return;
            }

            if (phase_time < config::s09::BLUE_ACQUIRE_TIMEOUT) return;

            fallback_open_loop_ = true;
            smart_park_active_ = false;
            post_mode_decided_ = true;
            post_jump_ticks_ = config::s09::POST_JUMP_BRAKE_TICKS;
            phase_start_ = now;
            std::cout << "[终点][蓝区降级] " << phase_time
                      << "s 内仅获得 " << blue_lock_samples_
                      << " 个可靠样本；执行原固定跳后路线，保证流程继续"
                      << std::endl;
            return;
        }

        if (fallback_open_loop_) {
            if (post_jump_ticks_
                    > config::s09::POST_JUMP_BRAKE_TICKS
                        + config::s09::POST_JUMP_TICKS) {
                enterTurnPhase(sm, now, "旧跳后直行完成");
                return;
            }
            sm->robot_driver->move(config::s09::POST_JUMP_VX, 0, 0);
            if (++log_tick_ % 50 == 0) {
                std::cout << "[终点][蓝区降级直行] ticks="
                          << post_jump_ticks_
                          - config::s09::POST_JUMP_BRAKE_TICKS
                          << "/" << config::s09::POST_JUMP_TICKS
                          << std::endl;
            }
            return;
        }

        float position_x = 0.0f;
        float position_y = 0.0f;
        float yaw = 0.0f;
        std::uint64_t sequence = 0;
        const bool pose_fresh = sm->robot_driver->getPose(
            position_x,
            position_y,
            yaw,
            sequence,
            config::s09::BLUE_POSE_MAX_AGE
        );
        if (!pose_fresh) {
            sm->robot_driver->move(0, 0, 0);
            if (!pose_loss_active_) {
                pose_loss_active_ = true;
                pose_loss_start_ = now;
                std::cout << "[终点][蓝区接近暂停] 里程计/IMU暂时丢失"
                          << std::endl;
            }
            const float loss_time =
                std::chrono::duration<float>(now - pose_loss_start_).count();
            if (loss_time > config::s09::BLUE_POSE_LOSS_TIMEOUT) {
                smart_park_active_ = false;
                fallback_open_loop_ = true;
                enterTurnPhase(
                    sm,
                    now,
                    "接近阶段位姿持续丢失，跳过剩余位移"
                );
            }
            return;
        }

        if (pose_loss_active_) {
            phase_start_ += now - pose_loss_start_;
            pose_loss_active_ = false;
            std::cout << "[终点][蓝区接近恢复] 位姿恢复，继续闭环"
                      << std::endl;
        }

        const bool new_pose = sequence != last_pose_sequence_;
        if (new_pose) last_pose_sequence_ = sequence;

        const float dx = park_target_x_ - position_x;
        const float dy = park_target_y_ - position_y;
        const float cos_yaw = std::cos(yaw);
        const float sin_yaw = std::sin(yaw);
        const float forward_error = cos_yaw * dx + sin_yaw * dy;
        const float left_error = -sin_yaw * dx + cos_yaw * dy;
        const float yaw_error = wrapAngle(approach_yaw_ref_ - yaw);

        const bool position_ok =
            std::fabs(forward_error)
                <= config::s09::BLUE_APPROACH_POS_TOL
            && std::fabs(left_error)
                <= config::s09::BLUE_APPROACH_POS_TOL
            && std::fabs(yaw_error)
                <= config::s09::BLUE_APPROACH_YAW_DEADBAND;
        if (position_ok) {
            sm->robot_driver->move(0, 0, 0);
            if (new_pose) ++position_settle_frames_;
            if (position_settle_frames_
                    >= config::s09::BLUE_APPROACH_SETTLE_FRAMES) {
                enterTurnPhase(sm, now, "旋转中心已到蓝区目标点");
            }
            return;
        }
        position_settle_frames_ = 0;

        const float approach_time =
            std::chrono::duration<float>(now - phase_start_).count();
        if (approach_time > config::s09::BLUE_APPROACH_TIMEOUT) {
            enterTurnPhase(sm, now, "蓝区接近达到时间上限，按当前最近位置继续");
            return;
        }

        const float vx = shapedLinearCommand(
            forward_error,
            config::s09::BLUE_APPROACH_KP,
            config::s09::BLUE_APPROACH_MAX_VX,
            config::s09::BLUE_APPROACH_MIN_VX,
            config::s09::BLUE_APPROACH_POS_TOL
        );
        const float vy = shapedLinearCommand(
            left_error,
            config::s09::BLUE_APPROACH_KP,
            config::s09::BLUE_APPROACH_MAX_VY,
            config::s09::BLUE_APPROACH_MIN_VY,
            config::s09::BLUE_APPROACH_POS_TOL
        );
        float vyaw = 0.0f;
        if (std::fabs(yaw_error)
                > config::s09::BLUE_APPROACH_YAW_DEADBAND) {
            vyaw = std::clamp(
                config::s09::BLUE_APPROACH_YAW_KP * yaw_error,
                -config::s09::BLUE_APPROACH_MAX_VYAW,
                config::s09::BLUE_APPROACH_MAX_VYAW
            );
        }
        sm->robot_driver->move(vx, vy, vyaw);

        if (new_pose && (++log_tick_ % 5 == 0)) {
            std::cout << "[终点][蓝区接近闭环] error(F="
                      << forward_error * 100.0f
                      << "cm,L=" << left_error * 100.0f
                      << "cm,yaw=" << yaw_error * 180.0f / kPi
                      << "deg) cmd(vx=" << vx
                      << ",vy=" << vy
                      << ",yaw=" << vyaw << ")" << std::endl;
        }
        return;
    }

    // -----------------------------------------------------------------
    // 4. Align body to the blue rectangle long axis.
    // -----------------------------------------------------------------
    if (phase_ == Phase::EXIT_TURN) {
        if (!smart_park_active_) {
            const float dt_turn =
                std::chrono::duration<float>(now - phase_start_).count();
            accumulated_yaw_ = dt_turn * config::s09::EXIT_TURN_VYAW;
            if (accumulated_yaw_ >= config::s09::EXIT_TURN_TARGET) {
                sm->robot_driver->move(0, 0, 0);
                phase_ = Phase::BACK_OFF;
                phase_start_ = now;
                log_tick_ = 0;
                std::cout << "[终点][降级转向完成] → 固定后退"
                          << std::endl;
                return;
            }
            sm->robot_driver->move(0, 0, config::s09::EXIT_TURN_VYAW);
            return;
        }

        float yaw = 0.0f;
        std::uint64_t sequence = 0;
        if (!sm->robot_driver->getYaw(
                yaw, sequence, config::s09::BLUE_POSE_MAX_AGE)) {
            sm->robot_driver->move(0, 0, 0);
            if (!pose_loss_active_) {
                pose_loss_active_ = true;
                pose_loss_start_ = now;
                std::cout << "[终点][蓝区转向暂停] IMU暂时丢失"
                          << std::endl;
            }
            const float loss_time =
                std::chrono::duration<float>(now - pose_loss_start_).count();
            if (loss_time > config::s09::BLUE_POSE_LOSS_TIMEOUT) {
                smart_park_active_ = false;
                fallback_open_loop_ = true;
                phase_ = Phase::BACK_OFF;
                phase_start_ = now;
                std::cout << "[终点][蓝区转向降级] IMU持续丢失，停止转向并执行有限后退"
                          << std::endl;
            }
            return;
        }

        if (pose_loss_active_) {
            phase_start_ += now - pose_loss_start_;
            pose_loss_active_ = false;
        }

        const bool new_pose = sequence != last_pose_sequence_;
        if (new_pose) last_pose_sequence_ = sequence;
        const float yaw_error = wrapAngle(final_yaw_target_ - yaw);

        if (std::fabs(yaw_error) <= config::s09::BLUE_TURN_TOL) {
            sm->robot_driver->move(0, 0, 0);
            if (new_pose) ++turn_settle_frames_;
            if (turn_settle_frames_
                    >= config::s09::BLUE_TURN_SETTLE_FRAMES) {
                phase_ = Phase::BACK_OFF;
                phase_start_ = now;
                position_settle_frames_ = 0;
                last_pose_sequence_ = sequence;
                log_tick_ = 0;
                std::cout << "[终点][蓝区IMU转向完成] final_error="
                          << yaw_error * 180.0f / kPi
                          << "deg → 最终足端安全位置修正"
                          << std::endl;
            }
            return;
        }
        turn_settle_frames_ = 0;

        const float turn_time =
            std::chrono::duration<float>(now - phase_start_).count();
        if (turn_time > config::s09::BLUE_TURN_TIMEOUT) {
            sm->robot_driver->move(0, 0, 0);
            phase_ = Phase::BACK_OFF;
            phase_start_ = now;
            position_settle_frames_ = 0;
            log_tick_ = 0;
            std::cout << "[终点][蓝区IMU转向超时] error="
                      << yaw_error * 180.0f / kPi
                      << "deg；继续最终位置修正，不停死" << std::endl;
            return;
        }

        const float vyaw = shapedYawCommand(
            yaw_error,
            config::s09::BLUE_TURN_KP,
            config::s09::BLUE_TURN_MAX_VYAW,
            config::s09::BLUE_TURN_MIN_VYAW,
            config::s09::BLUE_TURN_TOL
        );
        sm->robot_driver->move(0, 0, vyaw);
        if (new_pose && (++log_tick_ % 5 == 0)) {
            std::cout << "[终点][蓝区IMU转向] error="
                      << yaw_error * 180.0f / kPi
                      << "deg cmd_yaw=" << vyaw << std::endl;
        }
        return;
    }

    // -----------------------------------------------------------------
    // 5. Final world-pose trim. The target includes the 3 cm front margin.
    // -----------------------------------------------------------------
    if (phase_ == Phase::BACK_OFF) {
        if (!smart_park_active_) {
            const float dt_back =
                std::chrono::duration<float>(now - phase_start_).count();
            if (dt_back >= config::s09::BACK_OFF_DURATION) {
                finishState09(sm, "蓝区不可用，旧固定后退完成");
                return;
            }
            sm->robot_driver->move(config::s09::BACK_OFF_VX, 0, 0);
            return;
        }

        float position_x = 0.0f;
        float position_y = 0.0f;
        float yaw = 0.0f;
        std::uint64_t sequence = 0;
        const bool pose_fresh = sm->robot_driver->getPose(
            position_x,
            position_y,
            yaw,
            sequence,
            config::s09::BLUE_POSE_MAX_AGE
        );
        if (!pose_fresh) {
            sm->robot_driver->move(0, 0, 0);
            if (!pose_loss_active_) {
                pose_loss_active_ = true;
                pose_loss_start_ = now;
                std::cout << "[终点][最终修正暂停] 位姿暂时丢失"
                          << std::endl;
            }
            const float loss_time =
                std::chrono::duration<float>(now - pose_loss_start_).count();
            if (loss_time > config::s09::BLUE_POSE_LOSS_TIMEOUT) {
                finishState09(sm, "最终修正位姿丢失超时，保持当前位置");
            }
            return;
        }

        if (pose_loss_active_) {
            phase_start_ += now - pose_loss_start_;
            pose_loss_active_ = false;
        }

        const bool new_pose = sequence != last_pose_sequence_;
        if (new_pose) last_pose_sequence_ = sequence;

        const float dx = park_target_x_ - position_x;
        const float dy = park_target_y_ - position_y;
        const float cos_yaw = std::cos(yaw);
        const float sin_yaw = std::sin(yaw);
        const float forward_error = cos_yaw * dx + sin_yaw * dy;
        const float left_error = -sin_yaw * dx + cos_yaw * dy;
        const float yaw_error = wrapAngle(final_yaw_target_ - yaw);

        const bool final_ok =
            std::fabs(forward_error) <= config::s09::BLUE_FINAL_POS_TOL
            && std::fabs(left_error) <= config::s09::BLUE_FINAL_POS_TOL
            && std::fabs(yaw_error) <= config::s09::BLUE_TURN_TOL;
        if (final_ok) {
            sm->robot_driver->move(0, 0, 0);
            if (new_pose) ++position_settle_frames_;
            if (position_settle_frames_
                    >= config::s09::BLUE_FINAL_SETTLE_FRAMES) {
                finishState09(
                    sm,
                    "世界坐标位置、蓝区长轴和前足3cm安全裕量均已满足"
                );
            }
            return;
        }
        position_settle_frames_ = 0;

        const float final_time =
            std::chrono::duration<float>(now - phase_start_).count();
        if (final_time > config::s09::BLUE_FINAL_TIMEOUT) {
            finishState09(sm, "最终低速修正达到时间上限，保持最接近位置");
            return;
        }

        const float vx = shapedLinearCommand(
            forward_error,
            config::s09::BLUE_FINAL_KP,
            config::s09::BLUE_FINAL_MAX_VX,
            config::s09::BLUE_FINAL_MIN_VX,
            config::s09::BLUE_FINAL_POS_TOL
        );
        const float vy = shapedLinearCommand(
            left_error,
            config::s09::BLUE_FINAL_KP,
            config::s09::BLUE_FINAL_MAX_VY,
            config::s09::BLUE_FINAL_MIN_VY,
            config::s09::BLUE_FINAL_POS_TOL
        );
        float vyaw = 0.0f;
        if (std::fabs(yaw_error) > config::s09::BLUE_TURN_TOL) {
            vyaw = std::clamp(
                config::s09::BLUE_FINAL_YAW_KP * yaw_error,
                -config::s09::BLUE_FINAL_MAX_VYAW,
                config::s09::BLUE_FINAL_MAX_VYAW
            );
        }
        sm->robot_driver->move(vx, vy, vyaw);

        if (new_pose && (++log_tick_ % 5 == 0)) {
            std::cout << "[终点][最终足端安全修正] error(F="
                      << forward_error * 100.0f
                      << "cm,L=" << left_error * 100.0f
                      << "cm,yaw=" << yaw_error * 180.0f / kPi
                      << "deg) cmd(vx=" << vx
                      << ",vy=" << vy
                      << ",yaw=" << vyaw << ")" << std::endl;
        }
        return;
    }
}

void State09EndObs::exit(StateMachine* sm) {
    if (sm->robot_driver) sm->robot_driver->move(0, 0, 0);
    std::cout << "[FSM] <<< 退出 STATE_09" << std::endl;
}

} // namespace fsm
} // namespace ruikang
