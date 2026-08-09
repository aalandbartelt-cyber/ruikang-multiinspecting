// src/fsm/states/state_07_detection.cpp
// State07: 检测平台（警示牌识别 + 指定动作执行）
//
// 流程：
//   巡线找红点 → MOVE_TO_DOT(盲走) → TURN_TO_SIGN(左转) → BACK_AWAY(后退)
//   → STOP_AND_READ → SIGN_READ(新鲜采集) → EXECUTE_ACTION → WAIT_ACTION → TURN_BACK(右转)
//   → EXIT_TRACK(全程巡线+里程触发) → State08
// =====================================================
#include "fsm/states/state_07_detection.hpp"
#include "fsm/states/state_08_place_plat.hpp"
#include "fsm/state_machine.hpp"
#include "common/config.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <cstring>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>

namespace {

constexpr float kPi = 3.14159265358979323846f;

float clampValue(float value, float low, float high) {
    return std::max(low, std::min(value, high));
}

float wrapAngle(float angle) {
    while (angle > kPi) angle -= 2.0f * kPi;
    while (angle < -kPi) angle += 2.0f * kPi;
    return angle;
}

} // namespace

namespace ruikang {
namespace fsm {

// 🆕 发送 UDP reset 给 Python 警示牌控制端口
static void send_sign_reset() {
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) return;
    const char* msg = "{\"warning_sign_session\":\"reset\"}";
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(8082);
    sendto(sock, msg, strlen(msg), 0, (struct sockaddr*)&addr, sizeof(addr));
    close(sock);
    std::cout << "[FSM] warning-sign history reset requested" << std::endl;
}

bool State07Detection::recordRedDockSample(StateMachine* sm) {
    const VisionData& data = sm->vision_data;
    if (data.red_dock_frame_id == red_dock_last_frame_id_) return false;
    red_dock_last_frame_id_ = data.red_dock_frame_id;

    const bool reliable =
        data.red_dock_valid
        && data.red_dock_confidence >= config::s07::RED_DOCK_MIN_CONFIDENCE
        && data.red_dock_curve_rms_m <= config::s07::RED_DOCK_MAX_CURVE_RMS
        && data.red_dock_plane_rms_m <= config::s07::RED_DOCK_MAX_PLANE_RMS
        && data.red_dock_curve_span_m >= config::s07::RED_DOCK_MIN_CURVE_SPAN
        && data.red_dock_forward_body_m >= config::s07::RED_DOCK_MIN_FORWARD
        && data.red_dock_forward_body_m <= config::s07::RED_DOCK_MAX_FORWARD
        && std::abs(data.red_dock_left_body_m)
            <= config::s07::RED_DOCK_MAX_ABS_LEFT;

    if (!reliable) {
        std::cout << "[检测台][红点锁存跳过] frame="
                  << data.red_dock_frame_id
                  << " valid=" << data.red_dock_valid
                  << " conf=" << data.red_dock_confidence
                  << " F=" << data.red_dock_forward_body_m
                  << " L=" << data.red_dock_left_body_m
                  << " span=" << data.red_dock_curve_span_m
                  << " curve_rms=" << data.red_dock_curve_rms_m
                  << " plane_rms=" << data.red_dock_plane_rms_m
                  << std::endl;
        return false;
    }

    float pose_x = 0.0f;
    float pose_y = 0.0f;
    float yaw = 0.0f;
    std::uint64_t sequence = 0;
    if (!sm->robot_driver->getPose(
            pose_x,
            pose_y,
            yaw,
            sequence,
            config::s07::RED_DOCK_POSE_MAX_AGE)) {
        std::cout << "[检测台][红点锁存跳过] frame="
                  << data.red_dock_frame_id
                  << "：没有新鲜里程计姿态" << std::endl;
        return false;
    }

    const float c = std::cos(yaw);
    const float s = std::sin(yaw);
    const float world_x =
        pose_x + c * data.red_dock_forward_body_m
        - s * data.red_dock_left_body_m;
    const float world_y =
        pose_y + s * data.red_dock_forward_body_m
        + c * data.red_dock_left_body_m;
    const float tangent_world =
        yaw + data.red_dock_tangent_deg * kPi / 180.0f;

    red_dock_world_x_sum_ += world_x;
    red_dock_world_y_sum_ += world_y;
    red_dock_world_x_sq_sum_ += world_x * world_x;
    red_dock_world_y_sq_sum_ += world_y * world_y;
    red_dock_tangent_cos_sum_ += std::cos(tangent_world);
    red_dock_tangent_sin_sum_ += std::sin(tangent_world);
    red_dock_arc_sum_ += data.red_dock_path_to_red_m;
    ++red_dock_lock_samples_;

    std::cout << "[检测台][红点锁存] sample="
              << red_dock_lock_samples_
              << " frame=" << data.red_dock_frame_id
              << " body=(" << data.red_dock_forward_body_m
              << "," << data.red_dock_left_body_m << ")m"
              << " world=(" << world_x << "," << world_y << ")m"
              << " tangent=" << data.red_dock_tangent_deg << "deg"
              << " arc=" << data.red_dock_path_to_red_m << "m"
              << " pose_seq=" << sequence
              << std::endl;
    return true;
}

bool State07Detection::initializeRedDockApproach(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now) {
    if (red_dock_lock_samples_ < config::s07::RED_DOCK_LOCK_MIN_FRAMES) {
        return false;
    }

    const float count = static_cast<float>(red_dock_lock_samples_);
    const float mean_x = red_dock_world_x_sum_ / count;
    const float mean_y = red_dock_world_y_sum_ / count;
    const float variance_x = std::max(
        0.0f, red_dock_world_x_sq_sum_ / count - mean_x * mean_x);
    const float variance_y = std::max(
        0.0f, red_dock_world_y_sq_sum_ / count - mean_y * mean_y);
    const float position_std = std::sqrt(variance_x + variance_y);

    if (!std::isfinite(mean_x) || !std::isfinite(mean_y)
        || position_std > config::s07::RED_DOCK_MAX_POSITION_STD) {
        std::cout << "[检测台][红点锁存拒绝] samples="
                  << red_dock_lock_samples_
                  << " position_std=" << position_std
                  << "m，超过 " << config::s07::RED_DOCK_MAX_POSITION_STD
                  << "m" << std::endl;
        return false;
    }

    float pose_x = 0.0f;
    float pose_y = 0.0f;
    float yaw = 0.0f;
    std::uint64_t sequence = 0;
    if (!sm->robot_driver->getPose(
            pose_x,
            pose_y,
            yaw,
            sequence,
            config::s07::RED_DOCK_POSE_MAX_AGE)) {
        return false;
    }

    const float tangent_world = std::atan2(
        red_dock_tangent_sin_sum_, red_dock_tangent_cos_sum_);
    const float target_world_x = mean_x
        + config::s07::RED_DOCK_CENTER_PAST_RED * std::cos(tangent_world)
        + config::s07::RED_DOCK_CENTER_RIGHT_OFFSET * std::sin(tangent_world);
    const float target_world_y = mean_y
        + config::s07::RED_DOCK_CENTER_PAST_RED * std::sin(tangent_world)
        - config::s07::RED_DOCK_CENTER_RIGHT_OFFSET * std::cos(tangent_world);
    const float initial_distance = std::hypot(
        target_world_x - pose_x, target_world_y - pose_y);
    if (!std::isfinite(initial_distance)
        || initial_distance > config::s07::RED_DOCK_MAX_FORWARD + 0.20f) {
        std::cout << "[检测台][红点锁存拒绝] initial_distance="
                  << initial_distance << "m 不合理" << std::endl;
        return false;
    }

    red_dock_world_x_ = mean_x;
    red_dock_world_y_ = mean_y;
    red_dock_target_world_x_ = target_world_x;
    red_dock_target_world_y_ = target_world_y;
    red_dock_tangent_world_ = tangent_world;
    red_dock_locked_arc_ = red_dock_arc_sum_ / count;
    red_dock_commanded_distance_m_ = 0.0f;
    red_dock_last_command_vx_ = 0.0f;
    red_dock_last_forward_error_m_ = 0.0f;
    red_dock_last_left_error_m_ = 0.0f;
    red_dock_last_distance_error_m_ = initial_distance;
    red_dock_start_pose_x_ = pose_x;
    red_dock_start_pose_y_ = pose_y;
    red_dock_start_yaw_ = yaw;
    red_dock_last_pose_x_ = pose_x;
    red_dock_last_pose_y_ = pose_y;
    red_dock_last_yaw_ = yaw;
    red_dock_last_pose_valid_ = true;
    red_dock_return_settle_frames_ = 0;
    red_dock_return_open_stage_ = 0;
    red_dock_last_pose_sequence_ = sequence;
    red_dock_settle_frames_ = 0;
    red_dock_final_forward_stage_ = 0;
    red_dock_final_forward_pulses_ = 0;
    red_dock_final_stage_start_ = now;
    red_dock_smart_route_active_ = true;
    red_dock_turn_settle_frames_ = 0;
    red_dock_turn_last_pose_sequence_ = sequence;
    red_dock_back_target_m_ = 0.0f;
    red_dock_back_commanded_m_ = 0.0f;
    red_dock_pose_loss_active_ = false;
    red_dock_last_tick_ = now;
    phase_start_ = now;
    phase_ = Phase::RED_DOCK_APPROACH;
    log_tick_ = 0;
    sm->vel_ctrl.reset();

    std::cout << "[检测台][红点智能靠近启动] samples="
              << red_dock_lock_samples_
              << " red_world=(" << red_dock_world_x_
              << "," << red_dock_world_y_ << ")m"
              << " body_target_world=(" << red_dock_target_world_x_
              << "," << red_dock_target_world_y_ << ")m"
              << " past_red=" << config::s07::RED_DOCK_CENTER_PAST_RED
              << "m right_offset="
              << config::s07::RED_DOCK_CENTER_RIGHT_OFFSET << "m"
              << " position_std=" << position_std << "m"
              << " initial_distance=" << initial_distance << "m"
              << " start_pose=(" << red_dock_start_pose_x_
              << "," << red_dock_start_pose_y_ << ","
              << red_dock_start_yaw_ * 180.0f / kPi << "deg)"
              << " locked_arc=" << red_dock_locked_arc_ << "m"
              << " tangent_world="
              << red_dock_tangent_world_ * 180.0f / kPi << "deg"
              << "；下一步执行智能转向和足端覆盖约束后退"
              << std::endl;
    return true;
}

void State07Detection::startLegacyRedRoute(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason,
        bool subtract_smart_motion) {
    sm->robot_driver->move(0, 0, 0);
    red_dock_last_command_vx_ = 0.0f;
    // Recovery must remain the complete original fixed route.  In particular,
    // do not reuse the smart 90-degree turn or footprint-bounded back-away.
    red_dock_smart_route_active_ = false;

    const float old_distance =
        config::s07::RED_DOT_BLIND_VX
        * config::s07::RED_DOT_BLIND_DURATION;
    const float remaining_distance = subtract_smart_motion
        ? std::max(0.0f, old_distance - red_dock_commanded_distance_m_)
        : old_distance;
    legacy_blind_duration_s_ = remaining_distance
        / std::max(0.001f, config::s07::RED_DOT_BLIND_VX);

    std::cout << "[检测台][红点智能降级] " << reason
              << "；已智能前进=" << red_dock_commanded_distance_m_ << "m"
              << "，原盲走剩余=" << remaining_distance << "m/"
              << legacy_blind_duration_s_ << "s"
              << "，随后完全沿用旧固定左转、后退和读牌流程"
              << std::endl;

    phase_start_ = now;
    if (legacy_blind_duration_s_ <= 0.01f) {
        phase_ = Phase::TURN_TO_SIGN;
        accumulated_yaw_ = 0.0f;
    } else {
        phase_ = Phase::MOVE_TO_DOT;
    }
}

void State07Detection::beginRedDockReturn(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason) {
    sm->robot_driver->move(0, 0, 0);
    red_dock_last_command_vx_ = 0.0f;
    red_dock_return_settle_frames_ = 0;
    red_dock_pose_loss_active_ = false;
    red_dock_pose_loss_start_ = now;
    phase_start_ = now;
    phase_ = Phase::RED_DOCK_RETURN_TO_START;
    log_tick_ = 0;

    std::cout << "[检测台][红点智能恢复启动] reason=" << reason
              << "；先回到红点初次触发位姿 start=("
              << red_dock_start_pose_x_ << ","
              << red_dock_start_pose_y_ << ","
              << red_dock_start_yaw_ * 180.0f / kPi
              << "deg)，再完整执行旧盲走路线"
              << std::endl;
}

void State07Detection::beginRedDockOpenLoopReturn(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason) {
    sm->robot_driver->move(0, 0, 0);
    red_dock_last_command_vx_ = 0.0f;

    if (!red_dock_last_pose_valid_) {
        startLegacyRedRoute(
            sm, now, "恢复阶段无任何可靠位姿，直接执行完整旧路线", false);
        return;
    }

    const float dx = red_dock_start_pose_x_ - red_dock_last_pose_x_;
    const float dy = red_dock_start_pose_y_ - red_dock_last_pose_y_;
    const float c = std::cos(red_dock_last_yaw_);
    const float s = std::sin(red_dock_last_yaw_);
    red_dock_return_open_forward_m_ = c * dx + s * dy;
    red_dock_return_open_left_m_ = -s * dx + c * dy;
    red_dock_return_open_yaw_rad_ = wrapAngle(
        red_dock_start_yaw_ - red_dock_last_yaw_);

    red_dock_return_open_forward_s_ =
        std::abs(red_dock_return_open_forward_m_)
        / config::s07::RED_DOCK_RETURN_OPEN_VX;
    red_dock_return_open_left_s_ =
        std::abs(red_dock_return_open_left_m_)
        / config::s07::RED_DOCK_RETURN_OPEN_VY;
    red_dock_return_open_yaw_s_ =
        std::abs(red_dock_return_open_yaw_rad_)
        / config::s07::RED_DOCK_RETURN_OPEN_VYAW;

    red_dock_return_open_stage_ = 0;
    phase_start_ = now;
    phase_ = Phase::RED_DOCK_RETURN_OPEN_LOOP;
    log_tick_ = 0;

    std::cout << "[检测台][红点开环返航启动] reason=" << reason
              << " last_pose=(" << red_dock_last_pose_x_
              << "," << red_dock_last_pose_y_ << ","
              << red_dock_last_yaw_ * 180.0f / kPi << "deg)"
              << " return_body=(F=" << red_dock_return_open_forward_m_
              << "m,L=" << red_dock_return_open_left_m_
              << "m,yaw=" << red_dock_return_open_yaw_rad_
                     * 180.0f / kPi << "deg)"
              << std::endl;
}

void State07Detection::enterRedDockTestHold(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason,
        float forward_error,
        float left_error,
        float distance_error) {
    sm->robot_driver->move(0, 0, 0);
    red_dock_last_command_vx_ = 0.0f;
    phase_start_ = now;
    phase_ = Phase::RED_DOCK_TEST_HOLD;
    log_tick_ = 0;
    std::cout << "[检测台][第二阶段到点停车] reason=" << reason
              << " forward_error=" << forward_error << "m"
              << " left_error=" << left_error << "m"
              << " distance=" << distance_error << "m"
              << " commanded=" << red_dock_commanded_distance_m_ << "m"
              << "；保持停车，请人工检查红点是否完全位于四足垂直投影内"
              << std::endl;
}

void State07Detection::enter(StateMachine* sm) {
    std::cout << "\n[FSM] >>> 进入 STATE_07: 检测平台" << std::endl;
    phase_            = Phase::APPROACH;
    action_to_play_   = "";
    accumulated_yaw_  = 0.0f;
    action_mgr_.reset(new ruikang::control::ActionManager(*sm->robot_driver));
    log_tick_         = 0;
    sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_CLASSIC);
    was_in_turn_          = false;
    exit_dist_            = 0.0f;
    attempt_              = 0;
    session_floor_        = 0;
    last_frame_id_        = 0;
    consecutive_count_    = 0;
    scan_start_yaw_       = 0.0f;
    red_dock_last_frame_id_ = -1;
    red_dock_lock_samples_ = 0;
    red_dock_world_x_sum_ = 0.0f;
    red_dock_world_y_sum_ = 0.0f;
    red_dock_world_x_sq_sum_ = 0.0f;
    red_dock_world_y_sq_sum_ = 0.0f;
    red_dock_tangent_cos_sum_ = 0.0f;
    red_dock_tangent_sin_sum_ = 0.0f;
    red_dock_arc_sum_ = 0.0f;
    red_dock_world_x_ = 0.0f;
    red_dock_world_y_ = 0.0f;
    red_dock_target_world_x_ = 0.0f;
    red_dock_target_world_y_ = 0.0f;
    red_dock_tangent_world_ = 0.0f;
    red_dock_locked_arc_ = 0.0f;
    red_dock_commanded_distance_m_ = 0.0f;
    red_dock_last_command_vx_ = 0.0f;
    red_dock_last_forward_error_m_ = 0.0f;
    red_dock_last_left_error_m_ = 0.0f;
    red_dock_last_distance_error_m_ = 0.0f;
    red_dock_start_pose_x_ = 0.0f;
    red_dock_start_pose_y_ = 0.0f;
    red_dock_start_yaw_ = 0.0f;
    red_dock_last_pose_x_ = 0.0f;
    red_dock_last_pose_y_ = 0.0f;
    red_dock_last_yaw_ = 0.0f;
    red_dock_last_pose_valid_ = false;
    red_dock_return_settle_frames_ = 0;
    red_dock_return_open_stage_ = 0;
    red_dock_return_open_forward_m_ = 0.0f;
    red_dock_return_open_left_m_ = 0.0f;
    red_dock_return_open_yaw_rad_ = 0.0f;
    red_dock_return_open_forward_s_ = 0.0f;
    red_dock_return_open_left_s_ = 0.0f;
    red_dock_return_open_yaw_s_ = 0.0f;
    legacy_blind_duration_s_ = config::s07::RED_DOT_BLIND_DURATION;
    red_dock_last_pose_sequence_ = 0;
    red_dock_settle_frames_ = 0;
    red_dock_final_forward_stage_ = 0;
    red_dock_final_forward_pulses_ = 0;
    red_dock_smart_route_active_ = false;
    red_dock_sign_yaw_world_ = 0.0f;
    red_dock_turn_open_remaining_rad_ = 0.0f;
    red_dock_turn_settle_frames_ = 0;
    red_dock_turn_last_pose_sequence_ = 0;
    red_dock_back_target_m_ = 0.0f;
    red_dock_back_commanded_m_ = 0.0f;
    red_dock_back_start_x_ = 0.0f;
    red_dock_back_start_y_ = 0.0f;
    red_dock_back_start_yaw_ = 0.0f;
    red_dock_pose_loss_active_ = false;
    cur_sign_             = "";
    cur_action_           = "";
    phase_start_          = std::chrono::steady_clock::now();
    state_enter_time_ = phase_start_;
    red_dock_pose_loss_start_ = phase_start_;
    red_dock_last_tick_ = phase_start_;
    red_dock_final_stage_start_ = phase_start_;
    red_dock_turn_last_tick_ = phase_start_;
    red_dock_back_last_tick_ = phase_start_;
}

void State07Detection::execute(StateMachine* sm) {
    if (!sm->robot_driver) return;
    auto now = std::chrono::steady_clock::now();

    // 全局超时
    float total_elapsed = std::chrono::duration<float>(now - state_enter_time_).count();
    if (phase_ != Phase::RED_DOCK_TEST_HOLD
        && phase_ != Phase::RED_DOCK_PHASE3_HOLD
        && total_elapsed > config::s07::TOTAL_TIMEOUT) {
        std::cout << "[FSM] ⏰ State07 全局超时，强制退出" << std::endl;
        sm->robot_driver->move(0, 0, 0);
        sm->changeState(new State08PlacePlat());
        return;
    }

    float dt_phase    = std::chrono::duration<float>(now - phase_start_).count();
    float line_offset = sm->vision_data.line_offset;

    // ===== APPROACH =====
    if (phase_ == Phase::APPROACH) {
        bool red_dot_seen = sm->vision_data.red_dot_detected;
        if (dt_phase > config::s07::APPROACH_DURATION) {
            std::cout << "[FSM] ⏰ 红点未出现，超时兜底 → 左转面向警示牌" << std::endl;
            phase_ = Phase::TURN_TO_SIGN; accumulated_yaw_ = 0.0f; phase_start_ = now;
            sm->robot_driver->move(0, 0, 0); return;
        }
        if (red_dot_seen) {
            std::cout << "[检测台][红点触发] 沿用原 red_dot_detected 触发；"
                      << "先停车采集至少 "
                      << config::s07::RED_DOCK_LOCK_MIN_FRAMES
                      << " 张新 RGB-D 帧，锁存世界红点" << std::endl;
            sm->robot_driver->move(0, 0, 0);
            phase_ = Phase::RED_DOCK_LOCK;
            phase_start_ = now;
            red_dock_last_frame_id_ = sm->vision_data.red_dock_frame_id;
            red_dock_lock_samples_ = 0;
            red_dock_world_x_sum_ = 0.0f;
            red_dock_world_y_sum_ = 0.0f;
            red_dock_world_x_sq_sum_ = 0.0f;
            red_dock_world_y_sq_sum_ = 0.0f;
            red_dock_tangent_cos_sum_ = 0.0f;
            red_dock_tangent_sin_sum_ = 0.0f;
            red_dock_arc_sum_ = 0.0f;
            red_dock_commanded_distance_m_ = 0.0f;
            red_dock_last_command_vx_ = 0.0f;
            return;
        }
        if (std::abs(line_offset) > 60.0f) was_in_turn_ = true;
        if (was_in_turn_ && std::abs(line_offset) < 20.0f) {
            was_in_turn_ = false; sm->vel_ctrl.turn_memory = 0.0f; sm->vel_ctrl.error_sum = 0.0f;
        }
        float track_offset = (std::abs(line_offset) < config::s07::TRACK_DEADZONE_PX) ? 0.0f : line_offset;
        float vyaw = sm->vel_ctrl.computeYaw(track_offset);
        if (vyaw >  config::s07::TRACK_MAX_VYAW) vyaw =  config::s07::TRACK_MAX_VYAW;
        if (vyaw < -config::s07::TRACK_MAX_VYAW) vyaw = -config::s07::TRACK_MAX_VYAW;
        float vy = 0.0f;
        if (sm->vision_data.turn_trend < config::s07::LEFT_TURN_TREND_THRESHOLD) vy = config::s07::LEFT_TURN_VY;
        sm->robot_driver->move(config::s07::APPROACH_VX, vy, vyaw);
        return;
    }

    // ===== RED_DOCK_LOCK =====
    if (phase_ == Phase::RED_DOCK_LOCK) {
        sm->robot_driver->move(0, 0, 0);
        recordRedDockSample(sm);

        if (red_dock_lock_samples_ >= config::s07::RED_DOCK_LOCK_MIN_FRAMES
            && initializeRedDockApproach(sm, now)) {
            return;
        }

        if (dt_phase >= config::s07::RED_DOCK_LOCK_TIMEOUT) {
            startLegacyRedRoute(
                sm, now, "停车锁存超时或样本不一致", false);
        }
        return;
    }

    // ===== RED_DOCK_APPROACH =====
    if (phase_ == Phase::RED_DOCK_APPROACH) {
        float pose_x = 0.0f;
        float pose_y = 0.0f;
        float yaw = 0.0f;
        std::uint64_t sequence = 0;
        const bool pose_fresh = sm->robot_driver->getPose(
            pose_x,
            pose_y,
            yaw,
            sequence,
            config::s07::RED_DOCK_POSE_MAX_AGE);

        if (!pose_fresh) {
            sm->robot_driver->move(0, 0, 0);
            red_dock_last_command_vx_ = 0.0f;
            red_dock_final_forward_stage_ = 0;
            red_dock_final_stage_start_ = now;
            red_dock_last_tick_ = now;
            if (!red_dock_pose_loss_active_) {
                red_dock_pose_loss_active_ = true;
                red_dock_pose_loss_start_ = now;
                std::cout << "[检测台][红点智能靠近暂停] "
                          << "里程计姿态暂时不新鲜，立即停车等待"
                          << std::endl;
            }
            const float loss_time = std::chrono::duration<float>(
                now - red_dock_pose_loss_start_).count();
            if (loss_time >= config::s07::RED_DOCK_POSE_LOSS_TIMEOUT) {
                if (red_dock_commanded_distance_m_ <= 0.03f) {
                    // The robot has effectively not started the smart route;
                    // the original blind route is still geometrically valid.
                    startLegacyRedRoute(
                        sm, now, "里程计在智能运动前持续丢失", false);
                } else {
                    // Pose has already been absent for the configured loss
                    // timeout.  Return immediately from the last reliable pose
                    // instead of adding another stationary recovery wait.
                    beginRedDockOpenLoopReturn(
                        sm, now, "智能靠近中里程计持续丢失");
                }
            }
            return;
        }

        if (red_dock_pose_loss_active_) {
            phase_start_ += now - red_dock_pose_loss_start_;
            red_dock_pose_loss_active_ = false;
            red_dock_last_tick_ = now;
            std::cout << "[检测台][红点智能靠近恢复] 已重新获得新鲜里程计姿态"
                      << std::endl;
        }

        const float control_dt = clampValue(
            std::chrono::duration<float>(now - red_dock_last_tick_).count(),
            0.0f,
            0.10f);
        red_dock_commanded_distance_m_ +=
            std::abs(red_dock_last_command_vx_) * control_dt;
        red_dock_last_tick_ = now;

        // Approach the biased body-centre target past the marker. The original
        // marker coordinate remains untouched for the footprint calculation
        // after the 90-degree sign-facing turn.
        const float dx = red_dock_target_world_x_ - pose_x;
        const float dy = red_dock_target_world_y_ - pose_y;
        const float c = std::cos(yaw);
        const float s = std::sin(yaw);
        const float forward_error = c * dx + s * dy;
        const float left_error = -s * dx + c * dy;
        const float distance_error = std::hypot(dx, dy);
        const float heading_error = wrapAngle(red_dock_tangent_world_ - yaw);
        red_dock_last_pose_x_ = pose_x;
        red_dock_last_pose_y_ = pose_y;
        red_dock_last_yaw_ = yaw;
        red_dock_last_pose_valid_ = true;
        red_dock_last_forward_error_m_ = forward_error;
        red_dock_last_left_error_m_ = left_error;
        red_dock_last_distance_error_m_ = distance_error;
        const bool new_pose = sequence != red_dock_last_pose_sequence_;
        if (new_pose) red_dock_last_pose_sequence_ = sequence;

        const bool inside_target =
            distance_error <= config::s07::RED_DOCK_POSITION_TOL
            && std::abs(left_error) <= config::s07::RED_DOCK_LATERAL_TOL
            && std::abs(heading_error)
                <= config::s07::RED_DOCK_FINAL_HEADING_TOL;
        if (inside_target) {
            sm->robot_driver->move(0, 0, 0);
            red_dock_last_command_vx_ = 0.0f;
            if (new_pose) ++red_dock_settle_frames_;
            if (new_pose) {
                std::cout << "[检测台][红点到点确认] stable="
                          << red_dock_settle_frames_ << "/"
                          << config::s07::RED_DOCK_SETTLE_FRAMES
                          << " forward=" << forward_error
                          << "m left=" << left_error
                          << "m distance=" << distance_error
                          << "m heading=" << heading_error * 180.0f / kPi
                          << "deg"
                          << std::endl;
            }
            if (red_dock_settle_frames_
                >= config::s07::RED_DOCK_SETTLE_FRAMES) {
                if (config::s07::RED_DOCK_PHASE2_TEST_HOLD) {
                    enterRedDockTestHold(
                        sm,
                        now,
                        "world target stable",
                        forward_error,
                        left_error,
                        distance_error);
                } else {
                    red_dock_sign_yaw_world_ = wrapAngle(
                        red_dock_tangent_world_
                        + config::s07::RED_DOCK_SIGN_YAW_OFFSET);
                    red_dock_turn_open_remaining_rad_ = wrapAngle(
                        red_dock_sign_yaw_world_ - red_dock_last_yaw_);
                    red_dock_turn_settle_frames_ = 0;
                    red_dock_turn_last_pose_sequence_ = 0;
                    red_dock_turn_last_tick_ = now;
                    phase_ = Phase::TURN_TO_SIGN;
                    accumulated_yaw_ = 0.0f;
                    phase_start_ = now;
                    std::cout << "[检测台][红点第三阶段启动] target_yaw="
                              << red_dock_sign_yaw_world_ * 180.0f / kPi
                              << "deg residual(F=" << forward_error
                              << "m,L=" << left_error
                              << "m)，按曲线切线+90度闭环转向"
                              << std::endl;
                }
            }
            return;
        }
        red_dock_settle_frames_ = 0;

        if (forward_error < -config::s07::RED_DOCK_OVERSHOOT_LIMIT) {
            beginRedDockReturn(sm, now, "智能靠近越过锁存红点");
            return;
        }

        const float red_dock_elapsed = std::chrono::duration<float>(
            now - phase_start_).count();
        if (red_dock_elapsed >= config::s07::RED_DOCK_APPROACH_TIMEOUT) {
            beginRedDockReturn(sm, now, "智能靠近超时");
            return;
        }

        if (distance_error <= config::s07::RED_DOCK_FINAL_TRIM_DISTANCE) {
            // Close to the red marker, the marker itself corrupts line_offset
            // and turn_trend.  Use only the locked world point and tangent.
            // Translation and alignment are deliberately staged: simultaneous
            // vx/vy/vyaw made the robot trace a wide arc, and vx=0.07 was seen
            // in logs to sit in a forward dead zone at about 24cm remaining.
            float vx = 0.0f;
            float vy = clampValue(
                config::s07::RED_DOCK_FINAL_LATERAL_KP * left_error,
                -config::s07::RED_DOCK_FINAL_MAX_VY,
                config::s07::RED_DOCK_FINAL_MAX_VY);
            float vyaw = clampValue(
                config::s07::RED_DOCK_FINAL_HEADING_KP * heading_error,
                -config::s07::RED_DOCK_FINAL_MAX_VYAW,
                config::s07::RED_DOCK_FINAL_MAX_VYAW);

            if (std::abs(left_error)
                <= config::s07::RED_DOCK_FINAL_Y_DEADZONE) {
                vy = 0.0f;
            } else if (std::abs(vy)
                       < config::s07::RED_DOCK_FINAL_MIN_VY) {
                vy = std::copysign(
                    config::s07::RED_DOCK_FINAL_MIN_VY, vy);
            }
            if (std::abs(heading_error)
                <= config::s07::RED_DOCK_FINAL_HEADING_DEADZONE) {
                vyaw = 0.0f;
            } else if (std::abs(vyaw)
                       < config::s07::RED_DOCK_FINAL_MIN_VYAW) {
                vyaw = std::copysign(
                    config::s07::RED_DOCK_FINAL_MIN_VYAW, vyaw);
            }

            const bool final_aligned =
                std::abs(left_error)
                    <= config::s07::RED_DOCK_FINAL_ALIGN_LATERAL_TOL
                && std::abs(heading_error)
                    <= config::s07::RED_DOCK_FINAL_ALIGN_HEADING_TOL;

            if (!final_aligned) {
                // Do not advance while the body is still rotating/shifting.
                // This keeps the red point under the eventual body footprint
                // instead of producing another open-loop arc.
                red_dock_final_forward_stage_ = 0;
                red_dock_final_stage_start_ = now;
                sm->robot_driver->move(0.0f, vy, vyaw);
                red_dock_last_command_vx_ = 0.0f;
                if (new_pose && (++log_tick_ % 5 == 0)) {
                    std::cout << "[检测台][红点最终停车对正] forward="
                              << forward_error << "m left=" << left_error
                              << "m heading="
                              << heading_error * 180.0f / kPi
                              << "deg cmd(vy=" << vy
                              << ",vyaw=" << vyaw << ")"
                              << std::endl;
                }
                return;
            }

            // Alignment is good.  Do not mix lateral/yaw steps into the
            // forward correction; if either error drifts beyond its tolerance,
            // the next update automatically returns to the alignment branch.
            vy = 0.0f;
            vyaw = 0.0f;
            const float abs_forward = std::abs(forward_error);
            const float direction = std::copysign(1.0f, forward_error);

            if (abs_forward
                > config::s07::RED_DOCK_FINAL_CONTINUOUS_LIMIT) {
                red_dock_final_forward_stage_ = 0;
                red_dock_final_stage_start_ = now;
                vx = direction * config::s07::RED_DOCK_FINAL_CONTINUOUS_VX;
            } else if (abs_forward
                       > config::s07::RED_DOCK_FINAL_X_DEADZONE) {
                const float stage_elapsed = std::chrono::duration<float>(
                    now - red_dock_final_stage_start_).count();
                if (red_dock_final_forward_stage_ == 0) {
                    red_dock_final_forward_stage_ = 1;
                    red_dock_final_stage_start_ = now;
                    ++red_dock_final_forward_pulses_;
                    vx = direction * config::s07::RED_DOCK_FINAL_PULSE_VX;
                    std::cout << "[检测台][红点最终前进脉冲] pulse="
                              << red_dock_final_forward_pulses_
                              << " forward=" << forward_error
                              << "m vx=" << vx << std::endl;
                } else if (red_dock_final_forward_stage_ == 1
                           && stage_elapsed
                               < config::s07::RED_DOCK_FINAL_PULSE_ON) {
                    vx = direction * config::s07::RED_DOCK_FINAL_PULSE_VX;
                } else if (red_dock_final_forward_stage_ == 1) {
                    red_dock_final_forward_stage_ = 2;
                    red_dock_final_stage_start_ = now;
                    vx = 0.0f;
                    std::cout << "[检测台][红点最终脉冲停车复测] pulse="
                              << red_dock_final_forward_pulses_
                              << " forward=" << forward_error
                              << "m settle="
                              << config::s07::RED_DOCK_FINAL_PULSE_SETTLE
                              << "s" << std::endl;
                } else if (stage_elapsed
                           >= config::s07::RED_DOCK_FINAL_PULSE_SETTLE) {
                    red_dock_final_forward_stage_ = 0;
                    red_dock_final_stage_start_ = now;
                    vx = 0.0f;
                }
            } else {
                red_dock_final_forward_stage_ = 0;
                vx = 0.0f;
            }

            sm->robot_driver->move(vx, vy, vyaw);
            red_dock_last_command_vx_ = vx;
            if (new_pose && (++log_tick_ % 5 == 0)) {
                std::cout << "[检测台][红点最终世界修正] forward="
                          << forward_error << "m left=" << left_error
                          << "m distance=" << distance_error
                          << "m heading=" << heading_error * 180.0f / kPi
                          << "deg cmd(vx=" << vx << ",vy=" << vy
                          << ",vyaw=" << vyaw << ")"
                          << std::endl;
            }
            return;
        }

        float vx = clampValue(
            config::s07::RED_DOCK_APPROACH_KP
                * std::max(0.0f, forward_error),
            config::s07::RED_DOCK_APPROACH_MIN_VX,
            config::s07::RED_DOCK_APPROACH_MAX_VX);
        if (distance_error <= config::s07::RED_DOCK_NEAR_DISTANCE) {
            vx = std::min(vx, config::s07::RED_DOCK_NEAR_MAX_VX);
        }

        const float red_track_offset =
            (std::abs(line_offset) < config::s07::TRACK_DEADZONE_PX)
                ? 0.0f
                : line_offset;
        float line_vyaw = sm->vel_ctrl.computeYaw(red_track_offset);
        line_vyaw = clampValue(
            line_vyaw,
            -config::s07::TRACK_MAX_VYAW,
            config::s07::TRACK_MAX_VYAW);

        const float target_bearing = std::atan2(
            left_error, std::max(0.10f, forward_error));
        const float target_vyaw = clampValue(
            config::s07::RED_DOCK_TARGET_BEARING_KP * target_bearing,
            -config::s07::RED_DOCK_TARGET_MAX_VYAW,
            config::s07::RED_DOCK_TARGET_MAX_VYAW);
        const float vyaw = clampValue(
            line_vyaw + target_vyaw,
            -config::s07::RED_DOCK_APPROACH_MAX_VYAW,
            config::s07::RED_DOCK_APPROACH_MAX_VYAW);
        float vy = 0.0f;
        if (sm->vision_data.turn_trend
            < config::s07::LEFT_TURN_TREND_THRESHOLD) {
            // Preserve the existing State07 curve-following assist.  This is
            // vision closed-loop behavior, not a newly introduced fixed shift.
            vy = config::s07::LEFT_TURN_VY;
        }

        sm->robot_driver->move(vx, vy, vyaw);
        red_dock_last_command_vx_ = vx;
        if (new_pose && (++log_tick_ % 5 == 0)) {
            std::cout << "[检测台][红点智能靠近] forward="
                      << forward_error << "m left=" << left_error
                      << "m distance=" << distance_error
                      << "m cmd(vx=" << vx << ",vy=" << vy
                      << ",vyaw=" << vyaw
                      << ") line_yaw=" << line_vyaw
                      << " target_yaw=" << target_vyaw
                      << " commanded=" << red_dock_commanded_distance_m_
                      << "m" << std::endl;
        }
        return;
    }

    // ===== RED_DOCK_RETURN_TO_START =====
    if (phase_ == Phase::RED_DOCK_RETURN_TO_START) {
        float pose_x = 0.0f;
        float pose_y = 0.0f;
        float yaw = 0.0f;
        std::uint64_t sequence = 0;
        const bool pose_fresh = sm->robot_driver->getPose(
            pose_x,
            pose_y,
            yaw,
            sequence,
            config::s07::RED_DOCK_POSE_MAX_AGE);

        if (!pose_fresh) {
            sm->robot_driver->move(0, 0, 0);
            if (!red_dock_pose_loss_active_) {
                red_dock_pose_loss_active_ = true;
                red_dock_pose_loss_start_ = now;
                std::cout << "[检测台][红点闭环返航等待] "
                          << "位姿暂不可用，最多等待 "
                          << config::s07::RED_DOCK_RETURN_POSE_WAIT
                          << "s，随后按最后可靠位姿开环返航"
                          << std::endl;
            }
            const float loss_time = std::chrono::duration<float>(
                now - red_dock_pose_loss_start_).count();
            if (loss_time >= config::s07::RED_DOCK_RETURN_POSE_WAIT) {
                beginRedDockOpenLoopReturn(
                    sm, now, "闭环返航期间位姿持续不可用");
            }
            return;
        }

        red_dock_pose_loss_active_ = false;
        red_dock_last_pose_x_ = pose_x;
        red_dock_last_pose_y_ = pose_y;
        red_dock_last_yaw_ = yaw;
        red_dock_last_pose_valid_ = true;

        const float dx = red_dock_start_pose_x_ - pose_x;
        const float dy = red_dock_start_pose_y_ - pose_y;
        const float c = std::cos(yaw);
        const float s = std::sin(yaw);
        const float forward_error = c * dx + s * dy;
        const float left_error = -s * dx + c * dy;
        const float distance_error = std::hypot(dx, dy);
        const float heading_error = wrapAngle(red_dock_start_yaw_ - yaw);
        const bool new_pose = sequence != red_dock_last_pose_sequence_;
        if (new_pose) red_dock_last_pose_sequence_ = sequence;

        const bool back_at_start =
            distance_error <= config::s07::RED_DOCK_RETURN_POSITION_TOL
            && std::abs(heading_error)
                <= config::s07::RED_DOCK_RETURN_HEADING_TOL;
        if (back_at_start) {
            sm->robot_driver->move(0, 0, 0);
            if (new_pose) ++red_dock_return_settle_frames_;
            if (new_pose) {
                std::cout << "[检测台][红点返航确认] stable="
                          << red_dock_return_settle_frames_ << "/"
                          << config::s07::RED_DOCK_RETURN_SETTLE_FRAMES
                          << " distance=" << distance_error
                          << "m heading=" << heading_error * 180.0f / kPi
                          << "deg" << std::endl;
            }
            if (red_dock_return_settle_frames_
                >= config::s07::RED_DOCK_RETURN_SETTLE_FRAMES) {
                startLegacyRedRoute(
                    sm, now, "已回到红点初次触发位姿", false);
            }
            return;
        }
        red_dock_return_settle_frames_ = 0;

        if (dt_phase >= config::s07::RED_DOCK_RETURN_TIMEOUT) {
            // Continue toward the saved trigger pose instead of abandoning the
            // return.  The last reliable pose defines one bounded open-loop
            // remainder; the complete legacy route starts only after that.
            beginRedDockOpenLoopReturn(
                sm, now, "闭环返航超时，开环完成剩余返航");
            return;
        }

        float vx = clampValue(
            config::s07::RED_DOCK_RETURN_KP_XY * forward_error,
            -config::s07::RED_DOCK_RETURN_MAX_VX,
            config::s07::RED_DOCK_RETURN_MAX_VX);
        float vy = clampValue(
            config::s07::RED_DOCK_RETURN_KP_XY * left_error,
            -config::s07::RED_DOCK_RETURN_MAX_VY,
            config::s07::RED_DOCK_RETURN_MAX_VY);
        float vyaw = clampValue(
            config::s07::RED_DOCK_RETURN_KP_YAW * heading_error,
            -config::s07::RED_DOCK_RETURN_MAX_VYAW,
            config::s07::RED_DOCK_RETURN_MAX_VYAW);

        if (std::abs(forward_error)
            <= config::s07::RED_DOCK_RETURN_XY_DEADZONE) {
            vx = 0.0f;
        } else if (std::abs(vx) < config::s07::RED_DOCK_RETURN_MIN_VX) {
            vx = std::copysign(config::s07::RED_DOCK_RETURN_MIN_VX, vx);
        }
        if (std::abs(left_error)
            <= config::s07::RED_DOCK_RETURN_XY_DEADZONE) {
            vy = 0.0f;
        } else if (std::abs(vy) < config::s07::RED_DOCK_RETURN_MIN_VY) {
            vy = std::copysign(config::s07::RED_DOCK_RETURN_MIN_VY, vy);
        }
        if (std::abs(heading_error)
            <= config::s07::RED_DOCK_RETURN_HEADING_DEADZONE) {
            vyaw = 0.0f;
        } else if (std::abs(vyaw)
                   < config::s07::RED_DOCK_RETURN_MIN_VYAW) {
            vyaw = std::copysign(
                config::s07::RED_DOCK_RETURN_MIN_VYAW, vyaw);
        }

        sm->robot_driver->move(vx, vy, vyaw);
        if (new_pose && (++log_tick_ % 5 == 0)) {
            std::cout << "[检测台][红点闭环返航] forward="
                      << forward_error << "m left=" << left_error
                      << "m distance=" << distance_error
                      << "m heading=" << heading_error * 180.0f / kPi
                      << "deg cmd(vx=" << vx << ",vy=" << vy
                      << ",vyaw=" << vyaw << ")" << std::endl;
        }
        return;
    }

    // ===== RED_DOCK_RETURN_OPEN_LOOP =====
    if (phase_ == Phase::RED_DOCK_RETURN_OPEN_LOOP) {
        if (red_dock_return_open_stage_ == 0) {
            const float elapsed = dt_phase;
            const float vx = elapsed < red_dock_return_open_forward_s_
                ? std::copysign(
                    config::s07::RED_DOCK_RETURN_OPEN_VX,
                    red_dock_return_open_forward_m_)
                : 0.0f;
            const float vy = elapsed < red_dock_return_open_left_s_
                ? std::copysign(
                    config::s07::RED_DOCK_RETURN_OPEN_VY,
                    red_dock_return_open_left_m_)
                : 0.0f;
            sm->robot_driver->move(vx, vy, 0.0f);

            if ((++log_tick_ % 20) == 0) {
                std::cout << "[检测台][红点开环返航平移] t=" << elapsed
                          << "s cmd(vx=" << vx << ",vy=" << vy << ")"
                          << std::endl;
            }

            const float translate_time = std::max(
                red_dock_return_open_forward_s_,
                red_dock_return_open_left_s_);
            if (elapsed >= translate_time) {
                sm->robot_driver->move(0, 0, 0);
                red_dock_return_open_stage_ = 1;
                phase_start_ = now;
                log_tick_ = 0;
            }
            return;
        }

        if (red_dock_return_open_stage_ == 1) {
            const float elapsed = dt_phase;
            const float vyaw = elapsed < red_dock_return_open_yaw_s_
                ? std::copysign(
                    config::s07::RED_DOCK_RETURN_OPEN_VYAW,
                    red_dock_return_open_yaw_rad_)
                : 0.0f;
            sm->robot_driver->move(0.0f, 0.0f, vyaw);

            if ((++log_tick_ % 20) == 0) {
                std::cout << "[检测台][红点开环返航回正] t=" << elapsed
                          << "s cmd_yaw=" << vyaw << std::endl;
            }

            if (elapsed >= red_dock_return_open_yaw_s_) {
                sm->robot_driver->move(0, 0, 0);
                red_dock_return_open_stage_ = 2;
                phase_start_ = now;
                log_tick_ = 0;
            }
            return;
        }

        sm->robot_driver->move(0, 0, 0);
        if (dt_phase >= config::s07::RED_DOCK_RETURN_OPEN_SETTLE) {
            startLegacyRedRoute(
                sm, now, "开环返航完成，恢复完整旧路线", false);
        }
        return;
    }

    // ===== RED_DOCK_TEST_HOLD =====
    if (phase_ == Phase::RED_DOCK_TEST_HOLD) {
        sm->robot_driver->move(0, 0, 0);
        if ((++log_tick_ % 200) == 0) {
            std::cout << "[检测台][第二阶段保持停车] "
                      << "等待人工检查足端；不会自动左转、后退或进入读牌"
                      << std::endl;
        }
        return;
    }

    if (phase_ == Phase::RED_DOCK_PHASE3_HOLD) {
        sm->robot_driver->move(0, 0, 0);
        if ((++log_tick_ % 200) == 0) {
            std::cout << "[检测台][第三阶段保持停车] "
                      << "已完成智能转向和安全后退；人工检查红点覆盖与警示牌视野"
                      << std::endl;
        }
        return;
    }

    // ===== MOVE_TO_DOT =====
    if (phase_ == Phase::MOVE_TO_DOT) {
        if (dt_phase > legacy_blind_duration_s_) {
            std::cout << "[FSM] ✅ 盲走完成 → 左转面向警示牌" << std::endl;
            phase_ = Phase::TURN_TO_SIGN; accumulated_yaw_ = 0.0f; phase_start_ = now;
            sm->robot_driver->move(0, 0, 0); return;
        }
        sm->robot_driver->move(config::s07::RED_DOT_BLIND_VX, 0, 0);
        return;
    }

    // ===== TURN_TO_SIGN =====
    if (phase_ == Phase::TURN_TO_SIGN) {
        if (red_dock_smart_route_active_) {
            const float control_dt = clampValue(
                std::chrono::duration<float>(now - red_dock_turn_last_tick_).count(),
                0.0f,
                0.10f);
            red_dock_turn_last_tick_ = now;

            float pose_x = red_dock_last_pose_x_;
            float pose_y = red_dock_last_pose_y_;
            float yaw = red_dock_last_yaw_;
            std::uint64_t sequence = 0;
            const bool pose_fresh = sm->robot_driver->getPose(
                pose_x,
                pose_y,
                yaw,
                sequence,
                config::s07::RED_DOCK_POSE_MAX_AGE);

            float yaw_error = red_dock_turn_open_remaining_rad_;
            if (pose_fresh) {
                red_dock_last_pose_x_ = pose_x;
                red_dock_last_pose_y_ = pose_y;
                red_dock_last_yaw_ = yaw;
                red_dock_last_pose_valid_ = true;
                yaw_error = wrapAngle(red_dock_sign_yaw_world_ - yaw);
                red_dock_turn_open_remaining_rad_ = yaw_error;
            } else {
                // Do not stop in competition if DDS is briefly lost.  Continue
                // the remaining measured angle open-loop at a bounded rate.
                const float consumed = config::s07::RED_DOCK_SIGN_TURN_MIN_VYAW
                    * control_dt;
                red_dock_turn_open_remaining_rad_ = std::copysign(
                    std::max(0.0f,
                             std::abs(red_dock_turn_open_remaining_rad_)
                                 - consumed),
                    red_dock_turn_open_remaining_rad_);
                yaw_error = red_dock_turn_open_remaining_rad_;
            }

            const bool turn_aligned =
                std::abs(yaw_error) <= config::s07::RED_DOCK_SIGN_TURN_TOL;
            if (turn_aligned) {
                sm->robot_driver->move(0, 0, 0);
                const bool new_pose = pose_fresh
                    && sequence != red_dock_turn_last_pose_sequence_;
                if (new_pose) {
                    red_dock_turn_last_pose_sequence_ = sequence;
                    ++red_dock_turn_settle_frames_;
                    std::cout << "[检测台][红点智能左转确认] stable="
                              << red_dock_turn_settle_frames_ << "/"
                              << config::s07::RED_DOCK_SIGN_TURN_SETTLE_FRAMES
                              << " error=" << yaw_error * 180.0f / kPi
                              << "deg" << std::endl;
                } else if (!pose_fresh) {
                    // Open-loop completion has no new DDS frames to count.
                    red_dock_turn_settle_frames_ =
                        config::s07::RED_DOCK_SIGN_TURN_SETTLE_FRAMES;
                }

                if (red_dock_turn_settle_frames_
                    >= config::s07::RED_DOCK_SIGN_TURN_SETTLE_FRAMES) {
                    const float turn_yaw = pose_fresh
                        ? yaw : red_dock_sign_yaw_world_;
                    const float dx = red_dock_world_x_ - pose_x;
                    const float dy = red_dock_world_y_ - pose_y;
                    const float c = std::cos(turn_yaw);
                    const float s = std::sin(turn_yaw);
                    const float red_forward = c * dx + s * dy;
                    const float red_left = -s * dx + c * dy;
                    // Final_V2联调：智能路线已经把红点覆盖位置调好，
                    // 左转后不再后退，避免把红点重新带到足端投影边缘。
                    // 智能流程失败时的旧版路线仍会走原BACK_AWAY降级分支。
                    red_dock_back_target_m_ = 0.0f;
                    red_dock_back_commanded_m_ = 0.0f;
                    phase_ = Phase::STOP_AND_READ;
                    phase_start_ = now;
                    log_tick_ = 0;
                    std::cout << "[检测台][红点智能左转完成] red_after_turn(F="
                              << red_forward << "m,L=" << red_left
                              << "m)；取消智能后退，直接停稳读牌";
                    if (std::abs(red_left)
                        > config::s07::RED_DOCK_BODY_LATERAL_SAFE_HALF) {
                        std::cout << " [WARN lateral footprint margin]";
                    }
                    std::cout << std::endl;
                }
                return;
            }

            red_dock_turn_settle_frames_ = 0;
            float vyaw = 0.0f;
            if (!pose_fresh) {
                // The remaining-angle estimate above is consumed at exactly
                // this rate, so a long DDS dropout cannot silently over-turn.
                vyaw = std::copysign(
                    config::s07::RED_DOCK_SIGN_TURN_MIN_VYAW, yaw_error);
            } else {
                vyaw = clampValue(
                    config::s07::RED_DOCK_SIGN_TURN_KP * yaw_error,
                    -config::s07::RED_DOCK_SIGN_TURN_MAX_VYAW,
                    config::s07::RED_DOCK_SIGN_TURN_MAX_VYAW);
                if (std::abs(vyaw)
                    < config::s07::RED_DOCK_SIGN_TURN_MIN_VYAW) {
                    vyaw = std::copysign(
                        config::s07::RED_DOCK_SIGN_TURN_MIN_VYAW, vyaw);
                }
            }
            sm->robot_driver->move(0, 0, vyaw);
            if ((++log_tick_ % 10) == 0) {
                std::cout << "[检测台][红点智能左转] error="
                          << yaw_error * 180.0f / kPi
                          << "deg cmd_yaw=" << vyaw
                          << " pose=" << (pose_fresh ? "fresh" : "open")
                          << std::endl;
            }
            return;
        }

        // Legacy fallback stays byte-for-byte equivalent in behaviour.
        float vyaw_mag = config::s07::TURN_TO_SIGN_VYAW;
        accumulated_yaw_ = dt_phase * vyaw_mag;
        if (accumulated_yaw_ >= config::s07::TURN_TO_SIGN_TARGET) {
            std::cout << "[FSM] ✅ 左转完成 → 后退拉开距离" << std::endl;
            sm->robot_driver->move(0, 0, 0); phase_ = Phase::BACK_AWAY; phase_start_ = now; return;
        }
        sm->robot_driver->move(0, 0, vyaw_mag);
        return;
    }

    // ===== BACK_AWAY =====
    if (phase_ == Phase::BACK_AWAY) {
        if (red_dock_smart_route_active_) {
            const float control_dt = clampValue(
                std::chrono::duration<float>(now - red_dock_back_last_tick_).count(),
                0.0f,
                0.10f);
            red_dock_back_last_tick_ = now;
            red_dock_back_commanded_m_ +=
                std::abs(config::s07::RED_DOCK_SIGN_BACK_VX) * control_dt;

            float pose_x = 0.0f;
            float pose_y = 0.0f;
            float yaw = red_dock_back_start_yaw_;
            std::uint64_t sequence = 0;
            const bool pose_fresh = sm->robot_driver->getPose(
                pose_x,
                pose_y,
                yaw,
                sequence,
                config::s07::RED_DOCK_POSE_MAX_AGE);
            float actual_back = red_dock_back_commanded_m_;
            if (pose_fresh) {
                const float dx = pose_x - red_dock_back_start_x_;
                const float dy = pose_y - red_dock_back_start_y_;
                actual_back = -(
                    std::cos(red_dock_back_start_yaw_) * dx
                    + std::sin(red_dock_back_start_yaw_) * dy);
                red_dock_last_pose_x_ = pose_x;
                red_dock_last_pose_y_ = pose_y;
                red_dock_last_yaw_ = yaw;
                red_dock_last_pose_valid_ = true;
            }

            const float expected_time = red_dock_back_target_m_
                / std::max(0.01f,
                           std::abs(config::s07::RED_DOCK_SIGN_BACK_VX));
            const bool back_done =
                actual_back + config::s07::RED_DOCK_SIGN_BACK_TOL
                    >= red_dock_back_target_m_
                || dt_phase >= expected_time
                    + config::s07::RED_DOCK_SIGN_BACK_EXTRA_TIMEOUT;
            if (back_done) {
                sm->robot_driver->move(0, 0, 0);
                float red_forward = 0.0f;
                float red_left = 0.0f;
                if (pose_fresh) {
                    const float rx = red_dock_world_x_ - pose_x;
                    const float ry = red_dock_world_y_ - pose_y;
                    red_forward = std::cos(yaw) * rx + std::sin(yaw) * ry;
                    red_left = -std::sin(yaw) * rx + std::cos(yaw) * ry;
                }
                std::cout << "[检测台][红点智能后退完成] target="
                          << red_dock_back_target_m_ << "m actual="
                          << actual_back << "m commanded="
                          << red_dock_back_commanded_m_
                          << "m final_red(F=" << red_forward
                          << "m,L=" << red_left << "m)"
                          << std::endl;
                phase_start_ = now;
                log_tick_ = 0;
                if (config::s07::RED_DOCK_PHASE3_TEST_HOLD) {
                    phase_ = Phase::RED_DOCK_PHASE3_HOLD;
                    std::cout << "[检测台][第三阶段停车检查] "
                              << "检查四足投影仍覆盖红点，且相机能够识别警示牌"
                              << std::endl;
                } else {
                    phase_ = Phase::STOP_AND_READ;
                }
                return;
            }

            float vyaw = 0.0f;
            if (pose_fresh) {
                vyaw = clampValue(
                    config::s07::RED_DOCK_SIGN_BACK_YAW_KP
                        * wrapAngle(red_dock_sign_yaw_world_ - yaw),
                    -config::s07::RED_DOCK_SIGN_BACK_MAX_VYAW,
                    config::s07::RED_DOCK_SIGN_BACK_MAX_VYAW);
            }
            sm->robot_driver->move(
                config::s07::RED_DOCK_SIGN_BACK_VX, 0, vyaw);
            if ((++log_tick_ % 10) == 0) {
                std::cout << "[检测台][红点智能安全后退] actual="
                          << actual_back << "/" << red_dock_back_target_m_
                          << "m cmd_yaw=" << vyaw
                          << " pose=" << (pose_fresh ? "fresh" : "open")
                          << std::endl;
            }
            return;
        }

        // Legacy fallback remains the original fixed 0.8-second backward move.
        if (dt_phase > config::s07::BACK_AWAY_DURATION) {
            std::cout << "[FSM] ✅ 后退完成 → 停稳读牌" << std::endl;
            sm->robot_driver->move(0, 0, 0); phase_ = Phase::STOP_AND_READ; phase_start_ = now; return;
        }
        sm->robot_driver->move(config::s07::BACK_AWAY_VX, 0, 0);
        return;
    }

    // ================================================================
    // 🆕 STOP_AND_READ — 停稳，发送 reset，然后进入 SIGN_READ
    // ================================================================
    if (phase_ == Phase::STOP_AND_READ) {
        sm->robot_driver->move(0, 0, 0);
        if (dt_phase < config::s07::STOP_DURATION) return;

        // 发送 reset 给 Python，清空旧历史
        send_sign_reset();
        // 记录当前 session_id 和 frame_id 作为基准
        session_floor_   = sm->vision_data.warning_sign_session_id;
        last_frame_id_   = sm->vision_data.warning_sign_frame_id;
        consecutive_count_ = 0;
        cur_sign_        = "";
        cur_action_      = "";
        attempt_         = 0;
        float yaw = 0.0f;
        uint64_t seq = 0;
        if (sm->robot_driver->getYaw(yaw, seq, 0.1f)) {
            scan_start_yaw_ = yaw;
        }

        std::cout << "[FSM] 📡 已发送reset，进入 SIGN_READ (session_floor=" << session_floor_ << ")" << std::endl;
        phase_ = Phase::SIGN_READ;
        phase_start_ = now;
        return;
    }

    // ================================================================
    // 🆕 SIGN_READ — 只采集停稳后 1.5~1.8s 的新画面
    // ================================================================
    if (phase_ == Phase::SIGN_READ) {
        sm->robot_driver->move(0, 0, 0);

        // 只接受 reset 之后的新帧
        uint64_t cur_session = sm->vision_data.warning_sign_session_id;
        uint64_t cur_frame   = sm->vision_data.warning_sign_frame_id;

        if (cur_session > static_cast<uint64_t>(session_floor_) && cur_frame != last_frame_id_) {
            last_frame_id_ = cur_frame;
            const std::string& sign = sm->vision_data.warning_sign;

            std::cout << "[FSM][SIGN_READ] session=" << cur_session << " frame=" << cur_frame
                      << " sign=" << sign << " consecutive=" << consecutive_count_
                      << " elapsed=" << dt_phase << "s" << std::endl;

            const char* action = config::s07::action_for_sign(sign);
            if (action) {
                if (sign == cur_sign_) {
                    consecutive_count_++;
                } else {
                    cur_sign_ = sign;
                    consecutive_count_ = 1;
                }
                if (dt_phase >= config::s07::SIGN_READ_MIN_DURATION &&
                    consecutive_count_ >= config::s07::SIGN_CONFIRM_FRAMES) {
                    cur_action_ = action;
                    std::cout << "[FSM] ✅ 警示牌确认: " << cur_sign_ << " → " << cur_action_ << std::endl;
                    if (attempt_ == 0) {
                        phase_ = Phase::EXECUTE_ACTION;
                        action_to_play_ = cur_action_;
                    } else {
                        // 左扫或右扫位成功：先回中再执行动作
                        phase_ = Phase::SIGN_RECENTER;
                    }
                    phase_start_ = now;
                    return;
                }
            } else {
                consecutive_count_ = 0;
            }
        }

        // 超时 → 扫描重试
        if (dt_phase >= config::s07::SIGN_READ_MAX_DURATION) {
            if (attempt_ == 0) {
                std::cout << "[FSM] ⚠️ 中心位超时 → 左扫" << std::endl;
                phase_ = Phase::SIGN_SCAN_LEFT;
            } else if (attempt_ == 1) {
                std::cout << "[FSM] ⚠️ 左扫位超时 → 右扫" << std::endl;
                phase_ = Phase::SIGN_SCAN_RIGHT;
            } else {
                std::cout << "[FSM] ❌ 三次全失败 → 回中后右转离开" << std::endl;
                phase_ = Phase::SIGN_RECENTER;
            }
            phase_start_ = now;
        }
        return;
    }

    // ================================================================
    // 🆕 SIGN_SCAN_LEFT — 原地左扫约10°
    // ================================================================
    if (phase_ == Phase::SIGN_SCAN_LEFT) {
        if (dt_phase < config::s07::SIGN_SCAN_STEP_DURATION) {
            sm->robot_driver->move(0, 0, config::s07::SIGN_SCAN_VYAW);
            return;
        }
        sm->robot_driver->move(0, 0, 0);
        send_sign_reset();
        session_floor_   = sm->vision_data.warning_sign_session_id;
        last_frame_id_   = sm->vision_data.warning_sign_frame_id;
        consecutive_count_ = 0;
        cur_sign_        = "";
        attempt_         = 1;
        std::cout << "[FSM] 🔄 左扫完成 → SIGN_READ(左)" << std::endl;
        phase_ = Phase::SIGN_READ;
        phase_start_ = now;
        return;
    }

    // ================================================================
    // 🆕 SIGN_SCAN_RIGHT — 原地右扫约10°
    // ================================================================
    if (phase_ == Phase::SIGN_SCAN_RIGHT) {
        if (dt_phase < config::s07::SIGN_SCAN_STEP_DURATION) {
            sm->robot_driver->move(0, 0, -config::s07::SIGN_SCAN_VYAW);
            return;
        }
        sm->robot_driver->move(0, 0, 0);
        send_sign_reset();
        session_floor_   = sm->vision_data.warning_sign_session_id;
        last_frame_id_   = sm->vision_data.warning_sign_frame_id;
        consecutive_count_ = 0;
        cur_sign_        = "";
        attempt_         = 2;
        std::cout << "[FSM] 🔄 右扫完成 → SIGN_READ(右)" << std::endl;
        phase_ = Phase::SIGN_READ;
        phase_start_ = now;
        return;
    }

    // ================================================================
    // 🆕 SIGN_RECENTER — 回到扫描前初始朝向
    // ================================================================
    if (phase_ == Phase::SIGN_RECENTER) {
        // 简化：原地右转回初始方向
        float current_yaw = 0.0f;
        uint64_t seq = 0;
            sm->robot_driver->getYaw(current_yaw, seq, 0.1f);
        float diff = current_yaw - scan_start_yaw_;
        // diff>0 说明转了左(正)方向，需要右转(负)回来
        if (std::abs(diff) > 0.05f) {
            float dir = (diff > 0) ? -1.0f : 1.0f;
            sm->robot_driver->move(0, 0, dir * config::s07::SIGN_SCAN_VYAW);
            return;
        }
        sm->robot_driver->move(0, 0, 0);
        if (attempt_ >= 2 && cur_action_.empty()) {
            // 三次全失败：直接右转离开
            std::cout << "[FSM] ❌ 警示牌无法识别 → 右转离开" << std::endl;
            sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_CLASSIC);
            phase_ = Phase::BUFFER_BEFORE_TURN;
        } else {
            // 左扫或右扫位成功：执行动作
            action_to_play_ = cur_action_;
            phase_ = Phase::EXECUTE_ACTION;
        }
        phase_start_ = now;
        return;
    }

    // ================================================================
    // 🆕 SIGN_HOLD_UNREADABLE — 读取失败后保持停止，直接右转离开
    // ================================================================
    if (phase_ == Phase::SIGN_HOLD_UNREADABLE) {
        sm->robot_driver->move(0, 0, 0);
        std::cout << "[FSM][ERROR] 警示牌无法识别，直接右转离开" << std::endl;
        sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_CLASSIC);
        phase_ = Phase::BUFFER_BEFORE_TURN;
        phase_start_ = now;
        return;
    }

    // ===== EXECUTE_ACTION =====
    if (phase_ == Phase::EXECUTE_ACTION) {
        std::cout << "[FSM] 🎬 执行动作: " << action_to_play_ << std::endl;
        action_mgr_->triggerAction(action_to_play_);
        phase_ = Phase::WAIT_ACTION; phase_start_ = now; return;
    }

    // ===== WAIT_ACTION =====
    if (phase_ == Phase::WAIT_ACTION) {
        sm->robot_driver->move(0, 0, 0);
        if (!action_mgr_->isDone()) {
            if (dt_phase > config::s07::ACTION_TIMEOUT) {
                std::cout << "[FSM] ⏰ 动作超时 → 停稳缓冲后右转回正" << std::endl;
                sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_CLASSIC);
                phase_ = Phase::BUFFER_BEFORE_TURN; phase_start_ = now; return;
            }
            return;
        }
        std::cout << "[FSM] ✅ 动作完成 → 停稳缓冲后右转回正" << std::endl;
        sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_CLASSIC);
        phase_ = Phase::BUFFER_BEFORE_TURN; phase_start_ = now; return;
    }

    // ===== BUFFER_BEFORE_TURN =====
    if (phase_ == Phase::BUFFER_BEFORE_TURN) {
        sm->robot_driver->move(0, 0, 0);
        if (dt_phase >= config::s07::TURN_BACK_BUFFER_DURATION) {
            sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_CLASSIC);
            phase_ = Phase::TURN_BACK; accumulated_yaw_ = 0.0f; phase_start_ = now;
        }
        return;
    }

    // ===== TURN_BACK =====
    if (phase_ == Phase::TURN_BACK) {
        float vyaw_mag = config::s07::TURN_BACK_VYAW;
        accumulated_yaw_ = dt_phase * vyaw_mag;
        if (accumulated_yaw_ >= config::s07::TURN_BACK_TARGET) {
            sm->robot_driver->move(0, 0, 0); phase_ = Phase::BUFFER_AFTER_TURN; phase_start_ = now; log_tick_ = 0; return;
        }
        sm->robot_driver->move(0, 0, -vyaw_mag);
        return;
    }

    // ===== BUFFER_AFTER_TURN =====
    if (phase_ == Phase::BUFFER_AFTER_TURN) {
        sm->robot_driver->move(0, 0, 0);
        if (dt_phase >= config::s07::AFTER_TURN_BUFFER_DURATION) {
            sm->vel_ctrl.reset(); exit_dist_ = 0.0f; last_exit_tick_ = now;
            phase_ = Phase::EXIT_TRACK; phase_start_ = now; log_tick_ = 0;
        }
        return;
    }

    // ===== EXIT_TRACK =====
    if (phase_ == Phase::EXIT_TRACK) {
        float dt = std::chrono::duration<float>(now - last_exit_tick_).count();
        last_exit_tick_ = now;
        exit_dist_ += config::s07::EXIT_TRACK_VX * dt;
        if (exit_dist_ >= config::s07::EXIT_TRACK_DIST) {
            sm->robot_driver->move(0, 0, 0);
            sm->changeState(new State08PlacePlat());
            return;
        }
        float vyaw = sm->vel_ctrl.computeYaw(line_offset);
        sm->robot_driver->move(config::s07::EXIT_TRACK_VX, 0, vyaw);
        return;
    }

    if (phase_ == Phase::FINISHED) {
        sm->robot_driver->move(0, 0, 0);
    }
}

void State07Detection::exit(StateMachine* sm) {
    if (sm->robot_driver) sm->robot_driver->move(0, 0, 0);
    action_mgr_.reset();
    std::cout << "[FSM] <<< 退出 STATE_07" << std::endl;
}

} // namespace fsm
} // namespace ruikang
