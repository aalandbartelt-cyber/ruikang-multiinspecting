// src/fsm/states/state_04_stairs.cpp
// State04: 上下台阶（ArUco 辅助定位 + 步态切换）
//
// V5.10 改动：
//   - 三段式上下台阶：直爬1s → 弧线左转90° → 直下1s
//   - 巡线离开后先巡3s再切回经典步态
//   - 进入 State04 后固定前进一段时间，再直接开始上台阶
// =====================================================
#include "fsm/states/state_04_stairs.hpp"
#include "fsm/states/state_05_grab_plat.hpp"
#include "fsm/state_machine.hpp"
#include "common/config.hpp"
#include <algorithm>
#include <iostream>
#include <cmath>

namespace {

float wrapAngle(float angle) {
    constexpr float kPi = 3.14159265f;
    constexpr float kTwoPi = 2.0f * kPi;
    while (angle > kPi) angle -= kTwoPi;
    while (angle < -kPi) angle += kTwoPi;
    return angle;
}

} // namespace

namespace ruikang {
namespace fsm {

void State04Stairs::finishHeadingAlignment(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason) {
    float yaw = 0.0f;
    std::uint64_t sequence = 0;
    stair_heading_ref_valid_ = sm->robot_driver->getYaw(
        yaw,
        sequence,
        config::s04::HEADING_YAW_MAX_AGE
    );
    if (stair_heading_ref_valid_) {
        stair_heading_ref_ = yaw;
        std::cout << "[台阶][黑线航向完成] " << reason
                  << "；锁存IMU yaw_ref=" << stair_heading_ref_ << "rad"
                  << std::endl;
    } else {
        std::cout << "[台阶][黑线航向降级] " << reason
                  << "；IMU暂不可用，保持原流程继续" << std::endl;
    }

    sm->robot_driver->move(0, 0, 0);
    phase_ = Phase::APPROACH_FORWARD;
    phase_start_ = now;
    log_tick_ = 0;
}

float State04Stairs::computeHeadingHold(
        StateMachine* sm,
        float kp,
        float max_vyaw,
        float deadband) {
    last_heading_hold_error_ = 0.0f;
    if (!stair_heading_ref_valid_) return 0.0f;

    float current_yaw = 0.0f;
    std::uint64_t sequence = 0;
    if (!sm->robot_driver->getYaw(
            current_yaw,
            sequence,
            config::s04::HEADING_YAW_MAX_AGE)) {
        return 0.0f;
    }

    last_heading_hold_error_ = wrapAngle(stair_heading_ref_ - current_yaw);
    if (std::fabs(last_heading_hold_error_) <= deadband) return 0.0f;
    return std::clamp(
        kp * last_heading_hold_error_,
        -max_vyaw,
        max_vyaw
    );
}

void State04Stairs::enter(StateMachine* sm) {
    sendGo2TagMode("mixed");  // 确保 ArUco 检测开启（防 State05 round_only 污染）

    std::cout << "\n[FSM] >>> 进入 STATE_04: 台阶区" << std::endl;
    std::cout << "[FSM] 流程: ";
    if (config::s04::LINE_HEADING_ALIGN_ENABLED) {
        std::cout << "黑线只对航向(最多"
                  << config::s04::LINE_HEADING_TIMEOUT << "s) → ";
    } else {
        std::cout << "黑线航向仅预览(不控制) → ";
    }
    std::cout << "固定前进" << config::s04::APPROACH_FORWARD_TIME
              << "s → 直爬" << config::s04::CLIMB_UP_DURATION
              << "s → 弧线" << (config::s04::CLIMB_ARC_TARGET * 180.0f / 3.14159f)
              << "° → 直下" << config::s04::CLIMB_DOWN_DURATION
              << "s → EXIT(巡" << config::s04::GAIT_SWITCH_DELAY << "s后切步态)" << std::endl;

    phase_            = config::s04::LINE_HEADING_ALIGN_ENABLED
        ? Phase::ALIGN_LINE_HEADING
        : Phase::APPROACH_FORWARD;
    heading_align_step_ = HeadingAlignStep::MEASURE;
    last_line_heading_frame_id_ = -1;
    heading_stable_frames_ = 0;
    heading_invalid_frames_ = 0;
    heading_pulse_count_ = 0;
    heading_pulse_direction_ = 0.0f;
    stair_heading_ref_valid_ = false;
    stair_heading_ref_ = 0.0f;
    last_heading_hold_error_ = 0.0f;
    accumulated_yaw_  = 0.0f;
    gait_switched_    = false;
    exit_sub_phase_   = 0;
    log_tick_         = 0;
    phase_start_      = std::chrono::steady_clock::now();
    state_enter_time_ = phase_start_;
    heading_step_start_ = phase_start_;
}

void State04Stairs::execute(StateMachine* sm) {
    if (!sm->robot_driver) return;

    auto now = std::chrono::steady_clock::now();

    // ===== 全局超时检查 =====
    float total_elapsed = std::chrono::duration<float>(now - state_enter_time_).count();
    if (total_elapsed > config::s04::TOTAL_TIMEOUT) {
        std::cout << "[FSM] ⏰ State04 全局超时 (" << total_elapsed
                  << "s)！强制退出" << std::endl;
        sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_CLASSIC);
        sm->robot_driver->move(0, 0, 0);
        sm->changeState(new State05GrabPlat());
        return;
    }

    float dt_phase      = std::chrono::duration<float>(now - phase_start_).count();
    float line_offset   = sm->vision_data.line_offset;
    bool  aruco_detected = sm->vision_data.aruco_detected;
    float aruco_cy      = sm->vision_data.aruco_center_y;

    // ================================================================
    // 阶段 0：只根据鸟瞰黑线方向原地对正。绝不使用line_offset或vy。
    // 视觉失效、脉冲用尽或超时均直接降级进入原有2.4s前进，避免卡住。
    // ================================================================
    if (phase_ == Phase::ALIGN_LINE_HEADING) {
        if (dt_phase >= config::s04::LINE_HEADING_TIMEOUT) {
            finishHeadingAlignment(sm, now, "达到2s上限，按当前姿态继续");
            return;
        }

        const float step_elapsed = std::chrono::duration<float>(
            now - heading_step_start_).count();
        if (heading_align_step_ == HeadingAlignStep::PULSE) {
            if (step_elapsed < config::s04::LINE_HEADING_PULSE_TIME) {
                sm->robot_driver->move(
                    0,
                    0,
                    heading_pulse_direction_
                        * config::s04::LINE_HEADING_PULSE_VYAW
                );
            } else {
                sm->robot_driver->move(0, 0, 0);
                heading_align_step_ = HeadingAlignStep::SETTLE;
                heading_step_start_ = now;
            }
            return;
        }

        if (heading_align_step_ == HeadingAlignStep::SETTLE) {
            sm->robot_driver->move(0, 0, 0);
            if (step_elapsed >= config::s04::LINE_HEADING_SETTLE_TIME) {
                heading_align_step_ = HeadingAlignStep::MEASURE;
                heading_step_start_ = now;
            }
            return;
        }

        sm->robot_driver->move(0, 0, 0);
        const bool new_heading_frame =
            sm->vision_data.line_heading_frame_id >= 0
            && sm->vision_data.line_heading_frame_id
                != last_line_heading_frame_id_;
        if (!new_heading_frame) return;

        last_line_heading_frame_id_ =
            sm->vision_data.line_heading_frame_id;
        const bool heading_valid =
            sm->vision_data.line_heading_valid
            && sm->vision_data.line_heading_confidence
                >= config::s04::LINE_HEADING_MIN_CONFIDENCE;
        if (!heading_valid) {
            heading_stable_frames_ = 0;
            ++heading_invalid_frames_;
            if (heading_invalid_frames_ == 1
                    || heading_invalid_frames_ % 10 == 0) {
                std::cout << "[台阶][黑线航向测量] 无效帧 frame="
                          << sm->vision_data.line_heading_frame_id
                          << " conf="
                          << sm->vision_data.line_heading_confidence
                          << "，继续限时等待" << std::endl;
            }
            return;
        }

        heading_invalid_frames_ = 0;
        const float heading_error_deg =
            sm->vision_data.line_heading_error_deg;
        if (std::fabs(heading_error_deg)
                <= config::s04::LINE_HEADING_TOLERANCE_DEG) {
            ++heading_stable_frames_;
            std::cout << "[台阶][黑线航向测量] error="
                      << heading_error_deg << "° conf="
                      << sm->vision_data.line_heading_confidence
                      << " stable=" << heading_stable_frames_ << "/"
                      << config::s04::LINE_HEADING_STABLE_FRAMES
                      << std::endl;
            if (heading_stable_frames_
                    >= config::s04::LINE_HEADING_STABLE_FRAMES) {
                finishHeadingAlignment(sm, now, "方向误差连续稳定");
            }
            return;
        }

        heading_stable_frames_ = 0;
        if (heading_pulse_count_
                >= config::s04::LINE_HEADING_MAX_PULSES) {
            finishHeadingAlignment(sm, now, "短脉冲达到安全上限");
            return;
        }

        heading_pulse_direction_ = heading_error_deg > 0.0f
            ? config::s04::LINE_HEADING_YAW_SIGN
            : -config::s04::LINE_HEADING_YAW_SIGN;
        ++heading_pulse_count_;
        heading_align_step_ = HeadingAlignStep::PULSE;
        heading_step_start_ = now;
        std::cout << "[台阶][黑线航向脉冲] error="
                  << heading_error_deg << "° conf="
                  << sm->vision_data.line_heading_confidence
                  << " cmd_yaw="
                  << heading_pulse_direction_
                        * config::s04::LINE_HEADING_PULSE_VYAW
                  << " pulse=" << heading_pulse_count_ << "/"
                  << config::s04::LINE_HEADING_MAX_PULSES
                  << std::endl;
        return;
    }

    // ================================================================
    // 阶段 1：APPROACH — 旧 ArUco 靠近逻辑保留作备用；当前 enter() 直接进入 APPROACH_FORWARD
    // ================================================================
    if (phase_ == Phase::APPROACH) {
        if (aruco_detected && aruco_cy > config::s04::ARUCO_NEAR_Y_THRESHOLD) {
            std::cout << "[FSM] 🎯 ArUco已靠近 (cy=" << aruco_cy
                      << " > " << config::s04::ARUCO_NEAR_Y_THRESHOLD
                      << ") → 直走 " << config::s04::APPROACH_FORWARD_TIME << "s 再爬" << std::endl;
            sm->robot_driver->move(0, 0, 0);
            phase_       = Phase::APPROACH_FORWARD;   // 先直走一段再爬，不做 ArUco 对齐
            phase_start_ = now;
            return;
        }

        float vyaw = sm->vel_ctrl.computeYaw(line_offset);
        sm->robot_driver->move(config::s04::APPROACH_VX, 0, vyaw);

        if (++log_tick_ % 50 == 0) {
            std::cout << "[台阶][APPROACH] offset=" << line_offset
                      << " aruco=" << (aruco_detected ? "YES" : "no");
            if (aruco_detected)
                std::cout << " cy=" << aruco_cy << "/" << config::s04::ARUCO_NEAR_Y_THRESHOLD;
            std::cout << std::endl;
        }
        return;
    }

    // ================================================================
    // 阶段 1.5：APPROACH_FORWARD — 不依赖 ArUco，直走一段固定时间再爬
    // ================================================================
    if (phase_ == Phase::APPROACH_FORWARD) {
        float fwd_t = config::s04::APPROACH_FORWARD_TIME;
        float buf_t = config::s04::APPROACH_FORWARD_BUFFER;
        // 直走 fwd_t 秒 → 原地缓冲 buf_t 秒（稳住姿态）→ 直接爬台阶
        if (dt_phase > fwd_t + buf_t) {
            std::cout << "[FSM] ✅ 前进+缓冲完成 (" << dt_phase << "s) → 直爬 "
                      << config::s04::CLIMB_UP_DURATION << "s" << std::endl;
            sm->robot_driver->move(0, 0, 0);
            phase_       = Phase::CLIMB_UP;
            phase_start_ = now;
            return;
        }

        if (dt_phase <= fwd_t) {
            const float hold_vyaw = computeHeadingHold(
                sm,
                config::s04::APPROACH_HEADING_KP,
                config::s04::APPROACH_HEADING_MAX_VYAW,
                config::s04::APPROACH_HEADING_DEADBAND
            );
            sm->robot_driver->move(
                config::s04::APPROACH_VX,
                0,
                hold_vyaw
            );
            if (++log_tick_ % 20 == 0) {
                std::cout << "[台阶][APPROACH_FWD] " << dt_phase << "s / "
                          << fwd_t << "s IMU航向保持 error="
                          << last_heading_hold_error_ * 180.0f / 3.14159265f
                          << "° cmd_yaw=" << hold_vyaw << std::endl;
            }
        } else {
            sm->robot_driver->move(0, 0, 0);  // 原地缓冲，稳住再爬
            if (++log_tick_ % 20 == 0) {
                std::cout << "[台阶][BUFFER] 原地缓冲 " << (dt_phase - fwd_t) << "s / "
                          << buf_t << "s" << std::endl;
            }
        }
        return;
    }

    // ================================================================
    // 阶段 2：ALIGN_ARUCO — 对齐台阶中心
    // ================================================================
    if (phase_ == Phase::ALIGN_ARUCO) {
        float cx      = sm->vision_data.aruco_center_x;
        float error_x = cx - config::s04::IMAGE_CENTER_X;

        if (dt_phase > config::s04::ALIGN_TIMEOUT) {
            std::cout << "[FSM] ⏰ 对齐超时 (" << dt_phase << "s)，直接爬台阶" << std::endl;
            phase_            = Phase::CLIMB_UP;
            phase_start_      = now;
            sm->robot_driver->move(0, 0, 0);
            return;
        }

        if (cx < 0) {
            sm->robot_driver->move(0, 0, 0);
        } else if (std::abs(error_x) < config::s04::ALIGN_CENTER_TOL_PX) {
            std::cout << "[FSM] ✅ ArUco 对齐完成 (cx=" << cx
                      << " error=" << error_x << "px) → 直爬" << config::s04::CLIMB_UP_DURATION << "s" << std::endl;
            sm->robot_driver->move(0, 0, 0);
            phase_       = Phase::CLIMB_UP;
            phase_start_ = now;
            return;
        } else {
            float vyaw = (error_x > 0) ? -config::s04::ALIGN_VYAW
                                       : +config::s04::ALIGN_VYAW;
            sm->robot_driver->move(0, 0, vyaw);
        }

        if (++log_tick_ % 30 == 0) {
            std::cout << "[台阶][ALIGN] cx=" << cx << " error=" << error_x
                      << "px  dt=" << dt_phase << "s" << std::endl;
        }
        return;
    }

    // ================================================================
    // 阶段 3：CLIMB_UP — 直爬上台阶
    // ================================================================
    if (phase_ == Phase::CLIMB_UP) {
        if (dt_phase > config::s04::CLIMB_UP_DURATION) {
            std::cout << "[FSM] ✅ 直爬完成 (" << dt_phase << "s) → 弧线左转"
                      << (config::s04::CLIMB_ARC_TARGET * 180.0f / 3.14159f) << "°" << std::endl;
            phase_            = Phase::CLIMB_ARC;
            accumulated_yaw_  = 0.0f;
            phase_start_      = now;
            sm->robot_driver->move(0, 0, 0);
            return;
        }

        const float hold_vyaw = computeHeadingHold(
            sm,
            config::s04::CLIMB_HEADING_KP,
            config::s04::CLIMB_HEADING_MAX_VYAW,
            config::s04::CLIMB_HEADING_DEADBAND
        );
        sm->robot_driver->move(
            config::s04::CLIMB_UP_VX,
            0,
            hold_vyaw
        );

        if (++log_tick_ % 20 == 0) {
            std::cout << "[台阶][CLIMB_UP] " << dt_phase << "s / "
                      << config::s04::CLIMB_UP_DURATION
                      << "s hold_error="
                      << last_heading_hold_error_ * 180.0f / 3.14159265f
                      << "° cmd_yaw=" << hold_vyaw << std::endl;
        }
        return;
    }

    // ================================================================
    // 阶段 4：CLIMB_ARC — 弧线前进 + 左转 90°
    // ================================================================
    if (phase_ == Phase::CLIMB_ARC) {
        accumulated_yaw_ = dt_phase * config::s04::CLIMB_ARC_VYAW;

        if (accumulated_yaw_ >= config::s04::CLIMB_ARC_TARGET) {
            std::cout << "[FSM] ✅ 弧线完成 ("
                      << (accumulated_yaw_ * 180.0f / 3.14159f) << "°) → 直下"
                      << config::s04::CLIMB_DOWN_DURATION << "s" << std::endl;
            phase_       = Phase::CLIMB_DOWN;
            phase_start_ = now;
            sm->robot_driver->move(0, 0, 0);
            return;
        }

        sm->robot_driver->move(config::s04::CLIMB_ARC_VX, 0, config::s04::CLIMB_ARC_VYAW);

        if (++log_tick_ % 15 == 0) {
            std::cout << "[台阶][CLIMB_ARC] "
                      << (accumulated_yaw_ * 180.0f / 3.14159f) << "° / "
                      << (config::s04::CLIMB_ARC_TARGET * 180.0f / 3.14159f) << "°" << std::endl;
        }
        return;
    }

    // ================================================================
    // 阶段 5：CLIMB_DOWN — 直下台阶
    // ================================================================
    if (phase_ == Phase::CLIMB_DOWN) {
        if (dt_phase > config::s04::CLIMB_DOWN_DURATION) {
            std::cout << "[FSM] ✅ 直下完成 → 灵动巡线" << config::s04::GAIT_SWITCH_DELAY
                      << "s后切经典 → 累计偏航" << (config::s04::EXIT_CURVE_TARGET_YAW * 180.0f / 3.14159f) << "°" << std::endl;
            phase_       = Phase::EXIT_FOLLOW;
            phase_start_ = now;
            gait_switched_ = false;
            exit_sub_phase_ = 0;
            exit_accumulated_yaw_ = 0.0f;
            last_exit_tick_ = now;
            sm->robot_driver->move(0, 0, 0);
            return;
        }

        sm->robot_driver->move(config::s04::CLIMB_DOWN_VX, 0, 0);

        if (++log_tick_ % 20 == 0) {
            std::cout << "[台阶][CLIMB_DOWN] " << dt_phase << "s / "
                      << config::s04::CLIMB_DOWN_DURATION << "s" << std::endl;
        }
        return;
    }

    // ================================================================
    // 阶段 6：EXIT_FOLLOW — 灵动巡线1s → 经典步态累计偏航过两个90°弯 → State05
    // ================================================================
    if (phase_ == Phase::EXIT_FOLLOW) {
        // 巡线满 GAIT_SWITCH_DELAY 秒后切回经典步态
        if (!gait_switched_ && dt_phase > config::s04::GAIT_SWITCH_DELAY) {
            std::cout << "[FSM] 🦿 巡线" << config::s04::GAIT_SWITCH_DELAY << "s → 步态恢复: 灵动 → 经典" << std::endl;
            sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_CLASSIC);
            gait_switched_ = true;
        }

        // 子阶段 0：灵动步态巡线，等待切步态
        if (exit_sub_phase_ == 0) {
            if (gait_switched_) {
                std::cout << "[FSM] 🦿 步态已切换 → 经典步态累计偏航过两个90°弯" << std::endl;
                exit_sub_phase_ = 1;
                phase_start_ = now;
                exit_accumulated_yaw_ = 0.0f;
                last_exit_tick_ = now;
                return;
            }
            float vyaw = sm->vel_ctrl.computeYaw(line_offset);
            sm->robot_driver->move(config::s04::EXIT_FOLLOW_VX, 0, vyaw);
            if (++log_tick_ % 30 == 0) {
                std::cout << "[台阶][EXIT0] 灵动巡线 " << dt_phase << "s / "
                          << config::s04::GAIT_SWITCH_DELAY << "s"
                          << " offset=" << line_offset << std::endl;
            }
        }
        // 子阶段 1：经典步态巡线 + 净偏航累加 → 过完两个90°弯 → State05
        // 用净偏航(左−右)：巡线小修正左右相抵，只有持续同向转弯才累加
        else if (exit_sub_phase_ == 1) {
            float vyaw = sm->vel_ctrl.computeYaw(line_offset);
            float dt = std::chrono::duration<float>(now - last_exit_tick_).count();
            last_exit_tick_ = now;

            exit_accumulated_yaw_ += vyaw * dt;  // 左转(vyaw>0)加、右转(vyaw<0)减

            if (exit_accumulated_yaw_ >= config::s04::EXIT_CURVE_TARGET_YAW) {
                std::cout << "[FSM] 🎉 净偏航 " << (exit_accumulated_yaw_ * 180.0f / 3.14159f)
                          << "° (目标 " << (config::s04::EXIT_CURVE_TARGET_YAW * 180.0f / 3.14159f)
                          << "°) → State05 抓取平台" << std::endl;
                sm->robot_driver->move(0, 0, 0);
                sm->changeState(new State05GrabPlat());
                return;
            }

            sm->robot_driver->move(config::s04::EXIT_FOLLOW_VX, 0, vyaw);

            if (++log_tick_ % 20 == 0) {
                std::cout << "[台阶][EXIT1] 净偏航 " << (exit_accumulated_yaw_ * 180.0f / 3.14159f)
                          << "° / " << (config::s04::EXIT_CURVE_TARGET_YAW * 180.0f / 3.14159f)
                          << "° dt=" << dt << " vyaw=" << vyaw << std::endl;
            }
        }
        return;
    }

    if (phase_ == Phase::FINISHED) {
        sm->robot_driver->move(0, 0, 0);
    }
}

void State04Stairs::exit(StateMachine* sm) {
    if (sm->robot_driver) {
        sm->robot_driver->move(0, 0, 0);
        sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_CLASSIC);
    }
    std::cout << "[FSM] <<< 退出 STATE_04" << std::endl;
}

} // namespace fsm
} // namespace ruikang
