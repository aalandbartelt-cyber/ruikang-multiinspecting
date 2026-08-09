// src/fsm/states/state_02_start_obs.cpp
// State02（尝试1）：全程纯直线盲走 + 里程触发跨栏 + 跳后直线
//
// 时间线：
//   1) enter           初始化里程累加器
//   2) 阶段A：纯直线  → traveled_dist_ ≥ D_JUMP_TRIGGER 触发跳跃
//   3) 阶段B：非阻塞跳跃 → tick 计数刹车→jumpObstacle→落地恢复（全程心跳防电机超时）
//   4) 阶段C：直线直走 → 切步态 → 切入 State03
//
// ★ 全程无巡线: vy=0, vyaw=0, 不读 offset, 不调 PID
//
#include "fsm/states/state_02_start_obs.hpp"
#include "fsm/states/state_03_avoidance.hpp"
#include "fsm/state_machine.hpp"
#include "common/config.hpp"
#include <algorithm>
#include <iostream>
#include <cmath>
#include <unistd.h>

namespace ruikang {
namespace fsm {

// =====================================================
// enter
// =====================================================
void State02StartObs::enter(StateMachine* sm) {
    std::cout << "\n[FSM] >>> 进入 STATE_02: 全程纯直线盲走（尝试1）" << std::endl;
    std::cout << "[FSM] 直走速度: " << config::s02::STRAIGHT_VX << " m/s" << std::endl;
    std::cout << "[FSM] D_JUMP_TRIGGER = "
              << config::s02::D_JUMP_TRIGGER << " m" << std::endl;

    // 重置所有状态
    is_jumping_              = false;
    post_jump_following_     = false;
    jump_sub_ticks_          = 0;
    current_vx_              = config::s02::STRAIGHT_VX;
    accel_ignore_ticks_      = config::s02::ACCEL_IGNORE_TICKS;
    traveled_dist_           = 0.0f;
    commanded_dist_          = 0.0f;
    post_jump_total_ticks_   = 0;
    log_tick_                = 0;
    state_enter_time_        = std::chrono::steady_clock::now();
    last_tick_               = state_enter_time_;
    odom_ready_              = false;
    odom_fallback_active_    = false;
    odom_last_x_             = 0.0f;
    odom_last_y_             = 0.0f;
    odom_heading_ref_        = 0.0f;
    odom_last_sequence_      = 0;
    odom_last_fresh_time_    = state_enter_time_;

    // State01 has already allowed time for DDS initialization.  Capture the
    // real odometry origin before the first forward command whenever possible.
    if (sm->robot_driver) {
        float pose_yaw = 0.0f;
        odom_ready_ = sm->robot_driver->getPose(
            odom_last_x_, odom_last_y_, pose_yaw, odom_last_sequence_,
            config::s02::ODOM_MAX_AGE
        );
        if (odom_ready_) {
            odom_heading_ref_ = pose_yaw;
            odom_last_fresh_time_ = state_enter_time_;
            std::cout << "[State02][ODOM_ARMED] origin=("
                      << odom_last_x_ << "," << odom_last_y_
                      << ") yaw=" << odom_heading_ref_ << "rad" << std::endl;
        } else {
            std::cout << "[State02][ODOM_WAIT] no fresh pose at entry; "
                         "jump trigger is not armed yet" << std::endl;
        }
    }

    cruise_mode_ = (accel_ignore_ticks_ == 0);

    if (cruise_mode_) {
        std::cout << "[FSM] ⚡ 跳过加速段，立即开始累计里程" << std::endl;
    } else {
        std::cout << "[FSM] ⏳ 加速段忽略 "
                  << accel_ignore_ticks_ << " ticks" << std::endl;
    }
}

// =====================================================
// execute
// =====================================================
void State02StartObs::execute(StateMachine* sm) {
    // ============================================================
    // 阶段 B：非阻塞跳跃流程（tick 计数，每 tick 保持心跳防电机超时断开）
    // ============================================================
    if (is_jumping_) {
        jump_sub_ticks_++;

        const int BRAKE_TICKS   = static_cast<int>(config::s02::BRAKE_BEFORE_JUMP  * 100.0f);
        const int LANDING_TICKS = static_cast<int>(config::s02::RECOVER_AFTER_JUMP * 100.0f);

        // B.1 刹车：持续发零速保持心跳
        if (jump_sub_ticks_ <= BRAKE_TICKS) {
            if (sm->robot_driver) sm->robot_driver->move(0.0f, 0.0f, 0.0f);
            if (config::debug::VERBOSE_LOG && jump_sub_ticks_ % 50 == 0) {
                std::cout << "[刹车] " << jump_sub_ticks_ * 10 << "ms / "
                          << BRAKE_TICKS * 10 << "ms" << std::endl;
            }
        }
        // B.2 起跳：只触发一次
        else if (jump_sub_ticks_ == BRAKE_TICKS + 1) {
            std::cout << "[FSM] 🐕 ACTION: JUMP!" << std::endl;
            if (sm->robot_driver) {
                sm->robot_driver->move(0.0f, 0.0f, 0.0f);
                usleep(50000);  // 50ms 姿态复位
                sm->robot_driver->jumpObstacle();
            }
        }
        // B.3 落地恢复：持续发零速保持心跳
        else if (jump_sub_ticks_ <= BRAKE_TICKS + 1 + LANDING_TICKS) {
            if (sm->robot_driver) sm->robot_driver->move(0.0f, 0.0f, 0.0f);
            int land_ticks = jump_sub_ticks_ - (BRAKE_TICKS + 1);
            if (config::debug::VERBOSE_LOG && land_ticks % 50 == 0) {
                std::cout << "[落地恢复] " << land_ticks * 10 << "ms / "
                          << LANDING_TICKS * 10 << "ms" << std::endl;
            }
        }
        // B.4 完成 → 切经典步态 → 进入 Phase C
        else {
            std::cout << "[FSM] ✅ 跨栏完成，切经典步态，跳后直走（"
                      << config::s02::POST_JUMP_STRAIGHT_TICKS * 10 << "ms）..." << std::endl;
            sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_CLASSIC);
            post_jump_following_   = true;
            is_jumping_            = false;
            post_jump_total_ticks_ = 0;
            log_tick_              = 0;
        }
        return;
    }

    // ============================================================
    // 阶段 C：跳跃完成后，纯直线直走 → 切步态进 State03
    // ============================================================
    if (post_jump_following_) {
        post_jump_total_ticks_++;

        const int STRAIGHT_TICKS = config::s02::POST_JUMP_STRAIGHT_TICKS;
        const int STOP_TICKS     = config::s02::POST_JUMP_STOP_TICKS;
        const int SHIFT_TICKS    = config::s02::POST_JUMP_SHIFT_TICKS;
        const int BRAKE_TICKS    = config::s02::POST_JUMP_BRAKE_TICKS;

        // C.1 纯直线直走
        if (post_jump_total_ticks_ <= STRAIGHT_TICKS) {
            if (sm->robot_driver) {
                sm->robot_driver->move(config::s02::POST_JUMP_STRAIGHT_VX, 0.0f, 0.0f);
            }

            if (config::debug::VERBOSE_LOG && (++log_tick_ % 50 == 0)) {
                std::cout << "[跳后直走] total="
                          << post_jump_total_ticks_ * 10 << "ms / "
                          << STRAIGHT_TICKS * 10 << "ms"
                          << " vx=" << config::s02::POST_JUMP_STRAIGHT_VX
                          << std::endl;
            }
        }
        // C.2 先刹停（如果 STOP_TICKS > 0）
        else if (STOP_TICKS > 0 && post_jump_total_ticks_ <= STRAIGHT_TICKS + STOP_TICKS) {
            if (post_jump_total_ticks_ == STRAIGHT_TICKS + 1) {
                std::cout << "[FSM] 🛑 直走完成，刹停 "
                          << STOP_TICKS * 10 << "ms ..." << std::endl;
            }
            if (sm->robot_driver) {
                sm->robot_driver->move(0.0f, 0.0f, 0.0f);
            }
        }
        // C.3 往右侧移（如果 SHIFT_TICKS > 0）
        else if (SHIFT_TICKS > 0 && post_jump_total_ticks_ <= STRAIGHT_TICKS + STOP_TICKS + SHIFT_TICKS) {
            if (post_jump_total_ticks_ == STRAIGHT_TICKS + STOP_TICKS + 1) {
                std::cout << "[FSM] ➡️ 开始右移 "
                          << SHIFT_TICKS * 10 << "ms"
                          << " (vy=" << config::s02::POST_JUMP_SHIFT_VY << ")" << std::endl;
            }
            if (sm->robot_driver) {
                sm->robot_driver->move(0.0f, config::s02::POST_JUMP_SHIFT_VY, 0.0f);
            }
        }
        // C.4 刹稳（如果 BRAKE_TICKS > 0）
        else if (BRAKE_TICKS > 0 && post_jump_total_ticks_ <= STRAIGHT_TICKS + STOP_TICKS + SHIFT_TICKS + BRAKE_TICKS) {
            if (post_jump_total_ticks_ == STRAIGHT_TICKS + STOP_TICKS + SHIFT_TICKS + 1) {
                std::cout << "[FSM] ⏸️ 侧移完成，刹稳 "
                          << BRAKE_TICKS * 10 << "ms ..." << std::endl;
            }
            if (sm->robot_driver) {
                sm->robot_driver->move(0.0f, 0.0f, 0.0f);
            }
        }
        // C.5 切步态 → 进 State03（★实验：避障区改用经典步态走 S 弯）
        else {
            std::cout << "[FSM] ✅ 跳后直走完成，切【经典步态】，切入 STATE_03（S弯实验）" << std::endl;
            sm->robot_driver->move(0, 0, 0);
            sm->robot_driver->setGait(ruikang::control::GaitType::GAIT_CLASSIC);
            sm->changeState(new State03Avoidance());
            return;
        }
        return;
    }

    // ============================================================
    // 阶段 A：纯直线盲走 + 里程累加
    // ============================================================
    auto now = std::chrono::steady_clock::now();

    // ----- A.1 加速段倒计时（如果有） -----
    if (accel_ignore_ticks_ > 0) {
        accel_ignore_ticks_--;
        if (accel_ignore_ticks_ == 0) {
            cruise_mode_   = true;
            last_tick_     = now;
            traveled_dist_ = 0.0f;
            commanded_dist_ = 0.0f;
            std::cout << "[FSM] ✅ 加速段结束，里程累计开始..." << std::endl;
        }
    }
    // ----- A.2 累计里程 + 检查触发 -----
    else if (cruise_mode_) {
        float dt = std::chrono::duration<float>(now - last_tick_).count();
        last_tick_ = now;
        // ★ 脱机/卡顿防误触发：主循环约 100Hz，正常 dt≈0.01s。
        //   拔网线、SSH 断开、调度抖动可能让某个 tick 的 dt 暴涨到几秒，
        //   使 traveled_dist_ 一次性冲过 D_JUMP_TRIGGER → 狗"一启动就跳"。
        //   卡顿期间狗其实没收到新速度指令、基本没前进，所以异常 dt 直接丢弃(置0)。
        if (dt > 0.05f) {
            std::cout << "[FSM][State02] ⚠️ dt 异常=" << dt
                      << "s，丢弃本 tick 里程(防误触发跳跃)" << std::endl;
            dt = 0.0f;
        }
        commanded_dist_ += current_vx_ * dt;

        // Use physical displacement, not merely commanded vx*time.  If the
        // walking command is delayed during startup, actual distance remains
        // zero and the jump cannot be armed prematurely.
        if (!odom_fallback_active_ && sm->robot_driver) {
            float pose_x = 0.0f;
            float pose_y = 0.0f;
            float pose_yaw = 0.0f;
            std::uint64_t pose_sequence = 0;
            const bool pose_fresh = sm->robot_driver->getPose(
                pose_x, pose_y, pose_yaw, pose_sequence,
                config::s02::ODOM_MAX_AGE
            );

            if (pose_fresh && !odom_ready_) {
                odom_ready_ = true;
                odom_last_x_ = pose_x;
                odom_last_y_ = pose_y;
                odom_heading_ref_ = pose_yaw;
                odom_last_sequence_ = pose_sequence;
                odom_last_fresh_time_ = now;
                traveled_dist_ = 0.0f;
                std::cout << "[State02][ODOM_ARMED] delayed origin=("
                          << pose_x << "," << pose_y << ") yaw="
                          << pose_yaw << "rad" << std::endl;
            } else if (pose_fresh && odom_ready_
                       && pose_sequence != odom_last_sequence_) {
                odom_last_fresh_time_ = now;
                const float dx = pose_x - odom_last_x_;
                const float dy = pose_y - odom_last_y_;
                const float step = std::hypot(dx, dy);
                if (step <= config::s02::ODOM_MAX_STEP_PER_SAMPLE) {
                    const float forward_step =
                        std::cos(odom_heading_ref_) * dx
                        + std::sin(odom_heading_ref_) * dy;
                    traveled_dist_ += std::max(0.0f, forward_step);
                } else {
                    std::cout << "[State02][ODOM_REJECT] discontinuity="
                              << step << "m; sample not counted" << std::endl;
                }
                odom_last_x_ = pose_x;
                odom_last_y_ = pose_y;
                odom_last_sequence_ = pose_sequence;
            }

            const float wait_s = std::chrono::duration<float>(
                now - state_enter_time_
            ).count();
            if (!odom_ready_
                && wait_s >= config::s02::ODOM_ACQUIRE_TIMEOUT) {
                // Keep the established course alive if SportModeState is truly
                // unavailable.  The explicit log makes this degraded mode
                // distinguishable from an odometry-triggered jump.
                odom_fallback_active_ = true;
                traveled_dist_ = commanded_dist_;
                std::cout << "[State02][ODOM_FALLBACK] no fresh pose for "
                          << wait_s << "s; use commanded distance="
                          << commanded_dist_ << "m" << std::endl;
            } else if (odom_ready_ && !pose_fresh) {
                const float loss_s = std::chrono::duration<float>(
                    now - odom_last_fresh_time_
                ).count();
                if (loss_s >= config::s02::ODOM_LOSS_TIMEOUT) {
                    odom_fallback_active_ = true;
                    traveled_dist_ = commanded_dist_;
                    std::cout << "[State02][ODOM_FALLBACK] pose lost for "
                              << loss_s << "s; use commanded distance="
                              << commanded_dist_ << "m" << std::endl;
                }
            }
        } else if (odom_fallback_active_) {
            traveled_dist_ = commanded_dist_;
        }

        // ★ 触发跳跃 ★
        if (traveled_dist_ >= config::s02::D_JUMP_TRIGGER) {
            std::cout << "\n[FSM] 🎯 达到触发距离！traveled = "
                      << traveled_dist_ << "m source="
                      << (odom_fallback_active_ ? "command_fallback"
                                                : "odometry")
                      << std::endl;

            if (config::debug::DRY_RUN_NO_JUMP) {
                std::cout << "[FSM] 🧪 DRY_RUN：仅刹车不跳跃" << std::endl;
                if (sm->robot_driver) sm->robot_driver->move(0, 0, 0);
                sleep(5);
                return;
            }

            if (sm->robot_driver) {
                std::cout << "[FSM] 🛑 刹车 "
                          << config::s02::BRAKE_BEFORE_JUMP << "s（心跳保持）..." << std::endl;
                is_jumping_      = true;
                jump_sub_ticks_  = 0;
                return;
            }
        }
    }

    // ----- A.3 纯直线前进（不巡线！vy=0, vyaw=0） -----
    if (sm->robot_driver) {
        sm->robot_driver->move(current_vx_, 0.0f, 0.0f);
    }

    // ----- A.4 调试打印 -----
    if (config::debug::VERBOSE_LOG && (++log_tick_ % 50 == 0)) {
        std::string phase = cruise_mode_ ? "[直走]" : "[加速]";
        std::cout << phase
                  << " traveled=" << traveled_dist_ << "m"
                  << " commanded=" << commanded_dist_ << "m"
                  << " source="
                  << (odom_fallback_active_ ? "command_fallback"
                                            : (odom_ready_ ? "odometry"
                                                           : "waiting_odom"))
                  << " vx=" << current_vx_
                  << " (target=" << config::s02::D_JUMP_TRIGGER << "m)"
                  << std::endl;
    }
}

// =====================================================
// exit
// =====================================================
void State02StartObs::exit(StateMachine* sm) {
    if (sm->robot_driver) sm->robot_driver->move(0, 0, 0);
    std::cout << "[FSM] <<< 退出 STATE_02" << std::endl;
}

} // namespace fsm
} // namespace ruikang
