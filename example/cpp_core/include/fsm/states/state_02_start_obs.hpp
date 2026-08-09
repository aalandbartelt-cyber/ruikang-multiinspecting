#ifndef STATE_02_START_OBS_HPP
#define STATE_02_START_OBS_HPP

#include "fsm/state_base.hpp"
#include <chrono>
#include <cstdint>

namespace ruikang {
namespace fsm {

class State02StartObs : public StateBase {
public:
    void enter(StateMachine* sm) override;
    void execute(StateMachine* sm) override;
    void exit(StateMachine* sm) override;

private:
    // ===== 阶段标志 =====
    bool is_jumping_           = false;   // 跳跃执行中（非阻塞 tick 计数）
    bool post_jump_following_  = false;   // 跳跃完成后，进入跳后直走
    int  jump_sub_ticks_       = 0;       // Phase B 子阶段 tick 计数

    // ===== 直走速度 =====
    float current_vx_ = 0.0f;

    // ===== 里程触发核心 =====
    int   accel_ignore_ticks_ = 0;
    bool  cruise_mode_        = false;
    float traveled_dist_      = 0.0f;
    float commanded_dist_     = 0.0f;
    std::chrono::steady_clock::time_point last_tick_;
    std::chrono::steady_clock::time_point state_enter_time_;

    // Primary jump trigger: actual SportModeState odometry.  This prevents a
    // delayed Move command from being counted as physical forward travel.
    bool odom_ready_ = false;
    bool odom_fallback_active_ = false;
    float odom_last_x_ = 0.0f;
    float odom_last_y_ = 0.0f;
    float odom_heading_ref_ = 0.0f;
    std::uint64_t odom_last_sequence_ = 0;
    std::chrono::steady_clock::time_point odom_last_fresh_time_;

    // ===== 跳跃后直走收尾 =====
    int post_jump_total_ticks_ = 0;

    // ===== 调试 =====
    int log_tick_ = 0;
};

} // namespace fsm
} // namespace ruikang

#endif // STATE_02_START_OBS_HPP
