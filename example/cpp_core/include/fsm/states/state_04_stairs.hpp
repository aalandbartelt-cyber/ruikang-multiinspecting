#ifndef STATE_04_STAIRS_HPP
#define STATE_04_STAIRS_HPP

#include "fsm/state_base.hpp"
#include <chrono>
#include <cstdint>

namespace ruikang {
namespace fsm {

class State04Stairs : public StateBase {
public:
    void enter(StateMachine* sm) override;
    void execute(StateMachine* sm) override;
    void exit(StateMachine* sm) override;

private:
    enum class Phase {
        ALIGN_LINE_HEADING, // 仅按鸟瞰黑线方向原地对正，不做横向居中
        APPROACH,          // 巡线直行 + ArUco center_y 判断靠近
        APPROACH_FORWARD,  // 确认看到台阶后，直走一段固定时间再爬
        ALIGN_ARUCO,       // 对齐台阶中心（已弃用，保留）
        CLIMB_UP,          // 直爬1s上台阶
        CLIMB_ARC,         // 弧线前进+左转 90°
        CLIMB_DOWN,        // 直下1s
        EXIT_FOLLOW,       // 巡线离开（先巡3s再切步态）
        FINISHED
    };

    Phase phase_ = Phase::APPROACH;

    enum class HeadingAlignStep {
        MEASURE,
        PULSE,
        SETTLE
    };

    HeadingAlignStep heading_align_step_ = HeadingAlignStep::MEASURE;
    int   last_line_heading_frame_id_ = -1;
    int   heading_stable_frames_ = 0;
    int   heading_invalid_frames_ = 0;
    int   heading_pulse_count_ = 0;
    float heading_pulse_direction_ = 0.0f;
    bool  stair_heading_ref_valid_ = false;
    float stair_heading_ref_ = 0.0f;
    float last_heading_hold_error_ = 0.0f;

    float accumulated_yaw_ = 0.0f;  // CLIMB_ARC 角度累计
    float exit_accumulated_yaw_ = 0.0f; // EXIT_FOLLOW 累计偏航角 (rad)
    bool  gait_switched_   = false; // EXIT_FOLLOW 中是否已切步态
    int   exit_sub_phase_  = 0;     // 0=灵动巡线, 1=经典步态累计偏航

    std::chrono::steady_clock::time_point phase_start_;
    std::chrono::steady_clock::time_point state_enter_time_;
    std::chrono::steady_clock::time_point last_exit_tick_;
    std::chrono::steady_clock::time_point heading_step_start_;
    int log_tick_ = 0;

    void finishHeadingAlignment(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason
    );
    float computeHeadingHold(
        StateMachine* sm,
        float kp,
        float max_vyaw,
        float deadband
    );
};

} // namespace fsm
} // namespace ruikang

#endif
