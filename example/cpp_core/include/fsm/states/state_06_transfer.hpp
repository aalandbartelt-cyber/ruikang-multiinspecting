#ifndef STATE_06_TRANSFER_HPP
#define STATE_06_TRANSFER_HPP

#include "common/arm_task_client.hpp"
#include "fsm/state_base.hpp"
#include <chrono>
#include <array>
#include <cstdint>
#include <string>

namespace ruikang {
namespace fsm {

class State06Transfer : public StateBase {
public:
    ~State06Transfer() override;

    void enter(StateMachine* sm) override;
    void execute(StateMachine* sm) override;
    void exit(StateMachine* sm) override;

private:
    enum class Phase {
        APPROACH,         // Line follow, corner detection and curve compensation
        SHARP_TURN,       // 盲走靠近 + 原地右转 90°
        TO_PLATFORM,      // 巡线直到深度相机检测到中转平台
        DOCK_ALIGN,       // 深度+巡线闭环停靠到平台前固定位置
        SIDE_ALIGN,       // Open-loop arc so the platform sits in the right-side arm workspace
        SIDE_SHIFT_RIGHT, // Short right shift after side alignment
        DUAL_STORE_TRANSFER_TO_B,
        DUAL_MOVE_SOURCE_A_TO_PLATFORM,
        RECOVERY_STOW,    // Empty stow or holding/unknown public release recovery
        EXIT_SHIFT_LEFT,  // Clear the right-side transfer platform before turning
        TURN_EXIT,        // Exit turn, then State07
    };

    void setError(const std::string& message);
    void restoreGait(StateMachine* sm);
    bool startDualStoreTransferTask();
    bool startDualPlaceSourceTask();
    void scheduleSourceABranch(
        StateMachine* sm,
        const std::chrono::steady_clock::time_point& now
    );
    void finishArmBranches(
        StateMachine* sm,
        const std::chrono::steady_clock::time_point& now
    );
    void beginRecovery(
        StateMachine* sm,
        const std::string& message,
        bool known_empty,
        Phase resume_phase,
        bool resume_after_success
    );
    void beginTurnExit(StateMachine* sm, const std::chrono::steady_clock::time_point& now);
    void pollRecoveryStow(StateMachine* sm, const std::chrono::steady_clock::time_point& now);

    Phase phase_ = Phase::APPROACH;
    float accumulated_yaw_ = 0.0f;

    // Sharp-turn confirmation state.
    int sharpturn_confirm_cnt_ = 0;
    bool sharpturn_handled_ = false;

    // 平台确认
    int platform_confirm_cnt_ = 0;
    int dock_stable_cnt_ = 0;
    bool side_align_gait_switched_ = false;

    std::string error_message_;

    int dual_retry_count_ = 0;
    bool dual_task_started_ = false;
    bool task_cancel_requested_ = false;
    bool total_timeout_noted_ = false;
    bool arm_work_started_ = false;
    bool state06_handoff_ready_ = false;
    bool task_pre_gripper_empty_ = false;
    bool task_pre_arm_safe_ = false;
    bool recovery_known_empty_ = false;
    bool recovery_resume_after_success_ = false;
    Phase recovery_resume_phase_ = Phase::TURN_EXIT;
    common::ArmTaskClient cargo_task_;
    std::array<double, 3> vacated_place_target_mm_{{0.0, 0.0, 0.0}};
    bool vacated_place_target_valid_ = false;
    std::array<double, 3> fallback_place_target_mm_{{-250.0, 0.0, 50.0}};
    bool fallback_place_target_valid_ = false;
    std::array<double, 3> selected_place_target_mm_{{0.0, 0.0, 0.0}};
    bool selected_place_target_valid_ = false;

    // State06 exit shift uses SportModeState odometry so the short lateral
    // command cannot disappear inside the quadruped gait start-up transient.
    bool exit_shift_pose_initialized_ = false;
    float exit_shift_start_x_ = 0.0f;
    float exit_shift_start_y_ = 0.0f;
    float exit_shift_start_yaw_ = 0.0f;
    float exit_shift_actual_left_ = 0.0f;
    std::uint64_t exit_shift_last_pose_sequence_ = 0;

    std::chrono::steady_clock::time_point phase_start_;
    std::chrono::steady_clock::time_point state_enter_time_;
    std::chrono::steady_clock::time_point task_started_at_;
    int log_tick_ = 0;
};

} // namespace fsm
} // namespace ruikang

#endif
