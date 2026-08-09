#ifndef STATE_05_GRAB_PLAT_HPP
#define STATE_05_GRAB_PLAT_HPP

#include "common/arm_task_client.hpp"
#include "fsm/state_base.hpp"

#include <chrono>
#include <string>

namespace ruikang {
namespace fsm {

class State05GrabPlat : public StateBase {
public:
    ~State05GrabPlat() override;

    void enter(StateMachine* sm) override;
    void execute(StateMachine* sm) override;
    void exit(StateMachine* sm) override;

private:
    enum class Phase {
        GRASPING,
        RECOVERY_STOW,
        POST_SHIFT,
        POST_TURN,
        ARUCO_ALIGN,
        ROUND_TAG_ALIGN,
        ROUND_TAG_CONFIRM,
        FINAL_ANGLE,
    };

    enum class RoundTagAlignStep {
        INITIAL_SETTLE,
        MEASURE,
        PULSE,
        SETTLE,
    };

    bool startDualSlotAttempt(std::string& error);
    void pollDualSlotWorker(StateMachine* sm);
    void handleDualStartFailure(StateMachine* sm, const std::string& message);
    void beginRecoveryStow(StateMachine* sm,
                           const std::string& message,
                           bool invalidate_cargo,
                           bool gripper_known_empty);
    void pollRecoveryStow(StateMachine* sm,
                          const std::chrono::steady_clock::time_point& now);
    void finishRecoveryStow(StateMachine* sm, const std::string& outcome);
    bool canSafelySkipDualTask(const StateMachine* sm) const;
    bool canRetryBeforeCargoMotion(const common::ArmTaskPoll& poll) const;
    void completeDualTask(StateMachine* sm, const common::ArmTaskResult& result);
    void stopAllWorkers();
    void setError(const std::string& message);
    void resetArucoSearch(const std::chrono::steady_clock::time_point& now);
    float nextArucoSearchVyaw(const std::chrono::steady_clock::time_point& now);
    void beginRoundTagConfirm(
        StateMachine* sm,
        const std::chrono::steady_clock::time_point& now,
        const std::string& reason
    );

    Phase phase_ = Phase::GRASPING;
    int dual_attempt_ = 0;
    common::ArmTaskClient arm_task_client_;
    bool recovery_gripper_known_empty_ = false;
    float accumulated_yaw_ = 0.0f;
    float search_yaw_offset_ = 0.0f;
    float search_direction_ = 1.0f;
    float last_search_vyaw_ = 0.0f;
    int round_session_floor_ = 0;
    int round_last_frame_id_ = -1;
    int round_vote_tag1_ = 0;
    int round_vote_tag2_ = 0;
    int round_vote_valid_frames_ = 0;
    int round_vote_total_frames_ = 0;
    RoundTagAlignStep round_align_step_ = RoundTagAlignStep::INITIAL_SETTLE;
    int round_align_stable_frames_ = 0;
    int round_align_lost_frames_ = 0;
    int round_align_pulse_count_ = 0;
    float round_align_last_direction_ = 1.0f;
    float round_align_pulse_vy_ = 0.0f;
    float round_align_pulse_vyaw_ = 0.0f;
    std::string error_message_;
    std::string result_path_;
    std::chrono::steady_clock::time_point phase_start_;
    std::chrono::steady_clock::time_point round_search_start_;
    std::chrono::steady_clock::time_point search_last_update_;
    std::chrono::steady_clock::time_point round_align_start_;
    std::chrono::steady_clock::time_point round_align_step_start_;
    int log_tick_ = 0;
};

} // namespace fsm
} // namespace ruikang

#endif
