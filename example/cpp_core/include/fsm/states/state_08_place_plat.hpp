#ifndef STATE_08_PLACE_PLAT_HPP
#define STATE_08_PLACE_PLAT_HPP

#include "common/arm_task_client.hpp"
#include "fsm/state_base.hpp"

#include <chrono>
#include <string>

namespace ruikang {
namespace fsm {

class State08PlacePlat : public StateBase {
public:
    ~State08PlacePlat() override;

    void enter(StateMachine* sm) override;
    void execute(StateMachine* sm) override;
    void exit(StateMachine* sm) override;

private:
    enum class Phase {
        MOVE_B_TO_FINAL,
        RECOVERY_STOW,
        ALIGN_TO_LINE,
    };

    bool startFinalTask(StateMachine* sm);
    void beginRecovery(
        StateMachine* sm,
        const std::string& message,
        bool gripper_known_empty,
        bool resume_task_after_success
    );
    void finishRecovery(
        StateMachine* sm,
        const std::string& outcome,
        bool succeeded
    );
    void enterAlignment();

    Phase phase_ = Phase::MOVE_B_TO_FINAL;
    int retry_count_ = 0;
    bool task_started_ = false;
    bool task_pre_gripper_empty_ = false;
    bool task_pre_arm_safe_ = false;
    bool task_cancel_requested_ = false;
    bool recovery_known_empty_ = false;
    bool recovery_resume_task_ = false;
    common::ArmTaskClient cargo_task_;

    bool align_turning_ = false;
    float align_dir_ = 0.0f;
    std::chrono::steady_clock::time_point align_cycle_start_;
    std::chrono::steady_clock::time_point phase_start_;
    std::chrono::steady_clock::time_point task_started_at_;
};

} // namespace fsm
} // namespace ruikang

#endif
