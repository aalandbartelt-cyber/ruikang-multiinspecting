#ifndef STATE_09_END_OBS_HPP
#define STATE_09_END_OBS_HPP

#include "fsm/state_base.hpp"
#include <chrono>
#include <cstdint>

namespace ruikang {
namespace fsm {

class State09EndObs : public StateBase {
public:
    void enter(StateMachine* sm) override;
    void execute(StateMachine* sm) override;
    void exit(StateMachine* sm) override;

private:
    enum class Phase {
        ALIGN_LINE_HEADING,
        CRUISE,
        JUMPING,
        POST_JUMP,
        EXIT_TURN,
        BACK_OFF,
    };

    Phase phase_ = Phase::ALIGN_LINE_HEADING;

    enum class HeadingAlignStep {
        MEASURE,
        PULSE,
        SETTLE,
    };

    HeadingAlignStep heading_align_step_ = HeadingAlignStep::MEASURE;
    int   last_line_heading_frame_id_ = -1;
    int   heading_stable_frames_ = 0;
    int   heading_invalid_frames_ = 0;
    int   heading_pulse_count_ = 0;
    float heading_pulse_direction_ = 0.0f;
    bool  pre_jump_heading_ref_valid_ = false;
    float pre_jump_heading_ref_ = 0.0f;
    float last_pre_jump_heading_error_ = 0.0f;

    // White-bar trigger and the short pre-jump blind approach.
    float traveled_dist_ = 0.0f;
    float current_vx_ = 0.0f;
    bool white_bar_confirmed_ = false;
    bool white_bar_search_stopped_ = false;
    int white_bar_confirm_frames_ = 0;
    std::uint8_t white_bar_recent_mask_ = 0;
    int last_white_bar_frame_id_ = -1;

    // Blue-zone telemetry and world-frame lock.
    int last_blue_zone_frame_id_ = -1;
    int blue_zone_new_frames_ = 0;
    bool last_blue_zone_usable_ = false;
    int blue_lock_samples_ = 0;
    float blue_world_x_sum_ = 0.0f;
    float blue_world_y_sum_ = 0.0f;
    float blue_axis_cos2_sum_ = 0.0f;
    float blue_axis_sin2_sum_ = 0.0f;
    bool smart_park_active_ = false;
    bool fallback_open_loop_ = false;
    bool post_mode_decided_ = false;
    float blue_world_x_ = 0.0f;
    float blue_world_y_ = 0.0f;
    float approach_yaw_ref_ = 0.0f;
    float final_yaw_target_ = 0.0f;
    float park_target_x_ = 0.0f;
    float park_target_y_ = 0.0f;

    // Jump and post-jump phases.
    int jump_sub_ticks_ = 0;
    bool jump_triggered_ = false;
    int post_jump_ticks_ = 0;
    float accumulated_yaw_ = 0.0f;

    // Pose-feedback bookkeeping.
    std::uint64_t last_pose_sequence_ = 0;
    int position_settle_frames_ = 0;
    int turn_settle_frames_ = 0;
    bool pose_loss_active_ = false;
    std::chrono::steady_clock::time_point pose_loss_start_;

    std::chrono::steady_clock::time_point last_tick_;
    std::chrono::steady_clock::time_point phase_start_;
    std::chrono::steady_clock::time_point heading_step_start_;
    int log_tick_ = 0;

    void finishEntryHeadingAlignment(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason
    );
    float computePreJumpHeadingHold(StateMachine* sm);
    void recordBlueSample(StateMachine* sm);
    bool initializeSmartPark(StateMachine* sm,
                             std::chrono::steady_clock::time_point now);
    void enterTurnPhase(StateMachine* sm,
                        std::chrono::steady_clock::time_point now,
                        const char* reason);
    void finishState09(StateMachine* sm, const char* reason);
};

} // namespace fsm
} // namespace ruikang

#endif // STATE_09_END_OBS_HPP
