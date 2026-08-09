#ifndef STATE_03_AVOIDANCE_HPP
#define STATE_03_AVOIDANCE_HPP

#include "fsm/state_base.hpp"
#include "common/data_types.hpp"
#include <chrono>
#include <cstdint>

namespace ruikang {
namespace fsm {

// State03：恢复原始避障路线，保留五框深度观测，将三次转角改为 IMU 闭环。
class State03Avoidance : public StateBase {
public:
    void enter(StateMachine* sm) override;
    void execute(StateMachine* sm) override;
    void exit(StateMachine* sm) override;

private:
    enum class Phase {
        FORWARD,             // 原版固定速度直行，中框深度触发
        FRONT_WALL_ALIGN,    // 五框确认前墙后，短脉冲闭环校正航向
        PRE_TURN_BUFFER,     // 急转弯前缓冲 1s
        SHARP_TURN,          // 急转 180°（单方向，边转边微小前进）
        POST_FIRST_TURN_BUFFER, // 第一次180°后稳定
        D5_FIRST_RECENTER,   // 五框反馈闭环侧移，远离偏近侧板
        FIRST_SIDE_SHIFT,    // 里程计闭环向右侧移，远离左挡板
        POST_TURN_BUFFER,    // 两次急转弯都做完后缓冲 1s
        SIDE_SHIFT,          // 往左侧移一点点
        FINAL_TURN,          // 第三次：90° 转弯
        FINAL_SIDE_SHIFT,    // 第三次转完后：往右侧移一点点
        EXIT_BUFFER,         // 进 State04 前缓冲
        FINISHED
    };

    Phase phase_ = Phase::FORWARD;

    // 转弯事件计数：0=第一次180°, 1=第二次180°, 2=最后的90°
    int   event_count_ = 0;

    // 深度触发防抖
    int   confirm_ticks_ = 0;

    // 深度帧新鲜度：只在 FORWARD 阶段用于停车保护。
    int last_depth_frame_id_ = -1;
    bool have_fresh_depth_ = false;
    bool stale_stop_active_ = false;
    std::chrono::steady_clock::time_point last_depth_update_;

    // FORWARD 五框柔和修正：障碍修正与 IMU 原航向保持叠加。
    bool forward_yaw_ref_valid_ = false;
    float forward_yaw_ref_ = 0.0f;
    float filtered_avoid_yaw_ = 0.0f;
    bool d5_correction_active_ = false;
    int d5_hazard_confirm_frames_ = 0;
    int d5_clear_frames_ = 0;

    // Second-wall-only latched creep and bounded stop/sample confirmation.
    bool second_wall_approach_latched_ = false;
    bool second_wall_approach_disabled_ = false;
    int second_wall_approach_confirm_frames_ = 0;
    bool second_wall_stop_sampling_ = false;
    int second_wall_stop_sample_count_ = 0;
    int second_wall_stop_wall_votes_ = 0;
    int second_wall_stop_attempts_ = 0;
    float second_wall_stop_depth_samples_[3] = {0.0f, 0.0f, 0.0f};
    std::chrono::steady_clock::time_point second_wall_stop_sample_start_;
    std::chrono::steady_clock::time_point second_wall_stop_retry_start_;

    enum class AlignStep {
        MEASURE,
        PULSE,
        SETTLE
    };

    AlignStep align_step_ = AlignStep::MEASURE;
    int front_wall_confirm_frames_ = 0;
    int align_measure_frames_ = 0;
    int align_stable_frames_ = 0;
    int align_wall_lost_frames_ = 0;
    int align_pulse_count_ = 0;
    float filtered_wall_error_ = 0.0f;
    float align_pulse_direction_ = 0.0f;
    bool align_error_filter_valid_ = false;
    bool align_estimator_mode_valid_ = false;
    bool align_outer_used_last_ = false;
    std::chrono::steady_clock::time_point align_start_;
    std::chrono::steady_clock::time_point align_step_start_;

    bool d5_recenter_active_ = false;
    bool d5_recenter_pending_ = false;
    float d5_recenter_direction_ = 0.0f;
    int d5_recenter_trigger_frames_ = 0;
    bool d5_recenter_need_latched_ = false;
    float d5_recenter_latched_direction_ = 0.0f;
    float d5_recenter_latched_imbalance_ = 0.0f;
    int d5_recenter_confirm_frames_ = 0;
    int d5_recenter_skip_frames_ = 0;
    bool d5_recenter_settling_ = false;
    int d5_recenter_settle_attempts_ = 0;
    int d5_recenter_measure_frames_ = 0;
    int d5_recenter_front_wall_frames_ = 0;
    float d5_recenter_left_hazard_sum_ = 0.0f;
    float d5_recenter_right_hazard_sum_ = 0.0f;
    float d5_recenter_round_start_distance_ = 0.0f;
    std::chrono::steady_clock::time_point d5_recenter_settle_start_;

    enum class TurnResult {
        RUNNING,
        COMPLETED,
        FAILED
    };

    enum class ShiftResult {
        RUNNING,
        COMPLETED,
        FAILED
    };

    // 真实偏航角增量积分，每帧做 ±pi 跨界解包裹。
    float accumulated_yaw_ = 0.0f;
    float last_measured_yaw_ = 0.0f;
    std::uint64_t last_yaw_sequence_ = 0;
    bool turn_feedback_initialized_ = false;
    bool yaw_loss_active_ = false;
    bool turn_d5_lateral_active_ = false;
    float turn_d5_lateral_direction_ = 0.0f;
    float turn_d5_candidate_direction_ = 0.0f;
    int turn_d5_confirm_frames_ = 0;
    int turn_d5_release_frames_ = 0;
    float turn_d5_commanded_shift_ = 0.0f;
    bool turn_d5_shift_limit_reached_ = false;
    bool second_turn_sweep_zone_logged_ = false;
    int second_turn_d5_log_frames_ = 0;
    int turn_settle_frames_ = 0;
    float best_turn_progress_ = 0.0f;
    std::chrono::steady_clock::time_point turn_d5_last_update_;
    std::chrono::steady_clock::time_point yaw_loss_start_;
    std::chrono::steady_clock::time_point turn_command_start_;
    std::chrono::steady_clock::time_point turn_progress_time_;

    bool shift_feedback_initialized_ = false;
    bool shift_pose_loss_active_ = false;
    float shift_start_x_ = 0.0f;
    float shift_start_y_ = 0.0f;
    float shift_start_yaw_ = 0.0f;
    float shifted_lateral_distance_ = 0.0f;
    std::uint64_t last_shift_pose_sequence_ = 0;
    int shift_settle_frames_ = 0;
    std::chrono::steady_clock::time_point shift_start_time_;
    std::chrono::steady_clock::time_point shift_pose_loss_start_;

    void beginClosedLoopTurn(std::chrono::steady_clock::time_point now);
    TurnResult driveClosedLoopTurn(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        float direction,
        float target_angle,
        float forward_vx,
        float max_vyaw,
        float translation_slow_angle,
        float translation_stop_angle,
        float translation_slow_vx,
        const VisionData& vision,
        bool new_depth_frame,
        bool enable_d5_lateral_correction,
        const char* label
    );
    void continueAfterFrontWallAlignFailure(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason
    );
    void beginClosedLoopShift(std::chrono::steady_clock::time_point now);
    ShiftResult driveClosedLoopShift(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        float target_lateral_distance,
        const VisionData& vision,
        const char* label
    );
    void beginD5Recenter(std::chrono::steady_clock::time_point now);
    ShiftResult driveD5Recenter(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const VisionData& vision,
        bool new_depth_frame
    );

    std::chrono::steady_clock::time_point phase_start_;
    std::chrono::steady_clock::time_point state_enter_;
    int log_tick_ = 0;
};

} // namespace fsm
} // namespace ruikang

#endif
