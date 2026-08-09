#ifndef STATE_07_DETECTION_HPP
#define STATE_07_DETECTION_HPP

#include "fsm/state_base.hpp"
#include "control/action/action_manager.hpp"
#include <chrono>
#include <cstdint>
#include <string>
#include <memory>

namespace ruikang {
namespace fsm {

class State07Detection : public StateBase {
public:
    void enter(StateMachine* sm) override;
    void execute(StateMachine* sm) override;
    void exit(StateMachine* sm) override;

private:
    enum class Phase {
        APPROACH,         // 寻迹直行，等待红点
        RED_DOCK_LOCK,    // 红点触发后停车，锁存新鲜 RGB-D + 里程计样本
        RED_DOCK_APPROACH,// 沿原黑线控制靠近锁存的世界红点
        RED_DOCK_RETURN_TO_START, // 智能失败：闭环返回红点初次触发位姿
        RED_DOCK_RETURN_OPEN_LOOP,// 位姿持续丢失：按最后可靠位姿开环返回
        RED_DOCK_TEST_HOLD,// 第二阶段：到点后保持停车，人工检查四足投影
        RED_DOCK_PHASE3_HOLD,// 第三阶段：智能转向/后退后停车检查红点覆盖
        MOVE_TO_DOT,      // ★ 红点出现后继续巡线逼近（补偿D435i前倾视角）
        TURN_TO_SIGN,     // 左转 90° 面向警示牌
        BACK_AWAY,        // 后退拉开距离（离警示牌太近）
        STOP_AND_READ,    // 停稳，发reset + 读取警示牌识别结果
        SIGN_READ,         // 🆕 收集新会话中的读牌结果（1.5~1.8s）
        SIGN_SCAN_LEFT,    // 🆕 原地左扫约10°
        SIGN_SCAN_RIGHT,   // 🆕 原地右扫约10°
        SIGN_RECENTER,     // 🆕 回到扫描前初始朝向
        SIGN_HOLD_UNREADABLE, // 🆕 读取失败后保持停止，报错等待人工处理
        EXECUTE_ACTION,   // 调用 ActionManager 触发动作
        WAIT_ACTION,      // 轮询 ActionManager::isDone()
        BUFFER_BEFORE_TURN, // ★ 动作完成→右转前停稳缓冲（防右转不触发）
        TURN_BACK,        // 右转回正，面向巡线方向
        BUFFER_AFTER_TURN,  // ★ 右转完成→开始巡线前停稳缓冲（让机身稳定）
        EXIT_TRACK,       // 全程巡线（持续角度修正）+ 里程触发 → 两平台中间
        FINISHED
    };

    Phase phase_ = Phase::APPROACH;

    std::string action_to_play_;
    std::unique_ptr<ruikang::control::ActionManager> action_mgr_;
    float accumulated_yaw_ = 0.0f;  // 转弯角度累积

    // 急弯标记：过完急弯后清积分/turn_memory，防惯性带偏
    bool  was_in_turn_ = false;

    // EXIT_TRACK 巡线里程累积（开环 vx·dt），到达即进 State08
    float exit_dist_ = 0.0f;
    std::chrono::steady_clock::time_point last_exit_tick_;

    // 🆕 警示牌新鲜识别
    std::string cur_sign_;
    std::string cur_action_;
    int attempt_ = 0;                    // 0=中心, 1=左扫, 2=右扫
    uint64_t session_floor_ = 0;
    uint64_t last_frame_id_ = 0;
    int consecutive_count_ = 0;
    float scan_start_yaw_ = 0.0f;        // 扫描前IMU偏航角（用于回中）

    // State07 red-dock phase 2: fresh RGB-D samples are transformed to the
    // SportModeState odometry world frame while the robot is stationary.
    int red_dock_last_frame_id_ = -1;
    int red_dock_lock_samples_ = 0;
    float red_dock_world_x_sum_ = 0.0f;
    float red_dock_world_y_sum_ = 0.0f;
    float red_dock_world_x_sq_sum_ = 0.0f;
    float red_dock_world_y_sq_sum_ = 0.0f;
    float red_dock_tangent_cos_sum_ = 0.0f;
    float red_dock_tangent_sin_sum_ = 0.0f;
    float red_dock_arc_sum_ = 0.0f;
    float red_dock_world_x_ = 0.0f;
    float red_dock_world_y_ = 0.0f;
    float red_dock_target_world_x_ = 0.0f;
    float red_dock_target_world_y_ = 0.0f;
    float red_dock_tangent_world_ = 0.0f;
    float red_dock_locked_arc_ = 0.0f;
    float red_dock_commanded_distance_m_ = 0.0f;
    float red_dock_last_command_vx_ = 0.0f;
    float red_dock_last_forward_error_m_ = 0.0f;
    float red_dock_last_left_error_m_ = 0.0f;
    float red_dock_last_distance_error_m_ = 0.0f;
    float red_dock_start_pose_x_ = 0.0f;
    float red_dock_start_pose_y_ = 0.0f;
    float red_dock_start_yaw_ = 0.0f;
    float red_dock_last_pose_x_ = 0.0f;
    float red_dock_last_pose_y_ = 0.0f;
    float red_dock_last_yaw_ = 0.0f;
    bool red_dock_last_pose_valid_ = false;
    int red_dock_return_settle_frames_ = 0;
    int red_dock_return_open_stage_ = 0;
    float red_dock_return_open_forward_m_ = 0.0f;
    float red_dock_return_open_left_m_ = 0.0f;
    float red_dock_return_open_yaw_rad_ = 0.0f;
    float red_dock_return_open_forward_s_ = 0.0f;
    float red_dock_return_open_left_s_ = 0.0f;
    float red_dock_return_open_yaw_s_ = 0.0f;
    float legacy_blind_duration_s_ = 0.0f;
    std::uint64_t red_dock_last_pose_sequence_ = 0;
    int red_dock_settle_frames_ = 0;
    // Final red-point approach: 0=ready/continuous, 1=forward pulse,
    // 2=full stop while odometry settles before the next decision.
    int red_dock_final_forward_stage_ = 0;
    int red_dock_final_forward_pulses_ = 0;
    std::chrono::steady_clock::time_point red_dock_final_stage_start_;
    bool red_dock_smart_route_active_ = false;
    float red_dock_sign_yaw_world_ = 0.0f;
    float red_dock_turn_open_remaining_rad_ = 0.0f;
    int red_dock_turn_settle_frames_ = 0;
    std::uint64_t red_dock_turn_last_pose_sequence_ = 0;
    std::chrono::steady_clock::time_point red_dock_turn_last_tick_;
    float red_dock_back_target_m_ = 0.0f;
    float red_dock_back_commanded_m_ = 0.0f;
    float red_dock_back_start_x_ = 0.0f;
    float red_dock_back_start_y_ = 0.0f;
    float red_dock_back_start_yaw_ = 0.0f;
    std::chrono::steady_clock::time_point red_dock_back_last_tick_;
    bool red_dock_pose_loss_active_ = false;
    std::chrono::steady_clock::time_point red_dock_pose_loss_start_;
    std::chrono::steady_clock::time_point red_dock_last_tick_;

    bool recordRedDockSample(StateMachine* sm);
    bool initializeRedDockApproach(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now);
    void startLegacyRedRoute(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason,
        bool subtract_smart_motion);
    void beginRedDockReturn(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason);
    void beginRedDockOpenLoopReturn(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason);
    void enterRedDockTestHold(
        StateMachine* sm,
        std::chrono::steady_clock::time_point now,
        const char* reason,
        float forward_error,
        float left_error,
        float distance_error);

    std::chrono::steady_clock::time_point phase_start_;
    std::chrono::steady_clock::time_point state_enter_time_;
    int log_tick_ = 0;
};

} // namespace fsm
} // namespace ruikang

#endif
