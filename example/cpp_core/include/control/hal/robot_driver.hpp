#ifndef ROBOT_DRIVER_HPP
#define ROBOT_DRIVER_HPP

#include <unitree/robot/go2/sport/sport_client.hpp>
#include <unitree/robot/go2/vui/vui_client.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>

#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>

namespace ruikang {
namespace control {

// 步态枚举
enum class GaitType {
    GAIT_CLASSIC = 0, // 经典步态（平地巡线）
    GAIT_AGILE   = 1  // 灵动步态（爬台阶）
};

class RobotDriver {
private:
    // 改成指针类型，避免在构造函数中被提前实例化，以确保网络通道优先建立
    unitree::robot::go2::SportClient* sport_client;
    unitree::robot::go2::VuiClient*   vui_client;   // 前灯控制
    bool is_connected;

    using SportStateMsg = ::unitree_go::msg::dds_::SportModeState_;
    using SportStateSub = unitree::robot::ChannelSubscriber<SportStateMsg>;

    std::shared_ptr<SportStateSub> sport_state_subscriber;
    mutable std::mutex yaw_mutex_;
    float latest_position_x_ = 0.0f;
    float latest_position_y_ = 0.0f;
    float latest_yaw_rad_ = 0.0f;
    std::uint64_t yaw_sequence_ = 0;
    bool yaw_valid_ = false;
    std::chrono::steady_clock::time_point yaw_update_time_;

    void sportStateCallback(const void* message);

public:
    RobotDriver();
    ~RobotDriver();
    
    // 基础连接与通信
    bool initConnection(const std::string& network_interface);
    
    // 基础运动控制
    void move(float vx, float vy, float vyaw);

    // 读取宇树高频运动状态中的真实偏航角。
    // sequence 每到一帧新的 DDS 数据递增，供控制层排除重复样本。
    bool getYaw(float& yaw_rad, std::uint64_t& sequence,
                float max_age_seconds = 0.25f) const;

    // 读取与 yaw 同一帧 SportModeState 里的平面里程计位置。
    bool getPose(float& position_x, float& position_y, float& yaw_rad,
                 std::uint64_t& sequence,
                 float max_age_seconds = 0.25f) const;
    
    // ==========================================
    // 4.28 封装的高级物理动作 API (带安全阻塞)
    // ==========================================
    
    // 触发跨栏起跳（内含落地缓冲）
    void jump(); 
    
    // 原地精准 90 度转向（无视线盲走专用）
    void turn90Degree(bool is_left); 
    
    // 响应突发最高优中断（警示牌触发的伸懒腰/打招呼/闪灯）
    // ★ 非阻塞：下发指令后立即返回，由 ActionManager 轮询超时
    void playSpecialAction(const std::string& action_type);

    // 紧急阻尼保护
    void emergencyDamp();

    // ==========================================
    // 5.8 新增：任务级纯非阻塞动作 API
    // ==========================================

    // 步态切换（非阻塞）
    void setGait(GaitType gait);

    // 非阻塞伸懒腰 (ELECTRIC)
    void stretch();

    // 非阻塞打招呼 (OXIDANT)
    void greet();

    // 非阻塞闪灯 (RADIATION)
    void flashLights();

    // 非阻塞前跳
    void jumpObstacle();

    // 终点锁死电机（进入阻尼态）
    void lockMotors();

    // SDK 站立锁定（BalanceStand，电机保持力矩，狗站立不动）
    void balanceStand();

    // 紧急刹车（速度归零）
    void stopMove();
};

} // namespace control
} // namespace ruikang

#endif // ROBOT_DRIVER_HPP
