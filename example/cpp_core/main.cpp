#include <iostream>
#include <unistd.h>
#include "control/hal/robot_driver.hpp"

#include "common/udp_receiver.hpp"
#include "fsm/state_machine.hpp"
#include "fsm/states/state_01_init.hpp"
#include "fsm/states/state_03_avoidance.hpp"
#include "fsm/states/state_04_stairs.hpp"
#include "fsm/states/state_05_grab_plat.hpp"
#include "fsm/states/state_06_transfer.hpp"
#include "fsm/states/state_07_detection.hpp"
#include "fsm/states/state_08_place_plat.hpp"
#include "fsm/states/state_09_end_obs.hpp"
#include "fsm/states/state_10_finish.hpp"
#include <unitree/robot/channel/channel_factory.hpp>

using namespace ruikang::control;
using namespace ruikang::fsm;

int main() {
    std::cout << "[System] Starting Multimodal Inspection System V2.0..." << std::endl;
    std::cout << "[System] Cargo flow: dual_slot (fixed); "
                 "RUIKANG_CARGO_FLOW is ignored." << std::endl;

    // 1. UDP 接收线程
    UdpReceiver receiver(8080);
    receiver.start();

    // 2. 初始化 DDS 通道（必须在 lidar 和 driver 之前）
    unitree::robot::ChannelFactory::Instance()->Init(0, "eth0");

    // 3. 实例化驱动和雷达
    RobotDriver  driver;
    
    driver.initConnection("eth0");
    //lidar.init();


    // 4. 状态机 — 当前第三步测试直接从State09开始。
    StateMachine brain(&driver, new State01Init());
    //StateMachine brain(&driver, new State04Stairs());
    //StateMachine brain(&driver, new State03Avoidance());  // State03 原路线 + IMU转角闭环单状态测试
    //StateMachine brain(&driver, new State05GrabPlat());
    //StateMachine brain(&driver, new State06Transfer());
    //StateMachine brain(&driver, new State09EndObs());
    //StateMachine brain(&driver, new State07Detection());   // 单独从 state07 开始测试
    //StateMachine brain(&driver, new State08PlacePlat());

    std::cout << "--- FSM Main Loop Started ---" << std::endl;

    while (true) {
        VisionData data = receiver.getLatestData();
        brain.update(data);
        usleep(10000);  // 10ms = 100Hz
    }

    receiver.stop();
    return 0;
}
