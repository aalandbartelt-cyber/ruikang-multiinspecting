//state_01_init.cpp  
#include "fsm/states/state_01_init.hpp"
#include "fsm/states/state_02_start_obs.hpp" // 包含下一个状态的头文件
#include "fsm/state_machine.hpp"
#include <iostream>

namespace ruikang {
namespace fsm {

void State01Init::enter(StateMachine* sm) {
    std::cout << "[FSM] Enter STATE_01_INIT: System Booting. Moving arm to pose1..." << std::endl;
    // 记录进入该状态的时间点
    start_time_ = std::chrono::steady_clock::now();
    home_error_logged_ = false;
    
    // 确保狗在原地不要动
    sm->robot_driver->move(0.0f, 0.0f, 0.0f);
    home_start_failed_ = !sm->startArmHomePose("state01 startup");
}

void State01Init::execute(StateMachine* sm) {
    // 计算已经经过的时间
    auto now = std::chrono::steady_clock::now();
    double elapsed_seconds = std::chrono::duration<double>(now - start_time_).count();

    if (home_start_failed_ || sm->armHomePoseFailed()) {
        if (!home_error_logged_) {
            std::cerr << "[FSM][STATE_01][ERROR] 机械臂位姿1失败，保持 State01: "
                      << sm->armHomeError() << std::endl;
            home_error_logged_ = true;
        }
        sm->robot_driver->move(0.0f, 0.0f, 0.0f);
        return;
    }

    // 等待3秒并确认机械臂已到位姿1后进入 State02
    if (elapsed_seconds > 3.0 && sm->armHomePoseSucceeded()) {
        std::cout << "[FSM] Ready to Go!" << std::endl;
        // 【核心操作】：触发状态切换！
        sm->changeState(new State02StartObs());
    } else {
        sm->robot_driver->move(0.0f, 0.0f, 0.0f);
    }
}

void State01Init::exit(StateMachine* sm) {
    std::cout << "[FSM] Exit STATE_01_INIT: Starting the race." << std::endl;
}

}
}
