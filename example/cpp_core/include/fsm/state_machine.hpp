// include/fsm/state_machine.hpp
#pragma once
#ifndef STATE_MACHINE_HPP
#define STATE_MACHINE_HPP

#include "control/hal/robot_driver.hpp"
#include "common/cargo_state.hpp"
#include "common/udp_receiver.hpp"
#include "control/locomotion/velocity_ctrl.hpp"
#include <optional>
#include <string>

namespace ruikang {
namespace fsm {

// Sends the Go2 front-camera tag-recognition mode to the Python vision service.
// "mixed" recognizes ArUco and round platforms; "round_only" hides ArUco.
void sendGo2TagMode(const std::string& mode);

class StateBase;

class StateMachine {
public:
    control::RobotDriver*  robot_driver;
    StateBase*             current_state;
    VisionData             vision_data;
    control::VelocityCtrl  vel_ctrl;
    
    // Final platform selected in State05 and consumed in State08.
    int memorized_tag = 0;

    // Shared timed-assumption manifest for the fixed dual-slot cargo flow.
    common::CargoManifest cargo;

    StateMachine(control::RobotDriver* driver,
                 
                 StateBase* initial_state);
    ~StateMachine();

    void update(const VisionData& data);
    void changeState(StateBase* new_state);

    bool startArmHomePose(const std::string& reason,
                          std::optional<double> home_hand_deg = std::nullopt);
    // Starts camera-free cargo recovery. known_empty performs direct empty
    // stow; false preserves the holding angle through the calibrated public
    // release pose, opens there, then performs empty stow.
    bool startArmCargoStow(const std::string& reason, bool known_empty);
    void pollArmHomeWorker();
    void stopArmHomeWorker();
    bool armHomeWorkerRunning() const;
    bool armHomePoseSucceeded() const;
    bool armHomePoseFailed() const;
    const std::string& armHomeError() const;
    std::optional<double> lastArmHomeHandDeg() const;

private:
    int arm_home_pid_ = -1;
    int arm_home_sequence_ = 0;
    bool arm_home_succeeded_ = false;
    bool arm_home_failed_ = false;
    std::optional<double> arm_last_home_hand_deg_;
    std::string arm_home_result_path_;
    std::string arm_home_reason_;
    std::string arm_home_error_;
};

} // namespace fsm
} // namespace ruikang

#endif
