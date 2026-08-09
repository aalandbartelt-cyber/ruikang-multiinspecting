#include "fsm/state_machine.hpp"
#include "fsm/state_base.hpp"
#include "common/json.hpp"
#include "common/path_utils.hpp"
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>
#include <cstring>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

namespace ruikang {
namespace fsm {

namespace {

using json = nlohmann::json;


std::string formatDouble(double value) {
    std::ostringstream stream;
    stream << value;
    return stream.str();
}

} // namespace

void sendGo2TagMode(const std::string& mode) {
    const int sock = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        std::cerr << "[FSM] Go2 tag mode socket failed: errno=" << errno << std::endl;
        return;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(8081);
    if (::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr) != 1) {
        std::cerr << "[FSM] invalid Go2 tag mode host" << std::endl;
        ::close(sock);
        return;
    }

    const std::string payload = "{\"go2_tag_mode\":\"" + mode + "\"}";
    const ssize_t sent = ::sendto(sock, payload.c_str(), payload.size(), 0,
                                  reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
    if (sent < 0) {
        std::cerr << "[FSM] send Go2 tag mode failed: mode=" << mode
                  << " errno=" << errno << std::endl;
    } else {
        std::cout << "[FSM] Go2 front-camera tag mode=" << mode << std::endl;
    }
    ::close(sock);
}

StateMachine::StateMachine(control::RobotDriver* driver,
                           
                           StateBase* initial_state)
    : robot_driver(driver),
      
      current_state(nullptr) {
    if (initial_state) changeState(initial_state);
}

StateMachine::~StateMachine() {
    stopArmHomeWorker();
    if (current_state) {
        current_state->exit(this);
        delete current_state;
    }
}

void StateMachine::changeState(StateBase* new_state) {
    if (current_state) {
        current_state->exit(this);
        delete current_state;
    }
    current_state = new_state;
    if (current_state) current_state->enter(this);
}

void StateMachine::update(const VisionData& data) {
    vision_data = data;
    pollArmHomeWorker();
    if (current_state) current_state->execute(this);
}

bool StateMachine::startArmHomePose(const std::string& reason,
                                    std::optional<double> home_hand_deg) {
    stopArmHomeWorker();

    const std::string worker_path =
        common::envOrExamplePath("RUIKANG_GRASP_WORKER", "arm_grasp_py/roarm_grasp_worker.py");
    const std::string config_path =
        common::envOrExamplePath("RUIKANG_GRASP_CONFIG", "config/aruco_grasp_params.json");
    arm_home_result_path_ =
        "/tmp/ruikang_arm_home_" + std::to_string(::getpid()) + "_" +
        std::to_string(++arm_home_sequence_) + ".json";
    arm_home_reason_ = reason;
    arm_home_error_.clear();
    arm_home_succeeded_ = false;
    arm_home_failed_ = false;
    std::remove(arm_home_result_path_.c_str());

    const pid_t child = ::fork();
    if (child < 0) {
        arm_home_failed_ = true;
        arm_home_error_ = "fork failed for arm home worker: errno=" + std::to_string(errno);
        std::cerr << "[FSM][ARM_HOME][ERROR] " << arm_home_error_ << std::endl;
        return false;
    }

    if (child == 0) {
        if (!std::freopen("/tmp/ruikang_arm_home.log", "w", stdout)) ::_exit(1);
        if (!std::freopen("/tmp/ruikang_arm_home.log", "a", stderr)) ::_exit(1);

        std::vector<std::string> args{
            "python3",
            worker_path,
            "--config",
            config_path,
            "--mode",
            "home",
        };
        if (home_hand_deg.has_value()) {
            args.push_back("--home-hand-deg");
            args.push_back(formatDouble(*home_hand_deg));
        }
        args.push_back("--result");
        args.push_back(arm_home_result_path_);

        std::vector<char*> argv;
        argv.reserve(args.size() + 1);
        for (std::string& arg : args) {
            argv.push_back(arg.data());
        }
        argv.push_back(nullptr);
        ::execvp("python3", argv.data());
        std::perror("[ARM_HOME] execvp python3 failed");
        ::_exit(127);
    }

    arm_home_pid_ = static_cast<int>(child);
    if (home_hand_deg.has_value()) {
        arm_last_home_hand_deg_ = *home_hand_deg;
    }
    std::cout << "[FSM][ARM_HOME] 启动 home worker PID=" << arm_home_pid_
              << " reason=" << reason;
    if (home_hand_deg.has_value()) {
        std::cout << " hand_deg=" << *home_hand_deg;
    }
    std::cout << " log=/tmp/ruikang_arm_home.log" << std::endl;
    return true;
}

bool StateMachine::startArmCargoStow(const std::string& reason, bool known_empty) {
    stopArmHomeWorker();

    const std::string worker_path =
        common::envOrExamplePath("RUIKANG_GRASP_WORKER", "arm_grasp_py/roarm_grasp_worker.py");
    const std::string config_path =
        common::envOrExamplePath("RUIKANG_GRASP_CONFIG", "config/aruco_grasp_params.json");
    const std::string cargo_config_path =
        common::envOrExamplePath("RUIKANG_CARGO_CONFIG", "config/cargo_storage_params.json");
    arm_home_result_path_ =
        "/tmp/ruikang_arm_cargo_stow_" + std::to_string(::getpid()) + "_" +
        std::to_string(++arm_home_sequence_) + ".json";
    arm_home_reason_ = reason;
    arm_home_error_.clear();
    arm_home_succeeded_ = false;
    arm_home_failed_ = false;
    arm_last_home_hand_deg_.reset();
    std::remove(arm_home_result_path_.c_str());

    const pid_t child = ::fork();
    if (child < 0) {
        arm_home_failed_ = true;
        arm_home_error_ = "fork failed for cargo stow worker: errno=" + std::to_string(errno);
        std::cerr << "[FSM][ARM_CARGO_STOW][ERROR] " << arm_home_error_ << std::endl;
        return false;
    }

    if (child == 0) {
        if (!std::freopen("/tmp/ruikang_arm_cargo_stow.log", "w", stdout)) ::_exit(1);
        if (!std::freopen("/tmp/ruikang_arm_cargo_stow.log", "a", stderr)) ::_exit(1);

        std::vector<std::string> args{
            "python3",
            worker_path,
            "--config",
            config_path,
            "--mode",
            "cargo_stow",
            "--cargo-config",
            cargo_config_path,
            "--stow-hand-state",
            known_empty ? "empty" : "holding",
            "--result",
            arm_home_result_path_,
        };
        std::vector<char*> argv;
        argv.reserve(args.size() + 1);
        for (std::string& arg : args) argv.push_back(arg.data());
        argv.push_back(nullptr);
        ::execvp("python3", argv.data());
        std::perror("[ARM_CARGO_STOW] execvp python3 failed");
        ::_exit(127);
    }

    arm_home_pid_ = static_cast<int>(child);
    std::cout << "[FSM][ARM_CARGO_STOW] started PID=" << arm_home_pid_
              << " reason=" << reason
              << " gripper=" << (known_empty ? "empty" : "holding/unknown")
              << " log=/tmp/ruikang_arm_cargo_stow.log" << std::endl;
    return true;
}

void StateMachine::pollArmHomeWorker() {
    if (arm_home_pid_ <= 0) return;

    int child_status = 0;
    const pid_t waited =
        ::waitpid(static_cast<pid_t>(arm_home_pid_), &child_status, WNOHANG);
    if (waited == 0) return;
    if (waited < 0) {
        if (errno == ECHILD) {
            arm_home_pid_ = -1;
            arm_home_failed_ = true;
            arm_home_error_ = "arm home worker disappeared before it could be reaped";
            std::cerr << "[FSM][ARM_HOME][ERROR] " << arm_home_error_ << std::endl;
        }
        return;
    }

    arm_home_pid_ = -1;

    std::string status;
    std::string message;
    std::optional<double> result_home_hand_deg;
    std::ifstream stream(arm_home_result_path_);
    if (stream) {
        try {
            json result;
            stream >> result;
            status = result.value("status", "");
            message = result.value("message", "");
            if (result.contains("home_hand_deg")) {
                result_home_hand_deg = result.at("home_hand_deg").get<double>();
            }
        } catch (const std::exception& exc) {
            message = std::string("could not parse home result: ") + exc.what();
        }
    }

    if (status == "success" && WIFEXITED(child_status) && WEXITSTATUS(child_status) == 0) {
        arm_home_succeeded_ = true;
        arm_home_failed_ = false;
        arm_home_error_.clear();
        if (result_home_hand_deg.has_value()) {
            arm_last_home_hand_deg_ = *result_home_hand_deg;
        }
        std::cout << "[FSM][ARM_HOME] pose completed: " << arm_home_reason_ << std::endl;
        return;
    }

    arm_home_succeeded_ = false;
    arm_home_failed_ = true;
    std::ostringstream error;
    error << "home worker failed";
    if (!message.empty()) {
        error << ": " << message;
    }
    if (WIFEXITED(child_status)) {
        error << " (exit=" << WEXITSTATUS(child_status) << ")";
    } else if (WIFSIGNALED(child_status)) {
        error << " (signal=" << WTERMSIG(child_status) << ")";
    }
    arm_home_error_ = error.str();
    std::cerr << "[FSM][ARM_HOME][ERROR] " << arm_home_error_
              << " reason=" << arm_home_reason_ << std::endl;
}

void StateMachine::stopArmHomeWorker() {
    if (arm_home_pid_ <= 0) return;

    const pid_t pid = static_cast<pid_t>(arm_home_pid_);
    ::kill(pid, SIGTERM);
    for (int retry = 0; retry < 20; ++retry) {
        int child_status = 0;
        const pid_t waited = ::waitpid(pid, &child_status, WNOHANG);
        if (waited == pid || (waited < 0 && errno == ECHILD)) {
            arm_home_pid_ = -1;
            return;
        }
        ::usleep(10000);
    }
    ::kill(pid, SIGKILL);
    ::waitpid(pid, nullptr, 0);
    arm_home_pid_ = -1;
}

bool StateMachine::armHomeWorkerRunning() const {
    return arm_home_pid_ > 0;
}

bool StateMachine::armHomePoseSucceeded() const {
    return arm_home_succeeded_;
}

bool StateMachine::armHomePoseFailed() const {
    return arm_home_failed_;
}

const std::string& StateMachine::armHomeError() const {
    return arm_home_error_;
}

std::optional<double> StateMachine::lastArmHomeHandDeg() const {
    return arm_last_home_hand_deg_;
}

} // namespace fsm
} // namespace ruikang
