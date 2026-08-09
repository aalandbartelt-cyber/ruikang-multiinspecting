#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace ruikang {
namespace common {

constexpr int ARM_TASK_SCHEMA_VERSION = 3;

enum class ArmTaskStatus {
    RUNNING,
    SUCCESS,
    ERROR,
    UNCERTAIN,
};

enum class ArmGripperState {
    UNKNOWN,
    EMPTY,
    HOLDING,
};

struct ArmTaskExpectation {
    std::optional<std::string> slot;
    std::optional<std::string> destination;
    bool require_vacated_place_target = false;
    // Normal cargo tasks must finish stowed and safe for chassis motion. The
    // only supported false expectation is State06's B-slot handoff, where the
    // chassis stays inhibited while the next arm task starts immediately.
    bool expected_arm_safe_for_locomotion_assumed = true;
};

struct ArmTaskResult {
    int schema_version = 0;
    std::string task_id;
    ArmTaskStatus status = ArmTaskStatus::RUNNING;
    std::string mode;
    std::string phase;
    std::string slot;
    std::string destination;
    // Dual-slot outcomes are inferred from completed commands and calibrated
    // settling delays, not from cargo/arm feedback.  SUCCESS is accepted only
    // with state_basis == "timed_assumption" and the matching assumptions.
    std::string state_basis;
    bool destination_assumed = false;
    bool source_empty_assumed = false;
    ArmGripperState gripper_state_assumed = ArmGripperState::UNKNOWN;
    bool arm_safe_for_locomotion_assumed = false;
    // Remains meaningful for RUNNING/ERROR/UNCERTAIN results. Once true, a
    // failed task may have changed physical cargo state and cannot be retried.
    bool cargo_motion_started = false;
    std::int64_t heartbeat_unix_ms = 0;
    std::string message;
    std::optional<std::array<double, 3>> vacated_place_target_mm;
};

// True at the irreversible delivery boundary: release settling completed and
// the worker atomically persisted the destination/source/gripper assumptions.
// A later ERROR/UNCERTAIN result may still carry this committed milestone.
bool armTaskDestinationCommitted(const ArmTaskResult& result) noexcept;

// Pure parsing helpers. They enforce schema version, task identity, all common
// field types, mode-specific success invariants, and optional expectations.
// They never accept a legacy worker result.
bool parseArmTaskResultText(
    const std::string& text,
    const std::string& expected_task_id,
    const std::string& expected_mode,
    const ArmTaskExpectation& expectation,
    ArmTaskResult& output,
    std::string& error
);

bool loadArmTaskResultFile(
    const std::string& path,
    const std::string& expected_task_id,
    const std::string& expected_mode,
    const ArmTaskExpectation& expectation,
    ArmTaskResult& output,
    std::string& error
);

struct ArmTaskRequest {
    std::string python_executable = "python3";
    std::string worker_path;
    std::string config_path;
    std::string result_path;
    std::string log_path;
    std::string mode;
    std::string task_id;
    std::vector<std::string> extra_args;
    ArmTaskExpectation expectation{};
    // Python imports and cold camera/serial discovery can precede the first
    // status file. Subsequent heartbeats use the tighter timeout below.
    std::chrono::milliseconds startup_timeout{15000};
    std::chrono::milliseconds heartbeat_timeout{3000};
    std::chrono::milliseconds cancel_grace{5000};
};

enum class ArmTaskPollStatus {
    IDLE,
    RUNNING,
    CANCEL_PENDING,
    SUCCESS,
    ERROR,
    UNCERTAIN,
    HEARTBEAT_TIMEOUT,
    PROTOCOL_ERROR,
    PROCESS_EXITED,
    CANCELLED,
};

struct ArmTaskPoll {
    ArmTaskPollStatus status = ArmTaskPollStatus::IDLE;
    std::optional<ArmTaskResult> result;
    std::string message;
    int exit_code = -1;
    int term_signal = -1;
    bool child_running = false;

    bool terminal() const noexcept { return !child_running && status != ArmTaskPollStatus::IDLE; }
};

// Creates a process-unique task ID suitable for the strict result contract.
std::string makeArmTaskId(const std::string& prefix);

// POSIX child-process client used by the dual-slot cargo states. It owns at
// most one worker, removes the old result before launch, passes the immutable
// core CLI arguments, validates every status update, watches heartbeat
// progress with a steady clock, and performs TERM -> grace -> KILL cleanup.
class ArmTaskClient {
public:
    ArmTaskClient() = default;
    ~ArmTaskClient();

    ArmTaskClient(const ArmTaskClient&) = delete;
    ArmTaskClient& operator=(const ArmTaskClient&) = delete;
    ArmTaskClient(ArmTaskClient&&) = delete;
    ArmTaskClient& operator=(ArmTaskClient&&) = delete;

    bool start(const ArmTaskRequest& request, std::string* error = nullptr);
    ArmTaskPoll poll();

    // Non-blocking: sends SIGTERM once. poll() escalates to SIGKILL after the
    // configured grace period if the child remains alive.
    bool requestCancel(std::string* error = nullptr);

    // Blocking bounded cleanup, primarily for state exit/destruction.
    bool cancelAndWait(std::string* error = nullptr);

    bool running() const noexcept { return child_pid_ > 0; }
    int pid() const noexcept { return child_pid_; }
    const std::string& taskId() const noexcept { return request_.task_id; }
    const std::optional<ArmTaskResult>& lastResult() const noexcept { return last_result_; }

private:
    bool refreshResult(std::string& error);
    bool sendSignal(int signal_number, std::string* error);
    void resetRuntimeState();
    ArmTaskPoll makePoll(ArmTaskPollStatus status, const std::string& message) const;

    ArmTaskRequest request_{};
    int child_pid_ = -1;
    std::optional<ArmTaskResult> last_result_;
    std::int64_t last_heartbeat_value_ = -1;
    std::chrono::steady_clock::time_point last_heartbeat_observed_{};
    std::chrono::steady_clock::time_point cancel_requested_at_{};
    bool cancel_requested_ = false;
    bool kill_sent_ = false;
    bool heartbeat_timed_out_ = false;
    bool protocol_failed_ = false;
    std::string protocol_error_;
    int last_exit_code_ = -1;
    int last_term_signal_ = -1;
};

const char* armTaskStatusName(ArmTaskStatus status) noexcept;
const char* armGripperStateName(ArmGripperState state) noexcept;
const char* armTaskPollStatusName(ArmTaskPollStatus status) noexcept;

} // namespace common
} // namespace ruikang
