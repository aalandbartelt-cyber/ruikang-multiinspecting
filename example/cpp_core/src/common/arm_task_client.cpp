#include "common/arm_task_client.hpp"

#include "common/json.hpp"

#include <atomic>
#include <cerrno>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#include <signal.h>

namespace ruikang {
namespace common {

namespace {

using json = nlohmann::json;

bool fail(std::string& error, const std::string& message) {
    error = message;
    return false;
}

bool isSupportedMode(const std::string& mode) {
    return mode == "external_to_slot" || mode == "slot_to_place";
}

bool isValidSlot(const std::string& slot) {
    return slot == "A" || slot == "B";
}

bool isValidDestination(const std::string& destination) {
    return destination == "back_slot_a" ||
           destination == "back_slot_b" ||
           destination == "state06_platform" ||
           destination == "final_platform_1" ||
           destination == "final_platform_2";
}

std::string expectedBackSlotDestination(const std::string& slot) {
    if (slot == "A") return "back_slot_a";
    if (slot == "B") return "back_slot_b";
    return "";
}

bool isState06UnsafeHandoffExpectation(
    const std::string& task_id,
    const std::string& mode,
    const ArmTaskExpectation& expectation
) {
    return task_id.compare(0, std::strlen("state06-external-b:"), "state06-external-b:") == 0 &&
           mode == "external_to_slot" &&
           expectation.slot.has_value() && *expectation.slot == "B" &&
           expectation.destination.has_value() &&
           *expectation.destination == "back_slot_b" &&
           expectation.require_vacated_place_target;
}

bool isValidTaskId(const std::string& task_id) {
    if (task_id.empty() || task_id.size() > 128) return false;
    for (unsigned char ch : task_id) {
        if (!(std::isalnum(ch) || ch == '_' || ch == '-' || ch == '.' || ch == ':')) {
            return false;
        }
    }
    return true;
}

bool isAllowedResultField(const std::string& name) {
    static const char* const allowed[] = {
        "schema_version", "task_id", "status", "mode", "phase",
        "slot", "destination", "state_basis",
        "destination_assumed", "source_empty_assumed",
        "gripper_state_assumed", "arm_safe_for_locomotion_assumed",
        "cargo_motion_started",
        "heartbeat_unix_ms", "message", "vacated_place_target_mm",
    };
    for (const char* candidate : allowed) {
        if (name == candidate) return true;
    }
    return false;
}

bool isProtectedArgument(const std::string& argument) {
    static const char* const protected_names[] = {
        "--config", "--mode", "--task-id", "--result",
    };
    for (const char* name : protected_names) {
        if (argument == name) return true;
        const std::string prefix = std::string(name) + "=";
        if (argument.compare(0, prefix.size(), prefix) == 0) return true;
    }
    return false;
}

bool readExtraOption(
    const std::vector<std::string>& arguments,
    const std::string& option,
    std::size_t value_count,
    bool required,
    bool& present,
    std::vector<std::string>& values,
    std::string& error
) {
    present = false;
    values.clear();
    for (std::size_t index = 0; index < arguments.size(); ++index) {
        if (arguments[index] != option) continue;
        if (present) {
            error = "extra_args contains duplicate option '" + option + "'";
            return false;
        }
        if (index + value_count >= arguments.size()) {
            error = "extra_args option '" + option + "' is missing values";
            return false;
        }
        present = true;
        for (std::size_t offset = 0; offset < value_count; ++offset) {
            values.push_back(arguments[index + offset + 1]);
        }
    }
    if (required && !present) {
        error = "extra_args requires option '" + option + "'";
        return false;
    }
    return true;
}

bool parseOptionInt(
    const std::string& value,
    const std::string& option,
    int& output,
    std::string& error
) {
    try {
        std::size_t parsed = 0;
        output = std::stoi(value, &parsed);
        if (parsed != value.size()) throw std::runtime_error("trailing characters");
        return true;
    } catch (const std::exception&) {
        error = "option '" + option + "' requires an integer";
        return false;
    }
}

bool parseFiniteOptionDouble(
    const std::string& value,
    const std::string& option,
    std::string& error
) {
    try {
        std::size_t parsed = 0;
        const double number = std::stod(value, &parsed);
        if (parsed != value.size() || !std::isfinite(number)) {
            throw std::runtime_error("invalid number");
        }
        return true;
    } catch (const std::exception&) {
        error = "option '" + option + "' requires finite numeric values";
        return false;
    }
}

const json& requireField(const json& value, const char* name) {
    if (!value.contains(name)) {
        throw std::runtime_error(std::string("missing required field '") + name + "'");
    }
    return value.at(name);
}

std::string requireString(const json& value, const char* name, bool allow_empty = true) {
    const json& field = requireField(value, name);
    if (!field.is_string()) {
        throw std::runtime_error(std::string("field '") + name + "' must be a string");
    }
    const std::string result = field.get<std::string>();
    if (!allow_empty && result.empty()) {
        throw std::runtime_error(std::string("field '") + name + "' must not be empty");
    }
    return result;
}

bool requireBool(const json& value, const char* name) {
    const json& field = requireField(value, name);
    if (!field.is_boolean()) {
        throw std::runtime_error(std::string("field '") + name + "' must be boolean");
    }
    return field.get<bool>();
}

int requireInt(const json& value, const char* name) {
    const json& field = requireField(value, name);
    if (!field.is_number_integer() && !field.is_number_unsigned()) {
        throw std::runtime_error(std::string("field '") + name + "' must be an integer");
    }
    return field.get<int>();
}

std::int64_t requireInt64(const json& value, const char* name) {
    const json& field = requireField(value, name);
    if (!field.is_number_integer() && !field.is_number_unsigned()) {
        throw std::runtime_error(std::string("field '") + name + "' must be an integer");
    }
    return field.get<std::int64_t>();
}

ArmTaskStatus parseStatus(const std::string& value) {
    if (value == "running") return ArmTaskStatus::RUNNING;
    if (value == "success") return ArmTaskStatus::SUCCESS;
    if (value == "error") return ArmTaskStatus::ERROR;
    if (value == "uncertain") return ArmTaskStatus::UNCERTAIN;
    throw std::runtime_error("field 'status' has unsupported value '" + value + "'");
}

ArmGripperState parseAssumedGripperState(const std::string& value) {
    if (value == "unknown") return ArmGripperState::UNKNOWN;
    if (value == "empty") return ArmGripperState::EMPTY;
    if (value == "holding") return ArmGripperState::HOLDING;
    throw std::runtime_error(
        "field 'gripper_state_assumed' has unsupported value '" + value + "'"
    );
}

std::optional<std::array<double, 3>> parseOptionalTarget(const json& value) {
    if (!value.contains("vacated_place_target_mm")) return std::nullopt;
    const json& field = value.at("vacated_place_target_mm");
    if (!field.is_array() || field.size() != 3) {
        throw std::runtime_error("field 'vacated_place_target_mm' must be a three-element array");
    }
    std::array<double, 3> target{};
    for (std::size_t index = 0; index < target.size(); ++index) {
        if (!field.at(index).is_number()) {
            throw std::runtime_error("field 'vacated_place_target_mm' must contain numbers");
        }
        target[index] = field.at(index).get<double>();
        if (!std::isfinite(target[index])) {
            throw std::runtime_error("field 'vacated_place_target_mm' must contain finite numbers");
        }
    }
    return target;
}

std::string childStatusDescription(int exit_code, int term_signal) {
    if (exit_code >= 0) return "child exited with code " + std::to_string(exit_code);
    if (term_signal >= 0) return "child terminated by signal " + std::to_string(term_signal);
    return "child process exited";
}

bool validateCargoExtraArguments(const ArmTaskRequest& request, std::string& error) {
    bool present = false;
    std::vector<std::string> values;
    if (!readExtraOption(
            request.extra_args, "--cargo-config", 1, true, present, values, error)) {
        return false;
    }
    if (values[0].empty()) {
        error = "option '--cargo-config' must not be empty";
        return false;
    }

    if (!readExtraOption(request.extra_args, "--slot", 1, true, present, values, error)) {
        return false;
    }
    if (values[0] != *request.expectation.slot) {
        error = "CLI --slot does not match the strict result expectation";
        return false;
    }

    bool marker_present = false;
    std::vector<std::string> marker_values;
    if (!readExtraOption(
            request.extra_args,
            "--marker-id",
            1,
            false,
            marker_present,
            marker_values,
            error)) {
        return false;
    }

    bool expected_marker_present = false;
    std::vector<std::string> expected_marker_values;
    if (!readExtraOption(
            request.extra_args,
            "--expected-marker-id",
            1,
            false,
            expected_marker_present,
            expected_marker_values,
            error)) {
        return false;
    }

    bool point_present = false;
    std::vector<std::string> point_values;
    if (!readExtraOption(
            request.extra_args,
            "--place-target-mm",
            3,
            false,
            point_present,
            point_values,
            error)) {
        return false;
    }

    bool platform_present = false;
    std::vector<std::string> platform_values;
    if (!readExtraOption(
            request.extra_args,
            "--platform-id",
            1,
            false,
            platform_present,
            platform_values,
            error)) {
        return false;
    }

    bool capture_vacated_present = false;
    std::vector<std::string> capture_vacated_values;
    if (!readExtraOption(
            request.extra_args,
            "--capture-vacated-target",
            0,
            false,
            capture_vacated_present,
            capture_vacated_values,
            error)) {
        return false;
    }

    if (request.mode == "external_to_slot") {
        if (point_present || platform_present) {
            error = "external_to_slot received slot_to_place-only CLI options";
            return false;
        }
        if (marker_present || expected_marker_present) {
            error = "cargo tasks use any-marker localization and forbid marker-ID CLI options";
            return false;
        }
        if (capture_vacated_present != request.expectation.require_vacated_place_target) {
            error = "CLI --capture-vacated-target must match the strict vacated-target expectation";
            return false;
        }
        return true;
    }

    if (capture_vacated_present) {
        error = "slot_to_place forbids --capture-vacated-target";
        return false;
    }
    if (marker_present || expected_marker_present) {
        error = "cargo tasks use any-marker localization and forbid marker-ID CLI options";
        return false;
    }
    if (point_present == platform_present) {
        error = "slot_to_place requires exactly one of --place-target-mm or --platform-id";
        return false;
    }
    if (point_present) {
        if (*request.expectation.destination != "state06_platform") {
            error = "CLI --place-target-mm requires destination expectation 'state06_platform'";
            return false;
        }
        for (const std::string& value : point_values) {
            if (!parseFiniteOptionDouble(value, "--place-target-mm", error)) return false;
        }
        return true;
    }

    int platform_id = 0;
    if (!parseOptionInt(platform_values[0], "--platform-id", platform_id, error) ||
        (platform_id != 1 && platform_id != 2)) {
        if (error.empty()) error = "--platform-id must be 1 or 2";
        return false;
    }
    if (*request.expectation.destination != "final_platform_" + std::to_string(platform_id)) {
        error = "CLI --platform-id does not match the strict result expectation";
        return false;
    }
    return true;
}

} // namespace

const char* armTaskStatusName(ArmTaskStatus status) noexcept {
    switch (status) {
        case ArmTaskStatus::RUNNING:   return "running";
        case ArmTaskStatus::SUCCESS:   return "success";
        case ArmTaskStatus::ERROR:     return "error";
        case ArmTaskStatus::UNCERTAIN: return "uncertain";
    }
    return "unknown";
}

const char* armGripperStateName(ArmGripperState state) noexcept {
    switch (state) {
        case ArmGripperState::UNKNOWN: return "unknown";
        case ArmGripperState::EMPTY:   return "empty";
        case ArmGripperState::HOLDING: return "holding";
    }
    return "unknown";
}

const char* armTaskPollStatusName(ArmTaskPollStatus status) noexcept {
    switch (status) {
        case ArmTaskPollStatus::IDLE:              return "idle";
        case ArmTaskPollStatus::RUNNING:           return "running";
        case ArmTaskPollStatus::CANCEL_PENDING:    return "cancel_pending";
        case ArmTaskPollStatus::SUCCESS:           return "success";
        case ArmTaskPollStatus::ERROR:             return "error";
        case ArmTaskPollStatus::UNCERTAIN:         return "uncertain";
        case ArmTaskPollStatus::HEARTBEAT_TIMEOUT: return "heartbeat_timeout";
        case ArmTaskPollStatus::PROTOCOL_ERROR:    return "protocol_error";
        case ArmTaskPollStatus::PROCESS_EXITED:    return "process_exited";
        case ArmTaskPollStatus::CANCELLED:         return "cancelled";
    }
    return "unknown";
}

bool armTaskDestinationCommitted(const ArmTaskResult& result) noexcept {
    if (!result.destination_assumed || !result.cargo_motion_started ||
        result.state_basis != "timed_assumption" ||
        result.gripper_state_assumed != ArmGripperState::EMPTY) {
        return false;
    }
    if (result.mode == "external_to_slot") return !result.source_empty_assumed;
    if (result.mode == "slot_to_place") return result.source_empty_assumed;
    return false;
}

bool parseArmTaskResultText(
    const std::string& text,
    const std::string& expected_task_id,
    const std::string& expected_mode,
    const ArmTaskExpectation& expectation,
    ArmTaskResult& output,
    std::string& error
) {
    error.clear();
    try {
        const json value = json::parse(text);
        if (!value.is_object()) {
            return fail(error, "arm task result root must be a JSON object");
        }
        for (auto field = value.begin(); field != value.end(); ++field) {
            if (!isAllowedResultField(field.key())) {
                return fail(error, "unexpected arm task result field '" + field.key() + "'");
            }
        }

        ArmTaskResult parsed;
        parsed.schema_version = requireInt(value, "schema_version");
        if (parsed.schema_version != ARM_TASK_SCHEMA_VERSION) {
            return fail(
                error,
                "unsupported arm task schema_version=" + std::to_string(parsed.schema_version) +
                "; expected " + std::to_string(ARM_TASK_SCHEMA_VERSION)
            );
        }

        parsed.task_id = requireString(value, "task_id", false);
        if (!isValidTaskId(parsed.task_id)) {
            return fail(error, "field 'task_id' violates the strict task-id syntax");
        }
        if (parsed.task_id != expected_task_id) {
            return fail(
                error,
                "arm task_id mismatch: got '" + parsed.task_id +
                "', expected '" + expected_task_id + "'"
            );
        }

        parsed.status = parseStatus(requireString(value, "status", false));
        parsed.mode = requireString(value, "mode", false);
        if (parsed.mode != expected_mode) {
            return fail(
                error,
                "arm task mode mismatch: got '" + parsed.mode +
                "', expected '" + expected_mode + "'"
            );
        }
        if (!isSupportedMode(parsed.mode)) {
            return fail(error, "strict arm task protocol does not support mode '" + parsed.mode + "'");
        }

        parsed.phase = requireString(value, "phase", false);
        parsed.slot = requireString(value, "slot", false);
        if (!isValidSlot(parsed.slot)) {
            return fail(error, "field 'slot' must be 'A' or 'B'");
        }
        parsed.destination = requireString(value, "destination", false);
        if (!isValidDestination(parsed.destination)) {
            return fail(error, "field 'destination' has unsupported value '" + parsed.destination + "'");
        }
        parsed.state_basis = requireString(value, "state_basis", false);
        if (parsed.state_basis != "unknown" && parsed.state_basis != "timed_assumption") {
            return fail(
                error,
                "field 'state_basis' must be 'unknown' or 'timed_assumption'"
            );
        }
        parsed.destination_assumed = requireBool(value, "destination_assumed");
        parsed.source_empty_assumed = requireBool(value, "source_empty_assumed");
        parsed.gripper_state_assumed = parseAssumedGripperState(
            requireString(value, "gripper_state_assumed", false)
        );
        parsed.arm_safe_for_locomotion_assumed = requireBool(
            value, "arm_safe_for_locomotion_assumed"
        );
        parsed.cargo_motion_started = requireBool(value, "cargo_motion_started");
        parsed.heartbeat_unix_ms = requireInt64(value, "heartbeat_unix_ms");
        if (parsed.heartbeat_unix_ms < 0) {
            return fail(error, "field 'heartbeat_unix_ms' must be non-negative");
        }
        parsed.message = requireString(value, "message", true);
        parsed.vacated_place_target_mm = parseOptionalTarget(value);

        if (parsed.destination_assumed && !armTaskDestinationCommitted(parsed)) {
            return fail(
                error,
                "destination_assumed=true requires a timed-assumption state, "
                "cargo_motion_started=true, an empty gripper and mode-correct source state"
            );
        }
        if (parsed.source_empty_assumed &&
            (parsed.mode != "slot_to_place" || !parsed.destination_assumed)) {
            return fail(
                error,
                "source_empty_assumed=true requires a committed slot_to_place destination"
            );
        }
        if (parsed.arm_safe_for_locomotion_assumed &&
            !armTaskDestinationCommitted(parsed)) {
            return fail(
                error,
                "arm_safe_for_locomotion_assumed=true requires a committed destination"
            );
        }
        if (expectation.require_vacated_place_target && parsed.destination_assumed &&
            !parsed.vacated_place_target_mm.has_value()) {
            return fail(
                error,
                "committed task did not return required vacated_place_target_mm"
            );
        }

        if (expectation.slot.has_value() && parsed.slot != *expectation.slot) {
            return fail(
                error,
                "arm task slot mismatch: got '" + parsed.slot +
                "', expected '" + *expectation.slot + "'"
            );
        }
        if (expectation.destination.has_value() && parsed.destination != *expectation.destination) {
            return fail(
                error,
                "arm task destination mismatch: got '" + parsed.destination +
                "', expected '" + *expectation.destination + "'"
            );
        }
        if (parsed.mode == "external_to_slot") {
            const std::string expected_destination = expectedBackSlotDestination(parsed.slot);
            if (parsed.destination != expected_destination) {
                return fail(
                    error,
                    "external_to_slot destination must be '" + expected_destination + "'"
                );
            }
        } else if (parsed.mode == "slot_to_place") {
            if (parsed.destination == "back_slot_a" || parsed.destination == "back_slot_b") {
                return fail(error, "slot_to_place destination must be a field platform");
            }
        }

        if (parsed.status == ArmTaskStatus::SUCCESS) {
            if (parsed.state_basis != "timed_assumption") {
                return fail(
                    error,
                    "successful arm task must have state_basis='timed_assumption'"
                );
            }
            if (!parsed.destination_assumed) {
                return fail(error, "successful arm task must have destination_assumed=true");
            }
            if (parsed.gripper_state_assumed != ArmGripperState::EMPTY) {
                return fail(
                    error,
                    "successful arm task must finish with gripper_state_assumed='empty'"
                );
            }
            if (!expectation.expected_arm_safe_for_locomotion_assumed &&
                !isState06UnsafeHandoffExpectation(
                    expected_task_id, expected_mode, expectation)) {
                return fail(
                    error,
                    "arm_safe_for_locomotion_assumed=false may only be expected for "
                    "the State06 external-to-B capture-vacated handoff"
                );
            }
            if (parsed.arm_safe_for_locomotion_assumed !=
                expectation.expected_arm_safe_for_locomotion_assumed) {
                return fail(
                    error,
                    "successful arm task arm_safe_for_locomotion_assumed mismatch: got " +
                    std::string(parsed.arm_safe_for_locomotion_assumed ? "true" : "false") +
                    ", expected " +
                    (expectation.expected_arm_safe_for_locomotion_assumed ? "true" : "false")
                );
            }
            if (!parsed.cargo_motion_started) {
                return fail(
                    error,
                    "successful arm task must have cargo_motion_started=true"
                );
            }
            if (parsed.mode == "slot_to_place" && !parsed.source_empty_assumed) {
                return fail(
                    error,
                    "successful slot_to_place must have source_empty_assumed=true"
                );
            }
            if (parsed.mode == "external_to_slot" && parsed.source_empty_assumed) {
                return fail(
                    error,
                    "successful external_to_slot must have source_empty_assumed=false"
                );
            }
            if (expectation.require_vacated_place_target &&
                !parsed.vacated_place_target_mm.has_value()) {
                return fail(error, "successful task did not return required vacated_place_target_mm");
            }
        }

        if ((parsed.status == ArmTaskStatus::ERROR ||
             parsed.status == ArmTaskStatus::UNCERTAIN) && parsed.message.empty()) {
            return fail(error, "error/uncertain arm task result must contain a non-empty message");
        }
        output = std::move(parsed);
        return true;
    } catch (const std::exception& exc) {
        return fail(error, std::string("invalid arm task result: ") + exc.what());
    }
}

bool loadArmTaskResultFile(
    const std::string& path,
    const std::string& expected_task_id,
    const std::string& expected_mode,
    const ArmTaskExpectation& expectation,
    ArmTaskResult& output,
    std::string& error
) {
    std::ifstream stream(path);
    if (!stream) {
        return fail(error, "could not open arm task result file '" + path + "'");
    }
    std::ostringstream buffer;
    buffer << stream.rdbuf();
    if (!stream.good() && !stream.eof()) {
        return fail(error, "could not read arm task result file '" + path + "'");
    }
    return parseArmTaskResultText(
        buffer.str(), expected_task_id, expected_mode, expectation, output, error
    );
}

std::string makeArmTaskId(const std::string& prefix) {
    static std::atomic<std::uint64_t> sequence{0};
    std::string safe_prefix;
    safe_prefix.reserve(prefix.size());
    for (unsigned char ch : prefix) {
        safe_prefix.push_back(
            (std::isalnum(ch) || ch == '_' || ch == '-' || ch == '.')
                ? static_cast<char>(ch)
                : '_'
        );
        if (safe_prefix.size() >= 48) break;
    }
    if (safe_prefix.empty()) safe_prefix = "arm";
    const auto ticks = std::chrono::steady_clock::now().time_since_epoch().count();
    return safe_prefix + ":" + std::to_string(static_cast<long long>(::getpid())) +
           ":" + std::to_string(static_cast<long long>(ticks)) +
           ":" + std::to_string(++sequence);
}

ArmTaskClient::~ArmTaskClient() {
    cancelAndWait(nullptr);
}

void ArmTaskClient::resetRuntimeState() {
    child_pid_ = -1;
    last_result_.reset();
    last_heartbeat_value_ = -1;
    last_heartbeat_observed_ = std::chrono::steady_clock::time_point{};
    cancel_requested_at_ = std::chrono::steady_clock::time_point{};
    cancel_requested_ = false;
    kill_sent_ = false;
    heartbeat_timed_out_ = false;
    protocol_failed_ = false;
    protocol_error_.clear();
    last_exit_code_ = -1;
    last_term_signal_ = -1;
}

bool ArmTaskClient::start(const ArmTaskRequest& request, std::string* error) {
    if (child_pid_ > 0) {
        if (error) *error = "an arm task worker is already running";
        return false;
    }
    if (request.python_executable.empty() || request.worker_path.empty() ||
        request.config_path.empty() || request.result_path.empty() ||
        request.log_path.empty()) {
        if (error) *error = "arm task launch paths and python executable must not be empty";
        return false;
    }
    if (!isSupportedMode(request.mode)) {
        if (error) *error = "unsupported strict arm task mode '" + request.mode + "'";
        return false;
    }
    if (!isValidTaskId(request.task_id)) {
        if (error) {
            *error = "task_id must contain 1..128 ASCII letters, digits, '.', '_', '-' or ':'";
        }
        return false;
    }
    if (request.startup_timeout.count() <= 0 || request.heartbeat_timeout.count() <= 0 ||
        request.cancel_grace.count() < 0) {
        if (error) {
            *error = "startup_timeout and heartbeat_timeout must be positive; "
                     "cancel_grace must be non-negative";
        }
        return false;
    }
    if (request.expectation.slot.has_value() && !isValidSlot(*request.expectation.slot)) {
        if (error) *error = "expected slot must be 'A' or 'B'";
        return false;
    }
    if (request.expectation.destination.has_value() &&
        !isValidDestination(*request.expectation.destination)) {
        if (error) *error = "expected destination is not part of the strict cargo protocol";
        return false;
    }
    if (!request.expectation.slot.has_value() ||
        !request.expectation.destination.has_value()) {
        if (error) *error = "strict arm task launch requires expected slot and destination";
        return false;
    }
    if (request.mode == "external_to_slot" &&
        *request.expectation.destination !=
            expectedBackSlotDestination(*request.expectation.slot)) {
        if (error) *error = "external_to_slot expectation must target its requested back slot";
        return false;
    }
    if (!request.expectation.expected_arm_safe_for_locomotion_assumed &&
        !isState06UnsafeHandoffExpectation(
            request.task_id, request.mode, request.expectation)) {
        if (error) {
            *error = "arm_safe_for_locomotion_assumed=false may only be expected for "
                     "the State06 external-to-B capture-vacated handoff";
        }
        return false;
    }
    if (request.mode == "slot_to_place") {
        if (*request.expectation.destination == "back_slot_a" ||
            *request.expectation.destination == "back_slot_b") {
            if (error) *error = "slot_to_place expectation must target a field platform";
            return false;
        }
    }
    for (const std::string& argument : request.extra_args) {
        if (isProtectedArgument(argument)) {
            if (error) *error = "extra_args may not override protected option '" + argument + "'";
            return false;
        }
    }
    std::string cargo_argument_error;
    if (!validateCargoExtraArguments(request, cargo_argument_error)) {
        if (error) *error = cargo_argument_error;
        return false;
    }

    errno = 0;
    if (std::remove(request.result_path.c_str()) != 0 && errno != ENOENT) {
        if (error) {
            *error = "could not remove stale result file '" + request.result_path +
                     "': " + std::strerror(errno);
        }
        return false;
    }

    std::vector<std::string> arguments{
        request.python_executable,
        request.worker_path,
        "--config",
        request.config_path,
        "--mode",
        request.mode,
        "--task-id",
        request.task_id,
        "--result",
        request.result_path,
    };
    arguments.insert(arguments.end(), request.extra_args.begin(), request.extra_args.end());

    std::vector<char*> argv;
    argv.reserve(arguments.size() + 1);
    for (std::string& argument : arguments) {
        argv.push_back(const_cast<char*>(argument.c_str()));
    }
    argv.push_back(nullptr);

    const pid_t child = ::fork();
    if (child < 0) {
        if (error) *error = "fork failed for arm task: " + std::string(std::strerror(errno));
        return false;
    }

    if (child == 0) {
        const int log_fd = ::open(
            request.log_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644
        );
        if (log_fd < 0) ::_exit(126);
        if (::dup2(log_fd, STDOUT_FILENO) < 0 || ::dup2(log_fd, STDERR_FILENO) < 0) {
            ::close(log_fd);
            ::_exit(126);
        }
        if (log_fd != STDOUT_FILENO && log_fd != STDERR_FILENO) ::close(log_fd);
        ::execvp(request.python_executable.c_str(), argv.data());
        ::_exit(127);
    }

    resetRuntimeState();
    request_ = request;
    child_pid_ = static_cast<int>(child);
    last_heartbeat_observed_ = std::chrono::steady_clock::now();
    if (error) error->clear();
    return true;
}

bool ArmTaskClient::refreshResult(std::string& error) {
    ArmTaskResult parsed;
    if (!loadArmTaskResultFile(
            request_.result_path,
            request_.task_id,
            request_.mode,
            request_.expectation,
            parsed,
            error)) {
        return false;
    }

    if (last_heartbeat_value_ >= 0 && parsed.heartbeat_unix_ms < last_heartbeat_value_) {
        error = "arm task heartbeat_unix_ms moved backwards";
        return false;
    }
    if (last_result_.has_value()) {
        const ArmTaskResult& previous = *last_result_;
        if (previous.cargo_motion_started && !parsed.cargo_motion_started) {
            error = "arm task cargo_motion_started regressed from true to false";
            return false;
        }
        if (previous.destination_assumed && !parsed.destination_assumed) {
            error = "arm task destination_assumed regressed from true to false";
            return false;
        }
        if (previous.source_empty_assumed && !parsed.source_empty_assumed) {
            error = "arm task source_empty_assumed regressed from true to false";
            return false;
        }
        if (previous.arm_safe_for_locomotion_assumed &&
            !parsed.arm_safe_for_locomotion_assumed) {
            error = "arm task arm_safe_for_locomotion_assumed regressed from true to false";
            return false;
        }
        if (previous.vacated_place_target_mm.has_value()) {
            if (!parsed.vacated_place_target_mm.has_value() ||
                *parsed.vacated_place_target_mm != *previous.vacated_place_target_mm) {
                error = "arm task vacated_place_target_mm changed after publication";
                return false;
            }
        }
    }
    if (parsed.heartbeat_unix_ms != last_heartbeat_value_) {
        last_heartbeat_value_ = parsed.heartbeat_unix_ms;
        last_heartbeat_observed_ = std::chrono::steady_clock::now();
    }
    last_result_ = std::move(parsed);
    return true;
}

bool ArmTaskClient::sendSignal(int signal_number, std::string* error) {
    if (child_pid_ <= 0) {
        if (error) error->clear();
        return true;
    }
    if (::kill(static_cast<pid_t>(child_pid_), signal_number) == 0 || errno == ESRCH) {
        if (error) error->clear();
        return true;
    }
    if (error) {
        *error = "could not signal arm task PID " + std::to_string(child_pid_) +
                 ": " + std::strerror(errno);
    }
    return false;
}

bool ArmTaskClient::requestCancel(std::string* error) {
    if (child_pid_ <= 0) {
        if (error) error->clear();
        return true;
    }
    if (cancel_requested_) {
        if (error) error->clear();
        return true;
    }
    if (!sendSignal(SIGTERM, error)) return false;
    cancel_requested_ = true;
    cancel_requested_at_ = std::chrono::steady_clock::now();
    return true;
}

ArmTaskPoll ArmTaskClient::makePoll(
    ArmTaskPollStatus status,
    const std::string& message
) const {
    ArmTaskPoll result;
    result.status = status;
    result.result = last_result_;
    result.message = message;
    result.exit_code = last_exit_code_;
    result.term_signal = last_term_signal_;
    result.child_running = child_pid_ > 0;
    return result;
}

ArmTaskPoll ArmTaskClient::poll() {
    if (child_pid_ <= 0) {
        if (heartbeat_timed_out_) {
            return makePoll(ArmTaskPollStatus::HEARTBEAT_TIMEOUT, "arm task heartbeat timed out");
        }
        if (protocol_failed_) {
            return makePoll(ArmTaskPollStatus::PROTOCOL_ERROR, protocol_error_);
        }
        if (cancel_requested_) {
            return makePoll(ArmTaskPollStatus::CANCELLED, "arm task was cancelled");
        }
        if (last_result_.has_value()) {
            switch (last_result_->status) {
                case ArmTaskStatus::SUCCESS:
                    if (last_exit_code_ == 0) {
                        return makePoll(ArmTaskPollStatus::SUCCESS, last_result_->message);
                    }
                    return makePoll(
                        ArmTaskPollStatus::PROCESS_EXITED,
                        "worker reported success but " +
                            childStatusDescription(last_exit_code_, last_term_signal_)
                    );
                case ArmTaskStatus::ERROR:
                    return makePoll(ArmTaskPollStatus::ERROR, last_result_->message);
                case ArmTaskStatus::UNCERTAIN:
                    return makePoll(ArmTaskPollStatus::UNCERTAIN, last_result_->message);
                case ArmTaskStatus::RUNNING:
                    break;
            }
        }
        if (last_exit_code_ >= 0 || last_term_signal_ >= 0) {
            return makePoll(
                ArmTaskPollStatus::PROCESS_EXITED,
                childStatusDescription(last_exit_code_, last_term_signal_) +
                    " before a terminal strict result"
            );
        }
        return makePoll(ArmTaskPollStatus::IDLE, "");
    }

    if (::access(request_.result_path.c_str(), F_OK) == 0) {
        std::string parse_error;
        if (!refreshResult(parse_error)) {
            protocol_failed_ = true;
            protocol_error_ = parse_error;
            requestCancel(nullptr);
        }
    }

    const auto now = std::chrono::steady_clock::now();
    const auto heartbeat_limit =
        last_heartbeat_value_ < 0 ? request_.startup_timeout : request_.heartbeat_timeout;
    if (!heartbeat_timed_out_ && !protocol_failed_ &&
        now - last_heartbeat_observed_ > heartbeat_limit) {
        heartbeat_timed_out_ = true;
        requestCancel(nullptr);
    }

    if (cancel_requested_ && !kill_sent_ &&
        now - cancel_requested_at_ > request_.cancel_grace) {
        if (sendSignal(SIGKILL, nullptr)) kill_sent_ = true;
    }

    int child_status = 0;
    const pid_t waited = ::waitpid(static_cast<pid_t>(child_pid_), &child_status, WNOHANG);
    if (waited == static_cast<pid_t>(child_pid_)) {
        if (WIFEXITED(child_status)) last_exit_code_ = WEXITSTATUS(child_status);
        if (WIFSIGNALED(child_status)) last_term_signal_ = WTERMSIG(child_status);
        // Close the race where the child atomically publishes its terminal
        // result after the first access() above but immediately before exit.
        if (!protocol_failed_ && ::access(request_.result_path.c_str(), F_OK) == 0) {
            std::string final_parse_error;
            if (!refreshResult(final_parse_error)) {
                protocol_failed_ = true;
                protocol_error_ = final_parse_error;
            }
        }
        child_pid_ = -1;
        return poll();
    }
    if (waited < 0 && errno == ECHILD) {
        child_pid_ = -1;
        protocol_failed_ = true;
        protocol_error_ = "arm task child disappeared before it could be reaped";
        return poll();
    }
    if (waited < 0 && errno != EINTR) {
        protocol_failed_ = true;
        protocol_error_ = "waitpid failed for arm task: " + std::string(std::strerror(errno));
        requestCancel(nullptr);
    }

    if (heartbeat_timed_out_) {
        return makePoll(ArmTaskPollStatus::HEARTBEAT_TIMEOUT, "arm task heartbeat timed out");
    }
    if (protocol_failed_) {
        return makePoll(ArmTaskPollStatus::PROTOCOL_ERROR, protocol_error_);
    }
    if (cancel_requested_) {
        return makePoll(ArmTaskPollStatus::CANCEL_PENDING, "waiting for arm task cancellation");
    }
    return makePoll(ArmTaskPollStatus::RUNNING, "");
}

bool ArmTaskClient::cancelAndWait(std::string* error) {
    if (child_pid_ <= 0) {
        if (error) error->clear();
        return true;
    }
    if (!requestCancel(error)) return false;

    const auto deadline = cancel_requested_at_ + request_.cancel_grace;
    while (child_pid_ > 0 && std::chrono::steady_clock::now() <= deadline) {
        poll();
        if (child_pid_ <= 0) break;
        ::usleep(10000);
    }

    if (child_pid_ > 0) {
        if (!sendSignal(SIGKILL, error)) return false;
        kill_sent_ = true;
        int child_status = 0;
        pid_t waited = -1;
        do {
            waited = ::waitpid(static_cast<pid_t>(child_pid_), &child_status, 0);
        } while (waited < 0 && errno == EINTR);
        if (waited < 0 && errno != ECHILD) {
            if (error) *error = "waitpid failed during arm task cleanup: " + std::string(std::strerror(errno));
            return false;
        }
        if (waited > 0) {
            if (WIFEXITED(child_status)) last_exit_code_ = WEXITSTATUS(child_status);
            if (WIFSIGNALED(child_status)) last_term_signal_ = WTERMSIG(child_status);
        }
        child_pid_ = -1;
    }
    if (error) error->clear();
    return true;
}

} // namespace common
} // namespace ruikang
