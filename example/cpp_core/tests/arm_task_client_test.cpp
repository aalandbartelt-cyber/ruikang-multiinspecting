#include "common/arm_task_client.hpp"
#include "common/cargo_state.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

using ruikang::common::ArmTaskExpectation;
using ruikang::common::ArmTaskClient;
using ruikang::common::ArmTaskPoll;
using ruikang::common::ArmTaskRequest;
using ruikang::common::ArmTaskResult;
using ruikang::common::ArmTaskStatus;
using ruikang::common::parseArmTaskResultText;

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

std::string externalSuccessJson(
    bool destination_assumed = true,
    bool arm_safe_for_locomotion_assumed = true
) {
    return std::string(R"JSON({
        "schema_version": 3,
        "task_id": "state05:123:1",
        "status": "success",
        "mode": "external_to_slot",
        "phase": "DONE",
        "slot": "A",
        "destination": "back_slot_a",
        "state_basis": "timed_assumption",
        "destination_assumed": )JSON") +
        (destination_assumed ? "true" : "false") + R"JSON(,
        "source_empty_assumed": false,
        "gripper_state_assumed": "empty",
        "arm_safe_for_locomotion_assumed": )JSON" +
        (arm_safe_for_locomotion_assumed ? "true" : "false") + R"JSON(,
        "cargo_motion_started": true,
        "heartbeat_unix_ms": 123456,
        "message": "",
        "vacated_place_target_mm": [1.0, 2.0, 3.0]
    })JSON";
}

std::string state06HandoffSuccessJson(bool arm_safe_for_locomotion_assumed) {
    return std::string(R"JSON({
        "schema_version": 3,
        "task_id": "state06-external-b:123:1",
        "status": "success",
        "mode": "external_to_slot",
        "phase": "DONE",
        "slot": "B",
        "destination": "back_slot_b",
        "state_basis": "timed_assumption",
        "destination_assumed": true,
        "source_empty_assumed": false,
        "gripper_state_assumed": "empty",
        "arm_safe_for_locomotion_assumed": )JSON") +
        (arm_safe_for_locomotion_assumed ? "true" : "false") + R"JSON(,
        "cargo_motion_started": true,
        "heartbeat_unix_ms": 123456,
        "message": "",
        "vacated_place_target_mm": [1.0, 2.0, 3.0]
    })JSON";
}

std::string externalSuccessWithoutVacatedJson() {
    std::string text = externalSuccessJson();
    const std::string field = ",\n        \"vacated_place_target_mm\": [1.0, 2.0, 3.0]";
    const std::size_t position = text.find(field);
    require(position != std::string::npos, "test fixture vacated target field was not found");
    text.erase(position, field.size());
    return text;
}

void testExternalSuccess() {
    ArmTaskExpectation expected;
    expected.slot = "A";
    expected.destination = "back_slot_a";
    expected.require_vacated_place_target = true;

    ArmTaskResult result;
    std::string error;
    require(
        parseArmTaskResultText(
            externalSuccessJson(),
            "state05:123:1",
            "external_to_slot",
            expected,
            result,
            error
        ),
        "valid external_to_slot result was rejected: " + error
    );
    require(result.status == ArmTaskStatus::SUCCESS, "success status was not parsed");
    require(result.state_basis == "timed_assumption", "state basis was not parsed");
    require(result.destination_assumed, "destination assumption was not parsed");
    require(result.cargo_motion_started, "cargo-motion boundary was not parsed");
    require(result.vacated_place_target_mm.has_value(), "vacated target was not parsed");
    require((*result.vacated_place_target_mm)[2] == 3.0, "vacated target value is wrong");
}

void testVacatedTargetIsRequestScoped() {
    ArmTaskResult result;
    std::string error;
    require(
        parseArmTaskResultText(
            externalSuccessWithoutVacatedJson(),
            "state05:123:1",
            "external_to_slot",
            {},
            result,
            error
        ),
        "State05-style external result without vacated target was rejected: " + error
    );

    ArmTaskExpectation state06_expectation;
    state06_expectation.require_vacated_place_target = true;
    require(
        !parseArmTaskResultText(
            externalSuccessWithoutVacatedJson(),
            "state05:123:1",
            "external_to_slot",
            state06_expectation,
            result,
            error
        ),
        "State06-style capture accepted a missing vacated target"
    );
}

void testTaskIdMismatch() {
    ArmTaskResult result;
    std::string error;
    require(
        !parseArmTaskResultText(
            externalSuccessJson(),
            "different-task",
            "external_to_slot",
            {},
            result,
            error
        ),
        "task_id mismatch was accepted"
    );
    require(error.find("task_id mismatch") != std::string::npos, "task_id mismatch error is unclear");
}

void testDamagedJsonIsRejected() {
    ArmTaskResult result;
    std::string error;
    require(
        !parseArmTaskResultText(
            "{not-json",
            "state05:123:1",
            "external_to_slot",
            {},
            result,
            error
        ),
        "damaged JSON was accepted"
    );
    require(!error.empty(), "damaged JSON rejection had no diagnostic");
}

void testUnexpectedResultFieldIsRejected() {
    std::string text = externalSuccessJson();
    const std::size_t closing = text.rfind('}');
    require(closing != std::string::npos, "test fixture closing brace was not found");
    text.insert(closing, ",\n        \"legacy_success\": true\n    ");
    ArmTaskResult result;
    std::string error;
    require(
        !parseArmTaskResultText(
            text,
            "state05:123:1",
            "external_to_slot",
            {},
            result,
            error
        ),
        "unexpected legacy result field was accepted"
    );
}

void testLegacySchemaAndVerifiedFieldsAreRejected() {
    ArmTaskResult result;
    std::string error;

    std::string v2 = externalSuccessJson();
    const std::string schema_v3 = "\"schema_version\": 3";
    const std::size_t schema_position = v2.find(schema_v3);
    require(schema_position != std::string::npos, "test fixture schema field was not found");
    v2.replace(schema_position, schema_v3.size(), "\"schema_version\": 2");
    require(
        !parseArmTaskResultText(
            v2,
            "state05:123:1",
            "external_to_slot",
            {},
            result,
            error
        ),
        "legacy schema v2 result was accepted"
    );
    require(error.find("schema_version=2") != std::string::npos, "v2 rejection is unclear");

    std::string old_marker_field = externalSuccessJson();
    const std::size_t marker_closing = old_marker_field.rfind('}');
    require(marker_closing != std::string::npos, "test fixture closing brace was not found");
    old_marker_field.insert(marker_closing, ",\n        \"marker_id\": 1\n    ");
    require(
        !parseArmTaskResultText(
            old_marker_field,
            "state05:123:1",
            "external_to_slot",
            {},
            result,
            error
        ),
        "schema v3 accepted a cargo marker identity field"
    );
    require(error.find("marker_id") != std::string::npos, "marker-field rejection is unclear");

    std::string old_verified_field = externalSuccessJson();
    const std::size_t closing = old_verified_field.rfind('}');
    require(closing != std::string::npos, "test fixture closing brace was not found");
    old_verified_field.insert(closing, ",\n        \"destination_verified\": true\n    ");
    require(
        !parseArmTaskResultText(
            old_verified_field,
            "state05:123:1",
            "external_to_slot",
            {},
            result,
            error
        ),
        "legacy destination_verified field was accepted"
    );
    require(
        error.find("destination_verified") != std::string::npos,
        "legacy verified-field rejection is unclear"
    );
}

void testSuccessRequiresTimedAssumptions() {
    ArmTaskResult result;
    std::string error;
    require(
        !parseArmTaskResultText(
            externalSuccessJson(false, false),
            "state05:123:1",
            "external_to_slot",
            {},
            result,
            error
        ),
        "successful result without destination assumption was accepted"
    );
    require(
        error.find("destination_assumed=true") != std::string::npos,
        "destination-assumption error is unclear"
    );

    std::string unknown_basis = externalSuccessJson();
    const std::string timed = "\"state_basis\": \"timed_assumption\"";
    const std::size_t basis_position = unknown_basis.find(timed);
    require(basis_position != std::string::npos, "test fixture basis field was not found");
    unknown_basis.replace(basis_position, timed.size(), "\"state_basis\": \"unknown\"");
    require(
        !parseArmTaskResultText(
            unknown_basis,
            "state05:123:1",
            "external_to_slot",
            {},
            result,
            error
        ),
        "successful result with unknown basis was accepted"
    );

    std::string motion_not_started = externalSuccessJson();
    const std::string started = "\"cargo_motion_started\": true";
    const std::size_t started_position = motion_not_started.find(started);
    require(started_position != std::string::npos, "test fixture motion field was not found");
    motion_not_started.replace(
        started_position,
        started.size(),
        "\"cargo_motion_started\": false"
    );
    require(
        !parseArmTaskResultText(
            motion_not_started,
            "state05:123:1",
            "external_to_slot",
            {},
            result,
            error
        ),
        "successful result without a cargo-motion boundary was accepted"
    );
    require(
        error.find("cargo_motion_started=true") != std::string::npos,
        "cargo-motion success error is unclear"
    );
}

void testSuccessfulArmSafetyMustMatchExpectation() {
    ArmTaskResult result;
    std::string error;

    require(
        !parseArmTaskResultText(
            externalSuccessJson(true, false),
            "state05:123:1",
            "external_to_slot",
            {},
            result,
            error
        ),
        "ordinary cargo task accepted an unsafe successful result"
    );
    require(
        error.find("got false, expected true") != std::string::npos,
        "ordinary unsafe-success rejection is unclear: " + error
    );

    ArmTaskExpectation state06_handoff;
    state06_handoff.slot = "B";
    state06_handoff.destination = "back_slot_b";
    state06_handoff.require_vacated_place_target = true;
    state06_handoff.expected_arm_safe_for_locomotion_assumed = false;

    require(
        parseArmTaskResultText(
            state06HandoffSuccessJson(false),
            "state06-external-b:123:1",
            "external_to_slot",
            state06_handoff,
            result,
            error
        ),
        "valid State06 unsafe handoff result was rejected: " + error
    );
    require(
        !result.arm_safe_for_locomotion_assumed,
        "State06 handoff lost its unsafe-for-locomotion assumption"
    );

    require(
        !parseArmTaskResultText(
            state06HandoffSuccessJson(true),
            "state06-external-b:123:1",
            "external_to_slot",
            state06_handoff,
            result,
            error
        ),
        "State06 handoff accepted a safe result when unsafe was expected"
    );
    require(
        error.find("got true, expected false") != std::string::npos,
        "State06 safe/unsafe mismatch diagnostic is unclear: " + error
    );

    std::string non_state06_result = state06HandoffSuccessJson(false);
    const std::string state06_task_id = "state06-external-b:123:1";
    const std::string other_task_id = "other-external-b:123:1";
    const std::size_t task_id_position = non_state06_result.find(state06_task_id);
    require(task_id_position != std::string::npos, "State06 fixture task ID was not found");
    non_state06_result.replace(task_id_position, state06_task_id.size(), other_task_id);
    require(
        !parseArmTaskResultText(
            non_state06_result,
            other_task_id,
            "external_to_slot",
            state06_handoff,
            result,
            error
        ),
        "non-State06 task accepted an unsafe-success expectation"
    );
    require(
        error.find("State06 external-to-B") != std::string::npos,
        "non-State06 unsafe-success rejection is unclear: " + error
    );
}

void testSlotToPlaceSuccess() {
    const std::string text = R"JSON({
        "schema_version": 3,
        "task_id": "state08:123:2",
        "status": "success",
        "mode": "slot_to_place",
        "phase": "DONE",
        "slot": "B",
        "destination": "final_platform_2",
        "state_basis": "timed_assumption",
        "destination_assumed": true,
        "source_empty_assumed": true,
        "gripper_state_assumed": "empty",
        "arm_safe_for_locomotion_assumed": true,
        "cargo_motion_started": true,
        "heartbeat_unix_ms": 123457,
        "message": ""
    })JSON";

    ArmTaskExpectation expected;
    expected.slot = "B";
    expected.destination = "final_platform_2";

    ArmTaskResult result;
    std::string error;
    require(
        parseArmTaskResultText(
            text,
            "state08:123:2",
            "slot_to_place",
            expected,
            result,
            error
        ),
        "valid slot_to_place result was rejected: " + error
    );
    require(result.source_empty_assumed, "source-empty assumption was not parsed");
}

void testCommittedErrorMilestoneAndFieldCombinations() {
    std::string committed_error = externalSuccessJson(true, false);
    const std::string success = "\"status\": \"success\"";
    const std::size_t status_position = committed_error.find(success);
    require(status_position != std::string::npos, "error-milestone status fixture missing");
    committed_error.replace(
        status_position,
        success.size(),
        "\"status\": \"error\""
    );
    const std::string empty_message = "\"message\": \"\"";
    const std::size_t message_position = committed_error.find(empty_message);
    require(message_position != std::string::npos, "error-milestone message fixture missing");
    committed_error.replace(
        message_position,
        empty_message.size(),
        "\"message\": \"post-release lift failed\""
    );

    ArmTaskResult result;
    std::string error;
    require(
        parseArmTaskResultText(
            committed_error,
            "state05:123:1",
            "external_to_slot",
            {},
            result,
            error
        ),
        "post-release ERROR milestone was rejected: " + error
    );
    require(
        result.status == ArmTaskStatus::ERROR &&
            ruikang::common::armTaskDestinationCommitted(result),
        "post-release ERROR did not retain its committed destination milestone"
    );

    std::string invalid_source = R"JSON({
        "schema_version": 3,
        "task_id": "state08:invalid-combination",
        "status": "running",
        "mode": "slot_to_place",
        "phase": "INVALID",
        "slot": "B",
        "destination": "final_platform_2",
        "state_basis": "timed_assumption",
        "destination_assumed": false,
        "source_empty_assumed": true,
        "gripper_state_assumed": "empty",
        "arm_safe_for_locomotion_assumed": false,
        "cargo_motion_started": true,
        "heartbeat_unix_ms": 123458,
        "message": ""
    })JSON";
    require(
        !parseArmTaskResultText(
            invalid_source,
            "state08:invalid-combination",
            "slot_to_place",
            {},
            result,
            error
        ),
        "source-empty assumption without a destination commit was accepted"
    );
    require(
        error.find("committed slot_to_place destination") != std::string::npos,
        "invalid source/destination combination diagnostic is unclear: " + error
    );
}

void testFailureReportsCargoMotionBoundary() {
    const std::string text = R"JSON({
        "schema_version": 3,
        "task_id": "state06:123:3",
        "status": "uncertain",
        "mode": "external_to_slot",
        "phase": "DROP_SLOT",
        "slot": "B",
        "destination": "back_slot_b",
        "state_basis": "unknown",
        "destination_assumed": false,
        "source_empty_assumed": false,
        "gripper_state_assumed": "unknown",
        "arm_safe_for_locomotion_assumed": false,
        "cargo_motion_started": true,
        "heartbeat_unix_ms": 123458,
        "message": "arm command failed after cargo motion started"
    })JSON";

    ArmTaskResult result;
    std::string error;
    require(
        parseArmTaskResultText(
            text,
            "state06:123:3",
            "external_to_slot",
            {},
            result,
            error
        ),
        "valid uncertain result was rejected: " + error
    );
    require(result.cargo_motion_started, "uncertain cargo-motion boundary was lost");
}

void testLaunchRejectsCliExpectationMismatchWithoutForking() {
    ArmTaskRequest request;
    request.worker_path = "/does/not/matter.py";
    request.config_path = "/does/not/matter.json";
    request.result_path = "/tmp/arm_task_client_test_never_created.json";
    request.log_path = "/tmp/arm_task_client_test_never_created.log";
    request.mode = "external_to_slot";
    request.task_id = "test:launch:mismatch";
    request.extra_args = {"--cargo-config", "/tmp/cargo.json", "--slot", "B"};
    request.expectation.slot = "A";
    request.expectation.destination = "back_slot_a";

    ArmTaskClient client;
    std::string error;
    require(!client.start(request, &error), "CLI/expectation slot mismatch was launched");
    require(error.find("--slot") != std::string::npos, "slot mismatch launch error is unclear");
    require(!client.running(), "invalid launch unexpectedly owns a child process");
}

void testLaunchRejectsCargoMarkerIdentityOptionsWithoutForking() {
    ArmTaskRequest request;
    request.worker_path = "/does/not/matter.py";
    request.config_path = "/does/not/matter.json";
    request.result_path = "/tmp/arm_task_client_test_never_created.json";
    request.log_path = "/tmp/arm_task_client_test_never_created.log";
    request.mode = "external_to_slot";
    request.task_id = "test:launch:marker-option";
    request.extra_args = {
        "--cargo-config", "/tmp/cargo.json", "--slot", "A", "--marker-id", "2"
    };
    request.expectation.slot = "A";
    request.expectation.destination = "back_slot_a";

    ArmTaskClient client;
    std::string error;
    require(!client.start(request, &error), "cargo marker override was launched");
    require(
        error.find("any-marker") != std::string::npos,
        "marker-option rejection is unclear: " + error
    );
    require(!client.running(), "invalid marker-option launch unexpectedly forked");

    request.mode = "slot_to_place";
    request.task_id = "test:launch:expected-marker-option";
    request.extra_args = {
        "--cargo-config", "/tmp/cargo.json", "--slot", "B",
        "--expected-marker-id", "2", "--platform-id", "1"
    };
    request.expectation.slot = "B";
    request.expectation.destination = "final_platform_1";
    require(!client.start(request, &error), "cargo expected-marker option was launched");
    require(
        error.find("any-marker") != std::string::npos,
        "expected-marker rejection is unclear: " + error
    );
    require(!client.running(), "invalid expected-marker launch unexpectedly forked");
}

void testLaunchRestrictsUnsafeExpectationToState06Handoff() {
    ArmTaskRequest request;
    request.worker_path = "/does/not/matter.py";
    request.config_path = "/does/not/matter.json";
    request.result_path = "/tmp/arm_task_client_test_never_created.json";
    request.log_path = "/tmp/arm_task_client_test_never_created.log";
    request.mode = "external_to_slot";
    request.task_id = "state05-external-a:launch:unsafe";
    request.extra_args = {"--cargo-config", "/tmp/cargo.json", "--slot", "A"};
    request.expectation.slot = "A";
    request.expectation.destination = "back_slot_a";
    request.expectation.expected_arm_safe_for_locomotion_assumed = false;

    ArmTaskClient client;
    std::string error;
    require(
        !client.start(request, &error),
        "ordinary external_to_slot launch accepted an unsafe-success expectation"
    );
    require(
        error.find("State06 external-to-B") != std::string::npos,
        "ordinary unsafe-expectation launch rejection is unclear: " + error
    );
    require(!client.running(), "invalid unsafe-expectation launch unexpectedly forked");

    request.task_id = "state06-external-b:launch:unsafe";
    request.extra_args = {"--cargo-config", "/tmp/cargo.json", "--slot", "B"};
    request.expectation.slot = "B";
    request.expectation.destination = "back_slot_b";
    require(
        !client.start(request, &error),
        "State06 B launch without capture-vacated accepted an unsafe expectation"
    );
    require(
        error.find("capture-vacated") != std::string::npos,
        "missing capture-vacated unsafe-expectation rejection is unclear: " + error
    );

    request.task_id = "other-external-b:launch:unsafe";
    request.extra_args.push_back("--capture-vacated-target");
    request.expectation.require_vacated_place_target = true;
    require(
        !client.start(request, &error),
        "non-State06 B capture launch accepted an unsafe-success expectation"
    );
}

void testCargoManifestTransitionsAndInvariants() {
    using namespace ruikang::common;
    CargoManifest manifest;
    require(
        manifest.flow_status == CargoFlowStatus::NORMAL,
        "new cargo manifest did not default to NORMAL flow"
    );
    require(!cargoFlowDegraded(manifest), "new cargo manifest was unexpectedly degraded");
    require(
        commitAssumedCargoTransition(
            manifest.state5_item,
            CargoRole::STATE5_SOURCE,
            CargoLocation::BACK_SLOT_A
        ),
        "State05 source could not be committed to slot A"
    );
    require(
        manifest.state5_item.basis == CargoStateBasis::TIMED_ASSUMPTION,
        "State05 source was not recorded as a timed assumption"
    );
    manifest.gripper_empty_assumed = true;
    manifest.arm_safe_for_locomotion_assumed = true;
    require(cargoManifestInvariantHolds(manifest), "valid slot A manifest failed invariants");

    require(
        commitAssumedCargoTransition(
            manifest.state6_item,
            CargoRole::STATE6_TRANSFER,
            CargoLocation::BACK_SLOT_B
        ),
        "State06 transfer could not be committed to slot B"
    );
    require(cargoManifestInvariantHolds(manifest), "valid dual-slot manifest failed invariants");

    require(
        commitAssumedCargoTransition(
            manifest.state5_item,
            CargoRole::STATE5_SOURCE,
            CargoLocation::STATE6_PLATFORM
        ),
        "slot A cargo could not be committed to State06 platform"
    );
    require(
        commitAssumedCargoTransition(
            manifest.state6_item,
            CargoRole::STATE6_TRANSFER,
            CargoLocation::FINAL_PLATFORM_2
        ),
        "slot B cargo could not be committed to final platform 2"
    );
    require(cargoManifestInvariantHolds(manifest), "completed manifest failed invariants");

    CargoItemState illegal;
    require(
        !commitAssumedCargoTransition(
            illegal,
            CargoRole::STATE5_SOURCE,
            CargoLocation::FINAL_PLATFORM_1
        ),
        "illegal UNKNOWN -> final State05 transition was accepted"
    );

    markCargoUncertain(manifest.state5_item);
    require(
        manifest.state5_item.basis == CargoStateBasis::UNKNOWN &&
            manifest.state5_item.location == CargoLocation::UNKNOWN,
        "markCargoUncertain did not clear the timed-assumption boundary"
    );
    inhibitLocomotion(manifest);
    require(
        !manifest.gripper_empty_assumed &&
            !manifest.arm_safe_for_locomotion_assumed,
        "locomotion interlock did not clear assumptions"
    );
}

void testCargoFlowDegradationDoesNotFabricateState() {
    using namespace ruikang::common;

    CargoManifest unknown_manifest;
    degradeCargoFlow(unknown_manifest);
    require(cargoFlowDegraded(unknown_manifest), "degradation did not set DEGRADED_CONTINUE");
    require(
        unknown_manifest.flow_status == CargoFlowStatus::DEGRADED_CONTINUE,
        "degraded cargo manifest reported the wrong flow status"
    );
    require(
        unknown_manifest.state5_item.location == CargoLocation::UNKNOWN &&
            unknown_manifest.state5_item.basis == CargoStateBasis::UNKNOWN,
        "degrading an untracked State05 item fabricated cargo location"
    );
    require(
        unknown_manifest.state6_item.location == CargoLocation::UNKNOWN &&
            unknown_manifest.state6_item.basis == CargoStateBasis::UNKNOWN,
        "degrading an untracked State06 item fabricated cargo location"
    );
    require(
        !unknown_manifest.gripper_empty_assumed &&
            !unknown_manifest.arm_safe_for_locomotion_assumed,
        "degrading a fresh manifest fabricated arm or gripper safety assumptions"
    );

    CargoManifest tracked_manifest;
    require(
        commitAssumedCargoTransition(
            tracked_manifest.state5_item,
            CargoRole::STATE5_SOURCE,
            CargoLocation::BACK_SLOT_A
        ),
        "failed to prepare tracked State05 cargo for degradation test"
    );
    tracked_manifest.gripper_empty_assumed = true;
    tracked_manifest.arm_safe_for_locomotion_assumed = true;

    degradeCargoFlow(tracked_manifest);
    require(cargoFlowDegraded(tracked_manifest), "tracked manifest did not enter degraded flow");
    require(
        tracked_manifest.state5_item.location == CargoLocation::BACK_SLOT_A &&
            tracked_manifest.state5_item.basis == CargoStateBasis::TIMED_ASSUMPTION,
        "degradation rewrote the last completed State05 cargo assumption"
    );
    require(
        tracked_manifest.state6_item.location == CargoLocation::UNKNOWN &&
            tracked_manifest.state6_item.basis == CargoStateBasis::UNKNOWN,
        "degradation fabricated a State06 cargo result"
    );

    markCargoUncertain(tracked_manifest.state5_item);
    require(
        tracked_manifest.state5_item.location == CargoLocation::UNKNOWN &&
            tracked_manifest.state5_item.basis == CargoStateBasis::UNKNOWN,
        "marking an affected item uncertain fabricated a replacement cargo state"
    );
    require(cargoFlowDegraded(tracked_manifest), "uncertainty marking cleared degraded flow");
}

void testPlatformMappings() {
    using namespace ruikang::common;
    require(finalPlatformLocation(1) == CargoLocation::FINAL_PLATFORM_1, "tag 1 mapping failed");
    require(finalPlatformLocation(2) == CargoLocation::FINAL_PLATFORM_2, "tag 2 mapping failed");
    require(finalPlatformLocation(3) == CargoLocation::UNKNOWN, "invalid tag mapping was accepted");
}

void testHeartbeatTimeout(
    const std::string& python_executable,
    const std::string& worker_path
) {
    using namespace std::chrono;
    const std::string task_id = ruikang::common::makeArmTaskId("heartbeat-timeout-test");
    const std::string result_path = "/tmp/" + task_id + ".json";
    const std::string log_path = "/tmp/" + task_id + ".log";

    ArmTaskRequest request;
    request.python_executable = python_executable;
    request.worker_path = worker_path;
    request.config_path = "/tmp/unused-grasp-config.json";
    request.result_path = result_path;
    request.log_path = log_path;
    request.mode = "external_to_slot";
    request.task_id = task_id;
    request.extra_args = {"--cargo-config", "/tmp/unused-cargo-config.json", "--slot", "A"};
    request.expectation.slot = "A";
    request.expectation.destination = "back_slot_a";
    request.startup_timeout = milliseconds(2000);
    request.heartbeat_timeout = milliseconds(150);
    request.cancel_grace = milliseconds(500);

    ArmTaskClient client;
    std::string error;
    require(client.start(request, &error), "heartbeat fake worker failed to start: " + error);

    ArmTaskPoll poll;
    const auto deadline = steady_clock::now() + seconds(5);
    do {
        poll = client.poll();
        if (poll.status == ruikang::common::ArmTaskPollStatus::HEARTBEAT_TIMEOUT) break;
        std::this_thread::sleep_for(milliseconds(20));
    } while (steady_clock::now() < deadline);

    require(
        poll.status == ruikang::common::ArmTaskPollStatus::HEARTBEAT_TIMEOUT,
        "stalled heartbeat did not produce HEARTBEAT_TIMEOUT"
    );
    client.cancelAndWait(nullptr);
    std::remove(result_path.c_str());
    std::remove(log_path.c_str());
}

void testPublishedMilestoneCannotRegress(
    const std::string& python_executable,
    const std::string& worker_path
) {
    using namespace std::chrono;
    const std::string task_id =
        ruikang::common::makeArmTaskId("monotonic-regression");
    const std::string result_path = "/tmp/" + task_id + ".json";
    const std::string log_path = "/tmp/" + task_id + ".log";

    ArmTaskRequest request;
    request.python_executable = python_executable;
    request.worker_path = worker_path;
    request.config_path = "/tmp/unused-grasp-config.json";
    request.result_path = result_path;
    request.log_path = log_path;
    request.mode = "external_to_slot";
    request.task_id = task_id;
    request.extra_args = {
        "--cargo-config", "/tmp/unused-cargo-config.json", "--slot", "A"
    };
    request.expectation.slot = "A";
    request.expectation.destination = "back_slot_a";
    request.startup_timeout = milliseconds(2000);
    request.heartbeat_timeout = milliseconds(1000);
    request.cancel_grace = milliseconds(500);

    ArmTaskClient client;
    std::string error;
    require(client.start(request, &error), "monotonic fake worker failed to start: " + error);

    const auto deadline = steady_clock::now() + seconds(5);
    bool saw_commit = false;
    ArmTaskPoll poll;
    do {
        poll = client.poll();
        if (client.lastResult().has_value() &&
            client.lastResult()->destination_assumed) {
            saw_commit = true;
        }
        if (poll.status == ruikang::common::ArmTaskPollStatus::PROTOCOL_ERROR) break;
        std::this_thread::sleep_for(milliseconds(20));
    } while (steady_clock::now() < deadline);

    require(saw_commit, "monotonic test never observed the published release milestone");
    require(
        poll.status == ruikang::common::ArmTaskPollStatus::PROTOCOL_ERROR,
        "regressed release milestone did not produce PROTOCOL_ERROR"
    );
    require(
        poll.message.find("destination_assumed regressed") != std::string::npos,
        "release-milestone regression diagnostic is unclear: " + poll.message
    );
    client.cancelAndWait(nullptr);
    std::remove(result_path.c_str());
    std::remove(log_path.c_str());
}

} // namespace

int main(int argc, char** argv) {
    try {
        testExternalSuccess();
        testVacatedTargetIsRequestScoped();
        testTaskIdMismatch();
        testDamagedJsonIsRejected();
        testUnexpectedResultFieldIsRejected();
        testLegacySchemaAndVerifiedFieldsAreRejected();
        testSuccessRequiresTimedAssumptions();
        testSuccessfulArmSafetyMustMatchExpectation();
        testSlotToPlaceSuccess();
        testCommittedErrorMilestoneAndFieldCombinations();
        testFailureReportsCargoMotionBoundary();
        testLaunchRejectsCliExpectationMismatchWithoutForking();
        testLaunchRejectsCargoMarkerIdentityOptionsWithoutForking();
        testLaunchRestrictsUnsafeExpectationToState06Handoff();
        testCargoManifestTransitionsAndInvariants();
        testCargoFlowDegradationDoesNotFabricateState();
        testPlatformMappings();
        if (argc == 3) {
            testHeartbeatTimeout(argv[1], argv[2]);
            testPublishedMilestoneCannotRegress(argv[1], argv[2]);
        }
        std::cout << "ArmTaskClient tests passed" << std::endl;
        return EXIT_SUCCESS;
    } catch (const std::exception& exc) {
        std::cerr << "ArmTaskClient test failure: " << exc.what() << std::endl;
        return EXIT_FAILURE;
    }
}
