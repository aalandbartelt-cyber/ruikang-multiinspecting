#pragma once

#include <cstdint>

namespace ruikang {
namespace common {

// UNKNOWN deliberately covers both "not tracked yet" and "a transfer was
// interrupted after the last complete timed-assumption boundary".
enum class CargoLocation : std::uint8_t {
    UNKNOWN = 0,
    STATE5_PLATFORM,
    GRIPPER,
    BACK_SLOT_A,
    STATE6_PLATFORM,
    BACK_SLOT_B,
    FINAL_PLATFORM_1,
    FINAL_PLATFORM_2,
};

// Dual-slot cargo locations are not observed after an arm command.  A
// TIMED_ASSUMPTION records only that every command and configured settling
// delay in the corresponding composite task completed successfully.
enum class CargoStateBasis : std::uint8_t {
    UNKNOWN = 0,
    TIMED_ASSUMPTION,
};

// NORMAL means no cargo fault has been observed. DEGRADED_CONTINUE is a
// persistent diagnostic flag only: branch eligibility is computed from the
// affected item location, target data and recoverable shared-arm state rather
// than globally prohibiting all later cargo work.
enum class CargoFlowStatus : std::uint8_t {
    NORMAL = 0,
    DEGRADED_CONTINUE,
};

struct CargoItemState {
    CargoLocation location = CargoLocation::UNKNOWN;
    CargoStateBasis basis = CargoStateBasis::UNKNOWN;
};

struct CargoManifest {
    // The object first observed and collected in State05.
    CargoItemState state5_item{};

    // The object originally present on the State06 transfer platform.
    CargoItemState state6_item{};

    // These are explicit timed assumptions, independent of item locations. A
    // location becoming uncertain must never imply either assumption.
    bool gripper_empty_assumed = false;
    bool arm_safe_for_locomotion_assumed = false;

    CargoFlowStatus flow_status = CargoFlowStatus::NORMAL;
};

enum class CargoRole : std::uint8_t {
    STATE5_SOURCE = 0,
    STATE6_TRANSFER,
};

inline bool isFinalPlatform(CargoLocation location) noexcept {
    return location == CargoLocation::FINAL_PLATFORM_1 ||
           location == CargoLocation::FINAL_PLATFORM_2;
}

inline CargoLocation finalPlatformLocation(int platform_id) noexcept {
    if (platform_id == 1) return CargoLocation::FINAL_PLATFORM_1;
    if (platform_id == 2) return CargoLocation::FINAL_PLATFORM_2;
    return CargoLocation::UNKNOWN;
}

inline bool isLegalCargoTransition(
    CargoRole role,
    CargoLocation from,
    CargoLocation to
) noexcept {
    if (from == to && from != CargoLocation::UNKNOWN) return true;
    if (role == CargoRole::STATE5_SOURCE) {
        if (from == CargoLocation::UNKNOWN && to == CargoLocation::BACK_SLOT_A) return true;
        if (from == CargoLocation::STATE5_PLATFORM &&
            (to == CargoLocation::GRIPPER || to == CargoLocation::BACK_SLOT_A)) return true;
        if (from == CargoLocation::GRIPPER &&
            (to == CargoLocation::BACK_SLOT_A || to == CargoLocation::STATE6_PLATFORM)) return true;
        if (from == CargoLocation::BACK_SLOT_A &&
            (to == CargoLocation::GRIPPER || to == CargoLocation::STATE6_PLATFORM)) return true;
        return false;
    }

    if (from == CargoLocation::UNKNOWN && to == CargoLocation::BACK_SLOT_B) return true;
    if (from == CargoLocation::STATE6_PLATFORM &&
        (to == CargoLocation::GRIPPER || to == CargoLocation::BACK_SLOT_B)) return true;
    if (from == CargoLocation::GRIPPER &&
        (to == CargoLocation::BACK_SLOT_B || isFinalPlatform(to))) return true;
    if (from == CargoLocation::BACK_SLOT_B &&
        (to == CargoLocation::GRIPPER || isFinalPlatform(to))) return true;
    return false;
}

inline bool commitAssumedCargoTransition(
    CargoItemState& item,
    CargoRole role,
    CargoLocation destination
) noexcept {
    const bool tracked = item.basis == CargoStateBasis::TIMED_ASSUMPTION;
    const CargoLocation source = tracked ? item.location : CargoLocation::UNKNOWN;
    if (!isLegalCargoTransition(role, source, destination)) return false;
    item.location = destination;
    item.basis = CargoStateBasis::TIMED_ASSUMPTION;
    return true;
}

inline bool cargoManifestInvariantHolds(const CargoManifest& manifest) noexcept {
    const auto valid_item = [](const CargoItemState& item) {
        if (item.basis == CargoStateBasis::UNKNOWN) {
            return item.location == CargoLocation::UNKNOWN;
        }
        return item.basis == CargoStateBasis::TIMED_ASSUMPTION &&
               item.location != CargoLocation::UNKNOWN;
    };
    if (!valid_item(manifest.state5_item) || !valid_item(manifest.state6_item)) return false;
    if (manifest.arm_safe_for_locomotion_assumed && !manifest.gripper_empty_assumed) return false;
    if (manifest.gripper_empty_assumed &&
        ((manifest.state5_item.basis == CargoStateBasis::TIMED_ASSUMPTION &&
          manifest.state5_item.location == CargoLocation::GRIPPER) ||
         (manifest.state6_item.basis == CargoStateBasis::TIMED_ASSUMPTION &&
          manifest.state6_item.location == CargoLocation::GRIPPER))) {
        return false;
    }
    return true;
}

inline const char* cargoLocationName(CargoLocation location) noexcept {
    switch (location) {
        case CargoLocation::UNKNOWN:          return "unknown";
        case CargoLocation::STATE5_PLATFORM:  return "state5_platform";
        case CargoLocation::GRIPPER:           return "gripper";
        case CargoLocation::BACK_SLOT_A:       return "back_slot_a";
        case CargoLocation::STATE6_PLATFORM:  return "state6_platform";
        case CargoLocation::BACK_SLOT_B:       return "back_slot_b";
        case CargoLocation::FINAL_PLATFORM_1: return "final_platform_1";
        case CargoLocation::FINAL_PLATFORM_2: return "final_platform_2";
    }
    return "unknown";
}

inline void markCargoUncertain(CargoItemState& item) noexcept {
    item.location = CargoLocation::UNKNOWN;
    item.basis = CargoStateBasis::UNKNOWN;
}

inline void inhibitLocomotion(CargoManifest& manifest) noexcept {
    manifest.gripper_empty_assumed = false;
    manifest.arm_safe_for_locomotion_assumed = false;
}

inline bool cargoFlowDegraded(const CargoManifest& manifest) noexcept {
    return manifest.flow_status == CargoFlowStatus::DEGRADED_CONTINUE;
}

inline void degradeCargoFlow(CargoManifest& manifest) noexcept {
    manifest.flow_status = CargoFlowStatus::DEGRADED_CONTINUE;
}

} // namespace common
} // namespace ruikang
