#include "wtb_control/mission_status_wire.hpp"

namespace wtb_control {
namespace {

using Status = wtb_interfaces::MissionStatus;

bool compatibilityStateFromWire(const std::uint8_t value,
                                std::string* state) {
  switch (value) {
    case Status::COMPATIBILITY_INIT:
      *state = "INIT";
      return true;
    case Status::COMPATIBILITY_WAIT_READY:
      *state = "WAIT_READY";
      return true;
    case Status::COMPATIBILITY_TOWER_CLIMB:
      *state = "TOWER_CLIMB";
      return true;
    case Status::COMPATIBILITY_HUB_ESTIMATION_HOLD:
      *state = "HUB_ESTIMATION_HOLD";
      return true;
    case Status::COMPATIBILITY_HUB_ALIGNMENT:
      *state = "HUB_ALIGNMENT";
      return true;
    case Status::COMPATIBILITY_HUB_DISTANCE_HOLD:
      *state = "HUB_DISTANCE_HOLD";
      return true;
    case Status::COMPATIBILITY_BLADE_WAIT_READY:
      *state = "BLADE_WAIT_READY";
      return true;
    case Status::COMPATIBILITY_BLADE_BBOX_BUILD:
      *state = "BLADE_BBOX_BUILD";
      return true;
    case Status::COMPATIBILITY_BLADE_APPROACH:
      *state = "BLADE_APPROACH";
      return true;
    case Status::COMPATIBILITY_BLADE_YELLOW:
      *state = "BLADE_YELLOW";
      return true;
    case Status::COMPATIBILITY_BLADE_YELLOW_TO_RED:
      *state = "BLADE_YELLOW_TO_RED";
      return true;
    case Status::COMPATIBILITY_BLADE_RED:
      *state = "BLADE_RED";
      return true;
    case Status::COMPATIBILITY_BLADE_RED_TO_PURPLE:
      *state = "BLADE_RED_TO_PURPLE";
      return true;
    case Status::COMPATIBILITY_BLADE_PURPLE:
      *state = "BLADE_PURPLE";
      return true;
    case Status::COMPATIBILITY_BLADE_PURPLE_TO_BLUE:
      *state = "BLADE_PURPLE_TO_BLUE";
      return true;
    case Status::COMPATIBILITY_BLADE_BLUE:
      *state = "BLADE_BLUE";
      return true;
    case Status::COMPATIBILITY_BLADE_RETURN:
      *state = "BLADE_RETURN";
      return true;
    case Status::COMPATIBILITY_INSPECTION_FINISHED:
      *state = "INSPECTION_FINISHED";
      return true;
    case Status::COMPATIBILITY_INSPECTION_ERROR:
      *state = "INSPECTION_ERROR";
      return true;
    default:
      return false;
  }
}

bool missionStateFromWire(const std::uint8_t value, std::string* state) {
  switch (value) {
    case Status::MISSION_INIT:
      *state = "INIT";
      return true;
    case Status::MISSION_WAIT_READY:
      *state = "WAIT_READY";
      return true;
    case Status::MISSION_TOWER_CLIMB:
      *state = "TOWER_CLIMB";
      return true;
    case Status::MISSION_HUB_PROCESS:
      *state = "HUB_PROCESS";
      return true;
    case Status::MISSION_BLADE_INSPECTION:
      *state = "BLADE_INSPECTION";
      return true;
    case Status::MISSION_FINISHED:
      *state = "FINISHED";
      return true;
    case Status::MISSION_ERROR:
      *state = "ERROR";
      return true;
    default:
      return false;
  }
}

bool hubStateFromWire(const std::uint8_t value, std::string* state) {
  switch (value) {
    case Status::HUB_INACTIVE:
      *state = "INACTIVE";
      return true;
    case Status::HUB_WAIT_GEOMETRY:
      *state = "WAIT_GEOMETRY";
      return true;
    case Status::HUB_ALIGN_TARGET:
      *state = "ALIGN_TARGET";
      return true;
    case Status::HUB_HOLD_AND_REFINE:
      *state = "HOLD_AND_REFINE";
      return true;
    case Status::HUB_COMPLETE:
      *state = "COMPLETE";
      return true;
    case Status::HUB_FAILED:
      *state = "FAILED";
      return true;
    default:
      return false;
  }
}

bool bladeStateFromWire(const std::uint8_t value, std::string* state) {
  switch (value) {
    case Status::BLADE_INACTIVE:
      *state = "INACTIVE";
      return true;
    case Status::BLADE_WAIT_READY:
      *state = "WAIT_READY";
      return true;
    case Status::BLADE_BUILD_BBOX:
      *state = "BUILD_BBOX";
      return true;
    case Status::BLADE_EXECUTE_PATH:
      *state = "EXECUTE_PATH";
      return true;
    case Status::BLADE_RETURN:
      *state = "RETURN";
      return true;
    case Status::BLADE_COMPLETE:
      *state = "COMPLETE";
      return true;
    case Status::BLADE_FAILED:
      *state = "FAILED";
      return true;
    default:
      return false;
  }
}

bool bladeSegmentFromWire(const std::uint8_t value, std::string* state) {
  switch (value) {
    case Status::BLADE_SEGMENT_NONE:
      *state = "NONE";
      return true;
    case Status::BLADE_SEGMENT_APPROACH:
      *state = "APPROACH";
      return true;
    case Status::BLADE_SEGMENT_YELLOW:
      *state = "YELLOW";
      return true;
    case Status::BLADE_SEGMENT_YELLOW_TO_RED:
      *state = "YELLOW_TO_RED";
      return true;
    case Status::BLADE_SEGMENT_RED:
      *state = "RED";
      return true;
    case Status::BLADE_SEGMENT_RED_TO_PURPLE:
      *state = "RED_TO_PURPLE";
      return true;
    case Status::BLADE_SEGMENT_PURPLE:
      *state = "PURPLE";
      return true;
    case Status::BLADE_SEGMENT_PURPLE_TO_BLUE:
      *state = "PURPLE_TO_BLUE";
      return true;
    case Status::BLADE_SEGMENT_BLUE:
      *state = "BLUE";
      return true;
    default:
      return false;
  }
}

bool faultReasonFromWire(const std::uint8_t value, std::string* reason) {
  switch (value) {
    case Status::FAULT_NONE:
      *reason = "NONE";
      return true;
    case Status::FAULT_ODOM_TIMEOUT:
      *reason = "ODOM_TIMEOUT";
      return true;
    case Status::FAULT_CLOUD_TIMEOUT:
      *reason = "CLOUD_TIMEOUT";
      return true;
    case Status::FAULT_TOWER_FAILED:
      *reason = "TOWER_FAILED";
      return true;
    case Status::FAULT_HUB_FAILED:
      *reason = "HUB_FAILED";
      return true;
    case Status::FAULT_BLADE_FAILED:
      *reason = "BLADE_FAILED";
      return true;
    case Status::FAULT_CONTROL_FAILED:
      *reason = "CONTROL_FAILED";
      return true;
    default:
      return false;
  }
}

}  // namespace

std::uint8_t toWireCompatibilityState(const std::string& state) {
  if (state == "INIT") return Status::COMPATIBILITY_INIT;
  if (state == "WAIT_READY") return Status::COMPATIBILITY_WAIT_READY;
  if (state == "TOWER_CLIMB") return Status::COMPATIBILITY_TOWER_CLIMB;
  if (state == "HUB_ESTIMATION_HOLD") {
    return Status::COMPATIBILITY_HUB_ESTIMATION_HOLD;
  }
  if (state == "HUB_ALIGNMENT") return Status::COMPATIBILITY_HUB_ALIGNMENT;
  if (state == "HUB_DISTANCE_HOLD") {
    return Status::COMPATIBILITY_HUB_DISTANCE_HOLD;
  }
  if (state == "BLADE_WAIT_READY") {
    return Status::COMPATIBILITY_BLADE_WAIT_READY;
  }
  if (state == "BLADE_BBOX_BUILD") {
    return Status::COMPATIBILITY_BLADE_BBOX_BUILD;
  }
  if (state == "BLADE_APPROACH") return Status::COMPATIBILITY_BLADE_APPROACH;
  if (state == "BLADE_YELLOW") return Status::COMPATIBILITY_BLADE_YELLOW;
  if (state == "BLADE_YELLOW_TO_RED") {
    return Status::COMPATIBILITY_BLADE_YELLOW_TO_RED;
  }
  if (state == "BLADE_RED") return Status::COMPATIBILITY_BLADE_RED;
  if (state == "BLADE_RED_TO_PURPLE") {
    return Status::COMPATIBILITY_BLADE_RED_TO_PURPLE;
  }
  if (state == "BLADE_PURPLE") return Status::COMPATIBILITY_BLADE_PURPLE;
  if (state == "BLADE_PURPLE_TO_BLUE") {
    return Status::COMPATIBILITY_BLADE_PURPLE_TO_BLUE;
  }
  if (state == "BLADE_BLUE") return Status::COMPATIBILITY_BLADE_BLUE;
  if (state == "BLADE_RETURN") return Status::COMPATIBILITY_BLADE_RETURN;
  if (state == "INSPECTION_FINISHED") {
    return Status::COMPATIBILITY_INSPECTION_FINISHED;
  }
  if (state == "INSPECTION_ERROR") {
    return Status::COMPATIBILITY_INSPECTION_ERROR;
  }
  return Status::COMPATIBILITY_UNKNOWN;
}

std::uint8_t toWireMissionState(const MissionState state) {
  switch (state) {
    case MissionState::INIT: return Status::MISSION_INIT;
    case MissionState::WAIT_READY: return Status::MISSION_WAIT_READY;
    case MissionState::TOWER_CLIMB: return Status::MISSION_TOWER_CLIMB;
    case MissionState::HUB_PROCESS: return Status::MISSION_HUB_PROCESS;
    case MissionState::BLADE_INSPECTION:
      return Status::MISSION_BLADE_INSPECTION;
    case MissionState::FINISHED: return Status::MISSION_FINISHED;
    case MissionState::ERROR: return Status::MISSION_ERROR;
  }
  return Status::MISSION_UNKNOWN;
}

std::uint8_t toWireHubState(const HubState state) {
  switch (state) {
    case HubState::INACTIVE: return Status::HUB_INACTIVE;
    case HubState::WAIT_GEOMETRY: return Status::HUB_WAIT_GEOMETRY;
    case HubState::ALIGN_TARGET: return Status::HUB_ALIGN_TARGET;
    case HubState::HOLD_AND_REFINE: return Status::HUB_HOLD_AND_REFINE;
    case HubState::COMPLETE: return Status::HUB_COMPLETE;
    case HubState::FAILED: return Status::HUB_FAILED;
  }
  return Status::HUB_UNKNOWN;
}

std::uint8_t toWireBladeState(const BladeState state) {
  switch (state) {
    case BladeState::INACTIVE: return Status::BLADE_INACTIVE;
    case BladeState::WAIT_READY: return Status::BLADE_WAIT_READY;
    case BladeState::BUILD_BBOX: return Status::BLADE_BUILD_BBOX;
    case BladeState::EXECUTE_PATH: return Status::BLADE_EXECUTE_PATH;
    case BladeState::RETURN: return Status::BLADE_RETURN;
    case BladeState::COMPLETE: return Status::BLADE_COMPLETE;
    case BladeState::FAILED: return Status::BLADE_FAILED;
  }
  return Status::BLADE_UNKNOWN;
}

std::uint8_t toWireBladeSegment(const BladeSegment segment) {
  switch (segment) {
    case BladeSegment::NONE: return Status::BLADE_SEGMENT_NONE;
    case BladeSegment::APPROACH: return Status::BLADE_SEGMENT_APPROACH;
    case BladeSegment::YELLOW: return Status::BLADE_SEGMENT_YELLOW;
    case BladeSegment::YELLOW_TO_RED:
      return Status::BLADE_SEGMENT_YELLOW_TO_RED;
    case BladeSegment::RED: return Status::BLADE_SEGMENT_RED;
    case BladeSegment::RED_TO_PURPLE:
      return Status::BLADE_SEGMENT_RED_TO_PURPLE;
    case BladeSegment::PURPLE: return Status::BLADE_SEGMENT_PURPLE;
    case BladeSegment::PURPLE_TO_BLUE:
      return Status::BLADE_SEGMENT_PURPLE_TO_BLUE;
    case BladeSegment::BLUE: return Status::BLADE_SEGMENT_BLUE;
  }
  return Status::BLADE_SEGMENT_UNKNOWN;
}

std::uint8_t toWireFaultReason(const FaultReason reason) {
  switch (reason) {
    case FaultReason::NONE: return Status::FAULT_NONE;
    case FaultReason::ODOM_TIMEOUT: return Status::FAULT_ODOM_TIMEOUT;
    case FaultReason::CLOUD_TIMEOUT: return Status::FAULT_CLOUD_TIMEOUT;
    case FaultReason::TOWER_FAILED: return Status::FAULT_TOWER_FAILED;
    case FaultReason::HUB_FAILED: return Status::FAULT_HUB_FAILED;
    case FaultReason::BLADE_FAILED: return Status::FAULT_BLADE_FAILED;
    case FaultReason::CONTROL_FAILED: return Status::FAULT_CONTROL_FAILED;
  }
  return Status::FAULT_UNKNOWN;
}

wtb_interfaces::MissionStatus makeMissionStatus(
    const MissionSnapshot& snapshot, const ros::Time& publication_time) {
  Status message;
  message.header.stamp = publication_time;
  message.state_entered_at = snapshot.compatibility_entered;
  message.epoch = snapshot.compatibility_epoch;
  message.compatibility_state =
      toWireCompatibilityState(snapshot.compatibility_state);
  message.mission_state = toWireMissionState(snapshot.mission_state);
  message.hub_state = toWireHubState(snapshot.hub_state);
  message.blade_state = toWireBladeState(snapshot.blade_state);
  message.blade_segment = toWireBladeSegment(snapshot.blade_segment);
  message.fault_reason = toWireFaultReason(snapshot.fault_reason);
  message.current_blade_id = snapshot.current_blade_id;
  message.fault_detail = snapshot.fault_detail;
  return message;
}

bool decodeMissionStatus(const Status& message,
                         DecodedMissionStatus* decoded) {
  if (decoded == nullptr || message.epoch == 0 ||
      message.state_entered_at.isZero()) {
    return false;
  }
  DecodedMissionStatus value;
  if (!compatibilityStateFromWire(message.compatibility_state,
                                  &value.compatibility_state) ||
      !missionStateFromWire(message.mission_state, &value.mission_state) ||
      !hubStateFromWire(message.hub_state, &value.hub_state) ||
      !bladeStateFromWire(message.blade_state, &value.blade_state) ||
      !bladeSegmentFromWire(message.blade_segment, &value.blade_segment) ||
      !faultReasonFromWire(message.fault_reason, &value.fault_reason)) {
    return false;
  }
  value.epoch = message.epoch;
  value.state_entered_at = message.state_entered_at;
  value.current_blade_id = message.current_blade_id;
  value.fault_detail = message.fault_detail;
  *decoded = value;
  return true;
}

MissionAuthorityUpdate classifyMissionAuthority(
    const DecodedMissionStatus& status, const bool have_current,
    const std::uint32_t current_epoch, const ros::Time& current_entered_at,
    const std::string& current_compatibility_state) {
  if (have_current && status.state_entered_at < current_entered_at) {
    return MissionAuthorityUpdate::REJECT_OLDER;
  }
  if (have_current && status.epoch == current_epoch &&
      status.state_entered_at == current_entered_at &&
      status.compatibility_state == current_compatibility_state) {
    return MissionAuthorityUpdate::UNCHANGED;
  }
  return MissionAuthorityUpdate::CHANGED;
}

}  // namespace wtb_control
