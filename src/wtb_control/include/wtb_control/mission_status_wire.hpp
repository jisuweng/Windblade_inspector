#pragma once

#include <cstdint>
#include <string>

#include <ros/time.h>
#include <wtb_interfaces/MissionStatus.h>

#include "wtb_control/mission_fsm.hpp"

namespace wtb_control {

struct DecodedMissionStatus {
  std::uint32_t epoch{0};
  ros::Time state_entered_at;
  std::string compatibility_state;
  std::string mission_state;
  std::string hub_state;
  std::string blade_state;
  std::string blade_segment;
  std::string fault_reason;
  int current_blade_id{0};
  std::string fault_detail;
};

enum class MissionAuthorityUpdate {
  REJECT_OLDER,
  UNCHANGED,
  CHANGED,
};

std::uint8_t toWireCompatibilityState(const std::string& state);
std::uint8_t toWireMissionState(MissionState state);
std::uint8_t toWireHubState(HubState state);
std::uint8_t toWireBladeState(BladeState state);
std::uint8_t toWireBladeSegment(BladeSegment segment);
std::uint8_t toWireFaultReason(FaultReason reason);

wtb_interfaces::MissionStatus makeMissionStatus(
    const MissionSnapshot& snapshot, const ros::Time& publication_time);

bool decodeMissionStatus(const wtb_interfaces::MissionStatus& message,
                         DecodedMissionStatus* decoded);

MissionAuthorityUpdate classifyMissionAuthority(
    const DecodedMissionStatus& status, bool have_current,
    std::uint32_t current_epoch, const ros::Time& current_entered_at,
    const std::string& current_compatibility_state);

}  // namespace wtb_control
