#include "wtb_control/safety_requirements.hpp"

namespace wtb_control {

SafetyRequirements safetyRequirementsFor(const MissionState mission_state,
                                         const HubState hub_state,
                                         const BladeState blade_state) {
  SafetyRequirements requirements;
  requirements.requires_odom = mission_state == MissionState::WAIT_READY;

  const bool flight_active =
      mission_state == MissionState::TOWER_CLIMB ||
      mission_state == MissionState::HUB_PROCESS ||
      mission_state == MissionState::BLADE_INSPECTION;
  requirements.requires_odom = requirements.requires_odom || flight_active;
  requirements.requires_controller = flight_active;
  requirements.requires_mavros = flight_active;
  requirements.requires_offboard = flight_active;

  if (mission_state == MissionState::TOWER_CLIMB) {
    requirements.cloud = RequiredCloud::CURRENT_CLOUD_WORLD;
    return requirements;
  }

  if (mission_state == MissionState::HUB_PROCESS) {
    if (hub_state == HubState::WAIT_GEOMETRY ||
        hub_state == HubState::HOLD_AND_REFINE) {
      requirements.cloud = RequiredCloud::OCCUPIED_CLOUD;
    }
    if (hub_state == HubState::ALIGN_TARGET ||
        hub_state == HubState::HOLD_AND_REFINE) {
      requirements.target = RequiredTarget::HUB_CONTROL_REFERENCE;
    }
    return requirements;
  }

  if (mission_state != MissionState::BLADE_INSPECTION) {
    return requirements;
  }
  if (blade_state == BladeState::WAIT_READY ||
      blade_state == BladeState::BUILD_BBOX ||
      blade_state == BladeState::EXECUTE_PATH) {
    requirements.cloud = RequiredCloud::CLOUD_WITHOUT_TOWER;
  }
  if (blade_state == BladeState::EXECUTE_PATH ||
      blade_state == BladeState::RETURN) {
    requirements.target = RequiredTarget::BLADE_ACTIVE_POINT_PAIR;
  }
  return requirements;
}

const char* cloudAuthorityTopic(const RequiredCloud cloud) {
  switch (cloud) {
    case RequiredCloud::NONE:
      return "";
    case RequiredCloud::CURRENT_CLOUD_WORLD:
      return "/wtb/current_cloud_world";
    case RequiredCloud::OCCUPIED_CLOUD:
      return "/wtb/occupied_cloud";
    case RequiredCloud::CLOUD_WITHOUT_TOWER:
      return "/wtb/cloud_without_tower";
  }
  return "";
}

const char* targetAuthorityTopic(const RequiredTarget target) {
  switch (target) {
    case RequiredTarget::NONE:
      return "";
    case RequiredTarget::HUB_CONTROL_REFERENCE:
      return "/wtb/control/reference_valid";
    case RequiredTarget::BLADE_ACTIVE_POINT_PAIR:
      return "/wtb/blade_inspection/active_point_pair";
  }
  return "";
}

}  // namespace wtb_control
