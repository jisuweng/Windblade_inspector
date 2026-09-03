#pragma once

#include "wtb_control/mission_fsm.hpp"

namespace wtb_control {

enum class RequiredCloud {
  NONE,
  CURRENT_CLOUD_WORLD,
  OCCUPIED_CLOUD,
  CLOUD_WITHOUT_TOWER,
};

enum class RequiredTarget {
  NONE,
  HUB_CONTROL_REFERENCE,
  BLADE_ACTIVE_POINT_PAIR,
};

struct SafetyRequirements {
  bool requires_odom{false};
  RequiredCloud cloud{RequiredCloud::NONE};
  RequiredTarget target{RequiredTarget::NONE};
  bool requires_controller{false};
  bool requires_mavros{false};
  bool requires_offboard{false};
};

SafetyRequirements safetyRequirementsFor(MissionState mission_state,
                                         HubState hub_state,
                                         BladeState blade_state);

const char* cloudAuthorityTopic(RequiredCloud cloud);
const char* targetAuthorityTopic(RequiredTarget target);

}  // namespace wtb_control
