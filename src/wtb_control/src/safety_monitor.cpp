#include "wtb_control/safety_monitor.hpp"

#include <cmath>
#include <sstream>
#include <vector>

namespace wtb_control {
namespace {

constexpr double kFutureToleranceS = 0.1;

SafetyLevel severityFor(const std::uint32_t reason) {
  if (reason == CONTROLLER_STALE) {
    return SafetyLevel::ABORT_REQUIRED;
  }
  if (reason == CLOUD_TIMEOUT) {
    return SafetyLevel::DEGRADED;
  }
  return SafetyLevel::HOLD_REQUIRED;
}

const char* reasonName(const std::uint32_t reason) {
  switch (reason) {
    case ODOM_TIMEOUT:
      return "ODOM_TIMEOUT";
    case CLOUD_TIMEOUT:
      return "CLOUD_TIMEOUT";
    case TARGET_INVALID:
      return "TARGET_INVALID";
    case CONTROLLER_STALE:
      return "CONTROLLER_STALE";
    case MODE_MISMATCH:
      return "MODE_MISMATCH";
    default:
      return "UNKNOWN";
  }
}

const FreshObservation& selectedCloud(const SafetyInputs& inputs,
                                      const RequiredCloud cloud) {
  switch (cloud) {
    case RequiredCloud::CURRENT_CLOUD_WORLD:
      return inputs.current_cloud_world;
    case RequiredCloud::OCCUPIED_CLOUD:
      return inputs.occupied_cloud;
    case RequiredCloud::CLOUD_WITHOUT_TOWER:
      return inputs.cloud_without_tower;
    case RequiredCloud::NONE:
      break;
  }
  static const FreshObservation none;
  return none;
}

}  // namespace

SafetyMonitor::SafetyMonitor(const SafetyMonitorConfig& config)
    : config_(config) {}

bool SafetyMonitor::fresh(const FreshObservation& observation,
                          const double now_s, const double timeout_s,
                          const bool require_stamp) const {
  if (!observation.valid || !std::isfinite(now_s) ||
      !std::isfinite(observation.received_s) || timeout_s <= 0.0) {
    return false;
  }
  const double receive_age = now_s - observation.received_s;
  if (receive_age < -kFutureToleranceS || receive_age > timeout_s) {
    return false;
  }
  if (!require_stamp) {
    return true;
  }
  if (!std::isfinite(observation.stamp_s) || observation.stamp_s <= 0.0) {
    return false;
  }
  const double stamp_age = now_s - observation.stamp_s;
  return stamp_age >= -kFutureToleranceS && stamp_age <= timeout_s;
}

bool SafetyMonitor::targetMatchesAuthority(
    const TargetObservation& target, const SafetyInputs& inputs) const {
  return target.authority_epoch != 0 &&
         target.authority_epoch == inputs.authority_epoch &&
         target.authority_state == inputs.authority_state &&
         target.stamp_s > inputs.authority_entered_s;
}

SafetyEvaluation SafetyMonitor::evaluate(const SafetyInputs& inputs) const {
  const SafetyRequirements requirements = safetyRequirementsFor(
      inputs.mission_state, inputs.hub_state, inputs.blade_state);
  std::vector<std::uint32_t> reasons;

  if (requirements.requires_odom &&
      !fresh(inputs.odom, inputs.now_s, config_.odom_timeout_s, false)) {
    reasons.push_back(ODOM_TIMEOUT);
  }

  if (requirements.cloud != RequiredCloud::NONE &&
      !fresh(selectedCloud(inputs, requirements.cloud), inputs.now_s,
             config_.cloud_timeout_s, false)) {
    reasons.push_back(CLOUD_TIMEOUT);
  }

  bool target_valid = true;
  if (requirements.target == RequiredTarget::HUB_CONTROL_REFERENCE) {
    const double authority_age = inputs.now_s - inputs.authority_entered_s;
    const bool authority_settled =
        std::isfinite(authority_age) &&
        authority_age >= config_.hub_target_grace_s;
    target_valid = !authority_settled ||
                   (targetMatchesAuthority(inputs.hub_target, inputs) &&
                    fresh(inputs.hub_target, inputs.now_s,
                          config_.hub_target_timeout_s, true));
  } else if (requirements.target ==
             RequiredTarget::BLADE_ACTIVE_POINT_PAIR) {
    target_valid = targetMatchesAuthority(inputs.blade_target, inputs) &&
                   fresh(inputs.blade_target, inputs.now_s,
                         config_.blade_target_timeout_s, true);
  }
  if (!target_valid) {
    reasons.push_back(TARGET_INVALID);
  }

  const bool controller_fresh =
      !requirements.requires_controller ||
      fresh(inputs.controller_health, inputs.now_s,
            config_.controller_timeout_s, true);
  if (!controller_fresh) {
    reasons.push_back(CONTROLLER_STALE);
  }

  if (controller_fresh && requirements.requires_controller) {
    const bool mavros_mismatch = requirements.requires_mavros &&
                                 config_.production_requires_mavros &&
                                 !inputs.mavros_connected;
    const bool offboard_mismatch = requirements.requires_offboard &&
                                   config_.production_requires_offboard &&
                                   !inputs.offboard;
    if (mavros_mismatch || offboard_mismatch) {
      reasons.push_back(MODE_MISMATCH);
    }
  }

  SafetyEvaluation evaluation;
  std::ostringstream detail;
  for (std::size_t index = 0; index < reasons.size(); ++index) {
    const std::uint32_t reason = reasons[index];
    evaluation.reason_mask |= reason;
    const SafetyLevel severity = severityFor(reason);
    if (static_cast<std::uint8_t>(severity) >
        static_cast<std::uint8_t>(evaluation.level)) {
      evaluation.level = severity;
    }
    if (index != 0) {
      detail << ",";
    }
    detail << reasonName(reason);
  }
  evaluation.detail = detail.str();
  return evaluation;
}

}  // namespace wtb_control
