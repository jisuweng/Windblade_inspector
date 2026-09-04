#pragma once

#include <cstdint>
#include <string>

#include "wtb_control/safety_requirements.hpp"

namespace wtb_control {

enum class SafetyLevel : std::uint8_t {
  OK = 0,
  DEGRADED = 1,
  HOLD_REQUIRED = 2,
  ABORT_REQUIRED = 3,
};

enum SafetyReason : std::uint32_t {
  ODOM_TIMEOUT = 1u,
  CLOUD_TIMEOUT = 2u,
  TARGET_INVALID = 4u,
  CONTROLLER_STALE = 8u,
  MODE_MISMATCH = 16u,
};

struct FreshObservation {
  bool valid{false};
  double received_s{0.0};
  double stamp_s{0.0};
};

struct TargetObservation : FreshObservation {
  std::uint32_t authority_epoch{0};
  std::string authority_state;
};

struct SafetyMonitorConfig {
  double odom_timeout_s{0.0};
  double cloud_timeout_s{0.0};
  double controller_timeout_s{0.0};
  double hub_target_timeout_s{0.0};
  double hub_target_grace_s{0.0};
  double blade_target_timeout_s{0.0};
  bool production_requires_mavros{false};
  bool production_requires_offboard{false};
};

struct SafetyInputs {
  double now_s{0.0};
  MissionState mission_state{MissionState::INIT};
  HubState hub_state{HubState::INACTIVE};
  BladeState blade_state{BladeState::INACTIVE};
  std::uint32_t authority_epoch{0};
  double authority_entered_s{0.0};
  std::string authority_state;

  FreshObservation odom;
  FreshObservation current_cloud_world;
  FreshObservation occupied_cloud;
  FreshObservation cloud_without_tower;
  FreshObservation controller_health;
  bool mavros_connected{false};
  bool offboard{false};

  TargetObservation hub_target;
  TargetObservation blade_target;
};

struct SafetyEvaluation {
  SafetyLevel level{SafetyLevel::OK};
  std::uint32_t reason_mask{0};
  std::string detail;
};

class SafetyMonitor {
 public:
  explicit SafetyMonitor(const SafetyMonitorConfig& config);

  SafetyEvaluation evaluate(const SafetyInputs& inputs) const;

 private:
  bool fresh(const FreshObservation& observation, double now_s,
             double timeout_s, bool require_stamp) const;
  bool targetMatchesAuthority(const TargetObservation& target,
                              const SafetyInputs& inputs) const;

  SafetyMonitorConfig config_;
};

}  // namespace wtb_control
