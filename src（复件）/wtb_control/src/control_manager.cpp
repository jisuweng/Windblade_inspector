#include "wtb_control/control_manager.hpp"

#include <stdexcept>

#include "wtb_control/controller_utils.hpp"

namespace wtb_control {

ControlManager::ControlManager(CommandLimiter* command_limiter)
    : command_limiter_(command_limiter) {
  if (command_limiter_ == nullptr) {
    throw std::invalid_argument("ControlManager requires CommandLimiter");
  }
}

void ControlManager::configure(const ControlManagerConfig& config) {
  authority_hold_duration_ = config.authority_hold_duration;
  tower_controller_.configure(config.tower);
  hub_controller_.configure(config.hub);
  blade_controller_.configure(config.blade);
}

AuthorityTransitionResult ControlManager::updateMissionAuthority(
    const DecodedMissionStatus& status, const ros::Time& received) {
  AuthorityTransitionResult result;
  result.update = classifyMissionAuthority(status, have_epoch_, epoch_,
                                           epoch_entered_, mission_state_);
  if (result.update == MissionAuthorityUpdate::REJECT_OLDER) {
    return result;
  }

  current_blade_id_ = status.current_blade_id;
  if (result.update == MissionAuthorityUpdate::UNCHANGED) {
    return result;
  }

  epoch_ = status.epoch;
  epoch_entered_ = status.state_entered_at;
  epoch_received_ = received;
  mission_state_ = status.compatibility_state;
  have_epoch_ = true;
  authority_phase_ = "PREPARE_HOLD";
  authority_phase_started_ = received;

  command_limiter_->reset();
  result.command_limiter_reset = true;
  tower_controller_.resetForAuthorityChange();
  hub_controller_.resetForAuthorityChange();
  blade_controller_.resetForAuthorityChange();
  result.controllers_reset = true;
  if (mission_state_ == "TOWER_CLIMB") {
    tower_controller_.resetForTowerClimbEntry();
    result.tower_climb_entry_reset = true;
  }
  return result;
}

ControlReference ControlManager::hardHold(const std::string& source,
                                          const std::string& detail) {
  ControlReference hold;
  hold.source = source;
  hold.detail = detail;
  return hold;
}

ControlManagerResult ControlManager::compute(
    const VehicleStateSnapshot& vehicle, const ros::Time& now, const double dt,
    const bool control_allowed) {
  ControlManagerResult result;
  result.reference = hardHold("SAFETY_HOLD", "no authorized command");
  if (!have_epoch_) {
    return result;
  }
  if (authority_phase_ == "PREPARE_HOLD") {
    result.phase = "PREPARE_HOLD";
    result.detail = "epoch handover";
    if ((now - authority_phase_started_).toSec() < authority_hold_duration_) {
      return result;
    }
    authority_phase_ = "ACTIVE";
    authority_phase_started_ = now;
  }

  result.authority_active = true;
  result.phase = "ACTIVE";
  result.detail.clear();
  if (!control_allowed) {
    return result;
  }
  return selectReference(vehicle, now, dt);
}

ControlManagerResult ControlManager::selectReference(
    const VehicleStateSnapshot& vehicle, const ros::Time& now,
    const double dt) {
  ControlManagerResult result;
  result.authority_active = true;
  result.phase = "ACTIVE";
  if (mission_state_ == "TOWER_CLIMB") {
    result.reference = tower_controller_.computeReference(vehicle, now, dt);
    return result;
  }
  if (mission_state_ == "HUB_ALIGNMENT" ||
      mission_state_ == "HUB_DISTANCE_HOLD") {
    const HubControlResult hub = hub_controller_.computeReference(vehicle, now);
    result.reference = hub.reference;
    result.target_reached_ack_due = hub.target_reached_ack_due;
    result.target_sequence = hub.target_sequence;
    result.target_stamp = hub.target_stamp;
    result.target_frame = hub.target_frame;
    return result;
  }
  if (bladeActiveState(mission_state_)) {
    const BladeControlResult blade = blade_controller_.computeReference(
        vehicle, now, epoch_, epoch_entered_, current_blade_id_);
    result.reference = blade.reference;
    result.blade_fault_due = blade.fault_due;
    result.blade_fault_epoch = blade.fault_epoch;
    result.blade_fault_text = blade.fault_text;
    return result;
  }
  result.reference = hardHold(mission_state_ + "_HOLD",
                              "mission state requires zero velocity");
  result.reference.valid = true;
  return result;
}

void ControlManager::updateTowerReference(const Eigen::Vector3d& reference,
                                          const std::string& frame,
                                          const ros::Time& received) {
  tower_controller_.updateTowerReference(reference, frame, received);
}

void ControlManager::updateFrontCloud(const sensor_msgs::PointCloud2& cloud,
                                      const ros::Time& received) {
  tower_controller_.updateFrontCloud(cloud, received);
}

void ControlManager::setHubTargetReady(const bool ready,
                                       const VehicleStateSnapshot& vehicle,
                                       const ros::Time& now) {
  hub_controller_.setTargetReady(ready, vehicle, now);
}

void ControlManager::updateHubTargetIdentity(
    const std::uint32_t sequence, const ros::Time& stamp,
    const std::string& frame, const VehicleStateSnapshot& vehicle,
    const ros::Time& now) {
  hub_controller_.updateTargetIdentity(sequence, stamp, frame, vehicle, now);
}

void ControlManager::invalidateHubTargetIdentity() {
  hub_controller_.invalidateTargetIdentity();
}

void ControlManager::updateHubTargetPose(
    const Eigen::Vector3d& position, const double yaw, const ros::Time& stamp,
    const std::string& frame, const VehicleStateSnapshot& vehicle,
    const ros::Time& now) {
  hub_controller_.updateTargetPose(position, yaw, stamp, frame, vehicle, now);
}

void ControlManager::tryAcceptHubTarget(const VehicleStateSnapshot& vehicle,
                                        const ros::Time& now) {
  hub_controller_.tryAcceptTarget(vehicle, now);
}

bool ControlManager::updateBladeActivePoints(
    const Eigen::Vector3d& observation_point,
    const Eigen::Vector3d& flight_point, const std::string& frame,
    const ros::Time& stamp, const ros::Time& received) {
  return blade_controller_.updateActivePoints(
      observation_point, flight_point, frame, stamp, received, have_epoch_,
      epoch_, epoch_entered_, bladeActiveState(mission_state_));
}

bool ControlManager::updateBladeActiveSpeed(const double speed) {
  return blade_controller_.updateActiveSpeed(speed);
}

bool ControlManager::referenceValid(const VehicleStateSnapshot& vehicle,
                                    const ros::Time& now) const {
  return have_epoch_ && hubState(mission_state_) &&
         hub_controller_.targetFresh(vehicle, now);
}

}  // namespace wtb_control
