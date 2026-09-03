#include "wtb_control/hub_controller.hpp"

#include <cmath>

#include <ros/ros.h>

#include "wtb_control/control_math.hpp"
#include "wtb_control/controller_utils.hpp"

namespace wtb_control {

void HubController::configure(const HubControllerConfig& config) {
  config_ = config;
}

bool HubController::sameIdentity(const Identity& lhs,
                                 const Identity& rhs) const {
  return lhs.sequence == rhs.sequence && lhs.stamp == rhs.stamp &&
         lhs.frame == rhs.frame;
}

bool HubController::ageFresh(const ros::Time& now,
                             const ros::Time& received,
                             const double timeout) const {
  if (received.isZero()) {
    return false;
  }
  const double age = (now - received).toSec();
  return age >= -0.1 && age <= timeout;
}

void HubController::clearAcceptedTarget() {
  have_accepted_target_ = false;
  candidate_confirmations_ = 0;
  have_candidate_ = false;
  arrival_started_ = ros::Time(0);
}

void HubController::clearTarget() {
  have_target_identity_ = false;
  have_target_pose_ = false;
  clearAcceptedTarget();
}

void HubController::resetForAuthorityChange() {
  arrival_started_ = ros::Time(0);
}

void HubController::setTargetReady(const bool ready,
                                   const VehicleStateSnapshot& vehicle,
                                   const ros::Time& now) {
  target_ready_ = ready;
  if (!target_ready_) {
    clearTarget();
  } else {
    tryAcceptTarget(vehicle, now);
  }
}

void HubController::updateTargetIdentity(
    const std::uint32_t sequence, const ros::Time& stamp,
    const std::string& frame, const VehicleStateSnapshot& vehicle,
    const ros::Time& now) {
  Identity identity;
  identity.sequence = sequence;
  identity.stamp = stamp;
  identity.frame = frame;
  if (have_target_identity_ && !sameIdentity(identity, target_identity_)) {
    clearAcceptedTarget();
    candidate_confirmations_ = 0;
    have_candidate_ = false;
  }
  target_identity_ = identity;
  have_target_identity_ = true;
  tryAcceptTarget(vehicle, now);
}

void HubController::invalidateTargetIdentity() {
  have_target_identity_ = false;
  clearAcceptedTarget();
}

void HubController::updateTargetPose(
    const Eigen::Vector3d& position, const double yaw, const ros::Time& stamp,
    const std::string& frame, const VehicleStateSnapshot& vehicle,
    const ros::Time& now) {
  target_pose_.position = position;
  target_pose_.yaw = yaw;
  target_pose_.stamp = stamp;
  target_pose_.frame = frame;
  have_target_pose_ = true;
  tryAcceptTarget(vehicle, now);
}

void HubController::tryAcceptTarget(const VehicleStateSnapshot& vehicle,
                                    const ros::Time& now) {
  if (!target_ready_ || !have_target_identity_ || !have_target_pose_ ||
      !vehicle.have_odom) {
    return;
  }
  if (target_pose_.stamp != target_identity_.stamp ||
      target_pose_.frame != target_identity_.frame ||
      target_pose_.frame != vehicle.odom_frame) {
    return;
  }
  const Eigen::Vector3d& position = target_pose_.position;
  const double yaw = target_pose_.yaw;
  if (!finiteVector(position) || !finiteScalar(yaw)) {
    return;
  }

  if (have_accepted_target_ &&
      sameIdentity(target_identity_, accepted_identity_)) {
    const double position_change = (position - accepted_position_).norm();
    const double yaw_change = std::abs(wrapAngle(yaw - accepted_yaw_));
    if (position_change > config_.same_id_position_tolerance ||
        yaw_change > config_.same_id_yaw_tolerance) {
      ROS_ERROR_THROTTLE(
          1.0, "[CONTROLLER_CPP] immutable hub target changed in place");
      clearAcceptedTarget();
      return;
    }
    accepted_received_ = now;
    return;
  }

  if (!have_candidate_ ||
      !sameIdentity(target_identity_, candidate_identity_)) {
    candidate_identity_ = target_identity_;
    candidate_position_ = position;
    candidate_yaw_ = yaw;
    candidate_confirmations_ = 1;
    have_candidate_ = true;
  } else {
    const double position_change = (position - candidate_position_).norm();
    const double yaw_change = std::abs(wrapAngle(yaw - candidate_yaw_));
    if (position_change > config_.same_id_position_tolerance ||
        yaw_change > config_.same_id_yaw_tolerance) {
      candidate_position_ = position;
      candidate_yaw_ = yaw;
      candidate_confirmations_ = 1;
    } else {
      ++candidate_confirmations_;
    }
  }

  if (candidate_confirmations_ >= config_.target_confirmations) {
    accepted_identity_ = candidate_identity_;
    accepted_position_ = candidate_position_;
    accepted_yaw_ = candidate_yaw_;
    accepted_received_ = now;
    have_accepted_target_ = true;
  }
}

bool HubController::targetFresh(const VehicleStateSnapshot& vehicle,
                                const ros::Time& now) const {
  return have_accepted_target_ && target_ready_ &&
         ageFresh(now, accepted_received_, config_.stale_timeout) &&
         vehicle.odom_fresh && accepted_identity_.frame == vehicle.odom_frame;
}

HubControlResult HubController::computeReference(
    const VehicleStateSnapshot& vehicle, const ros::Time& now) {
  HubControlResult result;
  ControlReference& reference = result.reference;
  reference.source = "HUB_HOLD";
  if (!targetFresh(vehicle, now)) {
    reference.detail = "hub target invalid or stale";
    arrival_started_ = ros::Time(0);
    return result;
  }
  const Eigen::Vector3d error = accepted_position_ - vehicle.odom_position;
  const double distance = error.norm();
  if (distance <= config_.position_deadband) {
    reference.velocity_map.setZero();
  } else {
    reference.velocity_map = config_.position_kp * error;
  }
  reference.desired_yaw_map = accepted_yaw_;
  reference.has_yaw = true;
  reference.valid = true;
  reference.hard_hold = false;
  reference.position_error = distance;
  reference.source = "HUB_TARGET";
  reference.detail =
      "immutable target id=" + std::to_string(accepted_identity_.sequence);

  const double yaw_error =
      std::abs(wrapAngle(accepted_yaw_ - vehicle.odom_yaw));
  const bool arrived = distance <= config_.position_deadband &&
                       yaw_error <= config_.arrival_yaw_tolerance;
  if (!arrived) {
    arrival_started_ = ros::Time(0);
    return result;
  }
  if (arrival_started_.isZero()) {
    arrival_started_ = now;
  }
  if ((now - arrival_started_).toSec() >= config_.arrival_hold_time &&
      (last_ack_time_.isZero() ||
       (now - last_ack_time_).toSec() >= config_.ack_repeat_period)) {
    result.target_reached_ack_due = true;
    result.target_sequence = accepted_identity_.sequence;
    result.target_stamp = accepted_identity_.stamp;
    result.target_frame = accepted_identity_.frame;
    last_ack_time_ = now;
  }
  return result;
}

}  // namespace wtb_control
