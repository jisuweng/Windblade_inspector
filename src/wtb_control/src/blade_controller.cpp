#include "wtb_control/blade_controller.hpp"

#include <algorithm>
#include <cmath>

#include <ros/ros.h>

#include "wtb_control/control_math.hpp"
#include "wtb_control/controller_node.hpp"
#include "wtb_control/controller_utils.hpp"

namespace wtb_control {

void BladeController::configure(const BladeControllerConfig& config) {
  config_ = config;
}

bool BladeController::updateActivePoints(
    const Eigen::Vector3d& observation_point,
    const Eigen::Vector3d& flight_point, const std::string& frame,
    const ros::Time& stamp, const ros::Time& received, const bool have_epoch,
    const std::uint32_t epoch, const ros::Time& epoch_entered,
    const bool blade_active) {
  if (frame.empty() || stamp.isZero() || !finiteVector(observation_point) ||
      !finiteVector(flight_point)) {
    return false;
  }
  if (!have_epoch || !blade_active) {
    return false;
  }
  if (stamp <= epoch_entered) {
    ROS_WARN_THROTTLE(
        1.0, "[CONTROLLER_CPP] ignored blade point from previous epoch");
    return false;
  }
  observation_point_ = observation_point;
  flight_point_ = flight_point;
  points_frame_ = frame;
  points_stamp_ = stamp;
  points_received_ = received;
  points_epoch_ = epoch;
  have_points_ = true;
  return true;
}

bool BladeController::updateActiveSpeed(const double speed) {
  if (!finiteScalar(speed) || speed <= 0.0) {
    return false;
  }
  active_speed_ = speed;
  have_active_speed_ = true;
  return true;
}

void BladeController::resetForAuthorityChange() {
  reference_acquired_ = false;
  fault_reported_ = false;
  have_points_ = false;
}

bool BladeController::ageFresh(const ros::Time& now,
                               const ros::Time& received,
                               const double timeout) const {
  if (received.isZero()) {
    return false;
  }
  const double age = (now - received).toSec();
  return age >= -0.1 && age <= timeout;
}

bool BladeController::pointsFresh(const VehicleStateSnapshot& vehicle,
                                  const ros::Time& now,
                                  const std::uint32_t epoch,
                                  const ros::Time& epoch_entered) const {
  if (!have_points_ || points_epoch_ != epoch ||
      points_frame_ != vehicle.odom_frame ||
      !ageFresh(now, points_received_, config_.points_timeout)) {
    return false;
  }
  const double stamp_age = (now - points_stamp_).toSec();
  return points_stamp_ > epoch_entered && stamp_age >= -0.1 &&
         stamp_age <= config_.points_timeout;
}

void BladeController::setFaultEvent(const std::string& text,
                                    const std::uint32_t epoch,
                                    BladeControlResult* result) {
  if (fault_reported_) {
    return;
  }
  result->fault_due = true;
  result->fault_epoch = epoch;
  result->fault_text = text;
  fault_reported_ = true;
}

BladeControlResult BladeController::computeReference(
    const VehicleStateSnapshot& vehicle, const ros::Time& now,
    const std::uint32_t epoch, const ros::Time& epoch_entered,
    const int current_blade_id) {
  BladeControlResult result;
  ControlReference& reference = result.reference;
  reference.source = "BLADE_HOLD";
  if (!vehicle.odom_fresh || !pointsFresh(vehicle, now, epoch, epoch_entered)) {
    reference.detail = reference_acquired_
                           ? "active blade reference expired"
                           : "waiting current-epoch blade reference";
    if (reference_acquired_) {
      setFaultEvent(reference.detail, epoch, &result);
    }
    return result;
  }

  const Eigen::Vector3d error = flight_point_ - vehicle.odom_position;
  const double distance = error.norm();
  if (!finiteScalar(distance) || distance > config_.max_target_distance) {
    reference.detail = "blade target exceeds distance gate";
    setFaultEvent(reference.detail, epoch, &result);
    return result;
  }
  double speed_limit = config_.max_linear_speed;
  if (have_active_speed_) {
    speed_limit = std::min(speed_limit, std::abs(active_speed_));
  }
  if (distance <= config_.arrival_radius) {
    reference.velocity_map.setZero();
  } else {
    const Eigen::Vector3d desired_velocity = config_.position_kp * error;
    reference.velocity_map = limitNorm(desired_velocity, speed_limit);
  }
  const Eigen::Vector3d look = observation_point_ - vehicle.odom_position;
  reference.desired_yaw_map =
      look.head<2>().norm() <= kVectorEpsilon
          ? vehicle.odom_yaw
          : wrapAngle(std::atan2(look.y(), look.x()) + config_.yaw_offset);
  reference.has_yaw = true;
  reference.valid = true;
  reference.hard_hold = false;
  reference.position_error = distance;
  reference.source = "BLADE_TARGET";
  reference.detail = "blade=" + std::to_string(current_blade_id);
  reference_acquired_ = true;
  return result;
}

void ControllerNode::activePointsCallback(
    const wtb_interfaces::ActivePointPair::ConstPtr& message) {
  const std::string frame = normalizedFrame(message->header.frame_id);
  if (frame.empty() || message->header.stamp.isZero()) {
    return;
  }
  const Eigen::Vector3d observation = pointVector(message->observation_point);
  const Eigen::Vector3d flight = pointVector(message->flight_point);
  if (!finiteVector(observation) || !finiteVector(flight)) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  blade_controller_.updateActivePoints(
      observation, flight, frame, message->header.stamp, ros::Time::now(),
      have_epoch_, epoch_, epoch_entered_, bladeActiveState(mission_state_));
}

void ControllerNode::activeSpeedCallback(
    const std_msgs::Float32::ConstPtr& message) {
  if (!finiteScalar(message->data) || message->data <= 0.0) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  blade_controller_.updateActiveSpeed(message->data);
}

}  // namespace wtb_control
