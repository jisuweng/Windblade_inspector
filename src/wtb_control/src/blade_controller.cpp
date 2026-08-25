#include "wtb_control/controller_node.hpp"

#include <algorithm>
#include <cmath>

#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>

#include "wtb_control/control_math.hpp"
#include "wtb_control/controller_utils.hpp"

namespace wtb_control {

void ControllerNode::activePointsCallback(
    const visualization_msgs::MarkerArray::ConstPtr& message) {
  const visualization_msgs::Marker* control_marker = nullptr;
  const visualization_msgs::Marker* flight_marker = nullptr;
  for (const auto& marker : message->markers) {
    if (marker.action == visualization_msgs::Marker::DELETE ||
        marker.action == visualization_msgs::Marker::DELETEALL) {
      continue;
    }
    if (marker.ns == kControlPointsNamespace) {
      control_marker = &marker;
    } else if (marker.ns == kFlightPointsNamespace) {
      flight_marker = &marker;
    }
  }
  if (control_marker == nullptr || flight_marker == nullptr ||
      control_marker->points.empty() || flight_marker->points.empty()) {
    return;
  }

  const std::string control_frame =
      normalizedFrame(control_marker->header.frame_id);
  const std::string flight_frame =
      normalizedFrame(flight_marker->header.frame_id);
  if (control_frame.empty() || flight_frame.empty() ||
      control_frame != flight_frame ||
      control_marker->header.stamp.isZero() ||
      flight_marker->header.stamp.isZero() ||
      std::abs((control_marker->header.stamp - flight_marker->header.stamp)
                   .toSec()) > 0.05) {
    return;
  }
  const Eigen::Vector3d control = pointVector(control_marker->points.back());
  const Eigen::Vector3d flight = pointVector(flight_marker->points.back());
  if (!finiteVector(control) || !finiteVector(flight)) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_epoch_ || !bladeActiveState(mission_state_)) {
    return;
  }
  const ros::Time stamp =
      std::min(control_marker->header.stamp, flight_marker->header.stamp);
  if (stamp <= epoch_entered_) {
    ROS_WARN_THROTTLE(
        1.0, "[CONTROLLER_CPP] ignored blade point from previous epoch");
    return;
  }
  blade_control_point_ = control;
  blade_flight_point_ = flight;
  blade_points_frame_ = flight_frame;
  blade_points_stamp_ = stamp;
  blade_points_received_ = ros::Time::now();
  blade_points_epoch_ = epoch_;
  have_blade_points_ = true;
}

void ControllerNode::activeSpeedCallback(
    const std_msgs::Float32::ConstPtr& message) {
  const double speed = message->data;
  if (!finiteScalar(speed) || speed <= 0.0) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  active_blade_speed_ = speed;
  have_active_blade_speed_ = true;
}

bool ControllerNode::bladePointsFreshLocked(const ros::Time& now) const {
  if (!have_blade_points_ || blade_points_epoch_ != epoch_ ||
      blade_points_frame_ != odom_frame_ ||
      !ageFresh(now, blade_points_received_, blade_points_timeout_)) {
    return false;
  }
  const double stamp_age = (now - blade_points_stamp_).toSec();
  return blade_points_stamp_ > epoch_entered_ && stamp_age >= -0.1 &&
         stamp_age <= blade_points_timeout_;
}

ControllerNode::Reference ControllerNode::bladeReferenceLocked(
    const ros::Time& now) {
  Reference reference;
  reference.source = "BLADE_HOLD";
  if (!odomFreshLocked(now) || !bladePointsFreshLocked(now)) {
    reference.detail = blade_reference_acquired_
                           ? "active blade reference expired"
                           : "waiting current-epoch blade reference";
    if (blade_reference_acquired_) {
      reportBladeFaultLocked(reference.detail);
    }
    return reference;
  }

  const Eigen::Vector3d error = blade_flight_point_ - odom_position_;
  const double distance = error.norm();
  if (!finiteScalar(distance) || distance > blade_max_target_distance_) {
    reference.detail = "blade target exceeds distance gate";
    reportBladeFaultLocked(reference.detail);
    return reference;
  }
  double speed_limit = max_linear_speed_;
  if (have_active_blade_speed_) {
    speed_limit = std::min(speed_limit, std::abs(active_blade_speed_));
  }
  if (distance <= blade_arrival_radius_) {
    reference.velocity_map.setZero();
  } else {
    const Eigen::Vector3d desired_velocity = blade_position_kp_ * error;
    reference.velocity_map = limitNorm(desired_velocity, speed_limit);
  }
  const Eigen::Vector3d look = blade_control_point_ - odom_position_;
  reference.desired_yaw_map =
      look.head<2>().norm() <= kVectorEpsilon
          ? odom_yaw_
          : wrapAngle(std::atan2(look.y(), look.x()) + blade_yaw_offset_);
  reference.has_yaw = true;
  reference.valid = true;
  reference.hard_hold = false;
  reference.position_error = distance;
  reference.source = "BLADE_TARGET";
  reference.detail = "blade=" + std::to_string(current_blade_id_);
  blade_reference_acquired_ = true;
  return reference;
}

void ControllerNode::reportBladeFaultLocked(const std::string& text) {
  if (blade_fault_reported_) {
    return;
  }
  std_msgs::String message;
  message.data = "epoch=" + std::to_string(epoch_) + " " + text;
  fault_pub_.publish(message);
  blade_fault_reported_ = true;
}

}  // namespace wtb_control
