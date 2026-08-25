#include "wtb_control/controller_node.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <vector>

#include <Eigen/Eigenvalues>

#include <sensor_msgs/point_cloud2_iterator.h>

#include "wtb_control/control_math.hpp"
#include "wtb_control/controller_utils.hpp"

namespace wtb_control {

void ControllerNode::towerReferenceCallback(
    const geometry_msgs::PointStamped::ConstPtr& message) {
  const Eigen::Vector3d reference = pointVector(message->point);
  const std::string frame = normalizedFrame(message->header.frame_id);
  if (!finiteVector(reference) || frame.empty()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  tower_reference_ = reference;
  tower_reference_frame_ = frame;
  tower_reference_received_ = ros::Time::now();
  have_tower_reference_ = true;
}

void ControllerNode::frontCloudCallback(
    const sensor_msgs::PointCloud2::ConstPtr& message) {
  if (normalizedFrame(message->header.frame_id).empty()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  front_cloud_ = *message;
  front_cloud_.header.frame_id = normalizedFrame(message->header.frame_id);
  front_cloud_received_ = ros::Time::now();
  have_front_cloud_ = true;
}

void ControllerNode::targetReadyCallback(
    const std_msgs::Bool::ConstPtr& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  target_ready_ = message->data;
  if (!target_ready_) {
    clearHubTargetLocked();
  } else {
    tryAcceptHubTargetLocked();
  }
}

void ControllerNode::targetIdentityCallback(
    const std_msgs::Header::ConstPtr& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (message->seq == 0 || message->stamp.isZero() ||
      normalizedFrame(message->frame_id).empty()) {
    have_target_identity_ = false;
    clearAcceptedHubTargetLocked();
    return;
  }
  std_msgs::Header identity = *message;
  identity.frame_id = normalizedFrame(message->frame_id);
  if (have_target_identity_ && !sameIdentity(identity, target_identity_)) {
    clearAcceptedHubTargetLocked();
    hub_candidate_confirmations_ = 0;
    have_hub_candidate_ = false;
  }
  target_identity_ = identity;
  have_target_identity_ = true;
  tryAcceptHubTargetLocked();
}

void ControllerNode::targetPoseCallback(
    const geometry_msgs::PoseStamped::ConstPtr& message) {
  const Eigen::Vector3d position = pointVector(message->pose.position);
  const double yaw = yawFromQuaternion(message->pose.orientation);
  const std::string frame = normalizedFrame(message->header.frame_id);
  if (!finiteVector(position) || !finiteScalar(yaw) || frame.empty() ||
      message->header.stamp.isZero()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  target_pose_ = *message;
  target_pose_.header.frame_id = frame;
  have_target_pose_ = true;
  tryAcceptHubTargetLocked();
}

void ControllerNode::clearAcceptedHubTargetLocked() {
  have_accepted_hub_target_ = false;
  hub_candidate_confirmations_ = 0;
  have_hub_candidate_ = false;
  hub_arrival_started_ = ros::Time(0);
}

void ControllerNode::clearHubTargetLocked() {
  have_target_identity_ = false;
  have_target_pose_ = false;
  clearAcceptedHubTargetLocked();
}

void ControllerNode::tryAcceptHubTargetLocked() {
  if (!target_ready_ || !have_target_identity_ || !have_target_pose_ ||
      !have_odom_) {
    return;
  }
  if (target_pose_.header.stamp != target_identity_.stamp ||
      normalizedFrame(target_pose_.header.frame_id) !=
          normalizedFrame(target_identity_.frame_id) ||
      normalizedFrame(target_pose_.header.frame_id) != odom_frame_) {
    return;
  }

  const Eigen::Vector3d position = pointVector(target_pose_.pose.position);
  const double yaw = yawFromQuaternion(target_pose_.pose.orientation);
  if (!finiteVector(position) || !finiteScalar(yaw)) {
    return;
  }

  if (have_accepted_hub_target_ &&
      sameIdentity(target_identity_, accepted_hub_identity_)) {
    const double position_change = (position - accepted_hub_position_).norm();
    const double yaw_change = std::abs(wrapAngle(yaw - accepted_hub_yaw_));
    if (position_change > same_id_position_tolerance_ ||
        yaw_change > same_id_yaw_tolerance_deg_ * kPi / 180.0) {
      ROS_ERROR_THROTTLE(
          1.0, "[CONTROLLER_CPP] immutable hub target changed in place");
      clearAcceptedHubTargetLocked();
      return;
    }
    accepted_hub_received_ = ros::Time::now();
    return;
  }

  if (!have_hub_candidate_ ||
      !sameIdentity(target_identity_, hub_candidate_identity_)) {
    hub_candidate_identity_ = target_identity_;
    hub_candidate_position_ = position;
    hub_candidate_yaw_ = yaw;
    hub_candidate_confirmations_ = 1;
    have_hub_candidate_ = true;
  } else {
    const double position_change = (position - hub_candidate_position_).norm();
    const double yaw_change = std::abs(wrapAngle(yaw - hub_candidate_yaw_));
    if (position_change > same_id_position_tolerance_ ||
        yaw_change > same_id_yaw_tolerance_deg_ * kPi / 180.0) {
      hub_candidate_position_ = position;
      hub_candidate_yaw_ = yaw;
      hub_candidate_confirmations_ = 1;
    } else {
      ++hub_candidate_confirmations_;
    }
  }

  if (hub_candidate_confirmations_ >= target_confirmations_) {
    accepted_hub_identity_ = hub_candidate_identity_;
    accepted_hub_position_ = hub_candidate_position_;
    accepted_hub_yaw_ = hub_candidate_yaw_;
    accepted_hub_received_ = ros::Time::now();
    have_accepted_hub_target_ = true;
  }
}

bool ControllerNode::hubTargetFreshLocked(const ros::Time& now) const {
  return have_accepted_hub_target_ && target_ready_ &&
         ageFresh(now, accepted_hub_received_, stale_timeout_) &&
         odomFreshLocked(now) &&
         normalizedFrame(accepted_hub_identity_.frame_id) == odom_frame_;
}

bool ControllerNode::fitFrontPlaneLocked(const ros::Time& now,
                                         Plane* plane) const {
  if (!front_plane_enabled_ || !have_front_cloud_ || !odomFreshLocked(now) ||
      !ageFresh(now, front_cloud_received_, stale_timeout_) ||
      normalizedFrame(front_cloud_.header.frame_id) != odom_frame_) {
    return false;
  }

  std::vector<Eigen::Vector3d> candidates;
  std::vector<double> depths;
  const Eigen::Vector3d forward(std::cos(odom_yaw_), std::sin(odom_yaw_),
                                0.0);
  const Eigen::Vector3d lateral(-forward.y(), forward.x(), 0.0);
  try {
    sensor_msgs::PointCloud2ConstIterator<float> iterator_x(front_cloud_, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iterator_y(front_cloud_, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iterator_z(front_cloud_, "z");
    for (; iterator_x != iterator_x.end();
         ++iterator_x, ++iterator_y, ++iterator_z) {
      const Eigen::Vector3d point(*iterator_x, *iterator_y, *iterator_z);
      if (!finiteVector(point)) {
        continue;
      }
      const Eigen::Vector3d delta = point - odom_position_;
      const double depth = delta.dot(forward);
      if (depth < front_min_range_ || depth > front_max_range_ ||
          std::abs(delta.dot(lateral)) > front_half_width_ ||
          std::abs(delta.z()) > front_z_window_) {
        continue;
      }
      candidates.push_back(point);
      depths.push_back(depth);
    }
  } catch (const std::runtime_error& error) {
    ROS_WARN_THROTTLE(1.0, "[CONTROLLER_CPP] cannot read front cloud: %s",
                      error.what());
    return false;
  }

  if (candidates.size() < static_cast<std::size_t>(front_min_points_)) {
    return false;
  }
  std::vector<double> sorted_depths = depths;
  const std::size_t percentile_index = static_cast<std::size_t>(
      std::floor(0.05 * static_cast<double>(sorted_depths.size() - 1)));
  std::nth_element(sorted_depths.begin(),
                   sorted_depths.begin() + percentile_index,
                   sorted_depths.end());
  const double first_depth = sorted_depths[percentile_index];

  std::vector<Eigen::Vector3d> surface;
  surface.reserve(candidates.size());
  for (std::size_t index = 0; index < candidates.size(); ++index) {
    if (depths[index] <= first_depth + front_nearest_slab_) {
      surface.push_back(candidates[index]);
    }
  }
  if (surface.size() < static_cast<std::size_t>(front_min_points_)) {
    return false;
  }

  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const auto& point : surface) {
    centroid += point;
  }
  centroid /= static_cast<double>(surface.size());
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto& point : surface) {
    const Eigen::Vector3d centered = point - centroid;
    covariance += centered * centered.transpose();
  }
  covariance /= static_cast<double>(surface.size());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info() != Eigen::Success) {
    return false;
  }
  Eigen::Vector3d normal = solver.eigenvectors().col(0);
  if (!finiteVector(normal) || normal.norm() <= 1.0e-6) {
    return false;
  }
  normal.normalize();
  if (normal.dot(odom_position_ - centroid) < 0.0) {
    normal = -normal;
  }
  if (std::abs(normal.dot(forward)) < front_min_normal_alignment_ ||
      normal.head<2>().norm() < 0.15) {
    return false;
  }

  plane->centroid = centroid;
  plane->normal = normal;
  plane->distance = std::abs((odom_position_ - centroid).dot(normal));
  plane->point_count = surface.size();
  return finiteScalar(plane->distance);
}

double ControllerNode::xHoldVelocityLocked() {
  if (!x_hold_enabled_) {
    return 0.0;
  }
  if (!have_x_reference_) {
    x_reference_ = odom_position_.x();
    have_x_reference_ = true;
    return 0.0;
  }
  const double error = x_reference_ - odom_position_.x();
  if (std::abs(error) <= std::abs(x_hold_deadband_)) {
    return 0.0;
  }
  return clamp(x_hold_kp_ * error, -std::abs(max_x_hold_speed_),
               std::abs(max_x_hold_speed_));
}

double ControllerNode::distanceSpeedLocked(const double distance,
                                           const double dt,
                                           bool* too_close) {
  const double error = surface_distance_ - distance;
  double speed = std::abs(error) <= std::abs(distance_deadband_)
                     ? 0.0
                     : distance_pid_.update(error, dt);
  *too_close =
      min_surface_distance_ > 0.0 && distance <= min_surface_distance_;
  if (*too_close) {
    speed = std::max(std::abs(speed), max_horizontal_speed_);
  }
  return speed;
}

ControllerNode::Reference ControllerNode::towerReferenceLocked(
    const ros::Time& now, const double dt) {
  Reference reference;
  reference.source = "TOWER_HOLD";
  if (!odomFreshLocked(now)) {
    reference.detail = "odometry stale";
    return reference;
  }

  Plane plane;
  if (fitFrontPlaneLocked(now, &plane)) {
    bool too_close = false;
    const double radial_speed =
        distanceSpeedLocked(plane.distance, dt, &too_close);
    Eigen::Vector2d normal_xy = plane.normal.head<2>();
    normal_xy.normalize();
    reference.velocity_map =
        Eigen::Vector3d(radial_speed * normal_xy.x() + xHoldVelocityLocked(),
                        radial_speed * normal_xy.y(),
                        too_close ? 0.0 : std::abs(ascend_speed_));
    reference.desired_yaw_map =
        std::atan2(plane.centroid.y() - odom_position_.y(),
                   plane.centroid.x() - odom_position_.x());
    reference.has_yaw = true;
    reference.valid = true;
    reference.hard_hold = false;
    reference.position_error = surface_distance_ - plane.distance;
    reference.source = "TOWER_FRONT_PLANE";
    std::ostringstream detail;
    detail << "surface=" << plane.distance << "m points=" << plane.point_count;
    reference.detail = detail.str();
    return reference;
  }

  if (!have_tower_reference_ ||
      !ageFresh(now, tower_reference_received_, stale_timeout_) ||
      tower_reference_frame_ != odom_frame_) {
    distance_pid_.reset();
    reference.detail = "front cloud and tower profile stale";
    return reference;
  }

  const Eigen::Vector2d outward(odom_position_.x() - tower_reference_.x(),
                                odom_position_.y() - tower_reference_.y());
  const double center_distance = outward.norm();
  if (center_distance <= 1.0e-3) {
    reference.detail = "vehicle at fitted tower center";
    return reference;
  }
  const Eigen::Vector2d radial = outward / center_distance;
  if (!have_side_unit_) {
    side_unit_ = radial;
    have_side_unit_ = true;
  }
  const double tower_radius = std::max(0.0, tower_reference_.z());
  const double surface_distance =
      std::max(0.0, center_distance - tower_radius);
  bool too_close = false;
  const double radial_speed =
      distanceSpeedLocked(surface_distance, dt, &too_close);
  const Eigen::Vector2d tangent(-side_unit_.y(), side_unit_.x());
  const double tangent_error = outward.dot(tangent);
  const double tangent_speed = -tangent_kp_ * tangent_error;
  const Eigen::Vector2d horizontal =
      radial_speed * radial + tangent_speed * tangent;
  reference.velocity_map =
      Eigen::Vector3d(horizontal.x() + xHoldVelocityLocked(), horizontal.y(),
                      too_close ? 0.0 : std::abs(ascend_speed_));
  reference.desired_yaw_map =
      std::atan2(tower_reference_.y() - odom_position_.y(),
                 tower_reference_.x() - odom_position_.x());
  reference.has_yaw = true;
  reference.valid = true;
  reference.hard_hold = false;
  reference.position_error = this->surface_distance_ - surface_distance;
  reference.source = "TOWER_PROFILE";
  reference.detail = "tower profile fallback";
  return reference;
}

ControllerNode::Reference ControllerNode::hubReferenceLocked(
    const ros::Time& now) {
  Reference reference;
  reference.source = "HUB_HOLD";
  if (!hubTargetFreshLocked(now)) {
    reference.detail = "hub target invalid or stale";
    hub_arrival_started_ = ros::Time(0);
    return reference;
  }
  const Eigen::Vector3d error = accepted_hub_position_ - odom_position_;
  const double distance = error.norm();
  if (distance <= hub_position_deadband_) {
    reference.velocity_map.setZero();
  } else {
    reference.velocity_map = hub_position_kp_ * error;
  }
  reference.desired_yaw_map = accepted_hub_yaw_;
  reference.has_yaw = true;
  reference.valid = true;
  reference.hard_hold = false;
  reference.position_error = distance;
  reference.source = "HUB_TARGET";
  reference.detail =
      "immutable target id=" + std::to_string(accepted_hub_identity_.seq);

  const double yaw_error = std::abs(wrapAngle(accepted_hub_yaw_ - odom_yaw_));
  const bool arrived = distance <= hub_position_deadband_ &&
                       yaw_error <= hub_arrival_yaw_tolerance_;
  if (!arrived) {
    hub_arrival_started_ = ros::Time(0);
    return reference;
  }
  if (hub_arrival_started_.isZero()) {
    hub_arrival_started_ = now;
  }
  if ((now - hub_arrival_started_).toSec() >= hub_arrival_hold_time_ &&
      (last_hub_ack_time_.isZero() ||
       (now - last_hub_ack_time_).toSec() >= hub_ack_repeat_period_)) {
    target_reached_pub_.publish(accepted_hub_identity_);
    last_hub_ack_time_ = now;
  }
  return reference;
}

}  // namespace wtb_control
