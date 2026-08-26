#include "wtb_control/tower_controller.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <vector>

#include <Eigen/Eigenvalues>

#include <ros/ros.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include "wtb_control/control_math.hpp"
#include "wtb_control/controller_utils.hpp"

namespace wtb_control {

void TowerController::configure(const TowerControllerConfig& config) {
  config_ = config;
  distance_pid_.configure(config_.tower_kp, config_.tower_ki,
                          config_.tower_kd, config_.tower_integral_limit);
}

void TowerController::updateTowerReference(const Eigen::Vector3d& reference,
                                           const std::string& frame,
                                           const ros::Time& received) {
  tower_reference_ = reference;
  tower_reference_frame_ = frame;
  tower_reference_received_ = received;
  have_tower_reference_ = true;
}

void TowerController::updateFrontCloud(const sensor_msgs::PointCloud2& cloud,
                                       const ros::Time& received) {
  front_cloud_ = cloud;
  front_cloud_received_ = received;
  have_front_cloud_ = true;
}

void TowerController::resetForAuthorityChange() { distance_pid_.reset(); }

void TowerController::resetForTowerClimbEntry() {
  have_side_unit_ = false;
  have_x_reference_ = false;
}

bool TowerController::ageFresh(const ros::Time& now,
                               const ros::Time& received,
                               const double timeout) const {
  if (received.isZero()) {
    return false;
  }
  const double age = (now - received).toSec();
  return age >= -0.1 && age <= timeout;
}

bool TowerController::fitFrontPlane(const VehicleStateSnapshot& vehicle,
                                    const ros::Time& now,
                                    FrontPlane* plane) const {
  if (!config_.front_plane_enabled || !have_front_cloud_ ||
      !vehicle.odom_fresh ||
      !ageFresh(now, front_cloud_received_, config_.stale_timeout) ||
      normalizedFrame(front_cloud_.header.frame_id) != vehicle.odom_frame) {
    return false;
  }

  std::vector<Eigen::Vector3d> candidates;
  std::vector<double> depths;
  const Eigen::Vector3d forward(std::cos(vehicle.odom_yaw),
                                std::sin(vehicle.odom_yaw), 0.0);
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
      const Eigen::Vector3d delta = point - vehicle.odom_position;
      const double depth = delta.dot(forward);
      if (depth < config_.front_min_range ||
          depth > config_.front_max_range ||
          std::abs(delta.dot(lateral)) > config_.front_half_width ||
          std::abs(delta.z()) > config_.front_z_window) {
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

  if (candidates.size() < static_cast<std::size_t>(config_.front_min_points)) {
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
    if (depths[index] <= first_depth + config_.front_nearest_slab) {
      surface.push_back(candidates[index]);
    }
  }
  if (surface.size() < static_cast<std::size_t>(config_.front_min_points)) {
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
  if (normal.dot(vehicle.odom_position - centroid) < 0.0) {
    normal = -normal;
  }
  if (std::abs(normal.dot(forward)) < config_.front_min_normal_alignment ||
      normal.head<2>().norm() < 0.15) {
    return false;
  }

  plane->centroid = centroid;
  plane->normal = normal;
  plane->distance =
      std::abs((vehicle.odom_position - centroid).dot(normal));
  plane->point_count = surface.size();
  return finiteScalar(plane->distance);
}

double TowerController::xHoldVelocity(const VehicleStateSnapshot& vehicle) {
  if (!config_.x_hold_enabled) {
    return 0.0;
  }
  if (!have_x_reference_) {
    x_reference_ = vehicle.odom_position.x();
    have_x_reference_ = true;
    return 0.0;
  }
  const double error = x_reference_ - vehicle.odom_position.x();
  if (std::abs(error) <= std::abs(config_.x_hold_deadband)) {
    return 0.0;
  }
  return clamp(config_.x_hold_kp * error,
               -std::abs(config_.max_x_hold_speed),
               std::abs(config_.max_x_hold_speed));
}

double TowerController::distanceSpeed(const double distance, const double dt,
                                      bool* too_close) {
  const double error = config_.surface_distance - distance;
  double speed = std::abs(error) <= std::abs(config_.distance_deadband)
                     ? 0.0
                     : distance_pid_.update(error, dt);
  *too_close = config_.min_surface_distance > 0.0 &&
               distance <= config_.min_surface_distance;
  if (*too_close) {
    speed = std::max(std::abs(speed), config_.max_horizontal_speed);
  }
  return speed;
}

ControlReference TowerController::computeReference(
    const VehicleStateSnapshot& vehicle, const ros::Time& now,
    const double dt) {
  ControlReference reference;
  reference.source = "TOWER_HOLD";
  if (!vehicle.odom_fresh) {
    reference.detail = "odometry stale";
    return reference;
  }

  FrontPlane plane;
  if (fitFrontPlane(vehicle, now, &plane)) {
    bool too_close = false;
    const double radial_speed = distanceSpeed(plane.distance, dt, &too_close);
    Eigen::Vector2d normal_xy = plane.normal.head<2>();
    normal_xy.normalize();
    reference.velocity_map =
        Eigen::Vector3d(radial_speed * normal_xy.x() + xHoldVelocity(vehicle),
                        radial_speed * normal_xy.y(),
                        too_close ? 0.0 : std::abs(config_.ascend_speed));
    reference.desired_yaw_map =
        std::atan2(plane.centroid.y() - vehicle.odom_position.y(),
                   plane.centroid.x() - vehicle.odom_position.x());
    reference.has_yaw = true;
    reference.valid = true;
    reference.hard_hold = false;
    reference.position_error = config_.surface_distance - plane.distance;
    reference.source = "TOWER_FRONT_PLANE";
    std::ostringstream detail;
    detail << "surface=" << plane.distance << "m points=" << plane.point_count;
    reference.detail = detail.str();
    return reference;
  }

  if (!have_tower_reference_ ||
      !ageFresh(now, tower_reference_received_, config_.stale_timeout) ||
      tower_reference_frame_ != vehicle.odom_frame) {
    distance_pid_.reset();
    reference.detail = "front cloud and tower profile stale";
    return reference;
  }

  const Eigen::Vector2d outward(
      vehicle.odom_position.x() - tower_reference_.x(),
      vehicle.odom_position.y() - tower_reference_.y());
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
  const double radial_speed = distanceSpeed(surface_distance, dt, &too_close);
  const Eigen::Vector2d tangent(-side_unit_.y(), side_unit_.x());
  const double tangent_error = outward.dot(tangent);
  const double tangent_speed = -config_.tangent_kp * tangent_error;
  const Eigen::Vector2d horizontal =
      radial_speed * radial + tangent_speed * tangent;
  reference.velocity_map =
      Eigen::Vector3d(horizontal.x() + xHoldVelocity(vehicle), horizontal.y(),
                      too_close ? 0.0 : std::abs(config_.ascend_speed));
  reference.desired_yaw_map =
      std::atan2(tower_reference_.y() - vehicle.odom_position.y(),
                 tower_reference_.x() - vehicle.odom_position.x());
  reference.has_yaw = true;
  reference.valid = true;
  reference.hard_hold = false;
  reference.position_error = config_.surface_distance - surface_distance;
  reference.source = "TOWER_PROFILE";
  reference.detail = "tower profile fallback";
  return reference;
}

}  // namespace wtb_control
