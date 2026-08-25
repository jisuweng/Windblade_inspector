#pragma once

#include <cstddef>
#include <limits>
#include <string>

#include <Eigen/Core>

namespace wtb_control {

struct ControlReference {
  Eigen::Vector3d velocity_map{Eigen::Vector3d::Zero()};
  double desired_yaw_map{0.0};
  bool has_yaw{false};
  bool valid{false};
  bool hard_hold{true};
  double position_error{std::numeric_limits<double>::quiet_NaN()};
  std::string source{"HOLD"};
  std::string detail;
};

struct FrontPlane {
  Eigen::Vector3d centroid{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
  double distance{0.0};
  std::size_t point_count{0};
};

}  // namespace wtb_control
