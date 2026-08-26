#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>

#include <Eigen/Core>

#include <ros/time.h>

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

struct VehicleStateSnapshot {
  bool have_odom{false};
  bool odom_fresh{false};
  Eigen::Vector3d odom_position{Eigen::Vector3d::Zero()};
  double odom_yaw{0.0};
  std::string odom_frame;
  ros::Time odom_received;
};

struct ControlCommand {
  Eigen::Vector3d linear{Eigen::Vector3d::Zero()};
  double yaw_rate{0.0};
};

struct HubControlResult {
  ControlReference reference;
  bool target_reached_ack_due{false};
  std::uint32_t target_sequence{0};
  ros::Time target_stamp;
  std::string target_frame;
};

struct BladeControlResult {
  ControlReference reference;
  bool fault_due{false};
  std::uint32_t fault_epoch{0};
  std::string fault_text;
};

struct FrontPlane {
  Eigen::Vector3d centroid{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
  double distance{0.0};
  std::size_t point_count{0};
};

}  // namespace wtb_control
