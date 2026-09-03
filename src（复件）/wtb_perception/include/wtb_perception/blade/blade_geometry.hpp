#pragma once

#include <cstdint>
#include <string>

#include <Eigen/Core>

namespace wtb_perception {

struct TimeStamp {
  std::uint32_t sec = 0U;
  std::uint32_t nsec = 0U;
};

struct BladeGeometry {
  std::int32_t blade_id = 0;
  std::string frame_id;
  TimeStamp stamp;

  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  Eigen::Vector3d u_span = Eigen::Vector3d::Zero();
  Eigen::Vector3d u_chord = Eigen::Vector3d::Zero();
  Eigen::Vector3d u_normal = Eigen::Vector3d::Zero();

  double s_min = 0.0;
  double s_max = 0.0;
  double blade_width_min = 0.0;
  double blade_width_max = 0.0;
  double blade_thickness_min = 0.0;
  double blade_thickness_max = 0.0;
  double flight_width_min = 0.0;
  double flight_width_max = 0.0;
  double flight_thickness_min = 0.0;
  double flight_thickness_max = 0.0;

  bool valid = false;
  bool stable = false;
  bool frozen = false;
  std::string status;
  TimeStamp last_cloud_stamp;
  TimeStamp last_extension_stamp;
};

}  // namespace wtb_perception
