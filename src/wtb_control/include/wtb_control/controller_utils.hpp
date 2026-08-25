#pragma once

#include <cmath>
#include <limits>
#include <string>
#include <unordered_set>

#include <Eigen/Core>

#include <geometry_msgs/Point.h>
#include <geometry_msgs/Quaternion.h>
#include <std_msgs/Header.h>

namespace wtb_control {

constexpr double kPi = 3.14159265358979323846;
constexpr double kVectorEpsilon = 1.0e-8;
constexpr const char* kControlPointsNamespace = "standalone_control_points";
constexpr const char* kFlightPointsNamespace = "standalone_flight_points";

inline bool finiteScalar(const double value) { return std::isfinite(value); }

inline bool finiteVector(const Eigen::Vector3d& value) {
  return value.array().isFinite().all();
}

inline std::string normalizedFrame(const std::string& frame) {
  return (!frame.empty() && frame.front() == '/') ? frame.substr(1) : frame;
}

inline double yawFromQuaternion(
    const geometry_msgs::Quaternion& quaternion) {
  const double norm = std::sqrt(
      quaternion.x * quaternion.x + quaternion.y * quaternion.y +
      quaternion.z * quaternion.z + quaternion.w * quaternion.w);
  if (!finiteScalar(norm) || norm <= 1.0e-9) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double x = quaternion.x / norm;
  const double y = quaternion.y / norm;
  const double z = quaternion.z / norm;
  const double w = quaternion.w / norm;
  return std::atan2(2.0 * (w * z + x * y),
                    1.0 - 2.0 * (y * y + z * z));
}

inline Eigen::Vector3d pointVector(const geometry_msgs::Point& point) {
  return Eigen::Vector3d(point.x, point.y, point.z);
}

inline bool sameIdentity(const std_msgs::Header& lhs,
                         const std_msgs::Header& rhs) {
  return lhs.seq == rhs.seq && lhs.stamp == rhs.stamp &&
         normalizedFrame(lhs.frame_id) == normalizedFrame(rhs.frame_id);
}

inline bool knownMissionState(const std::string& state) {
  static const std::unordered_set<std::string> states{
      "INIT",                  "WAIT_READY",
      "TOWER_CLIMB",           "HUB_ESTIMATION_HOLD",
      "HUB_ALIGNMENT",         "HUB_DISTANCE_HOLD",
      "BLADE_WAIT_READY",      "BLADE_BBOX_BUILD",
      "BLADE_APPROACH",        "BLADE_YELLOW",
      "BLADE_YELLOW_TO_RED",   "BLADE_RED",
      "BLADE_RED_TO_PURPLE",   "BLADE_PURPLE",
      "BLADE_PURPLE_TO_BLUE",  "BLADE_BLUE",
      "BLADE_RETURN",          "INSPECTION_FINISHED",
      "INSPECTION_ERROR"};
  return states.count(state) > 0;
}

inline bool bladeActiveState(const std::string& state) {
  static const std::unordered_set<std::string> states{
      "BLADE_APPROACH",       "BLADE_YELLOW",
      "BLADE_YELLOW_TO_RED", "BLADE_RED",
      "BLADE_RED_TO_PURPLE", "BLADE_PURPLE",
      "BLADE_PURPLE_TO_BLUE", "BLADE_BLUE",
      "BLADE_RETURN"};
  return states.count(state) > 0;
}

inline bool hubState(const std::string& state) {
  return state == "HUB_ESTIMATION_HOLD" || state == "HUB_ALIGNMENT" ||
         state == "HUB_DISTANCE_HOLD";
}

}  // namespace wtb_control
