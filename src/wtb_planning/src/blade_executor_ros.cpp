#include "wtb_planning/blade_executor_ros.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

#include <geometry_msgs/Point.h>

namespace wtb_planning {
namespace {

using MissionStatus = wtb_interfaces::MissionStatus;

bool finitePoint(const geometry_msgs::Point& point) {
  return std::isfinite(point.x) && std::isfinite(point.y) &&
         std::isfinite(point.z);
}

Eigen::Vector3d toEigen(const geometry_msgs::Point& point) {
  return Eigen::Vector3d(point.x, point.y, point.z);
}

geometry_msgs::Point toRosPoint(const Eigen::Vector3d& point) {
  geometry_msgs::Point result;
  result.x = point.x();
  result.y = point.y();
  result.z = point.z();
  return result;
}

void setError(const std::string& value, std::string* error) {
  if (error != nullptr) *error = value;
}

bool compatibilityState(const std::uint8_t value, std::string* state) {
  switch (value) {
    case MissionStatus::COMPATIBILITY_INIT: *state = "INIT"; return true;
    case MissionStatus::COMPATIBILITY_WAIT_READY:
      *state = "WAIT_READY"; return true;
    case MissionStatus::COMPATIBILITY_TOWER_CLIMB:
      *state = "TOWER_CLIMB"; return true;
    case MissionStatus::COMPATIBILITY_HUB_ESTIMATION_HOLD:
      *state = "HUB_ESTIMATION_HOLD"; return true;
    case MissionStatus::COMPATIBILITY_HUB_ALIGNMENT:
      *state = "HUB_ALIGNMENT"; return true;
    case MissionStatus::COMPATIBILITY_HUB_DISTANCE_HOLD:
      *state = "HUB_DISTANCE_HOLD"; return true;
    case MissionStatus::COMPATIBILITY_BLADE_WAIT_READY:
      *state = "BLADE_WAIT_READY"; return true;
    case MissionStatus::COMPATIBILITY_BLADE_BBOX_BUILD:
      *state = "BLADE_BBOX_BUILD"; return true;
    case MissionStatus::COMPATIBILITY_BLADE_APPROACH:
      *state = "BLADE_APPROACH"; return true;
    case MissionStatus::COMPATIBILITY_BLADE_YELLOW:
      *state = "BLADE_YELLOW"; return true;
    case MissionStatus::COMPATIBILITY_BLADE_YELLOW_TO_RED:
      *state = "BLADE_YELLOW_TO_RED"; return true;
    case MissionStatus::COMPATIBILITY_BLADE_RED:
      *state = "BLADE_RED"; return true;
    case MissionStatus::COMPATIBILITY_BLADE_RED_TO_PURPLE:
      *state = "BLADE_RED_TO_PURPLE"; return true;
    case MissionStatus::COMPATIBILITY_BLADE_PURPLE:
      *state = "BLADE_PURPLE"; return true;
    case MissionStatus::COMPATIBILITY_BLADE_PURPLE_TO_BLUE:
      *state = "BLADE_PURPLE_TO_BLUE"; return true;
    case MissionStatus::COMPATIBILITY_BLADE_BLUE:
      *state = "BLADE_BLUE"; return true;
    case MissionStatus::COMPATIBILITY_BLADE_RETURN:
      *state = "BLADE_RETURN"; return true;
    case MissionStatus::COMPATIBILITY_INSPECTION_FINISHED:
      *state = "INSPECTION_FINISHED"; return true;
    case MissionStatus::COMPATIBILITY_INSPECTION_ERROR:
      *state = "INSPECTION_ERROR"; return true;
    default: return false;
  }
}

bool missionState(const std::uint8_t value, std::string* state) {
  switch (value) {
    case MissionStatus::MISSION_INIT: *state = "INIT"; return true;
    case MissionStatus::MISSION_WAIT_READY:
      *state = "WAIT_READY"; return true;
    case MissionStatus::MISSION_TOWER_CLIMB:
      *state = "TOWER_CLIMB"; return true;
    case MissionStatus::MISSION_HUB_PROCESS:
      *state = "HUB_PROCESS"; return true;
    case MissionStatus::MISSION_BLADE_INSPECTION:
      *state = "BLADE_INSPECTION"; return true;
    case MissionStatus::MISSION_FINISHED:
      *state = "FINISHED"; return true;
    case MissionStatus::MISSION_ERROR: *state = "ERROR"; return true;
    default: return false;
  }
}

bool bladeState(const std::uint8_t value, std::string* state) {
  switch (value) {
    case MissionStatus::BLADE_INACTIVE: *state = "INACTIVE"; return true;
    case MissionStatus::BLADE_WAIT_READY:
      *state = "WAIT_READY"; return true;
    case MissionStatus::BLADE_BUILD_BBOX:
      *state = "BUILD_BBOX"; return true;
    case MissionStatus::BLADE_EXECUTE_PATH:
      *state = "EXECUTE_PATH"; return true;
    case MissionStatus::BLADE_RETURN: *state = "RETURN"; return true;
    case MissionStatus::BLADE_COMPLETE: *state = "COMPLETE"; return true;
    case MissionStatus::BLADE_FAILED: *state = "FAILED"; return true;
    default: return false;
  }
}

bool bladeSegment(const std::uint8_t value, std::string* segment) {
  switch (value) {
    case MissionStatus::BLADE_SEGMENT_NONE:
      *segment = "NONE"; return true;
    case MissionStatus::BLADE_SEGMENT_APPROACH:
      *segment = "APPROACH"; return true;
    case MissionStatus::BLADE_SEGMENT_YELLOW:
      *segment = "YELLOW"; return true;
    case MissionStatus::BLADE_SEGMENT_YELLOW_TO_RED:
      *segment = "YELLOW_TO_RED"; return true;
    case MissionStatus::BLADE_SEGMENT_RED: *segment = "RED"; return true;
    case MissionStatus::BLADE_SEGMENT_RED_TO_PURPLE:
      *segment = "RED_TO_PURPLE"; return true;
    case MissionStatus::BLADE_SEGMENT_PURPLE:
      *segment = "PURPLE"; return true;
    case MissionStatus::BLADE_SEGMENT_PURPLE_TO_BLUE:
      *segment = "PURPLE_TO_BLUE"; return true;
    case MissionStatus::BLADE_SEGMENT_BLUE:
      *segment = "BLUE"; return true;
    default: return false;
  }
}

bool knownFault(const std::uint8_t value) {
  switch (value) {
    case MissionStatus::FAULT_NONE:
    case MissionStatus::FAULT_ODOM_TIMEOUT:
    case MissionStatus::FAULT_CLOUD_TIMEOUT:
    case MissionStatus::FAULT_TOWER_FAILED:
    case MissionStatus::FAULT_HUB_FAILED:
    case MissionStatus::FAULT_BLADE_FAILED:
    case MissionStatus::FAULT_CONTROL_FAILED:
      return true;
    default:
      return false;
  }
}

std::string requestedPath(const MissionStatus& message) {
  if (message.mission_state != MissionStatus::MISSION_BLADE_INSPECTION) {
    return std::string();
  }
  if (message.blade_state == MissionStatus::BLADE_RETURN) {
    return "return_to_hub_front";
  }
  if (message.blade_state != MissionStatus::BLADE_EXECUTE_PATH) {
    return std::string();
  }
  switch (message.blade_segment) {
    case MissionStatus::BLADE_SEGMENT_APPROACH: return "approach_blade";
    case MissionStatus::BLADE_SEGMENT_YELLOW: return "yellow";
    case MissionStatus::BLADE_SEGMENT_YELLOW_TO_RED:
      return "transition_yellow_to_red";
    case MissionStatus::BLADE_SEGMENT_RED: return "red";
    case MissionStatus::BLADE_SEGMENT_RED_TO_PURPLE:
      return "transition_red_to_purple";
    case MissionStatus::BLADE_SEGMENT_PURPLE: return "purple";
    case MissionStatus::BLADE_SEGMENT_PURPLE_TO_BLUE:
      return "transition_purple_to_blue";
    case MissionStatus::BLADE_SEGMENT_BLUE: return "blue";
    default: return std::string();
  }
}

fans_move::InspectionPoint pointMessage(
    const PointIdentity& identity, const Eigen::Vector3d& flight,
    const Eigen::Vector3d& observation, const std::string& frame,
    const ros::Time& event_time) {
  fans_move::InspectionPoint message;
  message.header.frame_id = frame;
  message.header.stamp = event_time;
  message.path_id = identity.path_id;
  message.face_id = identity.face_id;
  message.point_index = static_cast<std::uint32_t>(identity.point_index);
  message.progress_s = identity.progress_s;
  message.flight_point = toRosPoint(flight);
  message.observation_point = toRosPoint(observation);
  message.control_point = message.observation_point;
  return message;
}

}  // namespace

bool toExecutionAuthority(
    const MissionStatus& message, MissionAuthorityConversion* conversion,
    std::string* error) {
  if (conversion == nullptr) {
    setError("null authority conversion output", error);
    return false;
  }
  if (message.epoch == 0U || message.state_entered_at.isZero()) {
    setError("mission authority epoch/time is invalid", error);
    return false;
  }
  if (message.current_blade_id < 1 || message.current_blade_id > 3) {
    setError("mission current_blade_id is invalid", error);
    return false;
  }

  MissionAuthorityConversion result;
  if (!compatibilityState(message.compatibility_state,
                          &result.compatibility_state) ||
      !missionState(message.mission_state,
                    &result.authority.mission_state) ||
      !bladeState(message.blade_state, &result.authority.blade_state) ||
      !bladeSegment(message.blade_segment,
                    &result.authority.blade_segment) ||
      !knownFault(message.fault_reason)) {
    setError("mission authority contains an unknown wire value", error);
    return false;
  }

  result.authority.epoch = message.epoch;
  result.authority.state_entered_at = message.state_entered_at.toSec();
  result.authority.current_blade_id = message.current_blade_id;
  result.authority.requested_path_id = requestedPath(message);
  result.authority.valid = true;
  result.authority.fault =
      message.fault_reason != MissionStatus::FAULT_NONE ||
      message.mission_state == MissionStatus::MISSION_ERROR ||
      message.blade_state == MissionStatus::BLADE_FAILED;
  *conversion = result;
  setError(std::string(), error);
  return true;
}

bool toInspectionPathSnapshot(
    const fans_move::InspectionPathArray& message,
    const std::string& requested_path_id,
    InspectionPathSnapshot* snapshot, std::string* error) {
  if (snapshot == nullptr || requested_path_id.empty()) {
    setError("path conversion has no requested path/output", error);
    return false;
  }
  if (message.header.frame_id.empty() || message.header.stamp.isZero()) {
    setError("path array header is invalid", error);
    return false;
  }

  const fans_move::InspectionPath* selected = nullptr;
  for (const auto& path : message.paths) {
    if (path.path_id != requested_path_id) continue;
    if (selected != nullptr) {
      setError("path array contains duplicate requested paths", error);
      return false;
    }
    selected = &path;
  }
  if (selected == nullptr) {
    setError("path array does not contain the requested path", error);
    return false;
  }
  if (selected->header.frame_id.empty() || selected->header.stamp.isZero() ||
      selected->header.frame_id != message.header.frame_id ||
      selected->path_id.empty() || selected->face_id.empty()) {
    setError("requested path metadata/header is invalid", error);
    return false;
  }

  InspectionPathSnapshot result;
  result.frame = selected->header.frame_id;
  result.path_id = selected->path_id;
  result.face_id = selected->face_id;
  result.finalized = selected->finalized;
  result.stamp = selected->header.stamp.toSec();
  result.points.reserve(selected->points.size());
  for (const auto& point : selected->points) {
    if (point.header.frame_id.empty() || point.header.stamp.isZero() ||
        point.header.frame_id != result.frame ||
        point.path_id != result.path_id || point.face_id != result.face_id ||
        point.point_index >
            static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max()) ||
        !std::isfinite(point.progress_s) || !finitePoint(point.flight_point) ||
        !finitePoint(point.observation_point)) {
      setError("requested path contains an invalid point", error);
      return false;
    }
    ExecutionPathPoint converted;
    converted.frame = result.frame;
    converted.path_id = point.path_id;
    converted.face_id = point.face_id;
    converted.point_index = static_cast<std::int32_t>(point.point_index);
    converted.progress_s = point.progress_s;
    converted.flight_point = toEigen(point.flight_point);
    converted.observation_point = toEigen(point.observation_point);
    result.points.push_back(converted);
  }
  *snapshot = result;
  setError(std::string(), error);
  return true;
}

bool toVehicleStateSnapshot(const nav_msgs::Odometry& message,
                            VehicleStateSnapshot* snapshot,
                            std::string* error) {
  if (snapshot == nullptr || message.header.frame_id.empty() ||
      message.header.stamp.isZero()) {
    setError("odometry header/output is invalid", error);
    return false;
  }
  const auto& position = message.pose.pose.position;
  const auto& velocity = message.twist.twist.linear;
  const auto& orientation = message.pose.pose.orientation;
  if (!finitePoint(position) || !std::isfinite(velocity.x) ||
      !std::isfinite(velocity.y) || !std::isfinite(velocity.z) ||
      !std::isfinite(orientation.x) || !std::isfinite(orientation.y) ||
      !std::isfinite(orientation.z) || !std::isfinite(orientation.w)) {
    setError("odometry contains non-finite values", error);
    return false;
  }
  const double norm_squared = orientation.x * orientation.x +
      orientation.y * orientation.y + orientation.z * orientation.z +
      orientation.w * orientation.w;
  if (!std::isfinite(norm_squared) || norm_squared < 1.0e-12) {
    setError("odometry orientation is invalid", error);
    return false;
  }
  const double inverse_norm = 1.0 / std::sqrt(norm_squared);
  const double x = orientation.x * inverse_norm;
  const double y = orientation.y * inverse_norm;
  const double z = orientation.z * inverse_norm;
  const double w = orientation.w * inverse_norm;

  VehicleStateSnapshot result;
  result.frame = message.header.frame_id;
  result.position = toEigen(position);
  result.velocity = Eigen::Vector3d(velocity.x, velocity.y, velocity.z);
  result.yaw = std::atan2(2.0 * (w * z + x * y),
                          1.0 - 2.0 * (y * y + z * z));
  result.stamp = message.header.stamp.toSec();
  result.valid = true;
  *snapshot = result;
  setError(std::string(), error);
  return true;
}

fans_move::InspectionPoint toActivePointMessage(
    const ActivePointFeedback& feedback, const std::string& frame,
    const ros::Time& event_time) {
  return pointMessage(feedback.logical, feedback.flight_point,
                      feedback.observation_point, frame, event_time);
}

wtb_interfaces::ActivePointPair toActivePointPairMessage(
    const ActiveTarget& target, const std::string& frame,
    const ros::Time& event_time) {
  wtb_interfaces::ActivePointPair message;
  message.header.frame_id = frame;
  message.header.stamp = event_time;
  message.flight_point = toRosPoint(target.command_flight_point);
  message.observation_point = toRosPoint(target.command_observation_point);
  return message;
}

bool toExecutedPointMessage(const ExecutedPointFeedback& feedback,
                            const InspectionPathSnapshot& path,
                            const ros::Time& event_time,
                            fans_move::InspectionPoint* message,
                            std::string* error) {
  if (message == nullptr || event_time.isZero()) {
    setError("executed message output/time is invalid", error);
    return false;
  }
  for (const auto& point : path.points) {
    if (point.path_id == feedback.logical.path_id &&
        point.face_id == feedback.logical.face_id &&
        point.point_index == feedback.logical.point_index &&
        std::abs(point.progress_s - feedback.logical.progress_s) <= 1.0e-9) {
      *message = pointMessage(feedback.logical, point.flight_point,
                              point.observation_point, path.frame, event_time);
      setError(std::string(), error);
      return true;
    }
  }
  setError("executed logical point is absent from accepted path", error);
  return false;
}

std_msgs::Header toStageCompleteMessage(
    const SegmentComplete& completion,
    const std::string& compatibility_state,
    const ros::Time& event_time) {
  std_msgs::Header message;
  message.seq = static_cast<std::uint32_t>(completion.blade_id);
  message.frame_id = compatibility_state;
  message.stamp = event_time;
  return message;
}

std_msgs::Float32 toActiveSpeedMessage(
    const ActivePointFeedback& feedback, const double inspection_speed,
    const double transition_speed) {
  std_msgs::Float32 message;
  message.data = static_cast<float>(
      feedback.logical.face_id == "transition" ? transition_speed
                                                : inspection_speed);
  return message;
}

}  // namespace wtb_planning
