#include <wtb_planning/blade_path_planner.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <wtb_interfaces/BladeBBox.h>
#include <geometry_msgs/PointStamped.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <wtb_perception/blade/blade_geometry_ros.hpp>
#include <wtb_interfaces/InspectionPath.h>
#include <wtb_interfaces/InspectionPathArray.h>
#include <wtb_interfaces/InspectionPoint.h>

#include "wtb_planning/blade_executor_ros.hpp"

namespace wtb_planning {
namespace {

constexpr double kPi = 3.14159265358979323846;

const std::array<const char*, 9> kPathOrder = {{
    "approach_blade", "yellow", "transition_yellow_to_red", "red",
    "transition_red_to_purple", "purple", "transition_purple_to_blue",
    "blue", "return_to_hub_front"}};

const std::map<std::string, std::string> kFsmPaths = {
    {"BLADE_APPROACH", "approach_blade"},
    {"BLADE_YELLOW", "yellow"},
    {"BLADE_YELLOW_TO_RED", "transition_yellow_to_red"},
    {"BLADE_RED", "red"},
    {"BLADE_RED_TO_PURPLE", "transition_red_to_purple"},
    {"BLADE_PURPLE", "purple"},
    {"BLADE_PURPLE_TO_BLUE", "transition_purple_to_blue"},
    {"BLADE_BLUE", "blue"},
    {"BLADE_RETURN", "return_to_hub_front"}};

bool knownPath(const std::string& path_id) {
  return path_id.empty() ||
      std::find(kPathOrder.begin(), kPathOrder.end(), path_id) !=
          kPathOrder.end();
}

std::string requestedForState(const std::string& state) {
  const auto found = kFsmPaths.find(state);
  return found == kFsmPaths.end() ? std::string() : found->second;
}

std::string trim(const std::string& value) {
  const std::size_t first = value.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) return std::string();
  const std::size_t last = value.find_last_not_of(" \t\r\n");
  return value.substr(first, last - first + 1U);
}

geometry_msgs::Point toRosPoint(const Eigen::Vector3d& value) {
  geometry_msgs::Point result;
  result.x = value.x();
  result.y = value.y();
  result.z = value.z();
  return result;
}

double clamp(double value, double minimum, double maximum) {
  return std::max(minimum, std::min(maximum, value));
}

bool normalized(const geometry_msgs::Vector3& source, Eigen::Vector3d* value) {
  *value = Eigen::Vector3d(source.x, source.y, source.z);
  const double norm = value->norm();
  if (!value->array().isFinite().all() || norm < 1.0e-8) return false;
  *value /= norm;
  return true;
}

std::string alignmentStatus(const std::string& status) {
  const std::size_t separator = status.find('|');
  return separator == std::string::npos ? std::string()
                                        : status.substr(separator + 1U);
}

const sensor_msgs::PointField* fieldNamed(
    const sensor_msgs::PointCloud2& cloud, const std::string& name) {
  for (const auto& field : cloud.fields) {
    if (field.name == name) return &field;
  }
  return nullptr;
}

bool readScalar(const std::uint8_t* point,
                const sensor_msgs::PointField& field, double* value) {
  if (field.datatype == sensor_msgs::PointField::FLOAT32) {
    float source = 0.0F;
    std::memcpy(&source, point + field.offset, sizeof(source));
    *value = static_cast<double>(source);
    return true;
  }
  if (field.datatype == sensor_msgs::PointField::FLOAT64) {
    std::memcpy(value, point + field.offset, sizeof(*value));
    return true;
  }
  return false;
}

std_msgs::ColorRGBA markerColor(const std::string& path_id, double alpha) {
  std_msgs::ColorRGBA color;
  color.a = alpha;
  if (path_id == "yellow") {
    color.r = 1.0F;
    color.g = 0.9F;
  } else if (path_id == "red") {
    color.r = 1.0F;
  } else if (path_id == "purple") {
    color.r = 0.7F;
    color.g = 0.1F;
    color.b = 1.0F;
  } else if (path_id == "blue") {
    color.b = 1.0F;
    color.g = 0.3F;
  } else {
    color.r = 1.0F;
    color.g = 0.55F;
  }
  return color;
}

}  // namespace

class BladePathPlannerNode {
 public:
  BladePathPlannerNode() : node_(), private_node_("~") {
    loadParameters();
    planner_.reset(new BladePathPlanner(planner_config_));
    active_context_since_ = ros::Time::now();

    paths_publisher_ = node_.advertise<wtb_interfaces::InspectionPathArray>(
        paths_topic_, 1, true);
    markers_publisher_ = node_.advertise<visualization_msgs::MarkerArray>(
        markers_topic_, 1, true);
    approach_publisher_ = node_.advertise<geometry_msgs::PointStamped>(
        approach_topic_, 1, true);

    bbox_subscriber_ = node_.subscribe(
        bbox_topic_, 1, &BladePathPlannerNode::bboxCallback, this);
    cloud_subscriber_ = node_.subscribe(
        blade_points_topic_, 1, &BladePathPlannerNode::cloudCallback, this);
    request_subscriber_ = node_.subscribe(
        requested_path_topic_, 1, &BladePathPlannerNode::requestCallback, this);
    active_point_subscriber_ = node_.subscribe(
        active_point_topic_, 1, &BladePathPlannerNode::activePointCallback, this);
    executed_point_subscriber_ = node_.subscribe(
        executed_point_topic_, 1, &BladePathPlannerNode::executedPointCallback, this);
    transition_start_subscriber_ = node_.subscribe(
        transition_start_topic_, 1,
        &BladePathPlannerNode::transitionStartCallback, this);
    fsm_state_subscriber_ = node_.subscribe(
        fsm_state_topic_, 1, &BladePathPlannerNode::fsmStateCallback, this);
    current_blade_subscriber_ = node_.subscribe(
        current_blade_topic_, 1, &BladePathPlannerNode::currentBladeCallback,
        this);
    mission_subscriber_ = node_.subscribe(
        mission_status_topic_, 1, &BladePathPlannerNode::missionCallback, this);
    timer_ = node_.createTimer(ros::Duration(1.0 / publish_rate_),
                               &BladePathPlannerNode::timerCallback, this);
    ROS_INFO("[SNAKE_PATH_CXX] ready bbox=%s cloud=%s request=%s active=%s executed=%s output=%s",
             bbox_topic_.c_str(), blade_points_topic_.c_str(),
             requested_path_topic_.c_str(), active_point_topic_.c_str(),
             executed_point_topic_.c_str(), paths_topic_.c_str());
  }

 private:
  void loadParameters() {
    private_node_.param<std::string>("bbox_state_topic", bbox_topic_,
                                     "/blade_bbox/state");
    private_node_.param<std::string>("blade_points_topic", blade_points_topic_,
                                     "/blade_points");
    private_node_.param<std::string>("snake_paths_topic", paths_topic_,
                                     "/blade_inspection/paths");
    private_node_.param<std::string>("snake_markers_topic", markers_topic_,
                                     "/blade_inspection/path_markers");
    private_node_.param<std::string>("approach_point_topic", approach_topic_,
                                     "/blade2_approach_point");
    private_node_.param<std::string>("requested_path_topic",
                                     requested_path_topic_,
                                     "/blade_inspection/requested_path");
    private_node_.param<std::string>("active_point_topic", active_point_topic_,
                                     "/blade_inspection/active_point");
    private_node_.param<std::string>("executed_point_topic", executed_point_topic_,
                                     "/blade_inspection/executed_point");
    private_node_.param<std::string>("transition_start_topic",
                                     transition_start_topic_,
                                     "/blade_inspection/transition_start");
    private_node_.param<std::string>("fsm_state_topic", fsm_state_topic_,
                                     "/wtb/climb/fsm_state");
    private_node_.param<std::string>("current_blade_topic",
                                     current_blade_topic_,
                                     "/wtb/blade_inspection/current_blade_id");
    private_node_.param<std::string>("mission_status_topic",
                                     mission_status_topic_,
                                     "/wtb/mission/status");

    private_node_.param("path_point_spacing", planner_config_.path_spacing,
                        0.50);
    planner_config_.path_spacing =
        std::max(0.05, planner_config_.path_spacing);
    private_node_.param("transition_point_spacing",
                        planner_config_.transition_spacing, 0.30);
    planner_config_.transition_spacing =
        std::max(0.05, planner_config_.transition_spacing);
    private_node_.param("transition_safety_offset",
                        planner_config_.transition_safety, 0.50);
    planner_config_.transition_safety =
        std::max(0.05, planner_config_.transition_safety);
    private_node_.param("min_view_distance",
                        planner_config_.min_view_distance, 1.0);
    planner_config_.min_view_distance =
        std::max(0.05, planner_config_.min_view_distance);
    private_node_.param("min_blade_clearance",
                        planner_config_.min_blade_clearance, 0.50);
    planner_config_.min_blade_clearance =
        std::max(0.0, planner_config_.min_blade_clearance);
    private_node_.param("span_window", planner_config_.span_window, 0.50);
    planner_config_.span_window =
        std::max(0.05, planner_config_.span_window);

    int integer_value = 3;
    private_node_.param("min_section_points", integer_value, 3);
    planner_config_.min_section_points =
        static_cast<std::size_t>(std::max(3, integer_value));
    integer_value = 8;
    private_node_.param("rolling_lookahead_points", integer_value, 8);
    planner_config_.rolling_lookahead_points =
        static_cast<std::size_t>(std::max(1, integer_value));
    private_node_.param("rolling_buffer_seconds",
                        planner_config_.rolling_buffer_seconds, 3.0);
    planner_config_.rolling_buffer_seconds =
        std::max(0.5, planner_config_.rolling_buffer_seconds);
    private_node_.param("rolling_inspection_speed",
                        planner_config_.rolling_inspection_speed, 2.0);
    planner_config_.rolling_inspection_speed =
        std::max(0.05, planner_config_.rolling_inspection_speed);
    private_node_.param("rolling_transition_speed",
                        planner_config_.rolling_transition_speed, 2.0);
    planner_config_.rolling_transition_speed =
        std::max(0.05, planner_config_.rolling_transition_speed);
    private_node_.param("rolling_inspection_command_lookahead",
                        planner_config_.rolling_inspection_command_lookahead,
                        1.0);
    planner_config_.rolling_inspection_command_lookahead = std::max(
        0.0, planner_config_.rolling_inspection_command_lookahead);
    private_node_.param("rolling_transition_command_lookahead",
                        planner_config_.rolling_transition_command_lookahead,
                        0.8);
    planner_config_.rolling_transition_command_lookahead = std::max(
        0.0, planner_config_.rolling_transition_command_lookahead);
    integer_value = 6;
    private_node_.param("rolling_min_section_points", integer_value, 6);
    planner_config_.rolling_min_section_points = static_cast<std::size_t>(
        std::max(static_cast<int>(planner_config_.min_section_points),
                 integer_value));
    private_node_.param("surface_band_fraction",
                        planner_config_.surface_band_fraction, 0.15);
    planner_config_.surface_band_fraction =
        clamp(planner_config_.surface_band_fraction, 0.05, 0.35);
    double axis_change_limit_deg = 10.0;
    private_node_.param("axis_change_limit_deg", axis_change_limit_deg, 10.0);
    planner_config_.axis_change_limit_rad =
        std::max(1.0, axis_change_limit_deg) * kPi / 180.0;
    private_node_.param("tip_probe_distance",
                        planner_config_.tip_probe_distance, 0.80);
    planner_config_.tip_probe_distance =
        std::max(0.1, planner_config_.tip_probe_distance);

    private_node_.param("tip_probe_cloud_timeout", tip_probe_cloud_timeout_,
                        1.0);
    tip_probe_cloud_timeout_ = std::max(0.2, tip_probe_cloud_timeout_);
    private_node_.param("publish_rate", publish_rate_, 10.0);
    publish_rate_ = std::max(1.0, publish_rate_);
  }

  void resetCurrentBlade(const ros::Time& required_cloud_stamp) {
    planner_->reset();
    active_context_since_ = ros::Time::now();
    display_paths_.clear();
    blade_cloud_.clear();
    cloud_frame_.clear();
    cloud_stamp_ = ros::Time(0);
    required_cloud_stamp_ = required_cloud_stamp;
    has_last_signature_ = false;
  }

  void setRequestedPath(const std::string& requested) {
    if (!knownPath(requested)) {
      ROS_WARN("[SNAKE_PATH_CXX] ignore unknown requested path: %s",
               requested.c_str());
      return;
    }
    const std::string expected = requestedForState(master_state_);
    if (!master_state_.empty() && requested != expected) {
      ROS_WARN_THROTTLE(2.0,
          "[SNAKE_PATH_CXX] ignore request inconsistent with FSM: %s expected=%s state=%s",
          requested.empty() ? "NONE" : requested.c_str(),
          expected.empty() ? "NONE" : expected.c_str(), master_state_.c_str());
      return;
    }
    if (requested == requested_path_id_) return;
    const std::string previous = requested_path_id_;
    if (requested == "approach_blade" && previous.empty()) {
      resetCurrentBlade(has_bbox_ ? bbox_.header.stamp : ros::Time(0));
    }
    if (requested.empty()) has_transition_start_ = false;
    planner_->clearActivePoint();
    active_context_since_ = ros::Time::now();
    requested_path_id_ = requested;
    has_last_signature_ = false;
    ROS_INFO("[SNAKE_PATH_CXX] requested segment: %s",
             requested.empty() ? "NONE" : requested.c_str());
  }

  void requestCallback(const std_msgs::String::ConstPtr& message) {
    setRequestedPath(trim(message->data));
  }

  void fsmStateCallback(const std_msgs::String::ConstPtr& message) {
    const std::string state = trim(message->data);
    if (state == master_state_) return;
    master_state_ = state;
    planner_->clearActivePoint();
    active_context_since_ = ros::Time::now();
    setRequestedPath(requestedForState(master_state_));
  }

  void currentBladeCallback(const std_msgs::Int32::ConstPtr& message) {
    if (message->data < 1 || message->data > 3 ||
        message->data == master_blade_id_) {
      return;
    }
    master_blade_id_ = message->data;
    resetCurrentBlade(ros::Time::now());
    has_bbox_ = false;
    active_blade_id_ = message->data;
    requested_path_id_ = requestedForState(master_state_);
  }

  void missionCallback(const wtb_interfaces::MissionStatus::ConstPtr& message) {
    MissionAuthorityConversion conversion;
    std::string error;
    if (!toExecutionAuthority(*message, &conversion, &error)) {
      ROS_WARN_THROTTLE(2.0, "[SNAKE_PATH_CXX] mission authority rejected: %s",
                        error.c_str());
      return;
    }
    execution_authority_ = conversion.authority;
    have_execution_authority_ = execution_authority_.valid &&
        !execution_authority_.fault &&
        execution_authority_.mission_state == "BLADE_INSPECTION" &&
        !execution_authority_.requested_path_id.empty();
  }

  void transitionStartCallback(
      const geometry_msgs::PointStamped::ConstPtr& message) {
    const Eigen::Vector3d start(message->point.x, message->point.y,
                                message->point.z);
    if (!start.array().isFinite().all()) return;
    transition_start_ = start;
    has_transition_start_ = true;
  }

  void executedPointCallback(
      const wtb_interfaces::InspectionPoint::ConstPtr& message) {
    const std::string path_id = trim(message->path_id);
    if (!knownPath(path_id) || path_id.empty()) return;
    InspectionPathPoint point;
    point.path_id = path_id;
    point.point_index = static_cast<std::int32_t>(message->point_index);
    point.progress_s = message->progress_s;
    point.flight_point = Eigen::Vector3d(message->flight_point.x,
                                         message->flight_point.y,
                                         message->flight_point.z);
    point.observation_point = Eigen::Vector3d(message->observation_point.x,
                                              message->observation_point.y,
                                              message->observation_point.z);
    planner_->updateExecutedPoint(point);
  }

  void activePointCallback(
      const wtb_interfaces::InspectionPoint::ConstPtr& message) {
    const std::string path_id = trim(message->path_id);
    if (path_id.empty() || path_id != requested_path_id_ || !has_bbox_ ||
        message->header.stamp.isZero() ||
        message->header.stamp < active_context_since_ ||
        message->header.frame_id.empty() ||
        message->header.frame_id != bbox_.header.frame_id ||
        message->point_index >
            static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max())) {
      return;
    }
    planner_->updateActivePoint(
        path_id, static_cast<std::int32_t>(message->point_index));
  }

  void bboxCallback(const wtb_interfaces::BladeBBox::ConstPtr& message) {
    if (!message->valid) return;
    const int blade_id = message->blade_id;
    if (master_blade_id_ != 0 && blade_id != master_blade_id_) return;
    if (active_blade_id_ != 0 && blade_id != active_blade_id_) {
      resetCurrentBlade(message->header.stamp);
    } else if (has_bbox_) {
      const std::string new_alignment = alignmentStatus(message->status);
      const std::string old_alignment = alignmentStatus(bbox_.status);
      const bool alignment_update =
          new_alignment.find("YELLOW_ALIGNED_") == 0U &&
          new_alignment != old_alignment;
      Eigen::Vector3d old_span;
      Eigen::Vector3d new_span;
      if ((message->frozen || alignment_update) &&
          normalized(bbox_.e_long, &old_span) &&
          normalized(message->e_long, &new_span)) {
        const double angle_deg = std::acos(clamp(
            std::abs(old_span.dot(new_span)), -1.0, 1.0)) * 180.0 / kPi;
        if (alignment_update || angle_deg >= 0.25) {
          const auto geometry = wtb_perception::bladeBBoxToGeometry(*message);
          planner_->acceptGeometryRealignment(geometry);
          static const std::array<const char*, 7> downstream = {{
              "transition_yellow_to_red", "red", "transition_red_to_purple",
              "purple", "transition_purple_to_blue", "blue",
              "return_to_hub_front"}};
          for (const char* path_id : downstream) display_paths_.erase(path_id);
          has_last_signature_ = false;
          pending_geometry_realignment_ = true;
          ROS_WARN("[SNAKE_PATH_CXX] accept yellow geometry realignment: %.2fdeg",
                   angle_deg);
        }
      }
    }
    active_blade_id_ = blade_id;
    bbox_ = *message;
    has_bbox_ = true;
  }

  void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    if (!required_cloud_stamp_.isZero() &&
        message->header.stamp < required_cloud_stamp_) {
      ROS_INFO_THROTTLE(1.0,
                        "[SNAKE_PATH_CXX] discard late cloud from prior blade");
      return;
    }
    if (message->is_bigendian) {
      ROS_WARN_THROTTLE(2.0,
                        "[SNAKE_PATH_CXX] big-endian PointCloud2 unsupported");
      return;
    }
    const auto* x_field = fieldNamed(*message, "x");
    const auto* y_field = fieldNamed(*message, "y");
    const auto* z_field = fieldNamed(*message, "z");
    if (x_field == nullptr || y_field == nullptr || z_field == nullptr) {
      ROS_WARN_THROTTLE(2.0, "[SNAKE_PATH_CXX] PointCloud2 has no XYZ fields");
      return;
    }
    BladeCloud cloud;
    cloud.reserve(static_cast<std::size_t>(message->width) * message->height);
    for (std::uint32_t row = 0U; row < message->height; ++row) {
      const std::uint8_t* row_data =
          message->data.data() + static_cast<std::size_t>(row) * message->row_step;
      for (std::uint32_t column = 0U; column < message->width; ++column) {
        const std::uint8_t* point =
            row_data + static_cast<std::size_t>(column) * message->point_step;
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        if (!readScalar(point, *x_field, &x) ||
            !readScalar(point, *y_field, &y) ||
            !readScalar(point, *z_field, &z)) {
          ROS_WARN_THROTTLE(2.0,
              "[SNAKE_PATH_CXX] XYZ fields must be float32 or float64");
          return;
        }
        if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
          cloud.emplace_back(x, y, z);
        }
      }
    }
    if (cloud.empty()) return;
    blade_cloud_ = std::move(cloud);
    cloud_frame_ = message->header.frame_id;
    cloud_stamp_ = message->header.stamp;
    required_cloud_stamp_ = ros::Time(0);
  }

  wtb_interfaces::InspectionPath toRosPath(const InspectionPath& source) const {
    wtb_interfaces::InspectionPath message;
    message.header = bbox_.header;
    message.path_id = source.path_id;
    message.face_id = source.face_id;
    message.direction = source.direction;
    message.finalized = source.finalized;
    message.points.reserve(source.points.size());
    for (const auto& source_point : source.points) {
      wtb_interfaces::InspectionPoint point;
      point.header = message.header;
      point.path_id = source_point.path_id;
      point.face_id = source.face_id;
      point.point_index = static_cast<std::uint32_t>(source_point.point_index);
      point.flight_point = toRosPoint(source_point.flight_point);
      point.observation_point = toRosPoint(source_point.observation_point);
      point.control_point = point.observation_point;
      point.progress_s = source_point.progress_s;
      message.points.push_back(point);
    }
    return message;
  }

  std::vector<long long> currentSignature(const InspectionPath& path) const {
    const std::array<double, 8> values = {{
        bbox_.s_min, bbox_.s_max, bbox_.flight_width_min,
        bbox_.flight_width_max, bbox_.flight_thickness_min,
        bbox_.flight_thickness_max, bbox_.stable ? 1.0 : 0.0,
        static_cast<double>(path.points.size())}};
    std::vector<long long> signature;
    signature.reserve(values.size());
    for (double value : values) {
      signature.push_back(static_cast<long long>(std::llround(value * 1.0e4)));
    }
    return signature;
  }

  void publishMarkers() {
    visualization_msgs::MarkerArray array;
    int marker_id = 0;
    for (const auto& item : display_paths_) {
      visualization_msgs::Marker flight;
      flight.header = bbox_.header;
      flight.ns = "blade_path_flight";
      flight.id = marker_id++;
      flight.type = visualization_msgs::Marker::LINE_STRIP;
      flight.action = visualization_msgs::Marker::ADD;
      flight.pose.orientation.w = 1.0;
      flight.scale.x = 0.10;
      flight.color = markerColor(item.first, 1.0);
      visualization_msgs::Marker observation = flight;
      observation.ns = "blade_path_observation";
      observation.id = marker_id++;
      observation.type = visualization_msgs::Marker::POINTS;
      observation.scale.x = 0.16;
      observation.scale.y = 0.16;
      visualization_msgs::Marker links = flight;
      links.ns = "blade_path_view";
      links.id = marker_id++;
      links.type = visualization_msgs::Marker::LINE_LIST;
      links.scale.x = 0.035;
      links.color.a = 0.35F;
      for (const auto& point : item.second.points) {
        flight.points.push_back(toRosPoint(point.flight_point));
        observation.points.push_back(toRosPoint(point.observation_point));
        links.points.push_back(toRosPoint(point.flight_point));
        links.points.push_back(toRosPoint(point.observation_point));
      }
      array.markers.push_back(flight);
      array.markers.push_back(observation);
      array.markers.push_back(links);
    }
    markers_publisher_.publish(array);
  }

  void timerCallback(const ros::TimerEvent&) {
    if (!have_execution_authority_ || !has_bbox_ || requested_path_id_.empty() ||
        execution_authority_.requested_path_id != requested_path_id_ ||
        execution_authority_.current_blade_id != active_blade_id_ ||
        blade_cloud_.size() < planner_config_.min_section_points) {
      return;
    }
    if (!cloud_frame_.empty() && !bbox_.header.frame_id.empty() &&
        cloud_frame_ != bbox_.header.frame_id) {
      ROS_WARN_THROTTLE(2.0,
          "[SNAKE_PATH_CXX] blade_points frame differs from bbox frame");
      return;
    }
    PathRequest request;
    request.path_id = requested_path_id_;
    request.has_transition_start = has_transition_start_;
    request.transition_start = transition_start_;
    request.cloud_fresh = !cloud_stamp_.isZero() &&
        (ros::Time::now() - cloud_stamp_).toSec() <= tip_probe_cloud_timeout_;
    const auto geometry = wtb_perception::bladeBBoxToGeometry(bbox_);
    const PlanningResult result = planner_->plan(geometry, blade_cloud_, request);
    if (!result.valid) {
      ROS_WARN_THROTTLE(2.0, "[SNAKE_PATH_CXX] %s", result.reason.c_str());
      return;
    }
    if (!planner_->releasePathSnapshot(result.path)) {
      ROS_ERROR_THROTTLE(1.0,
          "[SNAKE_PATH_CXX] refuse to publish rewritten released point");
      return;
    }
    display_paths_[result.path.path_id] = result.path;
    ++path_version_;
    ++snapshot_seq_;
    wtb_interfaces::InspectionPathArray message;
    message.header = bbox_.header;
    message.execution_epoch = execution_authority_.epoch;
    message.blade_id = execution_authority_.current_blade_id;
    message.path_version = path_version_;
    message.snapshot_seq = snapshot_seq_;
    message.geometry_realigned = pending_geometry_realignment_;
    message.bbox_stable = bbox_.stable;
    message.paths.push_back(toRosPath(result.path));
    paths_publisher_.publish(message);
    pending_geometry_realignment_ = false;
    if (result.path.path_id == "yellow" && !result.path.points.empty()) {
      geometry_msgs::PointStamped approach;
      approach.header = bbox_.header;
      approach.point = toRosPoint(result.path.points.front().flight_point);
      approach_publisher_.publish(approach);
    }
    publishMarkers();
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  ros::Publisher paths_publisher_;
  ros::Publisher markers_publisher_;
  ros::Publisher approach_publisher_;
  ros::Subscriber bbox_subscriber_;
  ros::Subscriber cloud_subscriber_;
  ros::Subscriber request_subscriber_;
  ros::Subscriber active_point_subscriber_;
  ros::Subscriber executed_point_subscriber_;
  ros::Subscriber transition_start_subscriber_;
  ros::Subscriber fsm_state_subscriber_;
  ros::Subscriber current_blade_subscriber_;
  ros::Subscriber mission_subscriber_;
  ros::Timer timer_;

  BladePathPlannerConfig planner_config_;
  std::unique_ptr<BladePathPlanner> planner_;
  wtb_interfaces::BladeBBox bbox_;
  bool has_bbox_ = false;
  BladeCloud blade_cloud_;
  std::string cloud_frame_;
  ros::Time cloud_stamp_;
  ros::Time required_cloud_stamp_;
  ros::Time active_context_since_;
  Eigen::Vector3d transition_start_ = Eigen::Vector3d::Zero();
  bool has_transition_start_ = false;
  std::string requested_path_id_;
  std::string master_state_;
  int master_blade_id_ = 0;
  int active_blade_id_ = 0;
  std::map<std::string, InspectionPath> display_paths_;
  ExecutionAuthority execution_authority_;
  bool have_execution_authority_ = false;
  std::uint64_t path_version_ = 0U;
  std::uint64_t snapshot_seq_ = 0U;
  bool pending_geometry_realignment_ = false;
  bool has_last_signature_ = false;
  std::string signature_path_id_;
  std::vector<long long> last_signature_;
  double tip_probe_cloud_timeout_ = 1.0;
  double publish_rate_ = 10.0;

  std::string bbox_topic_;
  std::string blade_points_topic_;
  std::string paths_topic_;
  std::string markers_topic_;
  std::string approach_topic_;
  std::string requested_path_topic_;
  std::string active_point_topic_;
  std::string executed_point_topic_;
  std::string transition_start_topic_;
  std::string fsm_state_topic_;
  std::string current_blade_topic_;
  std::string mission_status_topic_;
};

}  // namespace wtb_planning

int main(int argc, char** argv) {
  ros::init(argc, argv, "blade_path_planner_node");
  wtb_planning::BladePathPlannerNode node;
  ros::spin();
  return 0;
}
