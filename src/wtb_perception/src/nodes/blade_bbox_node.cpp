#include <wtb_perception/blade/blade_bbox_tracker.hpp>
#include <wtb_perception/blade/blade_geometry_ros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <wtb_interfaces/InspectionPoint.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <std_srvs/SetBool.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

namespace wtb_perception {
namespace {

constexpr int kBladeCount = 3;
constexpr double kEpsilon = 1.0e-8;
constexpr double kPi = 3.14159265358979323846;

bool unit(const Eigen::Vector3d& value, Eigen::Vector3d* result) {
  const double norm = value.norm();
  if (!value.allFinite() || !std::isfinite(norm) || norm < kEpsilon) {
    return false;
  }
  *result = value / norm;
  return true;
}

std::string normalizedFrame(std::string frame) {
  while (!frame.empty() && frame.front() == '/') {
    frame.erase(frame.begin());
  }
  return frame;
}

double circularError(double first, double second) {
  double error = std::fmod(first - second + 180.0, 360.0);
  if (error < 0.0) {
    error += 360.0;
  }
  return std::abs(error - 180.0);
}

template <typename T>
T byteSwapped(T value) {
  T result;
  const auto* source = reinterpret_cast<const std::uint8_t*>(&value);
  auto* target = reinterpret_cast<std::uint8_t*>(&result);
  std::reverse_copy(source, source + sizeof(T), target);
  return result;
}

bool findField(const sensor_msgs::PointCloud2& cloud, const std::string& name,
               sensor_msgs::PointField* result) {
  for (const sensor_msgs::PointField& field : cloud.fields) {
    if (field.name == name) {
      *result = field;
      return true;
    }
  }
  return false;
}

bool readCoordinate(const sensor_msgs::PointCloud2& cloud,
                    const sensor_msgs::PointField& field,
                    std::size_t point_offset, double* value) {
  const std::size_t offset = point_offset + field.offset;
  if (field.count == 0U || offset >= cloud.data.size()) {
    return false;
  }
  if (field.datatype == sensor_msgs::PointField::FLOAT32 &&
      offset + sizeof(float) <= cloud.data.size()) {
    float scalar;
    std::memcpy(&scalar, cloud.data.data() + offset, sizeof(scalar));
    if (cloud.is_bigendian) {
      scalar = byteSwapped(scalar);
    }
    *value = scalar;
    return true;
  }
  if (field.datatype == sensor_msgs::PointField::FLOAT64 &&
      offset + sizeof(double) <= cloud.data.size()) {
    double scalar;
    std::memcpy(&scalar, cloud.data.data() + offset, sizeof(scalar));
    if (cloud.is_bigendian) {
      scalar = byteSwapped(scalar);
    }
    *value = scalar;
    return true;
  }
  return false;
}

bool decodeCloud(const sensor_msgs::PointCloud2& cloud,
                 BladePointCloud* points) {
  sensor_msgs::PointField x_field;
  sensor_msgs::PointField y_field;
  sensor_msgs::PointField z_field;
  if (!findField(cloud, "x", &x_field) ||
      !findField(cloud, "y", &y_field) ||
      !findField(cloud, "z", &z_field) || cloud.point_step == 0U) {
    return false;
  }
  points->clear();
  points->reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
  for (std::uint32_t row = 0U; row < cloud.height; ++row) {
    for (std::uint32_t column = 0U; column < cloud.width; ++column) {
      const std::size_t offset = static_cast<std::size_t>(row) * cloud.row_step +
                                 static_cast<std::size_t>(column) * cloud.point_step;
      double x = 0.0;
      double y = 0.0;
      double z = 0.0;
      if (offset + cloud.point_step > cloud.data.size() ||
          !readCoordinate(cloud, x_field, offset, &x) ||
          !readCoordinate(cloud, y_field, offset, &y) ||
          !readCoordinate(cloud, z_field, offset, &z)) {
        return false;
      }
      const Eigen::Vector3d point(x, y, z);
      if (point.allFinite()) {
        points->push_back(point);
      }
    }
  }
  return true;
}

void appendFloat(float value, std::vector<std::uint8_t>* data) {
  const auto* bytes = reinterpret_cast<const std::uint8_t*>(&value);
  data->insert(data->end(), bytes, bytes + sizeof(value));
}

geometry_msgs::Point toPoint(const Eigen::Vector3d& value) {
  geometry_msgs::Point result;
  result.x = value.x();
  result.y = value.y();
  result.z = value.z();
  return result;
}

TimeStamp toTimeStamp(const ros::Time& value) {
  return TimeStamp{value.sec, value.nsec};
}

class BladeBBoxNode {
 public:
  BladeBBoxNode()
      : private_node_("~"),
        tracker_(loadTrackerConfig()),
        cloud_spinner_(1, &cloud_callback_queue_) {
    loadNodeConfig();
    cloud_node_.setCallbackQueue(&cloud_callback_queue_);

    bbox_marker_pub_ = node_.advertise<visualization_msgs::Marker>(
        bbox_topic_, 1);
    blade_points_pub_ = node_.advertise<sensor_msgs::PointCloud2>(
        blade_points_topic_, 1);
    paths_pub_ = node_.advertise<visualization_msgs::MarkerArray>(
        inspection_paths_topic_, 1);
    status_pub_ = node_.advertise<visualization_msgs::Marker>(
        status_marker_topic_, 1);
    selected_blade_pub_ = node_.advertise<std_msgs::Int32>(
        selected_blade_topic_, 1, true);
    bbox_state_pub_ = node_.advertise<wtb_interfaces::BladeBBox>(
        bbox_state_topic_, 1, true);

    hub_sub_ = node_.subscribe(hub_topic_, 1, &BladeBBoxNode::hubCallback, this);
    normal_sub_ = node_.subscribe(rotor_normal_topic_, 1,
                                  &BladeBBoxNode::normalCallback, this);
    direction_sub_ = node_.subscribe(blade_direction_topic_, 1,
                                     &BladeBBoxNode::directionCallback, this);
    blade_id_sub_ = node_.subscribe(blade_id_topic_, 1,
                                    &BladeBBoxNode::bladeIdCallback, this);
    front_blade_sub_ = node_.subscribe(front_blade_id_topic_, 1,
                                       &BladeBBoxNode::frontBladeCallback, this);
    rest_angle_sub_ = node_.subscribe(rest_angle_topic_, 1,
                                      &BladeBBoxNode::restAngleCallback, this);
    uav_sub_ = node_.subscribe(uav_pose_topic_, 1,
                               &BladeBBoxNode::uavCallback, this);
    hub_radius_sub_ = node_.subscribe(hub_circle_radius_topic_, 1,
                                      &BladeBBoxNode::hubRadiusCallback, this);
    fsm_sub_ = node_.subscribe(fsm_state_topic_, 1,
                               &BladeBBoxNode::fsmCallback, this);
    bri_sub_ = node_.subscribe(bri_points_topic_, 1,
                               &BladeBBoxNode::briCallback, this);
    tower_reference_sub_ = node_.subscribe(
        tower_reference_topic_, 1, &BladeBBoxNode::towerReferenceCallback, this);
    requested_path_sub_ = node_.subscribe(
        requested_path_topic_, 1, &BladeBBoxNode::requestedPathCallback, this);
    active_point_sub_ = node_.subscribe(
        active_point_topic_, 10, &BladeBBoxNode::activePointCallback, this);
    cloud_sub_ = cloud_node_.subscribe(cloud_topic_, 1,
                                       &BladeBBoxNode::cloudCallback, this,
                                       ros::TransportHints().tcpNoDelay());
    freeze_service_ = node_.advertiseService(
        bbox_freeze_service_, &BladeBBoxNode::freezeCallback, this);

    std_msgs::Int32 selected;
    selected.data = front_blade_id_;
    selected_blade_pub_.publish(selected);
    ROS_INFO("[BBOX_CXX] ready cloud=%s state=%s points=%s Blade%d",
             cloud_topic_.c_str(), bbox_state_topic_.c_str(),
             blade_points_topic_.c_str(), front_blade_id_);
    cloud_spinner_.start();
  }

 private:
  BladeBBoxTrackerConfig loadTrackerConfig() {
    BladeBBoxTrackerConfig config;
    int integer = 0;
    private_node_.param("front_blade_id", integer, 1);
    config.front_blade_id = std::max(1, std::min(kBladeCount, integer));
    private_node_.param<std::string>("static_frame_id", config.static_frame_id,
                                     "map");
    private_node_.param("root_s_min", config.root_s_min, 0.0);
    private_node_.param("root_s_max", config.root_s_max, 1.0);
    config.root_s_max = std::max(config.root_s_min + 0.05, config.root_s_max);
    private_node_.param("max_blade_span", config.max_blade_span, 65.0);
    config.max_blade_span = std::max(config.root_s_max, config.max_blade_span);
    private_node_.param("initial_min_points", integer, 3);
    config.initial_min_points = static_cast<std::size_t>(std::max(3, integer));
    private_node_.param("initial_accumulation_duration",
                        config.initial_accumulation_duration, 2.0);
    config.initial_accumulation_duration =
        std::max(0.0, config.initial_accumulation_duration);
    private_node_.param("initial_chord_half_width",
                        config.initial_chord_half_width, 4.0);
    config.initial_chord_half_width =
        std::max(0.1, config.initial_chord_half_width);
    private_node_.param("initial_normal_half_thickness",
                        config.initial_normal_half_thickness, 1.2);
    config.initial_normal_half_thickness =
        std::max(0.05, config.initial_normal_half_thickness);
    private_node_.param("chord_continuity_margin",
                        config.chord_continuity_margin, 0.60);
    private_node_.param("normal_continuity_margin",
                        config.normal_continuity_margin, 0.35);
    private_node_.param("continuity_backtrack", config.continuity_backtrack,
                        0.50);
    private_node_.param("max_continuity_gap", config.max_continuity_gap, 0.80);
    config.max_continuity_gap = std::max(0.05, config.max_continuity_gap);
    private_node_.param("min_extension", config.min_extension, 0.05);
    config.min_extension = std::max(0.001, config.min_extension);
    private_node_.param("finish_uav_lag", config.finish_uav_lag, 1.5);
    private_node_.param("no_new_point_frames", config.no_new_point_frames, 3);
    config.no_new_point_frames = std::max(1, config.no_new_point_frames);
    private_node_.param("max_span_growth_per_frame", config.max_span_growth,
                        2.0);
    config.max_span_growth = std::max(config.min_extension,
                                      config.max_span_growth);
    private_node_.param("s_max_smooth_window", integer, 2);
    config.s_max_smooth_window = static_cast<std::size_t>(std::max(1, integer));
    private_node_.param("bound_low_percentile", config.bound_low_percentile,
                        2.0);
    config.bound_low_percentile =
        std::max(0.0, std::min(20.0, config.bound_low_percentile));
    private_node_.param("bound_high_percentile", config.bound_high_percentile,
                        98.0);
    config.bound_high_percentile =
        std::max(80.0, std::min(100.0, config.bound_high_percentile));
    private_node_.param("bbox_chord_padding", config.bbox_chord_padding, 0.05);
    private_node_.param("bbox_normal_padding", config.bbox_normal_padding, 0.03);
    private_node_.param("min_bbox_cross_size", config.min_bbox_cross_size, 0.03);
    config.min_bbox_cross_size = std::max(0.001, config.min_bbox_cross_size);
    private_node_.param("accumulated_voxel_size",
                        config.accumulated_voxel_size, 0.05);
    config.accumulated_voxel_size = std::max(0.0,
                                              config.accumulated_voxel_size);
    private_node_.param("max_accumulated_points", integer, 80000);
    config.max_accumulated_points =
        static_cast<std::size_t>(std::max(1000, integer));
    private_node_.param("accumulate_after_finished",
                        config.accumulate_after_finished, true);
    private_node_.param("finished_accumulation_span_margin",
                        config.finished_accumulation_span_margin, 0.15);
    config.finished_accumulation_span_margin =
        std::max(0.0, config.finished_accumulation_span_margin);
    private_node_.param("inspection_bbox_width_multiplier",
                        config.inspection_bbox_width_multiplier, 10.0);
    config.inspection_bbox_width_multiplier =
        std::max(1.0, config.inspection_bbox_width_multiplier);
    private_node_.param("yellow_direction_correction_enabled",
                        config.yellow_direction_correction_enabled, true);
    private_node_.param("yellow_direction_min_points", integer, 6);
    config.yellow_direction_min_points =
        static_cast<std::size_t>(std::max(3, integer));
    private_node_.param("yellow_direction_early_min_points", integer, 10);
    config.yellow_direction_early_min_points =
        static_cast<std::size_t>(std::max(3, integer));
    private_node_.param("yellow_direction_min_length",
                        config.yellow_direction_min_length, 3.0);
    config.yellow_direction_min_length =
        std::max(0.5, config.yellow_direction_min_length);
    private_node_.param("yellow_direction_early_min_length",
                        config.yellow_direction_early_min_length, 5.0);
    config.yellow_direction_early_min_length =
        std::max(0.5, config.yellow_direction_early_min_length);
    private_node_.param("yellow_direction_progressive_max_step_deg",
                        config.yellow_direction_progressive_max_step_deg, 3.0);
    config.yellow_direction_progressive_max_step_deg =
        std::max(0.25, config.yellow_direction_progressive_max_step_deg);
    private_node_.param("yellow_direction_progressive_min_step_deg",
                        config.yellow_direction_progressive_min_step_deg, 0.20);
    config.yellow_direction_progressive_min_step_deg =
        std::max(0.0, config.yellow_direction_progressive_min_step_deg);
    private_node_.param("yellow_direction_min_angle_deg",
                        config.yellow_direction_min_angle_deg, 0.0);
    config.yellow_direction_min_angle_deg =
        std::max(0.0, config.yellow_direction_min_angle_deg);
    private_node_.param("yellow_direction_max_angle_deg",
                        config.yellow_direction_max_angle_deg, 35.0);
    config.yellow_direction_max_angle_deg = std::max(
        config.yellow_direction_min_angle_deg,
        std::min(89.0, config.yellow_direction_max_angle_deg));
    private_node_.param("yellow_direction_min_linearity",
                        config.yellow_direction_min_linearity, 4.0);
    config.yellow_direction_min_linearity =
        std::max(1.0, config.yellow_direction_min_linearity);
    tracker_config_ = config;
    return config;
  }

  void loadNodeConfig() {
    private_node_.param<std::string>("cloud_topic", cloud_topic_,
                                     "/wtb/cloud_without_tower");
    private_node_.param<std::string>("hub_topic", hub_topic_, "/hub_center");
    private_node_.param<std::string>("rotor_normal_topic", rotor_normal_topic_,
                                     "/wtb/blade_inspection/oriented_rotor_normal");
    private_node_.param<std::string>("blade_direction_topic",
                                     blade_direction_topic_, "/blade_direction");
    private_node_.param<std::string>("blade_id_topic", blade_id_topic_,
                                     "/blade_id");
    private_node_.param<std::string>("front_blade_id_topic",
                                     front_blade_id_topic_,
                                     "/wtb/blade_inspection/current_blade_id");
    private_node_.param<std::string>("rest_angle_topic", rest_angle_topic_,
                                     "/rest_angle");
    private_node_.param<std::string>("uav_pose_topic", uav_pose_topic_,
                                     "/wtb/odom");
    private_node_.param<std::string>("hub_circle_radius_topic",
                                     hub_circle_radius_topic_,
                                     "/hub_circle_radius");
    private_node_.param<std::string>("fsm_state_topic", fsm_state_topic_,
                                     "/wtb/climb/fsm_state");
    private_node_.param<std::string>("bri_points_topic", bri_points_topic_,
                                     "/bri_points");
    private_node_.param<std::string>("tower_reference_topic",
                                     tower_reference_topic_,
                                     "/wtb/tower_profile/axis_reference");
    private_node_.param<std::string>("bbox_topic", bbox_topic_, "/blade_bbox");
    private_node_.param<std::string>("blade_points_topic", blade_points_topic_,
                                     "/blade_points");
    private_node_.param<std::string>("inspection_paths_topic",
                                     inspection_paths_topic_,
                                     "/inspection_paths");
    private_node_.param<std::string>("status_marker_topic", status_marker_topic_,
                                     "/blade_bbox_status");
    private_node_.param<std::string>("selected_blade_topic",
                                     selected_blade_topic_,
                                     "/blade_bbox/selected_blade_id");
    private_node_.param<std::string>("bbox_state_topic", bbox_state_topic_,
                                     "/blade_bbox/state");
    private_node_.param<std::string>("requested_path_topic",
                                     requested_path_topic_,
                                     "/blade_inspection/requested_path");
    private_node_.param<std::string>("active_point_topic", active_point_topic_,
                                     "/blade_inspection/active_point");
    private_node_.param<std::string>("bbox_freeze_service",
                                     bbox_freeze_service_, "/blade_bbox/freeze");
    private_node_.param("strict_frame_match", strict_frame_match_, true);
    private_node_.param("auto_select_front_blade", auto_select_front_blade_,
                        false);
    private_node_.param("auto_select_max_angle_deg", auto_select_max_angle_deg_,
                        45.0);
    private_node_.param("auto_select_stable_frames", auto_select_stable_frames_,
                        2);
    private_node_.param("auto_select_min_radial_distance",
                        auto_select_min_radial_distance_, 0.50);
    private_node_.param("bbox_line_width", bbox_line_width_, 0.10);
    private_node_.param("path_line_width", path_line_width_, 0.16);
    private_node_.param("text_height", text_height_, 0.60);
    private_node_.param("marker_alpha", marker_alpha_, 1.0);
    private_node_.param("path_point_spacing", path_point_spacing_, 0.50);
    front_blade_id_ = tracker_config_.front_blade_id;
    geometry_frame_ = tracker_config_.static_frame_id;
    loadOptionalVector("static_hub_center", false, &hub_center_, &has_hub_);
    loadOptionalVector("static_rotor_normal", true, &rotor_normal_, &has_normal_);
    loadOptionalVector("static_blade_direction", true,
                       &static_direction_, &has_static_direction_);
    loadOptionalVector("static_uav_position", false, &uav_position_, &has_uav_);
    if (has_uav_) {
      uav_frame_ = tracker_config_.static_frame_id;
    }
  }

  void loadOptionalVector(const std::string& name, bool normalize,
                          Eigen::Vector3d* value, bool* present) {
    std::vector<double> raw;
    if (!private_node_.getParam(name, raw) || raw.size() != 3U) {
      *present = false;
      return;
    }
    const Eigen::Vector3d candidate(raw[0], raw[1], raw[2]);
    *present = candidate.allFinite() && (!normalize || unit(candidate, value));
    if (*present && !normalize) {
      *value = candidate;
    }
  }

  void hubCallback(const geometry_msgs::PointStampedConstPtr& message) {
    const Eigen::Vector3d value(message->point.x, message->point.y,
                                message->point.z);
    if (!value.allFinite()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    hub_center_ = value;
    has_hub_ = true;
    if (!message->header.frame_id.empty()) geometry_frame_ = message->header.frame_id;
  }

  void normalCallback(const geometry_msgs::Vector3StampedConstPtr& message) {
    Eigen::Vector3d value;
    if (!unit(Eigen::Vector3d(message->vector.x, message->vector.y,
                              message->vector.z), &value)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (has_normal_ && value.dot(rotor_normal_) < 0.0) value = -value;
    rotor_normal_ = value;
    has_normal_ = true;
    if (!message->header.frame_id.empty()) geometry_frame_ = message->header.frame_id;
  }

  void directionCallback(const geometry_msgs::PoseArrayConstPtr& message) {
    if (message->poses.size() != kBladeCount) return;
    std::array<Eigen::Vector3d, kBladeCount> values;
    for (int index = 0; index < kBladeCount; ++index) {
      if (!unit(Eigen::Vector3d(message->poses[index].position.x,
                                message->poses[index].position.y,
                                message->poses[index].position.z),
                &values[index])) return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    raw_directions_ = values;
    has_directions_ = true;
    if (!message->header.frame_id.empty()) geometry_frame_ = message->header.frame_id;
  }

  void bladeIdCallback(const std_msgs::StringConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    blade_id_status_ = message->data;
  }

  void frontBladeCallback(const std_msgs::Int32ConstPtr& message) {
    if (message->data < 1 || message->data > kBladeCount) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (message->data != front_blade_id_) {
      front_blade_id_ = message->data;
      resetInspection();
    }
  }

  void restAngleCallback(const std_msgs::Float32MultiArrayConstPtr& message) {
    if (message->data.size() != kBladeCount) return;
    std::array<double, kBladeCount> values;
    for (int index = 0; index < kBladeCount; ++index) {
      if (!std::isfinite(message->data[index])) return;
      values[index] = std::fmod(message->data[index] + 360.0, 360.0);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    rest_angles_ = values;
    has_rest_angles_ = true;
  }

  void uavCallback(const nav_msgs::OdometryConstPtr& message) {
    const Eigen::Vector3d value(message->pose.pose.position.x,
                                message->pose.pose.position.y,
                                message->pose.pose.position.z);
    if (!value.allFinite()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    uav_position_ = value;
    has_uav_ = true;
    if (!message->header.frame_id.empty()) {
      uav_frame_ = normalizedFrame(message->header.frame_id);
    }
  }

  void hubRadiusCallback(const std_msgs::Float32ConstPtr& message) {
    if (!std::isfinite(message->data) || message->data <= 0.0 ||
        message->data > tracker_config_.max_blade_span) return;
    std::lock_guard<std::mutex> lock(mutex_);
    hub_circle_radius_ = message->data;
    has_hub_circle_radius_ = true;
  }

  void fsmCallback(const std_msgs::StringConstPtr& message) {
    const std::string state = message->data;
    const bool active = state.compare(0, 6, "BLADE_") == 0 &&
                        state != "BLADE_WAIT_READY";
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string previous = master_state_;
    master_state_ = state;
    if (active == planner_enabled_) return;
    planner_enabled_ = active;
    if (active && (previous.empty() || previous == "BLADE_WAIT_READY")) {
      resetInspection();
    }
  }

  void briCallback(const geometry_msgs::PoseArrayConstPtr& message) {
    if (message->poses.size() != kBladeCount) return;
    std::lock_guard<std::mutex> lock(mutex_);
    for (int index = 0; index < kBladeCount; ++index) {
      bri_points_[index] = Eigen::Vector3d(message->poses[index].position.x,
                                           message->poses[index].position.y,
                                           message->poses[index].position.z);
      if (!bri_points_[index].allFinite()) return;
    }
    has_bri_points_ = true;
    if (!message->header.frame_id.empty()) geometry_frame_ = message->header.frame_id;
  }

  void towerReferenceCallback(const geometry_msgs::PointStampedConstPtr& message) {
    const Eigen::Vector3d value(message->point.x, message->point.y,
                                message->point.z);
    if (!value.allFinite()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    tower_reference_ = value;
    has_tower_reference_ = true;
    tower_reference_frame_ = normalizedFrame(message->header.frame_id);
  }

  void requestedPathCallback(const std_msgs::StringConstPtr& message) {
    if (message->data != "approach_blade") return;
    std::lock_guard<std::mutex> lock(mutex_);
    tracker_.lockFlightBounds();
  }

  bool orderedDirections(std::array<Eigen::Vector3d, kBladeCount>* ordered) const {
    if (!has_directions_ || !has_tower_reference_ || !has_hub_ || !has_normal_ ||
        tower_reference_frame_ != normalizedFrame(geometry_frame_)) return false;
    Eigen::Vector3d axis0;
    Eigen::Vector3d axis90;
    const Eigen::Vector3d zero = tower_reference_ - hub_center_;
    if (!unit(zero - zero.dot(rotor_normal_) * rotor_normal_, &axis0) ||
        !unit(rotor_normal_.cross(axis0), &axis90)) return false;
    std::array<Eigen::Vector3d, kBladeCount> planar;
    std::array<double, kBladeCount> angles;
    for (int index = 0; index < kBladeCount; ++index) {
      if (!unit(raw_directions_[index] -
                    raw_directions_[index].dot(rotor_normal_) * rotor_normal_,
                &planar[index])) return false;
      angles[index] = std::atan2(planar[index].dot(axis90),
                                 planar[index].dot(axis0)) * 180.0 / kPi;
      if (angles[index] < 0.0) angles[index] += 360.0;
    }
    if (!has_rest_angles_) {
      std::array<int, kBladeCount> indices{{0, 1, 2}};
      std::sort(indices.begin(), indices.end(), [&](int first, int second) {
        return angles[first] < angles[second];
      });
      for (int index = 0; index < kBladeCount; ++index) {
        (*ordered)[index] = planar[indices[index]];
      }
      return true;
    }
    std::array<int, kBladeCount> best{{0, 1, 2}};
    std::array<int, kBladeCount> candidate{{0, 1, 2}};
    double best_cost = std::numeric_limits<double>::infinity();
    do {
      double cost = 0.0;
      for (int index = 0; index < kBladeCount; ++index) {
        cost += circularError(angles[candidate[index]], rest_angles_[index]);
      }
      if (cost < best_cost) {
        best_cost = cost;
        best = candidate;
      }
    } while (std::next_permutation(candidate.begin(), candidate.end()));
    (void)best;
    for (int index = 0; index < kBladeCount; ++index) {
      const double radians = rest_angles_[index] * kPi / 180.0;
      if (!unit(std::cos(radians) * axis0 + std::sin(radians) * axis90,
                &(*ordered)[index])) return false;
    }
    return true;
  }

  bool currentGeometry(Eigen::Vector3d* origin, Eigen::Vector3d* span,
                       Eigen::Vector3d* chord, Eigen::Vector3d* normal,
                       std::string* frame) {
    const BladeGeometry existing = tracker_.geometry();
    if (existing.valid) {
      *origin = existing.origin;
      *span = existing.u_span;
      *chord = existing.u_chord;
      *normal = existing.u_normal;
      *frame = existing.frame_id;
      return true;
    }
    if (!has_hub_ || !has_normal_) return false;
    *origin = hub_center_;
    *normal = rotor_normal_;
    if (has_directions_) {
      std::array<Eigen::Vector3d, kBladeCount> ordered;
      if (!orderedDirections(&ordered)) return false;
      *span = ordered[front_blade_id_ - 1];
    } else if (has_static_direction_) {
      *span = static_direction_;
    } else {
      return false;
    }
    if (!unit(*span - span->dot(*normal) * *normal, span) ||
        !unit(normal->cross(*span), chord)) return false;
    *frame = geometry_frame_.empty() ? tracker_config_.static_frame_id
                                     : geometry_frame_;
    return true;
  }

  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& message) {
    BladePointCloud points;
    if (!decodeCloud(*message, &points) || points.empty()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!planner_enabled_ || !has_uav_) return;
    Eigen::Vector3d origin;
    Eigen::Vector3d span;
    Eigen::Vector3d chord;
    Eigen::Vector3d normal;
    std::string frame;
    if (!currentGeometry(&origin, &span, &chord, &normal, &frame)) return;
    const std::string cloud_frame = message->header.frame_id.empty()
                                        ? frame : message->header.frame_id;
    if (strict_frame_match_ && !frame.empty() && !cloud_frame.empty() &&
        normalizedFrame(frame) != normalizedFrame(cloud_frame)) return;
    if (strict_frame_match_ && !uav_frame_.empty() && !cloud_frame.empty() &&
        normalizedFrame(uav_frame_) != normalizedFrame(cloud_frame)) return;
    BladeCloudUpdate update;
    update.blade_id = front_blade_id_;
    update.uav_position = uav_position_;
    update.origin = origin;
    update.u_span = span;
    update.u_chord = chord;
    update.u_normal = normal;
    update.frame_id = cloud_frame;
    update.stamp = toTimeStamp(message->header.stamp);
    update.stamp_seconds = message->header.stamp.toSec();
    if (update.stamp_seconds <= 0.0) update.stamp_seconds = ros::Time::now().toSec();
    const BladeGeometry geometry = tracker_.updateCloud(points, update);
    if (geometry.valid) publishAll(geometry, message->header.stamp);
  }

  void activePointCallback(const wtb_interfaces::InspectionPointConstPtr& message) {
    if (message->face_id != "yellow") return;
    const Eigen::Vector3d point(message->observation_point.x,
                                message->observation_point.y,
                                message->observation_point.z);
    if (!point.allFinite()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!planner_enabled_ || !tracker_.geometry().valid) return;
    const YellowCorrectionResult result = tracker_.updateActiveObservation(
        static_cast<int>(message->point_index), point, message->face_id,
        false, false);
    if (result.corrected) {
      yellow_aligned_ = true;
      ++yellow_progressive_count_;
      const ros::Time stamp = message->header.stamp.isZero()
                                  ? ros::Time::now() : message->header.stamp;
      publishAll(tracker_.geometry(), stamp);
    }
  }

  bool freezeCallback(std_srvs::SetBool::Request& request,
                      std_srvs::SetBool::Response& response) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (request.data && !tracker_.geometry().valid) {
      response.success = false;
      response.message = "包围盒尚未初始化";
      return true;
    }
    std::string detail;
    if (request.data) {
      const YellowCorrectionResult correction =
          tracker_.correctFromYellowObservations(true, false);
      detail = correction.detail;
      yellow_finalized_ = correction.corrected;
    }
    const TimeStamp stamp = toTimeStamp(ros::Time::now());
    response.success = tracker_.freeze(request.data, &stamp);
    response.message = request.data ? "包围盒已冻结；" + detail
                                    : "包围盒已解冻";
    if (response.success && tracker_.geometry().valid) {
      publishAll(tracker_.geometry(), ros::Time::now());
    }
    return true;
  }

  void resetInspection() {
    tracker_.reset(front_blade_id_);
    yellow_aligned_ = false;
    yellow_finalized_ = false;
    yellow_progressive_count_ = 0;
    auto_candidate_id_ = 0;
    auto_candidate_count_ = 0;
    std_msgs::Int32 selected;
    selected.data = front_blade_id_;
    selected_blade_pub_.publish(selected);
  }

  sensor_msgs::PointCloud2 cloudMessage(const BladePointCloud& points,
                                        const BladeGeometry& geometry,
                                        const ros::Time& stamp) const {
    sensor_msgs::PointCloud2 result;
    result.header.frame_id = geometry.frame_id;
    result.header.stamp = stamp;
    result.height = 1U;
    result.width = static_cast<std::uint32_t>(points.size());
    result.is_bigendian = false;
    result.is_dense = true;
    result.point_step = 16U;
    result.row_step = result.point_step * result.width;
    result.fields.resize(4U);
    const std::array<std::string, 4> names{{"x", "y", "z", "rgb"}};
    for (std::size_t index = 0U; index < result.fields.size(); ++index) {
      result.fields[index].name = names[index];
      result.fields[index].offset = static_cast<std::uint32_t>(4U * index);
      result.fields[index].datatype = sensor_msgs::PointField::FLOAT32;
      result.fields[index].count = 1U;
    }
    result.data.reserve(result.row_step);
    const std::uint32_t green_bits = 0x0000ff00U;
    float green = 0.0F;
    std::memcpy(&green, &green_bits, sizeof(green));
    for (const Eigen::Vector3d& point : points) {
      appendFloat(static_cast<float>(point.x()), &result.data);
      appendFloat(static_cast<float>(point.y()), &result.data);
      appendFloat(static_cast<float>(point.z()), &result.data);
      appendFloat(green, &result.data);
    }
    return result;
  }

  visualization_msgs::Marker baseMarker(const BladeGeometry& geometry,
                                         const ros::Time& stamp,
                                         const std::string& name_space,
                                         int id, int type) const {
    visualization_msgs::Marker marker;
    marker.header.frame_id = geometry.frame_id;
    marker.header.stamp = stamp;
    marker.ns = name_space;
    marker.id = id;
    marker.type = type;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    return marker;
  }

  Eigen::Vector3d worldPoint(const BladeGeometry& geometry, double s, double c,
                             double h) const {
    return geometry.origin + s * geometry.u_span + c * geometry.u_chord +
           h * geometry.u_normal;
  }

  void publishVisualization(const BladeGeometry& geometry,
                            const ros::Time& stamp) {
    const std::array<double, 2> spans{{geometry.s_min, geometry.s_max}};
    const std::array<double, 2> chords{{geometry.flight_width_min,
                                        geometry.flight_width_max}};
    const std::array<double, 2> heights{{geometry.flight_thickness_min,
                                         geometry.flight_thickness_max}};
    std::array<Eigen::Vector3d, 8> corners;
    int corner = 0;
    for (double s : spans) for (double c : chords) for (double h : heights) {
      corners[corner++] = worldPoint(geometry, s, c, h);
    }
    visualization_msgs::Marker bbox = baseMarker(
        geometry, stamp, "blade_dynamic_bbox", 0,
        visualization_msgs::Marker::LINE_LIST);
    bbox.scale.x = bbox_line_width_;
    bbox.color.g = 1.0;
    bbox.color.a = marker_alpha_;
    const int edges[12][2] = {{0,1},{0,2},{0,4},{1,3},{1,5},{2,3},
                              {2,6},{3,7},{4,5},{4,6},{5,7},{6,7}};
    for (const auto& edge : edges) {
      bbox.points.push_back(toPoint(corners[edge[0]]));
      bbox.points.push_back(toPoint(corners[edge[1]]));
    }
    bbox_marker_pub_.publish(bbox);

    visualization_msgs::MarkerArray paths;
    const std::array<std::pair<double, double>, 4> cross{{
        {geometry.flight_width_max, 0.5 * (geometry.flight_thickness_min + geometry.flight_thickness_max)},
        {geometry.flight_width_min, 0.5 * (geometry.flight_thickness_min + geometry.flight_thickness_max)},
        {0.5 * (geometry.flight_width_min + geometry.flight_width_max), geometry.flight_thickness_max},
        {0.5 * (geometry.flight_width_min + geometry.flight_width_max), geometry.flight_thickness_min}}};
    const float colors[4][3] = {{1.0F,0.0F,0.0F},{0.0F,0.3F,1.0F},
                                {1.0F,0.9F,0.0F},{0.7F,0.1F,1.0F}};
    const int count = std::max(2, static_cast<int>(std::ceil(
        (geometry.s_max - geometry.s_min) / path_point_spacing_)) + 1);
    for (int index = 0; index < 4; ++index) {
      visualization_msgs::Marker path = baseMarker(
          geometry, stamp, "inspection_paths", index,
          visualization_msgs::Marker::LINE_STRIP);
      path.scale.x = path_line_width_;
      path.color.r = colors[index][0]; path.color.g = colors[index][1];
      path.color.b = colors[index][2]; path.color.a = marker_alpha_;
      for (int point = 0; point < count; ++point) {
        const double ratio = static_cast<double>(point) / (count - 1);
        const double s = geometry.s_min + ratio * (geometry.s_max - geometry.s_min);
        path.points.push_back(toPoint(worldPoint(
            geometry, s, cross[index].first, cross[index].second)));
      }
      paths.markers.push_back(path);
    }
    paths_pub_.publish(paths);

    visualization_msgs::Marker status = baseMarker(
        geometry, stamp, "blade_bbox_status", 0,
        visualization_msgs::Marker::TEXT_VIEW_FACING);
    status.pose.position = toPoint(worldPoint(
        geometry, 0.5 * (geometry.s_min + geometry.s_max),
        geometry.flight_width_max + 0.5, geometry.flight_thickness_max));
    status.scale.z = text_height_;
    status.color.r = geometry.stable ? 0.2F : 1.0F;
    status.color.g = 1.0F;
    status.color.b = 0.2F;
    status.color.a = 1.0F;
    status.text = "Blade ID: " + std::to_string(geometry.blade_id) +
                  "\nstatus: " + geometry.status +
                  "\naccumulated cloud: " +
                  std::to_string(tracker_.accumulatedCloud().size());
    status_pub_.publish(status);
  }

  void publishAll(const BladeGeometry& geometry, const ros::Time& stamp) {
    BladeGeometry published = geometry;
    published.stamp = toTimeStamp(stamp);
    if (yellow_finalized_) {
      published.status += "|YELLOW_ALIGNED_FINAL";
    } else if (yellow_aligned_) {
      published.status += "|YELLOW_ALIGNED_PROGRESSIVE_" +
                          std::to_string(yellow_progressive_count_);
    } else {
      published.status += "|YELLOW_UNALIGNED";
    }
    wtb_interfaces::BladeBBox message = geometryToBladeBBox(published);
    // Legacy Python keeps these business timestamps at zero even though its
    // tracker core records the real observation times. Preserve that ROS
    // compatibility contract without altering the frozen C++ core state.
    message.last_cloud_stamp = ros::Time(0);
    message.last_extension_stamp = ros::Time(0);
    bbox_state_pub_.publish(message);
    blade_points_pub_.publish(cloudMessage(tracker_.accumulatedCloud(),
                                            geometry, stamp));
    std_msgs::Int32 selected;
    selected.data = geometry.blade_id;
    selected_blade_pub_.publish(selected);
    publishVisualization(geometry, stamp);
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  ros::NodeHandle cloud_node_;
  BladeBBoxTrackerConfig tracker_config_;
  BladeBBoxTracker tracker_;
  std::mutex mutex_;

  ros::Publisher bbox_marker_pub_, blade_points_pub_, paths_pub_, status_pub_;
  ros::Publisher selected_blade_pub_, bbox_state_pub_;
  ros::Subscriber hub_sub_, normal_sub_, direction_sub_, blade_id_sub_;
  ros::Subscriber front_blade_sub_, rest_angle_sub_, uav_sub_, hub_radius_sub_;
  ros::Subscriber fsm_sub_, bri_sub_, tower_reference_sub_, requested_path_sub_;
  ros::Subscriber active_point_sub_, cloud_sub_;
  ros::ServiceServer freeze_service_;

  std::string cloud_topic_, hub_topic_, rotor_normal_topic_;
  std::string blade_direction_topic_, blade_id_topic_, front_blade_id_topic_;
  std::string rest_angle_topic_, uav_pose_topic_, hub_circle_radius_topic_;
  std::string fsm_state_topic_, bri_points_topic_, tower_reference_topic_;
  std::string bbox_topic_, blade_points_topic_, inspection_paths_topic_;
  std::string status_marker_topic_, selected_blade_topic_, bbox_state_topic_;
  std::string requested_path_topic_, active_point_topic_, bbox_freeze_service_;
  std::string geometry_frame_, uav_frame_, tower_reference_frame_;
  std::string master_state_, blade_id_status_;
  Eigen::Vector3d hub_center_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d rotor_normal_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d static_direction_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d uav_position_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d tower_reference_ = Eigen::Vector3d::Zero();
  std::array<Eigen::Vector3d, kBladeCount> raw_directions_;
  std::array<Eigen::Vector3d, kBladeCount> bri_points_;
  std::array<double, kBladeCount> rest_angles_{{0.0, 0.0, 0.0}};
  bool has_hub_ = false, has_normal_ = false, has_static_direction_ = false;
  bool has_uav_ = false, has_directions_ = false, has_rest_angles_ = false;
  bool has_tower_reference_ = false, has_bri_points_ = false;
  bool has_hub_circle_radius_ = false, planner_enabled_ = false;
  bool strict_frame_match_ = true, auto_select_front_blade_ = false;
  bool yellow_aligned_ = false, yellow_finalized_ = false;
  int front_blade_id_ = 1, auto_candidate_id_ = 0, auto_candidate_count_ = 0;
  int auto_select_stable_frames_ = 2, yellow_progressive_count_ = 0;
  double hub_circle_radius_ = 0.0, auto_select_max_angle_deg_ = 45.0;
  double auto_select_min_radial_distance_ = 0.5;
  double bbox_line_width_ = 0.10, path_line_width_ = 0.16;
  double text_height_ = 0.60, marker_alpha_ = 1.0, path_point_spacing_ = 0.50;
  ros::CallbackQueue cloud_callback_queue_;
  ros::AsyncSpinner cloud_spinner_;
};

}  // namespace
}  // namespace wtb_perception

int main(int argc, char** argv) {
  ros::init(argc, argv, "blade_bbox_node");
  wtb_perception::BladeBBoxNode node;
  ros::spin();
  return 0;
}
