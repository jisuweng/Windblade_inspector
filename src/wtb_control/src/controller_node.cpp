#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fcntl.h>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <sys/ioctl.h>
#include <unordered_set>
#include <unistd.h>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Header.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include "wtb_control/control_math.hpp"

namespace wc = wtb_control;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kVectorEpsilon = 1.0e-8;
constexpr const char* kControlPointsNamespace = "standalone_control_points";
constexpr const char* kFlightPointsNamespace = "standalone_flight_points";

bool finiteScalar(const double value) { return std::isfinite(value); }

bool finiteVector(const Eigen::Vector3d& value) {
  return value.array().isFinite().all();
}

std::string normalizedFrame(const std::string& frame) {
  return (!frame.empty() && frame.front() == '/') ? frame.substr(1) : frame;
}

double yawFromQuaternion(const geometry_msgs::Quaternion& quaternion) {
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

Eigen::Vector3d pointVector(const geometry_msgs::Point& point) {
  return Eigen::Vector3d(point.x, point.y, point.z);
}

bool sameIdentity(const std_msgs::Header& lhs, const std_msgs::Header& rhs) {
  return lhs.seq == rhs.seq && lhs.stamp == rhs.stamp &&
         normalizedFrame(lhs.frame_id) == normalizedFrame(rhs.frame_id);
}

bool knownMissionState(const std::string& state) {
  static const std::unordered_set<std::string> states{
      "TOWER_CLIMB",          "HUB_ESTIMATION_HOLD",
      "HUB_ALIGNMENT",       "HUB_DISTANCE_HOLD",
      "BLADE_WAIT_READY",    "BLADE_BBOX_BUILD",
      "BLADE_APPROACH",      "BLADE_YELLOW",
      "BLADE_YELLOW_TO_RED", "BLADE_RED",
      "BLADE_RED_TO_PURPLE", "BLADE_PURPLE",
      "BLADE_PURPLE_TO_BLUE", "BLADE_BLUE",
      "BLADE_RETURN",        "INSPECTION_FINISHED",
      "INSPECTION_ERROR"};
  return states.count(state) > 0;
}

bool bladeActiveState(const std::string& state) {
  static const std::unordered_set<std::string> states{
      "BLADE_APPROACH",      "BLADE_YELLOW",
      "BLADE_YELLOW_TO_RED", "BLADE_RED",
      "BLADE_RED_TO_PURPLE", "BLADE_PURPLE",
      "BLADE_PURPLE_TO_BLUE", "BLADE_BLUE",
      "BLADE_RETURN"};
  return states.count(state) > 0;
}

bool hubState(const std::string& state) {
  return state == "HUB_ESTIMATION_HOLD" || state == "HUB_ALIGNMENT" ||
         state == "HUB_DISTANCE_HOLD";
}

class Pid {
 public:
  void configure(const double kp, const double ki, const double kd,
                 const double integral_limit) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
    integral_limit_ = std::abs(integral_limit);
    reset();
  }

  void reset() {
    integral_ = 0.0;
    previous_error_ = 0.0;
    have_previous_ = false;
  }

  double update(const double error, const double dt) {
    const double safe_dt = std::max(0.0, dt);
    const double derivative =
        (!have_previous_ || safe_dt <= 1.0e-6)
            ? 0.0
            : (error - previous_error_) / safe_dt;
    integral_ = wc::clamp(integral_ + error * safe_dt, -integral_limit_,
                          integral_limit_);
    previous_error_ = error;
    have_previous_ = true;
    return kp_ * error + ki_ * integral_ + kd_ * derivative;
  }

 private:
  double kp_{0.0};
  double ki_{0.0};
  double kd_{0.0};
  double integral_limit_{0.0};
  double integral_{0.0};
  double previous_error_{0.0};
  bool have_previous_{false};
};

}  // namespace

class ControllerNode {
 public:
  ControllerNode() : nh_(), private_nh_("~") {
    loadParameters();
    initializeDashboard();
    distance_pid_.configure(tower_kp_, tower_ki_, tower_kd_,
                            tower_integral_limit_);

    command_pub_ = nh_.advertise<geometry_msgs::Twist>(command_topic_, 1);
    reference_valid_pub_ =
        nh_.advertise<std_msgs::Bool>(reference_valid_topic_, 1, true);
    reference_epoch_pub_ =
        nh_.advertise<std_msgs::Header>(reference_epoch_topic_, 1, true);
    target_reached_pub_ =
        nh_.advertise<std_msgs::Header>(target_reached_topic_, 1);
    ready_pub_ = nh_.advertise<std_msgs::Bool>(ready_topic_, 1, true);
    status_pub_ = nh_.advertise<std_msgs::String>(status_topic_, 1, true);
    fault_pub_ = nh_.advertise<std_msgs::String>(fault_topic_, 10);

    odom_sub_ = nh_.subscribe(odom_topic_, 1,
                              &UnifiedVelocityControllerNode::odomCallback,
                              this);
    local_pose_sub_ = nh_.subscribe(
        local_pose_topic_, 1,
        &UnifiedVelocityControllerNode::localPoseCallback, this);
    mavros_state_sub_ = nh_.subscribe(
        mavros_state_topic_, 1,
        &UnifiedVelocityControllerNode::mavrosStateCallback, this);
    tower_reference_sub_ = nh_.subscribe(
        tower_reference_topic_, 1,
        &UnifiedVelocityControllerNode::towerReferenceCallback, this);
    front_cloud_sub_ = nh_.subscribe(
        front_cloud_topic_, 1,
        &UnifiedVelocityControllerNode::frontCloudCallback, this);
    target_pose_sub_ = nh_.subscribe(
        target_pose_topic_, 1,
        &UnifiedVelocityControllerNode::targetPoseCallback, this);
    target_identity_sub_ = nh_.subscribe(
        target_identity_topic_, 1,
        &UnifiedVelocityControllerNode::targetIdentityCallback, this);
    target_ready_sub_ = nh_.subscribe(
        target_ready_topic_, 1,
        &UnifiedVelocityControllerNode::targetReadyCallback, this);
    active_points_sub_ = nh_.subscribe(
        active_points_topic_, 1,
        &UnifiedVelocityControllerNode::activePointsCallback, this);
    active_speed_sub_ = nh_.subscribe(
        active_speed_topic_, 1,
        &UnifiedVelocityControllerNode::activeSpeedCallback, this);
    fsm_epoch_sub_ = nh_.subscribe(
        fsm_epoch_topic_, 1,
        &UnifiedVelocityControllerNode::fsmEpochCallback, this);
    blade_id_sub_ = nh_.subscribe(
        current_blade_topic_, 1,
        &UnifiedVelocityControllerNode::bladeIdCallback, this);

    set_mode_client_ =
        nh_.serviceClient<mavros_msgs::SetMode>(set_mode_service_);
    arm_client_ = nh_.serviceClient<mavros_msgs::CommandBool>(arm_service_);

    const ros::Time now = ros::Time::now();
    last_loop_time_ = now;
    last_status_time_ = ros::Time(0);
    last_service_request_ = ros::Time(0);
    publishReferenceValidityLocked(false, now);
    publishReadyLocked(false);
    publishStatusLocked("WAITING", "waiting for FSM epoch", now, true);
    timer_ = nh_.createTimer(
        ros::Duration(1.0 / std::max(1.0, control_rate_)),
        &UnifiedVelocityControllerNode::timerCallback, this);
    watchdog_timer_ = nh_.createWallTimer(
        ros::WallDuration(0.1),
        &UnifiedVelocityControllerNode::watchdogCallback, this);

    ROS_INFO_STREAM("[UNIFIED_VELOCITY_CPP] started; sole motion output="
                    << command_topic_ << " rate=" << control_rate_ << "Hz");
  }

  ~ControllerNode() {
    geometry_msgs::Twist zero;
    for (int index = 0; index < 10; ++index) {
      command_pub_.publish(zero);
      ros::WallDuration(0.02).sleep();
    }
    closeDashboard();
  }

 private:
  struct Reference {
    Eigen::Vector3d velocity_map{Eigen::Vector3d::Zero()};
    double desired_yaw_map{0.0};
    bool has_yaw{false};
    bool valid{false};
    bool hard_hold{true};
    double position_error{std::numeric_limits<double>::quiet_NaN()};
    std::string source{"HOLD"};
    std::string detail;
  };

  struct Plane {
    Eigen::Vector3d centroid{Eigen::Vector3d::Zero()};
    Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
    double distance{0.0};
    std::size_t point_count{0};
  };

  void loadParameters() {
    private_nh_.param("rate", control_rate_, 30.0);
    private_nh_.param("stale_timeout", stale_timeout_, 1.0);
    private_nh_.param("authority_hold_time", authority_hold_time_, 0.20);
    private_nh_.param("status_period", status_period_, 0.20);
    private_nh_.param("status_dashboard", status_dashboard_requested_, true);
    private_nh_.param("map_to_output_yaw_deg", map_to_output_yaw_deg_, 0.0);
    map_to_output_yaw_ = map_to_output_yaw_deg_ * kPi / 180.0;

    private_nh_.param("max_horizontal_speed", max_horizontal_speed_, 0.8);
    private_nh_.param("max_vertical_speed", max_vertical_speed_, 1.0);
    private_nh_.param("max_linear_speed", max_linear_speed_, 1.2);
    private_nh_.param("max_linear_acceleration", max_linear_acceleration_,
                      1.5);
    private_nh_.param("yaw_kp", yaw_kp_, 1.2);
    private_nh_.param("max_yaw_rate", max_yaw_rate_, 0.6);
    private_nh_.param("max_yaw_acceleration", max_yaw_acceleration_, 1.2);

    private_nh_.param("require_mavros", require_mavros_, true);
    private_nh_.param("require_offboard", require_offboard_, true);
    private_nh_.param("require_armed", require_armed_, true);
    private_nh_.param("auto_offboard", auto_offboard_, true);
    private_nh_.param("auto_arm", auto_arm_, false);
    private_nh_.param("prestream_duration", prestream_duration_, 1.0);
    private_nh_.param("service_retry_period", service_retry_period_, 1.0);

    private_nh_.param("front_plane_enabled", front_plane_enabled_, true);
    private_nh_.param("front_min_range", front_min_range_, 2.0);
    private_nh_.param("front_max_range", front_max_range_, 40.0);
    private_nh_.param("front_half_width", front_half_width_, 6.0);
    private_nh_.param("front_z_window", front_z_window_, 5.0);
    private_nh_.param("front_nearest_slab", front_nearest_slab_, 1.2);
    private_nh_.param("front_min_points", front_min_points_, 20);
    private_nh_.param("front_min_normal_alignment",
                      front_min_normal_alignment_, 0.45);
    private_nh_.param("surface_distance", surface_distance_, 15.0);
    private_nh_.param("distance_deadband", distance_deadband_, 0.25);
    private_nh_.param("min_surface_distance", min_surface_distance_, 5.0);
    private_nh_.param("tower_kp", tower_kp_, 0.35);
    private_nh_.param("tower_ki", tower_ki_, 0.0);
    private_nh_.param("tower_kd", tower_kd_, 0.08);
    private_nh_.param("tower_integral_limit", tower_integral_limit_, 3.0);
    private_nh_.param("x_hold_enabled", x_hold_enabled_, true);
    private_nh_.param("x_hold_kp", x_hold_kp_, 0.25);
    private_nh_.param("x_hold_deadband", x_hold_deadband_, 0.05);
    private_nh_.param("max_x_hold_speed", max_x_hold_speed_, 0.25);
    private_nh_.param("tangent_kp", tangent_kp_, 0.20);
    private_nh_.param("ascend_speed", ascend_speed_, 1.0);

    private_nh_.param("hub_position_kp", hub_position_kp_, 0.30);
    private_nh_.param("hub_position_deadband", hub_position_deadband_, 0.20);
    private_nh_.param("hub_arrival_yaw_tolerance_deg",
                      hub_arrival_yaw_tolerance_deg_, 5.0);
    hub_arrival_yaw_tolerance_ =
        hub_arrival_yaw_tolerance_deg_ * kPi / 180.0;
    private_nh_.param("hub_arrival_hold_time", hub_arrival_hold_time_, 0.50);
    private_nh_.param("hub_ack_repeat_period", hub_ack_repeat_period_, 0.50);
    private_nh_.param("target_confirmations", target_confirmations_, 3);
    private_nh_.param("same_id_position_tolerance",
                      same_id_position_tolerance_, 0.01);
    private_nh_.param("same_id_yaw_tolerance_deg",
                      same_id_yaw_tolerance_deg_, 0.10);

    private_nh_.param("blade_position_kp", blade_position_kp_, 0.60);
    private_nh_.param("blade_arrival_radius", blade_arrival_radius_, 0.30);
    private_nh_.param("blade_yaw_offset_deg", blade_yaw_offset_deg_, 0.0);
    blade_yaw_offset_ = blade_yaw_offset_deg_ * kPi / 180.0;
    private_nh_.param("blade_points_timeout", blade_points_timeout_, 1.0);
    private_nh_.param("blade_max_target_distance",
                      blade_max_target_distance_, 25.0);

    private_nh_.param<std::string>("command_topic", command_topic_,
                                   "/xtdrone/iris_0/cmd_vel_enu");
    private_nh_.param<std::string>("odom_topic", odom_topic_, "/wtb/odom");
    private_nh_.param<std::string>(
        "local_pose_topic", local_pose_topic_,
        "/iris_0/mavros/local_position/pose");
    private_nh_.param<std::string>("mavros_state_topic", mavros_state_topic_,
                                   "/iris_0/mavros/state");
    private_nh_.param<std::string>(
        "tower_reference_topic", tower_reference_topic_,
        "/wtb/tower_profile/reference");
    private_nh_.param<std::string>("front_cloud_topic", front_cloud_topic_,
                                   "/wtb/current_cloud_world");
    private_nh_.param<std::string>(
        "target_pose_topic", target_pose_topic_,
        "/wtb/blade_inspection/target_pose");
    private_nh_.param<std::string>(
        "target_identity_topic", target_identity_topic_,
        "/wtb/blade_inspection/target_identity");
    private_nh_.param<std::string>(
        "target_ready_topic", target_ready_topic_,
        "/wtb/blade_inspection/target_ready");
    private_nh_.param<std::string>(
        "target_reached_topic", target_reached_topic_,
        "/wtb/blade_inspection/target_reached_id");
    private_nh_.param<std::string>(
        "active_points_topic", active_points_topic_,
        "/blade_inspection/active_point_pair");
    private_nh_.param<std::string>("active_speed_topic", active_speed_topic_,
                                   "/blade_inspection/active_speed");
    private_nh_.param<std::string>("fsm_epoch_topic", fsm_epoch_topic_,
                                   "/wtb/climb/fsm_epoch");
    private_nh_.param<std::string>(
        "current_blade_topic", current_blade_topic_,
        "/wtb/blade_inspection/current_blade_id");
    private_nh_.param<std::string>("reference_valid_topic",
                                   reference_valid_topic_,
                                   "/wtb/control/reference_valid");
    private_nh_.param<std::string>("reference_epoch_topic",
                                   reference_epoch_topic_,
                                   "/wtb/control/reference_epoch");
    private_nh_.param<std::string>("ready_topic", ready_topic_,
                                   "/wtb/blade_inspection/px4_ready");
    private_nh_.param<std::string>("status_topic", status_topic_,
                                   "/wtb/control/status");
    private_nh_.param<std::string>("fault_topic", fault_topic_,
                                   "/wtb/blade_inspection/fault");
    private_nh_.param<std::string>("set_mode_service", set_mode_service_,
                                   "/iris_0/mavros/set_mode");
    private_nh_.param<std::string>("arm_service", arm_service_,
                                   "/iris_0/mavros/cmd/arming");

    control_rate_ = std::max(1.0, control_rate_);
    stale_timeout_ = std::max(0.05, stale_timeout_);
    authority_hold_time_ = std::max(0.0, authority_hold_time_);
    max_horizontal_speed_ = std::abs(max_horizontal_speed_);
    max_vertical_speed_ = std::abs(max_vertical_speed_);
    max_linear_speed_ = std::abs(max_linear_speed_);
    max_linear_acceleration_ = std::abs(max_linear_acceleration_);
    max_yaw_rate_ = std::abs(max_yaw_rate_);
    max_yaw_acceleration_ = std::abs(max_yaw_acceleration_);
    target_confirmations_ = std::max(1, target_confirmations_);
    front_min_points_ = std::max(3, front_min_points_);
  }

  void odomCallback(const nav_msgs::Odometry::ConstPtr& message) {
    const Eigen::Vector3d position = pointVector(message->pose.pose.position);
    const double yaw = yawFromQuaternion(message->pose.pose.orientation);
    const std::string frame = normalizedFrame(message->header.frame_id);
    if (!finiteVector(position) || !finiteScalar(yaw) || frame.empty()) {
      ROS_ERROR_THROTTLE(1.0,
                         "[UNIFIED_VELOCITY_CPP] rejected invalid WTB odom");
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    odom_position_ = position;
    odom_yaw_ = yaw;
    odom_frame_ = frame;
    odom_received_ = ros::Time::now();
    odom_received_wall_ = ros::WallTime::now();
    watchdog_holding_ = false;
    have_odom_ = true;
    tryAcceptHubTargetLocked();
  }

  void localPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& message) {
    const Eigen::Vector3d position = pointVector(message->pose.position);
    const double yaw = yawFromQuaternion(message->pose.orientation);
    if (!finiteVector(position) || !finiteScalar(yaw)) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    local_position_ = position;
    local_yaw_ = yaw;
    local_pose_received_ = ros::Time::now();
    have_local_pose_ = true;
  }

  void mavrosStateCallback(const mavros_msgs::State::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    mavros_state_ = *message;
    have_mavros_state_ = true;
  }

  void towerReferenceCallback(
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

  void frontCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    if (normalizedFrame(message->header.frame_id).empty()) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    front_cloud_ = *message;
    front_cloud_.header.frame_id = normalizedFrame(message->header.frame_id);
    front_cloud_received_ = ros::Time::now();
    have_front_cloud_ = true;
  }

  void targetReadyCallback(const std_msgs::Bool::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    target_ready_ = message->data;
    if (!target_ready_) {
      clearHubTargetLocked();
    } else {
      tryAcceptHubTargetLocked();
    }
  }

  void targetIdentityCallback(const std_msgs::Header::ConstPtr& message) {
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

  void targetPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& message) {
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

  void activePointsCallback(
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
        std::abs((control_marker->header.stamp -
                  flight_marker->header.stamp)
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
    const ros::Time stamp = std::min(control_marker->header.stamp,
                                     flight_marker->header.stamp);
    if (stamp <= epoch_entered_) {
      ROS_WARN_THROTTLE(
          1.0,
          "[UNIFIED_VELOCITY_CPP] ignored blade point from previous epoch");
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

  void activeSpeedCallback(const std_msgs::Float32::ConstPtr& message) {
    const double speed = message->data;
    if (!finiteScalar(speed) || speed <= 0.0) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    active_blade_speed_ = speed;
    have_active_blade_speed_ = true;
  }

  void fsmEpochCallback(const std_msgs::Header::ConstPtr& message) {
    const std::string state = message->frame_id;
    if (message->seq == 0 || message->stamp.isZero() ||
        !knownMissionState(state)) {
      ROS_ERROR_THROTTLE(1.0,
                         "[UNIFIED_VELOCITY_CPP] rejected invalid FSM epoch");
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (have_epoch_ && message->seq == epoch_ &&
        message->stamp == epoch_entered_ && state == mission_state_) {
      return;
    }
    if (have_epoch_ && message->stamp < epoch_entered_) {
      ROS_WARN_THROTTLE(1.0,
                        "[UNIFIED_VELOCITY_CPP] ignored older FSM epoch");
      return;
    }

    epoch_ = message->seq;
    epoch_entered_ = message->stamp;
    epoch_received_ = ros::Time::now();
    mission_state_ = state;
    have_epoch_ = true;
    authority_phase_ = "PREPARE_HOLD";
    authority_phase_started_ = epoch_received_;
    last_command_linear_.setZero();
    last_command_yaw_rate_ = 0.0;
    distance_pid_.reset();
    hub_arrival_started_ = ros::Time(0);
    blade_reference_acquired_ = false;
    blade_fault_reported_ = false;
    have_blade_points_ = false;
    if (mission_state_ == "TOWER_CLIMB") {
      have_side_unit_ = false;
      have_x_reference_ = false;
    }
    ROS_WARN_STREAM("[UNIFIED_VELOCITY_CPP] authority epoch=" << epoch_
                    << " state=" << mission_state_ << " -> PREPARE_HOLD");
  }

  void bladeIdCallback(const std_msgs::Int32::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    current_blade_id_ = message->data;
  }

  void clearAcceptedHubTargetLocked() {
    have_accepted_hub_target_ = false;
    hub_candidate_confirmations_ = 0;
    have_hub_candidate_ = false;
    hub_arrival_started_ = ros::Time(0);
  }

  void clearHubTargetLocked() {
    have_target_identity_ = false;
    have_target_pose_ = false;
    clearAcceptedHubTargetLocked();
  }

  void tryAcceptHubTargetLocked() {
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
      const double position_change =
          (position - accepted_hub_position_).norm();
      const double yaw_change =
          std::abs(wc::wrapAngle(yaw - accepted_hub_yaw_));
      if (position_change > same_id_position_tolerance_ ||
          yaw_change > same_id_yaw_tolerance_deg_ * kPi / 180.0) {
        ROS_ERROR_THROTTLE(
            1.0,
            "[UNIFIED_VELOCITY_CPP] immutable hub target changed in place");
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
      const double yaw_change =
          std::abs(wc::wrapAngle(yaw - hub_candidate_yaw_));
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

  bool ageFresh(const ros::Time& now, const ros::Time& received,
                const double timeout) const {
    if (received.isZero()) {
      return false;
    }
    const double age = (now - received).toSec();
    return age >= -0.1 && age <= timeout;
  }

  bool odomFreshLocked(const ros::Time& now) const {
    return have_odom_ && ageFresh(now, odom_received_, stale_timeout_);
  }

  bool vehicleInputsReadyLocked(const ros::Time& now) const {
    if (!odomFreshLocked(now)) {
      return false;
    }
    if (!require_mavros_) {
      return true;
    }
    return have_mavros_state_ && mavros_state_.connected && have_local_pose_ &&
           ageFresh(now, local_pose_received_, stale_timeout_);
  }

  bool hubTargetFreshLocked(const ros::Time& now) const {
    return have_accepted_hub_target_ && target_ready_ &&
           ageFresh(now, accepted_hub_received_, stale_timeout_) &&
           odomFreshLocked(now) &&
           normalizedFrame(accepted_hub_identity_.frame_id) == odom_frame_;
  }

  bool bladePointsFreshLocked(const ros::Time& now) const {
    if (!have_blade_points_ || blade_points_epoch_ != epoch_ ||
        blade_points_frame_ != odom_frame_ ||
        !ageFresh(now, blade_points_received_, blade_points_timeout_)) {
      return false;
    }
    const double stamp_age = (now - blade_points_stamp_).toSec();
    return blade_points_stamp_ > epoch_entered_ && stamp_age >= -0.1 &&
           stamp_age <= blade_points_timeout_;
  }

  bool fitFrontPlaneLocked(const ros::Time& now, Plane* plane) const {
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
      sensor_msgs::PointCloud2ConstIterator<float> iterator_x(front_cloud_,
                                                              "x");
      sensor_msgs::PointCloud2ConstIterator<float> iterator_y(front_cloud_,
                                                              "y");
      sensor_msgs::PointCloud2ConstIterator<float> iterator_z(front_cloud_,
                                                              "z");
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
      ROS_WARN_THROTTLE(1.0,
                        "[UNIFIED_VELOCITY_CPP] cannot read front cloud: %s",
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

  double xHoldVelocityLocked() {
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
    return wc::clamp(x_hold_kp_ * error, -std::abs(max_x_hold_speed_),
                     std::abs(max_x_hold_speed_));
  }

  double distanceSpeedLocked(const double distance, const double dt,
                             bool* too_close) {
    const double error = surface_distance_ - distance;
    double speed = std::abs(error) <= std::abs(distance_deadband_)
                       ? 0.0
                       : distance_pid_.update(error, dt);
    *too_close = min_surface_distance_ > 0.0 &&
                 distance <= min_surface_distance_;
    if (*too_close) {
      speed = std::max(std::abs(speed), max_horizontal_speed_);
    }
    return speed;
  }

  Reference towerReferenceLocked(const ros::Time& now, const double dt) {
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
          Eigen::Vector3d(radial_speed * normal_xy.x() +
                              xHoldVelocityLocked(),
                          radial_speed * normal_xy.y(),
                          too_close ? 0.0 : std::abs(ascend_speed_));
      reference.desired_yaw_map = std::atan2(
          plane.centroid.y() - odom_position_.y(),
          plane.centroid.x() - odom_position_.x());
      reference.has_yaw = true;
      reference.valid = true;
      reference.hard_hold = false;
      reference.position_error = surface_distance_ - plane.distance;
      reference.source = "TOWER_FRONT_PLANE";
      std::ostringstream detail;
      detail << "surface=" << plane.distance
             << "m points=" << plane.point_count;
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

    const Eigen::Vector2d outward(
        odom_position_.x() - tower_reference_.x(),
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
    const double surface_distance = std::max(0.0, center_distance - tower_radius);
    bool too_close = false;
    const double radial_speed =
        distanceSpeedLocked(surface_distance, dt, &too_close);
    const Eigen::Vector2d tangent(-side_unit_.y(), side_unit_.x());
    const double tangent_error = outward.dot(tangent);
    const double tangent_speed = -tangent_kp_ * tangent_error;
    const Eigen::Vector2d horizontal =
        radial_speed * radial + tangent_speed * tangent;
    reference.velocity_map =
        Eigen::Vector3d(horizontal.x() + xHoldVelocityLocked(),
                        horizontal.y(),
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

  Reference hubReferenceLocked(const ros::Time& now) {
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
    reference.detail = "immutable target id=" +
                       std::to_string(accepted_hub_identity_.seq);

    const double yaw_error =
        std::abs(wc::wrapAngle(accepted_hub_yaw_ - odom_yaw_));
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

  Reference bladeReferenceLocked(const ros::Time& now) {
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
      reference.velocity_map = wc::limitNorm(desired_velocity, speed_limit);
    }
    const Eigen::Vector3d look = blade_control_point_ - odom_position_;
    reference.desired_yaw_map =
        look.head<2>().norm() <= kVectorEpsilon
            ? odom_yaw_
            : wc::wrapAngle(std::atan2(look.y(), look.x()) +
                            blade_yaw_offset_);
    reference.has_yaw = true;
    reference.valid = true;
    reference.hard_hold = false;
    reference.position_error = distance;
    reference.source = "BLADE_TARGET";
    reference.detail = "blade=" + std::to_string(current_blade_id_);
    blade_reference_acquired_ = true;
    return reference;
  }

  Reference selectReferenceLocked(const ros::Time& now, const double dt) {
    if (mission_state_ == "TOWER_CLIMB") {
      return towerReferenceLocked(now, dt);
    }
    if (mission_state_ == "HUB_ALIGNMENT" ||
        mission_state_ == "HUB_DISTANCE_HOLD") {
      return hubReferenceLocked(now);
    }
    if (bladeActiveState(mission_state_)) {
      return bladeReferenceLocked(now);
    }
    Reference hold;
    hold.valid = true;
    hold.hard_hold = true;
    hold.source = mission_state_ + "_HOLD";
    hold.detail = "mission state requires zero velocity";
    return hold;
  }

  void reportBladeFaultLocked(const std::string& text) {
    if (blade_fault_reported_) {
      return;
    }
    std_msgs::String message;
    message.data = "epoch=" + std::to_string(epoch_) + " " + text;
    fault_pub_.publish(message);
    blade_fault_reported_ = true;
  }

  void publishReferenceValidityLocked(const bool valid, const ros::Time& now) {
    std_msgs::Bool valid_message;
    valid_message.data = valid;
    reference_valid_pub_.publish(valid_message);

    std_msgs::Header epoch_message;
    if (valid && have_epoch_) {
      epoch_message.seq = epoch_;
      epoch_message.stamp = now;
      epoch_message.frame_id = mission_state_;
    }
    reference_epoch_pub_.publish(epoch_message);
  }

  void publishReadyLocked(const bool ready) {
    std_msgs::Bool message;
    message.data = ready;
    ready_pub_.publish(message);
  }

  void publishCommandLocked(const Reference& reference, const double dt,
                            const bool force_hold) {
    geometry_msgs::Twist message;
    if (force_hold || reference.hard_hold || !reference.valid) {
      last_command_linear_.setZero();
      last_command_yaw_rate_ = 0.0;
      command_pub_.publish(message);
      return;
    }

    Eigen::Vector3d desired = wc::rotateZ(reference.velocity_map,
                                          map_to_output_yaw_);
    Eigen::Vector2d horizontal = desired.head<2>();
    horizontal = wc::limitNorm(horizontal, max_horizontal_speed_);
    desired.x() = horizontal.x();
    desired.y() = horizontal.y();
    desired.z() = wc::clamp(desired.z(), -max_vertical_speed_,
                            max_vertical_speed_);
    desired = wc::limitNorm(desired, max_linear_speed_);
    if (!finiteVector(desired)) {
      last_command_linear_.setZero();
      last_command_yaw_rate_ = 0.0;
      command_pub_.publish(message);
      return;
    }
    last_command_linear_ = wc::rateLimitVector(
        last_command_linear_, desired, max_linear_acceleration_, dt);

    double desired_yaw_rate = 0.0;
    if (reference.has_yaw && finiteScalar(reference.desired_yaw_map) &&
        finiteScalar(odom_yaw_)) {
      desired_yaw_rate = wc::clamp(
          yaw_kp_ * wc::wrapAngle(reference.desired_yaw_map - odom_yaw_),
          -max_yaw_rate_, max_yaw_rate_);
    }
    last_command_yaw_rate_ = wc::rateLimitScalar(
        last_command_yaw_rate_, desired_yaw_rate, max_yaw_acceleration_, dt);

    message.linear.x = last_command_linear_.x();
    message.linear.y = last_command_linear_.y();
    message.linear.z = last_command_linear_.z();
    message.angular.z = last_command_yaw_rate_;
    command_pub_.publish(message);
  }

  void publishStatusLocked(const std::string& phase, const std::string& detail,
                           const ros::Time& now, const bool force = false,
                           const Reference* reference = nullptr) {
    if (!force && !last_status_time_.isZero() &&
        (now - last_status_time_).toSec() < status_period_) {
      return;
    }
    last_status_time_ = now;
    std::ostringstream stream;
    stream << "Unified Velocity Controller\n"
           << "phase: " << phase << "\n"
           << "mission: " << (have_epoch_ ? mission_state_ : "<none>")
           << "\n"
           << "epoch: " << (have_epoch_ ? std::to_string(epoch_) : "--")
           << "\n"
           << "blade: " << current_blade_id_ << "\n"
           << "output: " << command_topic_ << "\n"
           << "command xyz/yaw_rate: " << last_command_linear_.x() << " "
           << last_command_linear_.y() << " " << last_command_linear_.z()
           << " / " << last_command_yaw_rate_ << "\n";
    if (reference != nullptr) {
      stream << "source: " << reference->source << "\n"
             << "position_error: " << reference->position_error << "\n";
    }
    stream << "detail: " << detail;
    std_msgs::String message;
    message.data = stream.str();
    status_pub_.publish(message);
    if (dashboard_enabled_) {
      renderDashboardLocked(phase, detail, now, reference);
    } else {
      ROS_INFO_STREAM_THROTTLE(1.0, "[UNIFIED_VELOCITY_CPP] " << phase << " "
                                                                 << detail);
    }
  }

  void initializeDashboard() {
    if (!status_dashboard_requested_) {
      return;
    }
    dashboard_fd_ = ::open("/dev/tty", O_WRONLY | O_CLOEXEC);
    if (dashboard_fd_ < 0 || !::isatty(dashboard_fd_)) {
      if (dashboard_fd_ >= 0) {
        ::close(dashboard_fd_);
        dashboard_fd_ = -1;
      }
      return;
    }
    dashboard_enabled_ = true;
  }

  void closeDashboard() {
    if (dashboard_fd_ < 0) {
      return;
    }
    const std::string finish = "\033[0m\n";
    (void)::write(dashboard_fd_, finish.data(), finish.size());
    ::close(dashboard_fd_);
    dashboard_fd_ = -1;
    dashboard_enabled_ = false;
  }

  int dashboardColumns() const {
    struct winsize size {};
    if (dashboard_fd_ >= 0 &&
        ::ioctl(dashboard_fd_, TIOCGWINSZ, &size) == 0 && size.ws_col > 0) {
      return std::max(76, std::min(132, static_cast<int>(size.ws_col)));
    }
    return 104;
  }

  static std::string dashboardNumber(const double value,
                                     const int precision = 3) {
    if (!finiteScalar(value)) {
      return "--";
    }
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
  }

  static std::string dashboardClip(const std::string& text,
                                   const std::size_t width) {
    if (text.size() <= width) {
      return text;
    }
    if (width <= 3) {
      return text.substr(0, width);
    }
    return text.substr(0, width - 3) + "...";
  }

  void renderDashboardLocked(const std::string& phase,
                             const std::string& detail,
                             const ros::Time& now,
                             const Reference* reference) {
    if (!dashboard_enabled_ || dashboard_fd_ < 0) {
      return;
    }
    const int columns = dashboardColumns();
    const std::size_t inner = static_cast<std::size_t>(columns - 2);
    std::vector<std::string> lines;
    auto row = [&lines, inner](const std::string& raw) {
      const std::string content = dashboardClip(raw, inner);
      lines.emplace_back("|" + content +
                         std::string(inner - content.size(), ' ') + "|");
    };
    auto separator = [&lines, inner]() {
      lines.emplace_back("+" + std::string(inner, '-') + "+");
    };

    const bool odom_online = odomFreshLocked(now);
    const bool mavros_online = have_mavros_state_ && mavros_state_.connected;
    const std::string source = reference == nullptr ? "--" : reference->source;
    const double error = reference == nullptr
                             ? std::numeric_limits<double>::quiet_NaN()
                             : reference->position_error;

    separator();
    row("WTB UNIFIED VELOCITY CONTROLLER  /  LIVE STATUS");
    separator();
    row("ODOM: " + std::string(odom_online ? "ONLINE" : "WAITING") +
        "    MAVROS: " + (mavros_online ? "ONLINE" : "WAITING") +
        "    MODE: " +
        (have_mavros_state_ ? mavros_state_.mode : std::string("--")) +
        "    ARMED: " +
        (have_mavros_state_ ? (mavros_state_.armed ? "YES" : "NO") : "--"));
    row("POSITION  X: " +
        dashboardNumber(have_odom_ ? odom_position_.x()
                                   : std::numeric_limits<double>::quiet_NaN()) +
        "    Y: " +
        dashboardNumber(have_odom_ ? odom_position_.y()
                                   : std::numeric_limits<double>::quiet_NaN()) +
        "    Z: " +
        dashboardNumber(have_odom_ ? odom_position_.z()
                                   : std::numeric_limits<double>::quiet_NaN()) +
        "    YAW: " +
        dashboardNumber(have_odom_ ? odom_yaw_
                                   : std::numeric_limits<double>::quiet_NaN()));
    row("COMMAND   X: " + dashboardNumber(last_command_linear_.x()) +
        "    Y: " + dashboardNumber(last_command_linear_.y()) +
        "    Z: " + dashboardNumber(last_command_linear_.z()) +
        "    YAW_RATE: " + dashboardNumber(last_command_yaw_rate_));
    separator();
    row("MISSION: " + (have_epoch_ ? mission_state_ : std::string("--")) +
        "    BLADE: " + std::to_string(current_blade_id_) +
        "    EPOCH: " +
        (have_epoch_ ? std::to_string(epoch_) : std::string("--")));
    row("PHASE: " + phase + "    CONTROL: " + source +
        "    ERROR: " + dashboardNumber(error));
    row("DETAIL: " + detail);
    separator();
    row("OUTPUT: " + command_topic_);
    row("Ctrl-C to stop; safety HOLD publishes zero velocity.");
    separator();

    std::ostringstream output;
    output << "\033[H\033[2J";
    for (const std::string& line : lines) {
      output << line << '\n';
    }
    const std::string rendered = output.str();
    const ssize_t written =
        ::write(dashboard_fd_, rendered.data(), rendered.size());
    if (written < 0) {
      ::close(dashboard_fd_);
      dashboard_fd_ = -1;
      dashboard_enabled_ = false;
    }
  }

  bool serviceRequestDueLocked(const ros::Time& now) {
    if (last_service_request_.isZero() ||
        (now - last_service_request_).toSec() >= service_retry_period_) {
      last_service_request_ = now;
      return true;
    }
    return false;
  }

  void requestOffboardLocked(const ros::Time& now) {
    if (!auto_offboard_ || !serviceRequestDueLocked(now)) {
      return;
    }
    mavros_msgs::SetMode service;
    service.request.base_mode = 0;
    service.request.custom_mode = "OFFBOARD";
    if (!set_mode_client_.call(service) || !service.response.mode_sent) {
      ROS_WARN_THROTTLE(1.0,
                        "[UNIFIED_VELOCITY_CPP] OFFBOARD request rejected");
    }
  }

  void requestArmLocked(const ros::Time& now) {
    if (!auto_arm_ || !serviceRequestDueLocked(now)) {
      return;
    }
    mavros_msgs::CommandBool service;
    service.request.value = true;
    if (!arm_client_.call(service) || !service.response.success) {
      ROS_WARN_THROTTLE(1.0,
                        "[UNIFIED_VELOCITY_CPP] arm request rejected");
    }
  }

  void timerCallback(const ros::TimerEvent&) {
    std::lock_guard<std::mutex> lock(mutex_);
    const ros::Time now = ros::Time::now();
    double dt = (now - last_loop_time_).toSec();
    if (!finiteScalar(dt) || dt <= 0.0 || dt > 0.5) {
      dt = 1.0 / control_rate_;
    }
    last_loop_time_ = now;

    const bool vehicle_ready = vehicleInputsReadyLocked(now);
    publishReadyLocked(vehicle_ready);
    const bool hub_reference_valid =
        have_epoch_ && hubState(mission_state_) && hubTargetFreshLocked(now);
    publishReferenceValidityLocked(hub_reference_valid, now);

    Reference hold;
    hold.source = "SAFETY_HOLD";
    hold.detail = "no authorized command";
    if (!have_epoch_) {
      publishCommandLocked(hold, dt, true);
      publishStatusLocked("WAITING", "no FSM epoch", now);
      return;
    }
    if (authority_phase_ == "PREPARE_HOLD") {
      publishCommandLocked(hold, dt, true);
      if ((now - authority_phase_started_).toSec() < authority_hold_time_) {
        publishStatusLocked("PREPARE_HOLD", "epoch handover", now);
        return;
      }
      authority_phase_ = "ACTIVE";
      authority_phase_started_ = now;
    }
    if (!vehicle_ready) {
      publishCommandLocked(hold, dt, true);
      publishStatusLocked("SAFETY_HOLD", "vehicle inputs stale", now);
      return;
    }

    const double epoch_runtime = (now - epoch_received_).toSec();
    if (require_mavros_ && epoch_runtime < prestream_duration_) {
      publishCommandLocked(hold, dt, true);
      publishStatusLocked("PRESTREAM", "publishing zero velocity", now);
      return;
    }
    if (require_mavros_ && require_offboard_ &&
        mavros_state_.mode != "OFFBOARD") {
      publishCommandLocked(hold, dt, true);
      requestOffboardLocked(now);
      publishStatusLocked("WAITING_OFFBOARD", "PX4 mode gate", now);
      return;
    }
    if (require_mavros_ && require_armed_ && !mavros_state_.armed) {
      publishCommandLocked(hold, dt, true);
      requestArmLocked(now);
      publishStatusLocked("WAITING_ARM", "PX4 arm gate", now);
      return;
    }

    const Reference reference = selectReferenceLocked(now, dt);
    publishCommandLocked(reference, dt,
                         !reference.valid || reference.hard_hold);
    publishStatusLocked(reference.valid && !reference.hard_hold ? "ACTIVE"
                                                                : "HOLD",
                        reference.detail, now, false, &reference);
  }

  void watchdogCallback(const ros::WallTimerEvent&) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_odom_ ||
        (ros::WallTime::now() - odom_received_wall_).toSec() <=
            stale_timeout_) {
      return;
    }
    geometry_msgs::Twist zero;
    command_pub_.publish(zero);
    last_command_linear_.setZero();
    last_command_yaw_rate_ = 0.0;
    if (!watchdog_holding_) {
      publishReferenceValidityLocked(false, ros::Time::now());
      publishStatusLocked("WATCHDOG_HOLD", "odometry receive stream stopped",
                          ros::Time::now(), true);
      ROS_ERROR("[UNIFIED_VELOCITY_CPP] wall-time watchdog forced zero velocity");
      watchdog_holding_ = true;
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  std::mutex mutex_;

  double control_rate_{30.0};
  double stale_timeout_{1.0};
  double authority_hold_time_{0.2};
  double status_period_{0.2};
  bool status_dashboard_requested_{true};
  bool dashboard_enabled_{false};
  int dashboard_fd_{-1};
  double map_to_output_yaw_deg_{0.0};
  double map_to_output_yaw_{0.0};
  double max_horizontal_speed_{0.8};
  double max_vertical_speed_{1.0};
  double max_linear_speed_{1.2};
  double max_linear_acceleration_{1.5};
  double yaw_kp_{1.2};
  double max_yaw_rate_{0.6};
  double max_yaw_acceleration_{1.2};

  bool require_mavros_{true};
  bool require_offboard_{true};
  bool require_armed_{true};
  bool auto_offboard_{true};
  bool auto_arm_{false};
  double prestream_duration_{1.0};
  double service_retry_period_{1.0};

  bool front_plane_enabled_{true};
  double front_min_range_{2.0};
  double front_max_range_{40.0};
  double front_half_width_{6.0};
  double front_z_window_{5.0};
  double front_nearest_slab_{1.2};
  int front_min_points_{20};
  double front_min_normal_alignment_{0.45};
  double surface_distance_{15.0};
  double distance_deadband_{0.25};
  double min_surface_distance_{5.0};
  double tower_kp_{0.35};
  double tower_ki_{0.0};
  double tower_kd_{0.08};
  double tower_integral_limit_{3.0};
  bool x_hold_enabled_{true};
  double x_hold_kp_{0.25};
  double x_hold_deadband_{0.05};
  double max_x_hold_speed_{0.25};
  double tangent_kp_{0.20};
  double ascend_speed_{1.0};

  double hub_position_kp_{0.30};
  double hub_position_deadband_{0.20};
  double hub_arrival_yaw_tolerance_deg_{5.0};
  double hub_arrival_yaw_tolerance_{5.0 * kPi / 180.0};
  double hub_arrival_hold_time_{0.5};
  double hub_ack_repeat_period_{0.5};
  int target_confirmations_{3};
  double same_id_position_tolerance_{0.01};
  double same_id_yaw_tolerance_deg_{0.1};

  double blade_position_kp_{0.60};
  double blade_arrival_radius_{0.30};
  double blade_yaw_offset_deg_{0.0};
  double blade_yaw_offset_{0.0};
  double blade_points_timeout_{1.0};
  double blade_max_target_distance_{25.0};

  std::string command_topic_;
  std::string odom_topic_;
  std::string local_pose_topic_;
  std::string mavros_state_topic_;
  std::string tower_reference_topic_;
  std::string front_cloud_topic_;
  std::string target_pose_topic_;
  std::string target_identity_topic_;
  std::string target_ready_topic_;
  std::string target_reached_topic_;
  std::string active_points_topic_;
  std::string active_speed_topic_;
  std::string fsm_epoch_topic_;
  std::string current_blade_topic_;
  std::string reference_valid_topic_;
  std::string reference_epoch_topic_;
  std::string ready_topic_;
  std::string status_topic_;
  std::string fault_topic_;
  std::string set_mode_service_;
  std::string arm_service_;

  bool have_odom_{false};
  Eigen::Vector3d odom_position_{Eigen::Vector3d::Zero()};
  double odom_yaw_{0.0};
  std::string odom_frame_;
  ros::Time odom_received_;
  ros::WallTime odom_received_wall_;
  bool watchdog_holding_{false};
  bool have_local_pose_{false};
  Eigen::Vector3d local_position_{Eigen::Vector3d::Zero()};
  double local_yaw_{0.0};
  ros::Time local_pose_received_;
  bool have_mavros_state_{false};
  mavros_msgs::State mavros_state_;

  bool have_tower_reference_{false};
  Eigen::Vector3d tower_reference_{Eigen::Vector3d::Zero()};
  std::string tower_reference_frame_;
  ros::Time tower_reference_received_;
  bool have_front_cloud_{false};
  sensor_msgs::PointCloud2 front_cloud_;
  ros::Time front_cloud_received_;
  Pid distance_pid_;
  bool have_x_reference_{false};
  double x_reference_{0.0};
  bool have_side_unit_{false};
  Eigen::Vector2d side_unit_{Eigen::Vector2d::Zero()};

  bool target_ready_{false};
  bool have_target_identity_{false};
  std_msgs::Header target_identity_;
  bool have_target_pose_{false};
  geometry_msgs::PoseStamped target_pose_;
  bool have_hub_candidate_{false};
  std_msgs::Header hub_candidate_identity_;
  Eigen::Vector3d hub_candidate_position_{Eigen::Vector3d::Zero()};
  double hub_candidate_yaw_{0.0};
  int hub_candidate_confirmations_{0};
  bool have_accepted_hub_target_{false};
  std_msgs::Header accepted_hub_identity_;
  Eigen::Vector3d accepted_hub_position_{Eigen::Vector3d::Zero()};
  double accepted_hub_yaw_{0.0};
  ros::Time accepted_hub_received_;
  ros::Time hub_arrival_started_;
  ros::Time last_hub_ack_time_;

  bool have_blade_points_{false};
  Eigen::Vector3d blade_control_point_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d blade_flight_point_{Eigen::Vector3d::Zero()};
  std::string blade_points_frame_;
  ros::Time blade_points_stamp_;
  ros::Time blade_points_received_;
  uint32_t blade_points_epoch_{0};
  bool have_active_blade_speed_{false};
  double active_blade_speed_{0.0};
  bool blade_reference_acquired_{false};
  bool blade_fault_reported_{false};

  bool have_epoch_{false};
  uint32_t epoch_{0};
  std::string mission_state_;
  ros::Time epoch_entered_;
  ros::Time epoch_received_;
  std::string authority_phase_{"WAITING"};
  ros::Time authority_phase_started_;
  int current_blade_id_{1};

  Eigen::Vector3d last_command_linear_{Eigen::Vector3d::Zero()};
  double last_command_yaw_rate_{0.0};
  ros::Time last_loop_time_;
  ros::Time last_status_time_;
  ros::Time last_service_request_;

  ros::Publisher command_pub_;
  ros::Publisher reference_valid_pub_;
  ros::Publisher reference_epoch_pub_;
  ros::Publisher target_reached_pub_;
  ros::Publisher ready_pub_;
  ros::Publisher status_pub_;
  ros::Publisher fault_pub_;
  ros::Subscriber odom_sub_;
  ros::Subscriber local_pose_sub_;
  ros::Subscriber mavros_state_sub_;
  ros::Subscriber tower_reference_sub_;
  ros::Subscriber front_cloud_sub_;
  ros::Subscriber target_pose_sub_;
  ros::Subscriber target_identity_sub_;
  ros::Subscriber target_ready_sub_;
  ros::Subscriber active_points_sub_;
  ros::Subscriber active_speed_sub_;
  ros::Subscriber fsm_epoch_sub_;
  ros::Subscriber blade_id_sub_;
  ros::ServiceClient set_mode_client_;
  ros::ServiceClient arm_client_;
  ros::Timer timer_;
  ros::WallTimer watchdog_timer_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "unified_velocity_controller_node");
  UnifiedVelocityControllerNode node;
  ros::spin();
  return 0;
}
