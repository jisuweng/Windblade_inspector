#include "wtb_control/controller_node.hpp"

#include <algorithm>
#include <limits>
#include <sstream>

#include <geometry_msgs/Twist.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <std_msgs/String.h>

#include "wtb_control/control_math.hpp"
#include "wtb_control/control_health.hpp"
#include "wtb_control/controller_utils.hpp"
#include "wtb_control/mission_status_wire.hpp"

namespace wtb_control {

ControllerNode::ControllerNode()
    : nh_(), private_nh_("~"), control_manager_(&command_limiter_) {
  loadParameters(private_nh_);
  dashboard_.initialize(status_dashboard_requested_);
  ControlManagerConfig manager_config;
  manager_config.authority_hold_duration = authority_hold_time_;
  manager_config.tower.stale_timeout = stale_timeout_;
  manager_config.tower.front_plane_enabled = front_plane_enabled_;
  manager_config.tower.front_min_range = front_min_range_;
  manager_config.tower.front_max_range = front_max_range_;
  manager_config.tower.front_half_width = front_half_width_;
  manager_config.tower.front_z_window = front_z_window_;
  manager_config.tower.front_nearest_slab = front_nearest_slab_;
  manager_config.tower.front_min_points = front_min_points_;
  manager_config.tower.front_min_normal_alignment =
      front_min_normal_alignment_;
  manager_config.tower.surface_distance = surface_distance_;
  manager_config.tower.distance_deadband = distance_deadband_;
  manager_config.tower.min_surface_distance = min_surface_distance_;
  manager_config.tower.tower_kp = tower_kp_;
  manager_config.tower.tower_ki = tower_ki_;
  manager_config.tower.tower_kd = tower_kd_;
  manager_config.tower.tower_integral_limit = tower_integral_limit_;
  manager_config.tower.x_hold_enabled = x_hold_enabled_;
  manager_config.tower.x_hold_kp = x_hold_kp_;
  manager_config.tower.x_hold_deadband = x_hold_deadband_;
  manager_config.tower.max_x_hold_speed = max_x_hold_speed_;
  manager_config.tower.tangent_kp = tangent_kp_;
  manager_config.tower.ascend_speed = ascend_speed_;
  manager_config.tower.max_horizontal_speed = max_horizontal_speed_;

  manager_config.hub.stale_timeout = stale_timeout_;
  manager_config.hub.position_kp = hub_position_kp_;
  manager_config.hub.position_deadband = hub_position_deadband_;
  manager_config.hub.arrival_yaw_tolerance = hub_arrival_yaw_tolerance_;
  manager_config.hub.arrival_hold_time = hub_arrival_hold_time_;
  manager_config.hub.ack_repeat_period = hub_ack_repeat_period_;
  manager_config.hub.target_confirmations = target_confirmations_;
  manager_config.hub.same_id_position_tolerance =
      same_id_position_tolerance_;
  manager_config.hub.same_id_yaw_tolerance =
      same_id_yaw_tolerance_deg_ * kPi / 180.0;

  manager_config.blade.position_kp = blade_position_kp_;
  manager_config.blade.arrival_radius = blade_arrival_radius_;
  manager_config.blade.yaw_offset = blade_yaw_offset_;
  manager_config.blade.points_timeout = blade_points_timeout_;
  manager_config.blade.max_target_distance = blade_max_target_distance_;
  manager_config.blade.max_linear_speed = max_linear_speed_;
  control_manager_.configure(manager_config);

  CommandLimiterConfig limiter_config;
  limiter_config.map_to_output_yaw = map_to_output_yaw_;
  limiter_config.max_horizontal_speed = max_horizontal_speed_;
  limiter_config.max_vertical_speed = max_vertical_speed_;
  limiter_config.max_linear_speed = max_linear_speed_;
  limiter_config.max_linear_acceleration = max_linear_acceleration_;
  limiter_config.yaw_kp = yaw_kp_;
  limiter_config.max_yaw_rate = max_yaw_rate_;
  limiter_config.max_yaw_acceleration = max_yaw_acceleration_;
  command_limiter_.configure(limiter_config);

  command_pub_ = nh_.advertise<geometry_msgs::Twist>(command_topic_, 1);
  reference_valid_pub_ =
      nh_.advertise<std_msgs::Bool>(reference_valid_topic_, 1, true);
  reference_epoch_pub_ =
      nh_.advertise<std_msgs::Header>(reference_epoch_topic_, 1, true);
  target_reached_pub_ =
      nh_.advertise<std_msgs::Header>(target_reached_topic_, 1);
  ready_pub_ = nh_.advertise<std_msgs::Bool>(ready_topic_, 1, true);
  control_health_pub_ =
      nh_.advertise<wtb_interfaces::ControlHealth>("/wtb/control/health", 1);
  status_pub_ = nh_.advertise<std_msgs::String>(status_topic_, 1, true);
  fault_pub_ = nh_.advertise<std_msgs::String>(fault_topic_, 10);

  odom_sub_ =
      nh_.subscribe(odom_topic_, 1, &ControllerNode::odomCallback, this);
  local_pose_sub_ = nh_.subscribe(
      local_pose_topic_, 1, &ControllerNode::localPoseCallback, this);
  mavros_state_sub_ = nh_.subscribe(
      mavros_state_topic_, 1, &ControllerNode::mavrosStateCallback, this);
  tower_reference_sub_ = nh_.subscribe(
      tower_reference_topic_, 1, &ControllerNode::towerReferenceCallback, this);
  front_cloud_sub_ = nh_.subscribe(
      front_cloud_topic_, 1, &ControllerNode::frontCloudCallback, this);
  target_pose_sub_ = nh_.subscribe(
      target_pose_topic_, 1, &ControllerNode::targetPoseCallback, this);
  target_identity_sub_ = nh_.subscribe(target_identity_topic_, 1,
                                       &ControllerNode::targetIdentityCallback,
                                       this);
  target_ready_sub_ = nh_.subscribe(
      target_ready_topic_, 1, &ControllerNode::targetReadyCallback, this);
  active_points_sub_ = nh_.subscribe(
      active_points_topic_, 1, &ControllerNode::activePointsCallback, this);
  active_speed_sub_ = nh_.subscribe(
      active_speed_topic_, 1, &ControllerNode::activeSpeedCallback, this);
  mission_status_sub_ = nh_.subscribe(
      mission_status_topic_, 1, &ControllerNode::missionStatusCallback, this);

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
      &ControllerNode::timerCallback, this);
  watchdog_timer_ = nh_.createWallTimer(
      ros::WallDuration(0.1), &ControllerNode::watchdogCallback, this);

  if (!dashboard_.enabled()) {
    ROS_INFO_STREAM("[CONTROLLER_CPP] started; sole motion output="
                    << command_topic_ << " rate=" << control_rate_ << "Hz");
  }
}

ControllerNode::~ControllerNode() {
  geometry_msgs::Twist zero;
  for (int index = 0; index < 10; ++index) {
    command_pub_.publish(zero);
    ros::WallDuration(0.02).sleep();
  }
}

void ControllerNode::odomCallback(
    const nav_msgs::Odometry::ConstPtr& message) {
  const Eigen::Vector3d position = pointVector(message->pose.pose.position);
  const double yaw = yawFromQuaternion(message->pose.pose.orientation);
  const std::string frame = normalizedFrame(message->header.frame_id);
  if (!finiteVector(position) || !finiteScalar(yaw) || frame.empty()) {
    ROS_ERROR_THROTTLE(1.0, "[CONTROLLER_CPP] rejected invalid WTB odom");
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
  const ros::Time acceptance_time = ros::Time::now();
  control_manager_.tryAcceptHubTarget(vehicleSnapshotLocked(acceptance_time),
                                      acceptance_time);
}

void ControllerNode::localPoseCallback(
    const geometry_msgs::PoseStamped::ConstPtr& message) {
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

void ControllerNode::mavrosStateCallback(
    const mavros_msgs::State::ConstPtr& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  mavros_state_ = *message;
  have_mavros_state_ = true;
}

void ControllerNode::towerReferenceCallback(
    const geometry_msgs::PointStamped::ConstPtr& message) {
  const Eigen::Vector3d reference = pointVector(message->point);
  const std::string frame = normalizedFrame(message->header.frame_id);
  if (!finiteVector(reference) || frame.empty()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  control_manager_.updateTowerReference(reference, frame, ros::Time::now());
}

void ControllerNode::frontCloudCallback(
    const sensor_msgs::PointCloud2::ConstPtr& message) {
  const std::string frame = normalizedFrame(message->header.frame_id);
  if (frame.empty()) {
    return;
  }
  sensor_msgs::PointCloud2 cloud = *message;
  cloud.header.frame_id = frame;
  std::lock_guard<std::mutex> lock(mutex_);
  control_manager_.updateFrontCloud(cloud, ros::Time::now());
}

void ControllerNode::targetReadyCallback(
    const std_msgs::Bool::ConstPtr& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  const ros::Time now = ros::Time::now();
  control_manager_.setHubTargetReady(message->data,
                                     vehicleSnapshotLocked(now), now);
}

void ControllerNode::targetIdentityCallback(
    const std_msgs::Header::ConstPtr& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::string frame = normalizedFrame(message->frame_id);
  if (message->seq == 0 || message->stamp.isZero() || frame.empty()) {
    control_manager_.invalidateHubTargetIdentity();
    return;
  }
  const ros::Time now = ros::Time::now();
  control_manager_.updateHubTargetIdentity(
      message->seq, message->stamp, frame, vehicleSnapshotLocked(now), now);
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
  const ros::Time now = ros::Time::now();
  control_manager_.updateHubTargetPose(position, yaw, message->header.stamp,
                                       frame, vehicleSnapshotLocked(now), now);
}

void ControllerNode::activePointsCallback(
    const wtb_interfaces::ActivePointPair::ConstPtr& message) {
  const std::string frame = normalizedFrame(message->header.frame_id);
  if (frame.empty() || message->header.stamp.isZero()) {
    return;
  }
  const Eigen::Vector3d observation = pointVector(message->observation_point);
  const Eigen::Vector3d flight = pointVector(message->flight_point);
  if (!finiteVector(observation) || !finiteVector(flight)) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  control_manager_.updateBladeActivePoints(
      observation, flight, frame, message->header.stamp, ros::Time::now());
}

void ControllerNode::activeSpeedCallback(
    const std_msgs::Float32::ConstPtr& message) {
  if (!finiteScalar(message->data) || message->data <= 0.0) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  control_manager_.updateBladeActiveSpeed(message->data);
}

void ControllerNode::missionStatusCallback(
    const wtb_interfaces::MissionStatus::ConstPtr& message) {
  DecodedMissionStatus status;
  if (!decodeMissionStatus(*message, &status)) {
    ROS_ERROR_THROTTLE(1.0,
                       "[CONTROLLER_CPP] rejected invalid mission status");
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const AuthorityTransitionResult transition =
      control_manager_.updateMissionAuthority(status, ros::Time::now());
  if (transition.update == MissionAuthorityUpdate::REJECT_OLDER) {
    ROS_WARN_THROTTLE(1.0, "[CONTROLLER_CPP] ignored older mission status");
    return;
  }

  hierarchy_mission_state_ = status.mission_state;
  hierarchy_hub_state_ = status.hub_state;
  hierarchy_blade_state_ = status.blade_state;
  hierarchy_blade_segment_ = status.blade_segment;
  hierarchy_fault_reason_ = status.fault_reason;
  if (!status.fault_detail.empty()) {
    hierarchy_fault_reason_ += ": " + status.fault_detail;
  }

  if (transition.update == MissionAuthorityUpdate::UNCHANGED) {
    return;
  }

  if (!dashboard_.enabled()) {
    ROS_WARN_STREAM("[CONTROLLER_CPP] authority epoch="
                    << control_manager_.epoch()
                    << " state=" << control_manager_.missionState()
                    << " -> PREPARE_HOLD");
  }
}

bool ControllerNode::ageFresh(const ros::Time& now,
                              const ros::Time& received,
                              const double timeout) const {
  if (received.isZero()) {
    return false;
  }
  const double age = (now - received).toSec();
  return age >= -0.1 && age <= timeout;
}

bool ControllerNode::odomFreshLocked(const ros::Time& now) const {
  return have_odom_ && ageFresh(now, odom_received_, stale_timeout_);
}

bool ControllerNode::vehicleInputsReadyLocked(const ros::Time& now) const {
  if (!odomFreshLocked(now)) {
    return false;
  }
  if (!require_mavros_) {
    return true;
  }
  return have_mavros_state_ && mavros_state_.connected && have_local_pose_ &&
         ageFresh(now, local_pose_received_, stale_timeout_);
}

VehicleStateSnapshot ControllerNode::vehicleSnapshotLocked(
    const ros::Time& now) const {
  VehicleStateSnapshot snapshot;
  snapshot.have_odom = have_odom_;
  snapshot.odom_fresh = odomFreshLocked(now);
  snapshot.odom_position = odom_position_;
  snapshot.odom_yaw = odom_yaw_;
  snapshot.odom_frame = odom_frame_;
  snapshot.odom_received = odom_received_;
  return snapshot;
}

void ControllerNode::publishReferenceValidityLocked(const bool valid,
                                                    const ros::Time& now) {
  std_msgs::Bool valid_message;
  valid_message.data = valid;
  reference_valid_pub_.publish(valid_message);

  std_msgs::Header epoch_message;
  if (valid && control_manager_.haveAuthority()) {
    epoch_message.seq = control_manager_.epoch();
    epoch_message.stamp = now;
    epoch_message.frame_id = control_manager_.missionState();
  }
  reference_epoch_pub_.publish(epoch_message);
}

void ControllerNode::publishReadyLocked(const bool ready) {
  std_msgs::Bool message;
  message.data = ready;
  ready_pub_.publish(message);
}

void ControllerNode::publishControlHealthLocked(const ros::Time& now,
                                                const bool ready) {
  control_health_pub_.publish(
      makeControlHealth(now, ready, have_mavros_state_, mavros_state_));
}

void ControllerNode::publishCommandLocked(const Reference& reference,
                                          const double dt,
                                          const bool force_hold) {
  const ControlCommand command =
      command_limiter_.compute(reference, odom_yaw_, dt, force_hold);
  geometry_msgs::Twist message;
  message.linear.x = command.linear.x();
  message.linear.y = command.linear.y();
  message.linear.z = command.linear.z();
  message.angular.z = command.yaw_rate;
  command_pub_.publish(message);
}

void ControllerNode::publishStatusLocked(const std::string& phase,
                                         const std::string& detail,
                                         const ros::Time& now,
                                         const bool force,
                                         const Reference* reference) {
  if (!force && !last_status_time_.isZero() &&
      (now - last_status_time_).toSec() < status_period_) {
    return;
  }
  last_status_time_ = now;
  std::ostringstream stream;
  stream << "Controller\n"
         << "phase: " << phase << "\n"
         << "mission: "
         << (control_manager_.haveAuthority()
                 ? control_manager_.missionState()
                 : "<none>")
         << "\n"
         << "epoch: "
         << (control_manager_.haveAuthority()
                 ? std::to_string(control_manager_.epoch())
                 : "--")
         << "\n"
         << "blade: " << control_manager_.currentBladeId() << "\n"
         << "output: " << command_topic_ << "\n"
         << "command xyz/yaw_rate: "
         << command_limiter_.lastCommandLinear().x() << " "
         << command_limiter_.lastCommandLinear().y() << " "
         << command_limiter_.lastCommandLinear().z() << " / "
         << command_limiter_.lastCommandYawRate() << "\n";
  if (reference != nullptr) {
    stream << "source: " << reference->source << "\n"
           << "position_error: " << reference->position_error << "\n";
  }
  stream << "detail: " << detail;
  std_msgs::String message;
  message.data = stream.str();
  status_pub_.publish(message);
  if (dashboard_.enabled()) {
    dashboard_.render(dashboardSnapshotLocked(phase, detail, now, reference));
  } else {
    ROS_INFO_STREAM_THROTTLE(1.0,
                             "[CONTROLLER_CPP] " << phase << " " << detail);
  }
}

DashboardSnapshot ControllerNode::dashboardSnapshotLocked(
    const std::string& phase, const std::string& detail,
    const ros::Time& now, const Reference* reference) const {
  DashboardSnapshot snapshot;
  snapshot.odom_online = odomFreshLocked(now);
  snapshot.mavros_online = have_mavros_state_ && mavros_state_.connected;
  snapshot.armed = mavros_state_.armed;
  snapshot.have_mavros_state = have_mavros_state_;
  snapshot.have_epoch = control_manager_.haveAuthority();
  if (have_odom_) {
    snapshot.position = odom_position_;
    snapshot.yaw = odom_yaw_;
  }
  snapshot.command = command_limiter_.lastCommandLinear();
  snapshot.yaw_rate = command_limiter_.lastCommandYawRate();
  snapshot.error = reference == nullptr
                       ? std::numeric_limits<double>::quiet_NaN()
                       : reference->position_error;
  snapshot.blade_id = control_manager_.currentBladeId();
  snapshot.epoch = control_manager_.epoch();
  snapshot.mode = have_mavros_state_ ? mavros_state_.mode : "--";
  snapshot.compatibility_state = control_manager_.haveAuthority()
                                     ? control_manager_.missionState()
                                     : "--";
  snapshot.mission_state = hierarchy_mission_state_;
  snapshot.hub_state = hierarchy_hub_state_;
  snapshot.blade_state = hierarchy_blade_state_;
  snapshot.blade_segment = hierarchy_blade_segment_;
  snapshot.fault_reason = hierarchy_fault_reason_;
  snapshot.phase = phase;
  snapshot.source = reference == nullptr ? "--" : reference->source;
  snapshot.detail = detail;
  snapshot.output_topic = command_topic_;
  return snapshot;
}

bool ControllerNode::serviceRequestDueLocked(const ros::Time& now) {
  if (last_service_request_.isZero() ||
      (now - last_service_request_).toSec() >= service_retry_period_) {
    last_service_request_ = now;
    return true;
  }
  return false;
}

void ControllerNode::requestOffboardLocked(const ros::Time& now) {
  if (!auto_offboard_ || !serviceRequestDueLocked(now)) {
    return;
  }
  mavros_msgs::SetMode service;
  service.request.base_mode = 0;
  service.request.custom_mode = "OFFBOARD";
  if (!set_mode_client_.call(service) || !service.response.mode_sent) {
    ROS_WARN_THROTTLE(1.0, "[CONTROLLER_CPP] OFFBOARD request rejected");
  }
}

void ControllerNode::requestArmLocked(const ros::Time& now) {
  if (!auto_arm_ || !serviceRequestDueLocked(now)) {
    return;
  }
  mavros_msgs::CommandBool service;
  service.request.value = true;
  if (!arm_client_.call(service) || !service.response.success) {
    ROS_WARN_THROTTLE(1.0, "[CONTROLLER_CPP] arm request rejected");
  }
}

void ControllerNode::timerCallback(const ros::TimerEvent&) {
  std::lock_guard<std::mutex> lock(mutex_);
  const ros::Time now = ros::Time::now();
  double dt = (now - last_loop_time_).toSec();
  if (!finiteScalar(dt) || dt <= 0.0 || dt > 0.5) {
    dt = 1.0 / control_rate_;
  }
  last_loop_time_ = now;

  const bool vehicle_ready = vehicleInputsReadyLocked(now);
  publishReadyLocked(vehicle_ready);
  publishControlHealthLocked(now, vehicle_ready);
  const VehicleStateSnapshot vehicle = vehicleSnapshotLocked(now);
  publishReferenceValidityLocked(control_manager_.referenceValid(vehicle, now),
                                 now);

  Reference hold;
  hold.source = "SAFETY_HOLD";
  hold.detail = "no authorized command";
  const ControlManagerResult authority =
      control_manager_.compute(vehicle, now, dt, false);
  if (!authority.authority_active) {
    publishCommandLocked(hold, dt, true);
    publishStatusLocked(authority.phase, authority.detail, now);
    return;
  }
  if (!vehicle_ready) {
    publishCommandLocked(hold, dt, true);
    publishStatusLocked("SAFETY_HOLD", "vehicle inputs stale", now);
    return;
  }

  const double epoch_runtime =
      (now - control_manager_.authorityReceived()).toSec();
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

  const ControlManagerResult result =
      control_manager_.compute(vehicle, now, dt, true);
  if (result.target_reached_ack_due) {
    std_msgs::Header message;
    message.seq = result.target_sequence;
    message.stamp = result.target_stamp;
    message.frame_id = result.target_frame;
    target_reached_pub_.publish(message);
  }
  if (result.blade_fault_due) {
    std_msgs::String message;
    message.data = "epoch=" + std::to_string(result.blade_fault_epoch) + " " +
                   result.blade_fault_text;
    fault_pub_.publish(message);
  }
  const Reference& reference = result.reference;
  publishCommandLocked(reference, dt, !reference.valid || reference.hard_hold);
  publishStatusLocked(reference.valid && !reference.hard_hold ? "ACTIVE"
                                                              : "HOLD",
                      reference.detail, now, false, &reference);
}

void ControllerNode::watchdogCallback(const ros::WallTimerEvent&) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_odom_ ||
      (ros::WallTime::now() - odom_received_wall_).toSec() <= stale_timeout_) {
    return;
  }
  geometry_msgs::Twist zero;
  command_pub_.publish(zero);
  command_limiter_.reset();
  if (!watchdog_holding_) {
    publishReferenceValidityLocked(false, ros::Time::now());
    publishStatusLocked("WATCHDOG_HOLD", "odometry receive stream stopped",
                        ros::Time::now(), true);
    ROS_ERROR("[CONTROLLER_CPP] wall-time watchdog forced zero velocity");
    watchdog_holding_ = true;
  }
}

}  // namespace wtb_control

int main(int argc, char** argv) {
  ros::init(argc, argv, "controller_node");
  wtb_control::ControllerNode node;
  ros::spin();
  return 0;
}
