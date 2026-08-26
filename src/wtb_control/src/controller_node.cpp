#include "wtb_control/controller_node.hpp"

#include <algorithm>
#include <limits>
#include <sstream>

#include <geometry_msgs/Twist.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <std_msgs/String.h>

#include "wtb_control/control_math.hpp"
#include "wtb_control/controller_utils.hpp"
#include "wtb_control/mission_status_wire.hpp"

namespace wtb_control {

ControllerNode::ControllerNode() : nh_(), private_nh_("~") {
  loadParameters(private_nh_);
  dashboard_.initialize(status_dashboard_requested_);
  TowerControllerConfig tower_config;
  tower_config.stale_timeout = stale_timeout_;
  tower_config.front_plane_enabled = front_plane_enabled_;
  tower_config.front_min_range = front_min_range_;
  tower_config.front_max_range = front_max_range_;
  tower_config.front_half_width = front_half_width_;
  tower_config.front_z_window = front_z_window_;
  tower_config.front_nearest_slab = front_nearest_slab_;
  tower_config.front_min_points = front_min_points_;
  tower_config.front_min_normal_alignment = front_min_normal_alignment_;
  tower_config.surface_distance = surface_distance_;
  tower_config.distance_deadband = distance_deadband_;
  tower_config.min_surface_distance = min_surface_distance_;
  tower_config.tower_kp = tower_kp_;
  tower_config.tower_ki = tower_ki_;
  tower_config.tower_kd = tower_kd_;
  tower_config.tower_integral_limit = tower_integral_limit_;
  tower_config.x_hold_enabled = x_hold_enabled_;
  tower_config.x_hold_kp = x_hold_kp_;
  tower_config.x_hold_deadband = x_hold_deadband_;
  tower_config.max_x_hold_speed = max_x_hold_speed_;
  tower_config.tangent_kp = tangent_kp_;
  tower_config.ascend_speed = ascend_speed_;
  tower_config.max_horizontal_speed = max_horizontal_speed_;
  tower_controller_.configure(tower_config);

  HubControllerConfig hub_config;
  hub_config.stale_timeout = stale_timeout_;
  hub_config.position_kp = hub_position_kp_;
  hub_config.position_deadband = hub_position_deadband_;
  hub_config.arrival_yaw_tolerance = hub_arrival_yaw_tolerance_;
  hub_config.arrival_hold_time = hub_arrival_hold_time_;
  hub_config.ack_repeat_period = hub_ack_repeat_period_;
  hub_config.target_confirmations = target_confirmations_;
  hub_config.same_id_position_tolerance = same_id_position_tolerance_;
  hub_config.same_id_yaw_tolerance =
      same_id_yaw_tolerance_deg_ * kPi / 180.0;
  hub_controller_.configure(hub_config);

  BladeControllerConfig blade_config;
  blade_config.position_kp = blade_position_kp_;
  blade_config.arrival_radius = blade_arrival_radius_;
  blade_config.yaw_offset = blade_yaw_offset_;
  blade_config.points_timeout = blade_points_timeout_;
  blade_config.max_target_distance = blade_max_target_distance_;
  blade_config.max_linear_speed = max_linear_speed_;
  blade_controller_.configure(blade_config);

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
  hub_controller_.tryAcceptTarget(vehicleSnapshotLocked(acceptance_time),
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
  tower_controller_.updateTowerReference(reference, frame, ros::Time::now());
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
  tower_controller_.updateFrontCloud(cloud, ros::Time::now());
}

void ControllerNode::targetReadyCallback(
    const std_msgs::Bool::ConstPtr& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  const ros::Time now = ros::Time::now();
  hub_controller_.setTargetReady(message->data, vehicleSnapshotLocked(now), now);
}

void ControllerNode::targetIdentityCallback(
    const std_msgs::Header::ConstPtr& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::string frame = normalizedFrame(message->frame_id);
  if (message->seq == 0 || message->stamp.isZero() || frame.empty()) {
    hub_controller_.invalidateTargetIdentity();
    return;
  }
  const ros::Time now = ros::Time::now();
  hub_controller_.updateTargetIdentity(message->seq, message->stamp, frame,
                                       vehicleSnapshotLocked(now), now);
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
  hub_controller_.updateTargetPose(position, yaw, message->header.stamp, frame,
                                   vehicleSnapshotLocked(now), now);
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
  const MissionAuthorityUpdate authority_update = classifyMissionAuthority(
      status, have_epoch_, epoch_, epoch_entered_, mission_state_);
  if (authority_update == MissionAuthorityUpdate::REJECT_OLDER) {
    ROS_WARN_THROTTLE(1.0, "[CONTROLLER_CPP] ignored older mission status");
    return;
  }

  current_blade_id_ = status.current_blade_id;
  hierarchy_mission_state_ = status.mission_state;
  hierarchy_hub_state_ = status.hub_state;
  hierarchy_blade_state_ = status.blade_state;
  hierarchy_blade_segment_ = status.blade_segment;
  hierarchy_fault_reason_ = status.fault_reason;
  if (!status.fault_detail.empty()) {
    hierarchy_fault_reason_ += ": " + status.fault_detail;
  }

  if (authority_update == MissionAuthorityUpdate::UNCHANGED) {
    return;
  }

  epoch_ = status.epoch;
  epoch_entered_ = status.state_entered_at;
  epoch_received_ = ros::Time::now();
  mission_state_ = status.compatibility_state;
  have_epoch_ = true;
  authority_phase_ = "PREPARE_HOLD";
  authority_phase_started_ = epoch_received_;
  command_limiter_.reset();
  tower_controller_.resetForAuthorityChange();
  hub_controller_.resetForAuthorityChange();
  blade_controller_.resetForAuthorityChange();
  if (mission_state_ == "TOWER_CLIMB") {
    tower_controller_.resetForTowerClimbEntry();
  }
  if (!dashboard_.enabled()) {
    ROS_WARN_STREAM("[CONTROLLER_CPP] authority epoch=" << epoch_
                    << " state=" << mission_state_ << " -> PREPARE_HOLD");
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

ControllerNode::Reference ControllerNode::selectReferenceLocked(
    const ros::Time& now, const double dt) {
  if (mission_state_ == "TOWER_CLIMB") {
    return tower_controller_.computeReference(vehicleSnapshotLocked(now), now,
                                              dt);
  }
  if (mission_state_ == "HUB_ALIGNMENT" ||
      mission_state_ == "HUB_DISTANCE_HOLD") {
    const HubControlResult result =
        hub_controller_.computeReference(vehicleSnapshotLocked(now), now);
    if (result.target_reached_ack_due) {
      std_msgs::Header message;
      message.seq = result.target_sequence;
      message.stamp = result.target_stamp;
      message.frame_id = result.target_frame;
      target_reached_pub_.publish(message);
    }
    return result.reference;
  }
  if (bladeActiveState(mission_state_)) {
    const BladeControlResult result = blade_controller_.computeReference(
        vehicleSnapshotLocked(now), now, epoch_, epoch_entered_,
        current_blade_id_);
    if (result.fault_due) {
      std_msgs::String message;
      message.data = "epoch=" + std::to_string(result.fault_epoch) + " " +
                     result.fault_text;
      fault_pub_.publish(message);
    }
    return result.reference;
  }
  Reference hold;
  hold.valid = true;
  hold.hard_hold = true;
  hold.source = mission_state_ + "_HOLD";
  hold.detail = "mission state requires zero velocity";
  return hold;
}

void ControllerNode::publishReferenceValidityLocked(const bool valid,
                                                    const ros::Time& now) {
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

void ControllerNode::publishReadyLocked(const bool ready) {
  std_msgs::Bool message;
  message.data = ready;
  ready_pub_.publish(message);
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
         << "mission: " << (have_epoch_ ? mission_state_ : "<none>") << "\n"
         << "epoch: " << (have_epoch_ ? std::to_string(epoch_) : "--")
         << "\n"
         << "blade: " << current_blade_id_ << "\n"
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
  snapshot.have_epoch = have_epoch_;
  if (have_odom_) {
    snapshot.position = odom_position_;
    snapshot.yaw = odom_yaw_;
  }
  snapshot.command = command_limiter_.lastCommandLinear();
  snapshot.yaw_rate = command_limiter_.lastCommandYawRate();
  snapshot.error = reference == nullptr
                       ? std::numeric_limits<double>::quiet_NaN()
                       : reference->position_error;
  snapshot.blade_id = current_blade_id_;
  snapshot.epoch = epoch_;
  snapshot.mode = have_mavros_state_ ? mavros_state_.mode : "--";
  snapshot.compatibility_state = have_epoch_ ? mission_state_ : "--";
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
  const bool hub_reference_valid =
      have_epoch_ && hubState(mission_state_) &&
      hub_controller_.targetFresh(vehicleSnapshotLocked(now), now);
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
