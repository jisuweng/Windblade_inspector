#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <string>

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Header.h>
#include <wtb_interfaces/ActivePointPair.h>
#include <wtb_interfaces/ControlHealth.h>
#include <wtb_interfaces/MissionStatus.h>
#include <wtb_interfaces/SafetyStatus.h>

#include "wtb_control/mission_status_wire.hpp"
#include "wtb_control/safety_monitor.hpp"

namespace wtb_control {
namespace {

bool finitePoint(const geometry_msgs::Point& point) {
  return std::isfinite(point.x) && std::isfinite(point.y) &&
         std::isfinite(point.z);
}

MissionState missionState(const std::string& state) {
  if (state == "WAIT_READY") return MissionState::WAIT_READY;
  if (state == "TOWER_CLIMB") return MissionState::TOWER_CLIMB;
  if (state == "HUB_PROCESS") return MissionState::HUB_PROCESS;
  if (state == "BLADE_INSPECTION") return MissionState::BLADE_INSPECTION;
  if (state == "FINISHED") return MissionState::FINISHED;
  if (state == "ERROR") return MissionState::ERROR;
  return MissionState::INIT;
}

HubState hubState(const std::string& state) {
  if (state == "WAIT_GEOMETRY") return HubState::WAIT_GEOMETRY;
  if (state == "ALIGN_TARGET") return HubState::ALIGN_TARGET;
  if (state == "HOLD_AND_REFINE") return HubState::HOLD_AND_REFINE;
  if (state == "COMPLETE") return HubState::COMPLETE;
  if (state == "FAILED") return HubState::FAILED;
  return HubState::INACTIVE;
}

BladeState bladeState(const std::string& state) {
  if (state == "WAIT_READY") return BladeState::WAIT_READY;
  if (state == "BUILD_BBOX") return BladeState::BUILD_BBOX;
  if (state == "EXECUTE_PATH") return BladeState::EXECUTE_PATH;
  if (state == "RETURN") return BladeState::RETURN;
  if (state == "COMPLETE") return BladeState::COMPLETE;
  if (state == "FAILED") return BladeState::FAILED;
  return BladeState::INACTIVE;
}

}  // namespace

class SafetyNode {
 public:
  SafetyNode() : monitor_(loadConfig()) {
    if (!nh_.getParam("inspection_mission_fsm_node/rate", rate_hz_)) {
      throw std::runtime_error(
          "missing inspection_mission_fsm_node/rate production parameter");
    }
    rate_hz_ = std::max(1.0, rate_hz_);

    status_pub_ =
        nh_.advertise<wtb_interfaces::SafetyStatus>("/wtb/safety/status", 1);
    mission_sub_ = nh_.subscribe("/wtb/mission/status", 1,
                                 &SafetyNode::missionCallback, this);
    odom_sub_ = nh_.subscribe("/wtb/odom", 1, &SafetyNode::odomCallback, this);
    current_cloud_world_sub_ = nh_.subscribe(
        "/wtb/current_cloud_world", 1,
        &SafetyNode::currentCloudWorldCallback, this);
    occupied_cloud_sub_ = nh_.subscribe(
        "/wtb/occupied_cloud", 1, &SafetyNode::occupiedCloudCallback, this);
    cloud_without_tower_sub_ = nh_.subscribe(
        "/wtb/cloud_without_tower", 1,
        &SafetyNode::cloudWithoutTowerCallback, this);
    control_health_sub_ = nh_.subscribe(
        "/wtb/control/health", 1, &SafetyNode::controlHealthCallback, this);
    reference_valid_sub_ = nh_.subscribe(
        "/wtb/control/reference_valid", 1,
        &SafetyNode::referenceValidCallback, this);
    reference_epoch_sub_ = nh_.subscribe(
        "/wtb/control/reference_epoch", 1,
        &SafetyNode::referenceEpochCallback, this);
    blade_target_sub_ = nh_.subscribe(
        "/wtb/blade_inspection/active_point_pair", 1,
        &SafetyNode::bladeTargetCallback, this);
    timer_ = nh_.createTimer(ros::Duration(1.0 / rate_hz_),
                             &SafetyNode::timerCallback, this);
  }

 private:
  SafetyMonitorConfig loadConfig() {
    SafetyMonitorConfig config;
    double controller_stale_timeout = 0.0;
    double mission_stale_timeout = 0.0;
    if (!nh_.getParam("controller_node/stale_timeout",
                      controller_stale_timeout) ||
        !nh_.getParam("inspection_mission_fsm_node/stale_timeout",
                      mission_stale_timeout) ||
        !nh_.getParam("inspection_mission_fsm_node/reference_epoch_grace",
                      config.hub_target_grace_s) ||
        !nh_.getParam("controller_node/blade_points_timeout",
                      config.blade_target_timeout_s) ||
        !nh_.getParam("controller_node/require_mavros",
                      config.production_requires_mavros) ||
        !nh_.getParam("controller_node/require_offboard",
                      config.production_requires_offboard)) {
      throw std::runtime_error(
          "missing production freshness or mode-requirement parameter");
    }
    if (controller_stale_timeout <= 0.0 || mission_stale_timeout <= 0.0 ||
        config.hub_target_grace_s < 0.0 ||
        config.blade_target_timeout_s <= 0.0) {
      throw std::runtime_error("invalid production freshness parameter");
    }
    config.odom_timeout_s = controller_stale_timeout;
    config.cloud_timeout_s = mission_stale_timeout;
    config.controller_timeout_s = controller_stale_timeout;
    config.hub_target_timeout_s = mission_stale_timeout;
    return config;
  }

  static FreshObservation observation(const double received_s,
                                      const double stamp_s = 0.0) {
    FreshObservation value;
    value.valid = true;
    value.received_s = received_s;
    value.stamp_s = stamp_s;
    return value;
  }

  void missionCallback(
      const wtb_interfaces::MissionStatus::ConstPtr& message) {
    DecodedMissionStatus decoded;
    if (!decodeMissionStatus(*message, &decoded)) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const MissionAuthorityUpdate update = classifyMissionAuthority(
        decoded, have_mission_, inputs_.authority_epoch,
        ros::Time(inputs_.authority_entered_s), inputs_.authority_state);
    if (update == MissionAuthorityUpdate::REJECT_OLDER) {
      return;
    }
    inputs_.mission_state = missionState(decoded.mission_state);
    inputs_.hub_state = hubState(decoded.hub_state);
    inputs_.blade_state = bladeState(decoded.blade_state);
    inputs_.authority_epoch = decoded.epoch;
    inputs_.authority_entered_s = decoded.state_entered_at.toSec();
    inputs_.authority_state = decoded.compatibility_state;
    have_mission_ = true;
  }

  void odomCallback(const nav_msgs::Odometry::ConstPtr& message) {
    if (message->header.frame_id.empty() ||
        !finitePoint(message->pose.pose.position)) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    inputs_.odom = observation(ros::Time::now().toSec());
  }

  void updateCloud(const sensor_msgs::PointCloud2& message,
                   FreshObservation* destination) {
    if (message.header.frame_id.empty()) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    *destination = observation(ros::Time::now().toSec());
  }

  void currentCloudWorldCallback(
      const sensor_msgs::PointCloud2::ConstPtr& message) {
    updateCloud(*message, &inputs_.current_cloud_world);
  }

  void occupiedCloudCallback(
      const sensor_msgs::PointCloud2::ConstPtr& message) {
    updateCloud(*message, &inputs_.occupied_cloud);
  }

  void cloudWithoutTowerCallback(
      const sensor_msgs::PointCloud2::ConstPtr& message) {
    updateCloud(*message, &inputs_.cloud_without_tower);
  }

  void controlHealthCallback(
      const wtb_interfaces::ControlHealth::ConstPtr& message) {
    if (message->header.stamp.isZero()) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    inputs_.controller_health = observation(
        ros::Time::now().toSec(), message->header.stamp.toSec());
    inputs_.mavros_connected = message->mavros_connected;
    inputs_.offboard = message->offboard;
  }

  void referenceValidCallback(const std_msgs::Bool::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    hub_reference_valid_ = message->data;
  }

  void referenceEpochCallback(const std_msgs::Header::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    inputs_.hub_target.valid = hub_reference_valid_ && message->seq > 0 &&
                               !message->stamp.isZero() &&
                               !message->frame_id.empty();
    inputs_.hub_target.received_s = ros::Time::now().toSec();
    inputs_.hub_target.stamp_s = message->stamp.toSec();
    inputs_.hub_target.authority_epoch = message->seq;
    inputs_.hub_target.authority_state = message->frame_id;
  }

  void bladeTargetCallback(
      const wtb_interfaces::ActivePointPair::ConstPtr& message) {
    if (message->header.frame_id.empty() || message->header.stamp.isZero() ||
        !finitePoint(message->flight_point) ||
        !finitePoint(message->observation_point)) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    TargetObservation target;
    target.valid = have_mission_ &&
                   inputs_.mission_state == MissionState::BLADE_INSPECTION &&
                   message->header.stamp.toSec() >
                       inputs_.authority_entered_s;
    target.received_s = ros::Time::now().toSec();
    target.stamp_s = message->header.stamp.toSec();
    target.authority_epoch = inputs_.authority_epoch;
    target.authority_state = inputs_.authority_state;
    inputs_.blade_target = target;
  }

  void timerCallback(const ros::TimerEvent&) {
    SafetyInputs snapshot;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      snapshot = inputs_;
    }
    const ros::Time now = ros::Time::now();
    snapshot.now_s = now.toSec();
    const SafetyEvaluation evaluation = monitor_.evaluate(snapshot);

    wtb_interfaces::SafetyStatus message;
    message.header.stamp = now;
    message.level = static_cast<std::uint8_t>(evaluation.level);
    message.reason_mask = evaluation.reason_mask;
    message.detail = evaluation.detail;
    status_pub_.publish(message);
  }

  ros::NodeHandle nh_;
  std::mutex mutex_;
  SafetyInputs inputs_;
  SafetyMonitor monitor_;
  bool have_mission_{false};
  bool hub_reference_valid_{false};
  double rate_hz_{20.0};

  ros::Publisher status_pub_;
  ros::Subscriber mission_sub_;
  ros::Subscriber odom_sub_;
  ros::Subscriber current_cloud_world_sub_;
  ros::Subscriber occupied_cloud_sub_;
  ros::Subscriber cloud_without_tower_sub_;
  ros::Subscriber control_health_sub_;
  ros::Subscriber reference_valid_sub_;
  ros::Subscriber reference_epoch_sub_;
  ros::Subscriber blade_target_sub_;
  ros::Timer timer_;
};

}  // namespace wtb_control

int main(int argc, char** argv) {
  ros::init(argc, argv, "safety_node");
  try {
    wtb_control::SafetyNode node;
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM("[SAFETY] " << error.what());
    return 1;
  }
  return 0;
}
