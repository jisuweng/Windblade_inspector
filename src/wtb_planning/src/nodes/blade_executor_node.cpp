#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>

#include <fans_move/InspectionPathArray.h>
#include <fans_move/InspectionPoint.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Header.h>
#include <wtb_interfaces/ActivePointPair.h>
#include <wtb_interfaces/MissionStatus.h>

#include "wtb_planning/blade_executor.hpp"
#include "wtb_planning/blade_executor_ros.hpp"

namespace wtb_planning {
namespace {

constexpr double kPi = 3.14159265358979323846;

BladeExecutorConfig loadExecutorConfig(ros::NodeHandle& private_node) {
  BladeExecutorConfig config;
  private_node.param("pass_through_radius", config.pass_through_radius,
                     config.pass_through_radius);
  private_node.param("plane_cross_track_limit",
                     config.plane_cross_track_limit,
                     config.plane_cross_track_limit);
  double arrival_tolerance = config.position_tolerance;
  private_node.param("arrival_tolerance", arrival_tolerance,
                     arrival_tolerance);
  private_node.param("position_tolerance", config.position_tolerance,
                     arrival_tolerance);
  private_node.param("velocity_tolerance", config.velocity_tolerance,
                     config.velocity_tolerance);
  double yaw_tolerance_degrees = config.yaw_tolerance * 180.0 / kPi;
  private_node.param("yaw_tolerance", yaw_tolerance_degrees,
                     yaw_tolerance_degrees);
  config.yaw_tolerance = yaw_tolerance_degrees * kPi / 180.0;
  private_node.param("point_hold_time", config.point_hold_time,
                     config.point_hold_time);
  private_node.param("continuous_pass_through",
                     config.continuous_pass_through,
                     config.continuous_pass_through);
  private_node.param("check_velocity", config.check_velocity,
                     config.check_velocity);
  private_node.param("check_yaw", config.check_yaw, config.check_yaw);
  private_node.param("inspection_command_lookahead",
                     config.inspection_command_lookahead,
                     config.inspection_command_lookahead);
  private_node.param("transition_command_lookahead",
                     config.transition_command_lookahead,
                     config.transition_command_lookahead);
  private_node.param("max_path_point_shift", config.max_path_point_shift,
                     config.max_path_point_shift);
  private_node.param("max_target_jump", config.max_target_jump,
                     config.max_target_jump);
  private_node.param("max_entry_reconnect_distance",
                     config.max_entry_reconnect_distance,
                     config.max_entry_reconnect_distance);
  private_node.param("entry_bridge_step", config.bridge_step,
                     config.bridge_step);

  config.pass_through_radius = std::max(0.05, config.pass_through_radius);
  config.plane_cross_track_limit =
      std::max(config.pass_through_radius, config.plane_cross_track_limit);
  config.position_tolerance = std::max(0.05, config.position_tolerance);
  config.velocity_tolerance = std::max(0.01, config.velocity_tolerance);
  config.yaw_tolerance = std::max(kPi / 180.0, config.yaw_tolerance);
  config.point_hold_time = std::max(0.0, config.point_hold_time);
  config.inspection_command_lookahead =
      std::max(0.0, config.inspection_command_lookahead);
  config.transition_command_lookahead =
      std::max(0.0, config.transition_command_lookahead);
  config.max_path_point_shift = std::max(0.01, config.max_path_point_shift);
  config.max_target_jump = std::max(0.1, config.max_target_jump);
  config.max_entry_reconnect_distance = std::max(
      config.max_target_jump, config.max_entry_reconnect_distance);
  config.bridge_step = std::max(
      0.1, std::min(config.max_target_jump * 0.8, config.bridge_step));
  return config;
}

}  // namespace

class BladeExecutorNode {
 public:
  BladeExecutorNode()
      : node_(),
        private_node_("~"),
        executor_(loadExecutorConfig(private_node_)) {
    loadParameters();

    active_pair_publisher_ =
        node_.advertise<wtb_interfaces::ActivePointPair>(
            active_pair_topic_, 1, false);
    active_point_publisher_ = node_.advertise<fans_move::InspectionPoint>(
        active_point_topic_, 1, false);
    executed_point_publisher_ = node_.advertise<fans_move::InspectionPoint>(
        executed_point_topic_, 10, false);
    stage_complete_publisher_ = node_.advertise<std_msgs::Header>(
        stage_complete_topic_, 10, false);
    active_speed_publisher_ = node_.advertise<std_msgs::Float32>(
        active_speed_topic_, 1, false);

    mission_status_subscriber_ = node_.subscribe(
        mission_status_topic_, 1, &BladeExecutorNode::missionStatusCallback,
        this);
    paths_subscriber_ = node_.subscribe(
        paths_topic_, 1, &BladeExecutorNode::pathsCallback, this);
    odom_subscriber_ = node_.subscribe(
        odom_topic_, 1, &BladeExecutorNode::odomCallback, this);
    timer_ = node_.createTimer(ros::Duration(1.0 / publish_rate_),
                               &BladeExecutorNode::timerCallback, this);

    ROS_INFO("[BLADE_EXECUTOR_CXX] candidate ready mission=%s paths=%s odom=%s rate=%.1fHz",
             mission_status_topic_.c_str(), paths_topic_.c_str(),
             odom_topic_.c_str(), publish_rate_);
  }

 private:
  void loadParameters() {
    private_node_.param<std::string>(
        "mission_status_topic", mission_status_topic_,
        "/wtb/mission/status");
    private_node_.param<std::string>(
        "paths_topic", paths_topic_, "/blade_inspection/paths");
    private_node_.param<std::string>("odom_topic", odom_topic_,
                                     "/wtb/odom");
    private_node_.param<std::string>(
        "active_point_pair_topic", active_pair_topic_,
        "/wtb/blade_inspection/active_point_pair");
    private_node_.param<std::string>(
        "active_point_topic", active_point_topic_,
        "/blade_inspection/active_point");
    private_node_.param<std::string>(
        "executed_point_topic", executed_point_topic_,
        "/blade_inspection/executed_point");
    private_node_.param<std::string>(
        "stage_complete_topic", stage_complete_topic_,
        "/wtb/blade_inspection/stage_complete");
    private_node_.param<std::string>(
        "active_speed_topic", active_speed_topic_,
        "/blade_inspection/active_speed");
    private_node_.param("publish_rate", publish_rate_, 20.0);
    publish_rate_ = std::max(5.0, publish_rate_);

    private_node_.param("inspection_speed", inspection_speed_, 1.0);
    private_node_.param("transition_speed", transition_speed_, 1.0);
    double mission_speed_limit = 1.0;
    private_node_.param("mission_speed_limit", mission_speed_limit, 1.0);
    mission_speed_limit = std::max(0.05, mission_speed_limit);
    inspection_speed_ = std::min(
        std::max(0.05, inspection_speed_), mission_speed_limit);
    transition_speed_ = std::min(
        std::max(0.05, transition_speed_), mission_speed_limit);
  }

  void missionStatusCallback(
      const wtb_interfaces::MissionStatus::ConstPtr& message) {
    MissionAuthorityConversion conversion;
    std::string error;
    if (!toExecutionAuthority(*message, &conversion, &error)) {
      ROS_WARN_THROTTLE(2.0, "[BLADE_EXECUTOR_CXX] invalid MissionStatus: %s",
                        error.c_str());
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const AuthorityUpdateResult result =
        executor_.updateAuthority(conversion.authority);
    if (result == AuthorityUpdateResult::REJECTED_STALE) {
      ROS_WARN_THROTTLE(2.0,
                        "[BLADE_EXECUTOR_CXX] ignored stale MissionStatus epoch=%u",
                        message->epoch);
      return;
    }
    if (result == AuthorityUpdateResult::ACCEPTED_RESET) {
      have_path_ = false;
      current_path_ = InspectionPathSnapshot();
      ROS_INFO("[BLADE_EXECUTOR_CXX] authority epoch=%u state=%s segment=%s path=%s",
               message->epoch, conversion.compatibility_state.c_str(),
               conversion.authority.blade_segment.c_str(),
               conversion.authority.requested_path_id.empty()
                   ? "NONE"
                   : conversion.authority.requested_path_id.c_str());
    }
    compatibility_state_ = conversion.compatibility_state;
    requested_path_id_ = conversion.authority.requested_path_id;
  }

  void pathsCallback(
      const fans_move::InspectionPathArray::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (requested_path_id_.empty()) return;
    InspectionPathSnapshot snapshot;
    std::string error;
    if (!toInspectionPathSnapshot(*message, requested_path_id_, &snapshot,
                                  &error)) {
      ROS_INFO_THROTTLE(1.0, "[BLADE_EXECUTOR_CXX] ignored path input: %s",
                        error.c_str());
      return;
    }
    const PathUpdateResult result = executor_.setPath(snapshot);
    if (!result.accepted) {
      ROS_WARN_THROTTLE(1.0, "[BLADE_EXECUTOR_CXX] rejected path: %s",
                        result.reason.c_str());
      return;
    }
    current_path_ = snapshot;
    have_path_ = true;
  }

  void odomCallback(const nav_msgs::Odometry::ConstPtr& message) {
    VehicleStateSnapshot snapshot;
    std::string error;
    if (!toVehicleStateSnapshot(*message, &snapshot, &error)) {
      ROS_WARN_THROTTLE(2.0, "[BLADE_EXECUTOR_CXX] invalid odometry: %s",
                        error.c_str());
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    executor_.updateVehicle(snapshot);
  }

  void publishOutput(const ExecutionOutput& output,
                     const ros::Time& event_time) {
    if (output.has_active_target && output.has_active_feedback && have_path_) {
      active_pair_publisher_.publish(toActivePointPairMessage(
          output.active_target, current_path_.frame, event_time));
      active_point_publisher_.publish(toActivePointMessage(
          output.active_feedback, current_path_.frame, event_time));
      active_speed_publisher_.publish(toActiveSpeedMessage(
          output.active_feedback, inspection_speed_, transition_speed_));
    }
    if (output.has_executed_feedback && have_path_) {
      fans_move::InspectionPoint message;
      std::string error;
      if (toExecutedPointMessage(output.executed_feedback, current_path_,
                                 event_time, &message, &error)) {
        executed_point_publisher_.publish(message);
      } else {
        ROS_ERROR("[BLADE_EXECUTOR_CXX] cannot publish executed feedback: %s",
                  error.c_str());
      }
    }
    if (output.has_segment_complete) {
      stage_complete_publisher_.publish(toStageCompleteMessage(
          output.segment_complete, compatibility_state_, event_time));
    }
    if (output.has_fault) {
      ROS_ERROR("[BLADE_EXECUTOR_CXX] core fault: %s",
                output.fault.reason.c_str());
    }
  }

  void timerCallback(const ros::TimerEvent&) {
    const ros::Time now = ros::Time::now();
    if (now.isZero()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    publishOutput(executor_.step(now.toSec()), now);
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  BladeExecutor executor_;
  std::mutex mutex_;

  InspectionPathSnapshot current_path_;
  bool have_path_{false};
  std::string compatibility_state_;
  std::string requested_path_id_;
  double publish_rate_{20.0};
  double inspection_speed_{1.0};
  double transition_speed_{1.0};

  std::string mission_status_topic_;
  std::string paths_topic_;
  std::string odom_topic_;
  std::string active_pair_topic_;
  std::string active_point_topic_;
  std::string executed_point_topic_;
  std::string stage_complete_topic_;
  std::string active_speed_topic_;

  ros::Publisher active_pair_publisher_;
  ros::Publisher active_point_publisher_;
  ros::Publisher executed_point_publisher_;
  ros::Publisher stage_complete_publisher_;
  ros::Publisher active_speed_publisher_;
  ros::Subscriber mission_status_subscriber_;
  ros::Subscriber paths_subscriber_;
  ros::Subscriber odom_subscriber_;
  ros::Timer timer_;
};

}  // namespace wtb_planning

int main(int argc, char** argv) {
  ros::init(argc, argv, "blade_executor_node");
  wtb_planning::BladeExecutorNode node;
  ros::spin();
  return 0;
}
