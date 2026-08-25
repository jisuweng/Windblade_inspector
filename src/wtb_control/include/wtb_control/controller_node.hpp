#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#include <Eigen/Core>

#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Header.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <visualization_msgs/MarkerArray.h>

#include "wtb_control/controller_config.hpp"
#include "wtb_control/controller_types.hpp"
#include "wtb_control/pid.hpp"
#include "wtb_control/terminal_visualizer.hpp"

namespace wtb_control {

class ControllerNode : private ControllerConfig {
 public:
  ControllerNode();
  ~ControllerNode();

 private:
  using Reference = ControlReference;
  using Plane = FrontPlane;

  // Common vehicle state and mission authority.
  void odomCallback(const nav_msgs::Odometry::ConstPtr& message);
  void localPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& message);
  void mavrosStateCallback(const mavros_msgs::State::ConstPtr& message);
  void fsmEpochCallback(const std_msgs::Header::ConstPtr& message);
  void bladeIdCallback(const std_msgs::Int32::ConstPtr& message);
  void missionStateCallback(const std_msgs::String::ConstPtr& message);
  void hubStateCallback(const std_msgs::String::ConstPtr& message);
  void bladeStateCallback(const std_msgs::String::ConstPtr& message);
  void bladeSegmentCallback(const std_msgs::String::ConstPtr& message);
  void faultReasonCallback(const std_msgs::String::ConstPtr& message);
  bool ageFresh(const ros::Time& now, const ros::Time& received,
                double timeout) const;
  bool odomFreshLocked(const ros::Time& now) const;
  bool vehicleInputsReadyLocked(const ros::Time& now) const;

  // Tower and hub reference generation, implemented in tower_controller.cpp.
  void towerReferenceCallback(
      const geometry_msgs::PointStamped::ConstPtr& message);
  void frontCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& message);
  void targetReadyCallback(const std_msgs::Bool::ConstPtr& message);
  void targetIdentityCallback(const std_msgs::Header::ConstPtr& message);
  void targetPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& message);
  void clearAcceptedHubTargetLocked();
  void clearHubTargetLocked();
  void tryAcceptHubTargetLocked();
  bool hubTargetFreshLocked(const ros::Time& now) const;
  bool fitFrontPlaneLocked(const ros::Time& now, Plane* plane) const;
  double xHoldVelocityLocked();
  double distanceSpeedLocked(double distance, double dt, bool* too_close);
  Reference towerReferenceLocked(const ros::Time& now, double dt);
  Reference hubReferenceLocked(const ros::Time& now);

  // Blade reference generation, implemented in blade_controller.cpp.
  void activePointsCallback(
      const visualization_msgs::MarkerArray::ConstPtr& message);
  void activeSpeedCallback(const std_msgs::Float32::ConstPtr& message);
  bool bladePointsFreshLocked(const ros::Time& now) const;
  Reference bladeReferenceLocked(const ros::Time& now);
  void reportBladeFaultLocked(const std::string& text);

  // Shared selection, limiting, safety gates and sole command outlet.
  Reference selectReferenceLocked(const ros::Time& now, double dt);
  void publishReferenceValidityLocked(bool valid, const ros::Time& now);
  void publishReadyLocked(bool ready);
  void publishCommandLocked(const Reference& reference, double dt,
                            bool force_hold);
  void publishStatusLocked(const std::string& phase,
                           const std::string& detail, const ros::Time& now,
                           bool force = false,
                           const Reference* reference = nullptr);
  DashboardSnapshot dashboardSnapshotLocked(
      const std::string& phase, const std::string& detail,
      const ros::Time& now, const Reference* reference) const;
  bool serviceRequestDueLocked(const ros::Time& now);
  void requestOffboardLocked(const ros::Time& now);
  void requestArmLocked(const ros::Time& now);
  void timerCallback(const ros::TimerEvent& event);
  void watchdogCallback(const ros::WallTimerEvent& event);

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  std::mutex mutex_;

  TerminalVisualizer dashboard_;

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
  std::uint32_t blade_points_epoch_{0};
  bool have_active_blade_speed_{false};
  double active_blade_speed_{0.0};
  bool blade_reference_acquired_{false};
  bool blade_fault_reported_{false};

  bool have_epoch_{false};
  std::uint32_t epoch_{0};
  std::string mission_state_;
  ros::Time epoch_entered_;
  ros::Time epoch_received_;
  std::string authority_phase_{"WAITING"};
  ros::Time authority_phase_started_;
  int current_blade_id_{1};
  std::string hierarchy_mission_state_{"--"};
  std::string hierarchy_hub_state_{"--"};
  std::string hierarchy_blade_state_{"--"};
  std::string hierarchy_blade_segment_{"--"};
  std::string hierarchy_fault_reason_{"--"};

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
  ros::Subscriber mission_state_sub_;
  ros::Subscriber hub_state_sub_;
  ros::Subscriber blade_state_sub_;
  ros::Subscriber blade_segment_sub_;
  ros::Subscriber fault_reason_sub_;
  ros::ServiceClient set_mode_client_;
  ros::ServiceClient arm_client_;
  ros::Timer timer_;
  ros::WallTimer watchdog_timer_;
};

}  // namespace wtb_control
