#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include <ros/ros.h>

#include "wtb_control/controller_utils.hpp"

namespace wtb_control {

class ControllerConfig {
 protected:
  void loadParameters(ros::NodeHandle& private_nh) {
    private_nh.param("rate", control_rate_, 30.0);
    private_nh.param("stale_timeout", stale_timeout_, 1.0);
    private_nh.param("authority_hold_time", authority_hold_time_, 0.20);
    private_nh.param("status_period", status_period_, 0.20);
    private_nh.param("status_dashboard", status_dashboard_requested_, true);
    private_nh.param("map_to_output_yaw_deg", map_to_output_yaw_deg_, 0.0);
    map_to_output_yaw_ = map_to_output_yaw_deg_ * kPi / 180.0;

    private_nh.param("max_horizontal_speed", max_horizontal_speed_, 0.8);
    private_nh.param("max_vertical_speed", max_vertical_speed_, 1.0);
    private_nh.param("max_linear_speed", max_linear_speed_, 1.2);
    private_nh.param("max_linear_acceleration", max_linear_acceleration_, 1.5);
    private_nh.param("yaw_kp", yaw_kp_, 1.2);
    private_nh.param("max_yaw_rate", max_yaw_rate_, 0.6);
    private_nh.param("max_yaw_acceleration", max_yaw_acceleration_, 1.2);

    private_nh.param("require_mavros", require_mavros_, true);
    private_nh.param("require_offboard", require_offboard_, true);
    private_nh.param("require_armed", require_armed_, true);
    private_nh.param("auto_offboard", auto_offboard_, true);
    private_nh.param("auto_arm", auto_arm_, false);
    private_nh.param("prestream_duration", prestream_duration_, 1.0);
    private_nh.param("service_retry_period", service_retry_period_, 1.0);

    private_nh.param("front_plane_enabled", front_plane_enabled_, true);
    private_nh.param("front_min_range", front_min_range_, 2.0);
    private_nh.param("front_max_range", front_max_range_, 40.0);
    private_nh.param("front_half_width", front_half_width_, 6.0);
    private_nh.param("front_z_window", front_z_window_, 5.0);
    private_nh.param("front_nearest_slab", front_nearest_slab_, 1.2);
    private_nh.param("front_min_points", front_min_points_, 20);
    private_nh.param("front_min_normal_alignment",
                     front_min_normal_alignment_, 0.45);
    private_nh.param("surface_distance", surface_distance_, 15.0);
    private_nh.param("distance_deadband", distance_deadband_, 0.25);
    private_nh.param("min_surface_distance", min_surface_distance_, 5.0);
    private_nh.param("tower_kp", tower_kp_, 0.35);
    private_nh.param("tower_ki", tower_ki_, 0.0);
    private_nh.param("tower_kd", tower_kd_, 0.08);
    private_nh.param("tower_integral_limit", tower_integral_limit_, 3.0);
    private_nh.param("x_hold_enabled", x_hold_enabled_, true);
    private_nh.param("x_hold_kp", x_hold_kp_, 0.25);
    private_nh.param("x_hold_deadband", x_hold_deadband_, 0.05);
    private_nh.param("max_x_hold_speed", max_x_hold_speed_, 0.25);
    private_nh.param("tangent_kp", tangent_kp_, 0.20);
    private_nh.param("ascend_speed", ascend_speed_, 1.0);

    private_nh.param("hub_position_kp", hub_position_kp_, 0.30);
    private_nh.param("hub_position_deadband", hub_position_deadband_, 0.20);
    private_nh.param("hub_arrival_yaw_tolerance_deg",
                     hub_arrival_yaw_tolerance_deg_, 5.0);
    hub_arrival_yaw_tolerance_ =
        hub_arrival_yaw_tolerance_deg_ * kPi / 180.0;
    private_nh.param("hub_arrival_hold_time", hub_arrival_hold_time_, 0.50);
    private_nh.param("hub_ack_repeat_period", hub_ack_repeat_period_, 0.50);
    private_nh.param("target_confirmations", target_confirmations_, 3);
    private_nh.param("same_id_position_tolerance",
                     same_id_position_tolerance_, 0.01);
    private_nh.param("same_id_yaw_tolerance_deg",
                     same_id_yaw_tolerance_deg_, 0.10);

    private_nh.param("blade_position_kp", blade_position_kp_, 0.60);
    private_nh.param("blade_arrival_radius", blade_arrival_radius_, 0.30);
    private_nh.param("blade_yaw_offset_deg", blade_yaw_offset_deg_, 0.0);
    blade_yaw_offset_ = blade_yaw_offset_deg_ * kPi / 180.0;
    private_nh.param("blade_points_timeout", blade_points_timeout_, 1.0);
    private_nh.param("blade_max_target_distance",
                     blade_max_target_distance_, 25.0);

    private_nh.param<std::string>("command_topic", command_topic_,
                                  "/xtdrone/iris_0/cmd_vel_enu");
    private_nh.param<std::string>("odom_topic", odom_topic_, "/wtb/odom");
    private_nh.param<std::string>(
        "local_pose_topic", local_pose_topic_,
        "/iris_0/mavros/local_position/pose");
    private_nh.param<std::string>("mavros_state_topic", mavros_state_topic_,
                                  "/iris_0/mavros/state");
    private_nh.param<std::string>("tower_reference_topic",
                                  tower_reference_topic_,
                                  "/wtb/tower_profile/reference");
    private_nh.param<std::string>("front_cloud_topic", front_cloud_topic_,
                                  "/wtb/current_cloud_world");
    private_nh.param<std::string>("target_pose_topic", target_pose_topic_,
                                  "/wtb/blade_inspection/target_pose");
    private_nh.param<std::string>("target_identity_topic",
                                  target_identity_topic_,
                                  "/wtb/blade_inspection/target_identity");
    private_nh.param<std::string>("target_ready_topic", target_ready_topic_,
                                  "/wtb/blade_inspection/target_ready");
    private_nh.param<std::string>("target_reached_topic",
                                  target_reached_topic_,
                                  "/wtb/blade_inspection/target_reached_id");
    private_nh.param<std::string>("active_points_topic", active_points_topic_,
                                  "/blade_inspection/active_point_pair");
    private_nh.param<std::string>("active_speed_topic", active_speed_topic_,
                                  "/blade_inspection/active_speed");
    private_nh.param<std::string>("fsm_epoch_topic", fsm_epoch_topic_,
                                  "/wtb/climb/fsm_epoch");
    private_nh.param<std::string>("current_blade_topic", current_blade_topic_,
                                  "/wtb/blade_inspection/current_blade_id");
    private_nh.param<std::string>("mission_state_topic", mission_state_topic_,
                                  "/wtb/mission/state");
    private_nh.param<std::string>("hub_state_topic", hub_state_topic_,
                                  "/wtb/mission/hub_state");
    private_nh.param<std::string>("blade_state_topic", blade_state_topic_,
                                  "/wtb/mission/blade_state");
    private_nh.param<std::string>("blade_segment_topic", blade_segment_topic_,
                                  "/wtb/mission/blade_segment");
    private_nh.param<std::string>("fault_reason_topic", fault_reason_topic_,
                                  "/wtb/mission/fault_reason");
    private_nh.param<std::string>("reference_valid_topic",
                                  reference_valid_topic_,
                                  "/wtb/control/reference_valid");
    private_nh.param<std::string>("reference_epoch_topic",
                                  reference_epoch_topic_,
                                  "/wtb/control/reference_epoch");
    private_nh.param<std::string>("ready_topic", ready_topic_,
                                  "/wtb/blade_inspection/px4_ready");
    private_nh.param<std::string>("status_topic", status_topic_,
                                  "/wtb/control/status");
    private_nh.param<std::string>("fault_topic", fault_topic_,
                                  "/wtb/blade_inspection/fault");
    private_nh.param<std::string>("set_mode_service", set_mode_service_,
                                  "/iris_0/mavros/set_mode");
    private_nh.param<std::string>("arm_service", arm_service_,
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

  double control_rate_{30.0};
  double stale_timeout_{1.0};
  double authority_hold_time_{0.2};
  double status_period_{0.2};
  bool status_dashboard_requested_{true};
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
  std::string mission_state_topic_;
  std::string hub_state_topic_;
  std::string blade_state_topic_;
  std::string blade_segment_topic_;
  std::string fault_reason_topic_;
  std::string reference_valid_topic_;
  std::string reference_epoch_topic_;
  std::string ready_topic_;
  std::string status_topic_;
  std::string fault_topic_;
  std::string set_mode_service_;
  std::string arm_service_;
};

}  // namespace wtb_control
