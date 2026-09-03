#pragma once

#include <string>

#include <Eigen/Core>

#include <ros/time.h>
#include <sensor_msgs/PointCloud2.h>

#include "wtb_control/controller_types.hpp"
#include "wtb_control/pid.hpp"

namespace wtb_control {

struct TowerControllerConfig {
  double stale_timeout{1.0};
  bool front_plane_enabled{true};
  double front_min_range{2.0};
  double front_max_range{40.0};
  double front_half_width{6.0};
  double front_z_window{5.0};
  double front_nearest_slab{1.2};
  int front_min_points{20};
  double front_min_normal_alignment{0.45};
  double surface_distance{15.0};
  double distance_deadband{0.25};
  double min_surface_distance{5.0};
  double tower_kp{0.35};
  double tower_ki{0.0};
  double tower_kd{0.08};
  double tower_integral_limit{3.0};
  bool x_hold_enabled{true};
  double x_hold_kp{0.25};
  double x_hold_deadband{0.05};
  double max_x_hold_speed{0.25};
  double tangent_kp{0.20};
  double ascend_speed{1.0};
  double max_horizontal_speed{0.8};
};

class TowerController {
 public:
  void configure(const TowerControllerConfig& config);
  void updateTowerReference(const Eigen::Vector3d& reference,
                            const std::string& frame,
                            const ros::Time& received);
  void updateFrontCloud(const sensor_msgs::PointCloud2& cloud,
                        const ros::Time& received);
  void resetForAuthorityChange();
  void resetForTowerClimbEntry();

  ControlReference computeReference(const VehicleStateSnapshot& vehicle,
                                    const ros::Time& now, double dt);

 private:
  bool ageFresh(const ros::Time& now, const ros::Time& received,
                double timeout) const;
  bool fitFrontPlane(const VehicleStateSnapshot& vehicle, const ros::Time& now,
                     FrontPlane* plane) const;
  double xHoldVelocity(const VehicleStateSnapshot& vehicle);
  double distanceSpeed(double distance, double dt, bool* too_close);

  TowerControllerConfig config_;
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
};

}  // namespace wtb_control
