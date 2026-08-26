#pragma once

#include <cstdint>
#include <string>

#include <Eigen/Core>

#include <ros/time.h>

#include "wtb_control/controller_types.hpp"

namespace wtb_control {

struct BladeControllerConfig {
  double position_kp{0.60};
  double arrival_radius{0.30};
  double yaw_offset{0.0};
  double points_timeout{1.0};
  double max_target_distance{25.0};
  double max_linear_speed{1.2};
};

class BladeController {
 public:
  void configure(const BladeControllerConfig& config);

  bool updateActivePoints(const Eigen::Vector3d& observation_point,
                          const Eigen::Vector3d& flight_point,
                          const std::string& frame, const ros::Time& stamp,
                          const ros::Time& received, bool have_epoch,
                          std::uint32_t epoch,
                          const ros::Time& epoch_entered,
                          bool blade_active);
  bool updateActiveSpeed(double speed);

  BladeControlResult computeReference(const VehicleStateSnapshot& vehicle,
                                      const ros::Time& now,
                                      std::uint32_t epoch,
                                      const ros::Time& epoch_entered,
                                      int current_blade_id);
  void resetForAuthorityChange();

 private:
  bool ageFresh(const ros::Time& now, const ros::Time& received,
                double timeout) const;
  bool pointsFresh(const VehicleStateSnapshot& vehicle, const ros::Time& now,
                   std::uint32_t epoch,
                   const ros::Time& epoch_entered) const;
  void setFaultEvent(const std::string& text, std::uint32_t epoch,
                     BladeControlResult* result);

  BladeControllerConfig config_;
  bool have_points_{false};
  Eigen::Vector3d observation_point_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d flight_point_{Eigen::Vector3d::Zero()};
  std::string points_frame_;
  ros::Time points_stamp_;
  ros::Time points_received_;
  std::uint32_t points_epoch_{0};
  bool have_active_speed_{false};
  double active_speed_{0.0};
  bool reference_acquired_{false};
  bool fault_reported_{false};
};

}  // namespace wtb_control
