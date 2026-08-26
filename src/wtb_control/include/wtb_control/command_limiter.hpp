#pragma once

#include <Eigen/Core>

#include "wtb_control/controller_types.hpp"

namespace wtb_control {

struct CommandLimiterConfig {
  double map_to_output_yaw{0.0};
  double max_horizontal_speed{0.0};
  double max_vertical_speed{0.0};
  double max_linear_speed{0.0};
  double max_linear_acceleration{0.0};
  double yaw_kp{0.0};
  double max_yaw_rate{0.0};
  double max_yaw_acceleration{0.0};
};

class CommandLimiter {
 public:
  void configure(const CommandLimiterConfig& config);
  void reset();

  ControlCommand compute(const ControlReference& reference,
                         double current_yaw, double dt, bool force_hold);

  const Eigen::Vector3d& lastCommandLinear() const {
    return last_command_linear_;
  }
  double lastCommandYawRate() const { return last_command_yaw_rate_; }

 private:
  CommandLimiterConfig config_;
  Eigen::Vector3d last_command_linear_{Eigen::Vector3d::Zero()};
  double last_command_yaw_rate_{0.0};
};

}  // namespace wtb_control
