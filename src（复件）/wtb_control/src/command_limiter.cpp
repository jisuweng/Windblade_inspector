#include "wtb_control/command_limiter.hpp"

#include "wtb_control/control_math.hpp"
#include "wtb_control/controller_utils.hpp"

namespace wtb_control {

void CommandLimiter::configure(const CommandLimiterConfig& config) {
  config_ = config;
  reset();
}

void CommandLimiter::reset() {
  last_command_linear_.setZero();
  last_command_yaw_rate_ = 0.0;
}

ControlCommand CommandLimiter::compute(const ControlReference& reference,
                                       const double current_yaw,
                                       const double dt,
                                       const bool force_hold) {
  if (force_hold || reference.hard_hold || !reference.valid) {
    reset();
    return ControlCommand{};
  }

  Eigen::Vector3d desired =
      rotateZ(reference.velocity_map, config_.map_to_output_yaw);
  Eigen::Vector2d horizontal = desired.head<2>();
  horizontal = limitNorm(horizontal, config_.max_horizontal_speed);
  desired.x() = horizontal.x();
  desired.y() = horizontal.y();
  desired.z() = clamp(desired.z(), -config_.max_vertical_speed,
                      config_.max_vertical_speed);
  desired = limitNorm(desired, config_.max_linear_speed);
  if (!finiteVector(desired)) {
    reset();
    return ControlCommand{};
  }
  last_command_linear_ =
      rateLimitVector(last_command_linear_, desired,
                      config_.max_linear_acceleration, dt);

  double desired_yaw_rate = 0.0;
  if (reference.has_yaw && finiteScalar(reference.desired_yaw_map) &&
      finiteScalar(current_yaw)) {
    desired_yaw_rate =
        clamp(config_.yaw_kp *
                  wrapAngle(reference.desired_yaw_map - current_yaw),
              -config_.max_yaw_rate, config_.max_yaw_rate);
  }
  last_command_yaw_rate_ =
      rateLimitScalar(last_command_yaw_rate_, desired_yaw_rate,
                      config_.max_yaw_acceleration, dt);

  ControlCommand command;
  command.linear = last_command_linear_;
  command.yaw_rate = last_command_yaw_rate_;
  return command;
}

}  // namespace wtb_control
