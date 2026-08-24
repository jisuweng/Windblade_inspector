#pragma once

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

namespace wtb_control {

inline double clamp(const double value, const double lower,
                    const double upper) {
  return std::max(lower, std::min(upper, value));
}

inline double wrapAngle(double angle) {
  constexpr double kPi = 3.14159265358979323846;
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

inline Eigen::Vector3d limitNorm(const Eigen::Vector3d& value,
                                 const double limit) {
  const double norm = value.norm();
  if (limit > 0.0 && norm > limit && norm > 1.0e-9) {
    return value * (limit / norm);
  }
  return value;
}

inline Eigen::Vector2d limitNorm(const Eigen::Vector2d& value,
                                 const double limit) {
  const double norm = value.norm();
  if (limit > 0.0 && norm > limit && norm > 1.0e-9) {
    return value * (limit / norm);
  }
  return value;
}

inline Eigen::Vector3d rotateZ(const Eigen::Vector3d& value,
                               const double yaw) {
  const double cosine = std::cos(yaw);
  const double sine = std::sin(yaw);
  return Eigen::Vector3d(cosine * value.x() - sine * value.y(),
                         sine * value.x() + cosine * value.y(), value.z());
}

inline Eigen::Vector3d rateLimitVector(const Eigen::Vector3d& current,
                                       const Eigen::Vector3d& target,
                                       const double max_rate,
                                       const double dt) {
  const Eigen::Vector3d delta = target - current;
  const double max_step = std::max(0.0, max_rate) * std::max(0.0, dt);
  if (delta.norm() <= max_step || delta.norm() <= 1.0e-9) {
    return target;
  }
  return current + delta.normalized() * max_step;
}

inline double rateLimitScalar(const double current, const double target,
                              const double max_rate, const double dt) {
  const double max_step = std::max(0.0, max_rate) * std::max(0.0, dt);
  return current + clamp(target - current, -max_step, max_step);
}

inline double brakingSpeed(const double distance, const double deadband,
                           const double max_acceleration) {
  const double remaining = std::max(0.0, distance - std::max(0.0, deadband));
  return std::sqrt(2.0 * std::max(0.0, max_acceleration) * remaining);
}

}  // namespace wtb_control
