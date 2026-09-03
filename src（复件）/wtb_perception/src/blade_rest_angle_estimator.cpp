#include "wtb_perception/blade_rest_angle_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

namespace wtb_perception {
namespace {

constexpr double kPi = 3.14159265358979323846;

bool finite(const Eigen::Vector3d& value) {
  return value.array().isFinite().all();
}

bool normalize(const Eigen::Vector3d& value, Eigen::Vector3d* result) {
  const double norm = value.norm();
  if (!finite(value) || !std::isfinite(norm) || norm <= 1.0e-9) return false;
  *result = value / norm;
  return true;
}

}  // namespace

double BladeRestAngleResult::restAngleDeg() const {
  return success ? *std::min_element(angles_deg.begin(), angles_deg.end())
                 : std::numeric_limits<double>::quiet_NaN();
}

BladeRestAngleEstimator::BladeRestAngleEstimator(
    const BladeRestAngleConfig& config)
    : config_(config) {
  config_.spacing_target_deg =
      std::max(1.0, std::abs(config_.spacing_target_deg));
  config_.spacing_tolerance_deg =
      std::max(0.0, std::abs(config_.spacing_tolerance_deg));
}

BladeRestAngleResult BladeRestAngleEstimator::estimate(
    const BladeRestAngleInput& input) const {
  BladeRestAngleResult result;
  if (!finite(input.hub)) {
    result.reason = "hub_center非有限值";
    return result;
  }
  Eigen::Vector3d normal;
  if (!normalize(input.normal, &normal)) {
    result.reason = "转子法向无效";
    return result;
  }

  Eigen::Vector3d axis_vector;
  if (input.tower_reference_available && finite(input.tower_reference)) {
    const Eigen::Vector3d tower_vector = input.tower_reference - input.hub;
    if (!normalize(tower_vector - tower_vector.dot(normal) * normal,
                   &axis_vector)) {
      result.reason = "塔筒方向在转子平面内的投影退化";
      if (!config_.allow_gravity_fallback) return result;
    } else {
      result.axis_source = "tower_projection";
    }
  } else if (!config_.allow_gravity_fallback) {
    result.reason = "塔筒参考点不可用";
    return result;
  }

  if (result.axis_source.empty()) {
    axis_vector = Eigen::Vector3d(0.0, 0.0, -1.0);
    result.axis_source = "gravity_fallback_degraded";
    result.degraded = true;
  }
  if (!normalize(axis_vector - axis_vector.dot(normal) * normal,
                 &result.zero_axis)) {
    result.reason = "塔筒/重力方向与转子法向平行，无法建立0度轴";
    return result;
  }
  Eigen::Vector3d axis90;
  if (!normalize(normal.cross(result.zero_axis), &axis90)) {
    result.reason = "无法建立90度轴";
    return result;
  }

  std::vector<std::pair<double, Eigen::Vector3d>> candidates;
  candidates.reserve(3);
  for (const auto& direction : input.directions) {
    Eigen::Vector3d source;
    if (!normalize(direction, &source)) {
      result.reason = "存在零长度叶片方向";
      return result;
    }
    Eigen::Vector3d planar;
    if (!normalize(source - source.dot(normal) * normal, &planar)) {
      result.reason = "叶片方向垂直于转子平面";
      return result;
    }
    double angle = std::atan2(planar.dot(axis90),
                              planar.dot(result.zero_axis)) * 180.0 / kPi;
    if (angle < 0.0) angle += 360.0;
    candidates.emplace_back(angle, planar);
  }
  std::sort(candidates.begin(), candidates.end(),
            [](const auto& left, const auto& right) {
              return left.first < right.first;
            });
  for (std::size_t index = 0; index < 3; ++index) {
    result.angles_deg[index] = candidates[index].first;
    result.sorted_directions[index] = candidates[index].second;
  }
  for (std::size_t index = 0; index < 3; ++index) {
    double gap = result.angles_deg[(index + 1) % 3] -
                 result.angles_deg[index];
    if (gap < 0.0) gap += 360.0;
    if (std::abs(gap - config_.spacing_target_deg) >
        config_.spacing_tolerance_deg) {
      result.reason = "三叶片角度不满足120度容差";
      return result;
    }
  }
  result.success = true;
  result.reason = result.degraded ? "REST_ANGLE_CONVERGED_DEGRADED"
                                  : "REST_ANGLE_CONVERGED";
  return result;
}

const BladeRestAngleConfig& BladeRestAngleEstimator::config() const {
  return config_;
}

}  // namespace wtb_perception
