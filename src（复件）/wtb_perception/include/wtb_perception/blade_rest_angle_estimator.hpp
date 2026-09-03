#pragma once

#include <array>
#include <string>

#include <Eigen/Core>

namespace wtb_perception {

struct BladeRestAngleConfig {
  double spacing_target_deg{120.0};
  double spacing_tolerance_deg{15.0};
  bool allow_gravity_fallback{false};
};

struct BladeRestAngleInput {
  Eigen::Vector3d hub{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
  std::array<Eigen::Vector3d, 3> directions;
  bool tower_reference_available{false};
  Eigen::Vector3d tower_reference{Eigen::Vector3d::Zero()};
};

struct BladeRestAngleResult {
  bool success{false};
  bool degraded{false};
  std::array<double, 3> angles_deg{{0.0, 0.0, 0.0}};
  std::array<Eigen::Vector3d, 3> sorted_directions;
  Eigen::Vector3d zero_axis{Eigen::Vector3d::Zero()};
  std::string axis_source;
  std::string reason;

  double restAngleDeg() const;
};

class BladeRestAngleEstimator {
 public:
  explicit BladeRestAngleEstimator(
      const BladeRestAngleConfig& config = BladeRestAngleConfig());

  BladeRestAngleResult estimate(const BladeRestAngleInput& input) const;
  const BladeRestAngleConfig& config() const;

 private:
  BladeRestAngleConfig config_;
};

}  // namespace wtb_perception
