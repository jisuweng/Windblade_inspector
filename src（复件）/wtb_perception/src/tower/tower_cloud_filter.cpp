#include <wtb_perception/tower/tower_cloud_filter.hpp>

#include <cmath>

namespace wtb_perception {
namespace tower {

std::vector<bool> TowerCloudFilter::removalMask(
    const TowerProfile* profile, const PointVector& points) const {
  std::vector<bool> remove(points.size(), false);
  if (profile == nullptr || points.empty()) {
    return remove;
  }

  for (std::size_t index = 0U; index < points.size(); ++index) {
    const Eigen::Vector3d& point = points[index];
    const int bin = profile->binIndex(point.z());
    const RadiusEstimate estimate = profile->radiusForBin(bin, config_);
    if (!estimate.valid) {
      continue;
    }
    const double radial_distance =
        (point.head<2>() - profile->center_xy).norm();
    if (config_.remove_solid_tower) {
      const double outer_margin = estimate.confirmed
                                      ? config_.confirmed_outer_margin
                                      : config_.predicted_outer_margin;
      remove[index] = radial_distance <= estimate.radius + outer_margin;
      continue;
    }

    const double inner_margin = estimate.confirmed
                                    ? config_.confirmed_inner_margin
                                    : config_.predicted_inner_margin;
    const double outer_margin = estimate.confirmed
                                    ? config_.confirmed_outer_margin
                                    : config_.predicted_outer_margin;
    const double error = radial_distance - estimate.radius;
    remove[index] = error >= -inner_margin && error <= outer_margin;
  }
  return remove;
}

}  // namespace tower
}  // namespace wtb_perception
