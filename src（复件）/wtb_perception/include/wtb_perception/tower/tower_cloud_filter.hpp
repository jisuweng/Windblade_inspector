#pragma once

#include <wtb_perception/tower/tower_profile.hpp>
#include <wtb_perception/tower/tower_profile_estimator.hpp>

#include <vector>

namespace wtb_perception {
namespace tower {

class TowerCloudFilter {
 public:
  explicit TowerCloudFilter(const TowerProfileConfig& config)
      : config_(config) {}

  std::vector<bool> removalMask(const TowerProfile* profile,
                                const PointVector& points) const;

 private:
  TowerProfileConfig config_;
};

}  // namespace tower
}  // namespace wtb_perception
