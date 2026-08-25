#pragma once

#include <wtb_perception/tower/tower_profile.hpp>
#include <wtb_perception/tower/tower_profile_estimator.hpp>

#include <Eigen/Core>

namespace wtb_perception {
namespace tower {

struct TowerTrackingStatus {
  bool frozen = false;
  int occlusion_frames = 0;
  int outer_points = 0;
  int shell_points = 0;
  double outer_fraction = 0.0;
  int missing_bins = 0;
  int jump_bins = 0;
  int signals = 0;
};

class TowerProfileTracker {
 public:
  explicit TowerProfileTracker(const TowerProfileConfig& config);

  void reset();
  void track(TowerProfile* profile, const PointVector& points);
  bool updateFreezeState(TowerProfile* profile, const PointVector& points,
                         const Eigen::Vector3d& odom_position);
  void forceFreeze(TowerProfile* profile, double guidance_limit_z);
  void extendGuidance(TowerProfile* profile, double target_z) const;

  const TowerTrackingStatus& status() const { return status_; }

 private:
  TowerProfileConfig config_;
  TowerProfileEstimator peak_estimator_;
  TowerTrackingStatus status_;
};

}  // namespace tower
}  // namespace wtb_perception
