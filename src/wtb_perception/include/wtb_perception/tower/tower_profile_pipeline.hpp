#pragma once

#include <wtb_perception/tower/tower_cloud_filter.hpp>
#include <wtb_perception/tower/tower_profile_estimator.hpp>
#include <wtb_perception/tower/tower_profile_tracker.hpp>

#include <Eigen/Core>

#include <cstdint>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace wtb_perception {
namespace tower {

struct TowerPipelineConfig {
  TowerProfileConfig profile;
  double bootstrap_z_min = 0.5;
  double bootstrap_z_max = 30.0;
  double bootstrap_range_min = 3.0;
  double bootstrap_range_max = 35.0;
  int bootstrap_min_frames = 15;
  int bootstrap_max_points = 100000;
  double bootstrap_voxel_size = 0.12;
  double fit_interval = 1.0;
  int stable_fit_count = 3;
  double stable_center_distance = 0.25;
  double stable_radius_rmse = 0.18;
};

struct TowerPipelineOutput {
  bool model_ready = false;
  std::vector<bool> removal_mask;
};

class TowerProfilePipeline {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit TowerProfilePipeline(const TowerPipelineConfig& config,
                                std::uint32_t estimator_seed = 17U,
                                std::uint32_t sampling_seed = 17U);

  void reset();
  void initializeOdometry(double odom_z);
  void setHubHeight(double hub_z);
  void requestStop(double stop_z);
  TowerPipelineOutput process(const PointVector& points,
                              const Eigen::Vector3d& odom_position,
                              double stamp_s);

  const TowerProfile* model() const { return model_.get(); }
  const TowerTrackingStatus& trackingStatus() const {
    return tracker_.status();
  }
  const std::string& state() const { return state_; }
  int bootstrapFrames() const { return bootstrap_frames_; }
  int stableCount() const { return stable_count_; }
  bool stopRequested() const { return stop_requested_; }

 private:
  static PointVector voxelDownsample(const PointVector& points,
                                     double leaf_size);
  void accumulateBootstrap(const PointVector& points,
                           const Eigen::Vector3d& odom_position);
  void maybeFit(double stamp_s);
  void applyRequestedFreeze(const Eigen::Vector3d& odom_position);

  TowerPipelineConfig config_;
  TowerProfileEstimator estimator_;
  TowerProfileTracker tracker_;
  TowerCloudFilter filter_;
  std::mt19937 sampling_random_;
  bool odometry_initialized_ = false;
  double initial_odom_z_ = 0.0;
  PointVector bootstrap_points_;
  int bootstrap_frames_ = 0;
  std::unique_ptr<TowerProfile> model_;
  std::unique_ptr<TowerProfile> candidate_model_;
  int stable_count_ = 0;
  double last_fit_time_s_ = -1.0;
  bool stop_requested_ = false;
  double stop_z_ = std::numeric_limits<double>::quiet_NaN();
  double hub_z_ = std::numeric_limits<double>::quiet_NaN();
  std::string state_ = "WAITING_ODOM";
};

}  // namespace tower
}  // namespace wtb_perception
