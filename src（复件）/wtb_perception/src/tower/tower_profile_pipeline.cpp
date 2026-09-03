#include <wtb_perception/tower/tower_profile_pipeline.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <tuple>

namespace wtb_perception {
namespace tower {

TowerProfilePipeline::TowerProfilePipeline(const TowerPipelineConfig& config,
                                           std::uint32_t estimator_seed,
                                           std::uint32_t sampling_seed)
    : config_(config),
      estimator_(config.profile, estimator_seed),
      tracker_(config.profile),
      filter_(config.profile),
      sampling_random_(sampling_seed) {}

void TowerProfilePipeline::reset() {
  odometry_initialized_ = false;
  initial_odom_z_ = 0.0;
  bootstrap_points_.clear();
  bootstrap_frames_ = 0;
  model_.reset();
  candidate_model_.reset();
  stable_count_ = 0;
  last_fit_time_s_ = -1.0;
  stop_requested_ = false;
  stop_z_ = std::numeric_limits<double>::quiet_NaN();
  hub_z_ = std::numeric_limits<double>::quiet_NaN();
  tracker_.reset();
  state_ = "WAITING_ODOM";
}

void TowerProfilePipeline::initializeOdometry(double odom_z) {
  if (!odometry_initialized_ && std::isfinite(odom_z)) {
    odometry_initialized_ = true;
    initial_odom_z_ = odom_z;
    state_ = "COLLECTING_BOOTSTRAP";
  }
}

void TowerProfilePipeline::setHubHeight(double hub_z) {
  if (std::isfinite(hub_z)) {
    hub_z_ = hub_z;
  }
}

void TowerProfilePipeline::requestStop(double stop_z) {
  stop_requested_ = true;
  if (std::isfinite(stop_z)) {
    stop_z_ = stop_z;
  }
  if (model_) {
    const double limit = std::isfinite(hub_z_) ? hub_z_ : stop_z_;
    tracker_.forceFreeze(model_.get(), limit);
    state_ = "TOWER_FROZEN";
  }
}

PointVector TowerProfilePipeline::voxelDownsample(const PointVector& points,
                                                  double leaf_size) {
  if (points.empty() || leaf_size <= 0.0) {
    return points;
  }
  std::set<std::tuple<long long, long long, long long>> occupied;
  PointVector result;
  result.reserve(points.size());
  for (const Eigen::Vector3d& point : points) {
    const auto key = std::make_tuple(
        static_cast<long long>(std::floor(point.x() / leaf_size)),
        static_cast<long long>(std::floor(point.y() / leaf_size)),
        static_cast<long long>(std::floor(point.z() / leaf_size)));
    if (occupied.insert(key).second) {
      result.push_back(point);
    }
  }
  return result;
}

void TowerProfilePipeline::accumulateBootstrap(
    const PointVector& points, const Eigen::Vector3d& odom_position) {
  PointVector selected;
  selected.reserve(points.size());
  for (const Eigen::Vector3d& point : points) {
    const double relative_z = point.z() - initial_odom_z_;
    const double horizontal_range =
        (point.head<2>() - odom_position.head<2>()).norm();
    if (relative_z >= config_.bootstrap_z_min &&
        relative_z <= config_.bootstrap_z_max &&
        horizontal_range >= config_.bootstrap_range_min &&
        horizontal_range <= config_.bootstrap_range_max) {
      selected.push_back(point);
    }
  }
  selected = voxelDownsample(selected, config_.bootstrap_voxel_size);
  if (selected.empty()) {
    return;
  }
  bootstrap_points_.insert(bootstrap_points_.end(), selected.begin(),
                           selected.end());
  bootstrap_points_ =
      voxelDownsample(bootstrap_points_, config_.bootstrap_voxel_size);
  if (bootstrap_points_.size() >
      static_cast<std::size_t>(config_.bootstrap_max_points)) {
    std::shuffle(bootstrap_points_.begin(), bootstrap_points_.end(),
                 sampling_random_);
    bootstrap_points_.resize(
        static_cast<std::size_t>(config_.bootstrap_max_points));
  }
  ++bootstrap_frames_;
}

void TowerProfilePipeline::maybeFit(double stamp_s) {
  if (bootstrap_frames_ < config_.bootstrap_min_frames ||
      (last_fit_time_s_ >= 0.0 &&
       stamp_s - last_fit_time_s_ < config_.fit_interval)) {
    return;
  }
  last_fit_time_s_ = stamp_s;
  state_ = "FITTING";
  TowerProfile candidate;
  if (!estimator_.fit(bootstrap_points_, initial_odom_z_, &candidate)) {
    stable_count_ = 0;
    candidate_model_.reset();
    state_ = "COLLECTING_BOOTSTRAP";
    return;
  }
  if (!candidate_model_) {
    stable_count_ = 1;
  } else {
    const double center_change =
        (candidate.center_xy - candidate_model_->center_xy).norm();
    const double radius_rmse =
        candidate.overlappingRadiusRmse(*candidate_model_);
    stable_count_ = center_change <= config_.stable_center_distance &&
                            radius_rmse <= config_.stable_radius_rmse
                        ? stable_count_ + 1
                        : 1;
  }
  candidate_model_.reset(new TowerProfile(candidate));
  state_ = "VERIFYING_MODEL";
  if (stable_count_ >= config_.stable_fit_count) {
    model_.reset(new TowerProfile(candidate));
    bootstrap_points_.clear();
    state_ = "LEARNING_TOWER";
  }
}

void TowerProfilePipeline::applyRequestedFreeze(
    const Eigen::Vector3d& odom_position) {
  if (!model_ || !stop_requested_) {
    return;
  }
  double limit = hub_z_;
  if (!std::isfinite(limit)) {
    limit = std::isfinite(stop_z_) ? stop_z_ : odom_position.z();
  }
  tracker_.forceFreeze(model_.get(), limit);
  state_ = "TOWER_FROZEN";
}

TowerPipelineOutput TowerProfilePipeline::process(
    const PointVector& points, const Eigen::Vector3d& odom_position,
    double stamp_s) {
  TowerPipelineOutput output;
  if (!odometry_initialized_ || !odom_position.allFinite() ||
      !std::isfinite(stamp_s)) {
    return output;
  }
  if (!model_) {
    accumulateBootstrap(points, odom_position);
    maybeFit(stamp_s);
    if (!model_) {
      return output;
    }
  } else if (stop_requested_) {
    applyRequestedFreeze(odom_position);
  } else if (tracker_.status().frozen) {
    tracker_.extendGuidance(
        model_.get(), odom_position.z() +
                          config_.profile.occlusion_guidance_lookahead);
    state_ = "TOWER_FROZEN";
  } else if (tracker_.updateFreezeState(model_.get(), points,
                                         odom_position)) {
    state_ = "TOWER_FROZEN";
  } else {
    state_ = "LEARNING_TOWER";
    tracker_.track(model_.get(), points);
  }

  applyRequestedFreeze(odom_position);
  output.model_ready = model_ != nullptr;
  output.removal_mask = filter_.removalMask(model_.get(), points);
  return output;
}

}  // namespace tower
}  // namespace wtb_perception
