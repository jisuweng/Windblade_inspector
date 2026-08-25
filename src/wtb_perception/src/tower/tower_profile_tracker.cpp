#include <wtb_perception/tower/tower_profile_tracker.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <vector>

namespace wtb_perception {
namespace tower {

TowerProfileTracker::TowerProfileTracker(const TowerProfileConfig& config)
    : config_(config), peak_estimator_(config) {}

void TowerProfileTracker::reset() { status_ = TowerTrackingStatus(); }

void TowerProfileTracker::extendGuidance(TowerProfile* profile,
                                         double target_z) const {
  if (profile == nullptr || profile->confirmed.empty() ||
      !std::isfinite(target_z)) {
    return;
  }
  const int highest = *profile->confirmed.rbegin();
  const int target_bin = profile->binIndex(target_z);
  if (target_bin <= highest) {
    return;
  }
  const double slope = std::min(
      0.0, std::max(-config_.max_taper_per_meter, profile->localSlope()));
  for (int bin = highest + 1; bin <= target_bin; ++bin) {
    const double radius = profile->radii.at(highest) +
                          slope * (bin - highest) * profile->bin_size;
    profile->guidance_radii[bin] = std::max(config_.radius_min, radius);
  }
}

void TowerProfileTracker::forceFreeze(TowerProfile* profile,
                                      double guidance_limit_z) {
  status_.frozen = true;
  extendGuidance(profile, guidance_limit_z);
  if (profile == nullptr || !std::isfinite(guidance_limit_z)) {
    return;
  }
  const int maximum_bin = profile->binIndex(guidance_limit_z);
  for (auto item = profile->guidance_radii.begin();
       item != profile->guidance_radii.end();) {
    if (item->first > maximum_bin) {
      item = profile->guidance_radii.erase(item);
    } else {
      ++item;
    }
  }
}

void TowerProfileTracker::track(TowerProfile* profile,
                                const PointVector& points) {
  if (profile == nullptr || points.empty() || profile->confirmed.empty() ||
      status_.frozen) {
    return;
  }

  std::map<int, std::vector<const Eigen::Vector3d*>> groups;
  for (const Eigen::Vector3d& point : points) {
    groups[profile->binIndex(point.z())].push_back(&point);
  }
  int highest = *profile->confirmed.rbegin();
  const int lowest = *profile->confirmed.begin();
  for (const auto& group : groups) {
    const int bin = group.first;
    if (bin < lowest || bin > highest + config_.max_predicted_bins) {
      continue;
    }
    const RadiusEstimate predicted = profile->radiusForBin(bin, config_);
    if (!predicted.valid) {
      continue;
    }
    std::vector<double> radii;
    std::vector<double> angles;
    radii.reserve(group.second.size());
    angles.reserve(group.second.size());
    for (const Eigen::Vector3d* point : group.second) {
      const Eigen::Vector2d delta = point->head<2>() - profile->center_xy;
      radii.push_back(delta.norm());
      angles.push_back(std::atan2(delta.y(), delta.x()));
    }
    TowerProfileEstimator::RadialPeakResult peak;
    if (!peak_estimator_.radialPeak(
            radii, angles, predicted.radius, config_.tracking_search_width,
            config_.tracking_min_points, config_.tracking_min_angle_deg,
            config_.tracking_distance_threshold, &peak)) {
      continue;
    }

    double measured = peak.radius;
    const auto lower = profile->confirmed.lower_bound(bin);
    if (lower != profile->confirmed.begin()) {
      const int lower_bin = *std::prev(lower);
      const double lower_radius = profile->radii.at(lower_bin);
      measured = std::min(measured,
                          lower_radius + config_.max_radius_increase);
      const double minimum_allowed =
          lower_radius - config_.max_taper_per_meter *
                             (bin - lower_bin) * profile->bin_size;
      measured = std::max(measured, minimum_allowed);
    }
    measured = std::max(config_.radius_min,
                        std::min(config_.radius_max, measured));
    if (predicted.confirmed) {
      const double alpha =
          std::max(0.0, std::min(1.0, config_.tracking_alpha));
      profile->radii[bin] =
          (1.0 - alpha) * profile->radii.at(bin) + alpha * measured;
    } else {
      profile->radii[bin] = measured;
      profile->confirmed.insert(bin);
    }
    profile->supports[bin] = peak.support;
    highest = std::max(highest, bin);
  }
}

bool TowerProfileTracker::updateFreezeState(
    TowerProfile* profile, const PointVector& points,
    const Eigen::Vector3d& odom_position) {
  if (profile == nullptr || points.empty() || status_.frozen) {
    return status_.frozen;
  }

  const double window = std::max(config_.height_bin_size,
                                 config_.occlusion_monitor_z_window);
  std::map<int, std::vector<const Eigen::Vector3d*>> local_groups;
  for (const Eigen::Vector3d& point : points) {
    if (std::abs(point.z() - odom_position.z()) <= window) {
      local_groups[profile->binIndex(point.z())].push_back(&point);
    }
  }

  int shell_points = 0;
  int outer_points = 0;
  int jump_bins = 0;
  std::set<int> supported_bins;
  for (const auto& group : local_groups) {
    const RadiusEstimate expected = profile->radiusForBin(group.first, config_);
    if (!expected.valid) {
      continue;
    }
    std::vector<double> radii;
    std::vector<double> angles;
    radii.reserve(group.second.size());
    angles.reserve(group.second.size());
    int bin_shell_points = 0;
    for (const Eigen::Vector3d* point : group.second) {
      const Eigen::Vector2d delta = point->head<2>() - profile->center_xy;
      const double radius = delta.norm();
      const double radial_error = radius - expected.radius;
      radii.push_back(radius);
      angles.push_back(std::atan2(delta.y(), delta.x()));
      if (std::abs(radial_error) <= config_.occlusion_shell_width) {
        ++bin_shell_points;
      }
      if (radial_error >= config_.occlusion_outer_margin &&
          radial_error <= config_.occlusion_max_radial_offset) {
        ++outer_points;
      }
    }
    shell_points += bin_shell_points;
    if (bin_shell_points >= config_.tracking_min_points) {
      supported_bins.insert(group.first);
    }

    TowerProfileEstimator::RadialPeakResult peak;
    if (peak_estimator_.radialPeak(
            radii, angles, std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::quiet_NaN(),
            config_.tracking_min_points, config_.tracking_min_angle_deg,
            config_.tracking_distance_threshold, &peak) &&
        std::abs(peak.radius - expected.radius) >=
            config_.occlusion_radius_jump) {
      ++jump_bins;
    }
  }

  status_.shell_points = shell_points;
  status_.outer_points = outer_points;
  status_.outer_fraction = static_cast<double>(outer_points) /
                           std::max(1, shell_points + outer_points);
  status_.jump_bins = jump_bins;

  const int first_bin = profile->binIndex(odom_position.z() - window);
  const int last_bin = profile->binIndex(odom_position.z() + window);
  std::vector<int> expected_bins;
  for (int bin = first_bin; bin <= last_bin; ++bin) {
    if (profile->radiusForBin(bin, config_).valid) {
      expected_bins.push_back(bin);
    }
  }
  int missing_bins = 0;
  if (expected_bins.size() >=
          static_cast<std::size_t>(config_.occlusion_min_supported_bins) &&
      local_groups.size() >=
          static_cast<std::size_t>(config_.occlusion_min_supported_bins)) {
    for (int bin : expected_bins) {
      if (supported_bins.count(bin) == 0U) {
        ++missing_bins;
      }
    }
  }
  status_.missing_bins = missing_bins;

  const bool has_gap =
      missing_bins >= config_.occlusion_min_missing_bins;
  const bool has_jump = jump_bins >= config_.occlusion_min_jump_bins;
  const bool has_outer =
      outer_points >= config_.occlusion_min_outer_points &&
      status_.outer_fraction >= config_.occlusion_min_outer_fraction;
  status_.signals = static_cast<int>(has_gap) + static_cast<int>(has_jump) +
                    static_cast<int>(has_outer);
  const bool severe = status_.signals >=
                      std::max(1, config_.occlusion_required_signals);
  status_.occlusion_frames = severe ? status_.occlusion_frames + 1 : 0;
  if (status_.occlusion_frames >=
      std::max(1, config_.occlusion_consecutive_frames)) {
    status_.frozen = true;
    extendGuidance(profile,
                   odom_position.z() + config_.occlusion_guidance_lookahead);
  }
  return status_.frozen;
}

}  // namespace tower
}  // namespace wtb_perception
