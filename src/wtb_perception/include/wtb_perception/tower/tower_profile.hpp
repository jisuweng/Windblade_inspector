#pragma once

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <utility>
#include <vector>

namespace wtb_perception {
namespace tower {

struct TowerProfileConfig {
  double height_bin_size = 0.5;
  double radius_min = 0.6;
  double radius_max = 3.5;
  double radial_histogram_bin = 0.08;
  double fit_distance_threshold = 0.20;
  int min_points_per_bin = 12;
  int min_profile_bins = 10;
  double min_height_span = 6.0;
  double min_bootstrap_angle_deg = 35.0;
  double max_profile_step = 0.12;
  double max_center_condition = 500.0;
  int fit_max_points = 25000;
  int ransac_iterations = 300;

  double tracking_lookahead = 3.0;
  double tracking_search_width = 0.40;
  double tracking_distance_threshold = 0.18;
  int tracking_min_points = 8;
  double tracking_min_angle_deg = 12.0;
  double tracking_alpha = 0.25;
  double max_taper_per_meter = 0.04;
  double max_radius_increase = 0.06;
  int max_predicted_bins = 4;

  double occlusion_monitor_z_window = 3.0;
  double occlusion_shell_width = 0.25;
  double occlusion_outer_margin = 0.30;
  double occlusion_max_radial_offset = 3.0;
  int occlusion_min_outer_points = 30;
  double occlusion_min_outer_fraction = 0.55;
  int occlusion_min_supported_bins = 4;
  int occlusion_min_missing_bins = 2;
  double occlusion_radius_jump = 0.35;
  int occlusion_min_jump_bins = 2;
  int occlusion_required_signals = 2;
  int occlusion_consecutive_frames = 5;
  double occlusion_guidance_lookahead = 4.0;

  double confirmed_inner_margin = 0.30;
  double confirmed_outer_margin = 0.25;
  double predicted_inner_margin = 0.18;
  double predicted_outer_margin = 0.15;
  bool remove_solid_tower = true;
};

struct RadiusEstimate {
  bool valid = false;
  bool confirmed = false;
  double radius = 0.0;
};

struct TowerProfile {
  double origin_z = 0.0;
  double bin_size = 0.5;
  Eigen::Vector2d center_xy = Eigen::Vector2d::Zero();
  std::map<int, double> radii;
  std::map<int, int> supports;
  std::set<int> confirmed;
  std::map<int, double> guidance_radii;
  double fit_mad = std::numeric_limits<double>::infinity();
  double center_condition = std::numeric_limits<double>::infinity();

  int binIndex(double z) const {
    return static_cast<int>(std::floor((z - origin_z) / bin_size));
  }

  double localSlope() const {
    if (confirmed.size() < 2U) {
      return 0.0;
    }

    std::vector<int> bins(confirmed.begin(), confirmed.end());
    const std::size_t first = bins.size() > 8U ? bins.size() - 8U : 0U;
    double mean_height = 0.0;
    double mean_radius = 0.0;
    const double count = static_cast<double>(bins.size() - first);
    for (std::size_t i = first; i < bins.size(); ++i) {
      mean_height += static_cast<double>(bins[i]) * bin_size;
      mean_radius += radii.at(bins[i]);
    }
    mean_height /= count;
    mean_radius /= count;

    double numerator = 0.0;
    double denominator = 0.0;
    for (std::size_t i = first; i < bins.size(); ++i) {
      const double height_delta = static_cast<double>(bins[i]) * bin_size - mean_height;
      numerator += height_delta * (radii.at(bins[i]) - mean_radius);
      denominator += height_delta * height_delta;
    }
    return denominator < 1.0e-12 ? 0.0 : numerator / denominator;
  }

  RadiusEstimate radiusForBin(int bin_index,
                              const TowerProfileConfig& config) const {
    const auto measured = radii.find(bin_index);
    if (measured != radii.end()) {
      return {true, true, measured->second};
    }
    const auto guidance = guidance_radii.find(bin_index);
    if (guidance != guidance_radii.end()) {
      return {true, false, guidance->second};
    }
    if (confirmed.empty()) {
      return {};
    }

    const auto upper = confirmed.upper_bound(bin_index);
    const bool has_upper = upper != confirmed.end();
    const bool has_lower = upper != confirmed.begin();
    if (has_lower && has_upper) {
      const int lower_bin = *std::prev(upper);
      const int upper_bin = *upper;
      if (upper_bin - lower_bin <= config.max_predicted_bins + 1) {
        const double fraction = static_cast<double>(bin_index - lower_bin) /
                                static_cast<double>(upper_bin - lower_bin);
        const double radius = (1.0 - fraction) * radii.at(lower_bin) +
                              fraction * radii.at(upper_bin);
        return {true, false, radius};
      }
    }
    if (has_lower) {
      const int lower_bin = *std::prev(upper);
      const int delta_bins = bin_index - lower_bin;
      if (delta_bins <= config.max_predicted_bins &&
          delta_bins * bin_size <= config.tracking_lookahead) {
        const double slope = std::min(
            0.0, std::max(-config.max_taper_per_meter, localSlope()));
        const double radius = radii.at(lower_bin) + slope * delta_bins * bin_size;
        return {true, false, std::max(config.radius_min, radius)};
      }
    }
    return {};
  }

  double overlappingRadiusRmse(const TowerProfile& other) const {
    double squared_error = 0.0;
    std::size_t count = 0U;
    for (const auto& item : radii) {
      const auto match = other.radii.find(item.first);
      if (match == other.radii.end()) {
        continue;
      }
      const double error = item.second - match->second;
      squared_error += error * error;
      ++count;
    }
    return count == 0U
               ? std::numeric_limits<double>::infinity()
               : std::sqrt(squared_error / static_cast<double>(count));
  }
};

}  // namespace tower
}  // namespace wtb_perception
