#include <wtb_perception/tower/tower_profile_estimator.hpp>

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <set>
#include <unordered_map>
#include <utility>

namespace wtb_perception {
namespace tower {
namespace {

constexpr double kPi = 3.14159265358979323846;

double median(std::vector<double> values) {
  if (values.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  const std::size_t middle = values.size() / 2U;
  std::nth_element(values.begin(), values.begin() + middle, values.end());
  const double upper = values[middle];
  if (values.size() % 2U != 0U) {
    return upper;
  }
  std::nth_element(values.begin(), values.begin() + middle - 1U,
                   values.begin() + middle);
  return 0.5 * (values[middle - 1U] + upper);
}

}  // namespace

TowerProfileEstimator::TowerProfileEstimator(const TowerProfileConfig& config,
                                             std::uint32_t random_seed)
    : config_(config), random_(random_seed) {}

int TowerProfileEstimator::heightBin(double z, double origin_z) const {
  return static_cast<int>(
      std::floor((z - origin_z) / config_.height_bin_size));
}

double TowerProfileEstimator::circularCoverage(std::vector<double> angles) {
  if (angles.size() < 2U) {
    return 0.0;
  }
  for (double& angle : angles) {
    angle = std::fmod(angle, 2.0 * kPi);
    if (angle < 0.0) {
      angle += 2.0 * kPi;
    }
  }
  std::sort(angles.begin(), angles.end());
  double largest_gap = angles.front() + 2.0 * kPi - angles.back();
  for (std::size_t i = 1U; i < angles.size(); ++i) {
    largest_gap = std::max(largest_gap, angles[i] - angles[i - 1U]);
  }
  return std::max(0.0, 2.0 * kPi - largest_gap);
}

bool TowerProfileEstimator::circumcircle(const Eigen::Vector2d& p0,
                                         const Eigen::Vector2d& p1,
                                         const Eigen::Vector2d& p2,
                                         Eigen::Vector2d* center,
                                         double* radius) {
  if (center == nullptr || radius == nullptr) {
    return false;
  }
  const double determinant =
      2.0 * (p0.x() * (p1.y() - p2.y()) +
             p1.x() * (p2.y() - p0.y()) +
             p2.x() * (p0.y() - p1.y()));
  if (std::abs(determinant) < 1.0e-7) {
    return false;
  }
  const double a2 = p0.squaredNorm();
  const double b2 = p1.squaredNorm();
  const double c2 = p2.squaredNorm();
  center->x() = (a2 * (p1.y() - p2.y()) + b2 * (p2.y() - p0.y()) +
                 c2 * (p0.y() - p1.y())) /
                determinant;
  center->y() = (a2 * (p2.x() - p1.x()) + b2 * (p0.x() - p2.x()) +
                 c2 * (p1.x() - p0.x())) /
                determinant;
  *radius = (*center - p0).norm();
  return true;
}

std::vector<double> TowerProfileEstimator::monotoneNonincreasing(
    const std::vector<double>& values, const std::vector<double>& weights) {
  struct Block {
    std::size_t begin;
    std::size_t end;
    double value;
    double weight;
  };
  std::vector<Block> blocks;
  blocks.reserve(values.size());
  for (std::size_t i = 0U; i < values.size(); ++i) {
    blocks.push_back({i, i, values[i], std::max(weights[i], 1.0)});
    while (blocks.size() >= 2U &&
           blocks[blocks.size() - 2U].value < blocks.back().value) {
      const Block right = blocks.back();
      blocks.pop_back();
      const Block left = blocks.back();
      blocks.pop_back();
      const double total_weight = left.weight + right.weight;
      blocks.push_back(
          {left.begin, right.end,
           (left.value * left.weight + right.value * right.weight) /
               total_weight,
           total_weight});
    }
  }
  std::vector<double> result(values.size(), 0.0);
  for (const Block& block : blocks) {
    std::fill(result.begin() + block.begin, result.begin() + block.end + 1U,
              block.value);
  }
  return result;
}

bool TowerProfileEstimator::radialPeak(const std::vector<double>& radii,
                                       const std::vector<double>& angles,
                                       double predicted, double search_width,
                                       int min_points, double min_angle_deg,
                                       double distance_threshold,
                                       RadialPeakResult* peak) const {
  if (peak == nullptr || radii.size() != angles.size()) {
    return false;
  }
  std::vector<double> valid_radii;
  std::vector<double> valid_angles;
  valid_radii.reserve(radii.size());
  valid_angles.reserve(angles.size());
  for (std::size_t i = 0U; i < radii.size(); ++i) {
    if (std::isfinite(radii[i]) && radii[i] >= config_.radius_min &&
        radii[i] <= config_.radius_max &&
        (!std::isfinite(predicted) || !std::isfinite(search_width) ||
         std::abs(radii[i] - predicted) <= search_width)) {
      valid_radii.push_back(radii[i]);
      valid_angles.push_back(angles[i]);
    }
  }
  if (valid_radii.size() < static_cast<std::size_t>(min_points)) {
    return false;
  }

  const double width = std::max(0.02, config_.radial_histogram_bin);
  const int histogram_size = static_cast<int>(
      std::ceil((config_.radius_max + width - config_.radius_min) / width));
  std::vector<int> counts(static_cast<std::size_t>(histogram_size), 0);
  for (double radius : valid_radii) {
    int index = static_cast<int>(
        std::floor((radius - config_.radius_min) / width));
    index = std::max(0, std::min(histogram_size - 1, index));
    ++counts[static_cast<std::size_t>(index)];
  }
  std::vector<int> order(static_cast<std::size_t>(histogram_size));
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [&counts](int left, int right) {
    const int left_count = counts[static_cast<std::size_t>(left)];
    const int right_count = counts[static_cast<std::size_t>(right)];
    if (left_count != right_count) {
      return left_count > right_count;
    }
    // NumPy's argsort(counts)[::-1] visits the higher histogram index first
    // when counts are equal.
    return left > right;
  });

  bool found = false;
  RadialPeakResult best;
  const std::size_t candidate_count = std::min<std::size_t>(5U, order.size());
  for (std::size_t candidate_index = 0U; candidate_index < candidate_count;
       ++candidate_index) {
    const int histogram_index = order[candidate_index];
    if (counts[static_cast<std::size_t>(histogram_index)] <
        min_points) {
      break;
    }
    const double histogram_peak =
        config_.radius_min + (static_cast<double>(histogram_index) + 0.5) * width;
    std::vector<double> near_peak;
    for (double radius : valid_radii) {
      if (std::abs(radius - histogram_peak) <= distance_threshold) {
        near_peak.push_back(radius);
      }
    }
    if (near_peak.size() < static_cast<std::size_t>(min_points)) {
      continue;
    }
    const double refined_radius = median(near_peak);
    std::vector<double> inlier_angles;
    std::vector<double> residuals;
    for (std::size_t i = 0U; i < valid_radii.size(); ++i) {
      const double residual = std::abs(valid_radii[i] - refined_radius);
      if (residual <= distance_threshold) {
        inlier_angles.push_back(valid_angles[i]);
        residuals.push_back(residual);
      }
    }
    const double coverage_deg = circularCoverage(inlier_angles) * 180.0 / kPi;
    if (coverage_deg < min_angle_deg) {
      continue;
    }
    RadialPeakResult current;
    current.radius = refined_radius;
    current.support = static_cast<int>(residuals.size());
    current.coverage_deg = coverage_deg;
    current.mad = median(residuals);
    const double distance_penalty =
        std::isfinite(predicted) ? std::abs(refined_radius - predicted) : 0.0;
    current.score = current.support - 10.0 * distance_penalty - 5.0 * current.mad;
    if (!found || current.score > best.score) {
      best = current;
      found = true;
    }
  }
  if (found) {
    *peak = best;
  }
  return found;
}

bool TowerProfileEstimator::profileForCenter(
    const PointVector& points, double origin_z, const Eigen::Vector2d& center,
    ProfileCandidate* candidate) const {
  if (candidate == nullptr) {
    return false;
  }
  std::map<int, std::vector<std::size_t>> groups;
  for (std::size_t i = 0U; i < points.size(); ++i) {
    groups[heightBin(points[i].z(), origin_z)].push_back(i);
  }

  struct BinCandidate {
    int bin;
    double radius;
    int support;
  };
  std::vector<BinCandidate> candidates;
  for (const auto& group : groups) {
    std::vector<double> radii;
    std::vector<double> angles;
    radii.reserve(group.second.size());
    angles.reserve(group.second.size());
    for (std::size_t index : group.second) {
      const Eigen::Vector2d delta = points[index].head<2>() - center;
      radii.push_back(delta.norm());
      angles.push_back(std::atan2(delta.y(), delta.x()));
    }
    RadialPeakResult peak;
    if (radialPeak(radii, angles, std::numeric_limits<double>::quiet_NaN(),
                   std::numeric_limits<double>::quiet_NaN(),
                   config_.min_points_per_bin,
                   config_.min_bootstrap_angle_deg,
                   config_.fit_distance_threshold, &peak)) {
      candidates.push_back({group.first, peak.radius, peak.support});
    }
  }
  if (candidates.empty()) {
    return false;
  }

  std::vector<std::vector<BinCandidate>> segments(1U);
  for (const BinCandidate& item : candidates) {
    if (!segments.back().empty()) {
      const BinCandidate& previous = segments.back().back();
      const int gap = item.bin - previous.bin;
      if (gap > 2 ||
          std::abs(item.radius - previous.radius) > config_.max_profile_step * gap) {
        segments.emplace_back();
      }
    }
    segments.back().push_back(item);
  }
  const auto segment_score = [this](const std::vector<BinCandidate>& segment) {
    const double span =
        (segment.back().bin - segment.front().bin + 1) * config_.height_bin_size;
    double score = 10.0 * span;
    for (const BinCandidate& item : segment) {
      score += item.support;
    }
    return score;
  };
  const auto best_segment = std::max_element(
      segments.begin(), segments.end(),
      [&segment_score](const std::vector<BinCandidate>& left,
                       const std::vector<BinCandidate>& right) {
        return segment_score(left) < segment_score(right);
      });
  const double span =
      (best_segment->back().bin - best_segment->front().bin + 1) *
      config_.height_bin_size;
  if (best_segment->size() < static_cast<std::size_t>(config_.min_profile_bins) ||
      span < config_.min_height_span) {
    return false;
  }

  std::vector<double> raw_radii;
  std::vector<double> weights;
  for (const BinCandidate& item : *best_segment) {
    raw_radii.push_back(item.radius);
    weights.push_back(item.support);
  }
  const std::vector<double> smooth_radii =
      monotoneNonincreasing(raw_radii, weights);
  candidate->radii.clear();
  candidate->supports.clear();
  for (std::size_t i = 0U; i < best_segment->size(); ++i) {
    candidate->radii[(*best_segment)[i].bin] = smooth_radii[i];
    candidate->supports[(*best_segment)[i].bin] = (*best_segment)[i].support;
  }

  std::vector<double> residuals;
  int total_inliers = 0;
  for (const Eigen::Vector3d& point : points) {
    const auto radius = candidate->radii.find(heightBin(point.z(), origin_z));
    if (radius == candidate->radii.end()) {
      continue;
    }
    const double error = std::abs((point.head<2>() - center).norm() - radius->second);
    if (error <= config_.fit_distance_threshold) {
      residuals.push_back(error);
      ++total_inliers;
    }
  }
  candidate->fit_mad = median(residuals);
  candidate->score = total_inliers + 20.0 * candidate->radii.size() -
                     100.0 * candidate->fit_mad;
  return true;
}

Eigen::Vector2d TowerProfileEstimator::refineCenter(
    const PointVector& points, double origin_z,
    const Eigen::Vector2d& initial_center, double* condition) const {
  Eigen::Vector2d center = initial_center;
  *condition = std::numeric_limits<double>::infinity();
  for (int iteration = 0; iteration < 6; ++iteration) {
    ProfileCandidate profile;
    if (!profileForCenter(points, origin_z, center, &profile)) {
      break;
    }
    Eigen::Matrix2d hessian = Eigen::Matrix2d::Zero();
    Eigen::Vector2d gradient = Eigen::Vector2d::Zero();
    int inlier_count = 0;
    for (const Eigen::Vector3d& point : points) {
      const auto target = profile.radii.find(heightBin(point.z(), origin_z));
      if (target == profile.radii.end()) {
        continue;
      }
      const Eigen::Vector2d delta = point.head<2>() - center;
      const double rho = std::max(delta.norm(), 1.0e-6);
      const double residual = rho - target->second;
      if (std::abs(residual) > 2.0 * config_.fit_distance_threshold) {
        continue;
      }
      const Eigen::RowVector2d jacobian = -delta.transpose() / rho;
      const double huber = config_.fit_distance_threshold;
      const double weight = std::abs(residual) > huber
                                ? huber / std::max(std::abs(residual), 1.0e-9)
                                : 1.0;
      hessian += weight * jacobian.transpose() * jacobian;
      gradient += weight * jacobian.transpose() * residual;
      ++inlier_count;
    }
    if (inlier_count < 20) {
      break;
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(hessian);
    if (solver.info() != Eigen::Success || solver.eigenvalues().minCoeff() <= 0.0) {
      break;
    }
    *condition = solver.eigenvalues().maxCoeff() /
                 solver.eigenvalues().minCoeff();
    Eigen::Vector2d step =
        -(hessian + Eigen::Matrix2d::Identity() * 1.0e-6).ldlt().solve(gradient);
    const double step_norm = step.norm();
    if (step_norm > 0.20) {
      step *= 0.20 / step_norm;
    }
    center += step;
    if (step_norm < 1.0e-4) {
      break;
    }
  }
  return center;
}

bool TowerProfileEstimator::fit(const PointVector& input_points, double origin_z,
                                TowerProfile* profile) {
  if (profile == nullptr ||
      input_points.size() < static_cast<std::size_t>(
                                std::max(100, config_.min_points_per_bin * 5))) {
    return false;
  }

  PointVector points = input_points;
  if (points.size() > static_cast<std::size_t>(config_.fit_max_points)) {
    std::shuffle(points.begin(), points.end(), random_);
    points.resize(static_cast<std::size_t>(config_.fit_max_points));
  }
  std::map<int, std::vector<std::size_t>> groups;
  for (std::size_t i = 0U; i < points.size(); ++i) {
    groups[heightBin(points[i].z(), origin_z)].push_back(i);
  }
  std::vector<const std::vector<std::size_t>*> valid_groups;
  for (const auto& group : groups) {
    if (group.second.size() >= 3U) {
      valid_groups.push_back(&group.second);
    }
  }
  if (valid_groups.empty()) {
    return false;
  }

  bool found = false;
  double best_score = -std::numeric_limits<double>::infinity();
  Eigen::Vector2d best_center = Eigen::Vector2d::Zero();
  std::uniform_int_distribution<std::size_t> group_distribution(
      0U, valid_groups.size() - 1U);
  for (int iteration = 0; iteration < std::max(1, config_.ransac_iterations);
       ++iteration) {
    const std::vector<std::size_t>& group =
        *valid_groups[group_distribution(random_)];
    std::uniform_int_distribution<std::size_t> point_distribution(
        0U, group.size() - 1U);
    std::size_t first = point_distribution(random_);
    std::size_t second = point_distribution(random_);
    std::size_t third = point_distribution(random_);
    while (second == first) {
      second = point_distribution(random_);
    }
    while (third == first || third == second) {
      third = point_distribution(random_);
    }
    Eigen::Vector2d center;
    double radius = 0.0;
    if (!circumcircle(points[group[first]].head<2>(),
                      points[group[second]].head<2>(),
                      points[group[third]].head<2>(), &center, &radius) ||
        radius < config_.radius_min || radius > config_.radius_max) {
      continue;
    }
    ProfileCandidate candidate;
    if (profileForCenter(points, origin_z, center, &candidate) &&
        (!found || candidate.score > best_score)) {
      found = true;
      best_score = candidate.score;
      best_center = center;
    }
  }
  if (!found) {
    return false;
  }

  double condition = std::numeric_limits<double>::infinity();
  const Eigen::Vector2d refined_center =
      refineCenter(points, origin_z, best_center, &condition);
  ProfileCandidate result;
  if (!profileForCenter(points, origin_z, refined_center, &result) ||
      !std::isfinite(condition) || condition > config_.max_center_condition) {
    return false;
  }

  profile->origin_z = origin_z;
  profile->bin_size = config_.height_bin_size;
  profile->center_xy = refined_center;
  profile->radii = result.radii;
  profile->supports = result.supports;
  profile->confirmed.clear();
  for (const auto& item : result.radii) {
    profile->confirmed.insert(item.first);
  }
  profile->guidance_radii.clear();
  profile->fit_mad = result.fit_mad;
  profile->center_condition = condition;
  return true;
}

}  // namespace tower
}  // namespace wtb_perception
