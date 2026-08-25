#include "wtb_perception/fermat_hub_refinement.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <queue>
#include <set>
#include <sstream>
#include <tuple>
#include <utility>

#include <Eigen/Geometry>

namespace wtb_perception {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1.0e-12;
using Key = std::array<std::int64_t, 3>;

double clamp(double value, double lower = 0.0, double upper = 1.0) {
  return std::min(upper, std::max(lower, value));
}

bool finite(const Eigen::Vector3d& value) {
  return value.array().isFinite().all();
}

bool normalize(const Eigen::Vector3d& value, Eigen::Vector3d* result) {
  const double norm = value.norm();
  if (!finite(value) || !std::isfinite(norm) || norm <= kEpsilon) return false;
  *result = value / norm;
  return true;
}

double percentile(std::vector<double> values, double percent) {
  if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
  std::sort(values.begin(), values.end());
  const double position = clamp(percent, 0.0, 100.0) * 0.01 *
                          static_cast<double>(values.size() - 1);
  const std::size_t lower = static_cast<std::size_t>(std::floor(position));
  const std::size_t upper = static_cast<std::size_t>(std::ceil(position));
  return values[lower] + (position - lower) * (values[upper] - values[lower]);
}

double median(std::vector<double> values) {
  return percentile(std::move(values), 50.0);
}

Key voxelKey(const Eigen::Vector3d& point, double resolution) {
  const Eigen::Array3d scaled = (point / resolution).array().floor();
  return Key{{static_cast<std::int64_t>(scaled.x()),
              static_cast<std::int64_t>(scaled.y()),
              static_cast<std::int64_t>(scaled.z())}};
}

Eigen::Vector3d keyCenter(const Key& key, double resolution) {
  return resolution * Eigen::Vector3d(key[0] + 0.5, key[1] + 0.5,
                                       key[2] + 0.5);
}

std::array<double, 3> triangleAngles(
    const std::array<Eigen::Vector2d, 3>& points, bool* valid) {
  std::array<double, 3> angles{{0.0, 0.0, 0.0}};
  *valid = true;
  for (int index = 0; index < 3; ++index) {
    const Eigen::Vector2d left = points[(index + 1) % 3] - points[index];
    const Eigen::Vector2d right = points[(index + 2) % 3] - points[index];
    const double denominator = left.norm() * right.norm();
    if (denominator <= kEpsilon) {
      *valid = false;
      return angles;
    }
    angles[index] = std::acos(clamp(left.dot(right) / denominator, -1.0, 1.0)) *
                    180.0 / kPi;
  }
  return angles;
}

std::pair<Eigen::Vector3d, Eigen::Vector3d> planeBasis(
    const Eigen::Vector3d& normal) {
  const Eigen::Vector3d arbitrary =
      std::abs(normal.x()) < 0.9 ? Eigen::Vector3d::UnitX()
                                 : Eigen::Vector3d::UnitY();
  Eigen::Vector3d first;
  normalize(normal.cross(arbitrary), &first);
  Eigen::Vector3d second;
  normalize(normal.cross(first), &second);
  return std::make_pair(first, second);
}

struct ClusterSolution {
  bool valid{false};
  Eigen::Vector3d hub{Eigen::Vector3d::Zero()};
  std::array<Eigen::Vector3d, 3> centers;
  std::array<Eigen::Vector3d, 3> directions;
  std::array<int, 3> sizes{{0, 0, 0}};
  double eps{0.0};
};

bool frontReferenceDirections(
    const FermatRefinementInput& input, const Eigen::Vector3d& normal,
    const FermatRefinementConfig& config,
    std::array<Eigen::Vector3d, 3>* references) {
  if (!config.validate_front_directions ||
      input.blade_hint_points.size() != input.blade_hint_labels.size()) {
    return false;
  }
  for (int label = 0; label < 3; ++label) {
    std::vector<double> radii;
    std::vector<Eigen::Vector3d> planar_vectors;
    for (std::size_t index = 0; index < input.blade_hint_points.size();
         ++index) {
      if (input.blade_hint_labels[index] != label ||
          !finite(input.blade_hint_points[index])) {
        continue;
      }
      const Eigen::Vector3d relative =
          input.blade_hint_points[index] - input.plane_reference;
      const Eigen::Vector3d planar =
          relative - relative.dot(normal) * normal;
      const double radius = planar.norm();
      if (std::isfinite(radius) && radius >= config.min_ring_radius_m) {
        radii.push_back(radius);
        planar_vectors.push_back(planar);
      }
    }
    if (radii.size() <
        static_cast<std::size_t>(config.min_scale_points_per_blade)) {
      return false;
    }
    const double outer_limit = percentile(radii, 50.0);
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    int outer_count = 0;
    for (std::size_t index = 0; index < radii.size(); ++index) {
      if (radii[index] < outer_limit) continue;
      Eigen::Vector3d direction;
      if (!normalize(planar_vectors[index], &direction)) continue;
      sum += direction;
      ++outer_count;
    }
    if (outer_count < config.min_scale_points_per_blade ||
        !normalize(sum, &(*references)[label])) {
      return false;
    }
  }
  return true;
}

std::vector<int> dbscan(const std::vector<Eigen::Vector2d>& points,
                        double eps, int minimum_samples) {
  const int undefined = -2;
  const int noise = -1;
  std::vector<int> labels(points.size(), undefined);
  const double eps_squared = eps * eps;
  auto neighbors = [&](std::size_t index) {
    std::vector<std::size_t> values;
    for (std::size_t other = 0; other < points.size(); ++other) {
      if ((points[index] - points[other]).squaredNorm() <= eps_squared) {
        values.push_back(other);
      }
    }
    return values;
  };
  int cluster = 0;
  for (std::size_t index = 0; index < points.size(); ++index) {
    if (labels[index] != undefined) continue;
    std::vector<std::size_t> seeds = neighbors(index);
    if (static_cast<int>(seeds.size()) < minimum_samples) {
      labels[index] = noise;
      continue;
    }
    labels[index] = cluster;
    std::queue<std::size_t> pending;
    std::vector<bool> queued(points.size(), false);
    for (std::size_t seed : seeds) {
      if (seed != index) {
        pending.push(seed);
        queued[seed] = true;
      }
    }
    while (!pending.empty()) {
      const std::size_t current = pending.front();
      pending.pop();
      if (labels[current] == noise) labels[current] = cluster;
      if (labels[current] != undefined) continue;
      labels[current] = cluster;
      const std::vector<std::size_t> expanded = neighbors(current);
      if (static_cast<int>(expanded.size()) >= minimum_samples) {
        for (std::size_t item : expanded) {
          if (!queued[item] &&
              (labels[item] == undefined || labels[item] == noise)) {
            pending.push(item);
            queued[item] = true;
          }
        }
      }
    }
    ++cluster;
  }
  return labels;
}

ClusterSolution solveLayer(const std::vector<Eigen::Vector3d>& hits,
                           const Eigen::Vector3d& center,
                           const Eigen::Vector3d& first,
                           const Eigen::Vector3d& second,
                           const Eigen::Vector3d& normal,
                           double radius,
                           const FermatRefinementConfig& config,
                           const std::array<Eigen::Vector3d, 3>*
                               front_references) {
  ClusterSolution result;
  if (hits.size() < static_cast<std::size_t>(3 * config.min_cluster_points)) {
    return result;
  }
  std::vector<Eigen::Vector2d> points_2d;
  std::vector<double> axial;
  points_2d.reserve(hits.size());
  axial.reserve(hits.size());
  for (const auto& hit : hits) {
    const Eigen::Vector3d relative = hit - center;
    points_2d.emplace_back(relative.dot(first), relative.dot(second));
    axial.push_back(relative.dot(normal));
  }
  for (double eps : config.dbscan_eps_m) {
    const std::vector<int> labels =
        dbscan(points_2d, eps, config.dbscan_min_samples);
    std::set<int> clusters;
    for (int label : labels) if (label >= 0) clusters.insert(label);
    if (clusters.size() != 3) continue;
    std::array<Eigen::Vector2d, 3> centers_2d;
    std::array<double, 3> axial_centers{{0.0, 0.0, 0.0}};
    std::array<double, 3> axial_spreads{{0.0, 0.0, 0.0}};
    std::array<int, 3> sizes{{0, 0, 0}};
    bool enough = true;
    int output_index = 0;
    for (int label : clusters) {
      std::vector<std::size_t> ids;
      for (std::size_t index = 0; index < labels.size(); ++index) {
        if (labels[index] == label) ids.push_back(index);
      }
      if (static_cast<int>(ids.size()) < config.min_cluster_points) {
        enough = false;
        break;
      }
      sizes[output_index] = static_cast<int>(ids.size());
      std::vector<double> xs, ys, axial_values;
      for (std::size_t id : ids) {
        xs.push_back(points_2d[id].x());
        ys.push_back(points_2d[id].y());
        axial_values.push_back(axial[id]);
      }
      const Eigen::Vector2d robust_center(median(xs), median(ys));
      if (ids.size() >= 5) {
        std::vector<double> distances;
        for (std::size_t id : ids) {
          distances.push_back((points_2d[id] - robust_center).norm());
        }
        const double limit = percentile(distances, 80.0);
        xs.clear(); ys.clear(); axial_values.clear();
        for (std::size_t id : ids) {
          if ((points_2d[id] - robust_center).norm() <= limit) {
            xs.push_back(points_2d[id].x());
            ys.push_back(points_2d[id].y());
            axial_values.push_back(axial[id]);
          }
        }
      }
      centers_2d[output_index] = Eigen::Vector2d(
          std::accumulate(xs.begin(), xs.end(), 0.0) / xs.size(),
          std::accumulate(ys.begin(), ys.end(), 0.0) / ys.size());
      axial_centers[output_index] = median(axial_values);
      const auto limits = std::minmax_element(axial_values.begin(),
                                              axial_values.end());
      axial_spreads[output_index] = *limits.second - *limits.first;
      ++output_index;
    }
    if (!enough) continue;
    std::array<int, 3> order{{0, 1, 2}};
    std::sort(order.begin(), order.end(), [&](int left, int right) {
      return std::atan2(centers_2d[left].y(), centers_2d[left].x()) <
             std::atan2(centers_2d[right].y(), centers_2d[right].x());
    });
    std::array<Eigen::Vector2d, 3> sorted_centers;
    std::array<double, 3> sorted_axial;
    std::array<double, 3> sorted_spreads;
    std::array<int, 3> sorted_sizes;
    for (int index = 0; index < 3; ++index) {
      sorted_centers[index] = centers_2d[order[index]];
      sorted_axial[index] = axial_centers[order[index]];
      sorted_spreads[index] = axial_spreads[order[index]];
      sorted_sizes[index] = sizes[order[index]];
    }
    const double axial_limit = config.axial_consistency_voxels *
                                   config.resolution_m +
                               radius * std::sin(config.ring_normal_uncertainty_deg *
                                                 kPi / 180.0);
    const auto axial_range = std::minmax_element(sorted_axial.begin(),
                                                 sorted_axial.end());
    if (*axial_range.second - *axial_range.first > axial_limit ||
        *std::max_element(sorted_spreads.begin(), sorted_spreads.end()) >
            axial_limit) {
      continue;
    }
    const double twice_area = std::abs(
        (sorted_centers[1] - sorted_centers[0]).x() *
            (sorted_centers[2] - sorted_centers[0]).y() -
        (sorted_centers[1] - sorted_centers[0]).y() *
            (sorted_centers[2] - sorted_centers[0]).x());
    if (0.5 * twice_area < config.min_triangle_area_ratio * radius * radius) {
      continue;
    }
    bool valid_angles = false;
    const auto angles = triangleAngles(sorted_centers, &valid_angles);
    if (!valid_angles ||
        *std::max_element(angles.begin(), angles.end()) >=
            config.max_triangle_angle_deg) {
      continue;
    }
    Eigen::Vector2d fermat;
    if (!FermatHubRefinement::strictFermatPoint(sorted_centers, &fermat)) {
      continue;
    }
    const double axial_correction = median(
        std::vector<double>(sorted_axial.begin(), sorted_axial.end()));
    const Eigen::Vector3d effective_center = center + axial_correction * normal;
    result.hub = effective_center + fermat.x() * first + fermat.y() * second;
    bool directions_valid = true;
    for (int index = 0; index < 3; ++index) {
      result.centers[index] = effective_center +
                              sorted_centers[index].x() * first +
                              sorted_centers[index].y() * second;
      if (!normalize(result.centers[index] - result.hub,
                     &result.directions[index])) {
        directions_valid = false;
      }
      result.sizes[index] = sorted_sizes[index];
    }
    if (!directions_valid) continue;
    double maximum_ray_error = 0.0;
    for (int first_id = 0; first_id < 3; ++first_id) {
      for (int second_id = first_id + 1; second_id < 3; ++second_id) {
        const double angle = std::acos(clamp(
            result.directions[first_id].dot(result.directions[second_id]),
            -1.0, 1.0)) * 180.0 / kPi;
        maximum_ray_error = std::max(maximum_ray_error,
                                     std::abs(angle - 120.0));
      }
    }
    if (maximum_ray_error > config.fermat_ray_tolerance_deg) continue;
    if (front_references != nullptr) {
      std::array<int, 3> permutation{{0, 1, 2}};
      std::pair<double, double> best(
          std::numeric_limits<double>::infinity(),
          std::numeric_limits<double>::infinity());
      do {
        std::array<double, 3> errors;
        for (int index = 0; index < 3; ++index) {
          errors[index] = std::acos(clamp(
              (*front_references)[index].dot(
                  result.directions[permutation[index]]),
              -1.0, 1.0)) * 180.0 / kPi;
        }
        best = std::min(best, std::make_pair(
            *std::max_element(errors.begin(), errors.end()),
            std::accumulate(errors.begin(), errors.end(), 0.0)));
      } while (std::next_permutation(permutation.begin(), permutation.end()));
      if (best.first > config.front_direction_tolerance_deg) continue;
    }
    result.valid = true;
    result.eps = eps;
    return result;
  }
  return result;
}

}  // namespace

FermatHubRefinement::FermatHubRefinement(
    const FermatRefinementConfig& config)
    : config_(config) {
  config_.resolution_m = std::max(0.01, config_.resolution_m);
  config_.depth_step_m = std::max(0.5 * config_.resolution_m,
                                  config_.depth_step_m);
  config_.ring_arc_step_m = std::max(0.25 * config_.resolution_m,
                                     config_.ring_arc_step_m);
  config_.search_margin_m = std::max(config_.resolution_m,
                                     config_.search_margin_m);
  config_.min_ring_radius_m = std::max(2.0 * config_.resolution_m,
                                       config_.min_ring_radius_m);
  config_.ring_candidate_count = std::max(1, config_.ring_candidate_count);
  config_.locked_radius_neighbor_count =
      std::max(0, config_.locked_radius_neighbor_count);
  config_.locked_radius_neighbor_step_m = std::max(
      0.5 * config_.resolution_m, config_.locked_radius_neighbor_step_m);
  config_.locked_radius_fallback_failures =
      std::max(1, config_.locked_radius_fallback_failures);
  config_.min_scale_points_per_blade =
      std::max(3, config_.min_scale_points_per_blade);
  config_.dbscan_min_samples = std::max(1, config_.dbscan_min_samples);
  config_.min_cluster_points = std::max(config_.dbscan_min_samples,
                                        config_.min_cluster_points);
  config_.front_direction_tolerance_deg =
      std::max(1.0, config_.front_direction_tolerance_deg);
  if (config_.dbscan_eps_m.empty()) {
    config_.dbscan_eps_m.push_back(2.5 * config_.resolution_m);
  }
  for (double& eps : config_.dbscan_eps_m) {
    eps = std::max(0.5 * config_.resolution_m, eps);
  }
  std::sort(config_.dbscan_eps_m.begin(), config_.dbscan_eps_m.end());
}

void FermatHubRefinement::reset() {
  locked_ring_radius_m_ = std::numeric_limits<double>::quiet_NaN();
  locked_radius_failures_ = 0;
}

const FermatRefinementConfig& FermatHubRefinement::config() const {
  return config_;
}

bool FermatHubRefinement::strictFermatPoint(
    const std::array<Eigen::Vector2d, 3>& triangle,
    Eigen::Vector2d* result, std::string* reason) {
  bool valid = false;
  const auto angles = triangleAngles(triangle, &valid);
  if (!valid || *std::max_element(angles.begin(), angles.end()) >= 120.0) {
    if (reason) *reason = "strict Fermat point requires all angles below 120deg";
    return false;
  }
  std::array<double, 3> weights;
  double weight_sum = 0.0;
  for (int index = 0; index < 3; ++index) {
    const double opposite =
        (triangle[(index + 1) % 3] - triangle[(index + 2) % 3]).norm();
    const double denominator = std::sin(angles[index] * kPi / 180.0 +
                                        kPi / 3.0);
    if (!std::isfinite(denominator) || std::abs(denominator) <= kEpsilon) {
      if (reason) *reason = "strict Fermat point is numerically singular";
      return false;
    }
    weights[index] = opposite / denominator;
    weight_sum += weights[index];
  }
  if (!std::isfinite(weight_sum) || std::abs(weight_sum) <= kEpsilon) return false;
  *result = Eigen::Vector2d::Zero();
  for (int index = 0; index < 3; ++index) {
    *result += weights[index] * triangle[index];
  }
  *result /= weight_sum;
  return result->array().isFinite().all();
}

FermatRefinementResult FermatHubRefinement::refine(
    const FermatRefinementInput& input) {
  FermatRefinementResult result;
  result.map_revision = input.map_revision;
  result.search_origin = input.search_origin;
  if (!finite(input.coarse_normal) || !finite(input.plane_reference) ||
      !finite(input.search_origin)) {
    result.reason = "non-finite coarse geometry or search origin";
    return result;
  }
  Eigen::Vector3d normal;
  if (!normalize(input.coarse_normal, &normal)) {
    result.reason = "rotor normal is degenerate";
    return result;
  }
  if (normal.dot(input.search_origin - input.plane_reference) < 0.0) {
    normal = -normal;
  }
  std::array<Eigen::Vector3d, 3> front_references;
  const bool have_front_references = frontReferenceDirections(
      input, normal, config_, &front_references);
  if (config_.validate_front_directions &&
      config_.require_front_direction_reference &&
      !have_front_references) {
    result.reason =
        "three colored front-stage blade directions are unavailable";
    return result;
  }
  const auto basis = planeBasis(normal);
  const Eigen::Vector3d& first = basis.first;
  const Eigen::Vector3d& second = basis.second;
  const double distance_to_plane =
      (input.search_origin - input.plane_reference).dot(normal);
  if (distance_to_plane < -config_.search_margin_m) {
    result.reason = "UAV lies behind the estimated rotor plane";
    return result;
  }
  std::set<Key> occupied;
  std::vector<Eigen::Vector3d> centers;
  for (const auto& point : input.occupied_voxel_centers) {
    if (!finite(point)) continue;
    const Key key = voxelKey(point, config_.resolution_m);
    if (occupied.insert(key).second) centers.push_back(keyCenter(key, config_.resolution_m));
  }
  if (occupied.empty()) {
    result.reason = "occupancy snapshot is empty";
    return result;
  }
  std::vector<double> radii;
  const bool using_locked_radius = std::isfinite(locked_ring_radius_m_);
  auto estimateRadii = [&]() -> bool {
    const Eigen::Vector3d axis_point = input.search_origin -
        (input.search_origin - input.plane_reference).dot(normal) * normal;
    std::vector<double> scale;
    for (const auto& center : centers) {
      const Eigen::Vector3d plane_relative = center - input.plane_reference;
      if (std::abs(plane_relative.dot(normal)) >
          config_.map_scale_plane_half_depth_m) continue;
      const Eigen::Vector3d relative = center - axis_point;
      const Eigen::Vector3d planar = relative - relative.dot(normal) * normal;
      const double value = planar.norm();
      if (std::isfinite(value) && value >= config_.min_ring_radius_m) {
        scale.push_back(value);
      }
    }
    if (scale.size() < static_cast<std::size_t>(
                           3 * config_.min_scale_points_per_blade)) {
      result.reason = "cannot infer a model-independent ring radius";
      return false;
    }
    const double low = std::max(config_.min_ring_radius_m,
                                percentile(scale, config_.ring_quantile_low));
    const double high = std::max(low,
                                 percentile(scale, config_.ring_quantile_high));
    if (high - low < config_.resolution_m || config_.ring_candidate_count == 1) {
      radii.push_back(0.5 * (low + high));
    } else {
      for (int index = 0; index < config_.ring_candidate_count; ++index) {
        radii.push_back(low + (high - low) * index /
                                  (config_.ring_candidate_count - 1));
      }
      const double midpoint = 0.5 * (low + high);
      std::sort(radii.begin(), radii.end(), [&](double left, double right) {
        return std::abs(left - midpoint) < std::abs(right - midpoint);
      });
    }
    return true;
  };
  if (using_locked_radius) {
    radii.push_back(locked_ring_radius_m_);
    if (!config_.strict_ring_radius_lock) {
      for (int index = 1; index <= config_.locked_radius_neighbor_count;
           ++index) {
        const double offset = index * config_.locked_radius_neighbor_step_m;
        const std::array<double, 2> candidates{{
            locked_ring_radius_m_ + offset,
            std::max(config_.min_ring_radius_m,
                     locked_ring_radius_m_ - offset)}};
        for (double candidate : candidates) {
          const bool duplicate = std::any_of(
              radii.begin(), radii.end(), [&](double known) {
                return std::abs(candidate - known) <
                       0.25 * config_.resolution_m;
              });
          if (!duplicate) radii.push_back(candidate);
        }
      }
    }
  } else if (!estimateRadii()) {
    return result;
  }
  double search_depth = std::max(0.0, distance_to_plane) +
                        config_.search_margin_m;
  if (config_.max_search_depth_m > 0.0) {
    search_depth = std::min(search_depth, config_.max_search_depth_m);
  }
  const int depth_count = std::max(
      1, static_cast<int>(std::ceil(search_depth / config_.depth_step_m)) + 1);
  std::vector<int> local_indices;
  if (config_.coarse_plane_local_search && depth_count > 1) {
    const int anchor = std::max(0, std::min(
        depth_count - 1,
        static_cast<int>(std::llround(clamp(distance_to_plane, 0.0,
                                             search_depth) /
                                      config_.depth_step_m))));
    const int max_offset = std::max(
        1, static_cast<int>(std::ceil(config_.coarse_plane_local_band_m /
                                      config_.depth_step_m)));
    std::set<int> seen;
    for (int offset = 0; offset <= max_offset; ++offset) {
      const std::array<int, 2> candidates{{anchor + offset, anchor - offset}};
      for (int candidate : candidates) {
        if (candidate >= 0 && candidate < depth_count && seen.insert(candidate).second) {
          local_indices.push_back(candidate);
        }
      }
    }
  } else {
    for (int index = 0; index < depth_count; ++index) local_indices.push_back(index);
  }
  std::vector<int> full_indices(depth_count);
  std::iota(full_indices.begin(), full_indices.end(), 0);

  auto search = [&](const std::vector<int>& depth_indices) -> bool {
    for (double radius : radii) {
      for (int depth_index : depth_indices) {
        const double depth = std::min(search_depth,
                                      depth_index * config_.depth_step_m);
        const Eigen::Vector3d search_center = input.search_origin - depth * normal;
        const int sample_count = std::max(
            24, static_cast<int>(std::ceil(2.0 * kPi * radius /
                                           config_.ring_arc_step_m)));
        const double tolerance = config_.ring_normal_base_tolerance_m +
            radius * std::sin(config_.ring_normal_uncertainty_deg * kPi / 180.0);
        const double normal_step = std::max(0.5 * config_.resolution_m,
                                            config_.ring_arc_step_m);
        const int normal_count = std::max(
            0, static_cast<int>(std::ceil(tolerance / normal_step)));
        std::set<Key> hit_keys;
        std::vector<Eigen::Vector3d> visual_ring;
        const int visual_stride = std::max(1, sample_count / 240);
        for (int sample_index = 0; sample_index < sample_count; ++sample_index) {
          const double angle = 2.0 * kPi * sample_index / sample_count;
          const Eigen::Vector3d sample = search_center +
              radius * std::cos(angle) * first +
              radius * std::sin(angle) * second;
          if (sample_index % visual_stride == 0) visual_ring.push_back(sample);
          for (int offset = -normal_count; offset <= normal_count; ++offset) {
            const Key key = voxelKey(sample + offset * normal_step * normal,
                                     config_.resolution_m);
            if (occupied.count(key)) hit_keys.insert(key);
          }
        }
        std::vector<Eigen::Vector3d> hits;
        for (const auto& key : hit_keys) hits.push_back(keyCenter(key, config_.resolution_m));
        const ClusterSolution solved = solveLayer(
            hits, search_center, first, second, normal, radius, config_,
            have_front_references ? &front_references : nullptr);
        if (!solved.valid) continue;
        result.success = true;
        result.reason = "three valid BRI clusters";
        result.fermat_hub = solved.hub;
        result.directions = solved.directions;
        result.bri_centers = solved.centers;
        result.cluster_sizes = solved.sizes;
        result.normal = normal;
        result.search_center = search_center;
        result.search_depth_m = depth;
        result.ring_radius_m = radius;
        result.eps_used_m = solved.eps;
        result.ring_points = std::move(visual_ring);
        result.bri_hits = std::move(hits);
        locked_ring_radius_m_ = radius;
        return true;
      }
    }
    return false;
  };
  if (search(local_indices) ||
      (local_indices != full_indices && search(full_indices))) {
    locked_radius_failures_ = 0;
    return result;
  }
  if (using_locked_radius) {
    ++locked_radius_failures_;
    if (config_.strict_ring_radius_lock) {
      std::ostringstream reason;
      reason << "strictly locked ring radius " << locked_ring_radius_m_
             << "m had no valid BRI solution";
      result.reason = reason.str();
      return result;
    }
    if (locked_radius_failures_ >=
        config_.locked_radius_fallback_failures) {
      radii.clear();
      if (!estimateRadii()) return result;
      if (search(local_indices) ||
          (local_indices != full_indices && search(full_indices))) {
        locked_radius_failures_ = 0;
        return result;
      }
    }
  }
  result.reason = "no single depth/radius produced exactly three valid BRI clusters";
  return result;
}

FermatConvergenceMetrics FermatHubRefinement::alignAndCheck(
    FermatRefinementResult* current,
    const FermatRefinementResult& previous) const {
  FermatConvergenceMetrics metrics;
  std::array<int, 3> permutation{{0, 1, 2}};
  std::array<int, 3> best = permutation;
  std::pair<double, double> best_score(
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity());
  std::array<double, 3> best_errors;
  do {
    std::array<double, 3> errors;
    for (int index = 0; index < 3; ++index) {
      errors[index] = std::acos(clamp(
          previous.directions[index].dot(current->directions[permutation[index]]),
          -1.0, 1.0)) * 180.0 / kPi;
    }
    const std::pair<double, double> score(
        *std::max_element(errors.begin(), errors.end()),
        std::accumulate(errors.begin(), errors.end(), 0.0));
    if (score < best_score) {
      best_score = score;
      best = permutation;
      best_errors = errors;
    }
  } while (std::next_permutation(permutation.begin(), permutation.end()));
  const auto old_directions = current->directions;
  const auto old_centers = current->bri_centers;
  const auto old_sizes = current->cluster_sizes;
  for (int index = 0; index < 3; ++index) {
    current->directions[index] = old_directions[best[index]];
    current->bri_centers[index] = old_centers[best[index]];
    current->cluster_sizes[index] = old_sizes[best[index]];
  }
  metrics.direction_errors_deg = best_errors;
  metrics.hub_change_m = (current->fermat_hub - previous.fermat_hub).norm();
  metrics.hub_threshold_m = std::max(
      config_.hub_convergence_voxels * config_.resolution_m,
      config_.hub_convergence_ring_ratio *
          std::min(current->ring_radius_m, previous.ring_radius_m));
  metrics.normal_error_deg = std::acos(clamp(
      current->normal.dot(previous.normal), -1.0, 1.0)) * 180.0 / kPi;
  metrics.converged =
      *std::max_element(best_errors.begin(), best_errors.end()) <=
          config_.convergence_angle_deg &&
      metrics.hub_change_m <= metrics.hub_threshold_m &&
      metrics.normal_error_deg <= config_.normal_convergence_deg;
  return metrics;
}

std::string toString(FermatPhase phase) {
  switch (phase) {
    case FermatPhase::WAIT_CLIMB_STOP: return "WAIT_CLIMB_STOP";
    case FermatPhase::WAIT_COARSE_GEOMETRY: return "WAIT_COARSE_GEOMETRY";
    case FermatPhase::WAIT_TARGET_REACHED: return "WAIT_TARGET_REACHED";
    case FermatPhase::WAIT_NEW_OCCUPANCY_MAP: return "WAIT_NEW_OCCUPANCY_MAP";
    case FermatPhase::SEARCHING_BRI: return "SEARCHING_BRI";
    case FermatPhase::WAIT_FINAL_TARGET_REACHED: return "WAIT_FINAL_TARGET_REACHED";
    case FermatPhase::GEOMETRY_CONVERGED: return "GEOMETRY_CONVERGED";
    case FermatPhase::FAILED_HOLD: return "FAILED_HOLD";
  }
  return "UNKNOWN";
}

FermatRefinementFsm::FermatRefinementFsm(const FermatFsmConfig& config)
    : config_(config) {
  config_.max_outer_iterations = std::max(2, config_.max_outer_iterations);
  config_.max_search_failures = std::max(1, config_.max_search_failures);
  config_.target_reach_timeout_s = std::max(5.0, config_.target_reach_timeout_s);
  config_.session_timeout_s = std::max(config_.target_reach_timeout_s,
                                       config_.session_timeout_s);
  reset(0.0);
}

void FermatRefinementFsm::reset(double now_s) {
  snapshot_ = FermatFsmSnapshot();
  snapshot_.phase = config_.require_climb_stop
                        ? FermatPhase::WAIT_CLIMB_STOP
                        : FermatPhase::WAIT_COARSE_GEOMETRY;
  snapshot_.phase_started_s = now_s;
  snapshot_.session_started_s = now_s;
}

void FermatRefinementFsm::transit(FermatPhase next, double now_s,
                                  const std::string& reason,
                                  FermatFsmUpdate* update) {
  if (snapshot_.phase == next) return;
  snapshot_.phase = next;
  snapshot_.phase_started_s = now_s;
  update->changed = true;
  update->reason = reason;
}

void FermatRefinementFsm::fail(double now_s, const std::string& reason,
                               FermatFsmUpdate* update) {
  snapshot_.failure_detail = reason;
  transit(FermatPhase::FAILED_HOLD, now_s, reason, update);
}

FermatFsmUpdate FermatRefinementFsm::update(
    const FermatFsmContext& context) {
  FermatFsmUpdate result;
  if (context.fatal_failure &&
      snapshot_.phase != FermatPhase::GEOMETRY_CONVERGED &&
      snapshot_.phase != FermatPhase::FAILED_HOLD) {
    fail(context.now_s,
         context.failure_detail.empty() ? "fatal refinement failure"
                                        : context.failure_detail,
         &result);
    return result;
  }
  if (snapshot_.phase != FermatPhase::WAIT_CLIMB_STOP &&
      snapshot_.phase != FermatPhase::GEOMETRY_CONVERGED &&
      snapshot_.phase != FermatPhase::FAILED_HOLD &&
      context.now_s - snapshot_.session_started_s > config_.session_timeout_s) {
    fail(context.now_s, "session timeout", &result);
    return result;
  }
  switch (snapshot_.phase) {
    case FermatPhase::WAIT_CLIMB_STOP:
      if (context.climb_stop_latched) {
        snapshot_.session_started_s = context.now_s;
        result.reset_session = true;
        transit(FermatPhase::WAIT_COARSE_GEOMETRY, context.now_s,
                "climb stop latched", &result);
      }
      break;
    case FermatPhase::WAIT_COARSE_GEOMETRY:
      if (context.coarse_inputs_ready) {
        snapshot_.map_required_after_revision = context.map_revision;
        snapshot_.map_required_after_s = context.now_s;
        result.capture_search_origin = true;
        transit(FermatPhase::WAIT_NEW_OCCUPANCY_MAP, context.now_s,
                "coarse geometry locked", &result);
      }
      break;
    case FermatPhase::WAIT_TARGET_REACHED:
    case FermatPhase::WAIT_FINAL_TARGET_REACHED:
      if (context.target_ack_matches) {
        if (!context.target_ack_odometry_valid) {
          fail(context.now_s, "odometry invalid at target arrival", &result);
        } else if (snapshot_.phase == FermatPhase::WAIT_FINAL_TARGET_REACHED) {
          result.alignment_complete = true;
          transit(FermatPhase::GEOMETRY_CONVERGED, context.now_s,
                  "final target reached", &result);
        } else {
          snapshot_.map_required_after_revision = context.map_revision;
          snapshot_.map_required_after_s = context.now_s;
          result.capture_search_origin = true;
          transit(FermatPhase::WAIT_NEW_OCCUPANCY_MAP, context.now_s,
                  "refinement target reached", &result);
        }
      } else if (context.now_s - snapshot_.phase_started_s >
                 config_.target_reach_timeout_s) {
        fail(context.now_s, "target reach timeout", &result);
      }
      break;
    case FermatPhase::WAIT_NEW_OCCUPANCY_MAP:
      if (context.map_revision > snapshot_.map_required_after_revision &&
          context.map_stamp_s > snapshot_.map_required_after_s) {
        result.run_search = true;
        transit(FermatPhase::SEARCHING_BRI, context.now_s,
                "new occupancy map accepted", &result);
      }
      break;
    case FermatPhase::SEARCHING_BRI:
      if (!context.search_completed) break;
      if (!context.search_succeeded) {
        ++snapshot_.search_failures;
        if (snapshot_.search_failures >= config_.max_search_failures) {
          fail(context.now_s,
               context.failure_detail.empty() ? "BRI search repeatedly failed"
                                              : context.failure_detail,
               &result);
        } else {
          snapshot_.map_required_after_revision = context.map_revision;
          snapshot_.map_required_after_s = context.now_s;
          transit(FermatPhase::WAIT_NEW_OCCUPANCY_MAP, context.now_s,
                  "BRI search failed; waiting for newer map", &result);
        }
        break;
      }
      snapshot_.search_failures = 0;
      ++snapshot_.outer_iteration;
      result.publish_geometry = true;
      result.publish_target = true;
      if (context.geometry_converged) {
        result.final_target = true;
        result.publish_converged = true;
        transit(FermatPhase::WAIT_FINAL_TARGET_REACHED, context.now_s,
                "geometry converged; final alignment target", &result);
      } else if (snapshot_.outer_iteration >= config_.max_outer_iterations) {
        result.publish_geometry = false;
        result.publish_target = false;
        fail(context.now_s,
             "maximum outer iterations reached without convergence", &result);
      } else {
        transit(FermatPhase::WAIT_TARGET_REACHED, context.now_s,
                "refined geometry target", &result);
      }
      break;
    case FermatPhase::GEOMETRY_CONVERGED:
    case FermatPhase::FAILED_HOLD:
      break;
  }
  return result;
}

FermatFsmSnapshot FermatRefinementFsm::snapshot() const {
  return snapshot_;
}

}  // namespace wtb_perception
