#include "wtb_perception/front_geometry_detector.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <map>
#include <numeric>
#include <queue>
#include <random>
#include <sstream>
#include <tuple>
#include <utility>

#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <Eigen/SVD>

namespace wtb_perception {
namespace {

constexpr double kEpsilon = 1.0e-9;
constexpr double kPi = 3.14159265358979323846;

double clamp(const double value, const double lower = 0.0,
             const double upper = 1.0) {
  return std::min(upper, std::max(lower, value));
}

bool finiteVector(const Eigen::Vector3d& value) {
  return value.array().isFinite().all();
}

Eigen::Vector3d unit(const Eigen::Vector3d& value) {
  const double norm = value.norm();
  if (!std::isfinite(norm) || norm <= kEpsilon) {
    return Eigen::Vector3d::Zero();
  }
  return value / norm;
}

Eigen::Vector2d unit2(const Eigen::Vector2d& value) {
  const double norm = value.norm();
  if (!std::isfinite(norm) || norm <= kEpsilon) {
    return Eigen::Vector2d::Zero();
  }
  return value / norm;
}

Eigen::Vector3d canonicalSign(const Eigen::Vector3d& value) {
  Eigen::Vector3d result = unit(value);
  if (result.isZero(kEpsilon)) {
    return result;
  }
  Eigen::Index pivot = 0;
  result.cwiseAbs().maxCoeff(&pivot);
  return result[pivot] < 0.0 ? -result : result;
}

double percentile(std::vector<double> values, const double percent) {
  if (values.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  std::sort(values.begin(), values.end());
  const double index =
      clamp(percent, 0.0, 100.0) * 0.01 * (values.size() - 1);
  const std::size_t lower = static_cast<std::size_t>(std::floor(index));
  const std::size_t upper = static_cast<std::size_t>(std::ceil(index));
  const double ratio = index - static_cast<double>(lower);
  return values[lower] + ratio * (values[upper] - values[lower]);
}

double median(std::vector<double> values) {
  return percentile(std::move(values), 50.0);
}

Eigen::Vector3d componentMedian(
    const std::vector<Eigen::Vector3d>& values) {
  Eigen::Vector3d result;
  for (int axis = 0; axis < 3; ++axis) {
    std::vector<double> components;
    components.reserve(values.size());
    for (const auto& value : values) {
      components.push_back(value[axis]);
    }
    result[axis] = median(std::move(components));
  }
  return result;
}

Eigen::Vector2d componentMedian2(
    const std::vector<Eigen::Vector2d>& values) {
  Eigen::Vector2d result;
  for (int axis = 0; axis < 2; ++axis) {
    std::vector<double> components;
    components.reserve(values.size());
    for (const auto& value : values) {
      components.push_back(value[axis]);
    }
    result[axis] = median(std::move(components));
  }
  return result;
}

Eigen::Vector2d geometricMedian(
    const std::vector<Eigen::Vector2d>& points) {
  Eigen::Vector2d current = componentMedian2(points);
  for (int iteration = 0; iteration < 32; ++iteration) {
    Eigen::Vector2d weighted = Eigen::Vector2d::Zero();
    double weight_sum = 0.0;
    bool coincident = false;
    Eigen::Vector2d proposal = current;
    for (const auto& point : points) {
      const double distance = (point - current).norm();
      if (distance <= 1.0e-8) {
        proposal = point;
        coincident = true;
        break;
      }
      const double weight = 1.0 / std::max(distance, 1.0e-8);
      weighted += weight * point;
      weight_sum += weight;
    }
    if (!coincident) {
      proposal = weighted / weight_sum;
    }
    if ((proposal - current).norm() <= 1.0e-5) {
      return proposal;
    }
    current = proposal;
  }
  return current;
}

using CellKey = std::array<long long, 3>;

std::vector<Eigen::Vector3d> voxelDownsample(
    const std::vector<Eigen::Vector3d>& points, const double size) {
  if (points.empty() || size <= 0.0) {
    return points;
  }
  Eigen::Vector3d origin = points.front();
  for (const auto& point : points) {
    origin = origin.cwiseMin(point);
  }
  struct Accumulator {
    Eigen::Vector3d sum{Eigen::Vector3d::Zero()};
    std::size_t count{0};
  };
  std::map<CellKey, Accumulator> voxels;
  for (const auto& point : points) {
    const Eigen::Array3d scaled = ((point - origin) / size).array().floor();
    CellKey key{{static_cast<long long>(scaled.x()),
                 static_cast<long long>(scaled.y()),
                 static_cast<long long>(scaled.z())}};
    auto& item = voxels[key];
    item.sum += point;
    ++item.count;
  }
  std::vector<Eigen::Vector3d> result;
  result.reserve(voxels.size());
  for (const auto& entry : voxels) {
    result.push_back(entry.second.sum /
                     static_cast<double>(entry.second.count));
  }
  return result;
}

std::vector<std::vector<std::size_t>> connectedComponents(
    const std::vector<Eigen::Vector3d>& points, const double radius,
    const std::size_t minimum_points) {
  std::vector<std::vector<std::size_t>> result;
  if (points.empty() || radius <= 0.0) {
    return result;
  }
  std::map<CellKey, std::vector<std::size_t>> cells;
  for (std::size_t index = 0; index < points.size(); ++index) {
    const Eigen::Array3d scaled = (points[index] / radius).array().floor();
    cells[CellKey{{static_cast<long long>(scaled.x()),
                   static_cast<long long>(scaled.y()),
                   static_cast<long long>(scaled.z())}}]
        .push_back(index);
  }
  std::vector<bool> visited(points.size(), false);
  const double radius_squared = radius * radius;
  for (std::size_t start = 0; start < points.size(); ++start) {
    if (visited[start]) {
      continue;
    }
    visited[start] = true;
    std::queue<std::size_t> pending;
    pending.push(start);
    std::vector<std::size_t> component;
    while (!pending.empty()) {
      const std::size_t index = pending.front();
      pending.pop();
      component.push_back(index);
      const Eigen::Array3d scaled = (points[index] / radius).array().floor();
      const CellKey center{{static_cast<long long>(scaled.x()),
                            static_cast<long long>(scaled.y()),
                            static_cast<long long>(scaled.z())}};
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dz = -1; dz <= 1; ++dz) {
            const CellKey key{{center[0] + dx, center[1] + dy,
                               center[2] + dz}};
            const auto found = cells.find(key);
            if (found == cells.end()) {
              continue;
            }
            for (const std::size_t other : found->second) {
              if (!visited[other] &&
                  (points[index] - points[other]).squaredNorm() <=
                      radius_squared) {
                visited[other] = true;
                pending.push(other);
              }
            }
          }
        }
      }
    }
    if (component.size() >= minimum_points) {
      result.push_back(std::move(component));
    }
  }
  std::sort(result.begin(), result.end(),
            [](const auto& left, const auto& right) {
              if (left.size() != right.size()) {
                return left.size() > right.size();
              }
              return left.front() < right.front();
            });
  return result;
}

struct PlaneFit {
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  Eigen::Vector3d first{Eigen::Vector3d::Zero()};
  Eigen::Vector3d second{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
  std::vector<Eigen::Vector3d> points;
  std::vector<Eigen::Vector2d> uv;
};

bool fitPlane(const std::vector<Eigen::Vector3d>& points,
              std::mt19937_64* random, const double voxel,
              PlaneFit* output) {
  if (points.size() < 18) {
    return false;
  }
  const double tolerance = std::max(0.18, 1.5 * voxel);
  std::vector<bool> best_mask(points.size(), true);
  int best_count = -1;
  double best_median = std::numeric_limits<double>::infinity();
  const int iterations = points.size() >= 60 ? 56 : 24;
  std::uniform_int_distribution<std::size_t> choose(0, points.size() - 1);
  for (int iteration = 0; iteration < iterations; ++iteration) {
    std::size_t first_id = choose(*random);
    std::size_t second_id = choose(*random);
    std::size_t third_id = choose(*random);
    if (first_id == second_id || first_id == third_id ||
        second_id == third_id) {
      continue;
    }
    Eigen::Vector3d normal =
        (points[second_id] - points[first_id])
            .cross(points[third_id] - points[first_id]);
    const double norm = normal.norm();
    if (norm <= 1.0e-7) {
      continue;
    }
    normal /= norm;
    std::vector<bool> mask(points.size(), false);
    std::vector<double> residuals;
    for (std::size_t index = 0; index < points.size(); ++index) {
      const double residual =
          std::abs((points[index] - points[first_id]).dot(normal));
      if (residual <= tolerance) {
        mask[index] = true;
        residuals.push_back(residual);
      }
    }
    const int count = static_cast<int>(residuals.size());
    if (count < 3) {
      continue;
    }
    const double residual_median = median(std::move(residuals));
    if (count > best_count ||
        (count == best_count && residual_median < best_median)) {
      best_count = count;
      best_median = residual_median;
      best_mask = std::move(mask);
    }
  }

  const std::size_t minimum = std::max<std::size_t>(
      18, static_cast<std::size_t>(std::ceil(0.22 * points.size())));
  if (static_cast<std::size_t>(
          std::count(best_mask.begin(), best_mask.end(), true)) < minimum) {
    return false;
  }
  std::vector<Eigen::Vector3d> selected;
  for (std::size_t index = 0; index < points.size(); ++index) {
    if (best_mask[index]) {
      selected.push_back(points[index]);
    }
  }
  for (int refinement = 0; refinement < 2; ++refinement) {
    const Eigen::Vector3d center = componentMedian(selected);
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto& point : selected) {
      const Eigen::Vector3d centered = point - center;
      covariance += centered * centered.transpose();
    }
    covariance /= static_cast<double>(selected.size());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success) {
      return false;
    }
    const Eigen::Vector3d normal = unit(solver.eigenvectors().col(0));
    std::vector<Eigen::Vector3d> refined;
    for (const auto& point : points) {
      if (std::abs((point - center).dot(normal)) <= tolerance) {
        refined.push_back(point);
      }
    }
    if (refined.size() >= minimum) {
      selected = std::move(refined);
    }
  }

  const Eigen::Vector3d center = componentMedian(selected);
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto& point : selected) {
    const Eigen::Vector3d centered = point - center;
    covariance += centered * centered.transpose();
  }
  covariance /= static_cast<double>(selected.size());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info() != Eigen::Success) {
    return false;
  }
  const Eigen::Vector3d first = canonicalSign(solver.eigenvectors().col(2));
  Eigen::Vector3d normal = canonicalSign(solver.eigenvectors().col(0));
  const Eigen::Vector3d second = unit(normal.cross(first));
  if (second.isZero(kEpsilon)) {
    return false;
  }
  normal = unit(first.cross(second));
  output->center = center;
  output->first = first;
  output->second = second;
  output->normal = normal;
  output->points = selected;
  output->uv.clear();
  output->uv.reserve(selected.size());
  for (const auto& point : selected) {
    const Eigen::Vector3d relative = point - center;
    output->uv.emplace_back(relative.dot(first), relative.dot(second));
  }
  return true;
}

bool circularKMeans(const std::vector<Eigen::Vector2d>& units,
                    std::mt19937_64* random, std::vector<int>* labels,
                    std::array<Eigen::Vector2d, 3>* centers) {
  if (units.size() < 3) {
    return false;
  }
  std::uniform_int_distribution<std::size_t> choose(0, units.size() - 1);
  std::vector<std::size_t> selected{choose(*random)};
  while (selected.size() < 3) {
    std::size_t best_index = 0;
    double best_similarity = std::numeric_limits<double>::infinity();
    for (std::size_t index = 0; index < units.size(); ++index) {
      if (std::find(selected.begin(), selected.end(), index) !=
          selected.end()) {
        continue;
      }
      double similarity = -std::numeric_limits<double>::infinity();
      for (const auto known : selected) {
        similarity = std::max(similarity, units[index].dot(units[known]));
      }
      if (similarity < best_similarity) {
        best_similarity = similarity;
        best_index = index;
      }
    }
    selected.push_back(best_index);
  }
  for (int cluster = 0; cluster < 3; ++cluster) {
    (*centers)[cluster] = units[selected[cluster]];
  }
  labels->assign(units.size(), -1);
  for (int iteration = 0; iteration < 24; ++iteration) {
    std::vector<int> next_labels(units.size(), -1);
    for (std::size_t index = 0; index < units.size(); ++index) {
      double best = -std::numeric_limits<double>::infinity();
      for (int cluster = 0; cluster < 3; ++cluster) {
        const double score = units[index].dot((*centers)[cluster]);
        if (score > best) {
          best = score;
          next_labels[index] = cluster;
        }
      }
    }
    if (next_labels == *labels) {
      break;
    }
    *labels = next_labels;
    for (int cluster = 0; cluster < 3; ++cluster) {
      Eigen::Vector2d sum = Eigen::Vector2d::Zero();
      int count = 0;
      for (std::size_t index = 0; index < units.size(); ++index) {
        if ((*labels)[index] == cluster) {
          sum += units[index];
          ++count;
        }
      }
      if (count == 0 || unit2(sum).isZero(kEpsilon)) {
        return false;
      }
      (*centers)[cluster] = unit2(sum);
    }
  }
  return true;
}

struct RayFit {
  bool valid{false};
  Eigen::Vector2d center{Eigen::Vector2d::Zero()};
  std::array<Eigen::Vector2d, 3> directions;
  std::array<int, 3> counts{{0, 0, 0}};
  std::array<double, 3> lengths{{0.0, 0.0, 0.0}};
  std::array<double, 3> concentrations{{0.0, 0.0, 0.0}};
  double angle_error{std::numeric_limits<double>::infinity()};
  double confidence{0.0};
};

double cross2(const Eigen::Vector2d& left, const Eigen::Vector2d& right) {
  return left.x() * right.y() - left.y() * right.x();
}

RayFit fitThreeRays(const std::vector<Eigen::Vector2d>& uv,
                    std::mt19937_64* random,
                    const FrontGeometryConfig& config) {
  RayFit best;
  if (uv.size() < std::max<std::size_t>(
                      3 * config.min_cluster_points, 24)) {
    return best;
  }
  const Eigen::Vector2d initial = geometricMedian(uv);
  std::tuple<double, double, double, int> best_key(
      -1.0, -std::numeric_limits<double>::infinity(), 0.0, 0);
  for (int attempt = 0; attempt < 8; ++attempt) {
    Eigen::Vector2d center = initial;
    std::array<Eigen::Vector2d, 3> directions;
    std::array<Eigen::Vector2d, 3> line_centers;
    bool solved = false;
    for (int iteration = 0; iteration < 4; ++iteration) {
      std::vector<double> radii;
      radii.reserve(uv.size());
      for (const auto& point : uv) {
        radii.push_back((point - center).norm());
      }
      const double lower = std::max(0.45, percentile(radii, 12.0));
      const double upper = percentile(radii, 99.5);
      std::vector<std::size_t> selected_ids;
      std::vector<Eigen::Vector2d> units;
      for (std::size_t index = 0; index < uv.size(); ++index) {
        if (radii[index] >= lower && radii[index] <= upper) {
          selected_ids.push_back(index);
          units.push_back((uv[index] - center) / radii[index]);
        }
      }
      if (selected_ids.size() < std::max<std::size_t>(
                                    3 * config.min_cluster_points, 18)) {
        solved = false;
        break;
      }
      std::vector<int> local_labels;
      std::array<Eigen::Vector2d, 3> kmeans_centers;
      if (!circularKMeans(units, random, &local_labels, &kmeans_centers)) {
        solved = false;
        break;
      }
      solved = true;
      for (int cluster = 0; cluster < 3; ++cluster) {
        std::vector<Eigen::Vector2d> cluster_points;
        for (std::size_t local = 0; local < selected_ids.size(); ++local) {
          if (local_labels[local] == cluster) {
            cluster_points.push_back(uv[selected_ids[local]]);
          }
        }
        if (cluster_points.size() < config.min_cluster_points) {
          solved = false;
          break;
        }
        const Eigen::Vector2d line_center = componentMedian2(cluster_points);
        Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
        for (const auto& point : cluster_points) {
          const Eigen::Vector2d relative = point - line_center;
          covariance += relative * relative.transpose();
        }
        covariance /= static_cast<double>(cluster_points.size());
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(covariance);
        if (solver.info() != Eigen::Success) {
          solved = false;
          break;
        }
        Eigen::Vector2d direction = unit2(solver.eigenvectors().col(1));
        Eigen::Vector2d mean = Eigen::Vector2d::Zero();
        for (const auto& point : cluster_points) {
          mean += point;
        }
        mean /= static_cast<double>(cluster_points.size());
        if (direction.dot(mean - center) < 0.0) {
          direction = -direction;
        }
        directions[cluster] = direction;
        line_centers[cluster] = line_center;
      }
      if (!solved) {
        break;
      }
      Eigen::Matrix2d matrix = Eigen::Matrix2d::Zero();
      Eigen::Vector2d rhs = Eigen::Vector2d::Zero();
      for (int cluster = 0; cluster < 3; ++cluster) {
        const Eigen::Matrix2d projector =
            Eigen::Matrix2d::Identity() -
            directions[cluster] * directions[cluster].transpose();
        matrix += projector;
        rhs += projector * line_centers[cluster];
      }
      Eigen::JacobiSVD<Eigen::Matrix2d> svd(matrix);
      const auto singular = svd.singularValues();
      if (singular.minCoeff() <= kEpsilon ||
          singular.maxCoeff() / singular.minCoeff() > 1.0e5) {
        solved = false;
        break;
      }
      const Eigen::Vector2d proposal = matrix.fullPivLu().solve(rhs);
      double min_x = uv.front().x();
      double max_x = min_x;
      double min_y = uv.front().y();
      double max_y = min_y;
      for (const auto& point : uv) {
        min_x = std::min(min_x, point.x());
        max_x = std::max(max_x, point.x());
        min_y = std::min(min_y, point.y());
        max_y = std::max(max_y, point.y());
      }
      const double span = std::max({max_x - min_x, max_y - min_y, 1.0});
      if ((proposal - initial).norm() > 0.45 * span) {
        solved = false;
        break;
      }
      center = proposal;
    }
    if (!solved) {
      continue;
    }

    std::vector<Eigen::Vector2d> units;
    std::vector<double> valid_radii;
    std::vector<double> all_radii;
    for (const auto& point : uv) {
      all_radii.push_back((point - center).norm());
    }
    const double radius_limit =
        std::max(0.35, percentile(all_radii, 8.0));
    for (std::size_t index = 0; index < uv.size(); ++index) {
      if (all_radii[index] > radius_limit) {
        units.push_back((uv[index] - center) / all_radii[index]);
        valid_radii.push_back(all_radii[index]);
      }
    }
    RayFit candidate;
    candidate.valid = true;
    candidate.center = center;
    candidate.directions = directions;
    for (int cluster = 0; cluster < 3; ++cluster) {
      std::vector<double> cluster_radii;
      double concentration_sum = 0.0;
      for (std::size_t index = 0; index < units.size(); ++index) {
        int assignment = 0;
        double score = units[index].dot(directions[0]);
        for (int other = 1; other < 3; ++other) {
          const double other_score = units[index].dot(directions[other]);
          if (other_score > score) {
            score = other_score;
            assignment = other;
          }
        }
        if (assignment == cluster) {
          cluster_radii.push_back(valid_radii[index]);
          concentration_sum += units[index].dot(directions[cluster]);
        }
      }
      candidate.counts[cluster] =
          static_cast<int>(cluster_radii.size());
      candidate.lengths[cluster] =
          cluster_radii.empty() ? 0.0 : percentile(cluster_radii, 90.0);
      candidate.concentrations[cluster] =
          cluster_radii.empty()
              ? 0.0
              : concentration_sum /
                    static_cast<double>(cluster_radii.size());
    }
    std::array<double, 3> polar;
    for (int cluster = 0; cluster < 3; ++cluster) {
      polar[cluster] = std::atan2(directions[cluster].y(),
                                  directions[cluster].x());
      if (polar[cluster] < 0.0) {
        polar[cluster] += 2.0 * kPi;
      }
    }
    std::sort(polar.begin(), polar.end());
    double angle_error_sum = 0.0;
    for (int index = 0; index < 3; ++index) {
      double gap = polar[(index + 1) % 3] - polar[index];
      if (gap <= 0.0) {
        gap += 2.0 * kPi;
      }
      angle_error_sum += std::abs(gap * 180.0 / kPi - 120.0);
    }
    candidate.angle_error = angle_error_sum / 3.0;
    double axis_error = 0.0;
    for (int cluster = 0; cluster < 3; ++cluster) {
      axis_error += std::abs(cross2(
          directions[cluster], center - line_centers[cluster]));
    }
    axis_error /= 3.0;
    const int min_count =
        *std::min_element(candidate.counts.begin(), candidate.counts.end());
    const double min_length =
        *std::min_element(candidate.lengths.begin(), candidate.lengths.end());
    const double min_concentration = *std::min_element(
        candidate.concentrations.begin(), candidate.concentrations.end());
    const double angle_score =
        clamp(1.0 - candidate.angle_error /
                        std::max(1.0, 1.5 *
                                         config.blade_angle_tolerance_deg));
    const double length_score =
        clamp(min_length / std::max(config.min_blade_length_m, kEpsilon));
    const double concentration_score =
        clamp((min_concentration - 0.65) / 0.30);
    const double support_score =
        clamp(min_count /
              std::max(2.0 * config.min_cluster_points, 1.0));
    const double axis_score =
        clamp(1.0 - axis_error /
                        std::max(config.cluster_radius_m, 0.25));
    candidate.confidence =
        0.35 * angle_score + 0.20 * length_score +
        0.20 * concentration_score + 0.15 * support_score +
        0.10 * axis_score;
    const auto key = std::make_tuple(candidate.confidence,
                                     -candidate.angle_error, min_length,
                                     min_count);
    if (!best.valid || key > best_key) {
      best = candidate;
      best_key = key;
    }
  }
  return best;
}

std::mt19937_64 makeRandom(const std::uint32_t seed,
                           const double stamp_s,
                           const std::uint32_t salt) {
  const std::uint64_t micros = static_cast<std::uint64_t>(
      std::llround(stamp_s * 1.0e6));
  std::seed_seq sequence{
      seed, static_cast<std::uint32_t>(micros & 0xffffffffULL),
      static_cast<std::uint32_t>((micros >> 32U) & 0xffffffffULL),
      211U + salt};
  return std::mt19937_64(sequence);
}

}  // namespace

FrontGeometryDetector::FrontGeometryDetector(
    const FrontGeometryConfig& config)
    : config_(config) {
  config_.window_s = std::max(0.05, config_.window_s);
  config_.vote_window = std::max<std::size_t>(1, config_.vote_window);
  config_.vote_required = std::max<std::size_t>(1, config_.vote_required);
  config_.hub_mad_limit_m = std::abs(config_.hub_mad_limit_m);
  config_.front_confidence = clamp(config_.front_confidence);
  config_.voxel_size_m = std::max(0.01, config_.voxel_size_m);
  config_.cluster_radius_m = std::max(0.05, config_.cluster_radius_m);
  config_.min_cluster_points =
      std::max<std::size_t>(3, config_.min_cluster_points);
  config_.min_blade_length_m =
      std::max(0.0, config_.min_blade_length_m);
  config_.blade_angle_tolerance_deg =
      std::max(1.0, config_.blade_angle_tolerance_deg);
  config_.stop_lead_m = std::max(0.0, config_.stop_lead_m);
  config_.confirmation_hold_s =
      std::max(0.0, config_.confirmation_hold_s);
}

FrontGeometryObservation FrontGeometryDetector::observe(
    const FrontGeometryInput& input) const {
  FrontGeometryObservation observation;
  observation.stamp_s = input.stamp_s;
  observation.seed = config_.seed;
  const auto started = std::chrono::steady_clock::now();
  if (!std::isfinite(input.stamp_s)) {
    observation.reason = "invalid_stamp";
    return observation;
  }
  std::vector<Eigen::Vector3d> points;
  points.reserve(input.points.size());
  for (const auto& point : input.points) {
    if (finiteVector(point)) {
      points.push_back(point);
    }
  }
  auto random = makeRandom(config_.seed, input.stamp_s, 0);
  if (config_.max_points > 0 && points.size() > config_.max_points) {
    std::vector<std::size_t> ids(points.size());
    std::iota(ids.begin(), ids.end(), 0);
    std::shuffle(ids.begin(), ids.end(), random);
    ids.resize(config_.max_points);
    std::sort(ids.begin(), ids.end());
    std::vector<Eigen::Vector3d> sampled;
    sampled.reserve(ids.size());
    for (const auto index : ids) {
      sampled.push_back(points[index]);
    }
    points = std::move(sampled);
  }
  points = voxelDownsample(points, config_.voxel_size_m);
  if (points.size() <
      std::max<std::size_t>(3 * config_.min_cluster_points, 24)) {
    observation.reason =
        "insufficient_points:" + std::to_string(points.size());
  } else {
    std::vector<std::vector<Eigen::Vector3d>> selections;
    selections.push_back(points);
    const auto components =
        connectedComponents(points, config_.cluster_radius_m,
                            config_.min_cluster_points);
    for (std::size_t index = 0;
         index < std::min<std::size_t>(3, components.size()); ++index) {
      if (components[index].size() >= points.size()) {
        continue;
      }
      std::vector<Eigen::Vector3d> selected;
      selected.reserve(components[index].size());
      for (const auto point_index : components[index]) {
        selected.push_back(points[point_index]);
      }
      selections.push_back(std::move(selected));
    }
    bool have_best = false;
    PlaneFit best_plane;
    RayFit best_rays;
    std::tuple<double, double, std::size_t, int> best_key;
    for (std::size_t index = 0; index < selections.size(); ++index) {
      auto selection_random =
          makeRandom(config_.seed, input.stamp_s,
                     100U + static_cast<std::uint32_t>(index));
      PlaneFit plane;
      if (!fitPlane(selections[index], &selection_random,
                    config_.voxel_size_m, &plane)) {
        continue;
      }
      RayFit rays = fitThreeRays(plane.uv, &selection_random, config_);
      if (!rays.valid) {
        continue;
      }
      const auto key = std::make_tuple(
          rays.confidence, -rays.angle_error, plane.points.size(),
          -static_cast<int>(index));
      if (!have_best || key > best_key) {
        have_best = true;
        best_key = key;
        best_plane = std::move(plane);
        best_rays = rays;
      }
    }
    if (!have_best) {
      observation.reason = "plane_or_three_ray_fit_failed";
    } else {
      observation.hub =
          best_plane.center + best_rays.center.x() * best_plane.first +
          best_rays.center.y() * best_plane.second;
      observation.normal = best_plane.normal;
      if (input.has_sensor_position &&
          finiteVector(input.sensor_position) &&
          observation.normal.dot(input.sensor_position - observation.hub) <
              0.0) {
        observation.normal = -observation.normal;
      }
      const int min_count = *std::min_element(
          best_rays.counts.begin(), best_rays.counts.end());
      const double min_length = *std::min_element(
          best_rays.lengths.begin(), best_rays.lengths.end());
      const double min_concentration = *std::min_element(
          best_rays.concentrations.begin(),
          best_rays.concentrations.end());
      const bool angle_ok =
          best_rays.angle_error <= config_.blade_angle_tolerance_deg;
      const bool length_ok =
          min_length >= config_.min_blade_length_m;
      const bool support_ok =
          min_count >= static_cast<int>(config_.min_cluster_points);
      const bool concentration_ok = min_concentration >= 0.90;
      observation.confidence = best_rays.confidence;
      observation.candidate =
          angle_ok && length_ok && support_ok && concentration_ok &&
          observation.confidence >= config_.front_confidence;
      if (observation.candidate) {
        observation.reason = "three_blade_front_geometry";
      } else {
        std::ostringstream reason;
        reason << "front_rejected:";
        if (!angle_ok) reason << "angle,";
        if (!length_ok) reason << "length,";
        if (!support_ok) reason << "support,";
        if (!concentration_ok) reason << "concentration,";
        if (observation.confidence < config_.front_confidence) {
          reason << "confidence,";
        }
        reason << "(angle=" << best_rays.angle_error
               << ",conf=" << observation.confidence << ")";
        observation.reason = reason.str();
      }
    }
  }
  observation.runtime_ms =
      std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - started)
          .count();
  return observation;
}

void FrontGeometryDetector::reset(const std::string& reason) {
  if (status_.latched) {
    return;
  }
  history_.clear();
  status_.geometry_confirmed = false;
  status_.confirmed_stamp_s =
      std::numeric_limits<double>::quiet_NaN();
  status_.reason = reason;
}

bool FrontGeometryDetector::update(
    const FrontGeometryObservation& observation, const double vehicle_z) {
  if (status_.latched) {
    return true;
  }
  if (status_.geometry_confirmed) {
    const double age_s = observation.stamp_s - status_.confirmed_stamp_s;
    if (age_s > config_.confirmation_hold_s) {
      reset("geometry_confirmation_expired");
    } else {
      if (!std::isfinite(vehicle_z)) {
        status_.reason = "nonfinite_vehicle_z";
        return false;
      }
      if (!config_.use_proximity_gate ||
          vehicle_z >= status_.representative_hub.z() -
                           config_.stop_lead_m) {
        status_.latched = true;
        status_.reason = "confirmed_front_geometry_and_proximity";
        return true;
      }
      std::ostringstream reason;
      reason << std::fixed << std::setprecision(3)
             << "approaching_locked_hub_by="
             << (status_.representative_hub.z() - vehicle_z) << "_m";
      status_.reason = reason.str();
      return false;
    }
  }
  if (!history_.empty() &&
      std::abs(history_.back().stamp_s - observation.stamp_s) < 1.0e-6) {
    status_.reason = "duplicate_cloud_stamp";
    return false;
  }
  history_.push_back(observation);
  while (history_.size() > config_.vote_window) {
    history_.pop_front();
  }
  if (!observation.candidate) {
    status_.reason = "current_front_geometry_rejected";
    return false;
  }
  if (history_.size() < config_.vote_window) {
    status_.reason = "warming_confirmation_window";
    return false;
  }
  std::vector<Eigen::Vector3d> hubs;
  std::vector<Eigen::Vector3d> normals;
  std::size_t positive_count = 0;
  for (const auto& item : history_) {
    if (!item.candidate) {
      continue;
    }
    ++positive_count;
    if (finiteVector(item.hub)) hubs.push_back(item.hub);
    if (finiteVector(item.normal)) normals.push_back(item.normal);
  }
  if (positive_count < config_.vote_required) {
    status_.reason = "confirmation_votes=" + std::to_string(positive_count) +
                     "/" + std::to_string(config_.vote_required);
    return false;
  }
  if (hubs.size() < config_.vote_required) {
    status_.reason = "finite_hubs=" + std::to_string(hubs.size()) + "/" +
                     std::to_string(config_.vote_required);
    return false;
  }
  const Eigen::Vector3d representative_hub = componentMedian(hubs);
  std::vector<double> z_residuals;
  for (const auto& hub : hubs) {
    z_residuals.push_back(std::abs(hub.z() - representative_hub.z()));
  }
  const double hub_z_mad = median(std::move(z_residuals));
  if (!std::isfinite(hub_z_mad) ||
      hub_z_mad > config_.hub_mad_limit_m) {
    std::ostringstream reason;
    reason << std::fixed << std::setprecision(3) << "hub_z_mad=" << hub_z_mad
           << ">" << config_.hub_mad_limit_m;
    status_.reason = reason.str();
    return false;
  }
  if (!std::isfinite(vehicle_z)) {
    status_.reason = "nonfinite_vehicle_z";
    return false;
  }
  if (normals.size() < config_.vote_required) {
    status_.reason = "finite_normals=" + std::to_string(normals.size()) +
                     "/" + std::to_string(config_.vote_required);
    return false;
  }
  Eigen::Vector3d representative_normal = componentMedian(normals);
  const double normal_norm = representative_normal.norm();
  if (!std::isfinite(normal_norm) || normal_norm <= kEpsilon) {
    status_.reason = "invalid_representative_normal";
    return false;
  }
  representative_normal /= normal_norm;
  status_.representative_hub = representative_hub;
  status_.representative_normal = representative_normal;
  status_.geometry_confirmed = true;
  status_.confirmed_stamp_s = observation.stamp_s;
  if (!config_.use_proximity_gate ||
      vehicle_z >= representative_hub.z() - config_.stop_lead_m) {
    status_.latched = true;
    status_.reason = "confirmed_front_geometry_and_proximity";
    return true;
  }
  std::ostringstream reason;
  reason << std::fixed << std::setprecision(3)
         << "approaching_locked_hub_by="
         << (representative_hub.z() - vehicle_z) << "_m";
  status_.reason = reason.str();
  return false;
}

const FrontGeometryConfig& FrontGeometryDetector::config() const {
  return config_;
}

const FrontGeometryStatus& FrontGeometryDetector::status() const {
  return status_;
}

std::size_t FrontGeometryDetector::historySize() const {
  return history_.size();
}

}  // namespace wtb_perception
