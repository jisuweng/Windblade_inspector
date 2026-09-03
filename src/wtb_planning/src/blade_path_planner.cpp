#include <wtb_planning/blade_path_planner.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <utility>

namespace wtb_planning {
namespace {

constexpr double kEpsilon = 1.0e-8;
constexpr double kPi = 3.14159265358979323846;

bool finiteVector(const Eigen::Vector3d& value) {
  return value.array().isFinite().all();
}

bool normalized(const Eigen::Vector3d& input, Eigen::Vector3d* output) {
  const double norm = input.norm();
  if (!finiteVector(input) || norm < kEpsilon) {
    return false;
  }
  *output = input / norm;
  return true;
}

double percentile(std::vector<double> values, double percent) {
  std::sort(values.begin(), values.end());
  if (values.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double rank = (percent / 100.0) * static_cast<double>(values.size() - 1U);
  const std::size_t lower = static_cast<std::size_t>(std::floor(rank));
  const std::size_t upper = static_cast<std::size_t>(std::ceil(rank));
  const double fraction = rank - static_cast<double>(lower);
  return values[lower] + fraction * (values[upper] - values[lower]);
}

double median(std::vector<double> values) { return percentile(std::move(values), 50.0); }

Eigen::Vector3d faceOutward(const std::string& face) {
  if (face == "yellow") return Eigen::Vector3d(0.0, 0.0, 1.0);
  if (face == "red") return Eigen::Vector3d(0.0, 1.0, 0.0);
  if (face == "purple") return Eigen::Vector3d(0.0, 0.0, -1.0);
  if (face == "blue") return Eigen::Vector3d(0.0, -1.0, 0.0);
  throw std::invalid_argument("unknown blade face: " + face);
}

std::vector<double> progress(const std::vector<Eigen::Vector3d>& points) {
  std::vector<double> result(points.size(), 0.0);
  for (std::size_t index = 1U; index < points.size(); ++index) {
    result[index] = result[index - 1U] + (points[index] - points[index - 1U]).norm();
  }
  return result;
}

Eigen::Vector3d interpolateByProgress(const std::vector<Eigen::Vector3d>& points,
                                      const std::vector<double>& distances,
                                      double target) {
  const auto upper = std::lower_bound(distances.begin(), distances.end(), target);
  if (upper == distances.begin()) return points.front();
  if (upper == distances.end()) return points.back();
  const std::size_t hi = static_cast<std::size_t>(upper - distances.begin());
  const std::size_t lo = hi - 1U;
  const double length = distances[hi] - distances[lo];
  if (length < kEpsilon) return points[hi];
  const double ratio = (target - distances[lo]) / length;
  return points[lo] + ratio * (points[hi] - points[lo]);
}

bool knownPath(const std::string& path_id) {
  static const std::array<const char*, 9> paths = {{
      "approach_blade", "yellow", "transition_yellow_to_red", "red",
      "transition_red_to_purple", "purple", "transition_purple_to_blue",
      "blue", "return_to_hub_front"}};
  return std::find(paths.begin(), paths.end(), path_id) != paths.end();
}

bool sameExecutionPoint(const InspectionPathPoint& first,
                        const InspectionPathPoint& second) {
  return first.path_id == second.path_id &&
         first.point_index == second.point_index &&
         std::abs(first.progress_s - second.progress_s) <= kEpsilon &&
         (first.flight_point - second.flight_point).norm() <= kEpsilon &&
         (first.observation_point - second.observation_point).norm() <=
             kEpsilon;
}

void restorePoint(InspectionPath* path,
                  const InspectionPathPoint& protected_point) {
  const auto candidate = std::lower_bound(
      path->points.begin(), path->points.end(), protected_point.point_index,
      [](const InspectionPathPoint& point, std::int32_t point_index) {
        return point.point_index < point_index;
      });
  if (candidate != path->points.end() &&
      candidate->point_index == protected_point.point_index) {
    *candidate = protected_point;
  } else {
    path->points.insert(candidate, protected_point);
  }
}

}  // namespace

struct BladePathPlanner::LocalGeometry {
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  Eigen::Vector3d span = Eigen::Vector3d::Zero();
  Eigen::Vector3d chord = Eigen::Vector3d::Zero();
  Eigen::Vector3d normal = Eigen::Vector3d::Zero();
  double s_min = 0.0;
  double s_max = 0.0;
  double c_min = 0.0;
  double c_max = 0.0;
  double h_min = 0.0;
  double h_max = 0.0;
  double fc_min = 0.0;
  double fc_max = 0.0;
  double fh_min = 0.0;
  double fh_max = 0.0;
  bool stable = false;
};

BladePathPlanner::BladePathPlanner(const BladePathPlannerConfig& config)
    : config_(config) {}

void BladePathPlanner::reset() {
  requested_path_id_.clear();
  path_cache_.clear();
  transition_cache_.clear();
  executed_indices_.clear();
  executed_points_.clear();
  execution_commit_frontier_.clear();
  execution_lifetime_points_.clear();
  clearActivePoint();
  rolling_started_.clear();
  has_last_axes_ = false;
  has_locked_flight_bounds_ = false;
  has_tip_probe_base_ = false;
  tip_probe_index_ = -1;
  tip_probe_completed_ = false;
}

const std::map<std::string, InspectionPath>& BladePathPlanner::pathCache() const {
  return path_cache_;
}

const ActivePointIdentity& BladePathPlanner::activePoint() const {
  return active_point_;
}

std::int32_t BladePathPlanner::executedPointIndex(
    const std::string& path_id) const {
  const auto found = executed_indices_.find(path_id);
  return found == executed_indices_.end() ? -1 : found->second;
}

bool BladePathPlanner::updateActivePoint(const std::string& path_id,
                                         std::int32_t point_index) {
  if (path_id.empty() || path_id != requested_path_id_ || point_index < 0) {
    return false;
  }
  active_point_.valid = true;
  active_point_.path_id = path_id;
  active_point_.point_index = point_index;
  const auto cached = path_cache_.find(path_id);
  if (cached != path_cache_.end()) {
    extendExecutionCommitFrontier(cached->second);
  }
  return true;
}

bool BladePathPlanner::releasePathSnapshot(const InspectionPath& path) {
  if (!knownPath(path.path_id) || path.path_id.empty()) return false;
  auto& lifetime = execution_lifetime_points_[path.path_id];
  for (const InspectionPathPoint& point : path.points) {
    const auto existing = lifetime.find(point.point_index);
    if (existing != lifetime.end()) {
      if (!sameExecutionPoint(existing->second, point)) return false;
      continue;
    }
    const auto executed = executed_points_.find(path.path_id);
    if (executed != executed_points_.end() &&
        executed->second.count(point.point_index) != 0U) {
      if (!sameExecutionPoint(executed->second.at(point.point_index), point)) {
        return false;
      }
      continue;
    }
    lifetime.emplace(point.point_index, point);
  }
  return true;
}

void BladePathPlanner::clearActivePoint() {
  active_point_ = ActivePointIdentity();
  execution_commit_frontier_.clear();
}

void BladePathPlanner::updateExecutedPoint(const std::string& path_id,
                                           std::int32_t point_index) {
  if (!knownPath(path_id)) return;
  const auto found = executed_indices_.find(path_id);
  const std::int32_t previous = found == executed_indices_.end() ? -1 : found->second;
  const std::int32_t executed = std::max(previous, point_index);
  const auto lifetime = execution_lifetime_points_.find(path_id);
  if (lifetime != execution_lifetime_points_.end()) {
    const auto released = lifetime->second.find(point_index);
    if (released != lifetime->second.end()) {
      executed_points_[path_id][point_index] = released->second;
      lifetime->second.erase(released);
    }
    if (lifetime->second.empty()) execution_lifetime_points_.erase(lifetime);
  }
  executed_indices_[path_id] = executed;
  pruneExecutionCommitFrontier(path_id, executed);
  if (path_id == "yellow" && tip_probe_index_ >= 0 && point_index >= tip_probe_index_) {
    tip_probe_completed_ = true;
  }
}

void BladePathPlanner::updateExecutedPoint(const InspectionPathPoint& point) {
  if (!knownPath(point.path_id) || point.path_id.empty() ||
      !finiteVector(point.flight_point) ||
      !finiteVector(point.observation_point) ||
      !std::isfinite(point.progress_s)) {
    return;
  }
  const bool released = execution_lifetime_points_.count(point.path_id) != 0U &&
      execution_lifetime_points_.at(point.path_id).count(point.point_index) != 0U;
  updateExecutedPoint(point.path_id, point.point_index);
  if (!released) executed_points_[point.path_id][point.point_index] = point;
  advanceExecutionCommitFrontier(point.path_id, point.point_index);
}

void BladePathPlanner::acceptGeometryRealignment(
    const wtb_perception::BladeGeometry& geometry) {
  if (active_point_.valid) {
    const auto cached = path_cache_.find(active_point_.path_id);
    if (cached != path_cache_.end()) {
      extendExecutionCommitFrontier(cached->second, true);
    }
  }
  has_last_axes_ = false;
  if (geometry.frozen) {
    has_locked_flight_bounds_ = false;
  } else {
    locked_flight_bounds_ << geometry.flight_width_min,
        geometry.flight_width_max, geometry.flight_thickness_min,
        geometry.flight_thickness_max;
    has_locked_flight_bounds_ = true;
  }
  static const std::array<const char*, 7> downstream = {{
      "transition_yellow_to_red", "red", "transition_red_to_purple",
      "purple", "transition_purple_to_blue", "blue",
      "return_to_hub_front"}};
  for (const char* path_id : downstream) {
    const auto executed = executed_indices_.find(path_id);
    const bool execution_locked =
        executed != executed_indices_.end() && executed->second >= 0;
    if (execution_locked) {
      continue;
    }
    transition_cache_.erase(path_id);
    path_cache_.erase(path_id);
    rolling_started_.erase(path_id);
  }
}

bool BladePathPlanner::buildLocalGeometry(
    const wtb_perception::BladeGeometry& source,
    const std::string& requested_path, LocalGeometry* output,
    std::string* reason) {
  if (!source.valid || !finiteVector(source.origin)) {
    *reason = "invalid blade geometry";
    return false;
  }
  Eigen::Vector3d span;
  Eigen::Vector3d chord_input;
  Eigen::Vector3d normal_input;
  if (!normalized(source.u_span, &span) ||
      !normalized(source.u_chord, &chord_input) ||
      !normalized(source.u_normal, &normal_input)) {
    *reason = "invalid blade geometry axes";
    return false;
  }
  Eigen::Vector3d chord;
  if (!normalized(chord_input - chord_input.dot(span) * span, &chord)) {
    *reason = "degenerate blade geometry axes";
    return false;
  }
  Eigen::Vector3d normal;
  if (!normalized(span.cross(chord), &normal)) {
    *reason = "degenerate blade geometry axes";
    return false;
  }
  if (normal.dot(normal_input) < 0.0) {
    chord = -chord;
    normal = span.cross(chord).normalized();
  }
  Eigen::Matrix3d axes;
  axes.row(0) = span.transpose();
  axes.row(1) = chord.transpose();
  axes.row(2) = normal.transpose();
  if (has_last_axes_) {
    double greatest = 0.0;
    for (int row = 0; row < 3; ++row) {
      greatest = std::max(greatest, std::acos(std::max(-1.0, std::min(
          1.0, axes.row(row).dot(last_axes_.row(row))))));
    }
    if (greatest > config_.axis_change_limit_rad) {
      *reason = "blade geometry axes changed beyond active limit";
      return false;
    }
  }
  last_axes_ = axes;
  has_last_axes_ = true;

  output->origin = source.origin;
  output->span = span;
  output->chord = chord;
  output->normal = normal;
  output->s_min = source.s_min;
  output->s_max = source.s_max;
  output->c_min = source.blade_width_min;
  output->c_max = source.blade_width_max;
  output->h_min = source.blade_thickness_min;
  output->h_max = source.blade_thickness_max;
  output->fc_min = source.flight_width_min;
  output->fc_max = source.flight_width_max;
  output->fh_min = source.flight_thickness_min;
  output->fh_max = source.flight_thickness_max;
  output->stable = source.stable;
  if (requested_path == "approach_blade" && !has_locked_flight_bounds_) {
    locked_flight_bounds_ << output->fc_min, output->fc_max,
        output->fh_min, output->fh_max;
    has_locked_flight_bounds_ = true;
  }
  if (has_locked_flight_bounds_) {
    output->fc_min = locked_flight_bounds_[0];
    output->fc_max = locked_flight_bounds_[1];
    output->fh_min = locked_flight_bounds_[2];
    output->fh_max = locked_flight_bounds_[3];
  }
  if (!(output->s_max > output->s_min && output->c_max > output->c_min &&
        output->h_max > output->h_min && output->fc_max > output->fc_min &&
        output->fh_max > output->fh_min)) {
    *reason = "invalid blade geometry bounds";
    return false;
  }
  return true;
}

BladePathPlanner::PointList BladePathPlanner::worldToLocal(
    const BladeCloud& points, const LocalGeometry& geometry) const {
  PointList result;
  result.reserve(points.size());
  for (const auto& point : points) result.push_back(worldToLocal(point, geometry));
  return result;
}

Eigen::Vector3d BladePathPlanner::worldToLocal(
    const Eigen::Vector3d& point, const LocalGeometry& geometry) const {
  const Eigen::Vector3d delta = point - geometry.origin;
  return Eigen::Vector3d(delta.dot(geometry.span), delta.dot(geometry.chord),
                         delta.dot(geometry.normal));
}

Eigen::Vector3d BladePathPlanner::localToWorld(
    const Eigen::Vector3d& point, const LocalGeometry& geometry) const {
  return geometry.origin + point.x() * geometry.span + point.y() * geometry.chord +
         point.z() * geometry.normal;
}

std::vector<double> BladePathPlanner::sampleSpan(
    double s_min, double s_max, bool ascending, bool finalized) const {
  const std::size_t count = static_cast<std::size_t>(
      std::floor(std::max(0.0, s_max - s_min) / config_.path_spacing));
  std::vector<double> values;
  for (std::size_t index = 0U; index <= count; ++index) {
    const double value = s_min + static_cast<double>(index) * config_.path_spacing;
    if (value <= s_max + 1.0e-8) values.push_back(value);
  }
  if (values.empty()) values.push_back(s_min);
  if (finalized && s_max - values.back() > 1.0e-4) values.push_back(s_max);
  if (!ascending) std::reverse(values.begin(), values.end());
  return values;
}

bool BladePathPlanner::sectionObservation(
    double sample_s, const std::string& face, const PointList& local_cloud,
    const LocalGeometry& geometry, bool strict,
    Eigen::Vector3d* observation) const {
  PointList section;
  for (const auto& point : local_cloud) {
    if (std::abs(point.x() - sample_s) <= config_.span_window) section.push_back(point);
  }
  const std::size_t required = strict ? std::max(
      config_.min_section_points, config_.rolling_min_section_points)
      : config_.min_section_points;
  if (strict && section.size() < required) return false;
  if (section.size() < config_.min_section_points && !local_cloud.empty()) {
    std::vector<std::pair<double, Eigen::Vector3d>> nearest;
    nearest.reserve(local_cloud.size());
    for (const auto& point : local_cloud) {
      nearest.emplace_back(std::abs(point.x() - sample_s), point);
    }
    std::stable_sort(nearest.begin(), nearest.end(),
                     [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });
    const std::size_t count = std::min(nearest.size(),
        std::max<std::size_t>(config_.min_section_points, 24U));
    section.clear();
    for (std::size_t index = 0U; index < count; ++index) section.push_back(nearest[index].second);
  }
  if (section.size() >= config_.min_section_points) {
    int surface_axis = 0;
    bool choose_high = false;
    if (face == "yellow") { surface_axis = 2; choose_high = true; }
    else if (face == "red") { surface_axis = 1; choose_high = true; }
    else if (face == "purple") { surface_axis = 2; choose_high = false; }
    else if (face == "blue") { surface_axis = 1; choose_high = false; }
    else return false;

    std::vector<Eigen::Vector3d> ordered = section;
    std::stable_sort(ordered.begin(), ordered.end(),
        [surface_axis](const auto& lhs, const auto& rhs) {
          return lhs[surface_axis] < rhs[surface_axis];
        });
    const std::size_t candidate_count = std::min(section.size(),
        std::max(config_.min_section_points, static_cast<std::size_t>(
            std::ceil(config_.surface_band_fraction * section.size()))));
    const std::size_t edge_start = choose_high ? ordered.size() - candidate_count : 0U;
    const std::size_t edge_end = choose_high ? ordered.size() : candidate_count;
    double edge_limit = ordered[edge_start][surface_axis];
    for (std::size_t index = edge_start; index < edge_end; ++index) {
      edge_limit = choose_high ? std::min(edge_limit, ordered[index][surface_axis])
                               : std::max(edge_limit, ordered[index][surface_axis]);
    }
    double minimum = section.front()[surface_axis];
    double maximum = minimum;
    for (const auto& point : section) {
      minimum = std::min(minimum, point[surface_axis]);
      maximum = std::max(maximum, point[surface_axis]);
    }
    const double tolerance = std::max(1.0e-4, 0.01 * (maximum - minimum));
    PointList candidates;
    for (const auto& point : section) {
      if ((choose_high && point[surface_axis] >= edge_limit - tolerance) ||
          (!choose_high && point[surface_axis] <= edge_limit + tolerance)) {
        candidates.push_back(point);
      }
    }
    std::vector<double> chord_values;
    std::vector<double> normal_values;
    for (const auto& point : section) {
      chord_values.push_back(point.y());
      normal_values.push_back(point.z());
    }
    const double chord_low = percentile(chord_values, 5.0);
    const double chord_high = percentile(chord_values, 95.0);
    const double normal_low = percentile(normal_values, 5.0);
    const double normal_high = percentile(normal_values, 95.0);
    const int transverse_axis = surface_axis == 2 ? 1 : 2;
    const double transverse_target = surface_axis == 2
        ? 0.5 * (chord_low + chord_high) : 0.5 * (normal_low + normal_high);
    const double transverse_scale = std::max(surface_axis == 2
        ? chord_high - chord_low : normal_high - normal_low, 0.05);
    const double span_scale = std::max(config_.span_window, 0.05);
    std::vector<std::pair<double, Eigen::Vector3d>> scored;
    for (const auto& point : candidates) {
      const double span_error = (point.x() - sample_s) / span_scale;
      const double transverse_error =
          (point[transverse_axis] - transverse_target) / transverse_scale;
      scored.emplace_back(span_error * span_error + transverse_error * transverse_error, point);
    }
    std::stable_sort(scored.begin(), scored.end(),
                     [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });
    const std::size_t neighbor_count = std::min(candidates.size(),
        std::max<std::size_t>(3U, static_cast<std::size_t>(
            std::ceil(0.20 * candidates.size()))));
    std::vector<double> surface_values;
    for (std::size_t index = 0U; index < neighbor_count; ++index) {
      surface_values.push_back(scored[index].second[surface_axis]);
    }
    const double surface_value = median(surface_values);
    *observation = surface_axis == 2
        ? Eigen::Vector3d(sample_s, transverse_target, surface_value)
        : Eigen::Vector3d(sample_s, surface_value, transverse_target);
    return true;
  }
  const double c_mid = 0.5 * (geometry.c_min + geometry.c_max);
  const double h_mid = 0.5 * (geometry.h_min + geometry.h_max);
  if (face == "yellow") *observation = Eigen::Vector3d(sample_s, c_mid, geometry.h_max);
  else if (face == "red") *observation = Eigen::Vector3d(sample_s, geometry.c_max, h_mid);
  else if (face == "purple") *observation = Eigen::Vector3d(sample_s, c_mid, geometry.h_min);
  else if (face == "blue") *observation = Eigen::Vector3d(sample_s, geometry.c_min, h_mid);
  else return false;
  return true;
}

Eigen::Vector3d BladePathPlanner::faceFlight(
    const std::string& face, const LocalGeometry& geometry,
    const Eigen::Vector3d& observation) const {
  std::vector<double> clearances = {
      geometry.fh_max - geometry.h_max, geometry.fc_max - geometry.c_max,
      geometry.h_min - geometry.fh_min, geometry.c_min - geometry.fc_min};
  clearances.erase(std::remove_if(clearances.begin(), clearances.end(),
      [](double value) { return !std::isfinite(value) || value <= 0.0; }), clearances.end());
  const double clearance = clearances.empty() ? 1.0 : median(clearances);
  return observation + clearance * faceOutward(face);
}

Eigen::Vector3d BladePathPlanner::enforceClearance(
    const Eigen::Vector3d& input, const Eigen::Vector3d& observation,
    const std::string& face, const PointList& local_cloud) const {
  Eigen::Vector3d flight = input;
  const Eigen::Vector3d outward = faceOutward(face);
  const double view_distance = (flight - observation).norm();
  if (view_distance < config_.min_view_distance) {
    flight += (config_.min_view_distance - view_distance) * outward;
  }
  if (config_.min_blade_clearance > 0.0 && !local_cloud.empty()) {
    double clearance = std::numeric_limits<double>::infinity();
    const double window = std::max(config_.span_window, config_.path_spacing);
    for (const auto& point : local_cloud) {
      if (std::abs(point.x() - flight.x()) <= window) {
        clearance = std::min(clearance, (point - flight).norm());
      }
    }
    if (clearance < config_.min_blade_clearance) {
      flight += (config_.min_blade_clearance - clearance) * outward;
    }
  }
  return flight;
}

std::size_t BladePathPlanner::rollingLimit(const std::string& path_id,
                                           std::size_t total_count) const {
  const bool transition = path_id.find("transition_") == 0U ||
      path_id == "approach_blade" || path_id == "return_to_hub_front";
  const double spacing = transition ? config_.transition_spacing : config_.path_spacing;
  const double speed = transition ? config_.rolling_transition_speed
                                  : config_.rolling_inspection_speed;
  const double lookahead = transition ? config_.rolling_transition_command_lookahead
                                      : config_.rolling_inspection_command_lookahead;
  const std::size_t dynamic = static_cast<std::size_t>(std::ceil(
      (speed * config_.rolling_buffer_seconds + lookahead) /
      std::max(spacing, kEpsilon))) + 1U;
  const std::size_t window = std::max(config_.rolling_lookahead_points, dynamic);
  const auto found = executed_indices_.find(path_id);
  const std::int32_t active = found == executed_indices_.end() ? -1 : found->second;
  const std::size_t requested = std::max(window,
      static_cast<std::size_t>(std::max(0, active + 1)) + window);
  return std::min(total_count, requested);
}

InspectionPath BladePathPlanner::makePath(
    const std::string& path_id, const std::string& face_id,
    const std::string& direction, const PointList& flights_local,
    const PointList& observations_local, const LocalGeometry& geometry) const {
  InspectionPath path;
  path.path_id = path_id;
  path.face_id = face_id;
  path.direction = direction;
  PointList flights_world;
  flights_world.reserve(flights_local.size());
  for (const auto& point : flights_local) flights_world.push_back(localToWorld(point, geometry));
  const auto distances = progress(flights_world);
  for (std::size_t index = 0U; index < flights_world.size(); ++index) {
    InspectionPathPoint point;
    point.flight_point = flights_world[index];
    point.observation_point = localToWorld(observations_local[index], geometry);
    point.path_id = path_id;
    point.point_index = static_cast<std::int32_t>(index);
    point.progress_s = distances[index];
    path.points.push_back(point);
  }
  return path;
}

bool BladePathPlanner::singleFacePair(
    const std::string& face, double sample_s, const PointList& local_cloud,
    const LocalGeometry& geometry, Eigen::Vector3d* flight,
    Eigen::Vector3d* observation) const {
  if (!sectionObservation(sample_s, face, local_cloud, geometry, false, observation)) return false;
  *flight = enforceClearance(faceFlight(face, geometry, *observation),
                             *observation, face, local_cloud);
  return true;
}

BladePathPlanner::PointList BladePathPlanner::quadraticArc(
    const Eigen::Vector3d& first, const Eigen::Vector3d& control,
    const Eigen::Vector3d& second) const {
  const std::size_t dense_count = std::max<std::size_t>(40U,
      static_cast<std::size_t>(std::ceil(((control - first).norm() +
          (second - control).norm()) / std::max(0.05, config_.transition_spacing))) * 8U);
  PointList dense;
  for (std::size_t index = 0U; index <= dense_count; ++index) {
    const double value = static_cast<double>(index) / static_cast<double>(dense_count);
    dense.push_back((1.0 - value) * (1.0 - value) * first +
        2.0 * (1.0 - value) * value * control + value * value * second);
  }
  const auto distances = progress(dense);
  const double total = distances.back();
  if (total < kEpsilon) return {first, second};
  const std::size_t count = std::max<std::size_t>(1U,
      static_cast<std::size_t>(std::ceil(total / config_.transition_spacing)));
  PointList sampled;
  for (std::size_t index = 0U; index <= count; ++index) {
    sampled.push_back(interpolateByProgress(dense, distances,
        total * static_cast<double>(index) / static_cast<double>(count)));
  }
  sampled.front() = first;
  sampled.back() = second;
  return sampled;
}

BladePathPlanner::PointList BladePathPlanner::transitionArc(
    const std::string& path_id, const Eigen::Vector3d& first,
    const Eigen::Vector3d& second, const LocalGeometry& geometry) const {
  if (path_id == "transition_yellow_to_red" ||
      path_id == "transition_red_to_purple" ||
      path_id == "transition_purple_to_blue") {
    Eigen::Vector3d corner = 0.5 * (first + second);
    if (path_id == "transition_red_to_purple") {
      corner.y() = first.y();
      corner.z() = second.z();
    } else {
      corner.y() = second.y();
      corner.z() = first.z();
    }
    return quadraticArc(first, corner, second);
  }
  if (path_id != "return_to_hub_front") {
    throw std::invalid_argument("unknown transition: " + path_id);
  }
  constexpr std::size_t dense_count = 181U;
  const double c_mid = 0.5 * (geometry.fc_min + geometry.fc_max);
  const double h_mid = 0.5 * (geometry.fh_min + geometry.fh_max);
  const double radius_c = std::abs(first.y() - c_mid);
  const double radius_h = std::abs(second.z() - h_mid);
  const double sign_c = first.y() >= c_mid ? 1.0 : -1.0;
  const double sign_h = second.z() >= h_mid ? 1.0 : -1.0;
  PointList dense;
  for (std::size_t index = 0U; index < dense_count; ++index) {
    const double fraction = static_cast<double>(index) / static_cast<double>(dense_count - 1U);
    const double angle = 0.5 * kPi * fraction;
    const double bulge = config_.transition_safety * std::sin(2.0 * angle);
    dense.emplace_back(first.x() + fraction * (second.x() - first.x()),
        c_mid + sign_c * (radius_c + bulge) * std::cos(angle),
        h_mid + sign_h * (radius_h + bulge) * std::sin(angle));
  }
  dense.front() = first;
  dense.back() = second;
  const auto distances = progress(dense);
  const double total = distances.back();
  if (total < kEpsilon) return {first, second};
  const std::size_t count = std::max<std::size_t>(1U,
      static_cast<std::size_t>(std::ceil(total / config_.transition_spacing)));
  PointList sampled;
  for (std::size_t index = 0U; index <= count; ++index) {
    sampled.push_back(interpolateByProgress(dense, distances,
        total * static_cast<double>(index) / static_cast<double>(count)));
  }
  sampled.front() = first;
  sampled.back() = second;
  return sampled;
}

InspectionPath BladePathPlanner::buildTransition(
    const std::string& path_id, const PointList& local_cloud,
    const LocalGeometry& geometry, const PathRequest& request,
    std::string* reason) {
  Eigen::Vector3d first;
  Eigen::Vector3d first_observation;
  Eigen::Vector3d second;
  Eigen::Vector3d second_observation;
  PointList flights;
  if (path_id == "approach_blade") {
    first = request.has_transition_start
        ? worldToLocal(request.transition_start, geometry)
        : Eigen::Vector3d(0.0, 0.0, std::max(geometry.fh_max, config_.min_view_distance));
    first_observation = Eigen::Vector3d::Zero();
    if (!singleFacePair("yellow", geometry.s_min, local_cloud, geometry,
                        &second, &second_observation)) {
      *reason = "unable to sample yellow approach endpoint";
      return {};
    }
    Eigen::Vector3d delta = second - first;
    Eigen::Vector3d outward(0.0, 0.0, 1.0);
    if (delta.norm() > kEpsilon) {
      const Eigen::Vector3d direction = delta.normalized();
      outward -= outward.dot(direction) * direction;
      if (outward.norm() < kEpsilon) {
        outward = Eigen::Vector3d(0.0, 1.0, 0.0);
        outward -= outward.dot(direction) * direction;
      }
      if (outward.norm() > kEpsilon) outward.normalize();
    }
    Eigen::Vector3d control = 0.5 * (first + second) + config_.transition_safety * outward;
    for (int axis = 0; axis < 3; ++axis) {
      control[axis] = std::max(std::min(first[axis], second[axis]),
          std::min(std::max(first[axis], second[axis]), control[axis]));
    }
    flights = quadraticArc(first, control, second);
    bool monotonic = true;
    double previous = (flights.front() - second).norm();
    for (std::size_t index = 1U; index < flights.size(); ++index) {
      const double current = (flights[index] - second).norm();
      if (current - previous > 1.0e-6) monotonic = false;
      previous = current;
    }
    if (!monotonic) flights = quadraticArc(first, 0.5 * (first + second), second);
  } else if (path_id == "return_to_hub_front") {
    const auto previous = path_cache_.find("blue");
    if (previous != path_cache_.end() && !previous->second.points.empty()) {
      first = worldToLocal(previous->second.points.back().flight_point, geometry);
      first_observation = worldToLocal(
          previous->second.points.back().observation_point, geometry);
    } else if (!singleFacePair("blue", geometry.s_min, local_cloud, geometry,
                               &first, &first_observation)) {
      *reason = "unable to sample blue return endpoint";
      return {};
    }
    second = Eigen::Vector3d(0.0, 0.0,
        std::max(geometry.fh_max, config_.min_view_distance));
    second_observation = Eigen::Vector3d::Zero();
    flights = transitionArc(path_id, first, second, geometry);
  } else {
    std::string previous_face;
    std::string next_face;
    double sample_s = 0.0;
    if (path_id == "transition_yellow_to_red") {
      previous_face = "yellow"; next_face = "red"; sample_s = geometry.s_max;
    } else if (path_id == "transition_red_to_purple") {
      previous_face = "red"; next_face = "purple"; sample_s = geometry.s_min;
    } else if (path_id == "transition_purple_to_blue") {
      previous_face = "purple"; next_face = "blue"; sample_s = geometry.s_max;
    } else {
      *reason = "unknown transition path";
      return {};
    }
    const auto previous = path_cache_.find(previous_face);
    if (previous != path_cache_.end() && !previous->second.points.empty()) {
      first = worldToLocal(previous->second.points.back().flight_point, geometry);
      first_observation = worldToLocal(
          previous->second.points.back().observation_point, geometry);
    } else if (!singleFacePair(previous_face, sample_s, local_cloud, geometry,
                               &first, &first_observation)) {
      *reason = "unable to sample previous transition endpoint";
      return {};
    }
    if (!singleFacePair(next_face, sample_s, local_cloud, geometry,
                        &second, &second_observation)) {
      *reason = "unable to sample next transition endpoint";
      return {};
    }
    flights = transitionArc(path_id, first, second, geometry);
  }
  const auto distances = progress(flights);
  const double total = std::max(distances.back(), kEpsilon);
  PointList observations;
  for (double value : distances) {
    observations.push_back(first_observation +
        (value / total) * (second_observation - first_observation));
  }
  std::string direction;
  if (path_id == "approach_blade") direction = "current_to_blade_root";
  else if (path_id == "transition_yellow_to_red") direction = "yellow_top_to_red_top";
  else if (path_id == "transition_red_to_purple") direction = "red_bottom_to_purple_bottom";
  else if (path_id == "transition_purple_to_blue") direction = "purple_top_to_blue_top";
  else direction = "blue_bottom_to_hub_front";
  return makePath(path_id, "transition", direction, flights, observations, geometry);
}

void BladePathPlanner::lockExecutedPrefix(InspectionPath* path) const {
  const auto previous = path_cache_.find(path->path_id);
  const auto active = executed_indices_.find(path->path_id);
  if (previous != path_cache_.end() && active != executed_indices_.end()) {
    const std::size_t locked = static_cast<std::size_t>(
        std::max(0, active->second + 1));
    const std::size_t count = std::min({locked, previous->second.points.size(),
                                        path->points.size()});
    for (std::size_t index = 0U; index < count; ++index) {
      path->points[index] = previous->second.points[index];
    }
  }
  const auto executed = executed_points_.find(path->path_id);
  if (executed == executed_points_.end()) return;
  for (const auto& item : executed->second) {
    const auto found = std::find_if(
        path->points.begin(), path->points.end(),
        [&item](const InspectionPathPoint& point) {
          return point.point_index == item.first;
        });
    if (found != path->points.end()) *found = item.second;
  }
}

bool BladePathPlanner::restoreExecutionCommitFrontier(
    InspectionPath* path) const {
  const auto frontier = execution_commit_frontier_.find(path->path_id);
  if (frontier == execution_commit_frontier_.end()) return true;
  for (const auto& item : frontier->second) {
    const InspectionPathPoint& protected_point = item.second;
    const auto candidate = std::find_if(
        path->points.begin(), path->points.end(),
        [&protected_point](const InspectionPathPoint& point) {
          return point.point_index == protected_point.point_index;
        });
    if (candidate == path->points.end()) return false;
    *candidate = protected_point;
  }
  return true;
}

bool BladePathPlanner::extendExecutionCommitFrontier(
    const InspectionPath& source, bool preserve_released_snapshot) {
  if (!active_point_.valid || active_point_.path_id != source.path_id ||
      source.face_id != source.path_id) {
    return true;
  }
  const auto active = std::find_if(
      source.points.begin(), source.points.end(), [this](
          const InspectionPathPoint& point) {
        return point.point_index == active_point_.point_index;
      });
  if (active == source.points.end()) return false;

  const double lookahead = source.face_id == "transition"
      ? config_.rolling_transition_command_lookahead
      : config_.rolling_inspection_command_lookahead;
  auto& frontier = execution_commit_frontier_[source.path_id];
  const auto commit = [&frontier](const InspectionPathPoint& point) {
    frontier.emplace(point.point_index, point);
  };
  commit(*active);

  if (preserve_released_snapshot && !source.finalized) {
    // Geometry can change while the executor still holds this published rolling
    // snapshot. Preserve its released suffix; executed feedback prunes it as
    // ownership advances and later output windows can then regenerate.
    for (auto candidate = std::next(active); candidate != source.points.end();
         ++candidate) {
      commit(*candidate);
    }
    return true;
  }

  double remaining = std::max(0.0, lookahead);
  Eigen::Vector3d previous_flight = active->flight_point;
  for (auto candidate = std::next(active); candidate != source.points.end();
       ++candidate) {
    if (candidate->point_index <= active->point_index) continue;
    const double length = (candidate->flight_point - previous_flight).norm();
    commit(*candidate);
    if (length > kEpsilon && remaining <= length + kEpsilon) {
      if (preserve_released_snapshot) {
        const auto handoff = std::next(candidate);
        if (handoff != source.points.end()) commit(*handoff);
      }
      break;
    }
    remaining = std::max(0.0, remaining - length);
    previous_flight = candidate->flight_point;
  }
  return true;
}

void BladePathPlanner::advanceExecutionCommitFrontier(
    const std::string& path_id, std::int32_t executed_index) {
  const auto cached = path_cache_.find(path_id);
  const auto executed = executed_points_.find(path_id);
  if (cached == path_cache_.end() || executed == executed_points_.end() ||
      cached->second.face_id != path_id || !active_point_.valid ||
      active_point_.path_id != path_id ||
      active_point_.point_index > executed_index) {
    return;
  }
  const auto completed = executed->second.find(executed_index);
  if (completed == executed->second.end()) return;

  auto& frontier = execution_commit_frontier_[path_id];
  const auto pointFor = [&frontier](const InspectionPathPoint& candidate)
      -> const InspectionPathPoint& {
    const auto protected_point = frontier.find(candidate.point_index);
    return protected_point == frontier.end() ? candidate : protected_point->second;
  };
  const double lookahead = cached->second.face_id == "transition"
      ? config_.rolling_transition_command_lookahead
      : config_.rolling_inspection_command_lookahead;
  double remaining = std::max(0.0, lookahead);
  Eigen::Vector3d previous_flight = completed->second.flight_point;
  for (const InspectionPathPoint& candidate : cached->second.points) {
    if (candidate.point_index <= executed_index) continue;
    const InspectionPathPoint& point = pointFor(candidate);
    frontier.emplace(point.point_index, point);
    const double length = (point.flight_point - previous_flight).norm();
    if (length > kEpsilon && remaining <= length + kEpsilon) break;
    remaining = std::max(0.0, remaining - length);
    previous_flight = point.flight_point;
  }
}

void BladePathPlanner::pruneExecutionCommitFrontier(
    const std::string& path_id, std::int32_t executed_index) {
  const auto found = execution_commit_frontier_.find(path_id);
  if (found == execution_commit_frontier_.end()) return;
  auto& frontier = found->second;
  for (auto point = frontier.begin(); point != frontier.end() &&
       point->first <= executed_index;) {
    point = frontier.erase(point);
  }
  if (frontier.empty()) execution_commit_frontier_.erase(found);
}

void BladePathPlanner::appendTipProbe(
    InspectionPath* path, std::size_t total_count,
    const PointList& local_cloud, const LocalGeometry& geometry,
    const PathRequest& request) {
  if (request.path_id != "yellow" || geometry.stable || path->points.empty()) return;
  const auto active = executed_indices_.find("yellow");
  const std::int32_t active_index = active == executed_indices_.end() ? -1 : active->second;
  if (active_index < static_cast<std::int32_t>(total_count) - 1 || !request.cloud_fresh) return;
  if (has_tip_probe_base_ && geometry.s_max > tip_probe_base_s_ + 0.05) {
    has_tip_probe_base_ = false;
    tip_probe_index_ = -1;
    tip_probe_completed_ = false;
    return;
  }
  if (tip_probe_index_ < 0) {
    Eigen::Vector3d unused;
    if (sectionObservation(geometry.s_max + config_.tip_probe_distance, "yellow",
                           local_cloud, geometry, true, &unused)) return;
    has_tip_probe_base_ = true;
    tip_probe_base_s_ = geometry.s_max;
    tip_probe_index_ = static_cast<std::int32_t>(total_count);
    tip_probe_completed_ = false;
  }
  if (path->points.size() <= static_cast<std::size_t>(tip_probe_index_)) {
    InspectionPathPoint probe = path->points.back();
    probe.flight_point += config_.tip_probe_distance * geometry.span;
    probe.observation_point += config_.tip_probe_distance * geometry.span;
    const Eigen::Vector3d local_flight = worldToLocal(probe.flight_point, geometry);
    const Eigen::Vector3d local_observation = worldToLocal(probe.observation_point, geometry);
    probe.flight_point = localToWorld(enforceClearance(
        local_flight, local_observation, "yellow", local_cloud), geometry);
    probe.point_index = tip_probe_index_;
    probe.progress_s = path->points.back().progress_s + config_.tip_probe_distance;
    path->points.push_back(probe);
  }
  if (active_index >= tip_probe_index_) tip_probe_completed_ = true;
}

PlanningResult BladePathPlanner::plan(
    const wtb_perception::BladeGeometry& source,
    const BladeCloud& accumulated_cloud, const PathRequest& request) {
  PlanningResult result;
  if (!knownPath(request.path_id)) {
    result.reason = "unknown or empty requested path";
    return result;
  }
  if (accumulated_cloud.size() < config_.min_section_points) {
    result.reason = "insufficient accumulated blade cloud";
    return result;
  }
  if (request.path_id != requested_path_id_) {
    clearActivePoint();
    requested_path_id_ = request.path_id;
    if (request.path_id != "yellow") {
      has_tip_probe_base_ = false;
      tip_probe_index_ = -1;
      tip_probe_completed_ = false;
    }
  }
  LocalGeometry geometry;
  if (!buildLocalGeometry(source, request.path_id, &geometry, &result.reason)) return result;
  const PointList local_cloud = worldToLocal(accumulated_cloud, geometry);

  static const std::map<std::string, std::pair<std::string, std::string>> main_info = {
      {"yellow", {"yellow", "bottom_to_top"}},
      {"red", {"red", "top_to_bottom"}},
      {"purple", {"purple", "bottom_to_top"}},
      {"blue", {"blue", "top_to_bottom"}}};
  const auto main = main_info.find(request.path_id);
  InspectionPath path;
  std::size_t total_count = 0U;
  if (main != main_info.end()) {
    if (!geometry.stable) rolling_started_[request.path_id] = true;
    const auto cached_final = path_cache_.find(request.path_id);
    if (cached_final != path_cache_.end() &&
        cached_final->second.finalized && geometry.stable &&
        rolling_started_[request.path_id]) {
      path = cached_final->second;
      lockExecutedPrefix(&path);
      if (!restoreExecutionCommitFrontier(&path)) {
        result.reason = "committed point missing from regenerated path";
        return result;
      }
      path_cache_[request.path_id] = path;
      result.valid = true;
      result.reason = "ok";
      result.path = std::move(path);
      return result;
    }
    const std::string& face = main->second.first;
    const bool ascending = face == "yellow" || face == "purple";
    const auto all_s = sampleSpan(geometry.s_min, geometry.s_max,
                                  ascending, geometry.stable);
    total_count = all_s.size();
    const std::size_t limit = rollingLimit(request.path_id, total_count);
    const auto previous = path_cache_.find(request.path_id);
    const std::size_t previous_count = previous == path_cache_.end()
        ? 0U : previous->second.points.size();
    PointList flights;
    PointList observations;
    for (std::size_t index = 0U; index < limit; ++index) {
      Eigen::Vector3d observation;
      const bool strict = index >= previous_count && !geometry.stable;
      if (!sectionObservation(all_s[index], face, local_cloud, geometry,
                              strict, &observation)) break;
      observations.push_back(observation);
      flights.push_back(enforceClearance(faceFlight(face, geometry, observation),
                                         observation, face, local_cloud));
    }
    path = makePath(request.path_id, face, main->second.second,
                    flights, observations, geometry);
    static const std::map<std::string, std::string> incoming = {
        {"yellow", "approach_blade"}, {"red", "transition_yellow_to_red"},
        {"purple", "transition_red_to_purple"}, {"blue", "transition_purple_to_blue"}};
    const auto prior = path_cache_.find(incoming.at(request.path_id));
    if (prior != path_cache_.end() && !prior->second.points.empty() && !path.points.empty()) {
      path.points.front().flight_point = prior->second.points.back().flight_point;
      path.points.front().observation_point = prior->second.points.back().observation_point;
    }
  } else {
    auto cached = transition_cache_.find(request.path_id);
    if (cached == transition_cache_.end()) {
      InspectionPath full = buildTransition(request.path_id, local_cloud, geometry,
                                            request, &result.reason);
      if (full.path_id.empty()) return result;
      cached = transition_cache_.emplace(request.path_id, std::move(full)).first;
    }
    total_count = cached->second.points.size();
    path = cached->second;
    path.points.resize(rollingLimit(request.path_id, total_count));
  }
  lockExecutedPrefix(&path);
  const bool active_is_committed = !active_point_.valid ||
      active_point_.path_id != path.path_id ||
      (execution_commit_frontier_.count(path.path_id) != 0U &&
       execution_commit_frontier_.at(path.path_id).count(
           active_point_.point_index) != 0U);
  if (!active_is_committed && !extendExecutionCommitFrontier(path)) {
    result.reason = "active point missing from planned path";
    return result;
  }
  if (!restoreExecutionCommitFrontier(&path)) {
    result.reason = "committed point missing from regenerated path";
    return result;
  }
  const std::size_t released_before_probe = path.points.size();
  appendTipProbe(&path, total_count, local_cloud, geometry, request);
  if (request.path_id == "yellow" && tip_probe_completed_ && has_tip_probe_base_ &&
      geometry.s_max <= tip_probe_base_s_ + 0.05) {
    path.finalized = true;
  } else {
    path.finalized = released_before_probe >= total_count &&
                     (request.path_id != "yellow" || geometry.stable);
  }
  path_cache_[request.path_id] = path;
  result.valid = true;
  result.reason = "ok";
  result.path = std::move(path);
  return result;
}

}  // namespace wtb_planning
