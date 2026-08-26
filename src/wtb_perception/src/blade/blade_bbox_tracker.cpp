#include <wtb_perception/blade/blade_bbox_tracker.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <set>
#include <tuple>

#include <Eigen/Eigenvalues>

namespace wtb_perception {
namespace {

constexpr double kEpsilon = 1.0e-9;
constexpr double kRadiansToDegrees = 180.0 / 3.14159265358979323846;

bool unit(const Eigen::Vector3d& value, Eigen::Vector3d* result) {
  const double norm = value.norm();
  if (result == nullptr || !std::isfinite(norm) || norm <= kEpsilon) {
    return false;
  }
  *result = value / norm;
  return true;
}

double percentile(std::vector<double> values, double percentage) {
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const double rank =
      (static_cast<double>(values.size()) - 1.0) * percentage / 100.0;
  const std::size_t lower = static_cast<std::size_t>(std::floor(rank));
  const std::size_t upper = static_cast<std::size_t>(std::ceil(rank));
  const double fraction = rank - static_cast<double>(lower);
  return values[lower] * (1.0 - fraction) + values[upper] * fraction;
}

double clipped(double value, double low, double high) {
  return std::min(high, std::max(low, value));
}

std::string lowerTrimmed(const std::string& value) {
  const std::size_t first = value.find_first_not_of(" \t\n\r\f\v");
  if (first == std::string::npos) {
    return std::string();
  }
  const std::size_t last = value.find_last_not_of(" \t\n\r\f\v");
  std::string result = value.substr(first, last - first + 1U);
  std::transform(result.begin(), result.end(), result.begin(),
                 [](unsigned char character) {
                   return static_cast<char>(std::tolower(character));
                 });
  return result;
}

}  // namespace

BladeBBoxTracker::BladeBBoxTracker(const BladeBBoxTrackerConfig& config)
    : config_(config), blade_id_(config.front_blade_id) {
  resetState();
}

void BladeBBoxTracker::resetState() {
  initial_cloud_buffer_.clear();
  has_initial_accumulation_start_time_ = false;
  initial_accumulation_start_time_ = 0.0;
  accumulated_points_.clear();
  initialized_ = false;
  frozen_ = false;
  status_ = "BUILDING";
  frame_id_ = config_.static_frame_id;
  stamp_ = TimeStamp();
  last_cloud_stamp_ = TimeStamp();
  last_extension_stamp_ = TimeStamp();
  has_stamp_ = false;
  has_last_cloud_stamp_ = false;
  has_last_extension_stamp_ = false;
  origin_.setZero();
  u_span_.setZero();
  u_chord_.setZero();
  u_normal_.setZero();
  s_min_ = s_max_ = c_min_ = c_max_ = h_min_ = h_max_ = 0.0;
  has_locked_flight_bounds_ = false;
  locked_flight_bounds_ = {{0.0, 0.0, 0.0, 0.0}};
  has_stable_candidate_since_ = false;
  stable_candidate_since_ = 0.0;
  has_last_stability_length_ = false;
  last_stability_length_ = 0.0;
  no_new_count_ = 0;
  has_initial_uav_s_ = false;
  initial_uav_s_ = 0.0;
  has_max_uav_s_ = false;
  max_uav_s_ = 0.0;
  yellow_observations_.clear();
  yellow_direction_early_corrected_ = false;
  yellow_direction_finalized_ = false;
  has_yellow_direction_reference_span_ = false;
  yellow_direction_reference_span_.setZero();
  yellow_progressive_last_point_count_ = 0U;
  yellow_progressive_last_length_ = 0.0;
  s_max_history_.clear();
}

void BladeBBoxTracker::reset() { resetState(); }

void BladeBBoxTracker::reset(std::int32_t blade_id) {
  blade_id_ = blade_id;
  resetState();
}

void BladeBBoxTracker::startBlade(std::int32_t blade_id) {
  if (blade_id != blade_id_) {
    reset(blade_id);
  }
}

bool BladeBBoxTracker::freeze(bool frozen, const TimeStamp* stamp) {
  if (frozen && !initialized_) {
    return false;
  }
  frozen_ = frozen;
  status_ = frozen_ ? "FINISHED" : "BUILDING";
  if (stamp != nullptr) {
    stamp_ = *stamp;
    has_stamp_ = true;
  }
  has_stable_candidate_since_ = false;
  stable_candidate_since_ = 0.0;
  return true;
}

bool BladeBBoxTracker::lockFlightBounds(std::array<double, 4>* bounds) {
  if (initialized_ && !has_locked_flight_bounds_) {
    locked_flight_bounds_ = flightBounds();
    has_locked_flight_bounds_ = true;
  }
  if (has_locked_flight_bounds_ && bounds != nullptr) {
    *bounds = locked_flight_bounds_;
  }
  return has_locked_flight_bounds_;
}

BladeGeometry BladeBBoxTracker::updateCloud(const BladePointCloud& raw_points,
                                            const BladeCloudUpdate& update_data) {
  startBlade(update_data.blade_id);
  if (frozen_) {
    return geometry();
  }
  BladePointCloud points;
  points.reserve(raw_points.size());
  for (const Eigen::Vector3d& point : raw_points) {
    if (point.allFinite()) {
      points.push_back(point);
    }
  }
  if (points.empty()) {
    return geometry();
  }
  stamp_ = update_data.stamp;
  last_cloud_stamp_ = update_data.stamp;
  has_stamp_ = true;
  has_last_cloud_stamp_ = true;
  if (!initialized_) {
    std::pair<BladePointCloud, bool> accumulation =
        accumulateInitial(points, update_data.stamp_seconds);
    if (!accumulation.second) {
      return geometry();
    }
    if (!initialize(accumulation.first, update_data)) {
      return geometry();
    }
    initial_cloud_buffer_.clear();
    has_initial_accumulation_start_time_ = false;
    return geometry();
  }
  const BladePointCloud local = project(points);
  const double uav_s = (update_data.uav_position - origin_).dot(u_span_);
  if (status_ != "FINISHED") {
    update(points, local, uav_s);
  } else if (config_.accumulate_after_finished) {
    accumulateVisible(points, local,
                      config_.finished_accumulation_span_margin);
  }
  return geometry();
}

YellowCorrectionResult BladeBBoxTracker::updateActiveObservation(
    int point_index, const Eigen::Vector3d& point,
    const std::string& face_id, bool final, bool progressive) {
  if (lowerTrimmed(face_id) != "yellow" || !initialized_) {
    return {false, "非黄色活动观察或包围盒未初始化"};
  }
  if (!point.allFinite()) {
    return {false, "黄色观察点无效"};
  }
  yellow_observations_[point_index] = point;
  return correctFromYellowObservations(final, progressive);
}

YellowCorrectionResult BladeBBoxTracker::correctFromYellowObservations(
    bool final, bool progressive) {
  if (!config_.yellow_direction_correction_enabled) {
    return {false, "黄色观察点方向校正已关闭"};
  }
  if (final && yellow_direction_finalized_) {
    return {false, "黄色观察点最终方向已经校正"};
  }
  const std::size_t minimum = final ? config_.yellow_direction_min_points
                                    : config_.yellow_direction_early_min_points;
  if (yellow_observations_.size() < minimum) {
    return {false, "黄色观察点不足" +
                       std::to_string(yellow_observations_.size()) + "/" +
                       std::to_string(minimum)};
  }

  BladePointCloud points;
  points.reserve(yellow_observations_.size());
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const auto& observation : yellow_observations_) {
    points.push_back(observation.second);
    mean += observation.second;
  }
  mean /= static_cast<double>(points.size());
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const Eigen::Vector3d& point : points) {
    const Eigen::Vector3d centered = point - mean;
    covariance += centered * centered.transpose();
  }
  covariance /= static_cast<double>(std::max<std::size_t>(1U, points.size()));
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info() != Eigen::Success) {
    return {false, "黄色观察点直线性不足"};
  }
  const Eigen::Vector3d values = solver.eigenvalues();
  const double linearity = values[2] / std::max(values[1], kEpsilon);
  Eigen::Vector3d candidate;
  if (!unit(solver.eigenvectors().col(2), &candidate) ||
      linearity < config_.yellow_direction_min_linearity) {
    return {false, "黄色观察点直线性不足"};
  }
  if (candidate.dot(u_span_) < 0.0) {
    candidate = -candidate;
  }
  const double raw_step =
      std::acos(clipped(candidate.dot(u_span_), -1.0, 1.0)) *
      kRadiansToDegrees;
  if (progressive &&
      raw_step > config_.yellow_direction_progressive_max_step_deg) {
    const double ratio =
        config_.yellow_direction_progressive_max_step_deg / raw_step;
    if (!unit((1.0 - ratio) * u_span_ + ratio * candidate, &candidate)) {
      return {false, "黄色观察方向无法建立正交坐标"};
    }
  }
  Eigen::Vector3d new_chord;
  Eigen::Vector3d new_normal;
  if (!unit(u_normal_.cross(candidate), &new_chord) ||
      !unit(candidate.cross(new_chord), &new_normal)) {
    return {false, "黄色观察方向无法建立正交坐标"};
  }
  if (new_normal.dot(u_normal_) < 0.0) {
    new_chord = -new_chord;
    new_normal = -new_normal;
  }
  std::vector<double> projected;
  projected.reserve(points.size());
  for (const Eigen::Vector3d& point : points) {
    projected.push_back((point - origin_).dot(candidate));
  }
  const double length = percentile(projected, 98.0) -
                        percentile(projected, 2.0);
  const double min_length = final ? config_.yellow_direction_min_length
                                  : config_.yellow_direction_early_min_length;
  if (length < min_length) {
    return {false, "黄色观察点覆盖长度不足"};
  }
  const double step =
      std::acos(clipped(candidate.dot(u_span_), -1.0, 1.0)) *
      kRadiansToDegrees;
  const double min_step =
      progressive ? config_.yellow_direction_progressive_min_step_deg
                  : config_.yellow_direction_min_angle_deg;
  const double max_step =
      progressive ? config_.yellow_direction_progressive_max_step_deg
                  : config_.yellow_direction_max_angle_deg;
  if (step < min_step || step > max_step + 1.0e-6) {
    return {false, "黄色观察方向变化超出阈值"};
  }
  if (!has_yellow_direction_reference_span_) {
    yellow_direction_reference_span_ = u_span_;
    has_yellow_direction_reference_span_ = true;
  }

  const double old_c_size = c_max_ - c_min_;
  const double old_h_size = h_max_ - h_min_;
  const Eigen::Vector3d offset = 0.5 * (c_min_ + c_max_) * u_chord_ +
                                 0.5 * (h_min_ + h_max_) * u_normal_;
  const std::array<double, 4> flight = flightBounds();
  const Eigen::Vector3d flight_offset =
      0.5 * (flight[0] + flight[1]) * u_chord_ +
      0.5 * (flight[2] + flight[3]) * u_normal_;
  const double flight_c_size = flight[1] - flight[0];
  const double flight_h_size = flight[3] - flight[2];
  u_span_ = candidate;
  u_chord_ = new_chord;
  u_normal_ = new_normal;
  const double c_center = offset.dot(new_chord);
  const double h_center = offset.dot(new_normal);
  c_min_ = c_center - old_c_size / 2.0;
  c_max_ = c_center + old_c_size / 2.0;
  h_min_ = h_center - old_h_size / 2.0;
  h_max_ = h_center + old_h_size / 2.0;
  const double flight_c = flight_offset.dot(new_chord);
  const double flight_h = flight_offset.dot(new_normal);
  locked_flight_bounds_ = {{flight_c - flight_c_size / 2.0,
                            flight_c + flight_c_size / 2.0,
                            flight_h - flight_h_size / 2.0,
                            flight_h + flight_h_size / 2.0}};
  has_locked_flight_bounds_ = true;
  if (final) {
    s_min_ = std::max(config_.root_s_min, percentile(projected, 2.0));
    s_max_ = std::min(config_.max_blade_span, percentile(projected, 98.0));
  }

  const BladePointCloud local = project(accumulated_points_);
  BladePointCloud retained;
  retained.reserve(accumulated_points_.size());
  for (std::size_t index = 0U; index < accumulated_points_.size(); ++index) {
    if (local[index].x() >=
            s_min_ - config_.finished_accumulation_span_margin &&
        local[index].x() <=
            s_max_ + config_.finished_accumulation_span_margin) {
      retained.push_back(accumulated_points_[index]);
    }
  }
  accumulated_points_ = voxel(retained);
  s_max_history_.clear();
  s_max_history_.push_back(s_max_);
  yellow_direction_early_corrected_ =
      yellow_direction_early_corrected_ || !final;
  yellow_direction_finalized_ = final;
  return {true, "黄色观察方向已校正"};
}

BladeGeometry BladeBBoxTracker::geometry() const {
  BladeGeometry result;
  result.blade_id = blade_id_;
  result.frame_id = frame_id_;
  if (has_stamp_) {
    result.stamp = stamp_;
  }
  if (initialized_) {
    result.origin = origin_;
    result.u_span = u_span_;
    result.u_chord = u_chord_;
    result.u_normal = u_normal_;
    result.s_min = s_min_;
    result.s_max = s_max_;
    result.blade_width_min = c_min_;
    result.blade_width_max = c_max_;
    result.blade_thickness_min = h_min_;
    result.blade_thickness_max = h_max_;
    const std::array<double, 4> flight = flightBounds();
    result.flight_width_min = flight[0];
    result.flight_width_max = flight[1];
    result.flight_thickness_min = flight[2];
    result.flight_thickness_max = flight[3];
  }
  result.valid = initialized_;
  result.stable = status_ == "FINISHED";
  result.frozen = frozen_;
  result.status = status_;
  if (has_last_cloud_stamp_) {
    result.last_cloud_stamp = last_cloud_stamp_;
  }
  if (has_last_extension_stamp_) {
    result.last_extension_stamp = last_extension_stamp_;
  }
  return result;
}

BladePointCloud BladeBBoxTracker::accumulatedCloud() const {
  return accumulated_points_;
}

BladePointCloud BladeBBoxTracker::voxel(const BladePointCloud& points) const {
  BladePointCloud result;
  if (config_.accumulated_voxel_size > 0.0 && !points.empty()) {
    using Key = std::tuple<std::int64_t, std::int64_t, std::int64_t>;
    std::set<Key> seen;
    result.reserve(points.size());
    for (const Eigen::Vector3d& point : points) {
      const Key key(
          static_cast<std::int64_t>(
              std::floor(point.x() / config_.accumulated_voxel_size)),
          static_cast<std::int64_t>(
              std::floor(point.y() / config_.accumulated_voxel_size)),
          static_cast<std::int64_t>(
              std::floor(point.z() / config_.accumulated_voxel_size)));
      if (seen.insert(key).second) {
        result.push_back(point);
      }
    }
  } else {
    result = points;
  }
  if (result.size() <= config_.max_accumulated_points) {
    return result;
  }
  BladePointCloud limited;
  limited.reserve(config_.max_accumulated_points);
  if (config_.max_accumulated_points == 0U) {
    return limited;
  }
  if (config_.max_accumulated_points == 1U) {
    limited.push_back(result.front());
    return limited;
  }
  for (std::size_t index = 0U; index < config_.max_accumulated_points;
       ++index) {
    const double position =
        static_cast<double>(index) * static_cast<double>(result.size() - 1U) /
        static_cast<double>(config_.max_accumulated_points - 1U);
    limited.push_back(result[static_cast<std::size_t>(position)]);
  }
  return limited;
}

std::pair<BladePointCloud, bool> BladeBBoxTracker::accumulateInitial(
    const BladePointCloud& points, double stamp_seconds) {
  if (config_.initial_accumulation_duration <= 0.0) {
    return {voxel(points), true};
  }
  if (!has_initial_accumulation_start_time_ ||
      stamp_seconds < initial_accumulation_start_time_) {
    initial_cloud_buffer_.clear();
    initial_accumulation_start_time_ = stamp_seconds;
    has_initial_accumulation_start_time_ = true;
  }
  initial_cloud_buffer_.emplace_back(stamp_seconds, voxel(points));
  BladePointCloud combined;
  for (const TimedCloud& timed : initial_cloud_buffer_) {
    combined.insert(combined.end(), timed.second.begin(), timed.second.end());
  }
  return {voxel(combined),
          stamp_seconds - initial_accumulation_start_time_ >=
              config_.initial_accumulation_duration};
}

BladePointCloud BladeBBoxTracker::projectWith(
    const BladePointCloud& points, const Eigen::Vector3d& origin,
    const Eigen::Vector3d& span, const Eigen::Vector3d& chord,
    const Eigen::Vector3d& normal) {
  BladePointCloud result;
  result.reserve(points.size());
  for (const Eigen::Vector3d& point : points) {
    const Eigen::Vector3d delta = point - origin;
    result.emplace_back(delta.dot(span), delta.dot(chord), delta.dot(normal));
  }
  return result;
}

BladePointCloud BladeBBoxTracker::project(const BladePointCloud& points) const {
  return projectWith(points, origin_, u_span_, u_chord_, u_normal_);
}

bool BladeBBoxTracker::initialize(const BladePointCloud& points,
                                  const BladeCloudUpdate& update_data) {
  Eigen::Vector3d span;
  Eigen::Vector3d chord;
  Eigen::Vector3d normal;
  if (!unit(update_data.u_span, &span) ||
      !unit(update_data.u_chord, &chord) ||
      !unit(update_data.u_normal, &normal)) {
    return false;
  }
  const BladePointCloud local =
      projectWith(points, update_data.origin, span, chord, normal);
  BladePointCloud root;
  BladePointCloud accepted;
  for (std::size_t index = 0U; index < local.size(); ++index) {
    const Eigen::Vector3d& value = local[index];
    if (value.x() >= config_.root_s_min &&
        value.x() <= config_.root_s_max &&
        std::abs(value.y()) <= config_.initial_chord_half_width &&
        std::abs(value.z()) <= config_.initial_normal_half_thickness) {
      root.push_back(value);
    }
  }
  if (root.size() < config_.initial_min_points) {
    return false;
  }
  std::vector<double> s_values;
  std::vector<double> c_values;
  std::vector<double> h_values;
  s_values.reserve(root.size());
  c_values.reserve(root.size());
  h_values.reserve(root.size());
  for (const Eigen::Vector3d& value : root) {
    s_values.push_back(value.x());
    c_values.push_back(value.y());
    h_values.push_back(value.z());
  }
  origin_ = update_data.origin;
  u_span_ = span;
  u_chord_ = chord;
  u_normal_ = normal;
  s_min_ = config_.root_s_min;
  s_max_ = clipped(percentile(s_values, config_.bound_high_percentile),
                   config_.root_s_min + config_.min_extension,
                   config_.root_s_max);
  c_min_ = percentile(c_values, config_.bound_low_percentile) -
           config_.bbox_chord_padding;
  c_max_ = percentile(c_values, config_.bound_high_percentile) +
           config_.bbox_chord_padding;
  h_min_ = percentile(h_values, config_.bound_low_percentile) -
           config_.bbox_normal_padding;
  h_max_ = percentile(h_values, config_.bound_high_percentile) +
           config_.bbox_normal_padding;
  ensureCrossSize();
  for (std::size_t index = 0U; index < local.size(); ++index) {
    const Eigen::Vector3d& value = local[index];
    const bool in_root_window =
        value.x() >= config_.root_s_min &&
        value.x() <= config_.root_s_max &&
        std::abs(value.y()) <= config_.initial_chord_half_width &&
        std::abs(value.z()) <= config_.initial_normal_half_thickness;
    if (in_root_window && value.x() <= s_max_) {
      accepted.push_back(points[index]);
    }
  }
  accumulated_points_ = voxel(accepted);
  frame_id_ = update_data.frame_id.empty() ? frame_id_ : update_data.frame_id;
  initialized_ = true;
  initial_uav_s_ = (update_data.uav_position - origin_).dot(u_span_);
  max_uav_s_ = initial_uav_s_;
  has_initial_uav_s_ = true;
  has_max_uav_s_ = true;
  last_stability_length_ = s_max_ - s_min_;
  has_last_stability_length_ = true;
  s_max_history_.push_back(s_max_);
  while (s_max_history_.size() > config_.s_max_smooth_window) {
    s_max_history_.pop_front();
  }
  return true;
}

void BladeBBoxTracker::ensureCrossSize() {
  if (c_max_ - c_min_ < config_.min_bbox_cross_size) {
    const double center = 0.5 * (c_min_ + c_max_);
    c_min_ = center - config_.min_bbox_cross_size / 2.0;
    c_max_ = center + config_.min_bbox_cross_size / 2.0;
  }
  if (h_max_ - h_min_ < config_.min_bbox_cross_size) {
    const double center = 0.5 * (h_min_ + h_max_);
    h_min_ = center - config_.min_bbox_cross_size / 2.0;
    h_max_ = center + config_.min_bbox_cross_size / 2.0;
  }
}

std::array<double, 4> BladeBBoxTracker::flightBounds() const {
  if (has_locked_flight_bounds_) {
    return locked_flight_bounds_;
  }
  const double c_center = 0.5 * (c_min_ + c_max_);
  const double h_center = 0.5 * (h_min_ + h_max_);
  const double width =
      std::max(c_max_ - c_min_, config_.min_bbox_cross_size);
  const double height =
      std::max(h_max_ - h_min_, config_.min_bbox_cross_size);
  const double flight_width =
      width * config_.inspection_bbox_width_multiplier;
  const double flight_height =
      height * config_.inspection_bbox_width_multiplier;
  return {{c_center - flight_width / 2.0, c_center + flight_width / 2.0,
           h_center - flight_height / 2.0,
           h_center + flight_height / 2.0}};
}

bool BladeBBoxTracker::continuousFrontier(const std::vector<double>& values,
                                          double* frontier) const {
  std::vector<double> candidates;
  for (double value : values) {
    if (value > s_max_ + config_.min_extension) {
      candidates.push_back(value);
    }
  }
  std::sort(candidates.begin(), candidates.end());
  double previous = s_max_;
  bool found = false;
  for (double value : candidates) {
    if (value - previous > config_.max_continuity_gap) {
      break;
    }
    previous = value;
    *frontier = value;
    found = true;
  }
  return found;
}

void BladeBBoxTracker::update(const BladePointCloud& points,
                              const BladePointCloud& local, double uav_s) {
  std::vector<double> corridor_values;
  for (const Eigen::Vector3d& value : local) {
    const bool corridor =
        value.x() >= s_max_ - config_.continuity_backtrack &&
        std::abs(value.y() - 0.5 * (c_min_ + c_max_)) <=
            0.5 * (c_max_ - c_min_) + config_.chord_continuity_margin &&
        std::abs(value.z() - 0.5 * (h_min_ + h_max_)) <=
            0.5 * (h_max_ - h_min_) + config_.normal_continuity_margin;
    if (corridor) {
      corridor_values.push_back(value.x());
    }
  }
  double target = 0.0;
  bool extended = false;
  if (continuousFrontier(corridor_values, &target)) {
    target = clipped(target, s_max_, config_.max_blade_span);
    s_max_history_.push_back(target);
    while (s_max_history_.size() > config_.s_max_smooth_window) {
      s_max_history_.pop_front();
    }
    const double mean =
        std::accumulate(s_max_history_.begin(), s_max_history_.end(), 0.0) /
        static_cast<double>(s_max_history_.size());
    const double proposed =
        std::min(std::max(s_max_, mean), s_max_ + config_.max_span_growth);
    if (proposed > s_max_ + config_.min_extension) {
      s_max_ = proposed;
      last_extension_stamp_ = stamp_;
      has_last_extension_stamp_ = true;
      extended = true;
    }
  }
  accumulateVisible(points, local, 0.0);
  max_uav_s_ = std::max(max_uav_s_, uav_s);
  has_max_uav_s_ = true;
  no_new_count_ = extended ? 0 : no_new_count_ + 1;
  if (no_new_count_ >= config_.no_new_point_frames &&
      uav_s >= s_max_ - config_.finish_uav_lag) {
    status_ = "FINISHED";
  }
}

void BladeBBoxTracker::accumulateVisible(const BladePointCloud& points,
                                         const BladePointCloud& local,
                                         double span_margin) {
  BladePointCloud combined = accumulated_points_;
  for (std::size_t index = 0U; index < local.size(); ++index) {
    const Eigen::Vector3d& value = local[index];
    if (value.x() >= s_min_ - span_margin &&
        value.x() <= s_max_ + span_margin &&
        value.y() >= c_min_ - config_.chord_continuity_margin &&
        value.y() <= c_max_ + config_.chord_continuity_margin &&
        value.z() >= h_min_ - config_.normal_continuity_margin &&
        value.z() <= h_max_ + config_.normal_continuity_margin) {
      combined.push_back(points[index]);
    }
  }
  accumulated_points_ = voxel(combined);
}

}  // namespace wtb_perception
