#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/StdVector>

#include <wtb_perception/blade/blade_geometry.hpp>

namespace wtb_perception {

using BladePointCloud =
    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>>;

struct BladeBBoxTrackerConfig {
  std::int32_t front_blade_id = 1;
  std::string static_frame_id = "map";
  std::size_t s_max_smooth_window = 3U;
  double accumulated_voxel_size = 0.0;
  std::size_t max_accumulated_points = 1000U;
  double initial_accumulation_duration = 0.0;
  std::size_t initial_min_points = 3U;
  double root_s_min = 0.0;
  double root_s_max = 1.0;
  double initial_chord_half_width = 4.0;
  double initial_normal_half_thickness = 2.0;
  double bound_low_percentile = 2.0;
  double bound_high_percentile = 98.0;
  double bbox_chord_padding = 0.0;
  double bbox_normal_padding = 0.0;
  double min_bbox_cross_size = 0.1;
  double min_extension = 0.01;
  double max_blade_span = 10.0;
  double continuity_backtrack = 0.5;
  double chord_continuity_margin = 0.6;
  double normal_continuity_margin = 0.35;
  double max_continuity_gap = 0.8;
  double max_span_growth = 1.0;
  bool accumulate_after_finished = false;
  double finished_accumulation_span_margin = 0.0;
  double inspection_bbox_width_multiplier = 10.0;
  int no_new_point_frames = 3;
  double finish_uav_lag = 1.0;
  bool yellow_direction_correction_enabled = true;
  std::size_t yellow_direction_min_points = 3U;
  std::size_t yellow_direction_early_min_points = 3U;
  double yellow_direction_min_length = 0.5;
  double yellow_direction_early_min_length = 0.5;
  double yellow_direction_min_linearity = 2.0;
  double yellow_direction_progressive_max_step_deg = 15.0;
  double yellow_direction_progressive_min_step_deg = 0.1;
  double yellow_direction_min_angle_deg = 0.1;
  double yellow_direction_max_angle_deg = 45.0;
};

struct BladeCloudUpdate {
  std::int32_t blade_id = 1;
  Eigen::Vector3d uav_position = Eigen::Vector3d::Zero();
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  Eigen::Vector3d u_span = Eigen::Vector3d::Zero();
  Eigen::Vector3d u_chord = Eigen::Vector3d::Zero();
  Eigen::Vector3d u_normal = Eigen::Vector3d::Zero();
  std::string frame_id;
  TimeStamp stamp;
  double stamp_seconds = 0.0;
};

struct YellowCorrectionResult {
  bool corrected = false;
  std::string detail;
};

class BladeBBoxTracker {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit BladeBBoxTracker(const BladeBBoxTrackerConfig& config);

  void reset();
  void reset(std::int32_t blade_id);
  void startBlade(std::int32_t blade_id);
  BladeGeometry updateCloud(const BladePointCloud& points,
                            const BladeCloudUpdate& update);
  YellowCorrectionResult updateActiveObservation(
      int point_index, const Eigen::Vector3d& point,
      const std::string& face_id, bool final = false,
      bool progressive = false);
  YellowCorrectionResult correctFromYellowObservations(
      bool final = true, bool progressive = false);
  bool freeze(bool frozen = true, const TimeStamp* stamp = nullptr);
  bool lockFlightBounds(std::array<double, 4>* bounds = nullptr);

  BladeGeometry geometry() const;
  BladePointCloud accumulatedCloud() const;

 private:
  using TimedCloud = std::pair<double, BladePointCloud>;

  void resetState();
  BladePointCloud voxel(const BladePointCloud& points) const;
  std::pair<BladePointCloud, bool> accumulateInitial(
      const BladePointCloud& points, double stamp_seconds);
  static BladePointCloud projectWith(const BladePointCloud& points,
                                     const Eigen::Vector3d& origin,
                                     const Eigen::Vector3d& span,
                                     const Eigen::Vector3d& chord,
                                     const Eigen::Vector3d& normal);
  BladePointCloud project(const BladePointCloud& points) const;
  bool initialize(const BladePointCloud& points,
                  const BladeCloudUpdate& update);
  void ensureCrossSize();
  std::array<double, 4> flightBounds() const;
  bool continuousFrontier(const std::vector<double>& values,
                          double* frontier) const;
  void update(const BladePointCloud& points, const BladePointCloud& local,
              double uav_s);
  void accumulateVisible(const BladePointCloud& points,
                         const BladePointCloud& local, double span_margin);

  BladeBBoxTrackerConfig config_;
  std::int32_t blade_id_ = 0;
  std::deque<TimedCloud> initial_cloud_buffer_;
  bool has_initial_accumulation_start_time_ = false;
  double initial_accumulation_start_time_ = 0.0;
  BladePointCloud accumulated_points_;

  bool initialized_ = false;
  bool frozen_ = false;
  std::string status_;
  std::string frame_id_;
  TimeStamp stamp_;
  TimeStamp last_cloud_stamp_;
  TimeStamp last_extension_stamp_;
  bool has_stamp_ = false;
  bool has_last_cloud_stamp_ = false;
  bool has_last_extension_stamp_ = false;

  Eigen::Vector3d origin_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d u_span_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d u_chord_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d u_normal_ = Eigen::Vector3d::Zero();
  double s_min_ = 0.0;
  double s_max_ = 0.0;
  double c_min_ = 0.0;
  double c_max_ = 0.0;
  double h_min_ = 0.0;
  double h_max_ = 0.0;

  bool has_locked_flight_bounds_ = false;
  std::array<double, 4> locked_flight_bounds_{{0.0, 0.0, 0.0, 0.0}};
  bool has_stable_candidate_since_ = false;
  double stable_candidate_since_ = 0.0;
  bool has_last_stability_length_ = false;
  double last_stability_length_ = 0.0;
  int no_new_count_ = 0;
  bool has_initial_uav_s_ = false;
  double initial_uav_s_ = 0.0;
  bool has_max_uav_s_ = false;
  double max_uav_s_ = 0.0;
  std::deque<double> s_max_history_;

  std::map<int, Eigen::Vector3d,
           std::less<int>,
           Eigen::aligned_allocator<std::pair<const int, Eigen::Vector3d>>>
      yellow_observations_;
  bool yellow_direction_early_corrected_ = false;
  bool yellow_direction_finalized_ = false;
  bool has_yellow_direction_reference_span_ = false;
  Eigen::Vector3d yellow_direction_reference_span_ =
      Eigen::Vector3d::Zero();
  std::size_t yellow_progressive_last_point_count_ = 0U;
  double yellow_progressive_last_length_ = 0.0;
};

}  // namespace wtb_perception
