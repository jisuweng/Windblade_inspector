#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace wtb_perception {

struct FermatRefinementConfig {
  double resolution_m{0.20};
  double depth_step_m{0.20};
  double ring_arc_step_m{0.15};
  double ring_normal_base_tolerance_m{0.20};
  double ring_normal_uncertainty_deg{2.0};
  double axial_consistency_voxels{2.0};
  double search_margin_m{0.60};
  bool coarse_plane_local_search{true};
  double coarse_plane_local_band_m{1.20};
  double max_search_depth_m{0.0};
  int ring_candidate_count{5};
  int locked_radius_neighbor_count{2};
  double locked_radius_neighbor_step_m{0.20};
  int locked_radius_fallback_failures{3};
  bool strict_ring_radius_lock{false};
  double ring_quantile_low{25.0};
  double ring_quantile_high{60.0};
  double min_ring_radius_m{1.0};
  int min_scale_points_per_blade{6};
  double map_scale_plane_half_depth_m{0.60};
  std::vector<double> dbscan_eps_m{0.35, 0.50, 0.70};
  int dbscan_min_samples{2};
  int min_cluster_points{2};
  double min_triangle_area_ratio{0.02};
  double max_triangle_angle_deg{119.5};
  double fermat_ray_tolerance_deg{0.10};
  bool validate_front_directions{false};
  bool require_front_direction_reference{false};
  double front_direction_tolerance_deg{25.0};
  double convergence_angle_deg{1.0};
  double hub_convergence_voxels{2.0};
  double hub_convergence_ring_ratio{0.03};
  double normal_convergence_deg{0.25};
};

struct FermatRefinementInput {
  std::vector<Eigen::Vector3d> occupied_voxel_centers;
  Eigen::Vector3d coarse_normal{Eigen::Vector3d::Zero()};
  Eigen::Vector3d plane_reference{Eigen::Vector3d::Zero()};
  Eigen::Vector3d search_origin{Eigen::Vector3d::Zero()};
  std::vector<Eigen::Vector3d> blade_hint_points;
  std::vector<int> blade_hint_labels;
  std::uint64_t map_revision{0};
};

struct FermatRefinementResult {
  bool success{false};
  std::string reason;
  Eigen::Vector3d fermat_hub{Eigen::Vector3d::Zero()};
  std::array<Eigen::Vector3d, 3> directions;
  std::array<Eigen::Vector3d, 3> bri_centers;
  std::array<int, 3> cluster_sizes{{0, 0, 0}};
  Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
  Eigen::Vector3d search_origin{Eigen::Vector3d::Zero()};
  Eigen::Vector3d search_center{Eigen::Vector3d::Zero()};
  std::vector<Eigen::Vector3d> ring_points;
  std::vector<Eigen::Vector3d> bri_hits;
  double search_depth_m{0.0};
  double ring_radius_m{0.0};
  double eps_used_m{0.0};
  std::uint64_t map_revision{0};
  std::uint32_t outer_iteration{0};
};

struct FermatConvergenceMetrics {
  bool converged{false};
  std::array<double, 3> direction_errors_deg{{
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity()}};
  double hub_change_m{std::numeric_limits<double>::infinity()};
  double hub_threshold_m{0.0};
  double normal_error_deg{std::numeric_limits<double>::infinity()};
};

class FermatHubRefinement {
 public:
  explicit FermatHubRefinement(
      const FermatRefinementConfig& config = FermatRefinementConfig());

  FermatRefinementResult refine(const FermatRefinementInput& input);
  FermatConvergenceMetrics alignAndCheck(
      FermatRefinementResult* current,
      const FermatRefinementResult& previous) const;
  void reset();
  const FermatRefinementConfig& config() const;

  static bool strictFermatPoint(
      const std::array<Eigen::Vector2d, 3>& triangle,
      Eigen::Vector2d* result, std::string* reason = nullptr);

 private:
  FermatRefinementConfig config_;
  double locked_ring_radius_m_{
      std::numeric_limits<double>::quiet_NaN()};
  int locked_radius_failures_{0};
};

enum class FermatPhase {
  WAIT_CLIMB_STOP,
  WAIT_COARSE_GEOMETRY,
  WAIT_TARGET_REACHED,
  WAIT_NEW_OCCUPANCY_MAP,
  SEARCHING_BRI,
  WAIT_FINAL_TARGET_REACHED,
  GEOMETRY_CONVERGED,
  FAILED_HOLD,
};

std::string toString(FermatPhase phase);

struct FermatFsmConfig {
  int max_outer_iterations{8};
  int max_search_failures{30};
  double target_reach_timeout_s{180.0};
  double session_timeout_s{600.0};
  bool require_climb_stop{true};
};

struct FermatFsmContext {
  double now_s{0.0};
  bool climb_stop_latched{false};
  bool coarse_inputs_ready{false};
  std::uint64_t map_revision{0};
  double map_stamp_s{0.0};
  bool target_ack_matches{false};
  bool target_ack_odometry_valid{false};
  bool search_completed{false};
  bool search_succeeded{false};
  bool geometry_converged{false};
  bool fatal_failure{false};
  std::string failure_detail;
};

struct FermatFsmSnapshot {
  FermatPhase phase{FermatPhase::WAIT_CLIMB_STOP};
  double phase_started_s{0.0};
  double session_started_s{0.0};
  double map_required_after_s{0.0};
  std::uint64_t map_required_after_revision{0};
  int outer_iteration{0};
  int search_failures{0};
  std::string failure_detail;
};

struct FermatFsmUpdate {
  bool changed{false};
  bool reset_session{false};
  bool capture_search_origin{false};
  bool run_search{false};
  bool publish_geometry{false};
  bool publish_target{false};
  bool final_target{false};
  bool publish_converged{false};
  bool alignment_complete{false};
  std::string reason;
};

class FermatRefinementFsm {
 public:
  explicit FermatRefinementFsm(
      const FermatFsmConfig& config = FermatFsmConfig());

  void reset(double now_s);
  FermatFsmUpdate update(const FermatFsmContext& context);
  FermatFsmSnapshot snapshot() const;

 private:
  void transit(FermatPhase next, double now_s,
               const std::string& reason, FermatFsmUpdate* update);
  void fail(double now_s, const std::string& reason,
            FermatFsmUpdate* update);

  FermatFsmConfig config_;
  FermatFsmSnapshot snapshot_;
};

}  // namespace wtb_perception
