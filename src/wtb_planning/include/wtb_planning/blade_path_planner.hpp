#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <wtb_perception/blade/blade_geometry.hpp>

namespace wtb_planning {

using BladeCloud = std::vector<Eigen::Vector3d>;

struct InspectionPathPoint {
  Eigen::Vector3d flight_point = Eigen::Vector3d::Zero();
  Eigen::Vector3d observation_point = Eigen::Vector3d::Zero();
  std::string path_id;
  std::int32_t point_index = 0;
  double progress_s = 0.0;
};

struct PlannedInspectionPath {
  std::string path_id;
  std::string face_id;
  std::string direction;
  bool finalized = false;
  std::vector<InspectionPathPoint> points;
};

struct PathRequest {
  std::string path_id;
  bool has_transition_start = false;
  Eigen::Vector3d transition_start = Eigen::Vector3d::Zero();
  bool cloud_fresh = true;
};

struct BladePathPlannerConfig {
  double path_spacing = 0.50;
  double transition_spacing = 0.30;
  double transition_safety = 0.50;
  double min_view_distance = 1.0;
  double min_blade_clearance = 0.50;
  double span_window = 0.50;
  std::size_t min_section_points = 3U;
  std::size_t rolling_lookahead_points = 8U;
  double rolling_buffer_seconds = 3.0;
  double rolling_inspection_speed = 2.0;
  double rolling_transition_speed = 2.0;
  double rolling_inspection_command_lookahead = 1.0;
  double rolling_transition_command_lookahead = 0.8;
  std::size_t rolling_min_section_points = 6U;
  double surface_band_fraction = 0.15;
  double axis_change_limit_rad = 0.17453292519943295;
  double tip_probe_distance = 0.80;
};

struct PlanningResult {
  bool valid = false;
  std::string reason;
  PlannedInspectionPath path;
};

struct ActivePointIdentity {
  bool valid = false;
  std::string path_id;
  std::int32_t point_index = -1;
};

class BladePathPlanner {
 public:
  explicit BladePathPlanner(
      const BladePathPlannerConfig& config = BladePathPlannerConfig());

  PlanningResult plan(const wtb_perception::BladeGeometry& geometry,
                      const BladeCloud& accumulated_cloud,
                      const PathRequest& request);
  void updateExecutedPoint(const std::string& path_id,
                           std::int32_t point_index);
  void updateExecutedPoint(const InspectionPathPoint& point);
  bool updateActivePoint(const std::string& path_id,
                         std::int32_t point_index);
  bool releasePathSnapshot(const PlannedInspectionPath& path);
  void clearActivePoint();
  void acceptGeometryRealignment(
      const wtb_perception::BladeGeometry& geometry);
  void reset();

  const ActivePointIdentity& activePoint() const;
  std::int32_t executedPointIndex(const std::string& path_id) const;
  const std::map<std::string, PlannedInspectionPath>& pathCache() const;

 private:
  struct LocalGeometry;
  using PointList = std::vector<Eigen::Vector3d>;

  bool buildLocalGeometry(const wtb_perception::BladeGeometry& source,
                          const std::string& requested_path,
                          LocalGeometry* output, std::string* reason);
  PointList worldToLocal(const BladeCloud& points,
                         const LocalGeometry& geometry) const;
  Eigen::Vector3d worldToLocal(const Eigen::Vector3d& point,
                               const LocalGeometry& geometry) const;
  Eigen::Vector3d localToWorld(const Eigen::Vector3d& point,
                               const LocalGeometry& geometry) const;
  std::vector<double> sampleSpan(double s_min, double s_max,
                                 bool ascending, bool finalized) const;
  bool sectionObservation(double sample_s, const std::string& face,
                          const PointList& local_cloud,
                          const LocalGeometry& geometry, bool strict,
                          Eigen::Vector3d* observation) const;
  Eigen::Vector3d faceFlight(const std::string& face,
                             const LocalGeometry& geometry,
                             const Eigen::Vector3d& observation) const;
  Eigen::Vector3d enforceClearance(const Eigen::Vector3d& flight,
                                   const Eigen::Vector3d& observation,
                                   const std::string& face,
                                   const PointList& local_cloud) const;
  std::size_t rollingLimit(const std::string& path_id,
                           std::size_t total_count) const;
  PlannedInspectionPath makePath(const std::string& path_id,
                          const std::string& face_id,
                          const std::string& direction,
                          const PointList& flights_local,
                          const PointList& observations_local,
                          const LocalGeometry& geometry) const;
  bool singleFacePair(const std::string& face, double sample_s,
                      const PointList& local_cloud,
                      const LocalGeometry& geometry,
                      Eigen::Vector3d* flight,
                      Eigen::Vector3d* observation) const;
  PointList quadraticArc(const Eigen::Vector3d& first,
                         const Eigen::Vector3d& control,
                         const Eigen::Vector3d& second) const;
  PointList transitionArc(const std::string& path_id,
                          const Eigen::Vector3d& first,
                          const Eigen::Vector3d& second,
                          const LocalGeometry& geometry) const;
  PlannedInspectionPath buildTransition(const std::string& path_id,
                                 const PointList& local_cloud,
                                 const LocalGeometry& geometry,
                                 const PathRequest& request,
                                 std::string* reason);
  void lockExecutedPrefix(PlannedInspectionPath* path) const;
  bool restoreExecutionCommitFrontier(PlannedInspectionPath* path) const;
  bool restoreExecutionLifetimePoints(PlannedInspectionPath* path) const;
  bool extendExecutionCommitFrontier(const PlannedInspectionPath& source);
  void advanceExecutionCommitFrontier(const std::string& path_id,
                                      std::int32_t executed_index);
  void pruneExecutionCommitFrontier(const std::string& path_id,
                                    std::int32_t executed_index);
  void appendTipProbe(PlannedInspectionPath* path, std::size_t total_count,
                      const PointList& local_cloud,
                      const LocalGeometry& geometry,
                      const PathRequest& request);

  BladePathPlannerConfig config_;
  std::string requested_path_id_;
  std::map<std::string, PlannedInspectionPath> path_cache_;
  std::map<std::string, PlannedInspectionPath> transition_cache_;
  std::map<std::string, std::int32_t> executed_indices_;
  std::map<std::string, std::map<std::int32_t, InspectionPathPoint>>
      executed_points_;
  std::map<std::string, std::map<std::int32_t, InspectionPathPoint>>
      execution_commit_frontier_;
  std::map<std::string, std::map<std::int32_t, InspectionPathPoint>>
      execution_lifetime_points_;
  ActivePointIdentity active_point_;
  std::map<std::string, bool> rolling_started_;
  bool has_last_axes_ = false;
  Eigen::Matrix3d last_axes_ = Eigen::Matrix3d::Identity();
  bool has_locked_flight_bounds_ = false;
  Eigen::Vector4d locked_flight_bounds_ = Eigen::Vector4d::Zero();
  bool has_tip_probe_base_ = false;
  double tip_probe_base_s_ = 0.0;
  std::int32_t tip_probe_index_ = -1;
  bool tip_probe_completed_ = false;
};

}  // namespace wtb_planning
