#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace wtb_perception {

struct FrontGeometryInput {
  double stamp_s{0.0};
  std::vector<Eigen::Vector3d> points;
  bool has_sensor_position{false};
  Eigen::Vector3d sensor_position{Eigen::Vector3d::Zero()};
};

struct FrontGeometryObservation {
  double stamp_s{0.0};
  bool candidate{false};
  double confidence{0.0};
  Eigen::Vector3d hub{Eigen::Vector3d::Constant(
      std::numeric_limits<double>::quiet_NaN())};
  Eigen::Vector3d normal{Eigen::Vector3d::Constant(
      std::numeric_limits<double>::quiet_NaN())};
  std::string reason;
  double runtime_ms{0.0};
  std::uint32_t seed{7};
};

struct FrontGeometryConfig {
  double window_s{1.0};
  std::size_t vote_window{5};
  std::size_t vote_required{4};
  double hub_mad_limit_m{0.5};
  double front_confidence{0.55};
  double voxel_size_m{0.20};
  std::size_t max_points{12000};
  double cluster_radius_m{1.20};
  std::size_t min_cluster_points{12};
  double min_blade_length_m{3.0};
  double blade_angle_tolerance_deg{35.0};
  double stop_lead_m{1.0};
  bool use_proximity_gate{true};
  double confirmation_hold_s{10.0};
  std::uint32_t seed{7};
};

struct FrontGeometryStatus {
  bool latched{false};
  bool geometry_confirmed{false};
  double confirmed_stamp_s{std::numeric_limits<double>::quiet_NaN()};
  Eigen::Vector3d representative_hub{Eigen::Vector3d::Constant(
      std::numeric_limits<double>::quiet_NaN())};
  Eigen::Vector3d representative_normal{Eigen::Vector3d::Constant(
      std::numeric_limits<double>::quiet_NaN())};
  std::string reason{"awaiting observations"};
};

// 完整FrontGeometry业务能力：单帧点云几何估计和多帧确认保持在同一核心
// 类中，ROS消息转换、缓存和发布由front_geometry_node负责。
class FrontGeometryDetector {
 public:
  explicit FrontGeometryDetector(
      const FrontGeometryConfig& config = FrontGeometryConfig());

  FrontGeometryObservation observe(const FrontGeometryInput& input) const;
  bool update(const FrontGeometryObservation& observation, double vehicle_z);
  void reset(const std::string& reason = "reset");

  const FrontGeometryConfig& config() const;
  const FrontGeometryStatus& status() const;
  std::size_t historySize() const;

 private:
  FrontGeometryConfig config_;
  std::deque<FrontGeometryObservation> history_;
  FrontGeometryStatus status_;
};

}  // namespace wtb_perception
