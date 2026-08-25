#pragma once

#include <cstddef>
#include <deque>
#include <limits>
#include <string>

#include <Eigen/Core>

namespace wtb_perception {

struct FrontGeometryObservation {
  double stamp_s{0.0};
  bool candidate{false};
  double confidence{0.0};
  Eigen::Vector3d hub{Eigen::Vector3d::Constant(
      std::numeric_limits<double>::quiet_NaN())};
  Eigen::Vector3d normal{Eigen::Vector3d::Constant(
      std::numeric_limits<double>::quiet_NaN())};
  std::string reason;
};

struct FrontGeometryConfig {
  std::size_t vote_window{5};
  std::size_t vote_required{4};
  double hub_mad_limit_m{0.5};
  double stop_lead_m{1.0};
  bool use_proximity_gate{true};
  double confirmation_hold_s{10.0};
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

// 单一FrontGeometry能力类。当前先迁移已有的多帧确认策略；后续点云
// 平面/三射线估计继续进入同一核心库，不再为每个数学步骤建立包或节点。
class FrontGeometryDetector {
 public:
  explicit FrontGeometryDetector(
      const FrontGeometryConfig& config = FrontGeometryConfig());

  void reset(const std::string& reason = "reset");
  bool update(const FrontGeometryObservation& observation, double vehicle_z);

  const FrontGeometryStatus& status() const;
  std::size_t historySize() const;

 private:
  FrontGeometryConfig config_;
  std::deque<FrontGeometryObservation> history_;
  FrontGeometryStatus status_;
};

}  // namespace wtb_perception
