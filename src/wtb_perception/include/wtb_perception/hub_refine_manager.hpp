#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "wtb_perception/fermat_refiner.hpp"
#include "wtb_perception/hub_refine_fsm.hpp"

namespace wtb_perception {

enum class HubRefineTaskStatus { IDLE, RUNNING, SUCCEEDED, FAILED };

struct HubRefineManagerConfig {
  FermatRefinementConfig refinement;
  FermatFsmConfig fsm;
  double target_distance_m{15.0};
  double max_target_step_ratio{1.0};
  double odometry_timeout_s{1.0};
};

struct HubRefineTarget {
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d hub{Eigen::Vector3d::Zero()};
  std::uint32_t sequence{0};
  double stamp_s{0.0};
  bool final_target{false};
};

struct HubRefineManagerUpdate {
  bool phase_changed{false};
  std::string phase_reason;
  bool publish_geometry{false};
  FermatRefinementResult geometry;
  bool publish_converged{false};
  bool target_activated{false};
  bool target_cleared{false};
  bool alignment_complete{false};
  bool failed{false};
  std::string failure_detail;
};

class HubRefineManager {
 public:
  explicit HubRefineManager(const HubRefineManagerConfig& config);

  void setOccupancy(std::vector<Eigen::Vector3d> points, std::uint64_t revision,
                    double stamp_s);
  void setBladeHints(std::vector<Eigen::Vector3d> points, std::vector<int> labels);
  void setCoarseNormal(const Eigen::Vector3d& normal);
  void setCoarsePlane(const Eigen::Vector3d& plane);
  void setOdometry(const Eigen::Vector3d& position, bool frame_valid,
                   double received_s);
  void setClimbStopped(bool stopped);
  void setCoarseReady(bool ready);
  void acknowledgeTarget(std::uint32_t sequence, double stamp_s);
  HubRefineManagerUpdate update(double now_s, double target_stamp_s);

  HubRefineTaskStatus status() const;
  FermatFsmSnapshot snapshot() const;
  const HubRefineTarget* activeTarget() const;
  const FermatRefinementConfig& refinementConfig() const;

 private:
  bool odometryValid(double now_s) const;
  bool coarseInputsReady(double now_s) const;
  FermatFsmContext context(double now_s) const;
  void resetSession();
  void applyFsmUpdate(const FermatFsmUpdate& fsm_update, double now_s,
                      HubRefineManagerUpdate* output);
  void runSearch(double now_s, double target_stamp_s,
                 HubRefineManagerUpdate* output);
  void activateTarget(const FermatRefinementResult& result, bool final_target,
                      double stamp_s, HubRefineManagerUpdate* output);

  HubRefineManagerConfig config_;
  FermatRefiner refiner_;
  HubRefineFsm fsm_;
  std::vector<Eigen::Vector3d> occupied_points_, blade_hint_points_;
  std::vector<int> blade_hint_labels_;
  std::uint64_t map_revision_{0};
  double map_stamp_s_{0.0};
  Eigen::Vector3d rotor_normal_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d rotor_plane_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d locked_normal_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d hub_reference_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d search_origin_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d odometry_position_{Eigen::Vector3d::Zero()};
  double odometry_received_s_{0.0};
  bool have_rotor_normal_{false}, have_rotor_plane_{false}, have_locked_normal_{false};
  bool have_hub_reference_{false}, have_search_origin_{false}, have_odometry_{false};
  bool odometry_frame_valid_{false}, climb_stop_latched_{false}, coarse_ready_{false};
  FermatRefinementResult previous_result_;
  bool have_previous_result_{false};
  HubRefineTarget active_target_;
  bool active_target_valid_{false}, pending_target_ack_{false};
  std::uint32_t target_sequence_{0};
};

}  // namespace wtb_perception
