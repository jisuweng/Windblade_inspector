#pragma once

#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace wtb_planning {

using ExecutionTime = double;

struct ExecutionAuthority {
  std::uint64_t epoch = 0U;
  ExecutionTime state_entered_at = 0.0;
  std::string mission_state;
  std::string blade_state;
  std::string blade_segment;
  int current_blade_id = 0;
  std::string requested_path_id;
  bool valid = false;
  bool fault = false;
};

struct ExecutionPathPoint {
  std::string frame;
  std::string path_id;
  std::string face_id;
  std::int32_t point_index = 0;
  double progress_s = 0.0;
  Eigen::Vector3d flight_point = Eigen::Vector3d::Zero();
  Eigen::Vector3d observation_point = Eigen::Vector3d::Zero();
};

struct InspectionPathSnapshot {
  std::string frame;
  std::string path_id;
  std::string face_id;
  bool finalized = false;
  std::uint64_t authority_epoch = 0U;
  int blade_id = 0;
  std::uint64_t path_version = 0U;
  std::uint64_t snapshot_seq = 0U;
  bool geometry_realigned = false;
  // BBox/data time is diagnostic metadata, never a snapshot ordering key.
  ExecutionTime stamp = 0.0;
  std::vector<ExecutionPathPoint> points;
};

struct VehicleStateSnapshot {
  std::string frame;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  double yaw = 0.0;
  ExecutionTime stamp = 0.0;
  bool valid = false;
};

enum class AuthorityUpdateResult {
  ACCEPTED_RESET,
  UNCHANGED,
  REJECTED_STALE,
};

struct PathUpdateResult {
  bool accepted = false;
  std::string reason;
};

enum class CommandTargetKind { LOGICAL, LOOKAHEAD, BRIDGE };

enum class ExecutionState {
  HOLD,
  WAIT_PATH,
  ACTIVE,
  WAIT_FOR_EXTENSION,
  SEGMENT_COMPLETE,
  FAULT,
};

struct PointIdentity {
  std::string path_id;
  std::int32_t point_index = 0;
  std::string face_id;
  double progress_s = 0.0;
};

struct ActiveTarget {
  PointIdentity logical;
  Eigen::Vector3d command_flight_point = Eigen::Vector3d::Zero();
  Eigen::Vector3d command_observation_point = Eigen::Vector3d::Zero();
  CommandTargetKind command_kind = CommandTargetKind::LOGICAL;
  bool is_bridge = false;
};

struct ActivePointFeedback {
  PointIdentity logical;
  Eigen::Vector3d flight_point = Eigen::Vector3d::Zero();
  Eigen::Vector3d observation_point = Eigen::Vector3d::Zero();
};

struct ExecutedPointFeedback {
  PointIdentity logical;
  std::uint64_t authority_epoch = 0U;
  int blade_id = 0;
};

struct SegmentComplete {
  std::uint64_t authority_epoch = 0U;
  int blade_id = 0;
  std::string blade_segment;
  std::string path_id;
};

struct ExecutionFault {
  std::string reason;
};

struct ExecutionOutput {
  ExecutionState state = ExecutionState::HOLD;
  bool has_active_target = false;
  ActiveTarget active_target;
  bool has_active_feedback = false;
  ActivePointFeedback active_feedback;
  bool has_executed_feedback = false;
  ExecutedPointFeedback executed_feedback;
  bool has_segment_complete = false;
  SegmentComplete segment_complete;
  bool has_fault = false;
  ExecutionFault fault;
};

struct BladeExecutorConfig {
  double pass_through_radius = 0.20;
  double plane_cross_track_limit = 0.35;
  double position_tolerance = 0.30;
  double velocity_tolerance = 0.25;
  double yaw_tolerance = 0.17453292519943295;
  double point_hold_time = 1.0;
  bool continuous_pass_through = true;
  bool check_velocity = true;
  bool check_yaw = true;
  double inspection_command_lookahead = 1.0;
  double transition_command_lookahead = 0.6;
  double max_path_point_shift = 0.75;
  double max_target_jump = 2.0;
  double max_entry_reconnect_distance = 6.0;
  double bridge_step = 1.0;
};

class BladeExecutor {
 public:
  explicit BladeExecutor(
      const BladeExecutorConfig& config = BladeExecutorConfig());

  void reset();
  AuthorityUpdateResult updateAuthority(
      const ExecutionAuthority& authority);
  PathUpdateResult setPath(const InspectionPathSnapshot& path);
  void updateVehicle(const VehicleStateSnapshot& vehicle);
  ExecutionOutput step(ExecutionTime now);

  ExecutionState state() const;
  bool hasActiveLogicalPoint() const;
  bool hasActiveBridge() const;
  std::int32_t completedIndex(const std::string& path_id) const;

 private:
  bool sameAuthority(const ExecutionAuthority& authority) const;
  bool executionAuthorized() const;
  void clearAuthorityExecution();
  PathUpdateResult validatePath(const InspectionPathSnapshot& path) const;
  bool snapshotPayloadMatches(const InspectionPathSnapshot& path) const;
  bool activateNext();
  void clearArrival();
  bool hasReleasedSuccessor() const;
  const ExecutionPathPoint* successorOf(
      const ExecutionPathPoint& point) const;
  ActiveTarget makeActiveTarget() const;
  bool reachedActive(ExecutionTime now, const ActiveTarget& target);
  bool passThroughReached(const ExecutionPathPoint& logical,
                          const ActiveTarget& target) const;
  bool terminalReached(const Eigen::Vector3d& flight,
                       const Eigen::Vector3d& observation,
                       ExecutionTime now, bool bridge);
  void finishBridge();
  ExecutedPointFeedback finishLogical();
  void updatePostPointState(ExecutionOutput* output);
  void setFault(const std::string& reason);
  static PointIdentity identityOf(const ExecutionPathPoint& point);

  BladeExecutorConfig config_;
  bool have_authority_ = false;
  ExecutionAuthority authority_;
  bool have_path_ = false;
  InspectionPathSnapshot path_;
  bool have_vehicle_ = false;
  VehicleStateSnapshot vehicle_;
  ExecutionState state_ = ExecutionState::HOLD;
  std::map<std::string, std::int32_t> completed_indices_;
  std::map<std::int32_t, ExecutionPathPoint> completed_points_;
  std::map<std::int32_t, ExecutionPathPoint> released_points_;
  std::set<std::int32_t> realigned_unreleased_indices_;
  std::uint64_t accepted_snapshot_seq_ = 0U;
  bool have_active_logical_ = false;
  ExecutionPathPoint active_logical_;
  bool have_bridge_ = false;
  Eigen::Vector3d bridge_flight_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d bridge_observation_ = Eigen::Vector3d::Zero();
  std::uint64_t bridge_sequence_ = 0U;
  bool have_command_anchor_ = false;
  Eigen::Vector3d command_anchor_flight_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d command_anchor_observation_ = Eigen::Vector3d::Zero();
  bool have_logical_arrival_since_ = false;
  ExecutionTime logical_arrival_since_ = 0.0;
  bool have_bridge_arrival_since_ = false;
  ExecutionTime bridge_arrival_since_ = 0.0;
  bool segment_complete_emitted_ = false;
  bool fault_emitted_ = false;
  std::string fault_reason_;
};

}  // namespace wtb_planning
