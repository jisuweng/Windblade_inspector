#include "wtb_planning/blade_executor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace wtb_planning {
namespace {

constexpr double kEpsilon = 1.0e-9;

bool finiteVector(const Eigen::Vector3d& value) {
  return value.allFinite();
}

double wrapAngle(double angle) {
  constexpr double kPi = 3.14159265358979323846;
  while (angle > kPi) angle -= 2.0 * kPi;
  while (angle < -kPi) angle += 2.0 * kPi;
  return angle;
}

bool samePointIdentity(const ExecutionPathPoint& first,
                       const ExecutionPathPoint& second) {
  return first.path_id == second.path_id &&
         first.face_id == second.face_id &&
         first.point_index == second.point_index &&
         std::abs(first.progress_s - second.progress_s) <= kEpsilon;
}

bool samePointGeometry(const ExecutionPathPoint& first,
                       const ExecutionPathPoint& second) {
  return (first.flight_point - second.flight_point).norm() <= kEpsilon &&
         (first.observation_point - second.observation_point).norm() <=
             kEpsilon;
}

std::string expectedFace(const std::string& path_id) {
  if (path_id == "yellow" || path_id == "red" ||
      path_id == "purple" || path_id == "blue") {
    return path_id;
  }
  if (path_id == "approach_blade" ||
      path_id == "transition_yellow_to_red" ||
      path_id == "transition_red_to_purple" ||
      path_id == "transition_purple_to_blue" ||
      path_id == "return_to_hub_front") {
    return "transition";
  }
  return std::string();
}

}  // namespace

BladeExecutor::BladeExecutor(const BladeExecutorConfig& config)
    : config_(config) {}

void BladeExecutor::reset() {
  have_authority_ = false;
  authority_ = ExecutionAuthority();
  have_vehicle_ = false;
  vehicle_ = VehicleStateSnapshot();
  clearAuthorityExecution();
  state_ = ExecutionState::HOLD;
}

bool BladeExecutor::sameAuthority(
    const ExecutionAuthority& authority) const {
  return authority.epoch == authority_.epoch &&
         authority.mission_state == authority_.mission_state &&
         authority.blade_state == authority_.blade_state &&
         authority.blade_segment == authority_.blade_segment &&
         authority.current_blade_id == authority_.current_blade_id &&
         authority.requested_path_id == authority_.requested_path_id &&
         authority.valid == authority_.valid &&
         authority.fault == authority_.fault;
}

bool BladeExecutor::executionAuthorized() const {
  return have_authority_ && authority_.valid && !authority_.fault &&
         authority_.mission_state == "BLADE_INSPECTION" &&
         !authority_.requested_path_id.empty();
}

void BladeExecutor::clearArrival() {
  have_logical_arrival_since_ = false;
  logical_arrival_since_ = 0.0;
  have_bridge_arrival_since_ = false;
  bridge_arrival_since_ = 0.0;
}

void BladeExecutor::clearAuthorityExecution() {
  have_path_ = false;
  path_ = InspectionPathSnapshot();
  completed_indices_.clear();
  completed_points_.clear();
  released_points_.clear();
  realigned_unreleased_indices_.clear();
  accepted_snapshot_seq_ = 0U;
  have_active_logical_ = false;
  active_logical_ = ExecutionPathPoint();
  have_bridge_ = false;
  bridge_sequence_ = 0U;
  have_command_anchor_ = false;
  clearArrival();
  segment_complete_emitted_ = false;
  fault_emitted_ = false;
  fault_reason_.clear();
}

AuthorityUpdateResult BladeExecutor::updateAuthority(
    const ExecutionAuthority& authority) {
  if (have_authority_ &&
      (authority.epoch < authority_.epoch ||
       authority.state_entered_at < authority_.state_entered_at)) {
    return AuthorityUpdateResult::REJECTED_STALE;
  }
  if (have_authority_ && sameAuthority(authority)) {
    authority_.state_entered_at = std::max(
        authority_.state_entered_at, authority.state_entered_at);
    return AuthorityUpdateResult::UNCHANGED;
  }

  clearAuthorityExecution();
  authority_ = authority;
  have_authority_ = true;
  state_ = executionAuthorized() ? ExecutionState::WAIT_PATH
                                 : ExecutionState::HOLD;
  return AuthorityUpdateResult::ACCEPTED_RESET;
}

PathUpdateResult BladeExecutor::validatePath(
    const InspectionPathSnapshot& path) const {
  PathUpdateResult result;
  if (!executionAuthorized()) {
    result.reason = "execution authority is not active";
    return result;
  }
  if (path.path_id != authority_.requested_path_id) {
    result.reason = "path does not match requested authority path";
    return result;
  }
  if (path.authority_epoch != authority_.epoch ||
      path.blade_id != authority_.current_blade_id) {
    result.reason = "path snapshot authority does not match execution authority";
    return result;
  }
  if (path.path_version == 0U || path.snapshot_seq == 0U ||
      path.path_version != path.snapshot_seq) {
    result.reason = "path snapshot sequence is invalid";
    return result;
  }
  if (path.frame.empty() || path.path_id.empty() || path.face_id.empty()) {
    result.reason = "path metadata is incomplete";
    return result;
  }
  const std::string expected_face = expectedFace(path.path_id);
  if (expected_face.empty() || path.face_id != expected_face) {
    result.reason = "path id and face metadata are inconsistent";
    return result;
  }
  if (accepted_snapshot_seq_ != 0U) {
    if (path.snapshot_seq < accepted_snapshot_seq_) {
      result.reason = "path snapshot sequence is stale";
      return result;
    }
    if (path.snapshot_seq == accepted_snapshot_seq_) {
      if (!snapshotPayloadMatches(path)) {
        result.reason = "path snapshot sequence payload changed";
        return result;
      }
      result.accepted = true;
      result.reason = "duplicate snapshot";
      return result;
    }
  }

  std::set<std::int32_t> indices;
  std::int32_t previous = std::numeric_limits<std::int32_t>::min();
  for (const ExecutionPathPoint& point : path.points) {
    if (point.frame != path.frame || point.path_id != path.path_id ||
        point.face_id != path.face_id) {
      result.reason = "point metadata does not match path";
      return result;
    }
    if (!std::isfinite(point.progress_s) ||
        !finiteVector(point.flight_point) ||
        !finiteVector(point.observation_point)) {
      result.reason = "path contains non-finite geometry";
      return result;
    }
    if (!indices.insert(point.point_index).second ||
        point.point_index <= previous) {
      result.reason = "point indices must be unique and strictly increasing";
      return result;
    }
    previous = point.point_index;
  }

  for (const auto& completed : completed_points_) {
    const auto found = std::find_if(
        path.points.begin(), path.points.end(),
        [&completed](const ExecutionPathPoint& point) {
          return point.point_index == completed.first;
        });
    if (found == path.points.end()) {
      result.reason = "completed prefix was removed";
      return result;
    }
    if (!samePointIdentity(completed.second, *found)) {
      result.reason = "completed point identity changed";
      return result;
    }
    if (!samePointGeometry(completed.second, *found)) {
      result.reason = "completed point geometry changed";
      return result;
    }
  }
  if (have_active_logical_) {
    const auto found = std::find_if(
        path.points.begin(), path.points.end(),
        [this](const ExecutionPathPoint& point) {
          return point.point_index == active_logical_.point_index;
        });
    if (found == path.points.end() ||
        !samePointIdentity(active_logical_, *found) ||
        !samePointGeometry(active_logical_, *found)) {
      result.reason = "active point was rewritten";
      return result;
    }
  }
  for (const auto& released : released_points_) {
    if (completed_points_.count(released.first) != 0U ||
        (have_active_logical_ &&
         released.first == active_logical_.point_index)) {
      continue;
    }
    const auto found = std::find_if(
        path.points.begin(), path.points.end(),
        [&released](const ExecutionPathPoint& point) {
          return point.point_index == released.first;
        });
    if (found == path.points.end() ||
        !samePointIdentity(released.second, *found) ||
        !samePointGeometry(released.second, *found)) {
      result.reason = "released rolling point was rewritten";
      return result;
    }
  }
  result.accepted = true;
  return result;
}

bool BladeExecutor::snapshotPayloadMatches(
    const InspectionPathSnapshot& path) const {
  if (!have_path_ || path.frame != path_.frame || path.path_id != path_.path_id ||
      path.face_id != path_.face_id || path.finalized != path_.finalized ||
      path.authority_epoch != path_.authority_epoch ||
      path.blade_id != path_.blade_id || path.path_version != path_.path_version ||
      path.snapshot_seq != path_.snapshot_seq ||
      path.geometry_realigned != path_.geometry_realigned ||
      path.points.size() != path_.points.size()) {
    return false;
  }
  for (std::size_t index = 0U; index < path.points.size(); ++index) {
    if (!samePointIdentity(path.points[index], path_.points[index]) ||
        !samePointGeometry(path.points[index], path_.points[index])) {
      return false;
    }
  }
  return true;
}

PathUpdateResult BladeExecutor::setPath(
    const InspectionPathSnapshot& path) {
  PathUpdateResult result = validatePath(path);
  if (!result.accepted) return result;
  if (accepted_snapshot_seq_ == path.snapshot_seq) return result;

  std::set<std::int32_t> newly_released;
  for (const ExecutionPathPoint& point : path.points) {
    if (released_points_.count(point.point_index) == 0U) {
      newly_released.insert(point.point_index);
    }
  }
  if (path.geometry_realigned) {
    realigned_unreleased_indices_.insert(newly_released.begin(),
                                         newly_released.end());
  }
  for (const ExecutionPathPoint& point : path.points) {
    released_points_.emplace(point.point_index, point);
  }
  path_ = path;
  have_path_ = true;
  accepted_snapshot_seq_ = path.snapshot_seq;

  if (state_ == ExecutionState::WAIT_PATH ||
      state_ == ExecutionState::WAIT_FOR_EXTENSION) {
    state_ = ExecutionState::ACTIVE;
  }
  result.reason = "accepted";
  return result;
}

void BladeExecutor::updateVehicle(const VehicleStateSnapshot& vehicle) {
  vehicle_ = vehicle;
  have_vehicle_ = true;
}

const ExecutionPathPoint* BladeExecutor::successorOf(
    const ExecutionPathPoint& point) const {
  for (const ExecutionPathPoint& candidate : path_.points) {
    if (candidate.point_index > point.point_index) return &candidate;
  }
  return nullptr;
}

bool BladeExecutor::hasReleasedSuccessor() const {
  return have_active_logical_ && successorOf(active_logical_) != nullptr;
}

void BladeExecutor::setFault(const std::string& reason) {
  state_ = ExecutionState::FAULT;
  fault_reason_ = reason;
  fault_emitted_ = false;
  clearArrival();
}

bool BladeExecutor::activateNext() {
  if (!have_path_) return false;
  const std::int32_t completed = completedIndex(path_.path_id);
  const auto found = std::find_if(
      path_.points.begin(), path_.points.end(),
      [completed](const ExecutionPathPoint& point) {
        return point.point_index > completed;
      });
  if (found == path_.points.end()) return false;

  active_logical_ = *found;
  have_active_logical_ = true;
  have_bridge_ = false;
  clearArrival();

  if (!have_command_anchor_ && have_vehicle_ && vehicle_.valid &&
      vehicle_.frame == path_.frame) {
    command_anchor_flight_ = vehicle_.position;
    command_anchor_observation_ = active_logical_.observation_point;
    have_command_anchor_ = true;
  }

  if (have_command_anchor_) {
    const Eigen::Vector3d delta =
        active_logical_.flight_point - command_anchor_flight_;
    const double jump = delta.norm();
    if (jump > config_.max_target_jump) {
      const bool entry_point = active_logical_.point_index <= 1;
      const bool explicit_realignment_splice =
          realigned_unreleased_indices_.count(active_logical_.point_index) != 0U;
      if ((!entry_point && !explicit_realignment_splice) ||
          (entry_point && jump > config_.max_entry_reconnect_distance)) {
        setFault("next logical target jump is not reconnectable");
        return true;
      }
      const double distance = std::min(config_.bridge_step, jump);
      const double ratio = distance / jump;
      bridge_flight_ = command_anchor_flight_ + ratio * delta;
      bridge_observation_ = command_anchor_observation_ + ratio *
          (active_logical_.observation_point - command_anchor_observation_);
      have_bridge_ = true;
      ++bridge_sequence_;
    }
  }
  state_ = ExecutionState::ACTIVE;
  return true;
}

PointIdentity BladeExecutor::identityOf(const ExecutionPathPoint& point) {
  PointIdentity identity;
  identity.path_id = point.path_id;
  identity.point_index = point.point_index;
  identity.face_id = point.face_id;
  identity.progress_s = point.progress_s;
  return identity;
}

ActiveTarget BladeExecutor::makeActiveTarget() const {
  ActiveTarget target;
  target.logical = identityOf(active_logical_);
  if (have_bridge_) {
    target.command_flight_point = bridge_flight_;
    target.command_observation_point = bridge_observation_;
    target.command_kind = CommandTargetKind::BRIDGE;
    target.is_bridge = true;
    return target;
  }

  target.command_flight_point = active_logical_.flight_point;
  target.command_observation_point = active_logical_.observation_point;
  const double lookahead = path_.face_id == "transition"
                               ? config_.transition_command_lookahead
                               : config_.inspection_command_lookahead;
  if (lookahead <= kEpsilon) return target;

  double remaining = lookahead;
  Eigen::Vector3d previous_flight = active_logical_.flight_point;
  Eigen::Vector3d previous_observation = active_logical_.observation_point;
  for (const ExecutionPathPoint& candidate : path_.points) {
    if (candidate.point_index <= active_logical_.point_index) continue;
    const Eigen::Vector3d segment = candidate.flight_point - previous_flight;
    const double length = segment.norm();
    if (length <= kEpsilon) {
      previous_flight = candidate.flight_point;
      previous_observation = candidate.observation_point;
      continue;
    }
    if (remaining <= length) {
      const double ratio = remaining / length;
      target.command_flight_point = previous_flight + ratio * segment;
      target.command_observation_point = previous_observation + ratio *
          (candidate.observation_point - previous_observation);
      target.command_kind = CommandTargetKind::LOOKAHEAD;
      return target;
    }
    remaining -= length;
    previous_flight = candidate.flight_point;
    previous_observation = candidate.observation_point;
  }
  if ((previous_flight - active_logical_.flight_point).norm() > kEpsilon) {
    target.command_flight_point = previous_flight;
    target.command_observation_point = previous_observation;
    target.command_kind = CommandTargetKind::LOOKAHEAD;
  }
  return target;
}

bool BladeExecutor::passThroughReached(
    const ExecutionPathPoint& logical, const ActiveTarget& target) const {
  const double distance = (logical.flight_point - vehicle_.position).norm();
  bool reached = distance <= config_.pass_through_radius;
  const ExecutionPathPoint* successor = successorOf(logical);
  if (!reached && successor != nullptr) {
    const Eigen::Vector3d segment = successor->flight_point -
                                    logical.flight_point;
    const double length = segment.norm();
    if (length > kEpsilon) {
      const Eigen::Vector3d tangent = segment / length;
      const Eigen::Vector3d offset = vehicle_.position - logical.flight_point;
      const double along = offset.dot(tangent);
      const double cross_track = (offset - along * tangent).norm();
      const double cross_limit = std::max(
          config_.plane_cross_track_limit,
          2.0 * config_.pass_through_radius);
      reached = along >= 0.0 && cross_track <= cross_limit;
    }
  }
  if (reached && config_.check_yaw) {
    const Eigen::Vector3d look =
        target.command_observation_point - vehicle_.position;
    if (look.head<2>().norm() > kEpsilon) {
      const double desired_yaw = std::atan2(look.y(), look.x());
      reached = std::abs(wrapAngle(desired_yaw - vehicle_.yaw)) <=
                config_.yaw_tolerance;
    }
  }
  return reached;
}

bool BladeExecutor::terminalReached(
    const Eigen::Vector3d& flight, const Eigen::Vector3d& observation,
    ExecutionTime now, bool bridge) {
  bool inside = (flight - vehicle_.position).norm() <=
                config_.position_tolerance;
  if (config_.check_velocity) {
    inside = inside && vehicle_.velocity.norm() <= config_.velocity_tolerance;
  }
  if (inside && config_.check_yaw) {
    const Eigen::Vector3d look = observation - vehicle_.position;
    if (look.head<2>().norm() > kEpsilon) {
      const double desired_yaw = std::atan2(look.y(), look.x());
      inside = std::abs(wrapAngle(desired_yaw - vehicle_.yaw)) <=
               config_.yaw_tolerance;
    }
  }
  bool& have_since = bridge ? have_bridge_arrival_since_
                            : have_logical_arrival_since_;
  ExecutionTime& since = bridge ? bridge_arrival_since_
                                : logical_arrival_since_;
  if (!inside) {
    have_since = false;
    return false;
  }
  if (!have_since) {
    have_since = true;
    since = now;
  }
  return now - since + kEpsilon >= config_.point_hold_time;
}

bool BladeExecutor::reachedActive(ExecutionTime now,
                                  const ActiveTarget& target) {
  if (!have_vehicle_ || !vehicle_.valid || vehicle_.frame != path_.frame ||
      !finiteVector(vehicle_.position) || !finiteVector(vehicle_.velocity) ||
      !std::isfinite(vehicle_.yaw) || !std::isfinite(vehicle_.stamp)) {
    clearArrival();
    return false;
  }
  if (have_bridge_) {
    return terminalReached(bridge_flight_, bridge_observation_, now, true);
  }
  if (config_.continuous_pass_through && hasReleasedSuccessor()) {
    have_logical_arrival_since_ = false;
    return passThroughReached(active_logical_, target);
  }
  return terminalReached(active_logical_.flight_point,
                         target.command_observation_point, now, false);
}

void BladeExecutor::finishBridge() {
  command_anchor_flight_ = bridge_flight_;
  command_anchor_observation_ = bridge_observation_;
  have_command_anchor_ = true;
  have_bridge_ = false;
  have_bridge_arrival_since_ = false;
  have_logical_arrival_since_ = false;

  const double jump =
      (active_logical_.flight_point - command_anchor_flight_).norm();
  if (jump > config_.max_target_jump) {
    const double distance = std::min(config_.bridge_step, jump);
    const double ratio = distance / jump;
    bridge_flight_ = command_anchor_flight_ + ratio *
        (active_logical_.flight_point - command_anchor_flight_);
    bridge_observation_ = command_anchor_observation_ + ratio *
        (active_logical_.observation_point - command_anchor_observation_);
    have_bridge_ = true;
    ++bridge_sequence_;
  }
}

ExecutedPointFeedback BladeExecutor::finishLogical() {
  ExecutedPointFeedback feedback;
  feedback.logical = identityOf(active_logical_);
  feedback.authority_epoch = authority_.epoch;
  feedback.blade_id = authority_.current_blade_id;
  completed_indices_[active_logical_.path_id] = std::max(
      completedIndex(active_logical_.path_id), active_logical_.point_index);
  completed_points_[active_logical_.point_index] = active_logical_;
  command_anchor_flight_ = active_logical_.flight_point;
  command_anchor_observation_ = active_logical_.observation_point;
  have_command_anchor_ = true;
  have_active_logical_ = false;
  have_bridge_ = false;
  clearArrival();
  return feedback;
}

void BladeExecutor::updatePostPointState(ExecutionOutput* output) {
  if (activateNext()) return;
  if (state_ == ExecutionState::FAULT) return;
  if (!path_.finalized) {
    state_ = ExecutionState::WAIT_FOR_EXTENSION;
    return;
  }
  state_ = ExecutionState::SEGMENT_COMPLETE;
  if (!segment_complete_emitted_) {
    output->has_segment_complete = true;
    output->segment_complete.authority_epoch = authority_.epoch;
    output->segment_complete.blade_id = authority_.current_blade_id;
    output->segment_complete.blade_segment = authority_.blade_segment;
    output->segment_complete.path_id = path_.path_id;
    segment_complete_emitted_ = true;
  }
}

ExecutionOutput BladeExecutor::step(ExecutionTime now) {
  ExecutionOutput output;
  output.state = state_;
  if (!executionAuthorized()) {
    state_ = ExecutionState::HOLD;
    output.state = state_;
    return output;
  }
  if (state_ == ExecutionState::FAULT) {
    output.state = state_;
    if (!fault_emitted_) {
      output.has_fault = true;
      output.fault.reason = fault_reason_;
      fault_emitted_ = true;
    }
    return output;
  }
  if (state_ == ExecutionState::SEGMENT_COMPLETE) {
    output.state = state_;
    return output;
  }
  if (!have_path_) {
    state_ = ExecutionState::WAIT_PATH;
    output.state = state_;
    return output;
  }
  if (!have_active_logical_) {
    if (!activateNext()) {
      updatePostPointState(&output);
      output.state = state_;
      return output;
    }
  }
  if (state_ == ExecutionState::FAULT) {
    output.state = state_;
    if (!fault_emitted_) {
      output.has_fault = true;
      output.fault.reason = fault_reason_;
      fault_emitted_ = true;
    }
    return output;
  }

  ActiveTarget target = makeActiveTarget();
  if (reachedActive(now, target)) {
    if (have_bridge_) {
      finishBridge();
    } else {
      output.has_executed_feedback = true;
      output.executed_feedback = finishLogical();
      updatePostPointState(&output);
    }
  }

  if (have_active_logical_ && state_ == ExecutionState::ACTIVE) {
    output.has_active_target = true;
    output.active_target = makeActiveTarget();
    output.has_active_feedback = true;
    output.active_feedback.logical = identityOf(active_logical_);
    output.active_feedback.flight_point = active_logical_.flight_point;
    output.active_feedback.observation_point =
        active_logical_.observation_point;
  }
  output.state = state_;
  return output;
}

ExecutionState BladeExecutor::state() const { return state_; }

bool BladeExecutor::hasActiveLogicalPoint() const {
  return have_active_logical_;
}

bool BladeExecutor::hasActiveBridge() const { return have_bridge_; }

std::int32_t BladeExecutor::completedIndex(
    const std::string& path_id) const {
  const auto found = completed_indices_.find(path_id);
  return found == completed_indices_.end() ? -1 : found->second;
}

}  // namespace wtb_planning
