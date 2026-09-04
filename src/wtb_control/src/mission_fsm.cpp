#include "wtb_control/mission_fsm.hpp"

#include <algorithm>
#include <sstream>

namespace wtb_control {

std::string toString(const MissionState state) {
  switch (state) {
    case MissionState::INIT:
      return "INIT";
    case MissionState::WAIT_READY:
      return "WAIT_READY";
    case MissionState::TOWER_CLIMB:
      return "TOWER_CLIMB";
    case MissionState::HUB_PROCESS:
      return "HUB_PROCESS";
    case MissionState::BLADE_INSPECTION:
      return "BLADE_INSPECTION";
    case MissionState::FINISHED:
      return "FINISHED";
    case MissionState::ERROR:
      return "ERROR";
  }
  return "UNKNOWN";
}

std::string toString(const HubState state) {
  switch (state) {
    case HubState::INACTIVE:
      return "INACTIVE";
    case HubState::WAIT_GEOMETRY:
      return "WAIT_GEOMETRY";
    case HubState::ALIGN_TARGET:
      return "ALIGN_TARGET";
    case HubState::HOLD_AND_REFINE:
      return "HOLD_AND_REFINE";
    case HubState::COMPLETE:
      return "COMPLETE";
    case HubState::FAILED:
      return "FAILED";
  }
  return "UNKNOWN";
}

std::string toString(const BladeState state) {
  switch (state) {
    case BladeState::INACTIVE:
      return "INACTIVE";
    case BladeState::WAIT_READY:
      return "WAIT_READY";
    case BladeState::BUILD_BBOX:
      return "BUILD_BBOX";
    case BladeState::EXECUTE_PATH:
      return "EXECUTE_PATH";
    case BladeState::RETURN:
      return "RETURN";
    case BladeState::COMPLETE:
      return "COMPLETE";
    case BladeState::FAILED:
      return "FAILED";
  }
  return "UNKNOWN";
}

std::string toString(const BladeSegment segment) {
  switch (segment) {
    case BladeSegment::NONE:
      return "NONE";
    case BladeSegment::APPROACH:
      return "APPROACH";
    case BladeSegment::YELLOW:
      return "YELLOW";
    case BladeSegment::YELLOW_TO_RED:
      return "YELLOW_TO_RED";
    case BladeSegment::RED:
      return "RED";
    case BladeSegment::RED_TO_PURPLE:
      return "RED_TO_PURPLE";
    case BladeSegment::PURPLE:
      return "PURPLE";
    case BladeSegment::PURPLE_TO_BLUE:
      return "PURPLE_TO_BLUE";
    case BladeSegment::BLUE:
      return "BLUE";
  }
  return "UNKNOWN";
}

std::string toString(const FaultReason reason) {
  switch (reason) {
    case FaultReason::NONE:
      return "NONE";
    case FaultReason::ODOM_TIMEOUT:
      return "ODOM_TIMEOUT";
    case FaultReason::CLOUD_TIMEOUT:
      return "CLOUD_TIMEOUT";
    case FaultReason::TOWER_FAILED:
      return "TOWER_FAILED";
    case FaultReason::HUB_FAILED:
      return "HUB_FAILED";
    case FaultReason::BLADE_FAILED:
      return "BLADE_FAILED";
    case FaultReason::CONTROL_FAILED:
      return "CONTROL_FAILED";
  }
  return "UNKNOWN";
}

MissionFsm::MissionFsm() { reset(3, ros::Time(0)); }

void MissionFsm::reset(const int inspection_blade_count,
                       const ros::Time& now) {
  mission_state_ = MissionState::INIT;
  hub_state_ = HubState::INACTIVE;
  blade_state_ = BladeState::INACTIVE;
  blade_segment_ = BladeSegment::NONE;
  fault_reason_ = FaultReason::NONE;
  fault_detail_.clear();
  inspection_blade_count_ = std::max(1, std::min(3, inspection_blade_count));
  current_blade_id_ = 1;
  compatibility_state_ = "INIT";
  compatibility_epoch_ = 1;
  mission_entered_ = now;
  compatibility_entered_ = now;
  last_transition_reason_ = "reset";
}

MissionUpdateResult MissionFsm::update(const MissionContext& context) {
  MissionUpdateResult result;
  const MissionSnapshot before = snapshot();

  const SafetyResult safety = evaluateSafety(context);
  if (!safety.safe) {
    result.consume_fault = true;
    setFault(safety.reason, safety.detail, context.now);
  } else {
    switch (mission_state_) {
      case MissionState::INIT:
        if (context.system_initialized) {
          transitMission(MissionState::WAIT_READY, context.now,
                         "system initialized");
        }
        break;

      case MissionState::WAIT_READY:
        if (context.startup_ready) {
          transitMission(MissionState::TOWER_CLIMB, context.now,
                         "startup inputs ready");
        }
        break;

      case MissionState::TOWER_CLIMB:
        if (context.tower_stop_confirmed) {
          transitMission(MissionState::HUB_PROCESS, context.now,
                         "tower stop latched");
        }
        break;

      case MissionState::HUB_PROCESS:
        updateHub(context, &result);
        if (hub_state_ == HubState::COMPLETE) {
          transitMission(MissionState::BLADE_INSPECTION, context.now,
                         "hub processing complete");
        } else if (hub_state_ == HubState::FAILED) {
          setFault(FaultReason::HUB_FAILED, "hub state machine failed",
                   context.now);
        }
        break;

      case MissionState::BLADE_INSPECTION:
        updateBlade(context, &result);
        if (blade_state_ == BladeState::COMPLETE) {
          transitMission(MissionState::FINISHED, context.now,
                         "all blades completed");
        } else if (blade_state_ == BladeState::FAILED) {
          setFault(FaultReason::BLADE_FAILED, "blade state machine failed",
                   context.now);
        }
        break;

      case MissionState::FINISHED:
      case MissionState::ERROR:
        break;
    }
  }

  const MissionSnapshot after = snapshot();
  result.hierarchy_changed =
      before.mission_state != after.mission_state ||
      before.hub_state != after.hub_state ||
      before.blade_state != after.blade_state ||
      before.blade_segment != after.blade_segment ||
      before.fault_reason != after.fault_reason ||
      before.current_blade_id != after.current_blade_id;
  result.compatibility_changed =
      before.compatibility_epoch != after.compatibility_epoch;
  if (result.hierarchy_changed && result.reason.empty()) {
    result.reason = last_transition_reason_;
  }
  return result;
}

MissionSnapshot MissionFsm::snapshot() const {
  MissionSnapshot value;
  value.mission_state = mission_state_;
  value.hub_state = hub_state_;
  value.blade_state = blade_state_;
  value.blade_segment = blade_segment_;
  value.fault_reason = fault_reason_;
  value.fault_detail = fault_detail_;
  value.compatibility_state = compatibility_state_;
  value.compatibility_epoch = compatibility_epoch_;
  value.current_blade_id = current_blade_id_;
  value.mission_entered = mission_entered_;
  value.compatibility_entered = compatibility_entered_;
  return value;
}

MissionFsm::SafetyResult MissionFsm::evaluateSafety(
    const MissionContext& context) const {
  SafetyResult result;
  if (mission_state_ == MissionState::BLADE_INSPECTION &&
      bladeAcceptsFault() && !context.pending_fault.empty()) {
    result.safe = false;
    result.reason = FaultReason::BLADE_FAILED;
    result.detail = context.pending_fault;
  }
  return result;
}

void MissionFsm::updateHub(const MissionContext& context,
                           MissionUpdateResult* result) {
  // HubRefine clears its final execution target as part of publishing its
  // terminal result.  That result is produced only after the manager accepts
  // the matching final-target acknowledgement, so it is the authoritative
  // completion signal rather than a condition on the now-cleared reference.
  if (context.hub_alignment_complete) {
    transitHub(HubState::COMPLETE, context.now,
               "hub refinement completed");
    return;
  }

  switch (hub_state_) {
    case HubState::WAIT_GEOMETRY:
      if (context.hub_reference_valid) {
        transitHub(HubState::ALIGN_TARGET, context.now,
                   "controller accepted hub target");
      }
      break;

    case HubState::ALIGN_TARGET:
      if (!context.hub_reference_valid &&
          context.hub_reference_epoch_settled) {
        transitHub(HubState::WAIT_GEOMETRY, context.now,
                   "hub reference invalid");
      } else if (context.hub_reached_current_target) {
        transitHub(HubState::HOLD_AND_REFINE, context.now,
                   "hub target reached");
      }
      break;

    case HubState::HOLD_AND_REFINE:
      if (!context.hub_reference_valid &&
          context.hub_reference_epoch_settled) {
        transitHub(HubState::WAIT_GEOMETRY, context.now,
                   "hub reference expired");
      } else if (context.hub_has_current_target &&
                 !context.hub_reached_current_target) {
        transitHub(HubState::ALIGN_TARGET, context.now, "new hub target");
      }
      break;

    case HubState::INACTIVE:
    case HubState::COMPLETE:
    case HubState::FAILED:
      break;
  }
  (void)result;
}

void MissionFsm::updateBlade(const MissionContext& context,
                             MissionUpdateResult* result) {
  if (blade_state_ == BladeState::WAIT_READY) {
    if (context.blade_inputs_ready) {
      transitBlade(BladeState::BUILD_BBOX, context.now,
                   "inspection inputs ready");
    }
    return;
  }

  // The production C++ BBox node publishes the completed geometry directly;
  // it does not emit the legacy stage_complete event. Once inspection inputs
  // are ready, release the approach authority so the planner/executor can
  // consume that geometry and produce the first completion event.
  if (blade_state_ == BladeState::BUILD_BBOX && context.blade_inputs_ready) {
    blade_segment_ = BladeSegment::APPROACH;
    transitBlade(BladeState::EXECUTE_PATH, context.now,
                 "blade bbox available");
    return;
  }

  if ((blade_state_ != BladeState::BUILD_BBOX &&
       blade_state_ != BladeState::EXECUTE_PATH &&
       blade_state_ != BladeState::RETURN) ||
      !context.have_stage_completion) {
    return;
  }

  result->consume_stage_completion = true;
  if (!validateStageCompletion(context, &result->event_detail)) {
    return;
  }
  result->stage_completion_accepted = true;

  if (blade_state_ == BladeState::BUILD_BBOX) {
    blade_segment_ = BladeSegment::APPROACH;
    transitBlade(BladeState::EXECUTE_PATH, context.now,
                 "blade bbox completed");
    return;
  }
  if (blade_state_ == BladeState::EXECUTE_PATH) {
    advanceBladePath(context.now, "validated stage completion");
    return;
  }
  if (current_blade_id_ < inspection_blade_count_) {
    ++current_blade_id_;
    transitBlade(BladeState::BUILD_BBOX, context.now,
                 "start next blade bbox");
  } else {
    transitBlade(BladeState::COMPLETE, context.now,
                 "all requested blades returned");
  }
}

bool MissionFsm::validateStageCompletion(const MissionContext& context,
                                         std::string* detail) const {
  const double age = (context.now - context.completion_stamp).toSec();
  if (static_cast<int>(context.completion_blade_id) != current_blade_id_ ||
      context.completion_state != compatibility_state_ ||
      context.completion_stamp < compatibility_entered_ || age < -0.1 ||
      age > context.completion_max_age) {
    std::ostringstream stream;
    stream << "blade=" << context.completion_blade_id
           << " state=" << context.completion_state << " age=" << age
           << " expected_blade=" << current_blade_id_
           << " expected_state=" << compatibility_state_;
    *detail = stream.str();
    return false;
  }
  detail->clear();
  return true;
}

void MissionFsm::advanceBladePath(const ros::Time& now,
                                  const std::string& reason) {
  switch (blade_segment_) {
    case BladeSegment::APPROACH:
      transitSegment(BladeSegment::YELLOW, now, reason);
      break;
    case BladeSegment::YELLOW:
      transitSegment(BladeSegment::YELLOW_TO_RED, now, reason);
      break;
    case BladeSegment::YELLOW_TO_RED:
      transitSegment(BladeSegment::RED, now, reason);
      break;
    case BladeSegment::RED:
      transitSegment(BladeSegment::RED_TO_PURPLE, now, reason);
      break;
    case BladeSegment::RED_TO_PURPLE:
      transitSegment(BladeSegment::PURPLE, now, reason);
      break;
    case BladeSegment::PURPLE:
      transitSegment(BladeSegment::PURPLE_TO_BLUE, now, reason);
      break;
    case BladeSegment::PURPLE_TO_BLUE:
      transitSegment(BladeSegment::BLUE, now, reason);
      break;
    case BladeSegment::BLUE:
      transitBlade(BladeState::RETURN, now, reason);
      break;
    case BladeSegment::NONE:
      break;
  }
}

void MissionFsm::transitMission(const MissionState next,
                                const ros::Time& now,
                                const std::string& reason) {
  if (next == mission_state_) {
    return;
  }
  mission_state_ = next;
  mission_entered_ = now;
  last_transition_reason_ = reason;

  if (next != MissionState::FINISHED && next != MissionState::ERROR) {
    hub_state_ = HubState::INACTIVE;
    blade_state_ = BladeState::INACTIVE;
    blade_segment_ = BladeSegment::NONE;
    if (next == MissionState::HUB_PROCESS) {
      hub_state_ = HubState::WAIT_GEOMETRY;
    } else if (next == MissionState::BLADE_INSPECTION) {
      blade_state_ = BladeState::WAIT_READY;
    }
  }
  synchronizeCompatibility(now);
}

void MissionFsm::transitHub(const HubState next, const ros::Time& now,
                            const std::string& reason) {
  if (next == hub_state_) {
    return;
  }
  hub_state_ = next;
  last_transition_reason_ = reason;
  synchronizeCompatibility(now);
}

void MissionFsm::transitBlade(const BladeState next, const ros::Time& now,
                              const std::string& reason) {
  if (next == blade_state_) {
    return;
  }
  blade_state_ = next;
  if (next != BladeState::EXECUTE_PATH) {
    blade_segment_ = BladeSegment::NONE;
  }
  last_transition_reason_ = reason;
  synchronizeCompatibility(now);
}

void MissionFsm::transitSegment(const BladeSegment next,
                                const ros::Time& now,
                                const std::string& reason) {
  if (next == blade_segment_) {
    return;
  }
  blade_segment_ = next;
  last_transition_reason_ = reason;
  synchronizeCompatibility(now);
}

void MissionFsm::setFault(const FaultReason reason,
                          const std::string& detail, const ros::Time& now) {
  fault_reason_ = reason;
  fault_detail_ = detail;
  if (mission_state_ == MissionState::HUB_PROCESS) {
    hub_state_ = HubState::FAILED;
  }
  if (mission_state_ == MissionState::BLADE_INSPECTION) {
    blade_state_ = BladeState::FAILED;
    blade_segment_ = BladeSegment::NONE;
  }
  transitMission(MissionState::ERROR, now, detail);
}

void MissionFsm::synchronizeCompatibility(const ros::Time& now) {
  const std::string next = compatibilityState();
  if (next == compatibility_state_) {
    return;
  }
  compatibility_state_ = next;
  compatibility_entered_ = now;
  ++compatibility_epoch_;
}

std::string MissionFsm::compatibilityState() const {
  switch (mission_state_) {
    case MissionState::INIT:
      return "INIT";
    case MissionState::WAIT_READY:
      return "WAIT_READY";
    case MissionState::TOWER_CLIMB:
      return "TOWER_CLIMB";
    case MissionState::HUB_PROCESS:
      switch (hub_state_) {
        case HubState::WAIT_GEOMETRY:
          return "HUB_ESTIMATION_HOLD";
        case HubState::ALIGN_TARGET:
          return "HUB_ALIGNMENT";
        case HubState::HOLD_AND_REFINE:
          return "HUB_DISTANCE_HOLD";
        case HubState::COMPLETE:
        case HubState::FAILED:
          return compatibility_state_;
        case HubState::INACTIVE:
          return "HUB_ESTIMATION_HOLD";
      }
      break;
    case MissionState::BLADE_INSPECTION:
      switch (blade_state_) {
        case BladeState::WAIT_READY:
          return "BLADE_WAIT_READY";
        case BladeState::BUILD_BBOX:
          return "BLADE_BBOX_BUILD";
        case BladeState::EXECUTE_PATH:
          switch (blade_segment_) {
            case BladeSegment::APPROACH:
            case BladeSegment::NONE:
              return "BLADE_APPROACH";
            case BladeSegment::YELLOW:
              return "BLADE_YELLOW";
            case BladeSegment::YELLOW_TO_RED:
              return "BLADE_YELLOW_TO_RED";
            case BladeSegment::RED:
              return "BLADE_RED";
            case BladeSegment::RED_TO_PURPLE:
              return "BLADE_RED_TO_PURPLE";
            case BladeSegment::PURPLE:
              return "BLADE_PURPLE";
            case BladeSegment::PURPLE_TO_BLUE:
              return "BLADE_PURPLE_TO_BLUE";
            case BladeSegment::BLUE:
              return "BLADE_BLUE";
          }
          break;
        case BladeState::RETURN:
          return "BLADE_RETURN";
        case BladeState::COMPLETE:
        case BladeState::FAILED:
          return compatibility_state_;
        case BladeState::INACTIVE:
          return "BLADE_WAIT_READY";
      }
      break;
    case MissionState::FINISHED:
      return "INSPECTION_FINISHED";
    case MissionState::ERROR:
      return "INSPECTION_ERROR";
  }
  return "INSPECTION_ERROR";
}

bool MissionFsm::bladeAcceptsFault() const {
  return blade_state_ == BladeState::BUILD_BBOX ||
         blade_state_ == BladeState::EXECUTE_PATH ||
         blade_state_ == BladeState::RETURN;
}

}  // namespace wtb_control
