#pragma once

#include <cstdint>
#include <string>

#include <ros/time.h>

namespace wtb_control {

enum class MissionState {
  INIT,
  WAIT_READY,
  TOWER_CLIMB,
  HUB_PROCESS,
  BLADE_INSPECTION,
  FINISHED,
  ERROR,
};

enum class HubState {
  INACTIVE,
  WAIT_GEOMETRY,
  ALIGN_TARGET,
  HOLD_AND_REFINE,
  COMPLETE,
  FAILED,
};

enum class BladeState {
  INACTIVE,
  WAIT_READY,
  BUILD_BBOX,
  EXECUTE_PATH,
  RETURN,
  COMPLETE,
  FAILED,
};

enum class BladeSegment {
  NONE,
  APPROACH,
  YELLOW,
  YELLOW_TO_RED,
  RED,
  RED_TO_PURPLE,
  PURPLE,
  PURPLE_TO_BLUE,
  BLUE,
};

enum class FaultReason {
  NONE,
  ODOM_TIMEOUT,
  CLOUD_TIMEOUT,
  TOWER_FAILED,
  HUB_FAILED,
  BLADE_FAILED,
  CONTROL_FAILED,
};

struct MissionContext {
  ros::Time now;
  bool system_initialized{false};
  bool startup_ready{false};
  bool tower_stop_confirmed{false};

  bool hub_reference_valid{false};
  bool hub_reference_epoch_settled{false};
  bool hub_alignment_complete{false};
  bool hub_has_current_target{false};
  bool hub_reached_current_target{false};

  bool blade_inputs_ready{false};
  bool have_stage_completion{false};
  std::uint32_t completion_blade_id{0};
  std::string completion_state;
  ros::Time completion_stamp;
  double completion_max_age{2.0};

  std::string pending_fault;
};

struct MissionSnapshot {
  MissionState mission_state{MissionState::INIT};
  HubState hub_state{HubState::INACTIVE};
  BladeState blade_state{BladeState::INACTIVE};
  BladeSegment blade_segment{BladeSegment::NONE};
  FaultReason fault_reason{FaultReason::NONE};
  std::string fault_detail;
  std::string compatibility_state;
  std::uint32_t compatibility_epoch{1};
  int current_blade_id{1};
  ros::Time mission_entered;
  ros::Time compatibility_entered;
};

struct MissionUpdateResult {
  bool hierarchy_changed{false};
  bool compatibility_changed{false};
  bool consume_stage_completion{false};
  bool stage_completion_accepted{false};
  bool consume_fault{false};
  std::string reason;
  std::string event_detail;
};

std::string toString(MissionState state);
std::string toString(HubState state);
std::string toString(BladeState state);
std::string toString(BladeSegment segment);
std::string toString(FaultReason reason);

class MissionFsm {
 public:
  MissionFsm();

  void reset(int inspection_blade_count, const ros::Time& now);
  MissionUpdateResult update(const MissionContext& context);
  MissionSnapshot snapshot() const;

 private:
  struct SafetyResult {
    bool safe{true};
    FaultReason reason{FaultReason::NONE};
    std::string detail;
  };

  SafetyResult evaluateSafety(const MissionContext& context) const;
  void updateHub(const MissionContext& context,
                 MissionUpdateResult* result);
  void updateBlade(const MissionContext& context,
                   MissionUpdateResult* result);
  bool validateStageCompletion(const MissionContext& context,
                               std::string* detail) const;
  void advanceBladePath(const ros::Time& now, const std::string& reason);

  void transitMission(MissionState next, const ros::Time& now,
                      const std::string& reason);
  void transitHub(HubState next, const ros::Time& now,
                  const std::string& reason);
  void transitBlade(BladeState next, const ros::Time& now,
                    const std::string& reason);
  void transitSegment(BladeSegment next, const ros::Time& now,
                      const std::string& reason);
  void setFault(FaultReason reason, const std::string& detail,
                const ros::Time& now);
  void synchronizeCompatibility(const ros::Time& now);
  std::string compatibilityState() const;
  bool bladeAcceptsFault() const;

  MissionState mission_state_{MissionState::INIT};
  HubState hub_state_{HubState::INACTIVE};
  BladeState blade_state_{BladeState::INACTIVE};
  BladeSegment blade_segment_{BladeSegment::NONE};
  FaultReason fault_reason_{FaultReason::NONE};
  std::string fault_detail_;
  std::string compatibility_state_{"INIT"};
  std::uint32_t compatibility_epoch_{1};
  int inspection_blade_count_{3};
  int current_blade_id_{1};
  ros::Time mission_entered_;
  ros::Time compatibility_entered_;
  std::string last_transition_reason_{"reset"};
};

}  // namespace wtb_control
