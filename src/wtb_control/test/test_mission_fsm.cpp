#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "wtb_control/mission_fsm.hpp"
#include "wtb_control/safety_requirements.hpp"

namespace wc = wtb_control;

namespace {

ros::Time timeAt(const double seconds) {
  ros::Time value;
  value.fromSec(seconds);
  return value;
}

void reachTower(wc::MissionFsm* fsm, double* seconds) {
  wc::MissionContext context;
  context.now = timeAt((*seconds += 0.1));
  context.system_initialized = true;
  fsm->update(context);
  context = wc::MissionContext();
  context.now = timeAt((*seconds += 0.1));
  context.startup_ready = true;
  fsm->update(context);
}

void reachHubHold(wc::MissionFsm* fsm, double* seconds) {
  reachTower(fsm, seconds);

  wc::MissionContext context;
  context.now = timeAt((*seconds += 0.1));
  context.tower_stop_confirmed = true;
  fsm->update(context);

  context = wc::MissionContext();
  context.now = timeAt((*seconds += 0.1));
  context.hub_reference_valid = true;
  fsm->update(context);

  context = wc::MissionContext();
  context.now = timeAt((*seconds += 0.1));
  context.hub_reference_valid = true;
  context.hub_reached_current_target = true;
  fsm->update(context);
}

void reachBladeWait(wc::MissionFsm* fsm, double* seconds) {
  reachHubHold(fsm, seconds);

  wc::MissionContext context;
  context.now = timeAt((*seconds += 0.1));
  context.hub_alignment_complete = true;
  fsm->update(context);
}

wc::MissionUpdateResult completeCurrentStage(wc::MissionFsm* fsm,
                                             double* seconds) {
  const wc::MissionSnapshot state = fsm->snapshot();
  wc::MissionContext context;
  context.now = timeAt((*seconds += 0.1));
  context.have_stage_completion = true;
  context.completion_blade_id = state.current_blade_id;
  context.completion_state = state.compatibility_state;
  context.completion_stamp = context.now;
  return fsm->update(context);
}

void completeBladePath(wc::MissionFsm* fsm, double* seconds) {
  completeCurrentStage(fsm, seconds);  // BUILD_BBOX -> APPROACH
  for (int index = 0; index < 8; ++index) {
    completeCurrentStage(fsm, seconds);
  }
}

}  // namespace

TEST(MissionFsm, UsesExplicitStartupStates) {
  wc::MissionFsm fsm;
  double seconds = 10.0;
  fsm.reset(3, timeAt(seconds));
  EXPECT_EQ(fsm.snapshot().mission_state, wc::MissionState::INIT);
  EXPECT_EQ(fsm.snapshot().compatibility_state, "INIT");

  wc::MissionContext context;
  context.now = timeAt((seconds += 0.1));
  context.system_initialized = true;
  fsm.update(context);
  EXPECT_EQ(fsm.snapshot().mission_state, wc::MissionState::WAIT_READY);
  EXPECT_EQ(fsm.snapshot().compatibility_state, "WAIT_READY");

  context = wc::MissionContext();
  context.now = timeAt((seconds += 0.1));
  context.startup_ready = true;
  fsm.update(context);
  EXPECT_EQ(fsm.snapshot().mission_state, wc::MissionState::TOWER_CLIMB);
  EXPECT_EQ(fsm.snapshot().compatibility_state, "TOWER_CLIMB");
  EXPECT_EQ(fsm.snapshot().compatibility_epoch, 3u);
}

TEST(MissionFsm, MapsHubSubstatesToLegacyContract) {
  wc::MissionFsm fsm;
  double seconds = 20.0;
  fsm.reset(3, timeAt(seconds));
  reachTower(&fsm, &seconds);

  wc::MissionContext context;
  context.now = timeAt((seconds += 0.1));
  context.tower_stop_confirmed = true;
  fsm.update(context);
  EXPECT_EQ(fsm.snapshot().mission_state, wc::MissionState::HUB_PROCESS);
  EXPECT_EQ(fsm.snapshot().hub_state, wc::HubState::WAIT_GEOMETRY);
  EXPECT_EQ(fsm.snapshot().compatibility_state, "HUB_ESTIMATION_HOLD");

  context = wc::MissionContext();
  context.now = timeAt((seconds += 0.1));
  context.hub_reference_valid = true;
  fsm.update(context);
  EXPECT_EQ(fsm.snapshot().hub_state, wc::HubState::ALIGN_TARGET);
  EXPECT_EQ(fsm.snapshot().compatibility_state, "HUB_ALIGNMENT");

  context = wc::MissionContext();
  context.now = timeAt((seconds += 0.1));
  context.hub_reference_valid = true;
  context.hub_reached_current_target = true;
  fsm.update(context);
  EXPECT_EQ(fsm.snapshot().hub_state, wc::HubState::HOLD_AND_REFINE);
  EXPECT_EQ(fsm.snapshot().compatibility_state, "HUB_DISTANCE_HOLD");

  context = wc::MissionContext();
  context.now = timeAt((seconds += 0.1));
  context.hub_reference_valid = true;
  context.hub_has_current_target = true;
  fsm.update(context);
  EXPECT_EQ(fsm.snapshot().hub_state, wc::HubState::ALIGN_TARGET);

  context = wc::MissionContext();
  context.now = timeAt((seconds += 0.1));
  context.hub_alignment_complete = true;
  context.hub_reached_current_target = true;
  fsm.update(context);
  EXPECT_EQ(fsm.snapshot().mission_state,
            wc::MissionState::BLADE_INSPECTION);
  EXPECT_EQ(fsm.snapshot().blade_state, wc::BladeState::WAIT_READY);
  EXPECT_EQ(fsm.snapshot().compatibility_state, "BLADE_WAIT_READY");
}

TEST(MissionFsm, PreservesHubReferenceExpiryBeforeTerminalCompletion) {
  wc::MissionFsm fsm;
  double seconds = 25.0;
  fsm.reset(3, timeAt(seconds));
  reachHubHold(&fsm, &seconds);
  EXPECT_EQ(fsm.snapshot().mission_state, wc::MissionState::HUB_PROCESS);
  EXPECT_EQ(fsm.snapshot().hub_state, wc::HubState::HOLD_AND_REFINE);

  wc::MissionContext context;
  context.now = timeAt((seconds += 0.1));
  context.hub_reference_epoch_settled = true;
  fsm.update(context);

  EXPECT_EQ(fsm.snapshot().mission_state, wc::MissionState::HUB_PROCESS);
  EXPECT_EQ(fsm.snapshot().hub_state, wc::HubState::WAIT_GEOMETRY);
}

TEST(MissionFsm, ConsumesTerminalHubCompletionBeforeReferenceExpiry) {
  wc::MissionFsm fsm;
  double seconds = 30.0;
  fsm.reset(3, timeAt(seconds));
  reachHubHold(&fsm, &seconds);
  EXPECT_EQ(fsm.snapshot().hub_state, wc::HubState::HOLD_AND_REFINE);

  // HubRefine validates the final target acknowledgement before publishing
  // terminal success, then clears that temporary target identity.
  wc::MissionContext context;
  context.now = timeAt((seconds += 0.1));
  context.hub_alignment_complete = true;
  fsm.update(context);

  EXPECT_EQ(fsm.snapshot().mission_state,
            wc::MissionState::BLADE_INSPECTION);
  EXPECT_EQ(fsm.snapshot().blade_state, wc::BladeState::WAIT_READY);

  context = wc::MissionContext();
  context.now = timeAt((seconds += 0.1));
  context.hub_alignment_complete = true;
  context.hub_reference_epoch_settled = true;
  const wc::MissionUpdateResult result = fsm.update(context);

  EXPECT_FALSE(result.hierarchy_changed);
  EXPECT_EQ(fsm.snapshot().mission_state,
            wc::MissionState::BLADE_INSPECTION);
  EXPECT_EQ(fsm.snapshot().hub_state, wc::HubState::INACTIVE);
}

TEST(MissionFsm, KeepsBladeSegmentsBelowBladeMission) {
  wc::MissionFsm fsm;
  double seconds = 30.0;
  fsm.reset(2, timeAt(seconds));
  reachBladeWait(&fsm, &seconds);

  wc::MissionContext context;
  context.now = timeAt((seconds += 0.1));
  context.blade_inputs_ready = true;
  fsm.update(context);
  EXPECT_EQ(fsm.snapshot().blade_state, wc::BladeState::BUILD_BBOX);
  EXPECT_EQ(fsm.snapshot().compatibility_state, "BLADE_BBOX_BUILD");

  const std::vector<std::string> first_blade_states{
      "BLADE_APPROACH",       "BLADE_YELLOW",
      "BLADE_YELLOW_TO_RED", "BLADE_RED",
      "BLADE_RED_TO_PURPLE", "BLADE_PURPLE",
      "BLADE_PURPLE_TO_BLUE", "BLADE_BLUE",
      "BLADE_RETURN"};
  for (const auto& expected : first_blade_states) {
    const wc::MissionUpdateResult result =
        completeCurrentStage(&fsm, &seconds);
    EXPECT_TRUE(result.stage_completion_accepted);
    EXPECT_EQ(fsm.snapshot().compatibility_state, expected);
    EXPECT_EQ(fsm.snapshot().mission_state,
              wc::MissionState::BLADE_INSPECTION);
  }

  completeCurrentStage(&fsm, &seconds);
  EXPECT_EQ(fsm.snapshot().current_blade_id, 2);
  EXPECT_EQ(fsm.snapshot().blade_state, wc::BladeState::BUILD_BBOX);
  EXPECT_EQ(fsm.snapshot().compatibility_state, "BLADE_BBOX_BUILD");

  completeBladePath(&fsm, &seconds);
  EXPECT_EQ(fsm.snapshot().compatibility_state, "BLADE_RETURN");
  completeCurrentStage(&fsm, &seconds);
  EXPECT_EQ(fsm.snapshot().mission_state, wc::MissionState::FINISHED);
  EXPECT_EQ(fsm.snapshot().blade_state, wc::BladeState::COMPLETE);
  EXPECT_EQ(fsm.snapshot().compatibility_state, "INSPECTION_FINISHED");
}

TEST(MissionFsm, RejectsCompletionFromWrongCompatibilityState) {
  wc::MissionFsm fsm;
  double seconds = 40.0;
  fsm.reset(1, timeAt(seconds));
  reachBladeWait(&fsm, &seconds);

  wc::MissionContext context;
  context.now = timeAt((seconds += 0.1));
  context.blade_inputs_ready = true;
  fsm.update(context);

  context = wc::MissionContext();
  context.now = timeAt((seconds += 0.1));
  context.have_stage_completion = true;
  context.completion_blade_id = 1;
  context.completion_state = "BLADE_RED";
  context.completion_stamp = context.now;
  const wc::MissionUpdateResult result = fsm.update(context);
  EXPECT_TRUE(result.consume_stage_completion);
  EXPECT_FALSE(result.stage_completion_accepted);
  EXPECT_EQ(fsm.snapshot().blade_state, wc::BladeState::BUILD_BBOX);
}

TEST(MissionFsm, ConvertsBladeFaultToTypedMissionError) {
  wc::MissionFsm fsm;
  double seconds = 50.0;
  fsm.reset(1, timeAt(seconds));
  reachBladeWait(&fsm, &seconds);

  wc::MissionContext context;
  context.now = timeAt((seconds += 0.1));
  context.blade_inputs_ready = true;
  fsm.update(context);

  context = wc::MissionContext();
  context.now = timeAt((seconds += 0.1));
  context.pending_fault = "active blade reference expired";
  const wc::MissionUpdateResult result = fsm.update(context);
  EXPECT_TRUE(result.consume_fault);
  EXPECT_EQ(fsm.snapshot().mission_state, wc::MissionState::ERROR);
  EXPECT_EQ(fsm.snapshot().blade_state, wc::BladeState::FAILED);
  EXPECT_EQ(fsm.snapshot().fault_reason, wc::FaultReason::BLADE_FAILED);
  EXPECT_EQ(fsm.snapshot().compatibility_state, "INSPECTION_ERROR");
}

TEST(SafetyRequirements, SelectsExistingCloudAuthoritiesByMissionContext) {
  wc::SafetyRequirements requirements = wc::safetyRequirementsFor(
      wc::MissionState::TOWER_CLIMB, wc::HubState::INACTIVE,
      wc::BladeState::INACTIVE);
  EXPECT_EQ(requirements.cloud, wc::RequiredCloud::CURRENT_CLOUD_WORLD);
  EXPECT_STREQ(wc::cloudAuthorityTopic(requirements.cloud),
               "/wtb/current_cloud_world");

  requirements = wc::safetyRequirementsFor(
      wc::MissionState::HUB_PROCESS, wc::HubState::WAIT_GEOMETRY,
      wc::BladeState::INACTIVE);
  EXPECT_EQ(requirements.cloud, wc::RequiredCloud::OCCUPIED_CLOUD);
  EXPECT_STREQ(wc::cloudAuthorityTopic(requirements.cloud),
               "/wtb/occupied_cloud");

  requirements = wc::safetyRequirementsFor(
      wc::MissionState::BLADE_INSPECTION, wc::HubState::INACTIVE,
      wc::BladeState::BUILD_BBOX);
  EXPECT_EQ(requirements.cloud, wc::RequiredCloud::CLOUD_WITHOUT_TOWER);
  EXPECT_STREQ(wc::cloudAuthorityTopic(requirements.cloud),
               "/wtb/cloud_without_tower");
}

TEST(SafetyRequirements, SelectsExistingTargetAuthoritiesByMissionContext) {
  wc::SafetyRequirements requirements = wc::safetyRequirementsFor(
      wc::MissionState::HUB_PROCESS, wc::HubState::ALIGN_TARGET,
      wc::BladeState::INACTIVE);
  EXPECT_EQ(requirements.target,
            wc::RequiredTarget::HUB_CONTROL_REFERENCE);
  EXPECT_STREQ(wc::targetAuthorityTopic(requirements.target),
               "/wtb/control/reference_valid");

  requirements = wc::safetyRequirementsFor(
      wc::MissionState::BLADE_INSPECTION, wc::HubState::INACTIVE,
      wc::BladeState::EXECUTE_PATH);
  EXPECT_EQ(requirements.target,
            wc::RequiredTarget::BLADE_ACTIVE_POINT_PAIR);
  EXPECT_STREQ(wc::targetAuthorityTopic(requirements.target),
               "/wtb/blade_inspection/active_point_pair");
}

TEST(SafetyRequirements, OmitsCloudAndTargetForIrrelevantPhases) {
  for (const wc::MissionState state :
       {wc::MissionState::INIT, wc::MissionState::WAIT_READY,
        wc::MissionState::FINISHED, wc::MissionState::ERROR}) {
    const wc::SafetyRequirements requirements = wc::safetyRequirementsFor(
        state, wc::HubState::INACTIVE, wc::BladeState::INACTIVE);
    EXPECT_EQ(requirements.cloud, wc::RequiredCloud::NONE);
    EXPECT_EQ(requirements.target, wc::RequiredTarget::NONE);
  }

  const wc::SafetyRequirements blade_build = wc::safetyRequirementsFor(
      wc::MissionState::BLADE_INSPECTION, wc::HubState::INACTIVE,
      wc::BladeState::BUILD_BBOX);
  EXPECT_EQ(blade_build.target, wc::RequiredTarget::NONE);

  const wc::SafetyRequirements blade_return = wc::safetyRequirementsFor(
      wc::MissionState::BLADE_INSPECTION, wc::HubState::INACTIVE,
      wc::BladeState::RETURN);
  EXPECT_EQ(blade_return.cloud, wc::RequiredCloud::NONE);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
