#include <gtest/gtest.h>

#include "wtb_control/safety_monitor.hpp"

namespace wc = wtb_control;

namespace {

wc::SafetyMonitorConfig config() {
  wc::SafetyMonitorConfig value;
  value.odom_timeout_s = 1.0;
  value.cloud_timeout_s = 1.0;
  value.controller_timeout_s = 1.0;
  value.hub_target_timeout_s = 1.0;
  value.hub_target_grace_s = 0.5;
  value.blade_target_timeout_s = 3.0;
  value.production_requires_mavros = true;
  value.production_requires_offboard = true;
  return value;
}

wc::FreshObservation fresh(const double at = 10.0) {
  wc::FreshObservation value;
  value.valid = true;
  value.received_s = at;
  value.stamp_s = at;
  return value;
}

wc::TargetObservation target(const double at = 10.0) {
  wc::TargetObservation value;
  static_cast<wc::FreshObservation&>(value) = fresh(at);
  value.authority_epoch = 7;
  value.authority_state = "TOWER_CLIMB";
  return value;
}

wc::SafetyInputs towerInputs() {
  wc::SafetyInputs inputs;
  inputs.now_s = 10.0;
  inputs.mission_state = wc::MissionState::TOWER_CLIMB;
  inputs.authority_epoch = 7;
  inputs.authority_entered_s = 5.0;
  inputs.authority_state = "TOWER_CLIMB";
  inputs.odom = fresh();
  inputs.current_cloud_world = fresh();
  inputs.controller_health = fresh();
  inputs.mavros_connected = true;
  inputs.offboard = true;
  return inputs;
}

wc::SafetyInputs hubInputs() {
  wc::SafetyInputs inputs = towerInputs();
  inputs.mission_state = wc::MissionState::HUB_PROCESS;
  inputs.hub_state = wc::HubState::HOLD_AND_REFINE;
  inputs.authority_state = "HUB_DISTANCE_HOLD";
  inputs.occupied_cloud = fresh();
  inputs.hub_target = target();
  inputs.hub_target.authority_state = inputs.authority_state;
  return inputs;
}

wc::SafetyInputs bladeInputs() {
  wc::SafetyInputs inputs = towerInputs();
  inputs.mission_state = wc::MissionState::BLADE_INSPECTION;
  inputs.blade_state = wc::BladeState::EXECUTE_PATH;
  inputs.authority_state = "BLADE_YELLOW";
  inputs.cloud_without_tower = fresh();
  inputs.blade_target = target();
  inputs.blade_target.authority_state = inputs.authority_state;
  return inputs;
}

}  // namespace

TEST(SafetyMonitor, HealthyRequiredInputsAreOk) {
  const wc::SafetyEvaluation result = wc::SafetyMonitor(config()).evaluate(towerInputs());
  EXPECT_EQ(result.level, wc::SafetyLevel::OK);
  EXPECT_EQ(result.reason_mask, 0u);
  EXPECT_TRUE(result.detail.empty());
}

TEST(SafetyMonitor, ExactFreshnessBoundaryIsHealthyAndCrossingIsStale) {
  wc::SafetyInputs inputs = towerInputs();
  inputs.odom.received_s = 9.0;
  EXPECT_EQ(wc::SafetyMonitor(config()).evaluate(inputs).reason_mask & wc::ODOM_TIMEOUT, 0u);
  inputs.odom.received_s = 8.999;
  const wc::SafetyEvaluation result = wc::SafetyMonitor(config()).evaluate(inputs);
  EXPECT_NE(result.reason_mask & wc::ODOM_TIMEOUT, 0u);
  EXPECT_EQ(result.level, wc::SafetyLevel::HOLD_REQUIRED);
}

TEST(SafetyMonitor, RequiredCloudStaleButIrrelevantCloudIgnored) {
  wc::SafetyInputs inputs = towerInputs();
  inputs.current_cloud_world.received_s = 8.9;
  const wc::SafetyEvaluation stale =
      wc::SafetyMonitor(config()).evaluate(inputs);
  EXPECT_NE(stale.reason_mask & wc::CLOUD_TIMEOUT, 0u);
  EXPECT_EQ(stale.level, wc::SafetyLevel::DEGRADED);
  inputs.mission_state = wc::MissionState::FINISHED;
  EXPECT_EQ(wc::SafetyMonitor(config()).evaluate(inputs).reason_mask & wc::CLOUD_TIMEOUT, 0u);
}

TEST(SafetyMonitor, HubAndBladeTargetsMustBeCurrentAuthority) {
  wc::SafetyInputs hub = hubInputs();
  hub.hub_target.valid = false;
  EXPECT_NE(wc::SafetyMonitor(config()).evaluate(hub).reason_mask & wc::TARGET_INVALID, 0u);

  wc::SafetyInputs blade = bladeInputs();
  blade.blade_target.authority_epoch = 6;
  EXPECT_NE(wc::SafetyMonitor(config()).evaluate(blade).reason_mask & wc::TARGET_INVALID, 0u);
  blade.blade_target.authority_epoch = blade.authority_epoch;
  blade.blade_target.authority_state = "BLADE_RED";
  EXPECT_NE(wc::SafetyMonitor(config()).evaluate(blade).reason_mask & wc::TARGET_INVALID, 0u);
}

TEST(SafetyMonitor, HubAuthorityGraceSuppressesOnlyUnsettledEpoch) {
  wc::SafetyInputs inputs = hubInputs();
  inputs.hub_target.valid = false;
  inputs.authority_entered_s = 9.501;
  EXPECT_EQ(wc::SafetyMonitor(config()).evaluate(inputs).reason_mask &
                wc::TARGET_INVALID,
            0u);
  inputs.authority_entered_s = 9.5;
  EXPECT_NE(wc::SafetyMonitor(config()).evaluate(inputs).reason_mask &
                wc::TARGET_INVALID,
            0u);
}

TEST(SafetyMonitor, TargetAbsentOutsideRequiredPhaseIsIgnored) {
  wc::SafetyInputs inputs = bladeInputs();
  inputs.blade_state = wc::BladeState::BUILD_BBOX;
  inputs.blade_target.valid = false;
  EXPECT_EQ(wc::SafetyMonitor(config()).evaluate(inputs).reason_mask & wc::TARGET_INVALID, 0u);
}

TEST(SafetyMonitor, ControllerBoundaryAndModeRequirementsAreIndependent) {
  wc::SafetyInputs inputs = towerInputs();
  inputs.controller_health.received_s = 9.0;
  inputs.controller_health.stamp_s = 9.0;
  EXPECT_EQ(wc::SafetyMonitor(config()).evaluate(inputs).reason_mask & wc::CONTROLLER_STALE, 0u);
  inputs.controller_health.stamp_s = 8.99;
  wc::SafetyEvaluation result = wc::SafetyMonitor(config()).evaluate(inputs);
  EXPECT_NE(result.reason_mask & wc::CONTROLLER_STALE, 0u);
  EXPECT_EQ(result.reason_mask & wc::MODE_MISMATCH, 0u);

  inputs.controller_health = fresh();
  inputs.offboard = false;
  EXPECT_NE(wc::SafetyMonitor(config()).evaluate(inputs).reason_mask & wc::MODE_MISMATCH, 0u);
  inputs.mission_state = wc::MissionState::WAIT_READY;
  EXPECT_EQ(wc::SafetyMonitor(config()).evaluate(inputs).reason_mask & wc::MODE_MISMATCH, 0u);
}

TEST(SafetyMonitor, SimultaneousFaultsCombineAndHighestSeverityWins) {
  wc::SafetyInputs inputs = towerInputs();
  inputs.odom.valid = false;
  inputs.current_cloud_world.valid = false;
  inputs.controller_health.valid = false;
  const wc::SafetyEvaluation result = wc::SafetyMonitor(config()).evaluate(inputs);
  EXPECT_EQ(result.reason_mask,
            wc::ODOM_TIMEOUT | wc::CLOUD_TIMEOUT | wc::CONTROLLER_STALE);
  EXPECT_EQ(result.level, wc::SafetyLevel::ABORT_REQUIRED);
  EXPECT_EQ(result.detail, "ODOM_TIMEOUT,CLOUD_TIMEOUT,CONTROLLER_STALE");
}

TEST(SafetyMonitor, IndividualAndFullRecoveryClearReasons) {
  wc::SafetyInputs inputs = towerInputs();
  inputs.odom.valid = false;
  inputs.current_cloud_world.valid = false;
  wc::SafetyMonitor monitor(config());
  EXPECT_EQ(monitor.evaluate(inputs).reason_mask,
            wc::ODOM_TIMEOUT | wc::CLOUD_TIMEOUT);
  inputs.odom = fresh();
  EXPECT_EQ(monitor.evaluate(inputs).reason_mask, wc::CLOUD_TIMEOUT);
  inputs.current_cloud_world = fresh();
  const wc::SafetyEvaluation recovered = monitor.evaluate(inputs);
  EXPECT_EQ(recovered.level, wc::SafetyLevel::OK);
  EXPECT_EQ(recovered.reason_mask, 0u);
}

TEST(SafetyMonitor, OldTargetCannotSatisfyNewAuthoritySession) {
  wc::SafetyInputs inputs = bladeInputs();
  inputs.authority_epoch = 8;
  inputs.authority_entered_s = 10.0;
  EXPECT_NE(wc::SafetyMonitor(config()).evaluate(inputs).reason_mask & wc::TARGET_INVALID, 0u);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
