#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "wtb_planning/blade_executor.hpp"

namespace {

namespace wp = wtb_planning;

wp::BladeExecutorConfig config() {
  wp::BladeExecutorConfig value;
  value.check_velocity = false;
  value.check_yaw = false;
  value.point_hold_time = 0.0;
  value.inspection_command_lookahead = 0.0;
  value.transition_command_lookahead = 0.0;
  return value;
}

wp::ExecutionAuthority authority(
    std::uint64_t epoch = 1U, double entered = 10.0,
    const std::string& path_id = "yellow",
    const std::string& segment = "YELLOW") {
  wp::ExecutionAuthority value;
  value.epoch = epoch;
  value.state_entered_at = entered;
  value.mission_state = "BLADE_INSPECTION";
  value.blade_state = "EXECUTE_PATH";
  value.blade_segment = segment;
  value.current_blade_id = 2;
  value.requested_path_id = path_id;
  value.valid = true;
  return value;
}

wp::ExecutionPathPoint point(int index, double x,
                             const std::string& path_id = "yellow",
                             const std::string& face = "yellow") {
  wp::ExecutionPathPoint value;
  value.frame = "map";
  value.path_id = path_id;
  value.face_id = face;
  value.point_index = index;
  value.progress_s = static_cast<double>(index);
  value.flight_point = Eigen::Vector3d(x, 0.0, 0.0);
  value.observation_point = Eigen::Vector3d(x, 1.0, 0.0);
  return value;
}

wp::InspectionPathSnapshot path(
    const std::vector<wp::ExecutionPathPoint>& points,
    bool finalized = false, const std::string& path_id = "yellow",
    const std::string& face = "yellow", double stamp = 20.0,
    std::uint64_t snapshot_seq = 0U) {
  wp::InspectionPathSnapshot value;
  value.frame = "map";
  value.path_id = path_id;
  value.face_id = face;
  value.finalized = finalized;
  value.authority_epoch = 1U;
  value.blade_id = 2;
  value.path_version = snapshot_seq == 0U
      ? static_cast<std::uint64_t>(std::llround(stamp)) : snapshot_seq;
  value.snapshot_seq = value.path_version;
  value.stamp = stamp;
  value.points = points;
  return value;
}

wp::VehicleStateSnapshot vehicle(double x) {
  wp::VehicleStateSnapshot value;
  value.frame = "map";
  value.position = Eigen::Vector3d(x, 0.0, 0.0);
  value.velocity = Eigen::Vector3d::Zero();
  value.yaw = 0.0;
  value.stamp = 1.0;
  value.valid = true;
  return value;
}

void authorizeAndLoad(wp::BladeExecutor* executor,
                      const wp::InspectionPathSnapshot& snapshot) {
  ASSERT_EQ(executor->updateAuthority(authority()),
            wp::AuthorityUpdateResult::ACCEPTED_RESET);
  const wp::PathUpdateResult accepted = executor->setPath(snapshot);
  ASSERT_TRUE(accepted.accepted) << accepted.reason;
}

TEST(BladeExecutor, ActiveIsDispatchedButNotExecuted) {
  wp::BladeExecutor executor(config());
  authorizeAndLoad(&executor, path({point(0, 1.0), point(1, 2.0)}));
  executor.updateVehicle(vehicle(0.0));

  const wp::ExecutionOutput output = executor.step(0.0);

  ASSERT_TRUE(output.has_active_feedback);
  EXPECT_EQ(output.active_feedback.logical.point_index, 0);
  EXPECT_FALSE(output.has_executed_feedback);
  EXPECT_EQ(executor.completedIndex("yellow"), -1);
}

TEST(BladeExecutor, PassThroughExecutesAndAdvancesOnce) {
  wp::BladeExecutor executor(config());
  authorizeAndLoad(&executor, path({point(0, 1.0), point(1, 2.0)}));
  executor.updateVehicle(vehicle(0.85));

  const wp::ExecutionOutput output = executor.step(0.0);

  ASSERT_TRUE(output.has_executed_feedback);
  EXPECT_EQ(output.executed_feedback.logical.point_index, 0);
  EXPECT_EQ(executor.completedIndex("yellow"), 0);
  ASSERT_TRUE(output.has_active_feedback);
  EXPECT_EQ(output.active_feedback.logical.point_index, 1);
}

TEST(BladeExecutor, TerminalPointRequiresContinuousDwell) {
  wp::BladeExecutorConfig cfg = config();
  cfg.point_hold_time = 1.0;
  wp::BladeExecutor executor(cfg);
  authorizeAndLoad(&executor, path({point(0, 1.0)}, true));
  executor.updateVehicle(vehicle(1.0));

  EXPECT_FALSE(executor.step(5.0).has_executed_feedback);
  EXPECT_FALSE(executor.step(5.9).has_executed_feedback);
  const wp::ExecutionOutput output = executor.step(6.0);
  EXPECT_TRUE(output.has_executed_feedback);
  EXPECT_TRUE(output.has_segment_complete);
}

TEST(BladeExecutor, RollingPrefixWaitsThenResumesOnExtension) {
  wp::BladeExecutor executor(config());
  authorizeAndLoad(&executor, path({point(0, 1.0)}, false));
  executor.updateVehicle(vehicle(1.0));

  const wp::ExecutionOutput exhausted = executor.step(0.0);
  EXPECT_TRUE(exhausted.has_executed_feedback);
  EXPECT_FALSE(exhausted.has_segment_complete);
  EXPECT_EQ(exhausted.state, wp::ExecutionState::WAIT_FOR_EXTENSION);

  const wp::PathUpdateResult extended = executor.setPath(
      path({point(0, 1.0), point(1, 2.0)}, false, "yellow", "yellow", 21.0));
  ASSERT_TRUE(extended.accepted) << extended.reason;
  const wp::ExecutionOutput resumed = executor.step(0.1);
  ASSERT_TRUE(resumed.has_active_feedback);
  EXPECT_EQ(resumed.active_feedback.logical.point_index, 1);
}

TEST(BladeExecutor, FinalizedPathEmitsSegmentCompleteExactlyOnce) {
  wp::BladeExecutor executor(config());
  authorizeAndLoad(&executor, path({point(0, 1.0)}, true));
  executor.updateVehicle(vehicle(1.0));

  const wp::ExecutionOutput first = executor.step(0.0);
  EXPECT_TRUE(first.has_executed_feedback);
  ASSERT_TRUE(first.has_segment_complete);
  EXPECT_EQ(first.segment_complete.authority_epoch, 1U);
  EXPECT_EQ(first.segment_complete.path_id, "yellow");
  EXPECT_FALSE(executor.step(0.1).has_segment_complete);
}

TEST(BladeExecutor, BridgeArrivalNeverExecutesUnderlyingLogicalPoint) {
  wp::BladeExecutorConfig cfg = config();
  cfg.max_target_jump = 1.0;
  cfg.max_entry_reconnect_distance = 6.0;
  cfg.bridge_step = 1.0;
  wp::BladeExecutor executor(cfg);
  authorizeAndLoad(&executor, path({point(0, 4.0)}, false));
  executor.updateVehicle(vehicle(0.0));

  const wp::ExecutionOutput active = executor.step(0.0);
  ASSERT_TRUE(active.has_active_target);
  EXPECT_TRUE(active.active_target.is_bridge);
  EXPECT_EQ(active.active_target.logical.point_index, 0);
  EXPECT_NEAR(active.active_target.command_flight_point.x(), 1.0, 1.0e-12);

  executor.updateVehicle(vehicle(1.0));
  const wp::ExecutionOutput reached = executor.step(0.1);
  EXPECT_FALSE(reached.has_executed_feedback);
  EXPECT_EQ(executor.completedIndex("yellow"), -1);
  ASSERT_TRUE(reached.has_active_feedback);
  EXPECT_EQ(reached.active_feedback.logical.point_index, 0);
  ASSERT_TRUE(reached.has_active_target);
  EXPECT_TRUE(reached.active_target.is_bridge);
  EXPECT_NEAR(reached.active_target.command_flight_point.x(), 2.0, 1.0e-12);
}

TEST(BladeExecutor, LookaheadChangesCommandButNeverLogicalIdentity) {
  wp::BladeExecutorConfig cfg = config();
  cfg.inspection_command_lookahead = 1.0;
  wp::BladeExecutor executor(cfg);
  authorizeAndLoad(&executor, path({point(0, 1.0), point(1, 3.0)}));
  executor.updateVehicle(vehicle(0.0));

  const wp::ExecutionOutput active = executor.step(0.0);
  ASSERT_TRUE(active.has_active_target);
  EXPECT_EQ(active.active_target.command_kind,
            wp::CommandTargetKind::LOOKAHEAD);
  EXPECT_NEAR(active.active_target.command_flight_point.x(), 2.0, 1.0e-12);
  EXPECT_EQ(active.active_target.logical.point_index, 0);

  executor.updateVehicle(vehicle(1.0));
  const wp::ExecutionOutput executed = executor.step(0.1);
  ASSERT_TRUE(executed.has_executed_feedback);
  EXPECT_EQ(executed.executed_feedback.logical.point_index, 0);
}

TEST(BladeExecutor, AuthorityDuplicatePreservesAndChangeClearsState) {
  wp::BladeExecutor executor(config());
  authorizeAndLoad(&executor, path({point(0, 1.0)}, false));
  executor.updateVehicle(vehicle(1.0));
  ASSERT_TRUE(executor.step(0.0).has_executed_feedback);

  EXPECT_EQ(executor.updateAuthority(authority()),
            wp::AuthorityUpdateResult::UNCHANGED);
  EXPECT_EQ(executor.completedIndex("yellow"), 0);

  const wp::ExecutionAuthority changed =
      authority(2U, 11.0, "red", "RED");
  EXPECT_EQ(executor.updateAuthority(changed),
            wp::AuthorityUpdateResult::ACCEPTED_RESET);
  EXPECT_EQ(executor.completedIndex("yellow"), -1);
  EXPECT_FALSE(executor.hasActiveLogicalPoint());
  EXPECT_FALSE(executor.hasActiveBridge());
  EXPECT_EQ(executor.state(), wp::ExecutionState::WAIT_PATH);
}

TEST(BladeExecutor, StaleAuthorityIsRejectedWithoutDisturbingExecution) {
  wp::BladeExecutor executor(config());
  authorizeAndLoad(&executor, path({point(0, 1.0), point(1, 2.0)}));
  executor.updateVehicle(vehicle(0.0));
  ASSERT_TRUE(executor.step(0.0).has_active_feedback);

  wp::ExecutionAuthority stale = authority(0U, 9.0);
  EXPECT_EQ(executor.updateAuthority(stale),
            wp::AuthorityUpdateResult::REJECTED_STALE);
  EXPECT_TRUE(executor.hasActiveLogicalPoint());
  EXPECT_EQ(executor.completedIndex("yellow"), -1);
  EXPECT_TRUE(executor.step(0.1).has_active_feedback);
}

TEST(BladeExecutor, RollingUpdateLocksCompletedPrefixOnly) {
  wp::BladeExecutor executor(config());
  authorizeAndLoad(&executor, path({point(0, 1.0)}, false));
  executor.updateVehicle(vehicle(1.0));
  ASSERT_TRUE(executor.step(0.0).has_executed_feedback);

  wp::ExecutionPathPoint revised_suffix = point(1, 2.5);
  wp::PathUpdateResult result = executor.setPath(
      path({point(0, 1.0), revised_suffix}, false,
           "yellow", "yellow", 21.0));
  EXPECT_TRUE(result.accepted) << result.reason;

  wp::ExecutionPathPoint changed_identity = point(0, 1.0);
  changed_identity.progress_s = 0.25;
  result = executor.setPath(
      path({changed_identity, revised_suffix}, false,
           "yellow", "yellow", 22.0));
  EXPECT_FALSE(result.accepted);

  wp::ExecutionPathPoint moved = point(0, 2.0);
  result = executor.setPath(
      path({moved, revised_suffix}, false, "yellow", "yellow", 22.0));
  EXPECT_FALSE(result.accepted);

  result = executor.setPath(
      path({revised_suffix}, false, "yellow", "yellow", 22.0));
  EXPECT_FALSE(result.accepted);
}

TEST(BladeExecutor, WrongOrLatePathCannotReplaceAuthorityPath) {
  wp::BladeExecutor executor(config());
  authorizeAndLoad(&executor, path({point(0, 1.0)}, false));

  const wp::PathUpdateResult wrong = executor.setPath(path(
      {point(0, 1.0, "red", "red")}, false, "red", "red", 21.0));
  EXPECT_FALSE(wrong.accepted);

  const wp::PathUpdateResult stale = executor.setPath(
      path({point(0, 1.0)}, false, "yellow", "yellow", 19.0));
  EXPECT_FALSE(stale.accepted);
  EXPECT_EQ(executor.state(), wp::ExecutionState::ACTIVE);
}

TEST(BladeExecutor, SnapshotSequenceOrdersIndependentlyOfBBoxTimestamp) {
  wp::BladeExecutor executor(config());
  authorizeAndLoad(&executor, path({point(0, 1.0)}, false,
                                  "yellow", "yellow", 100.0, 10U));

  const wp::PathUpdateResult newer_sequence = executor.setPath(path(
      {point(0, 1.0), point(1, 2.0)}, false,
      "yellow", "yellow", 1.0, 11U));
  EXPECT_TRUE(newer_sequence.accepted) << newer_sequence.reason;

  const wp::PathUpdateResult older_sequence = executor.setPath(path(
      {point(0, 1.0), point(1, 2.0)}, false,
      "yellow", "yellow", 1000.0, 9U));
  EXPECT_FALSE(older_sequence.accepted);
  EXPECT_EQ(older_sequence.reason, "path snapshot sequence is stale");
}

TEST(BladeExecutor, SnapshotAuthorityAndSameSequencePayloadAreValidated) {
  wp::BladeExecutor executor(config());
  const wp::InspectionPathSnapshot accepted = path(
      {point(0, 1.0)}, false, "yellow", "yellow", 20.0, 10U);
  authorizeAndLoad(&executor, accepted);

  wp::InspectionPathSnapshot previous_blade = accepted;
  previous_blade.snapshot_seq = 11U;
  previous_blade.path_version = 11U;
  previous_blade.blade_id = 1;
  const wp::PathUpdateResult wrong_blade = executor.setPath(previous_blade);
  EXPECT_FALSE(wrong_blade.accepted);
  EXPECT_EQ(wrong_blade.reason,
            "path snapshot authority does not match execution authority");

  wp::InspectionPathSnapshot previous_epoch = accepted;
  previous_epoch.snapshot_seq = 11U;
  previous_epoch.path_version = 11U;
  previous_epoch.authority_epoch = 0U;
  EXPECT_FALSE(executor.setPath(previous_epoch).accepted);

  wp::InspectionPathSnapshot changed_payload = accepted;
  changed_payload.points[0].flight_point.x() += 0.1;
  const wp::PathUpdateResult same_sequence = executor.setPath(changed_payload);
  EXPECT_FALSE(same_sequence.accepted);
  EXPECT_EQ(same_sequence.reason, "path snapshot sequence payload changed");
}

TEST(BladeExecutor, RealignedUnreleasedSuffixUsesBoundedSpliceNotFault) {
  wp::BladeExecutorConfig cfg = config();
  cfg.max_target_jump = 2.0;
  cfg.bridge_step = 1.0;
  wp::BladeExecutor executor(cfg);
  authorizeAndLoad(&executor, path({point(0, 1.0)}, false,
                                  "yellow", "yellow", 20.0, 10U));

  wp::InspectionPathSnapshot realigned = path(
      {point(0, 1.0), point(1, 5.0)}, false,
      "yellow", "yellow", 10.0, 11U);
  realigned.geometry_realigned = true;
  ASSERT_TRUE(executor.setPath(realigned).accepted);
  executor.updateVehicle(vehicle(1.0));

  const wp::ExecutionOutput output = executor.step(0.0);
  EXPECT_TRUE(output.has_executed_feedback);
  EXPECT_FALSE(output.has_fault);
  EXPECT_EQ(output.state, wp::ExecutionState::ACTIVE);
  ASSERT_TRUE(output.has_active_target);
  EXPECT_TRUE(output.active_target.is_bridge);
  EXPECT_LE((output.active_target.command_flight_point -
             Eigen::Vector3d(1.0, 0.0, 0.0)).norm(), cfg.max_target_jump);
}

TEST(BladeExecutor, ExecutedFeedbackForRealPointIsExactlyOnce) {
  wp::BladeExecutor executor(config());
  authorizeAndLoad(&executor, path({point(0, 1.0)}, false));
  executor.updateVehicle(vehicle(1.0));

  EXPECT_TRUE(executor.step(0.0).has_executed_feedback);
  EXPECT_FALSE(executor.step(0.1).has_executed_feedback);
  EXPECT_FALSE(executor.step(0.2).has_executed_feedback);
  EXPECT_EQ(executor.completedIndex("yellow"), 0);
}

TEST(BladeExecutor, PlaneCrossingRequiresBoundedCrossTrackError) {
  wp::BladeExecutor executor(config());
  authorizeAndLoad(&executor, path({point(0, 1.0), point(1, 2.0)}));
  wp::VehicleStateSnapshot state = vehicle(1.1);
  state.position.y() = 1.0;
  executor.updateVehicle(state);
  EXPECT_FALSE(executor.step(0.0).has_executed_feedback);

  state.position.y() = 0.2;
  executor.updateVehicle(state);
  EXPECT_TRUE(executor.step(0.1).has_executed_feedback);
}

TEST(BladeExecutor, InvalidPathMetadataAndIndicesAreRejected) {
  wp::BladeExecutor executor(config());
  ASSERT_EQ(executor.updateAuthority(authority()),
            wp::AuthorityUpdateResult::ACCEPTED_RESET);

  wp::ExecutionPathPoint bad_metadata = point(0, 1.0);
  bad_metadata.face_id = "red";
  EXPECT_FALSE(executor.setPath(path({bad_metadata})).accepted);

  wp::ExecutionPathPoint consistently_wrong = point(0, 1.0);
  consistently_wrong.face_id = "red";
  EXPECT_FALSE(executor.setPath(
      path({consistently_wrong}, false, "yellow", "red")).accepted);

  EXPECT_FALSE(executor.setPath(
      path({point(0, 1.0), point(0, 2.0)})).accepted);

  wp::ExecutionPathPoint non_finite = point(0, 1.0);
  non_finite.flight_point.x() = std::nan("");
  EXPECT_FALSE(executor.setPath(path({non_finite})).accepted);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
