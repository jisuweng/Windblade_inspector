#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <string>

#include <wtb_planning/blade_executor.hpp>
#include <wtb_planning/blade_path_planner.hpp>

namespace {

constexpr double kTolerance = 1.0e-9;

wtb_perception::BladeGeometry geometry(bool stable = true, double s_max = 3.2) {
  wtb_perception::BladeGeometry value;
  value.blade_id = 2;
  value.frame_id = "map";
  value.origin = Eigen::Vector3d(10.0, 20.0, 30.0);
  value.u_span = Eigen::Vector3d::UnitX();
  value.u_chord = Eigen::Vector3d::UnitY();
  value.u_normal = Eigen::Vector3d::UnitZ();
  value.s_min = 1.0;
  value.s_max = s_max;
  value.blade_width_min = -0.4;
  value.blade_width_max = 0.6;
  value.blade_thickness_min = -0.2;
  value.blade_thickness_max = 0.3;
  value.flight_width_min = -2.4;
  value.flight_width_max = 2.6;
  value.flight_thickness_min = -2.2;
  value.flight_thickness_max = 2.3;
  value.valid = true;
  value.stable = stable;
  return value;
}

wtb_planning::BladeCloud cloud(double s_max = 3.25, double surface_shift = 0.0) {
  wtb_planning::BladeCloud result;
  for (double s = 1.0; s <= s_max + 1.0e-12; s += 0.25) {
    for (double c : {-0.4, 0.1, 0.6}) {
      for (double h : {-0.2, 0.05, 0.3}) {
        result.emplace_back(10.0 + s, 20.0 + c, 30.0 + h + surface_shift);
      }
    }
  }
  return result;
}

wtb_planning::BladePathPlannerConfig densePlannerConfig() {
  wtb_planning::BladePathPlannerConfig config;
  config.path_spacing = 0.1;
  return config;
}

wtb_planning::BladePathPlannerConfig r5a4PlannerConfig() {
  wtb_planning::BladePathPlannerConfig config;
  config.path_spacing = 0.5;
  config.rolling_inspection_command_lookahead = 1.0;
  return config;
}

wtb_perception::BladeGeometry realignedGeometry(
    const wtb_perception::BladeGeometry& source, double displacement) {
  auto result = source;
  result.origin += Eigen::Vector3d(0.0, 0.0, displacement);
  return result;
}

wtb_planning::PlanningResult request(
    wtb_planning::BladePathPlanner* planner,
    const wtb_perception::BladeGeometry& blade_geometry,
    const wtb_planning::BladeCloud& blade_cloud, const std::string& path_id) {
  wtb_planning::PathRequest value;
  value.path_id = path_id;
  return planner->plan(blade_geometry, blade_cloud, value);
}

void expectVector(const Eigen::Vector3d& actual,
                  const Eigen::Vector3d& expected,
                  double tolerance = kTolerance) {
  EXPECT_NEAR(actual.x(), expected.x(), tolerance);
  EXPECT_NEAR(actual.y(), expected.y(), tolerance);
  EXPECT_NEAR(actual.z(), expected.z(), tolerance);
}

void expectPointEqual(const wtb_planning::InspectionPathPoint& actual,
                      const wtb_planning::InspectionPathPoint& expected) {
  EXPECT_EQ(actual.path_id, expected.path_id);
  EXPECT_EQ(actual.point_index, expected.point_index);
  EXPECT_DOUBLE_EQ(actual.progress_s, expected.progress_s);
  expectVector(actual.flight_point, expected.flight_point);
  expectVector(actual.observation_point, expected.observation_point);
}

void expectPathEqual(const wtb_planning::PlannedInspectionPath& actual,
                     const wtb_planning::PlannedInspectionPath& expected) {
  EXPECT_EQ(actual.path_id, expected.path_id);
  EXPECT_EQ(actual.face_id, expected.face_id);
  EXPECT_EQ(actual.direction, expected.direction);
  EXPECT_EQ(actual.finalized, expected.finalized);
  ASSERT_EQ(actual.points.size(), expected.points.size());
  for (std::size_t index = 0U; index < actual.points.size(); ++index) {
    expectPointEqual(actual.points[index], expected.points[index]);
  }
}

wtb_planning::InspectionPathSnapshot executorSnapshot(
    const wtb_planning::PlannedInspectionPath& path, double stamp) {
  wtb_planning::InspectionPathSnapshot snapshot;
  snapshot.frame = "map";
  snapshot.path_id = path.path_id;
  snapshot.face_id = path.face_id;
  snapshot.finalized = path.finalized;
  snapshot.authority_epoch = 1U;
  snapshot.blade_id = 2;
  snapshot.path_version = static_cast<std::uint64_t>(std::llround(stamp));
  snapshot.snapshot_seq = snapshot.path_version;
  snapshot.stamp = stamp;
  for (const auto& source : path.points) {
    wtb_planning::ExecutionPathPoint point;
    point.frame = snapshot.frame;
    point.path_id = source.path_id;
    point.face_id = path.face_id;
    point.point_index = source.point_index;
    point.progress_s = source.progress_s;
    point.flight_point = source.flight_point;
    point.observation_point = source.observation_point;
    snapshot.points.push_back(point);
  }
  return snapshot;
}

wtb_planning::ExecutionAuthority transitionAuthority() {
  wtb_planning::ExecutionAuthority authority;
  authority.epoch = 1U;
  authority.state_entered_at = 1.0;
  authority.mission_state = "BLADE_INSPECTION";
  authority.blade_state = "EXECUTE_PATH";
  authority.blade_segment = "YELLOW_TO_RED";
  authority.current_blade_id = 2;
  authority.requested_path_id = "transition_yellow_to_red";
  authority.valid = true;
  return authority;
}

wtb_planning::ExecutionAuthority yellowAuthority() {
  auto authority = transitionAuthority();
  authority.blade_segment = "YELLOW";
  authority.requested_path_id = "yellow";
  return authority;
}

wtb_planning::ExecutionAuthority purpleAuthority() {
  auto authority = yellowAuthority();
  authority.blade_segment = "PURPLE";
  authority.requested_path_id = "purple";
  return authority;
}

TEST(BladePathPlannerCharacterization, FourMeasuredSurfacePathsMatchPythonOracle) {
  wtb_planning::BladePathPlanner planner;
  const auto blade_geometry = geometry();
  const auto blade_cloud = cloud();
  struct Expected {
    const char* path_id;
    const char* direction;
    double first_s;
    double last_s;
    Eigen::Vector3d observation_cross_section;
    Eigen::Vector3d flight_cross_section;
  };
  const std::array<Expected, 4> expected = {{
      {"yellow", "bottom_to_top", 1.0, 3.2,
       Eigen::Vector3d(0.0, 0.1, 0.3), Eigen::Vector3d(0.0, 0.1, 2.3)},
      {"red", "top_to_bottom", 3.2, 1.0,
       Eigen::Vector3d(0.0, 0.6, 0.05), Eigen::Vector3d(0.0, 2.6, 0.05)},
      {"purple", "bottom_to_top", 1.0, 3.2,
       Eigen::Vector3d(0.0, 0.1, -0.2), Eigen::Vector3d(0.0, 0.1, -2.2)},
      {"blue", "top_to_bottom", 3.2, 1.0,
       Eigen::Vector3d(0.0, -0.4, 0.05), Eigen::Vector3d(0.0, -2.4, 0.05)}}};
  for (const auto& item : expected) {
    const auto result = request(&planner, blade_geometry, blade_cloud, item.path_id);
    ASSERT_TRUE(result.valid) << result.reason;
    ASSERT_EQ(result.path.points.size(), 6U);
    EXPECT_EQ(result.path.path_id, item.path_id);
    EXPECT_EQ(result.path.face_id, item.path_id);
    EXPECT_EQ(result.path.direction, item.direction);
    EXPECT_TRUE(result.path.finalized);
    for (std::size_t index = 0U; index < result.path.points.size(); ++index) {
      const auto& point = result.path.points[index];
      EXPECT_EQ(point.path_id, item.path_id);
      EXPECT_EQ(point.point_index, static_cast<std::int32_t>(index));
    }
    const auto& first = result.path.points.front();
    const auto& last = result.path.points.back();
    expectVector(first.observation_point,
        blade_geometry.origin + Eigen::Vector3d(item.first_s,
          item.observation_cross_section.y(), item.observation_cross_section.z()));
    expectVector(first.flight_point,
        blade_geometry.origin + Eigen::Vector3d(item.first_s,
          item.flight_cross_section.y(), item.flight_cross_section.z()));
    expectVector(last.observation_point,
        blade_geometry.origin + Eigen::Vector3d(item.last_s,
          item.observation_cross_section.y(), item.observation_cross_section.z()));
    EXPECT_NEAR(last.progress_s, 2.2, kTolerance);
    EXPECT_NEAR((first.flight_point - first.observation_point).norm(), 2.0,
                kTolerance);
  }
}

TEST(BladePathPlannerCharacterization, ExecutedPrefixAndYellowTipProbeStayLocked) {
  wtb_planning::BladePathPlanner planner;
  auto unstable = geometry(false, 3.0);
  const auto original = request(&planner, unstable, cloud(3.0), "yellow");
  ASSERT_TRUE(original.valid);
  ASSERT_EQ(original.path.points.size(), 5U);
  planner.updateExecutedPoint("yellow", 4);
  const auto probe = request(&planner, unstable, cloud(3.0), "yellow");
  ASSERT_TRUE(probe.valid);
  ASSERT_EQ(probe.path.points.size(), 6U);
  EXPECT_EQ(probe.path.points.back().point_index, 5);
  EXPECT_NEAR(probe.path.points.back().progress_s, 2.8, kTolerance);
  expectVector(probe.path.points.back().flight_point -
      probe.path.points[4].flight_point, Eigen::Vector3d(0.8, 0.0, 0.0));

  auto grown = unstable;
  grown.s_max = 3.1;
  const auto revoked = request(&planner, grown, cloud(3.25), "yellow");
  ASSERT_TRUE(revoked.valid);
  EXPECT_EQ(revoked.path.points.size(), 5U);
  for (std::size_t index = 0U; index < original.path.points.size(); ++index) {
    expectVector(revoked.path.points[index].flight_point,
                 original.path.points[index].flight_point);
    expectVector(revoked.path.points[index].observation_point,
                 original.path.points[index].observation_point);
  }

  wtb_planning::BladePathPlanner prefix_planner;
  const auto before = request(&prefix_planner, geometry(), cloud(), "yellow");
  prefix_planner.updateExecutedPoint("yellow", 2);
  auto shifted_geometry = geometry();
  shifted_geometry.blade_thickness_min += 0.15;
  shifted_geometry.blade_thickness_max += 0.15;
  const auto after = request(&prefix_planner, shifted_geometry,
                             cloud(3.25, 0.15), "yellow");
  ASSERT_TRUE(after.valid);
  for (std::size_t index = 0U; index <= 2U; ++index) {
    expectVector(after.path.points[index].flight_point,
                 before.path.points[index].flight_point);
    expectVector(after.path.points[index].observation_point,
                 before.path.points[index].observation_point);
    EXPECT_DOUBLE_EQ(after.path.points[index].progress_s,
                     before.path.points[index].progress_s);
  }
  EXPECT_GT((after.path.points[3].observation_point -
             before.path.points[3].observation_point).norm(), 0.1);
}

TEST(BladePathPlannerActiveIdentity, ActiveIsStoredSeparately) {
  wtb_planning::BladePathPlanner planner;
  ASSERT_TRUE(request(&planner, geometry(), cloud(), "yellow").valid);
  planner.updateExecutedPoint("yellow", 11);

  ASSERT_TRUE(planner.updateActivePoint("yellow", 12));
  EXPECT_EQ(planner.executedPointIndex("yellow"), 11);
  ASSERT_TRUE(planner.activePoint().valid);
  EXPECT_EQ(planner.activePoint().path_id, "yellow");
  EXPECT_EQ(planner.activePoint().point_index, 12);
}

TEST(BladePathPlannerActiveIdentity, ActiveDoesNotAdvanceExecutedPrefix) {
  wtb_planning::BladePathPlanner planner;
  const auto before = request(&planner, geometry(), cloud(), "yellow");
  ASSERT_TRUE(before.valid);
  ASSERT_GT(before.path.points.size(), 4U);
  planner.updateExecutedPoint(before.path.points[1]);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 2));

  auto shifted_geometry = geometry();
  shifted_geometry.blade_thickness_min += 0.15;
  shifted_geometry.blade_thickness_max += 0.15;
  const auto after = request(&planner, shifted_geometry,
                             cloud(3.25, 0.15), "yellow");
  ASSERT_TRUE(after.valid);
  EXPECT_EQ(planner.executedPointIndex("yellow"), 1);
  for (std::size_t index = 0U; index <= 1U; ++index) {
    expectPointEqual(after.path.points[index], before.path.points[index]);
  }
  expectPointEqual(after.path.points[2], before.path.points[2]);
  expectPointEqual(after.path.points[3], before.path.points[3]);
  EXPECT_GT((after.path.points[5].observation_point -
             before.path.points[5].observation_point).norm(), 0.1);
}

TEST(BladePathPlannerActiveIdentity, ExecutedStillAdvancesNormally) {
  wtb_planning::BladePathPlanner planner;
  const auto path = request(&planner, geometry(), cloud(), "yellow");
  ASSERT_TRUE(path.valid);
  ASSERT_GT(path.path.points.size(), 2U);
  planner.updateExecutedPoint(path.path.points[1]);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 2));

  planner.updateExecutedPoint(path.path.points[2]);
  EXPECT_EQ(planner.executedPointIndex("yellow"), 2);
  ASSERT_TRUE(planner.activePoint().valid);
  EXPECT_EQ(planner.activePoint().point_index, 2);
}

TEST(BladePathPlannerActiveIdentity, ActiveMayAdvanceAheadOfExecuted) {
  wtb_planning::BladePathPlanner planner;
  ASSERT_TRUE(request(&planner, geometry(), cloud(), "yellow").valid);
  planner.updateExecutedPoint("yellow", 0);

  ASSERT_TRUE(planner.updateActivePoint("yellow", 1));
  ASSERT_TRUE(planner.updateActivePoint("yellow", 2));
  EXPECT_EQ(planner.executedPointIndex("yellow"), 0);
  ASSERT_TRUE(planner.activePoint().valid);
  EXPECT_EQ(planner.activePoint().point_index, 2);
}

TEST(BladePathPlannerActiveIdentity, ResetClearsActive) {
  wtb_planning::BladePathPlanner planner;
  ASSERT_TRUE(request(&planner, geometry(), cloud(), "yellow").valid);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 2));

  planner.reset();
  EXPECT_FALSE(planner.activePoint().valid);
  EXPECT_TRUE(planner.activePoint().path_id.empty());
  EXPECT_EQ(planner.activePoint().point_index, -1);
}

TEST(BladePathPlannerActiveIdentity, WrongPathActiveIsRejected) {
  wtb_planning::BladePathPlanner planner;
  ASSERT_TRUE(request(&planner, geometry(), cloud(), "yellow").valid);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 2));

  EXPECT_FALSE(planner.updateActivePoint("red", 3));
  ASSERT_TRUE(planner.activePoint().valid);
  EXPECT_EQ(planner.activePoint().path_id, "yellow");
  EXPECT_EQ(planner.activePoint().point_index, 2);
}

TEST(BladePathPlannerActiveIdentity, ActiveInputDoesNotChangeGeometry) {
  wtb_planning::BladePathPlanner planner;
  const auto before = request(&planner, geometry(), cloud(), "yellow");
  ASSERT_TRUE(before.valid);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 2));

  const auto after = request(&planner, geometry(), cloud(), "yellow");
  ASSERT_TRUE(after.valid);
  expectPathEqual(after.path, before.path);
  EXPECT_EQ(planner.executedPointIndex("yellow"), -1);
}

TEST(BladePathPlannerShortHorizon, ExecutedPrefixRemainsImmutableWithoutActive) {
  wtb_planning::BladePathPlanner planner(densePlannerConfig());
  const auto initial_geometry = geometry();
  const auto before = request(&planner, initial_geometry, cloud(), "yellow");
  ASSERT_TRUE(before.valid) << before.reason;
  ASSERT_GT(before.path.points.size(), 16U);
  planner.updateExecutedPoint(before.path.points[11]);

  const auto realigned_geometry = realignedGeometry(initial_geometry, 0.5);
  planner.acceptGeometryRealignment(realigned_geometry);
  const auto after = request(&planner, realigned_geometry, cloud(3.25, 0.5),
                             "yellow");
  ASSERT_TRUE(after.valid) << after.reason;
  for (std::size_t index = 0U; index <= 11U; ++index) {
    expectPointEqual(after.path.points[index], before.path.points[index]);
  }
  EXPECT_GT((after.path.points[12].flight_point -
             before.path.points[12].flight_point).norm(), 0.4);
}

TEST(BladePathPlannerShortHorizon,
     ActiveAndImmediateSuccessorLockButDistantSuffixRegenerates) {
  auto config = densePlannerConfig();
  config.rolling_inspection_command_lookahead = 0.1;
  wtb_planning::BladePathPlanner planner(config);
  const auto initial_geometry = geometry();
  const auto before = request(&planner, initial_geometry, cloud(), "yellow");
  ASSERT_TRUE(before.valid) << before.reason;
  ASSERT_GT(before.path.points.size(), 16U);
  planner.updateExecutedPoint(before.path.points[11]);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 12));

  const auto realigned_geometry = realignedGeometry(initial_geometry, 0.5);
  planner.acceptGeometryRealignment(realigned_geometry);
  const auto after = request(&planner, realigned_geometry, cloud(3.25, 0.5),
                             "yellow");
  ASSERT_TRUE(after.valid) << after.reason;
  for (std::size_t index = 0U; index <= 13U; ++index) {
    expectPointEqual(after.path.points[index], before.path.points[index]);
  }
  EXPECT_GT((after.path.points[16].flight_point -
             before.path.points[16].flight_point).norm(), 0.4);
  EXPECT_EQ(planner.executedPointIndex("yellow"), 11);
}

TEST(BladePathPlannerShortHorizon, HorizonAdvancesWithAuthoritativeActive) {
  auto config = densePlannerConfig();
  config.rolling_inspection_command_lookahead = 0.1;
  wtb_planning::BladePathPlanner planner(config);
  const auto initial_geometry = geometry();
  const auto initial = request(&planner, initial_geometry, cloud(), "yellow");
  ASSERT_TRUE(initial.valid) << initial.reason;
  ASSERT_GT(initial.path.points.size(), 17U);
  planner.updateExecutedPoint(initial.path.points[11]);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 12));

  const auto first_geometry = realignedGeometry(initial_geometry, 0.5);
  planner.acceptGeometryRealignment(first_geometry);
  const auto first = request(&planner, first_geometry, cloud(3.25, 0.5),
                             "yellow");
  ASSERT_TRUE(first.valid) << first.reason;

  planner.updateExecutedPoint(first.path.points[12]);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 13));
  const auto second_geometry = realignedGeometry(initial_geometry, 1.0);
  planner.acceptGeometryRealignment(second_geometry);
  const auto second = request(&planner, second_geometry, cloud(3.25, 1.0),
                              "yellow");
  ASSERT_TRUE(second.valid) << second.reason;
  for (std::size_t index = 0U; index <= 14U; ++index) {
    expectPointEqual(second.path.points[index], first.path.points[index]);
  }
  EXPECT_GT((second.path.points[17].flight_point -
             first.path.points[17].flight_point).norm(), 0.4);
  EXPECT_EQ(planner.executedPointIndex("yellow"), 12);
}

TEST(BladePathPlannerR5A4,
     RollingCommitFrontierPreservesReleasedSnapshotOnRealignment) {
  wtb_planning::BladePathPlanner planner(r5a4PlannerConfig());
  const auto initial_geometry = geometry(true, 12.0);
  const auto initial = request(&planner, initial_geometry, cloud(12.0), "yellow");
  ASSERT_TRUE(initial.valid) << initial.reason;
  ASSERT_GE(initial.path.points.size(), 14U);
  ASSERT_TRUE(planner.releasePathSnapshot(initial.path));

  ASSERT_TRUE(planner.updateActivePoint("yellow", 11));
  const auto realigned = realignedGeometry(initial_geometry, 0.5);
  planner.acceptGeometryRealignment(realigned);
  const auto after = request(&planner, realigned, cloud(12.0, 0.5), "yellow");
  ASSERT_TRUE(after.valid) << after.reason;
  ASSERT_GE(after.path.points.size(), initial.path.points.size());
  for (std::size_t index = 11U; index < initial.path.points.size(); ++index) {
    expectPointEqual(after.path.points[index], initial.path.points[index]);
  }
}

TEST(BladePathPlannerR5A4, ActiveAdvanceReusesCommittedPointsAndExtendsOnlyNewFrontier) {
  wtb_planning::BladePathPlanner planner(r5a4PlannerConfig());
  const auto initial_geometry = geometry(true, 12.0);
  const auto initial = request(&planner, initial_geometry, cloud(12.0), "yellow");
  ASSERT_TRUE(initial.valid) << initial.reason;
  ASSERT_TRUE(planner.releasePathSnapshot(initial.path));
  ASSERT_TRUE(planner.updateActivePoint("yellow", 11));
  const auto first_geometry = realignedGeometry(initial_geometry, 0.5);
  planner.acceptGeometryRealignment(first_geometry);
  const auto first = request(&planner, first_geometry, cloud(12.0, 0.5), "yellow");
  ASSERT_TRUE(first.valid) << first.reason;
  ASSERT_TRUE(planner.releasePathSnapshot(first.path));

  ASSERT_TRUE(planner.updateActivePoint("yellow", 12));
  const auto second_geometry = realignedGeometry(initial_geometry, 1.0);
  planner.acceptGeometryRealignment(second_geometry);
  const auto second = request(&planner, second_geometry, cloud(12.0, 1.0), "yellow");
  ASSERT_TRUE(second.valid) << second.reason;
  expectPointEqual(second.path.points[12], initial.path.points[12]);
  expectPointEqual(second.path.points[13], initial.path.points[13]);
  expectPointEqual(second.path.points[14], initial.path.points[14]);
}

TEST(BladePathPlannerR5A4, RepeatedRealignmentAndCallbackOrderKeepCommittedIdentity) {
  wtb_planning::BladePathPlanner planner(r5a4PlannerConfig());
  const auto initial_geometry = geometry(true, 12.0);
  const auto initial = request(&planner, initial_geometry, cloud(12.0), "yellow");
  ASSERT_TRUE(initial.valid) << initial.reason;
  ASSERT_TRUE(planner.releasePathSnapshot(initial.path));
  ASSERT_TRUE(planner.updateActivePoint("yellow", 11));
  const auto first_geometry = realignedGeometry(initial_geometry, 0.5);
  planner.acceptGeometryRealignment(first_geometry);
  const auto first = request(&planner, first_geometry, cloud(12.0, 0.5), "yellow");
  ASSERT_TRUE(first.valid) << first.reason;
  ASSERT_TRUE(planner.releasePathSnapshot(first.path));

  const auto second_geometry = realignedGeometry(initial_geometry, 1.0);
  planner.acceptGeometryRealignment(second_geometry);
  const auto second = request(&planner, second_geometry, cloud(12.0, 1.0), "yellow");
  ASSERT_TRUE(second.valid) << second.reason;
  for (std::size_t index = 11U; index <= 13U; ++index) {
    expectPointEqual(second.path.points[index], initial.path.points[index]);
  }

  ASSERT_TRUE(planner.updateActivePoint("yellow", 12));
  const auto third = request(&planner, second_geometry, cloud(12.0, 1.0), "yellow");
  ASSERT_TRUE(third.valid) << third.reason;
  expectPointEqual(third.path.points[13], initial.path.points[13]);
  expectPointEqual(third.path.points[14], second.path.points[14]);
}

TEST(BladePathPlannerR5A4, ExecutedAdvancePrunesOnlyCommittedHistory) {
  wtb_planning::BladePathPlanner planner(r5a4PlannerConfig());
  const auto initial_geometry = geometry(true, 12.0);
  const auto initial = request(&planner, initial_geometry, cloud(12.0), "yellow");
  ASSERT_TRUE(initial.valid) << initial.reason;
  ASSERT_TRUE(planner.releasePathSnapshot(initial.path));
  planner.updateExecutedPoint(initial.path.points[10]);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 11));
  const auto first_geometry = realignedGeometry(initial_geometry, 0.5);
  planner.acceptGeometryRealignment(first_geometry);
  const auto first = request(&planner, first_geometry, cloud(12.0, 0.5), "yellow");
  ASSERT_TRUE(first.valid) << first.reason;
  ASSERT_TRUE(planner.releasePathSnapshot(first.path));

  planner.updateExecutedPoint(first.path.points[11]);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 12));
  const auto second_geometry = realignedGeometry(initial_geometry, 1.0);
  planner.acceptGeometryRealignment(second_geometry);
  const auto second = request(&planner, second_geometry, cloud(12.0, 1.0), "yellow");
  ASSERT_TRUE(second.valid) << second.reason;
  EXPECT_EQ(planner.executedPointIndex("yellow"), 11);
  expectPointEqual(second.path.points[11], first.path.points[11]);
  expectPointEqual(second.path.points[12], initial.path.points[12]);
  expectPointEqual(second.path.points[13], initial.path.points[13]);
  expectPointEqual(second.path.points[14], first.path.points[14]);
  expectPointEqual(second.path.points[15], first.path.points[15]);
}

TEST(BladePathPlannerR5A4, ResetClearsCommitFrontierWithoutChangingExecutedSemantics) {
  wtb_planning::BladePathPlanner planner(r5a4PlannerConfig());
  const auto initial_geometry = geometry(true, 12.0);
  const auto initial = request(&planner, initial_geometry, cloud(12.0), "yellow");
  ASSERT_TRUE(initial.valid) << initial.reason;
  ASSERT_TRUE(planner.updateActivePoint("yellow", 11));
  const auto first_geometry = realignedGeometry(initial_geometry, 0.5);
  planner.acceptGeometryRealignment(first_geometry);
  const auto committed = request(&planner, first_geometry, cloud(12.0, 0.5), "yellow");
  ASSERT_TRUE(committed.valid) << committed.reason;
  expectPointEqual(committed.path.points[13], initial.path.points[13]);

  planner.reset();
  const auto second_geometry = realignedGeometry(initial_geometry, 1.0);
  const auto reset = request(&planner, second_geometry, cloud(12.0, 1.0), "yellow");
  ASSERT_TRUE(reset.valid) << reset.reason;
  EXPECT_FALSE(planner.activePoint().valid);
  EXPECT_EQ(planner.executedPointIndex("yellow"), -1);
  EXPECT_GT((reset.path.points[13].flight_point -
             committed.path.points[13].flight_point).norm(), 0.4);
}

TEST(BladePathPlannerShortHorizon, WrongPathActiveCannotCreateYellowHorizon) {
  wtb_planning::BladePathPlanner planner(densePlannerConfig());
  const auto initial_geometry = geometry();
  const auto yellow = request(&planner, initial_geometry, cloud(), "yellow");
  ASSERT_TRUE(yellow.valid) << yellow.reason;
  ASSERT_GT(yellow.path.points.size(), 13U);
  planner.updateExecutedPoint(yellow.path.points[11]);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 12));

  ASSERT_TRUE(request(&planner, initial_geometry, cloud(), "red").valid);
  EXPECT_FALSE(planner.activePoint().valid);
  ASSERT_TRUE(planner.updateActivePoint("red", 12));
  const auto realigned_geometry = realignedGeometry(initial_geometry, 0.5);
  planner.acceptGeometryRealignment(realigned_geometry);
  const auto after = request(&planner, realigned_geometry, cloud(3.25, 0.5),
                             "yellow");
  ASSERT_TRUE(after.valid) << after.reason;
  EXPECT_FALSE(planner.activePoint().valid);
  for (std::size_t index = 0U; index <= 11U; ++index) {
    expectPointEqual(after.path.points[index], yellow.path.points[index]);
  }
  EXPECT_GT((after.path.points[12].flight_point -
             yellow.path.points[12].flight_point).norm(), 0.4);
}

TEST(BladePathPlannerShortHorizon, ClearActiveReleasesUnexecutedHorizon) {
  auto config = densePlannerConfig();
  config.rolling_inspection_command_lookahead = 0.1;
  wtb_planning::BladePathPlanner planner(config);
  const auto initial_geometry = geometry();
  const auto initial = request(&planner, initial_geometry, cloud(), "yellow");
  ASSERT_TRUE(initial.valid) << initial.reason;
  ASSERT_GE(initial.path.points.size(), 15U);
  planner.updateExecutedPoint(initial.path.points[11]);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 12));

  const auto first_geometry = realignedGeometry(initial_geometry, 0.5);
  planner.acceptGeometryRealignment(first_geometry);
  const auto protected_path = request(
      &planner, first_geometry, cloud(3.25, 0.5), "yellow");
  ASSERT_TRUE(protected_path.valid) << protected_path.reason;
  expectPointEqual(protected_path.path.points[13], initial.path.points[13]);

  planner.clearActivePoint();
  const auto second_geometry = realignedGeometry(initial_geometry, 1.0);
  planner.acceptGeometryRealignment(second_geometry);
  const auto released = request(&planner, second_geometry, cloud(3.25, 1.0),
                                "yellow");
  ASSERT_TRUE(released.valid) << released.reason;
  for (std::size_t index = 0U; index <= 11U; ++index) {
    expectPointEqual(released.path.points[index], initial.path.points[index]);
  }
  EXPECT_GT((released.path.points[13].flight_point -
             protected_path.path.points[13].flight_point).norm(), 0.9);
}

TEST(BladePathPlannerShortHorizon, RealignmentBeforeExecutionRegeneratesAll) {
  const auto initial_geometry = geometry();
  wtb_planning::BladePathPlanner original(densePlannerConfig());
  const auto before = request(&original, initial_geometry, cloud(), "yellow");
  ASSERT_TRUE(before.valid) << before.reason;

  wtb_planning::BladePathPlanner realigned(densePlannerConfig());
  const auto updated_geometry = realignedGeometry(initial_geometry, 0.5);
  realigned.acceptGeometryRealignment(updated_geometry);
  const auto after = request(&realigned, updated_geometry, cloud(3.25, 0.5),
                             "yellow");
  ASSERT_TRUE(after.valid) << after.reason;
  ASSERT_EQ(after.path.points.size(), before.path.points.size());
  for (std::size_t index = 0U; index < after.path.points.size(); ++index) {
    EXPECT_GT((after.path.points[index].flight_point -
               before.path.points[index].flight_point).norm(), 0.4);
  }
}

TEST(BladePathPlannerShortHorizon, MissingActiveIndexFailsInsteadOfFabricating) {
  wtb_planning::BladePathPlanner planner(densePlannerConfig());
  ASSERT_TRUE(request(&planner, geometry(), cloud(), "yellow").valid);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 999));

  const auto result = request(&planner, geometry(), cloud(), "yellow");
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "active point missing from planned path");
}

TEST(BladePathPlannerShortHorizon,
     RealignedSnapshotKeepsExecutorActiveAndSuccessorReconnectable) {
  wtb_planning::BladePathPlanner planner(r5a4PlannerConfig());
  const auto initial_geometry = geometry(true, 12.0);
  const auto initial = request(&planner, initial_geometry, cloud(12.0), "yellow");
  ASSERT_TRUE(initial.valid) << initial.reason;
  ASSERT_GE(initial.path.points.size(), 15U);

  wtb_planning::BladeExecutorConfig executor_config;
  executor_config.continuous_pass_through = false;
  executor_config.check_velocity = false;
  executor_config.check_yaw = false;
  executor_config.point_hold_time = 0.0;
  executor_config.inspection_command_lookahead = 0.0;
  wtb_planning::BladeExecutor executor(executor_config);
  ASSERT_EQ(executor.updateAuthority(yellowAuthority()),
            wtb_planning::AuthorityUpdateResult::ACCEPTED_RESET);
  ASSERT_TRUE(executor.setPath(executorSnapshot(initial.path, 1.0)).accepted);
  for (std::size_t index = 0U; index <= 11U; ++index) {
    wtb_planning::VehicleStateSnapshot vehicle;
    vehicle.frame = "map";
    vehicle.position = initial.path.points[index].flight_point;
    vehicle.velocity = Eigen::Vector3d::Zero();
    vehicle.yaw = 0.0;
    vehicle.stamp = 2.0 + static_cast<double>(index);
    vehicle.valid = true;
    executor.updateVehicle(vehicle);
    const auto output = executor.step(vehicle.stamp);
    ASSERT_TRUE(output.has_executed_feedback) << index;
  }
  EXPECT_EQ(executor.completedIndex("yellow"), 11);

  planner.updateExecutedPoint(initial.path.points[11]);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 12));
  const auto realigned_geometry = realignedGeometry(initial_geometry, 2.5);
  planner.acceptGeometryRealignment(realigned_geometry);
  const auto updated = request(&planner, realigned_geometry,
                               cloud(12.0, 2.5), "yellow");
  ASSERT_TRUE(updated.valid) << updated.reason;
  EXPECT_GT((updated.path.points[16].flight_point -
             initial.path.points[16].flight_point).norm(), 2.0);

  const auto accepted = executor.setPath(executorSnapshot(updated.path, 20.0));
  ASSERT_TRUE(accepted.accepted) << accepted.reason;
  wtb_planning::VehicleStateSnapshot vehicle;
  vehicle.frame = "map";
  vehicle.position = updated.path.points[12].flight_point;
  vehicle.velocity = Eigen::Vector3d::Zero();
  vehicle.yaw = 0.0;
  vehicle.stamp = 21.0;
  vehicle.valid = true;
  executor.updateVehicle(vehicle);
  const auto output = executor.step(vehicle.stamp);
  ASSERT_TRUE(output.has_executed_feedback);
  EXPECT_EQ(output.executed_feedback.logical.point_index, 12);
  EXPECT_FALSE(output.has_fault);
  EXPECT_NE(output.state, wtb_planning::ExecutionState::FAULT);
  ASSERT_TRUE(output.has_active_feedback);
  EXPECT_EQ(output.active_feedback.logical.point_index, 13);
}

TEST(BladePathPlannerR5A4,
     ActiveFrontierPreservesReleasedSnapshotBeforeNextActiveCallback) {
  wtb_planning::BladePathPlanner planner(r5a4PlannerConfig());
  const auto initial_geometry = geometry(true, 20.0);
  const auto initial = request(&planner, initial_geometry, cloud(20.0), "yellow");
  ASSERT_TRUE(initial.valid) << initial.reason;
  ASSERT_GE(initial.path.points.size(), 14U);
  ASSERT_TRUE(planner.releasePathSnapshot(initial.path));

  planner.updateExecutedPoint(initial.path.points[9]);
  ASSERT_TRUE(planner.updateActivePoint("yellow", 10));
  const auto released = request(&planner, initial_geometry, cloud(20.0), "yellow");
  ASSERT_TRUE(released.valid) << released.reason;
  ASSERT_GT(released.path.points.size(), initial.path.points.size());
  ASSERT_TRUE(planner.releasePathSnapshot(released.path));
  const auto first_geometry = realignedGeometry(initial_geometry, 2.5);
  planner.acceptGeometryRealignment(first_geometry);
  const auto first = request(&planner, first_geometry, cloud(20.0, 2.5), "yellow");
  ASSERT_TRUE(first.valid) << first.reason;

  // The executor can still hold the entire previously published rolling
  // snapshot while the planner receives the geometry update.
  ASSERT_GE(first.path.points.size(), released.path.points.size());
  for (std::size_t index = 10U; index < released.path.points.size(); ++index) {
    expectPointEqual(first.path.points[index], released.path.points[index]);
  }

  wtb_planning::BladeExecutorConfig executor_config;
  executor_config.continuous_pass_through = false;
  executor_config.check_velocity = false;
  executor_config.check_yaw = false;
  executor_config.point_hold_time = 0.0;
  executor_config.inspection_command_lookahead = 0.0;
  wtb_planning::BladeExecutor executor(executor_config);
  ASSERT_EQ(executor.updateAuthority(yellowAuthority()),
            wtb_planning::AuthorityUpdateResult::ACCEPTED_RESET);
  ASSERT_TRUE(executor.setPath(executorSnapshot(initial.path, 1.0)).accepted);
  for (std::size_t index = 0U; index <= 9U; ++index) {
    wtb_planning::VehicleStateSnapshot vehicle;
    vehicle.frame = "map";
    vehicle.position = initial.path.points[index].flight_point;
    vehicle.velocity = Eigen::Vector3d::Zero();
    vehicle.yaw = 0.0;
    vehicle.stamp = 2.0 + static_cast<double>(index);
    vehicle.valid = true;
    executor.updateVehicle(vehicle);
    ASSERT_TRUE(executor.step(vehicle.stamp).has_executed_feedback) << index;
  }
  ASSERT_TRUE(executor.setPath(executorSnapshot(released.path, 20.0)).accepted);
  ASSERT_TRUE(executor.setPath(executorSnapshot(first.path, 21.0)).accepted);
  wtb_planning::VehicleStateSnapshot active_vehicle;
  active_vehicle.frame = "map";
  active_vehicle.position = first.path.points[10].flight_point;
  active_vehicle.velocity = Eigen::Vector3d::Zero();
  active_vehicle.yaw = 0.0;
  active_vehicle.stamp = 20.0;
  active_vehicle.valid = true;
  executor.updateVehicle(active_vehicle);
  ASSERT_TRUE(executor.step(active_vehicle.stamp).has_executed_feedback);
  for (std::size_t index = 11U; index + 1U < released.path.points.size(); ++index) {
    wtb_planning::VehicleStateSnapshot next_vehicle;
    next_vehicle.frame = "map";
    next_vehicle.position = first.path.points[index].flight_point;
    next_vehicle.velocity = Eigen::Vector3d::Zero();
    next_vehicle.yaw = 0.0;
    next_vehicle.stamp = 33.0 + static_cast<double>(index);
    next_vehicle.valid = true;
    executor.updateVehicle(next_vehicle);
    const auto output = executor.step(next_vehicle.stamp);
    EXPECT_TRUE(output.has_executed_feedback) << index;
    EXPECT_NE(output.state, wtb_planning::ExecutionState::FAULT) << index;
  }
}

TEST(BladePathPlannerR7,
     YellowRealignmentAtTwelvePointZeroFiveDegreesPreservesCommittedFrontier) {
  wtb_planning::BladePathPlanner planner(densePlannerConfig());
  const auto initial_geometry = geometry(true, 20.0);
  const auto initial = request(&planner, initial_geometry, cloud(20.0), "yellow");
  ASSERT_TRUE(initial.valid) << initial.reason;
  ASSERT_GT(initial.path.points.size(), 27U);
  ASSERT_TRUE(planner.releasePathSnapshot(initial.path));

  for (std::size_t index = 0U; index <= 24U; ++index) {
    planner.updateExecutedPoint(initial.path.points[index]);
  }
  ASSERT_TRUE(planner.updateActivePoint("yellow", 25));
  const auto released = request(&planner, initial_geometry, cloud(20.0), "yellow");
  ASSERT_TRUE(released.valid) << released.reason;
  ASSERT_TRUE(planner.releasePathSnapshot(released.path));

  auto realigned = initial_geometry;
  const double angle = 12.05 * 3.14159265358979323846 / 180.0;
  realigned.u_span = Eigen::Vector3d(std::cos(angle), 0.0, std::sin(angle));
  realigned.u_chord = Eigen::Vector3d::UnitY();
  realigned.u_normal = realigned.u_span.cross(realigned.u_chord).normalized();
  planner.acceptGeometryRealignment(realigned);
  const auto updated = request(&planner, realigned, cloud(20.0), "yellow");
  ASSERT_TRUE(updated.valid) << updated.reason;
  ASSERT_GE(updated.path.points.size(), released.path.points.size());

  for (std::size_t index = 0U; index < released.path.points.size(); ++index) {
    expectPointEqual(updated.path.points[index], released.path.points[index]);
  }
}

TEST(BladePathPlannerR8,
     PurplePublishedLifetimePreservesExecutorIdentityAndLeavesFutureMutable) {
  wtb_planning::BladePathPlanner planner(r5a4PlannerConfig());
  const auto initial_geometry = geometry(true, 20.0);
  const auto initial = request(&planner, initial_geometry, cloud(20.0), "purple");
  ASSERT_TRUE(initial.valid) << initial.reason;
  ASSERT_EQ(initial.path.points.size(), 15U);
  ASSERT_TRUE(planner.releasePathSnapshot(initial.path));

  wtb_planning::BladeExecutorConfig executor_config;
  executor_config.continuous_pass_through = false;
  executor_config.check_velocity = false;
  executor_config.check_yaw = false;
  executor_config.point_hold_time = 0.0;
  executor_config.inspection_command_lookahead = 0.0;
  wtb_planning::BladeExecutor executor(executor_config);
  ASSERT_EQ(executor.updateAuthority(purpleAuthority()),
            wtb_planning::AuthorityUpdateResult::ACCEPTED_RESET);
  ASSERT_TRUE(executor.setPath(executorSnapshot(initial.path, 1.0)).accepted);

  wtb_planning::VehicleStateSnapshot vehicle;
  vehicle.frame = "map";
  vehicle.position = initial.path.points[0].flight_point;
  vehicle.velocity = Eigen::Vector3d::Zero();
  vehicle.yaw = 0.0;
  vehicle.stamp = 2.0;
  vehicle.valid = true;
  executor.updateVehicle(vehicle);
  ASSERT_TRUE(executor.step(vehicle.stamp).has_executed_feedback);
  planner.updateExecutedPoint(initial.path.points[0]);
  ASSERT_TRUE(planner.updateActivePoint("purple", 1));

  const auto before_realign = request(
      &planner, initial_geometry, cloud(20.0), "purple");
  ASSERT_TRUE(before_realign.valid) << before_realign.reason;
  ASSERT_GT(before_realign.path.points.size(), initial.path.points.size());

  auto realigned = initial_geometry;
  const double angle = 12.05 * 3.14159265358979323846 / 180.0;
  realigned.u_span = Eigen::Vector3d(std::cos(angle), 0.0, std::sin(angle));
  realigned.u_chord = Eigen::Vector3d::UnitY();
  realigned.u_normal = realigned.u_span.cross(realigned.u_chord).normalized();
  planner.acceptGeometryRealignment(realigned);
  const auto updated = request(&planner, realigned, cloud(20.0), "purple");
  ASSERT_TRUE(updated.valid) << updated.reason;
  ASSERT_GT(updated.path.points.size(), initial.path.points.size());

  // Completed (0), ACTIVE (1), and every previously published rolling point
  // retain the full identity Executor validates.
  for (std::size_t index = 0U; index < initial.path.points.size(); ++index) {
    expectPointEqual(updated.path.points[index], initial.path.points[index]);
  }
  EXPECT_GT((updated.path.points[initial.path.points.size()].flight_point -
             before_realign.path.points[initial.path.points.size()].flight_point).norm(),
            0.1);

  ASSERT_TRUE(planner.releasePathSnapshot(updated.path));
  const auto accepted = executor.setPath(executorSnapshot(updated.path, 2.0));
  EXPECT_TRUE(accepted.accepted) << accepted.reason;
}

TEST(BladePathPlannerR8, ContextResetClearsPublishedLifetime) {
  wtb_planning::BladePathPlanner planner(r5a4PlannerConfig());
  const auto initial_geometry = geometry(true, 20.0);
  const auto initial = request(&planner, initial_geometry, cloud(20.0), "purple");
  ASSERT_TRUE(initial.valid) << initial.reason;
  ASSERT_TRUE(planner.releasePathSnapshot(initial.path));

  planner.reset();
  auto realigned = initial_geometry;
  const double angle = 12.05 * 3.14159265358979323846 / 180.0;
  realigned.u_span = Eigen::Vector3d(std::cos(angle), 0.0, std::sin(angle));
  realigned.u_chord = Eigen::Vector3d::UnitY();
  realigned.u_normal = realigned.u_span.cross(realigned.u_chord).normalized();
  const auto after_reset = request(&planner, realigned, cloud(20.0), "purple");
  ASSERT_TRUE(after_reset.valid) << after_reset.reason;
  EXPECT_GT((after_reset.path.points.front().flight_point -
             initial.path.points.front().flight_point).norm(), 0.1);
}

TEST(BladePathPlannerCharacterization, ExecutedFeedbackRestoresCachedPointAfterRace) {
  wtb_planning::BladePathPlanner planner;
  const auto initial_geometry = geometry(false, 3.0);
  const auto initial = request(&planner, initial_geometry, cloud(3.0), "yellow");
  ASSERT_TRUE(initial.valid);
  ASSERT_GE(initial.path.points.size(), 3U);

  // Point 2 is still unfinished while the rolling cache is regenerated.
  planner.updateExecutedPoint("yellow", 1);
  auto shifted_geometry = initial_geometry;
  shifted_geometry.blade_thickness_min += 0.15;
  shifted_geometry.blade_thickness_max += 0.15;
  const auto drifted = request(&planner, shifted_geometry, cloud(3.25, 0.15),
                               "yellow");
  ASSERT_TRUE(drifted.valid);
  ASSERT_NE((drifted.path.points[2].observation_point -
             initial.path.points[2].observation_point).norm(), 0.0);

  // The executor reports the identity/geometry from the snapshot it executed.
  planner.updateExecutedPoint(initial.path.points[2]);
  const auto repaired = request(&planner, shifted_geometry,
                                cloud(3.25, 0.15), "yellow");
  ASSERT_TRUE(repaired.valid);
  EXPECT_EQ(repaired.path.points[2].point_index, 2);
  expectVector(repaired.path.points[2].flight_point,
               initial.path.points[2].flight_point);
  expectVector(repaired.path.points[2].observation_point,
               initial.path.points[2].observation_point);
  EXPECT_DOUBLE_EQ(repaired.path.points[2].progress_s,
                   initial.path.points[2].progress_s);
}

TEST(BladePathPlannerCharacterization, FinalizedStablePathRemainsCached) {
  wtb_planning::BladePathPlanner planner;
  const auto rolling = request(&planner, geometry(false, 3.2), cloud(), "purple");
  ASSERT_TRUE(rolling.valid);
  const auto first = request(&planner, geometry(true, 3.2), cloud(), "purple");
  ASSERT_TRUE(first.valid);
  ASSERT_TRUE(first.path.finalized);
  planner.updateExecutedPoint("purple",
                              static_cast<std::int32_t>(first.path.points.size() - 2U));
  auto changed = geometry(true, 3.2);
  const auto second = request(&planner, changed, cloud(3.25, 0.2), "purple");
  ASSERT_TRUE(second.valid);
  ASSERT_EQ(second.path.points.size(), first.path.points.size());
  for (std::size_t index = 0U; index < first.path.points.size(); ++index) {
    expectVector(second.path.points[index].flight_point,
                 first.path.points[index].flight_point);
    expectVector(second.path.points[index].observation_point,
                 first.path.points[index].observation_point);
    EXPECT_DOUBLE_EQ(second.path.points[index].progress_s,
                     first.path.points[index].progress_s);
  }
}

TEST(BladePathPlannerLifecycle,
     ExecutedTransitionSurvivesRealignmentAndRemainsExecutorCompatible) {
  wtb_planning::BladePathPlanner planner;
  const auto initial_geometry = geometry();
  const auto initial_cloud = cloud();
  ASSERT_TRUE(request(&planner, initial_geometry, initial_cloud, "yellow").valid);
  const auto initial = request(
      &planner, initial_geometry, initial_cloud, "transition_yellow_to_red");
  ASSERT_TRUE(initial.valid) << initial.reason;
  ASSERT_GT(initial.path.points.size(), 4U);

  constexpr std::size_t executed_last = 3U;
  for (std::size_t index = 0U; index <= executed_last; ++index) {
    planner.updateExecutedPoint(initial.path.points[index]);
  }
  planner.updateExecutedPoint(initial.path.path_id,
                              static_cast<std::int32_t>(executed_last));

  wtb_planning::BladeExecutorConfig executor_config;
  executor_config.continuous_pass_through = false;
  executor_config.check_velocity = false;
  executor_config.check_yaw = false;
  executor_config.point_hold_time = 0.0;
  executor_config.transition_command_lookahead = 0.0;
  wtb_planning::BladeExecutor executor(executor_config);
  ASSERT_EQ(executor.updateAuthority(transitionAuthority()),
            wtb_planning::AuthorityUpdateResult::ACCEPTED_RESET);
  ASSERT_TRUE(executor.setPath(executorSnapshot(initial.path, 1.0)).accepted);
  for (std::size_t index = 0U; index <= executed_last; ++index) {
    wtb_planning::VehicleStateSnapshot vehicle;
    vehicle.frame = "map";
    vehicle.position = initial.path.points[index].flight_point;
    vehicle.velocity = Eigen::Vector3d::Zero();
    vehicle.yaw = 0.0;
    vehicle.stamp = 2.0 + static_cast<double>(index);
    vehicle.valid = true;
    executor.updateVehicle(vehicle);
    const auto output = executor.step(vehicle.stamp);
    ASSERT_TRUE(output.has_executed_feedback) << index;
    EXPECT_EQ(output.executed_feedback.logical.point_index,
              static_cast<std::int32_t>(index));
  }

  auto realigned_geometry = initial_geometry;
  realigned_geometry.origin += Eigen::Vector3d(0.0, 0.0, 0.2);
  realigned_geometry.blade_thickness_min += 0.2;
  realigned_geometry.blade_thickness_max += 0.2;
  realigned_geometry.flight_thickness_min += 0.2;
  realigned_geometry.flight_thickness_max += 0.2;
  planner.acceptGeometryRealignment(realigned_geometry);
  const auto realigned = request(
      &planner, realigned_geometry, cloud(3.25, 0.2),
      "transition_yellow_to_red");
  ASSERT_TRUE(realigned.valid) << realigned.reason;
  ASSERT_EQ(realigned.path.points.size(), initial.path.points.size());
  for (std::size_t index = 0U; index <= executed_last; ++index) {
    expectPointEqual(realigned.path.points[index], initial.path.points[index]);
  }

  const auto accepted = executor.setPath(executorSnapshot(realigned.path, 2.0));
  EXPECT_TRUE(accepted.accepted) << accepted.reason;
}

TEST(BladePathPlannerLifecycle, RealignmentStillRegeneratesFuturePath) {
  wtb_planning::BladePathPlanner planner;
  const auto initial_geometry = geometry();
  const auto initial_cloud = cloud();
  const auto before = request(&planner, initial_geometry, initial_cloud, "red");
  ASSERT_TRUE(before.valid) << before.reason;
  ASSERT_GT(before.path.points.size(), 3U);

  auto realigned_geometry = initial_geometry;
  realigned_geometry.origin += Eigen::Vector3d(0.0, 0.0, 0.2);
  realigned_geometry.blade_thickness_min += 0.2;
  realigned_geometry.blade_thickness_max += 0.2;
  realigned_geometry.flight_thickness_min += 0.2;
  realigned_geometry.flight_thickness_max += 0.2;
  planner.acceptGeometryRealignment(realigned_geometry);
  const auto after = request(&planner, realigned_geometry, cloud(3.25, 0.2), "red");
  ASSERT_TRUE(after.valid) << after.reason;
  EXPECT_GT((after.path.points[3].observation_point -
             before.path.points[3].observation_point).norm(), 0.1);
}

TEST(BladePathPlannerLifecycle, ResetClearsExecutedTransitionHistory) {
  wtb_planning::BladePathPlanner planner;
  const auto initial_geometry = geometry();
  const auto initial_cloud = cloud();
  ASSERT_TRUE(request(&planner, initial_geometry, initial_cloud, "yellow").valid);
  const auto before = request(
      &planner, initial_geometry, initial_cloud, "transition_yellow_to_red");
  ASSERT_TRUE(before.valid) << before.reason;
  ASSERT_GT(before.path.points.size(), 3U);
  for (std::size_t index = 0U; index <= 3U; ++index) {
    planner.updateExecutedPoint(before.path.points[index]);
  }

  planner.reset();
  auto realigned_geometry = initial_geometry;
  realigned_geometry.origin += Eigen::Vector3d(0.0, 0.0, 0.2);
  realigned_geometry.blade_thickness_min += 0.2;
  realigned_geometry.blade_thickness_max += 0.2;
  realigned_geometry.flight_thickness_min += 0.2;
  realigned_geometry.flight_thickness_max += 0.2;
  planner.acceptGeometryRealignment(realigned_geometry);
  const auto after = request(
      &planner, realigned_geometry, cloud(3.25, 0.2),
      "transition_yellow_to_red");
  ASSERT_TRUE(after.valid) << after.reason;
  ASSERT_GT(after.path.points.size(), 3U);
  EXPECT_GT((after.path.points[3].observation_point -
             before.path.points[3].observation_point).norm(), 0.1);
}

TEST(BladePathPlannerCharacterization, ActiveBezierAndLockedQuarterEllipseMatchOracle) {
  wtb_planning::BladePathPlanner planner;
  const auto blade_geometry = geometry();
  const auto blade_cloud = cloud();
  const auto yellow = request(&planner, blade_geometry, blade_cloud, "yellow");
  ASSERT_TRUE(yellow.valid);
  const auto yellow_to_red = request(
      &planner, blade_geometry, blade_cloud, "transition_yellow_to_red");
  ASSERT_TRUE(yellow_to_red.valid) << yellow_to_red.reason;
  ASSERT_EQ(yellow_to_red.path.points.size(), 14U);
  expectVector(yellow_to_red.path.points.front().flight_point,
               yellow.path.points.back().flight_point);
  expectVector(yellow_to_red.path.points[1].flight_point,
      blade_geometry.origin + Eigen::Vector3d(
          3.2, 0.39654782050754767, 2.2915574872329794), 2.0e-9);
  expectVector(yellow_to_red.path.points[7].flight_point,
      blade_geometry.origin + Eigen::Vector3d(
          3.2, 2.029706814670074, 1.6859758681625376), 2.0e-9);
  expectVector(yellow_to_red.path.points.back().flight_point,
      blade_geometry.origin + Eigen::Vector3d(3.2, 2.6, 0.05));
  EXPECT_NEAR(yellow_to_red.path.points.back().progress_s,
              3.8546240717535865, 2.0e-9);

  wtb_planning::BladePathPlanner return_planner;
  wtb_planning::PathRequest approach;
  approach.path_id = "approach_blade";
  approach.has_transition_start = true;
  approach.transition_start = Eigen::Vector3d(8.0, 20.0, 33.0);
  ASSERT_TRUE(return_planner.plan(blade_geometry, blade_cloud, approach).valid);
  const auto blue = request(&return_planner, blade_geometry, blade_cloud, "blue");
  ASSERT_TRUE(blue.valid);
  auto changed_flight_box = blade_geometry;
  changed_flight_box.flight_width_min = -8.0;
  changed_flight_box.flight_width_max = 8.0;
  changed_flight_box.flight_thickness_min = -7.0;
  changed_flight_box.flight_thickness_max = 7.0;
  const auto returned = request(&return_planner, changed_flight_box,
                                blade_cloud, "return_to_hub_front");
  ASSERT_TRUE(returned.valid) << returned.reason;
  ASSERT_EQ(returned.path.points.size(), 17U);
  expectVector(returned.path.points.front().flight_point,
               blue.path.points.back().flight_point);
  expectVector(returned.path.points[1].flight_point,
      blade_geometry.origin + Eigen::Vector3d(
          0.9299874699145853, -2.493299247914345, 0.3089342789060202),
      2.0e-9);
  expectVector(returned.path.points[8].flight_point,
      blade_geometry.origin + Eigen::Vector3d(
          0.4792547741212644, -1.95032943778844, 2.05606501575452),
      2.0e-9);
  expectVector(returned.path.points.back().flight_point,
               blade_geometry.origin + Eigen::Vector3d(0.0, 0.0, 2.3));
  EXPECT_NEAR(returned.path.points.back().progress_s,
              4.40266099200019, 2.0e-9);
}

TEST(BladePathPlannerCharacterization, InvalidInputsPreserveActiveFallback) {
  wtb_planning::BladePathPlanner planner;
  auto invalid = geometry();
  invalid.valid = false;
  EXPECT_FALSE(request(&planner, invalid, cloud(), "yellow").valid);
  EXPECT_FALSE(request(&planner, geometry(), {}, "yellow").valid);

  wtb_planning::BladeCloud sparse = {
      Eigen::Vector3d(11.0, 19.6, 29.8),
      Eigen::Vector3d(11.0, 20.1, 30.05),
      Eigen::Vector3d(11.0, 20.6, 30.3)};
  const auto fallback = request(&planner, geometry(), sparse, "yellow");
  ASSERT_TRUE(fallback.valid);
  ASSERT_FALSE(fallback.path.points.empty());
  expectVector(fallback.path.points.front().observation_point,
               Eigen::Vector3d(11.0, 20.1, 30.05));
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
