#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <wtb_perception/blade/blade_bbox_tracker.hpp>

namespace wtb_perception {
namespace {

constexpr double kTolerance = 1.0e-12;

BladeBBoxTrackerConfig config() {
  return BladeBBoxTrackerConfig();
}

BladePointCloud initialCloud() {
  return {{0.1, -0.2, -0.1},
          {0.3, 0.0, 0.0},
          {0.5, 0.2, 0.1},
          {0.7, 0.1, -0.05},
          {0.9, -0.1, 0.05}};
}

BladeCloudUpdate updateInput() {
  BladeCloudUpdate update;
  update.blade_id = 1;
  update.uav_position = Eigen::Vector3d::Zero();
  update.origin = Eigen::Vector3d::Zero();
  update.u_span = Eigen::Vector3d::UnitX();
  update.u_chord = Eigen::Vector3d::UnitY();
  update.u_normal = Eigen::Vector3d::UnitZ();
  update.frame_id = "map";
  update.stamp = TimeStamp{1U, 2U};
  return update;
}

void expectNear(double actual, double expected) {
  EXPECT_NEAR(actual, expected, kTolerance);
}

void expectVector(const Eigen::Vector3d& actual,
                  const Eigen::Vector3d& expected) {
  expectNear(actual.x(), expected.x());
  expectNear(actual.y(), expected.y());
  expectNear(actual.z(), expected.z());
}

TEST(BladeBBoxTrackerCharacterization, ResetEmptyAndInsufficientBootstrap) {
  BladeBBoxTrackerConfig cfg = config();
  cfg.initial_accumulation_duration = 1.0;
  BladeBBoxTracker tracker(cfg);
  const BladeGeometry empty = tracker.geometry();
  EXPECT_FALSE(empty.valid);
  EXPECT_FALSE(empty.stable);
  EXPECT_FALSE(empty.frozen);
  EXPECT_EQ(empty.status, "BUILDING");
  EXPECT_TRUE(tracker.accumulatedCloud().empty());

  BladeCloudUpdate update = updateInput();
  update.stamp_seconds = 0.0;
  EXPECT_FALSE(tracker.updateCloud(initialCloud(), update).valid);
  EXPECT_TRUE(tracker.accumulatedCloud().empty());
  update.stamp_seconds = 0.5;
  EXPECT_FALSE(tracker.updateCloud(initialCloud(), update).valid);
  update.stamp_seconds = 1.0;
  EXPECT_TRUE(tracker.updateCloud(initialCloud(), update).valid);

  tracker.reset();
  EXPECT_EQ(tracker.geometry().blade_id, 1);
  EXPECT_FALSE(tracker.geometry().valid);
  EXPECT_TRUE(tracker.accumulatedCloud().empty());
}

TEST(BladeBBoxTrackerCharacterization,
     InitializationMatchesPythonGeometryAndCloud) {
  BladeBBoxTracker tracker(config());
  const BladeGeometry geometry =
      tracker.updateCloud(initialCloud(), updateInput());
  ASSERT_TRUE(geometry.valid);
  EXPECT_EQ(geometry.frame_id, "map");
  EXPECT_EQ(geometry.stamp.sec, 1U);
  EXPECT_EQ(geometry.stamp.nsec, 2U);
  expectVector(geometry.origin, Eigen::Vector3d::Zero());
  expectVector(geometry.u_span, Eigen::Vector3d::UnitX());
  expectVector(geometry.u_chord, Eigen::Vector3d::UnitY());
  expectVector(geometry.u_normal, Eigen::Vector3d::UnitZ());
  expectNear(geometry.s_min, 0.0);
  expectNear(geometry.s_max, 0.884);
  expectNear(geometry.blade_width_min, -0.192);
  expectNear(geometry.blade_width_max, 0.192);
  expectNear(geometry.blade_thickness_min, -0.096);
  expectNear(geometry.blade_thickness_max, 0.096);
  expectNear(geometry.flight_width_min, -1.92);
  expectNear(geometry.flight_width_max, 1.92);
  expectNear(geometry.flight_thickness_min, -0.96);
  expectNear(geometry.flight_thickness_max, 0.96);
  ASSERT_EQ(tracker.accumulatedCloud().size(), 4U);
  expectVector(tracker.accumulatedCloud().front(),
               Eigen::Vector3d(0.1, -0.2, -0.1));
  expectVector(tracker.accumulatedCloud().back(),
               Eigen::Vector3d(0.7, 0.1, -0.05));
}

TEST(BladeBBoxTrackerCharacterization,
     FrontierSmoothingCrossBoundsAndFlightLockMatchPython) {
  BladeBBoxTracker tracker(config());
  BladeCloudUpdate update = updateInput();
  tracker.updateCloud(initialCloud(), update);
  std::array<double, 4> locked;
  ASSERT_TRUE(tracker.lockFlightBounds(&locked));

  update.stamp = TimeStamp{2U, 3U};
  BladeGeometry geometry = tracker.updateCloud(
      {{0.95, 0.0, 0.0}, {1.2, 0.0, 0.0}, {1.6, 0.0, 0.0}}, update);
  expectNear(geometry.s_max, 1.242);
  update.stamp = TimeStamp{3U, 4U};
  geometry = tracker.updateCloud(
      {{1.61, 0.0, 0.0}, {2.0, 0.0, 0.0}}, update);
  expectNear(geometry.s_max, 1.4946666666666666);
  update.stamp = TimeStamp{4U, 5U};
  geometry = tracker.updateCloud(
      {{2.01, 0.0, 0.0}, {2.4, 0.0, 0.0}}, update);
  expectNear(geometry.s_max, 2.0);
  EXPECT_EQ(geometry.last_extension_stamp.sec, 4U);
  EXPECT_EQ(geometry.last_extension_stamp.nsec, 5U);

  // The E3 Python oracle does not refit cross bounds during incremental growth.
  expectNear(geometry.blade_width_min, -0.192);
  expectNear(geometry.blade_width_max, 0.192);
  expectNear(geometry.blade_thickness_min, -0.096);
  expectNear(geometry.blade_thickness_max, 0.096);
  expectNear(geometry.flight_width_min, locked[0]);
  expectNear(geometry.flight_width_max, locked[1]);
  expectNear(geometry.flight_thickness_min, locked[2]);
  expectNear(geometry.flight_thickness_max, locked[3]);
}

TEST(BladeBBoxTrackerCharacterization,
     FinishFreezeUnfreezeAndBladeSwitchHaveDistinctLifecycles) {
  BladeBBoxTracker tracker(config());
  BladeCloudUpdate update = updateInput();
  tracker.updateCloud(initialCloud(), update);
  update.uav_position = Eigen::Vector3d(2.0, 0.0, 0.0);
  for (int frame = 0; frame < 2; ++frame) {
    EXPECT_EQ(tracker.updateCloud({{0.5, 0.0, 0.0}}, update).status,
              "BUILDING");
  }
  const BladeGeometry finished =
      tracker.updateCloud({{0.5, 0.0, 0.0}}, update);
  EXPECT_EQ(finished.status, "FINISHED");
  EXPECT_TRUE(finished.stable);
  EXPECT_FALSE(finished.frozen);

  const TimeStamp freeze_stamp{9U, 10U};
  EXPECT_TRUE(tracker.freeze(true, &freeze_stamp));
  EXPECT_TRUE(tracker.geometry().frozen);
  EXPECT_EQ(tracker.geometry().stamp.sec, 9U);
  EXPECT_TRUE(tracker.freeze(false));
  EXPECT_EQ(tracker.geometry().status, "BUILDING");
  EXPECT_FALSE(tracker.geometry().stable);

  tracker.startBlade(2);
  const BladeGeometry switched = tracker.geometry();
  EXPECT_EQ(switched.blade_id, 2);
  EXPECT_FALSE(switched.valid);
  EXPECT_FALSE(switched.frozen);
  EXPECT_TRUE(tracker.accumulatedCloud().empty());
  EXPECT_FALSE(tracker.freeze(true));
}

TEST(BladeBBoxTrackerCharacterization,
     ProgressiveAndFinalYellowCorrectionMatchPython) {
  BladeBBoxTracker tracker(config());
  tracker.updateCloud(initialCloud(), updateInput());
  const double radians = 30.0 * 3.14159265358979323846 / 180.0;
  const Eigen::Vector3d direction(std::cos(radians), std::sin(radians), 0.0);
  EXPECT_FALSE(tracker.updateActiveObservation(
      2, 2.0 * direction, " YELLOW ").corrected);
  EXPECT_FALSE(tracker.updateActiveObservation(
      0, Eigen::Vector3d::Zero(), "yellow").corrected);
  const YellowCorrectionResult progressive = tracker.updateActiveObservation(
      1, direction, "yellow", false, true);
  ASSERT_TRUE(progressive.corrected) << progressive.detail;
  BladeGeometry geometry = tracker.geometry();
  expectVector(geometry.u_span,
               Eigen::Vector3d(0.9659258262890682,
                               0.25881904510252074, 0.0));
  expectVector(geometry.u_chord,
               Eigen::Vector3d(-0.2588190451025208,
                               0.9659258262890683, 0.0));
  expectNear(geometry.s_min, 0.0);
  expectNear(geometry.s_max, 0.884);

  const YellowCorrectionResult final =
      tracker.correctFromYellowObservations(true, false);
  ASSERT_TRUE(final.corrected) << final.detail;
  geometry = tracker.geometry();
  expectVector(geometry.u_span,
               Eigen::Vector3d(0.8660254037844387,
                               0.4999999999999999, 0.0));
  expectVector(geometry.u_chord,
               Eigen::Vector3d(-0.4999999999999999,
                               0.8660254037844387, 0.0));
  expectVector(geometry.u_normal, Eigen::Vector3d::UnitZ());
  expectNear(geometry.s_min, 0.04);
  expectNear(geometry.s_max, 1.96);
  expectNear(geometry.flight_width_min, -1.92);
  expectNear(geometry.flight_width_max, 1.92);
  ASSERT_EQ(tracker.accumulatedCloud().size(), 3U);
  expectVector(tracker.accumulatedCloud().front(),
               Eigen::Vector3d(0.3, 0.0, 0.0));
  expectVector(tracker.accumulatedCloud().back(),
               Eigen::Vector3d(0.7, 0.1, -0.05));
  EXPECT_FALSE(tracker.correctFromYellowObservations(true, false).corrected);
}

TEST(BladeBBoxTrackerCharacterization,
     VoxelFirstPointAndDeterministicLimitMatchPython) {
  BladeBBoxTrackerConfig cfg = config();
  cfg.accumulated_voxel_size = 0.5;
  cfg.max_accumulated_points = 3U;
  cfg.initial_min_points = 1U;
  cfg.root_s_max = 2.0;
  BladeBBoxTracker tracker(cfg);
  const BladeGeometry geometry = tracker.updateCloud(
      {{0.1, 0.1, 0.1},
       {0.2, 0.2, 0.2},
       {0.6, 0.1, 0.1},
       {1.1, 0.1, 0.1},
       {1.6, 0.1, 0.1}},
      updateInput());
  ASSERT_TRUE(geometry.valid);
  expectNear(geometry.s_max, 1.56);
  ASSERT_EQ(tracker.accumulatedCloud().size(), 2U);
  expectVector(tracker.accumulatedCloud()[0],
               Eigen::Vector3d(0.1, 0.1, 0.1));
  expectVector(tracker.accumulatedCloud()[1],
               Eigen::Vector3d(0.6, 0.1, 0.1));
}

TEST(BladeBBoxTrackerCharacterization, InvalidInputsPreservePythonBehavior) {
  BladeBBoxTracker tracker(config());
  BladeCloudUpdate update = updateInput();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(tracker.updateCloud({{nan, 0.0, 0.0}}, update).valid);
  update.u_span.setZero();
  EXPECT_FALSE(tracker.updateCloud(initialCloud(), update).valid);
  EXPECT_FALSE(tracker.updateActiveObservation(
      0, Eigen::Vector3d::Zero(), "red").corrected);
}

}  // namespace
}  // namespace wtb_perception

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
