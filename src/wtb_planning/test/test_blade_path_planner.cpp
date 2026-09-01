#include <gtest/gtest.h>

#include <array>
#include <string>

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
