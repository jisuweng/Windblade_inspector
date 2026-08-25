#include <array>
#include <cmath>

#include <gtest/gtest.h>

#include "wtb_perception/blade_rest_angle_estimator.hpp"
#include "wtb_perception/fermat_hub_refinement.hpp"

namespace wp = wtb_perception;
namespace {

constexpr double kPi = 3.14159265358979323846;

Eigen::Vector3d direction(double angle_deg) {
  const double angle = angle_deg * kPi / 180.0;
  return Eigen::Vector3d(0.0, std::sin(angle), -std::cos(angle));
}

TEST(BladeRestAngleEstimator, UsesTowerProjectionAsZeroAxis) {
  wp::BladeRestAngleInput input;
  input.hub = Eigen::Vector3d(0.0, 0.0, 10.0);
  input.normal = Eigen::Vector3d::UnitX();
  input.tower_reference_available = true;
  input.tower_reference = Eigen::Vector3d::Zero();
  input.directions = {{direction(150.0), direction(270.0), direction(30.0)}};

  const wp::BladeRestAngleResult result =
      wp::BladeRestAngleEstimator().estimate(input);
  ASSERT_TRUE(result.success) << result.reason;
  EXPECT_FALSE(result.degraded);
  EXPECT_EQ(result.axis_source, "tower_projection");
  EXPECT_NEAR(result.angles_deg[0], 30.0, 1.0e-9);
  EXPECT_NEAR(result.angles_deg[1], 150.0, 1.0e-9);
  EXPECT_NEAR(result.angles_deg[2], 270.0, 1.0e-9);
  EXPECT_NEAR(result.restAngleDeg(), 30.0, 1.0e-9);
}

TEST(BladeRestAngleEstimator, RejectsMissingTowerReferenceByDefault) {
  wp::BladeRestAngleInput input;
  input.hub = Eigen::Vector3d::Zero();
  input.normal = Eigen::Vector3d::UnitX();
  input.directions = {{direction(0.0), direction(120.0), direction(240.0)}};
  const wp::BladeRestAngleResult result =
      wp::BladeRestAngleEstimator().estimate(input);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.reason, "塔筒参考点不可用");
}

TEST(FermatHubRefinement, FindsStrictFermatPointOfEquilateralTriangle) {
  const double root_three = std::sqrt(3.0);
  const std::array<Eigen::Vector2d, 3> triangle{{
      Eigen::Vector2d(0.0, 1.0),
      Eigen::Vector2d(-0.5 * root_three, -0.5),
      Eigen::Vector2d(0.5 * root_three, -0.5)}};
  Eigen::Vector2d fermat;
  std::string reason;
  ASSERT_TRUE(wp::FermatHubRefinement::strictFermatPoint(
      triangle, &fermat, &reason)) << reason;
  EXPECT_NEAR(fermat.x(), 0.0, 1.0e-12);
  EXPECT_NEAR(fermat.y(), 0.0, 1.0e-12);
}

TEST(FermatHubRefinement, AlignsPermutedStableDirections) {
  wp::FermatRefinementConfig config;
  config.convergence_angle_deg = 0.2;
  config.hub_convergence_voxels = 2.0;
  config.normal_convergence_deg = 0.2;
  wp::FermatHubRefinement refinement(config);
  wp::FermatRefinementResult previous;
  previous.success = true;
  previous.fermat_hub = Eigen::Vector3d(1.0, 2.0, 3.0);
  previous.normal = Eigen::Vector3d::UnitX();
  previous.ring_radius_m = 10.0;
  previous.directions = {{direction(0.0), direction(120.0), direction(240.0)}};
  previous.bri_centers = previous.directions;
  wp::FermatRefinementResult current = previous;
  current.directions = {{previous.directions[2], previous.directions[0],
                         previous.directions[1]}};
  current.bri_centers = current.directions;

  const wp::FermatConvergenceMetrics metrics =
      refinement.alignAndCheck(&current, previous);
  EXPECT_TRUE(metrics.converged);
  for (std::size_t index = 0; index < 3; ++index) {
    EXPECT_NEAR((current.directions[index] - previous.directions[index]).norm(),
                0.0, 1.0e-12);
  }
}

TEST(FermatHubRefinement, EnforcesRequiredColoredFrontReference) {
  wp::FermatRefinementConfig config;
  config.validate_front_directions = true;
  config.require_front_direction_reference = true;
  wp::FermatHubRefinement refinement(config);
  wp::FermatRefinementInput input;
  input.coarse_normal = Eigen::Vector3d::UnitX();
  input.plane_reference = Eigen::Vector3d::Zero();
  input.search_origin = Eigen::Vector3d(5.0, 0.0, 0.0);
  const wp::FermatRefinementResult result = refinement.refine(input);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.reason,
            "three colored front-stage blade directions are unavailable");
}

TEST(FermatRefinementFsm, RequiresFreshMapAfterCoarseGeometry) {
  wp::FermatFsmConfig config;
  config.require_climb_stop = false;
  wp::FermatRefinementFsm fsm(config);
  wp::FermatFsmContext context;
  context.now_s = 1.0;
  context.coarse_inputs_ready = true;
  context.map_revision = 7;
  context.map_stamp_s = 1.0;
  wp::FermatFsmUpdate update = fsm.update(context);
  EXPECT_TRUE(update.capture_search_origin);
  EXPECT_EQ(fsm.snapshot().phase, wp::FermatPhase::WAIT_NEW_OCCUPANCY_MAP);

  context.now_s = 2.0;
  update = fsm.update(context);
  EXPECT_FALSE(update.run_search);
  context.map_revision = 8;
  context.map_stamp_s = 2.0;
  update = fsm.update(context);
  EXPECT_TRUE(update.run_search);
  EXPECT_EQ(fsm.snapshot().phase, wp::FermatPhase::SEARCHING_BRI);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
