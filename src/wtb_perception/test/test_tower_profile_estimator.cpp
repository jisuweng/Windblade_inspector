#include <gtest/gtest.h>

#include <wtb_perception/tower/tower_profile_estimator.hpp>

#include <Eigen/Core>

#include <cmath>
#include <vector>

namespace {

using wtb_perception::tower::PointVector;
using wtb_perception::tower::TowerProfile;
using wtb_perception::tower::TowerProfileConfig;
using wtb_perception::tower::TowerProfileEstimator;

TEST(TowerProfileEstimatorTest, HelperMathMatchesLegacySemantics) {
  const std::vector<double> projected =
      TowerProfileEstimator::monotoneNonincreasing({2.0, 2.2, 1.8},
                                                    {1.0, 3.0, 1.0});
  ASSERT_EQ(projected.size(), 3U);
  EXPECT_NEAR(projected[0], 2.15, 1.0e-12);
  EXPECT_NEAR(projected[1], 2.15, 1.0e-12);
  EXPECT_NEAR(projected[2], 1.8, 1.0e-12);

  Eigen::Vector2d center;
  double radius = 0.0;
  ASSERT_TRUE(TowerProfileEstimator::circumcircle(
      Eigen::Vector2d(1.0, 0.0), Eigen::Vector2d(0.0, 1.0),
      Eigen::Vector2d(-1.0, 0.0), &center, &radius));
  EXPECT_NEAR(center.norm(), 0.0, 1.0e-12);
  EXPECT_NEAR(radius, 1.0, 1.0e-12);
}

TEST(TowerProfileEstimatorTest, FitsLegacySyntheticTower) {
  TowerProfileConfig config;
  TowerProfileEstimator estimator(config, 7U);

  const Eigen::Vector2d expected_center(2.0, -3.0);
  PointVector points;
  int height_index = 0;
  for (double z = 1.0; z < 30.0; z += 0.5, ++height_index) {
    const double radius = 1.0 + std::exp(-z / 17.0);
    for (int i = 0; i < 70; ++i) {
      const double angle = -1.25 + 2.5 * (static_cast<double>(i) + 0.5) / 70.0;
      points.emplace_back(expected_center.x() + radius * std::cos(angle) +
                              0.02 * std::sin(i * 1.7 + height_index * 0.3),
                          expected_center.y() + radius * std::sin(angle) +
                              0.02 * std::cos(i * 1.3 + height_index * 0.2),
                          z + 0.02 * std::sin(i * 0.7 + height_index));
    }
  }
  for (int i = 0; i < 1500; ++i) {
    const double index = static_cast<double>(i);
    const auto fractional = [](double value) { return value - std::floor(value); };
    points.emplace_back(-8.0 + 16.0 * fractional(index * 0.61803398875),
                        -9.0 + 14.0 * fractional(index * 0.41421356237),
                        0.5 + 29.5 * fractional(index * 0.73205080757));
  }

  TowerProfile profile;
  ASSERT_TRUE(estimator.fit(points, 0.0, &profile));
  EXPECT_LT((profile.center_xy - expected_center).norm(), 0.20)
      << "fitted center: " << profile.center_xy.transpose();
  EXPECT_GE(profile.radii.size(),
            static_cast<std::size_t>(config.min_profile_bins));
  EXPECT_TRUE(std::isfinite(profile.fit_mad));
  EXPECT_TRUE(std::isfinite(profile.center_condition));
}

TEST(TowerProfileTest, InterpolatesOnlyWithinLegacyPredictionLimits) {
  TowerProfileConfig config;
  TowerProfile profile;
  profile.origin_z = 0.0;
  profile.bin_size = 0.5;
  profile.radii = {{0, 2.0}, {2, 1.8}};
  profile.confirmed = {0, 2};

  const auto interpolated = profile.radiusForBin(1, config);
  ASSERT_TRUE(interpolated.valid);
  EXPECT_FALSE(interpolated.confirmed);
  EXPECT_NEAR(interpolated.radius, 1.9, 1.0e-12);

  const auto unavailable = profile.radiusForBin(20, config);
  EXPECT_FALSE(unavailable.valid);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
