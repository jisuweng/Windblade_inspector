#include <gtest/gtest.h>

#include <wtb_perception/tower/tower_profile_estimator.hpp>

#include <Eigen/Core>

#include <cmath>
#include <random>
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
  TowerProfileEstimator estimator(config, 123U);
  std::mt19937 random(123U);
  std::uniform_real_distribution<double> angle_distribution(-1.25, 1.25);
  std::uniform_real_distribution<double> outlier_x(-8.0, 8.0);
  std::uniform_real_distribution<double> outlier_y(-9.0, 5.0);
  std::uniform_real_distribution<double> outlier_z(0.5, 30.0);
  std::normal_distribution<double> xy_noise(0.0, 0.025);
  std::normal_distribution<double> z_noise(0.0, 0.025);

  const Eigen::Vector2d expected_center(2.0, -3.0);
  PointVector points;
  for (double z = 1.0; z < 30.0; z += 0.5) {
    const double radius = 1.0 + std::exp(-z / 17.0);
    for (int i = 0; i < 70; ++i) {
      const double angle = angle_distribution(random);
      points.emplace_back(expected_center.x() + radius * std::cos(angle) +
                              xy_noise(random),
                          expected_center.y() + radius * std::sin(angle) +
                              xy_noise(random),
                          z + z_noise(random));
    }
  }
  for (int i = 0; i < 1500; ++i) {
    points.emplace_back(outlier_x(random), outlier_y(random), outlier_z(random));
  }

  TowerProfile profile;
  ASSERT_TRUE(estimator.fit(points, 0.0, &profile));
  EXPECT_LT((profile.center_xy - expected_center).norm(), 0.20);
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
