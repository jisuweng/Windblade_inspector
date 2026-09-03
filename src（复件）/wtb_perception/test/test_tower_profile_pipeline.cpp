#include <gtest/gtest.h>

#include <wtb_perception/tower/tower_profile_pipeline.hpp>

#include <Eigen/Core>

#include <cmath>

namespace {

using wtb_perception::tower::PointVector;
using wtb_perception::tower::TowerPipelineConfig;
using wtb_perception::tower::TowerProfilePipeline;

PointVector deterministicTower() {
  const Eigen::Vector2d center(2.0, -3.0);
  PointVector points;
  int height_index = 0;
  for (double z = 1.0; z < 30.0; z += 0.5, ++height_index) {
    const double radius = 1.0 + std::exp(-z / 17.0);
    for (int i = 0; i < 70; ++i) {
      const double angle = -1.25 + 2.5 * (static_cast<double>(i) + 0.5) / 70.0;
      points.emplace_back(center.x() + radius * std::cos(angle) +
                              0.02 * std::sin(i * 1.7 + height_index * 0.3),
                          center.y() + radius * std::sin(angle) +
                              0.02 * std::cos(i * 1.3 + height_index * 0.2),
                          z + 0.02 * std::sin(i * 0.7 + height_index));
    }
  }
  return points;
}

TEST(TowerProfilePipelineTest, HoldsFilteredOutputUntilModelIsReady) {
  TowerPipelineConfig config;
  config.bootstrap_min_frames = 15;
  TowerProfilePipeline pipeline(config);
  pipeline.initializeOdometry(0.0);
  const PointVector points = {Eigen::Vector3d(2.0, -1.5, 1.0)};

  const auto output =
      pipeline.process(points, Eigen::Vector3d::Zero(), 1.0);

  EXPECT_FALSE(output.model_ready);
  EXPECT_TRUE(output.removal_mask.empty());
  EXPECT_EQ(pipeline.state(), "COLLECTING_BOOTSTRAP");
}

TEST(TowerProfilePipelineTest, BuildsFiltersAndFreezesWithoutRos) {
  TowerPipelineConfig config;
  config.bootstrap_min_frames = 1;
  config.stable_fit_count = 1;
  config.fit_interval = 0.0;
  TowerProfilePipeline pipeline(config, 7U, 17U);
  pipeline.initializeOdometry(0.0);
  const PointVector points = deterministicTower();
  const Eigen::Vector3d odom(0.0, 0.0, 5.0);

  const auto output = pipeline.process(points, odom, 1.0);

  ASSERT_TRUE(output.model_ready);
  ASSERT_NE(pipeline.model(), nullptr);
  EXPECT_EQ(output.removal_mask.size(), points.size());
  EXPECT_LT((pipeline.model()->center_xy - Eigen::Vector2d(2.0, -3.0)).norm(),
            0.20);

  pipeline.setHubHeight(35.0);
  pipeline.requestStop(30.0);
  EXPECT_TRUE(pipeline.trackingStatus().frozen);
  EXPECT_EQ(pipeline.state(), "TOWER_FROZEN");
  ASSERT_FALSE(pipeline.model()->guidance_radii.empty());
  EXPECT_LE(pipeline.model()->guidance_radii.rbegin()->first,
            pipeline.model()->binIndex(35.0));
}

TEST(TowerProfilePipelineTest, ResetClearsBusinessState) {
  TowerPipelineConfig config;
  TowerProfilePipeline pipeline(config);
  pipeline.initializeOdometry(2.0);
  pipeline.setHubHeight(70.0);
  pipeline.requestStop(60.0);

  pipeline.reset();

  EXPECT_EQ(pipeline.state(), "WAITING_ODOM");
  EXPECT_EQ(pipeline.model(), nullptr);
  EXPECT_EQ(pipeline.bootstrapFrames(), 0);
  EXPECT_FALSE(pipeline.stopRequested());
  EXPECT_FALSE(pipeline.trackingStatus().frozen);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
