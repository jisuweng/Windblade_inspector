#include <gtest/gtest.h>

#include <wtb_perception/tower/tower_cloud_filter.hpp>

#include <Eigen/Core>

namespace {

using wtb_perception::tower::PointVector;
using wtb_perception::tower::TowerCloudFilter;
using wtb_perception::tower::TowerProfile;
using wtb_perception::tower::TowerProfileConfig;

TowerProfile profileForFiltering() {
  TowerProfile profile;
  profile.origin_z = 0.0;
  profile.bin_size = 0.5;
  profile.center_xy = Eigen::Vector2d(2.0, -3.0);
  profile.radii = {{10, 1.5}, {12, 1.4}};
  profile.supports = {{10, 30}, {12, 30}};
  profile.confirmed = {10, 12};
  return profile;
}

TEST(TowerCloudFilterTest, ShellModePreservesInteriorOverlap) {
  TowerProfileConfig config;
  config.remove_solid_tower = false;
  const TowerProfile profile = profileForFiltering();
  const double z = 5.25;
  const PointVector points = {
      Eigen::Vector3d(3.5, -3.0, z),
      Eigen::Vector3d(2.375, -3.0, z),
      Eigen::Vector3d(4.5, -3.0, z),
  };

  const std::vector<bool> mask =
      TowerCloudFilter(config).removalMask(&profile, points);

  ASSERT_EQ(mask.size(), 3U);
  EXPECT_TRUE(mask[0]);
  EXPECT_FALSE(mask[1]);
  EXPECT_FALSE(mask[2]);
}

TEST(TowerCloudFilterTest, SolidModeRemovesTowerInterior) {
  TowerProfileConfig config;
  config.remove_solid_tower = true;
  const TowerProfile profile = profileForFiltering();
  const double z = 5.25;
  const PointVector points = {
      Eigen::Vector3d(3.5, -3.0, z),
      Eigen::Vector3d(2.375, -3.0, z),
      Eigen::Vector3d(4.5, -3.0, z),
  };

  const std::vector<bool> mask =
      TowerCloudFilter(config).removalMask(&profile, points);

  ASSERT_EQ(mask.size(), 3U);
  EXPECT_TRUE(mask[0]);
  EXPECT_TRUE(mask[1]);
  EXPECT_FALSE(mask[2]);
}

TEST(TowerCloudFilterTest, PredictedBinUsesNarrowerMargins) {
  TowerProfileConfig config;
  config.remove_solid_tower = false;
  const TowerProfile profile = profileForFiltering();
  const double predicted_radius = 1.45;
  const double z = 5.75;
  const PointVector points = {
      Eigen::Vector3d(2.0 + predicted_radius - 0.17, -3.0, z),
      Eigen::Vector3d(2.0 + predicted_radius - 0.20, -3.0, z),
      Eigen::Vector3d(2.0 + predicted_radius + 0.14, -3.0, z),
      Eigen::Vector3d(2.0 + predicted_radius + 0.17, -3.0, z),
  };

  const std::vector<bool> mask =
      TowerCloudFilter(config).removalMask(&profile, points);

  ASSERT_EQ(mask.size(), 4U);
  EXPECT_TRUE(mask[0]);
  EXPECT_FALSE(mask[1]);
  EXPECT_TRUE(mask[2]);
  EXPECT_FALSE(mask[3]);
}

TEST(TowerCloudFilterTest, MissingModelOrProfileBinRemovesNothing) {
  const TowerProfileConfig config;
  const TowerProfile profile = profileForFiltering();
  const PointVector points = {Eigen::Vector3d(2.0, -3.0, 100.0)};

  EXPECT_FALSE(TowerCloudFilter(config).removalMask(nullptr, points)[0]);
  EXPECT_FALSE(TowerCloudFilter(config).removalMask(&profile, points)[0]);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
