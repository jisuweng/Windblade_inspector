#include <gtest/gtest.h>

#include <wtb_perception/tower/tower_profile_tracker.hpp>

#include <Eigen/Core>

#include <cmath>

namespace {

using wtb_perception::tower::PointVector;
using wtb_perception::tower::TowerProfile;
using wtb_perception::tower::TowerProfileConfig;
using wtb_perception::tower::TowerProfileTracker;

TowerProfile makeProfile() {
  TowerProfile profile;
  profile.origin_z = 0.0;
  profile.bin_size = 0.5;
  profile.center_xy = Eigen::Vector2d(2.0, -3.0);
  for (int bin = 0; bin <= 20; ++bin) {
    profile.radii[bin] = 1.5;
    profile.supports[bin] = 30;
    profile.confirmed.insert(bin);
  }
  profile.fit_mad = 0.02;
  profile.center_condition = 2.0;
  return profile;
}

void appendRing(PointVector* points, const TowerProfile& profile, double z,
                double radius, int count) {
  for (int i = 0; i < count; ++i) {
    const double angle = -1.0 + 2.0 * static_cast<double>(i) /
                                   static_cast<double>(std::max(1, count - 1));
    points->emplace_back(profile.center_xy.x() + radius * std::cos(angle),
                         profile.center_xy.y() + radius * std::sin(angle), z);
  }
}

TEST(TowerProfileTrackerTest, ExtendsProfileWithTrackedMeasurement) {
  const TowerProfileConfig config;
  TowerProfile profile = makeProfile();
  TowerProfileTracker tracker(config);
  PointVector points;
  const int new_bin = 21;
  const double z = (new_bin + 0.5) * profile.bin_size;
  appendRing(&points, profile, z, 1.48, 40);

  tracker.track(&profile, points);

  ASSERT_EQ(profile.confirmed.count(new_bin), 1U);
  EXPECT_NEAR(profile.radii.at(new_bin), 1.48, 0.03);
  EXPECT_GE(profile.supports.at(new_bin), config.tracking_min_points);
}

TEST(TowerProfileTrackerTest, ContinuousTowerDoesNotFreeze) {
  const TowerProfileConfig config;
  TowerProfile profile = makeProfile();
  TowerProfileTracker tracker(config);
  const Eigen::Vector3d odom(profile.center_xy.x(), profile.center_xy.y(), 7.5);
  PointVector points;
  for (int bin = 9; bin <= 20; ++bin) {
    appendRing(&points, profile, (bin + 0.5) * profile.bin_size, 1.5, 30);
  }

  for (int frame = 0; frame < config.occlusion_consecutive_frames; ++frame) {
    EXPECT_FALSE(tracker.updateFreezeState(&profile, points, odom));
  }
  EXPECT_FALSE(tracker.status().frozen);
  EXPECT_EQ(tracker.status().signals, 0);
}

TEST(TowerProfileTrackerTest, PersistentLayeredCloudFreezesAndAddsGuidance) {
  const TowerProfileConfig config;
  TowerProfile profile = makeProfile();
  TowerProfileTracker tracker(config);
  const Eigen::Vector3d odom(profile.center_xy.x(), profile.center_xy.y(), 7.5);
  PointVector points;
  for (double offset : {-1.25, -0.75, -0.25, 0.25}) {
    const double z = odom.z() + offset;
    appendRing(&points, profile, z, 1.5, 40);
    appendRing(&points, profile, z, 2.3, 100);
  }

  for (int frame = 0; frame < config.occlusion_consecutive_frames - 1; ++frame) {
    EXPECT_FALSE(tracker.updateFreezeState(&profile, points, odom));
  }
  EXPECT_TRUE(tracker.updateFreezeState(&profile, points, odom));
  EXPECT_TRUE(tracker.status().frozen);
  EXPECT_GE(tracker.status().signals, config.occlusion_required_signals);
  EXPECT_FALSE(profile.guidance_radii.empty());

  const std::size_t confirmed_count = profile.confirmed.size();
  tracker.track(&profile, points);
  EXPECT_EQ(profile.confirmed.size(), confirmed_count);

  tracker.reset();
  EXPECT_FALSE(tracker.status().frozen);
  EXPECT_EQ(tracker.status().occlusion_frames, 0);
}

TEST(TowerProfileTrackerTest, ForcedGuidanceStopsAtRequestedLimit) {
  const TowerProfileConfig config;
  TowerProfile profile = makeProfile();
  TowerProfileTracker tracker(config);
  const double limit_z = 12.2;

  tracker.forceFreeze(&profile, limit_z);

  ASSERT_TRUE(tracker.status().frozen);
  ASSERT_FALSE(profile.guidance_radii.empty());
  EXPECT_LE(profile.guidance_radii.rbegin()->first, profile.binIndex(limit_z));
  EXPECT_EQ(profile.confirmed.size(), 21U);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
