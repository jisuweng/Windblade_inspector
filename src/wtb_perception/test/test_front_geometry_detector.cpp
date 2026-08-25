#include <gtest/gtest.h>

#include "wtb_perception/front_geometry_detector.hpp"

namespace wp = wtb_perception;

namespace {

wp::FrontGeometryObservation observation(const double stamp,
                                         const bool candidate = true,
                                         const double z = 80.0) {
  wp::FrontGeometryObservation value;
  value.stamp_s = stamp;
  value.candidate = candidate;
  value.confidence = 0.9;
  value.hub = Eigen::Vector3d(1.0, 2.0, z);
  value.normal = Eigen::Vector3d(0.0, 1.0, 0.0);
  value.reason = "synthetic";
  return value;
}

TEST(FrontGeometryDetector, RequiresCurrentValidFiveFrameConfirmation) {
  wp::FrontGeometryDetector detector;
  for (int index = 0; index < 4; ++index) {
    EXPECT_FALSE(detector.update(observation(index), 79.2));
  }
  EXPECT_TRUE(detector.update(observation(4.0, true, 80.1), 79.2));
  EXPECT_TRUE(detector.status().latched);
  EXPECT_NEAR(detector.status().representative_hub.z(), 80.0, 1.0e-9);
}

TEST(FrontGeometryDetector, RejectsInvalidCurrentObservation) {
  wp::FrontGeometryDetector detector;
  for (int index = 0; index < 4; ++index) {
    EXPECT_FALSE(detector.update(observation(index), 79.5));
  }
  EXPECT_FALSE(detector.update(observation(4.0, false), 79.5));
  EXPECT_FALSE(detector.status().latched);
  EXPECT_EQ(detector.status().reason, "current_front_geometry_rejected");
}

TEST(FrontGeometryDetector, ProximityGateBlocksEarlyStop) {
  wp::FrontGeometryDetector detector;
  for (int index = 0; index < 5; ++index) {
    EXPECT_FALSE(detector.update(observation(index), 78.9));
  }
  EXPECT_TRUE(detector.status().geometry_confirmed);
  EXPECT_FALSE(detector.status().latched);
  EXPECT_EQ(detector.status().reason, "approaching_locked_hub");
  EXPECT_TRUE(detector.update(observation(5.0, false), 79.1));
  EXPECT_TRUE(detector.status().latched);
}

TEST(FrontGeometryDetector, DuplicateStampDoesNotAddVote) {
  wp::FrontGeometryDetector detector;
  for (int index = 0; index < 4; ++index) {
    EXPECT_FALSE(detector.update(observation(index), 79.5));
  }
  EXPECT_FALSE(detector.update(observation(3.0), 79.5));
  EXPECT_FALSE(detector.status().latched);
  EXPECT_EQ(detector.historySize(), 4U);
  EXPECT_EQ(detector.status().reason, "duplicate_cloud_stamp");
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
