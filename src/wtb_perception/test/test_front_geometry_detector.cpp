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
  EXPECT_EQ(detector.status().reason, "approaching_locked_hub_by=1.100_m");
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

TEST(FrontGeometryDetector, NeutralEmptyInputNeedsNoRosAdapter) {
  wp::FrontGeometryDetector detector;
  wp::FrontGeometryInput input;
  input.stamp_s = 12.5;
  const wp::FrontGeometryObservation result = detector.observe(input);
  EXPECT_FALSE(result.candidate);
  EXPECT_EQ(result.reason, "insufficient_points:0");
  EXPECT_FALSE(result.hub.array().isFinite().all());
}

TEST(FrontGeometryDetector, ResetAndRepeatedInputAreOwnedByCore) {
  wp::FrontGeometryDetector detector;
  for (int index = 0; index < 3; ++index) {
    EXPECT_FALSE(detector.update(observation(index), 79.5));
  }
  detector.reset("waiting_for_TOWER_CLIMB");
  EXPECT_EQ(detector.historySize(), 0U);
  EXPECT_FALSE(detector.status().geometry_confirmed);
  EXPECT_EQ(detector.status().reason, "waiting_for_TOWER_CLIMB");

  for (int index = 10; index < 15; ++index) {
    EXPECT_FALSE(detector.update(observation(index), 78.9));
  }
  EXPECT_TRUE(detector.status().geometry_confirmed);
  EXPECT_TRUE(detector.update(observation(15.0, false), 79.1));
  EXPECT_TRUE(detector.status().latched);
  EXPECT_TRUE(detector.update(observation(15.0, false), 0.0));
  EXPECT_EQ(detector.status().reason,
            "confirmed_front_geometry_and_proximity");
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
