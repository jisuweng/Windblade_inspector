#include <gtest/gtest.h>

#include <Eigen/Core>

#include "wtb_control/control_math.hpp"
#include "wtb_control/controller_utils.hpp"
#include "wtb_control/pid.hpp"

namespace wc = wtb_control;

TEST(ControlMath, LimitsVectorNormWithoutChangingDirection) {
  const Eigen::Vector3d limited =
      wc::limitNorm(Eigen::Vector3d(3.0, 4.0, 0.0), 2.0);
  EXPECT_NEAR(limited.norm(), 2.0, 1.0e-12);
  EXPECT_NEAR(limited.x() / limited.y(), 0.75, 1.0e-12);
}

TEST(ControlMath, RotatesMapVectorIntoLocalFrame) {
  const Eigen::Vector3d rotated =
      wc::rotateZ(Eigen::Vector3d(1.0, 0.0, 2.0), M_PI_2);
  EXPECT_NEAR(rotated.x(), 0.0, 1.0e-12);
  EXPECT_NEAR(rotated.y(), 1.0, 1.0e-12);
  EXPECT_NEAR(rotated.z(), 2.0, 1.0e-12);
}

TEST(ControlMath, RateLimitsVelocityChange) {
  const Eigen::Vector3d result = wc::rateLimitVector(
      Eigen::Vector3d::Zero(), Eigen::Vector3d(2.0, 0.0, 0.0), 1.5, 0.2);
  EXPECT_NEAR(result.x(), 0.3, 1.0e-12);
  EXPECT_NEAR(result.y(), 0.0, 1.0e-12);
}

TEST(ControlMath, BrakingSpeedFallsToZeroAtDeadband) {
  EXPECT_DOUBLE_EQ(wc::brakingSpeed(0.2, 0.2, 1.5), 0.0);
  EXPECT_NEAR(wc::brakingSpeed(0.7, 0.2, 1.5), std::sqrt(1.5), 1.0e-12);
}

TEST(ControllerUtils, ClassifiesMissionStates) {
  EXPECT_TRUE(wc::knownMissionState("INIT"));
  EXPECT_TRUE(wc::knownMissionState("WAIT_READY"));
  EXPECT_TRUE(wc::knownMissionState("TOWER_CLIMB"));
  EXPECT_TRUE(wc::bladeActiveState("BLADE_YELLOW"));
  EXPECT_TRUE(wc::hubState("HUB_ALIGNMENT"));
  EXPECT_FALSE(wc::bladeActiveState("BLADE_WAIT_READY"));
  EXPECT_FALSE(wc::knownMissionState("UNKNOWN"));
}

TEST(ControllerUtils, MatchesCompleteTargetIdentity) {
  std_msgs::Header first;
  first.seq = 7;
  first.stamp = ros::Time(12, 34);
  first.frame_id = "/map";
  std_msgs::Header second = first;
  second.frame_id = "map";
  EXPECT_TRUE(wc::sameIdentity(first, second));
  second.seq = 8;
  EXPECT_FALSE(wc::sameIdentity(first, second));
}

TEST(Pid, ResetClearsIntegralAndDerivativeHistory) {
  wc::Pid pid;
  pid.configure(1.0, 1.0, 1.0, 10.0);
  EXPECT_NEAR(pid.update(2.0, 0.5), 3.0, 1.0e-12);
  EXPECT_NEAR(pid.update(3.0, 0.5), 7.5, 1.0e-12);
  pid.reset();
  EXPECT_NEAR(pid.update(2.0, 0.5), 3.0, 1.0e-12);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
