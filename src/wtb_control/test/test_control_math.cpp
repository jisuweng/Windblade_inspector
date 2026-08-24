#include <gtest/gtest.h>

#include <Eigen/Core>

#include "wtb_control/control_math.hpp"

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

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
