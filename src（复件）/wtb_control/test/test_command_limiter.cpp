#include <limits>

#include <gtest/gtest.h>

#include "wtb_control/command_limiter.hpp"

namespace wc = wtb_control;

namespace {

wc::CommandLimiterConfig unrestrictedConfig() {
  wc::CommandLimiterConfig config;
  config.max_horizontal_speed = 100.0;
  config.max_vertical_speed = 100.0;
  config.max_linear_speed = 100.0;
  config.max_linear_acceleration = 100.0;
  config.yaw_kp = 1.0;
  config.max_yaw_rate = 100.0;
  config.max_yaw_acceleration = 100.0;
  return config;
}

wc::ControlReference validReference(const Eigen::Vector3d& velocity) {
  wc::ControlReference reference;
  reference.velocity_map = velocity;
  reference.valid = true;
  reference.hard_hold = false;
  return reference;
}

}  // namespace

TEST(CommandLimiter, LeavesCommandUnchangedWhenNoLimitIsRequired) {
  wc::CommandLimiter limiter;
  limiter.configure(unrestrictedConfig());
  const wc::ControlCommand command =
      limiter.compute(validReference(Eigen::Vector3d(1.0, 2.0, 3.0)), 0.0,
                      1.0, false);
  EXPECT_TRUE(command.linear.isApprox(Eigen::Vector3d(1.0, 2.0, 3.0)));
}

TEST(CommandLimiter, LimitsHorizontalMagnitude) {
  wc::CommandLimiterConfig config = unrestrictedConfig();
  config.max_horizontal_speed = 2.0;
  wc::CommandLimiter limiter;
  limiter.configure(config);
  const wc::ControlCommand command =
      limiter.compute(validReference(Eigen::Vector3d(3.0, 4.0, 0.0)), 0.0,
                      1.0, false);
  EXPECT_NEAR(command.linear.x(), 1.2, 1.0e-12);
  EXPECT_NEAR(command.linear.y(), 1.6, 1.0e-12);
}

TEST(CommandLimiter, LimitsVerticalComponent) {
  wc::CommandLimiterConfig config = unrestrictedConfig();
  config.max_vertical_speed = 2.0;
  wc::CommandLimiter limiter;
  limiter.configure(config);
  const wc::ControlCommand command =
      limiter.compute(validReference(Eigen::Vector3d(0.0, 0.0, 4.0)), 0.0,
                      1.0, false);
  EXPECT_DOUBLE_EQ(command.linear.z(), 2.0);
}

TEST(CommandLimiter, LimitsTotalThreeDimensionalSpeedAfterAxisLimits) {
  wc::CommandLimiterConfig config = unrestrictedConfig();
  config.max_linear_speed = 3.0;
  wc::CommandLimiter limiter;
  limiter.configure(config);
  const wc::ControlCommand command =
      limiter.compute(validReference(Eigen::Vector3d(3.0, 0.0, 4.0)), 0.0,
                      1.0, false);
  EXPECT_NEAR(command.linear.x(), 1.8, 1.0e-12);
  EXPECT_NEAR(command.linear.z(), 2.4, 1.0e-12);
}

TEST(CommandLimiter, LimitsLinearSlew) {
  wc::CommandLimiterConfig config = unrestrictedConfig();
  config.max_linear_acceleration = 2.0;
  wc::CommandLimiter limiter;
  limiter.configure(config);
  const wc::ControlCommand command =
      limiter.compute(validReference(Eigen::Vector3d(4.0, 0.0, 0.0)), 0.0,
                      0.5, false);
  EXPECT_NEAR(command.linear.x(), 1.0, 1.0e-12);
}

TEST(CommandLimiter, LimitsYawRate) {
  wc::CommandLimiterConfig config = unrestrictedConfig();
  config.yaw_kp = 2.0;
  config.max_yaw_rate = 0.5;
  wc::CommandLimiter limiter;
  limiter.configure(config);
  wc::ControlReference reference = validReference(Eigen::Vector3d::Zero());
  reference.has_yaw = true;
  reference.desired_yaw_map = 1.0;
  const wc::ControlCommand command = limiter.compute(reference, 0.0, 1.0, false);
  EXPECT_DOUBLE_EQ(command.yaw_rate, 0.5);
}

TEST(CommandLimiter, LimitsYawRateSlew) {
  wc::CommandLimiterConfig config = unrestrictedConfig();
  config.yaw_kp = 2.0;
  config.max_yaw_acceleration = 0.4;
  wc::CommandLimiter limiter;
  limiter.configure(config);
  wc::ControlReference reference = validReference(Eigen::Vector3d::Zero());
  reference.has_yaw = true;
  reference.desired_yaw_map = 1.0;
  const wc::ControlCommand command = limiter.compute(reference, 0.0, 0.5, false);
  EXPECT_NEAR(command.yaw_rate, 0.2, 1.0e-12);
}

TEST(CommandLimiter, ForceHoldClearsAndReturnsZeroCommand) {
  wc::CommandLimiter limiter;
  limiter.configure(unrestrictedConfig());
  limiter.compute(validReference(Eigen::Vector3d(1.0, 2.0, 3.0)), 0.0, 1.0,
                  false);
  const wc::ControlCommand command =
      limiter.compute(validReference(Eigen::Vector3d(4.0, 5.0, 6.0)), 0.0,
                      1.0, true);
  EXPECT_TRUE(command.linear.isZero());
  EXPECT_DOUBLE_EQ(command.yaw_rate, 0.0);
}

TEST(CommandLimiter, ResetClearsCommandHistory) {
  wc::CommandLimiterConfig config = unrestrictedConfig();
  config.max_linear_acceleration = 1.0;
  wc::CommandLimiter limiter;
  limiter.configure(config);
  limiter.compute(validReference(Eigen::Vector3d(10.0, 0.0, 0.0)), 0.0, 1.0,
                  false);
  limiter.reset();
  const wc::ControlCommand command =
      limiter.compute(validReference(Eigen::Vector3d(-10.0, 0.0, 0.0)), 0.0,
                      1.0, false);
  EXPECT_NEAR(command.linear.x(), -1.0, 1.0e-12);
}

TEST(CommandLimiter, NonFiniteDesiredCommandClearsHistoryAndReturnsZero) {
  wc::CommandLimiter limiter;
  limiter.configure(unrestrictedConfig());
  limiter.compute(validReference(Eigen::Vector3d(1.0, 0.0, 0.0)), 0.0, 1.0,
                  false);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const wc::ControlCommand command =
      limiter.compute(validReference(Eigen::Vector3d(nan, 0.0, 0.0)), 0.0,
                      1.0, false);
  EXPECT_TRUE(command.linear.isZero());
  EXPECT_DOUBLE_EQ(command.yaw_rate, 0.0);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
