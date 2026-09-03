#include <limits>

#include <gtest/gtest.h>

#include "wtb_control/blade_controller.hpp"

namespace wc = wtb_control;

namespace {

ros::Time timeAt(const double seconds) {
  ros::Time time;
  time.fromSec(seconds);
  return time;
}

wc::VehicleStateSnapshot vehicleAt(
    const Eigen::Vector3d& position = Eigen::Vector3d::Zero(),
    const double yaw = 0.0, const std::string& frame = "map") {
  wc::VehicleStateSnapshot vehicle;
  vehicle.have_odom = true;
  vehicle.odom_fresh = true;
  vehicle.odom_position = position;
  vehicle.odom_yaw = yaw;
  vehicle.odom_frame = frame;
  vehicle.odom_received = timeAt(10.0);
  return vehicle;
}

wc::BladeControllerConfig bladeConfig() {
  wc::BladeControllerConfig config;
  config.position_kp = 1.0;
  config.arrival_radius = 0.1;
  config.yaw_offset = 0.0;
  config.points_timeout = 1.0;
  config.max_target_distance = 25.0;
  config.max_linear_speed = 10.0;
  return config;
}

bool updateValidPoints(wc::BladeController* controller,
                       const Eigen::Vector3d& observation,
                       const Eigen::Vector3d& flight,
                       const std::string& frame = "map",
                       const std::uint32_t epoch = 3,
                       const double stamp = 10.0,
                       const double received = 10.0) {
  return controller->updateActivePoints(
      observation, flight, frame, timeAt(stamp), timeAt(received), true, epoch,
      timeAt(9.0), true);
}

}  // namespace

TEST(BladeController, ValidPointsAndVehicleProduceReference) {
  wc::BladeController controller;
  controller.configure(bladeConfig());
  ASSERT_TRUE(updateValidPoints(&controller, Eigen::Vector3d(0.0, 1.0, 0.0),
                                Eigen::Vector3d(1.0, 0.0, 0.0)));
  const wc::BladeControlResult result = controller.computeReference(
      vehicleAt(), timeAt(10.1), 3, timeAt(9.0), 2);
  EXPECT_TRUE(result.reference.valid);
  EXPECT_FALSE(result.reference.hard_hold);
  EXPECT_EQ(result.reference.source, "BLADE_TARGET");
  EXPECT_TRUE(
      result.reference.velocity_map.isApprox(Eigen::Vector3d(1.0, 0.0, 0.0)));
  EXPECT_EQ(result.reference.detail, "blade=2");
}

TEST(BladeController, StalePointReturnsExpiredHoldAfterAcquisition) {
  wc::BladeController controller;
  controller.configure(bladeConfig());
  ASSERT_TRUE(updateValidPoints(&controller, Eigen::Vector3d(0.0, 1.0, 0.0),
                                Eigen::Vector3d(1.0, 0.0, 0.0)));
  ASSERT_TRUE(controller
                  .computeReference(vehicleAt(), timeAt(10.1), 3, timeAt(9.0),
                                    1)
                  .reference.valid);
  const wc::BladeControlResult result = controller.computeReference(
      vehicleAt(), timeAt(12.0), 3, timeAt(9.0), 1);
  EXPECT_FALSE(result.reference.valid);
  EXPECT_TRUE(result.reference.hard_hold);
  EXPECT_EQ(result.reference.detail, "active blade reference expired");
  EXPECT_TRUE(result.fault_due);
}

TEST(BladeController, WrongFrameDoesNotProduceReference) {
  wc::BladeController controller;
  controller.configure(bladeConfig());
  ASSERT_TRUE(updateValidPoints(&controller, Eigen::Vector3d::Zero(),
                                Eigen::Vector3d(1.0, 0.0, 0.0), "odom"));
  EXPECT_FALSE(controller
                   .computeReference(vehicleAt(), timeAt(10.1), 3,
                                     timeAt(9.0), 1)
                   .reference.valid);
}

TEST(BladeController, PreviousEpochPointDoesNotProduceReference) {
  wc::BladeController controller;
  controller.configure(bladeConfig());
  ASSERT_TRUE(updateValidPoints(&controller, Eigen::Vector3d::Zero(),
                                Eigen::Vector3d(1.0, 0.0, 0.0), "map", 2));
  EXPECT_FALSE(controller
                   .computeReference(vehicleAt(), timeAt(10.1), 3,
                                     timeAt(9.0), 1)
                   .reference.valid);
}

TEST(BladeController, RejectsPointAtEpochBoundaryAndInactiveAuthority) {
  wc::BladeController controller;
  controller.configure(bladeConfig());
  EXPECT_FALSE(controller.updateActivePoints(
      Eigen::Vector3d::Zero(), Eigen::Vector3d(1.0, 0.0, 0.0), "map",
      timeAt(9.0), timeAt(10.0), true, 3, timeAt(9.0), true));
  EXPECT_FALSE(controller.updateActivePoints(
      Eigen::Vector3d::Zero(), Eigen::Vector3d(1.0, 0.0, 0.0), "map",
      timeAt(10.0), timeAt(10.0), true, 3, timeAt(9.0), false));
  EXPECT_FALSE(controller
                   .computeReference(vehicleAt(), timeAt(10.1), 3,
                                     timeAt(9.0), 1)
                   .reference.valid);
}

TEST(BladeController, ActiveSpeedAppliesOriginalLocalPreLimit) {
  wc::BladeController controller;
  controller.configure(bladeConfig());
  ASSERT_TRUE(controller.updateActiveSpeed(0.5));
  ASSERT_TRUE(updateValidPoints(&controller, Eigen::Vector3d::Zero(),
                                Eigen::Vector3d(10.0, 0.0, 0.0)));
  const wc::ControlReference reference =
      controller
          .computeReference(vehicleAt(), timeAt(10.1), 3, timeAt(9.0), 1)
          .reference;
  EXPECT_NEAR(reference.velocity_map.norm(), 0.5, 1.0e-12);
  EXPECT_TRUE(reference.velocity_map.normalized().isApprox(
      Eigen::Vector3d(1.0, 0.0, 0.0)));
}

TEST(BladeController, ObservationPointDeterminesFacingYaw) {
  wc::BladeController controller;
  controller.configure(bladeConfig());
  ASSERT_TRUE(updateValidPoints(&controller, Eigen::Vector3d(0.0, -2.0, 0.0),
                                Eigen::Vector3d(1.0, 0.0, 0.0)));
  const wc::ControlReference reference =
      controller
          .computeReference(vehicleAt(), timeAt(10.1), 3, timeAt(9.0), 1)
          .reference;
  EXPECT_NEAR(reference.desired_yaw_map, -1.5707963267948966, 1.0e-12);
}

TEST(BladeController, AuthorityResetClearsCacheAcquiredAndFaultLatch) {
  wc::BladeControllerConfig config = bladeConfig();
  config.max_target_distance = 5.0;
  wc::BladeController controller;
  controller.configure(config);
  ASSERT_TRUE(updateValidPoints(&controller, Eigen::Vector3d::Zero(),
                                Eigen::Vector3d(1.0, 0.0, 0.0)));
  ASSERT_TRUE(controller
                  .computeReference(vehicleAt(), timeAt(10.1), 3, timeAt(9.0),
                                    1)
                  .reference.valid);
  ASSERT_TRUE(controller
                  .computeReference(vehicleAt(), timeAt(12.0), 3, timeAt(9.0),
                                    1)
                  .fault_due);
  controller.resetForAuthorityChange();
  const wc::BladeControlResult empty = controller.computeReference(
      vehicleAt(), timeAt(12.0), 4, timeAt(11.0), 1);
  EXPECT_FALSE(empty.reference.valid);
  EXPECT_EQ(empty.reference.detail, "waiting current-epoch blade reference");
  EXPECT_FALSE(empty.fault_due);
  ASSERT_TRUE(updateValidPoints(&controller, Eigen::Vector3d::Zero(),
                                Eigen::Vector3d(10.0, 0.0, 0.0), "map", 4,
                                13.0, 13.0));
  EXPECT_TRUE(controller
                  .computeReference(vehicleAt(), timeAt(13.1), 4, timeAt(11.0),
                                    1)
                  .fault_due);
}

TEST(BladeController, FaultIsReturnedAsOneShotEvent) {
  wc::BladeControllerConfig config = bladeConfig();
  config.max_target_distance = 5.0;
  wc::BladeController controller;
  controller.configure(config);
  ASSERT_TRUE(updateValidPoints(&controller, Eigen::Vector3d::Zero(),
                                Eigen::Vector3d(10.0, 0.0, 0.0)));
  const wc::BladeControlResult first = controller.computeReference(
      vehicleAt(), timeAt(10.1), 3, timeAt(9.0), 1);
  EXPECT_TRUE(first.fault_due);
  EXPECT_EQ(first.fault_epoch, 3U);
  EXPECT_EQ(first.fault_text, "blade target exceeds distance gate");
  EXPECT_FALSE(controller
                   .computeReference(vehicleAt(), timeAt(10.2), 3,
                                     timeAt(9.0), 1)
                   .fault_due);
}

TEST(BladeController, NonFiniteInputsAreRejectedWithoutReplacingValidSpeed) {
  wc::BladeController controller;
  controller.configure(bladeConfig());
  ASSERT_TRUE(controller.updateActiveSpeed(0.5));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(controller.updateActiveSpeed(nan));
  EXPECT_FALSE(controller.updateActivePoints(
      Eigen::Vector3d(nan, 0.0, 0.0), Eigen::Vector3d::Zero(), "map",
      timeAt(10.0), timeAt(10.0), true, 3, timeAt(9.0), true));
  ASSERT_TRUE(updateValidPoints(&controller, Eigen::Vector3d::Zero(),
                                Eigen::Vector3d(10.0, 0.0, 0.0)));
  EXPECT_NEAR(controller
                  .computeReference(vehicleAt(), timeAt(10.1), 3, timeAt(9.0),
                                    1)
                  .reference.velocity_map.norm(),
              0.5, 1.0e-12);
}

int main(int argc, char** argv) {
  ros::Time::init();
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
