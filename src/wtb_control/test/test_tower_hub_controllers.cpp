#include <gtest/gtest.h>

#include "wtb_control/hub_controller.hpp"
#include "wtb_control/tower_controller.hpp"

namespace wc = wtb_control;

namespace {

ros::Time timeAt(const double seconds) {
  ros::Time time;
  time.fromSec(seconds);
  return time;
}

wc::VehicleStateSnapshot vehicleAt(const Eigen::Vector3d& position,
                                   const double yaw = 0.0,
                                   const std::string& frame = "map") {
  wc::VehicleStateSnapshot vehicle;
  vehicle.have_odom = true;
  vehicle.odom_fresh = true;
  vehicle.odom_position = position;
  vehicle.odom_yaw = yaw;
  vehicle.odom_frame = frame;
  vehicle.odom_received = timeAt(10.0);
  return vehicle;
}

wc::TowerControllerConfig towerProfileConfig() {
  wc::TowerControllerConfig config;
  config.stale_timeout = 1.0;
  config.front_plane_enabled = false;
  config.surface_distance = 5.0;
  config.distance_deadband = 0.0;
  config.min_surface_distance = 0.0;
  config.tower_kp = 1.0;
  config.tower_ki = 0.0;
  config.tower_kd = 0.0;
  config.x_hold_enabled = false;
  config.tangent_kp = 0.0;
  config.ascend_speed = 1.0;
  return config;
}

wc::HubControllerConfig hubConfig() {
  wc::HubControllerConfig config;
  config.stale_timeout = 100.0;
  config.position_kp = 0.5;
  config.position_deadband = 0.2;
  config.arrival_yaw_tolerance = 0.1;
  config.arrival_hold_time = 0.5;
  config.ack_repeat_period = 0.5;
  config.target_confirmations = 3;
  config.same_id_position_tolerance = 0.01;
  config.same_id_yaw_tolerance = 0.01;
  return config;
}

void acceptHubTarget(wc::HubController* controller,
                     const wc::VehicleStateSnapshot& vehicle,
                     const Eigen::Vector3d& position, const double yaw,
                     const double base_time = 10.0) {
  const ros::Time stamp = timeAt(5.0);
  controller->setTargetReady(true, vehicle, timeAt(base_time));
  controller->updateTargetIdentity(7, stamp, "map", vehicle,
                                   timeAt(base_time));
  controller->updateTargetPose(position, yaw, stamp, "map", vehicle,
                               timeAt(base_time));
  controller->tryAcceptTarget(vehicle, timeAt(base_time + 0.1));
  controller->tryAcceptTarget(vehicle, timeAt(base_time + 0.2));
}

}  // namespace

TEST(TowerController, GeneratesValidProfileReference) {
  wc::TowerController controller;
  controller.configure(towerProfileConfig());
  controller.updateTowerReference(Eigen::Vector3d(0.0, 0.0, 1.0), "map",
                                  timeAt(10.0));
  const wc::ControlReference reference = controller.computeReference(
      vehicleAt(Eigen::Vector3d(10.0, 0.0, 0.0)), timeAt(10.1), 1.0);
  EXPECT_TRUE(reference.valid);
  EXPECT_FALSE(reference.hard_hold);
  EXPECT_EQ(reference.source, "TOWER_PROFILE");
  EXPECT_TRUE(reference.velocity_map.isApprox(Eigen::Vector3d(-4.0, 0.0, 1.0)));
}

TEST(TowerController, AuthorityResetClearsPidHistory) {
  wc::TowerControllerConfig config = towerProfileConfig();
  config.tower_kp = 0.0;
  config.tower_ki = 1.0;
  config.tower_integral_limit = 100.0;
  wc::TowerController controller;
  controller.configure(config);
  controller.updateTowerReference(Eigen::Vector3d(0.0, 0.0, 1.0), "map",
                                  timeAt(10.0));
  const wc::VehicleStateSnapshot vehicle =
      vehicleAt(Eigen::Vector3d(10.0, 0.0, 0.0));
  EXPECT_NEAR(controller.computeReference(vehicle, timeAt(10.1), 1.0)
                  .velocity_map.x(),
              -4.0, 1.0e-12);
  EXPECT_NEAR(controller.computeReference(vehicle, timeAt(10.2), 1.0)
                  .velocity_map.x(),
              -8.0, 1.0e-12);
  controller.resetForAuthorityChange();
  EXPECT_NEAR(controller.computeReference(vehicle, timeAt(10.3), 1.0)
                  .velocity_map.x(),
              -4.0, 1.0e-12);
}

TEST(TowerController, TowerClimbEntryResetsXAndSideState) {
  wc::TowerControllerConfig x_config = towerProfileConfig();
  x_config.surface_distance = 0.0;
  x_config.tower_kp = 0.0;
  x_config.x_hold_enabled = true;
  x_config.x_hold_kp = 1.0;
  x_config.max_x_hold_speed = 100.0;
  wc::TowerController x_controller;
  x_controller.configure(x_config);
  x_controller.updateTowerReference(Eigen::Vector3d::Zero(), "map",
                                    timeAt(10.0));
  x_controller.computeReference(vehicleAt(Eigen::Vector3d(10.0, 0.0, 0.0)),
                                timeAt(10.1), 1.0);
  EXPECT_NEAR(x_controller
                  .computeReference(vehicleAt(Eigen::Vector3d(12.0, 0.0, 0.0)),
                                    timeAt(10.2), 1.0)
                  .velocity_map.x(),
              -2.0, 1.0e-12);
  x_controller.resetForTowerClimbEntry();
  EXPECT_NEAR(x_controller
                  .computeReference(vehicleAt(Eigen::Vector3d(12.0, 0.0, 0.0)),
                                    timeAt(10.3), 1.0)
                  .velocity_map.x(),
              0.0, 1.0e-12);

  wc::TowerControllerConfig side_config = x_config;
  side_config.x_hold_enabled = false;
  side_config.tangent_kp = 1.0;
  wc::TowerController side_controller;
  side_controller.configure(side_config);
  side_controller.updateTowerReference(Eigen::Vector3d::Zero(), "map",
                                       timeAt(10.0));
  side_controller.computeReference(vehicleAt(Eigen::Vector3d(10.0, 0.0, 0.0)),
                                   timeAt(10.1), 1.0);
  EXPECT_NEAR(side_controller
                  .computeReference(vehicleAt(Eigen::Vector3d(0.0, 10.0, 0.0)),
                                    timeAt(10.2), 1.0)
                  .velocity_map.y(),
              -10.0, 1.0e-12);
  side_controller.resetForTowerClimbEntry();
  EXPECT_NEAR(side_controller
                  .computeReference(vehicleAt(Eigen::Vector3d(0.0, 10.0, 0.0)),
                                    timeAt(10.3), 1.0)
                  .velocity_map.y(),
              0.0, 1.0e-12);
}

TEST(TowerController, StaleInputReturnsOriginalHoldSemantics) {
  wc::TowerController controller;
  controller.configure(towerProfileConfig());
  controller.updateTowerReference(Eigen::Vector3d(0.0, 0.0, 1.0), "map",
                                  timeAt(10.0));
  const wc::ControlReference reference = controller.computeReference(
      vehicleAt(Eigen::Vector3d(10.0, 0.0, 0.0)), timeAt(12.0), 1.0);
  EXPECT_FALSE(reference.valid);
  EXPECT_TRUE(reference.hard_hold);
  EXPECT_EQ(reference.source, "TOWER_HOLD");
  EXPECT_EQ(reference.detail, "front cloud and tower profile stale");
}

TEST(HubController, CandidateBecomesAcceptedAfterRequiredConfirmations) {
  wc::HubController controller;
  controller.configure(hubConfig());
  const wc::VehicleStateSnapshot vehicle = vehicleAt(Eigen::Vector3d::Zero());
  acceptHubTarget(&controller, vehicle, Eigen::Vector3d(1.0, 0.0, 0.0), 0.2);
  EXPECT_TRUE(controller.computeReference(vehicle, timeAt(10.3)).reference.valid);
}

TEST(HubController, RejectsInvalidFrameAndStaleAcceptedTarget) {
  wc::HubController invalid_controller;
  invalid_controller.configure(hubConfig());
  const wc::VehicleStateSnapshot vehicle = vehicleAt(Eigen::Vector3d::Zero());
  invalid_controller.setTargetReady(true, vehicle, timeAt(10.0));
  invalid_controller.updateTargetIdentity(7, timeAt(5.0), "other", vehicle,
                                          timeAt(10.0));
  invalid_controller.updateTargetPose(Eigen::Vector3d::Zero(), 0.0, timeAt(5.0),
                                      "other", vehicle, timeAt(10.0));
  invalid_controller.tryAcceptTarget(vehicle, timeAt(10.1));
  invalid_controller.tryAcceptTarget(vehicle, timeAt(10.2));
  EXPECT_FALSE(
      invalid_controller.computeReference(vehicle, timeAt(10.3)).reference.valid);

  wc::HubControllerConfig config = hubConfig();
  config.stale_timeout = 1.0;
  wc::HubController stale_controller;
  stale_controller.configure(config);
  acceptHubTarget(&stale_controller, vehicle, Eigen::Vector3d::Zero(), 0.0);
  EXPECT_FALSE(
      stale_controller.computeReference(vehicle, timeAt(12.0)).reference.valid);
}

TEST(HubController, GeneratesAcceptedTargetReference) {
  wc::HubController controller;
  controller.configure(hubConfig());
  const wc::VehicleStateSnapshot vehicle = vehicleAt(Eigen::Vector3d::Zero());
  acceptHubTarget(&controller, vehicle, Eigen::Vector3d(2.0, 4.0, 6.0), 0.3);
  const wc::ControlReference reference =
      controller.computeReference(vehicle, timeAt(10.3)).reference;
  EXPECT_TRUE(reference.valid);
  EXPECT_FALSE(reference.hard_hold);
  EXPECT_TRUE(reference.velocity_map.isApprox(Eigen::Vector3d(1.0, 2.0, 3.0)));
  EXPECT_DOUBLE_EQ(reference.desired_yaw_map, 0.3);
  EXPECT_EQ(reference.detail, "immutable target id=7");
}

TEST(HubController, ArrivalMustRemainContinuousForHoldDuration) {
  wc::HubController controller;
  controller.configure(hubConfig());
  const wc::VehicleStateSnapshot vehicle = vehicleAt(Eigen::Vector3d::Zero());
  acceptHubTarget(&controller, vehicle, Eigen::Vector3d::Zero(), 0.0, 20.0);
  EXPECT_FALSE(controller.computeReference(vehicle, timeAt(20.3))
                   .target_reached_ack_due);
  EXPECT_FALSE(controller.computeReference(vehicle, timeAt(20.79))
                   .target_reached_ack_due);
  EXPECT_TRUE(controller.computeReference(vehicle, timeAt(20.8))
                  .target_reached_ack_due);
}

TEST(HubController, AckEventPreservesIdentityAndRepeatTiming) {
  wc::HubController controller;
  controller.configure(hubConfig());
  const wc::VehicleStateSnapshot vehicle = vehicleAt(Eigen::Vector3d::Zero());
  acceptHubTarget(&controller, vehicle, Eigen::Vector3d::Zero(), 0.0, 20.0);
  controller.computeReference(vehicle, timeAt(20.3));
  const wc::HubControlResult first =
      controller.computeReference(vehicle, timeAt(20.8));
  EXPECT_TRUE(first.target_reached_ack_due);
  EXPECT_EQ(first.target_sequence, 7U);
  EXPECT_EQ(first.target_stamp, timeAt(5.0));
  EXPECT_EQ(first.target_frame, "map");
  EXPECT_FALSE(controller.computeReference(vehicle, timeAt(21.29))
                   .target_reached_ack_due);
  EXPECT_TRUE(controller.computeReference(vehicle, timeAt(21.3))
                  .target_reached_ack_due);
}

TEST(HubController, AuthorityResetRestartsArrivalAndClearInvalidatesTarget) {
  wc::HubController controller;
  controller.configure(hubConfig());
  const wc::VehicleStateSnapshot vehicle = vehicleAt(Eigen::Vector3d::Zero());
  acceptHubTarget(&controller, vehicle, Eigen::Vector3d::Zero(), 0.0, 20.0);
  controller.computeReference(vehicle, timeAt(20.3));
  controller.resetForAuthorityChange();
  EXPECT_FALSE(controller.computeReference(vehicle, timeAt(20.8))
                   .target_reached_ack_due);
  EXPECT_TRUE(controller.computeReference(vehicle, timeAt(21.3))
                  .target_reached_ack_due);
  controller.setTargetReady(false, vehicle, timeAt(21.4));
  EXPECT_FALSE(
      controller.computeReference(vehicle, timeAt(21.4)).reference.valid);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
