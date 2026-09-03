#include <gtest/gtest.h>

#include "wtb_control/control_health.hpp"
#include "wtb_control/control_manager.hpp"

namespace wc = wtb_control;

namespace {

ros::Time timeAt(const double seconds) {
  ros::Time value;
  value.fromSec(seconds);
  return value;
}

wc::DecodedMissionStatus authority(const std::uint32_t epoch,
                                   const double entered,
                                   const std::string& state,
                                   const int blade_id = 1) {
  wc::DecodedMissionStatus status;
  status.epoch = epoch;
  status.state_entered_at = timeAt(entered);
  status.compatibility_state = state;
  status.current_blade_id = blade_id;
  return status;
}

wc::VehicleStateSnapshot vehicleAt(
    const Eigen::Vector3d& position = Eigen::Vector3d::Zero(),
    const double yaw = 0.0) {
  wc::VehicleStateSnapshot vehicle;
  vehicle.have_odom = true;
  vehicle.odom_fresh = true;
  vehicle.odom_position = position;
  vehicle.odom_yaw = yaw;
  vehicle.odom_frame = "map";
  vehicle.odom_received = timeAt(10.0);
  return vehicle;
}

wc::ControlManagerConfig managerConfig() {
  wc::ControlManagerConfig config;
  config.authority_hold_duration = 0.5;
  config.tower.front_plane_enabled = false;
  config.tower.stale_timeout = 10.0;
  config.hub.stale_timeout = 10.0;
  config.hub.target_confirmations = 1;
  config.hub.arrival_hold_time = 0.0;
  config.hub.ack_repeat_period = 0.5;
  config.blade.points_timeout = 0.5;
  config.blade.max_target_distance = 25.0;
  return config;
}

class ControlManagerTest : public testing::Test {
 protected:
  ControlManagerTest() : manager(&limiter) {
    wc::CommandLimiterConfig limiter_config;
    limiter_config.max_horizontal_speed = 10.0;
    limiter_config.max_vertical_speed = 10.0;
    limiter_config.max_linear_speed = 10.0;
    limiter_config.max_linear_acceleration = 10.0;
    limiter_config.max_yaw_rate = 10.0;
    limiter_config.max_yaw_acceleration = 10.0;
    limiter.configure(limiter_config);
    manager.configure(managerConfig());
  }

  void activate(const std::string& state, const int blade_id = 1) {
    const wc::AuthorityTransitionResult transition = manager.updateMissionAuthority(
        authority(1, 9.0, state, blade_id), timeAt(10.0));
    ASSERT_EQ(transition.update, wc::MissionAuthorityUpdate::CHANGED);
    const wc::ControlManagerResult prepared =
        manager.compute(vehicleAt(), timeAt(10.5), 0.02, false);
    ASSERT_TRUE(prepared.authority_active);
  }

  wc::CommandLimiter limiter;
  wc::ControlManager manager;
};

}  // namespace

TEST_F(ControlManagerTest, NoAuthorityProducesHold) {
  const wc::ControlManagerResult result =
      manager.compute(vehicleAt(), timeAt(10.0), 0.02, true);
  EXPECT_FALSE(result.authority_active);
  EXPECT_FALSE(result.reference.valid);
  EXPECT_TRUE(result.reference.hard_hold);
  EXPECT_EQ(result.phase, "WAITING");
}

TEST_F(ControlManagerTest, FirstTowerAuthorityObservesPrepareHoldDuration) {
  manager.updateMissionAuthority(authority(1, 9.0, "TOWER_CLIMB"),
                                 timeAt(10.0));
  const wc::ControlManagerResult preparing =
      manager.compute(vehicleAt(), timeAt(10.49), 0.02, true);
  EXPECT_FALSE(preparing.authority_active);
  EXPECT_EQ(preparing.phase, "PREPARE_HOLD");

  const wc::ControlManagerResult active =
      manager.compute(vehicleAt(), timeAt(10.5), 0.02, false);
  EXPECT_TRUE(active.authority_active);
  EXPECT_EQ(manager.authorityPhase(), "ACTIVE");
}

TEST_F(ControlManagerTest, UnchangedAuthorityDoesNotResetLimiter) {
  const wc::DecodedMissionStatus status = authority(1, 9.0, "TOWER_CLIMB");
  manager.updateMissionAuthority(status, timeAt(10.0));
  wc::ControlReference reference;
  reference.valid = true;
  reference.hard_hold = false;
  reference.velocity_map = Eigen::Vector3d(0.2, 0.0, 0.0);
  limiter.compute(reference, 0.0, 1.0, false);
  ASSERT_GT(limiter.lastCommandLinear().norm(), 0.0);

  const wc::AuthorityTransitionResult transition =
      manager.updateMissionAuthority(status, timeAt(10.1));
  EXPECT_EQ(transition.update, wc::MissionAuthorityUpdate::UNCHANGED);
  EXPECT_FALSE(transition.command_limiter_reset);
  EXPECT_GT(limiter.lastCommandLinear().norm(), 0.0);
}

TEST_F(ControlManagerTest, OlderAuthorityIsRejected) {
  manager.updateMissionAuthority(authority(2, 20.0, "HUB_ALIGNMENT"),
                                 timeAt(20.0));
  const wc::AuthorityTransitionResult transition =
      manager.updateMissionAuthority(authority(1, 19.0, "TOWER_CLIMB"),
                                     timeAt(20.1));
  EXPECT_EQ(transition.update, wc::MissionAuthorityUpdate::REJECT_OLDER);
  EXPECT_EQ(manager.epoch(), 2u);
  EXPECT_EQ(manager.missionState(), "HUB_ALIGNMENT");
}

TEST_F(ControlManagerTest, NewEpochResetsLimiterAndAllControllers) {
  manager.updateMissionAuthority(authority(1, 9.0, "HUB_ALIGNMENT"),
                                 timeAt(10.0));
  wc::ControlReference reference;
  reference.valid = true;
  reference.hard_hold = false;
  reference.velocity_map = Eigen::Vector3d(0.2, 0.0, 0.0);
  limiter.compute(reference, 0.0, 1.0, false);

  const wc::AuthorityTransitionResult transition =
      manager.updateMissionAuthority(authority(2, 11.0, "BLADE_YELLOW"),
                                     timeAt(12.0));
  EXPECT_TRUE(transition.command_limiter_reset);
  EXPECT_TRUE(transition.controllers_reset);
  EXPECT_DOUBLE_EQ(limiter.lastCommandLinear().norm(), 0.0);
}

TEST_F(ControlManagerTest, TowerClimbEntryPreservesExtraReset) {
  const wc::AuthorityTransitionResult transition =
      manager.updateMissionAuthority(authority(1, 9.0, "TOWER_CLIMB"),
                                     timeAt(10.0));
  EXPECT_TRUE(transition.controllers_reset);
  EXPECT_TRUE(transition.tower_climb_entry_reset);
}

TEST_F(ControlManagerTest, TowerStateSelectsTowerController) {
  activate("TOWER_CLIMB");
  manager.updateTowerReference(Eigen::Vector3d(0.0, 0.0, 1.0), "map",
                               timeAt(10.5));
  const wc::ControlManagerResult result = manager.compute(
      vehicleAt(Eigen::Vector3d(10.0, 0.0, 0.0)), timeAt(10.6), 0.02, true);
  EXPECT_EQ(result.reference.source, "TOWER_PROFILE");
}

TEST_F(ControlManagerTest, HubStateSelectsHubControllerAndPropagatesAck) {
  activate("HUB_ALIGNMENT");
  const wc::VehicleStateSnapshot vehicle = vehicleAt();
  const ros::Time stamp = timeAt(10.1);
  manager.setHubTargetReady(true, vehicle, timeAt(10.5));
  manager.updateHubTargetIdentity(7, stamp, "map", vehicle, timeAt(10.5));
  manager.updateHubTargetPose(Eigen::Vector3d::Zero(), 0.0, stamp, "map",
                              vehicle, timeAt(10.5));

  const wc::ControlManagerResult result =
      manager.compute(vehicle, timeAt(10.6), 0.02, true);
  EXPECT_EQ(result.reference.source, "HUB_TARGET");
  EXPECT_TRUE(result.target_reached_ack_due);
  EXPECT_EQ(result.target_sequence, 7u);
  EXPECT_EQ(result.target_stamp, stamp);
  EXPECT_EQ(result.target_frame, "map");
}

TEST_F(ControlManagerTest, HubDistanceHoldAlsoSelectsHubController) {
  activate("HUB_DISTANCE_HOLD");
  const wc::ControlManagerResult result =
      manager.compute(vehicleAt(), timeAt(10.6), 0.02, true);
  EXPECT_EQ(result.reference.source, "HUB_HOLD");
}

TEST_F(ControlManagerTest, BladeActiveStateSelectsBladeController) {
  activate("BLADE_YELLOW", 2);
  ASSERT_TRUE(manager.updateBladeActivePoints(
      Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d(0.5, 0.0, 0.0),
      "map", timeAt(10.1), timeAt(10.5)));
  const wc::ControlManagerResult result =
      manager.compute(vehicleAt(), timeAt(10.6), 0.02, true);
  EXPECT_EQ(result.reference.source, "BLADE_TARGET");
  EXPECT_EQ(result.reference.detail, "blade=2");
}

TEST_F(ControlManagerTest, FinishedAndErrorStatesKeepHardHoldSemantics) {
  activate("INSPECTION_FINISHED");
  wc::ControlManagerResult result =
      manager.compute(vehicleAt(), timeAt(10.6), 0.02, true);
  EXPECT_TRUE(result.reference.valid);
  EXPECT_TRUE(result.reference.hard_hold);
  EXPECT_EQ(result.reference.source, "INSPECTION_FINISHED_HOLD");

  manager.updateMissionAuthority(authority(2, 11.0, "INSPECTION_ERROR"),
                                 timeAt(12.0));
  manager.compute(vehicleAt(), timeAt(12.5), 0.02, false);
  result = manager.compute(vehicleAt(), timeAt(12.6), 0.02, true);
  EXPECT_TRUE(result.reference.valid);
  EXPECT_TRUE(result.reference.hard_hold);
  EXPECT_EQ(result.reference.source, "INSPECTION_ERROR_HOLD");
}

TEST_F(ControlManagerTest, BladeFaultPropagatesAsEventData) {
  activate("BLADE_RED");
  ASSERT_TRUE(manager.updateBladeActivePoints(
      Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d(0.5, 0.0, 0.0),
      "map", timeAt(10.1), timeAt(10.5)));
  ASSERT_EQ(manager.compute(vehicleAt(), timeAt(10.6), 0.02, true)
                .reference.source,
            "BLADE_TARGET");

  const wc::ControlManagerResult result =
      manager.compute(vehicleAt(), timeAt(11.1), 0.02, true);
  EXPECT_TRUE(result.blade_fault_due);
  EXPECT_EQ(result.blade_fault_epoch, 1u);
  EXPECT_EQ(result.blade_fault_text, "active blade reference expired");
}

TEST(ControlHealth, ReflectsExistingVehicleReadinessAndModeObservation) {
  mavros_msgs::State state;
  state.connected = true;
  state.mode = "OFFBOARD";
  const wtb_interfaces::ControlHealth health =
      wc::makeControlHealth(timeAt(42.0), true, true, state);

  EXPECT_EQ(health.header.stamp, timeAt(42.0));
  EXPECT_TRUE(health.ready);
  EXPECT_TRUE(health.mavros_connected);
  EXPECT_TRUE(health.offboard);

  state.mode = "POSCTL";
  const wtb_interfaces::ControlHealth not_offboard =
      wc::makeControlHealth(timeAt(43.0), false, true, state);
  EXPECT_FALSE(not_offboard.ready);
  EXPECT_TRUE(not_offboard.mavros_connected);
  EXPECT_FALSE(not_offboard.offboard);

  const wtb_interfaces::ControlHealth unavailable =
      wc::makeControlHealth(timeAt(44.0), false, false, state);
  EXPECT_FALSE(unavailable.mavros_connected);
  EXPECT_FALSE(unavailable.offboard);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
