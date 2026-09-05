#include <gtest/gtest.h>

#include <ros/ros.h>
#include <wtb_interfaces/InspectionPathArray.h>

#include "wtb_planning/blade_executor_ros.hpp"

namespace {

wtb_interfaces::InspectionPathArray message() {
  wtb_interfaces::InspectionPathArray value;
  value.header.frame_id = "map";
  value.header.stamp = ros::Time(50.0);
  value.execution_epoch = 7U;
  value.blade_id = 2;
  value.path_version = 41U;
  value.snapshot_seq = 41U;
  value.geometry_realigned = true;

  wtb_interfaces::InspectionPath path;
  path.header = value.header;
  path.path_id = "yellow";
  path.face_id = "yellow";
  path.finalized = false;
  wtb_interfaces::InspectionPoint point;
  point.header = value.header;
  point.path_id = path.path_id;
  point.face_id = path.face_id;
  point.point_index = 24U;
  point.progress_s = 12.0;
  point.flight_point.x = 1.0;
  point.observation_point.y = 1.0;
  path.points.push_back(point);
  value.paths.push_back(path);
  return value;
}

TEST(BladeExecutorRos, CarriesFormalSnapshotIdentityAndKeepsTimestampMetadata) {
  const wtb_interfaces::InspectionPathArray source = message();
  wtb_planning::InspectionPathSnapshot snapshot;
  std::string error;
  ASSERT_TRUE(wtb_planning::toInspectionPathSnapshot(
      source, "yellow", &snapshot, &error)) << error;
  EXPECT_EQ(snapshot.authority_epoch, 7U);
  EXPECT_EQ(snapshot.blade_id, 2);
  EXPECT_EQ(snapshot.path_version, 41U);
  EXPECT_EQ(snapshot.snapshot_seq, 41U);
  EXPECT_TRUE(snapshot.geometry_realigned);
  EXPECT_DOUBLE_EQ(snapshot.stamp, 50.0);
}

TEST(BladeExecutorRos, RejectsMissingFormalSnapshotIdentity) {
  wtb_interfaces::InspectionPathArray source = message();
  source.snapshot_seq = 0U;
  wtb_planning::InspectionPathSnapshot snapshot;
  std::string error;
  EXPECT_FALSE(wtb_planning::toInspectionPathSnapshot(
      source, "yellow", &snapshot, &error));
  EXPECT_EQ(error, "invalid path snapshot header/output");
}

void expectHistoricalDefaults(const wtb_planning::BladeExecutorConfig& config) {
  EXPECT_DOUBLE_EQ(config.pass_through_radius, 0.20);
  EXPECT_DOUBLE_EQ(config.plane_cross_track_limit, 0.35);
  EXPECT_DOUBLE_EQ(config.position_tolerance, 0.30);
  EXPECT_DOUBLE_EQ(config.velocity_tolerance, 0.25);
  EXPECT_DOUBLE_EQ(config.yaw_tolerance, 0.17453292519943295);
  EXPECT_DOUBLE_EQ(config.point_hold_time, 1.0);
  EXPECT_TRUE(config.continuous_pass_through);
  EXPECT_TRUE(config.check_velocity);
  EXPECT_TRUE(config.check_yaw);
  EXPECT_DOUBLE_EQ(config.inspection_command_lookahead, 1.0);
  EXPECT_DOUBLE_EQ(config.transition_command_lookahead, 0.6);
  EXPECT_DOUBLE_EQ(config.max_target_jump, 2.0);
  EXPECT_DOUBLE_EQ(config.max_entry_reconnect_distance, 6.0);
  EXPECT_DOUBLE_EQ(config.bridge_step, 1.0);
}

TEST(BladeExecutorRos, MissingParametersPreserveHistoricalDefaults) {
  ros::NodeHandle node("blade_executor_config_defaults_test");
  node.deleteParam("");

  expectHistoricalDefaults(wtb_planning::loadBladeExecutorConfig(node));
}

TEST(BladeExecutorRos, ParametersPopulateExecutorConfigFields) {
  ros::NodeHandle node("blade_executor_config_overrides_test");
  node.setParam("pass_through_radius", 1.20);
  node.setParam("plane_cross_track_limit", 1.35);
  node.setParam("position_tolerance", 1.30);
  node.setParam("velocity_tolerance", 1.25);
  node.setParam("yaw_tolerance", 0.25);
  node.setParam("point_hold_time", 2.0);
  node.setParam("continuous_pass_through", false);
  node.setParam("check_velocity", false);
  node.setParam("check_yaw", false);
  node.setParam("inspection_command_lookahead", 2.0);
  node.setParam("transition_command_lookahead", 1.6);
  node.setParam("max_target_jump", 3.0);
  node.setParam("max_entry_reconnect_distance", 7.0);
  node.setParam("bridge_step", 2.0);

  const wtb_planning::BladeExecutorConfig config =
      wtb_planning::loadBladeExecutorConfig(node);
  EXPECT_DOUBLE_EQ(config.pass_through_radius, 1.20);
  EXPECT_DOUBLE_EQ(config.plane_cross_track_limit, 1.35);
  EXPECT_DOUBLE_EQ(config.position_tolerance, 1.30);
  EXPECT_DOUBLE_EQ(config.velocity_tolerance, 1.25);
  EXPECT_DOUBLE_EQ(config.yaw_tolerance, 0.25);
  EXPECT_DOUBLE_EQ(config.point_hold_time, 2.0);
  EXPECT_FALSE(config.continuous_pass_through);
  EXPECT_FALSE(config.check_velocity);
  EXPECT_FALSE(config.check_yaw);
  EXPECT_DOUBLE_EQ(config.inspection_command_lookahead, 2.0);
  EXPECT_DOUBLE_EQ(config.transition_command_lookahead, 1.6);
  EXPECT_DOUBLE_EQ(config.max_target_jump, 3.0);
  EXPECT_DOUBLE_EQ(config.max_entry_reconnect_distance, 7.0);
  EXPECT_DOUBLE_EQ(config.bridge_step, 2.0);

  node.deleteParam("");
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "test_blade_executor_ros",
            ros::init_options::AnonymousName);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
