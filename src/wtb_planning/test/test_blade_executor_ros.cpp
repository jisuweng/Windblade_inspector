#include <cmath>
#include <limits>
#include <string>

#include <gtest/gtest.h>

#include "wtb_planning/blade_executor.hpp"
#include "wtb_planning/blade_executor_ros.hpp"

namespace wp = wtb_planning;

namespace {

wtb_interfaces::MissionStatus mission(
    const std::uint32_t epoch = 7U,
    const std::uint8_t segment =
        wtb_interfaces::MissionStatus::BLADE_SEGMENT_YELLOW) {
  wtb_interfaces::MissionStatus message;
  message.header.stamp = ros::Time(20.0);
  message.state_entered_at = ros::Time(10.0);
  message.epoch = epoch;
  message.compatibility_state =
      wtb_interfaces::MissionStatus::COMPATIBILITY_BLADE_YELLOW;
  message.mission_state =
      wtb_interfaces::MissionStatus::MISSION_BLADE_INSPECTION;
  message.hub_state = wtb_interfaces::MissionStatus::HUB_COMPLETE;
  message.blade_state =
      wtb_interfaces::MissionStatus::BLADE_EXECUTE_PATH;
  message.blade_segment = segment;
  message.fault_reason = wtb_interfaces::MissionStatus::FAULT_NONE;
  message.current_blade_id = 2;
  return message;
}

fans_move::InspectionPoint point(const std::uint32_t index,
                                 const double x,
                                 const std::string& path_id = "yellow",
                                 const std::string& face_id = "yellow") {
  fans_move::InspectionPoint message;
  message.header.frame_id = "map";
  message.header.stamp = ros::Time(30.0);
  message.path_id = path_id;
  message.face_id = face_id;
  message.point_index = index;
  message.progress_s = x;
  message.flight_point.x = x;
  message.flight_point.y = 1.0;
  message.flight_point.z = 2.0;
  message.observation_point.x = x;
  message.observation_point.y = 5.0;
  message.observation_point.z = 2.0;
  message.control_point = message.observation_point;
  return message;
}

fans_move::InspectionPathArray pathArray(
    const std::string& path_id = "yellow",
    const std::string& face_id = "yellow", const bool finalized = true) {
  fans_move::InspectionPathArray array;
  array.header.frame_id = "map";
  array.header.stamp = ros::Time(30.0);
  fans_move::InspectionPath path;
  path.header = array.header;
  path.path_id = path_id;
  path.face_id = face_id;
  path.finalized = finalized;
  path.points.push_back(point(0U, 0.0, path_id, face_id));
  path.points.push_back(point(1U, 2.0, path_id, face_id));
  array.paths.push_back(path);
  return array;
}

wp::MissionAuthorityConversion convertedAuthority() {
  wp::MissionAuthorityConversion conversion;
  std::string error;
  EXPECT_TRUE(wp::toExecutionAuthority(mission(), &conversion, &error))
      << error;
  return conversion;
}

wp::InspectionPathSnapshot convertedPath(
    const fans_move::InspectionPathArray& message = pathArray()) {
  wp::InspectionPathSnapshot snapshot;
  std::string error;
  EXPECT_TRUE(wp::toInspectionPathSnapshot(message, "yellow", &snapshot,
                                           &error))
      << error;
  return snapshot;
}

wp::VehicleStateSnapshot vehicleAt(const double x) {
  wp::VehicleStateSnapshot vehicle;
  vehicle.frame = "map";
  vehicle.position = Eigen::Vector3d(x, 1.0, 2.0);
  vehicle.velocity = Eigen::Vector3d::Zero();
  vehicle.yaw = 0.0;
  vehicle.stamp = 31.0;
  vehicle.valid = true;
  return vehicle;
}

}  // namespace

TEST(BladeExecutorRos, MissionStatusConversionUsesNamedWireContract) {
  wp::MissionAuthorityConversion conversion;
  std::string error;
  ASSERT_TRUE(wp::toExecutionAuthority(mission(), &conversion, &error))
      << error;
  EXPECT_EQ(conversion.authority.epoch, 7U);
  EXPECT_DOUBLE_EQ(conversion.authority.state_entered_at, 10.0);
  EXPECT_EQ(conversion.authority.mission_state, "BLADE_INSPECTION");
  EXPECT_EQ(conversion.authority.blade_state, "EXECUTE_PATH");
  EXPECT_EQ(conversion.authority.blade_segment, "YELLOW");
  EXPECT_EQ(conversion.authority.current_blade_id, 2);
  EXPECT_EQ(conversion.authority.requested_path_id, "yellow");
  EXPECT_EQ(conversion.compatibility_state, "BLADE_YELLOW");
  EXPECT_TRUE(conversion.authority.valid);
  EXPECT_FALSE(conversion.authority.fault);

  auto return_message = mission();
  return_message.compatibility_state =
      wtb_interfaces::MissionStatus::COMPATIBILITY_BLADE_RETURN;
  return_message.blade_state = wtb_interfaces::MissionStatus::BLADE_RETURN;
  return_message.blade_segment =
      wtb_interfaces::MissionStatus::BLADE_SEGMENT_NONE;
  ASSERT_TRUE(wp::toExecutionAuthority(return_message, &conversion, &error));
  EXPECT_EQ(conversion.authority.requested_path_id, "return_to_hub_front");
}

TEST(BladeExecutorRos, DuplicateAuthorityDoesNotResetCore) {
  const auto conversion = convertedAuthority();
  wp::BladeExecutor executor;
  EXPECT_EQ(executor.updateAuthority(conversion.authority),
            wp::AuthorityUpdateResult::ACCEPTED_RESET);
  ASSERT_TRUE(executor.setPath(convertedPath()).accepted);
  executor.step(30.0);
  ASSERT_TRUE(executor.hasActiveLogicalPoint());

  auto duplicate = conversion.authority;
  duplicate.state_entered_at = 11.0;
  EXPECT_EQ(executor.updateAuthority(duplicate),
            wp::AuthorityUpdateResult::UNCHANGED);
  EXPECT_TRUE(executor.hasActiveLogicalPoint());
}

TEST(BladeExecutorRos, PathConversionSelectsCurrentRequestedSegment) {
  auto array = pathArray("red", "red");
  array.paths.push_back(pathArray().paths.front());
  wp::InspectionPathSnapshot snapshot;
  std::string error;
  ASSERT_TRUE(wp::toInspectionPathSnapshot(array, "yellow", &snapshot,
                                           &error))
      << error;
  EXPECT_EQ(snapshot.frame, "map");
  EXPECT_EQ(snapshot.path_id, "yellow");
  EXPECT_EQ(snapshot.face_id, "yellow");
  EXPECT_TRUE(snapshot.finalized);
  ASSERT_EQ(snapshot.points.size(), 2U);
  EXPECT_EQ(snapshot.points[1].point_index, 1);
  EXPECT_DOUBLE_EQ(snapshot.points[1].progress_s, 2.0);
  EXPECT_DOUBLE_EQ(snapshot.points[1].flight_point.x(), 2.0);
}

TEST(BladeExecutorRos, WrongLatePathDoesNotReplaceAcceptedPath) {
  wp::BladeExecutor executor;
  const auto conversion = convertedAuthority();
  ASSERT_EQ(executor.updateAuthority(conversion.authority),
            wp::AuthorityUpdateResult::ACCEPTED_RESET);
  ASSERT_TRUE(executor.setPath(convertedPath()).accepted);

  wp::InspectionPathSnapshot wrong;
  std::string error;
  EXPECT_FALSE(wp::toInspectionPathSnapshot(pathArray("red", "red"),
                                            "yellow", &wrong, &error));
  const wp::ExecutionOutput output = executor.step(31.0);
  ASSERT_TRUE(output.has_active_feedback);
  EXPECT_EQ(output.active_feedback.logical.path_id, "yellow");
}

TEST(BladeExecutorRos, ActiveLogicalAndLookaheadCommandStayDistinct) {
  wp::BladeExecutorConfig config;
  config.inspection_command_lookahead = 1.0;
  wp::BladeExecutor executor(config);
  const auto conversion = convertedAuthority();
  ASSERT_EQ(executor.updateAuthority(conversion.authority),
            wp::AuthorityUpdateResult::ACCEPTED_RESET);
  ASSERT_TRUE(executor.setPath(convertedPath()).accepted);

  const wp::ExecutionOutput output = executor.step(31.0);
  ASSERT_TRUE(output.has_active_feedback);
  ASSERT_TRUE(output.has_active_target);
  EXPECT_EQ(output.active_target.command_kind,
            wp::CommandTargetKind::LOOKAHEAD);
  const auto logical = wp::toActivePointMessage(
      output.active_feedback, "map", ros::Time(31.0));
  const auto command = wp::toActivePointPairMessage(
      output.active_target, "map", ros::Time(31.0));
  EXPECT_DOUBLE_EQ(logical.flight_point.x, 0.0);
  EXPECT_DOUBLE_EQ(command.flight_point.x, 1.0);
  EXPECT_EQ(logical.path_id, "yellow");
  EXPECT_EQ(logical.point_index, 0U);
}

TEST(BladeExecutorRos, BridgeCommandKeepsUnderlyingLogicalFeedback) {
  wp::BladeExecutorConfig config;
  config.max_target_jump = 1.0;
  config.max_entry_reconnect_distance = 5.0;
  config.bridge_step = 0.5;
  wp::BladeExecutor executor(config);
  const auto conversion = convertedAuthority();
  ASSERT_EQ(executor.updateAuthority(conversion.authority),
            wp::AuthorityUpdateResult::ACCEPTED_RESET);
  auto array = pathArray();
  array.paths.front().points.clear();
  array.paths.front().points.push_back(point(0U, 3.0));
  const wp::InspectionPathSnapshot path = convertedPath(array);
  ASSERT_TRUE(executor.setPath(path).accepted);
  executor.updateVehicle(vehicleAt(0.0));

  const wp::ExecutionOutput output = executor.step(31.0);
  ASSERT_TRUE(output.has_active_feedback);
  ASSERT_TRUE(output.has_active_target);
  EXPECT_EQ(output.active_target.command_kind, wp::CommandTargetKind::BRIDGE);
  const auto logical = wp::toActivePointMessage(
      output.active_feedback, "map", ros::Time(31.0));
  const auto command = wp::toActivePointPairMessage(
      output.active_target, "map", ros::Time(31.0));
  EXPECT_DOUBLE_EQ(logical.flight_point.x, 3.0);
  EXPECT_DOUBLE_EQ(command.flight_point.x, 0.5);
  EXPECT_EQ(logical.path_id, "yellow");
}

TEST(BladeExecutorRos, ExecutedFeedbackAloneCreatesExecutedMessage) {
  wp::BladeExecutorConfig config;
  config.continuous_pass_through = false;
  config.check_velocity = false;
  config.check_yaw = false;
  config.point_hold_time = 0.0;
  wp::BladeExecutor executor(config);
  const auto conversion = convertedAuthority();
  ASSERT_EQ(executor.updateAuthority(conversion.authority),
            wp::AuthorityUpdateResult::ACCEPTED_RESET);
  auto array = pathArray();
  array.paths.front().points.resize(1U);
  const wp::InspectionPathSnapshot path = convertedPath(array);
  ASSERT_TRUE(executor.setPath(path).accepted);
  executor.updateVehicle(vehicleAt(0.0));

  const wp::ExecutionOutput output = executor.step(31.0);
  ASSERT_TRUE(output.has_executed_feedback);
  EXPECT_FALSE(output.has_active_feedback);
  fans_move::InspectionPoint message;
  std::string error;
  ASSERT_TRUE(wp::toExecutedPointMessage(
      output.executed_feedback, path, ros::Time(31.0), &message, &error))
      << error;
  EXPECT_EQ(message.path_id, "yellow");
  EXPECT_EQ(message.point_index, 0U);
  EXPECT_DOUBLE_EQ(message.flight_point.x, 0.0);
  EXPECT_EQ(message.header.stamp, ros::Time(31.0));
}

TEST(BladeExecutorRos, ExecutedAndSegmentEventsAreExactlyOnce) {
  wp::BladeExecutorConfig config;
  config.continuous_pass_through = false;
  config.check_velocity = false;
  config.check_yaw = false;
  config.point_hold_time = 0.0;
  wp::BladeExecutor executor(config);
  const auto conversion = convertedAuthority();
  ASSERT_EQ(executor.updateAuthority(conversion.authority),
            wp::AuthorityUpdateResult::ACCEPTED_RESET);
  auto array = pathArray();
  array.paths.front().points.resize(1U);
  ASSERT_TRUE(executor.setPath(convertedPath(array)).accepted);
  executor.updateVehicle(vehicleAt(0.0));

  const wp::ExecutionOutput first = executor.step(31.0);
  ASSERT_TRUE(first.has_executed_feedback);
  ASSERT_TRUE(first.has_segment_complete);
  const std_msgs::Header completion = wp::toStageCompleteMessage(
      first.segment_complete, conversion.compatibility_state, ros::Time(31.0));
  EXPECT_EQ(completion.seq, 2U);
  EXPECT_EQ(completion.frame_id, "BLADE_YELLOW");
  EXPECT_EQ(completion.stamp, ros::Time(31.0));

  const wp::ExecutionOutput second = executor.step(31.05);
  EXPECT_FALSE(second.has_executed_feedback);
  EXPECT_FALSE(second.has_segment_complete);
}

TEST(BladeExecutorRos, InvalidNumericFrameAndTimeAreRejected) {
  wp::InspectionPathSnapshot path;
  std::string error;
  auto invalid_path = pathArray();
  invalid_path.paths.front().points.front().flight_point.x =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(wp::toInspectionPathSnapshot(invalid_path, "yellow", &path,
                                            &error));
  invalid_path = pathArray();
  invalid_path.paths.front().points.front().header.frame_id.clear();
  EXPECT_FALSE(wp::toInspectionPathSnapshot(invalid_path, "yellow", &path,
                                            &error));

  nav_msgs::Odometry odom;
  odom.header.frame_id = "map";
  odom.header.stamp = ros::Time(32.0);
  odom.pose.pose.orientation.w = 1.0;
  wp::VehicleStateSnapshot vehicle;
  ASSERT_TRUE(wp::toVehicleStateSnapshot(odom, &vehicle, &error)) << error;
  EXPECT_EQ(vehicle.frame, "map");
  EXPECT_DOUBLE_EQ(vehicle.yaw, 0.0);
  odom.header.stamp = ros::Time(0);
  EXPECT_FALSE(wp::toVehicleStateSnapshot(odom, &vehicle, &error));
  odom.header.stamp = ros::Time(32.0);
  odom.twist.twist.linear.z =
      std::numeric_limits<double>::infinity();
  EXPECT_FALSE(wp::toVehicleStateSnapshot(odom, &vehicle, &error));
}

TEST(BladeExecutorRos, ActiveSpeedUsesExistingFaceClassification) {
  wp::ActivePointFeedback feedback;
  feedback.logical.face_id = "yellow";
  EXPECT_FLOAT_EQ(wp::toActiveSpeedMessage(feedback, 0.8, 0.5).data, 0.8F);
  feedback.logical.face_id = "transition";
  EXPECT_FLOAT_EQ(wp::toActiveSpeedMessage(feedback, 0.8, 0.5).data, 0.5F);
}
