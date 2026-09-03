#include <gtest/gtest.h>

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

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
