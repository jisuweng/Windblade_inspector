#include <gtest/gtest.h>

#include "wtb_perception/blade/blade_geometry_ros.hpp"

namespace wtb_perception {
namespace {

void expectVector(const Eigen::Vector3d& actual, double x, double y, double z) {
  EXPECT_DOUBLE_EQ(actual.x(), x);
  EXPECT_DOUBLE_EQ(actual.y(), y);
  EXPECT_DOUBLE_EQ(actual.z(), z);
}

wtb_interfaces::BladeBBox representativeMessage() {
  wtb_interfaces::BladeBBox message;
  message.header.frame_id = "map";
  message.header.stamp = ros::Time(17U, 230U);
  message.blade_id = 2;
  message.origin.x = 1.25;
  message.origin.y = -2.5;
  message.origin.z = 3.75;
  message.e_long.x = -1.0;
  message.e_long.y = 0.25;
  message.e_long.z = 0.5;
  message.e_width.x = 0.75;
  message.e_width.y = -0.5;
  message.e_width.z = -1.0;
  message.e_thickness.x = -0.125;
  message.e_thickness.y = 1.0;
  message.e_thickness.z = -0.25;
  message.s_min = -4.0;
  message.s_max = 9.5;
  message.blade_width_min = -0.4;
  message.blade_width_max = 0.8;
  message.blade_thickness_min = -0.2;
  message.blade_thickness_max = 0.6;
  message.flight_width_min = -1.4;
  message.flight_width_max = 1.8;
  message.flight_thickness_min = -1.2;
  message.flight_thickness_max = 1.6;
  message.valid = true;
  message.stable = false;
  message.frozen = true;
  message.status = "FINISHED|YELLOW_ALIGNED_FINAL";
  message.last_cloud_stamp = ros::Time(15U, 7U);
  message.last_extension_stamp = ros::Time(16U, 8U);
  return message;
}

void expectGeometry(const BladeGeometry& geometry) {
  EXPECT_EQ(geometry.blade_id, 2);
  EXPECT_EQ(geometry.frame_id, "map");
  EXPECT_EQ(geometry.stamp.sec, 17U);
  EXPECT_EQ(geometry.stamp.nsec, 230U);
  expectVector(geometry.origin, 1.25, -2.5, 3.75);
  expectVector(geometry.u_span, -1.0, 0.25, 0.5);
  expectVector(geometry.u_chord, 0.75, -0.5, -1.0);
  expectVector(geometry.u_normal, -0.125, 1.0, -0.25);
  EXPECT_DOUBLE_EQ(geometry.s_min, -4.0);
  EXPECT_DOUBLE_EQ(geometry.s_max, 9.5);
  EXPECT_DOUBLE_EQ(geometry.blade_width_min, -0.4);
  EXPECT_DOUBLE_EQ(geometry.blade_width_max, 0.8);
  EXPECT_DOUBLE_EQ(geometry.blade_thickness_min, -0.2);
  EXPECT_DOUBLE_EQ(geometry.blade_thickness_max, 0.6);
  EXPECT_DOUBLE_EQ(geometry.flight_width_min, -1.4);
  EXPECT_DOUBLE_EQ(geometry.flight_width_max, 1.8);
  EXPECT_DOUBLE_EQ(geometry.flight_thickness_min, -1.2);
  EXPECT_DOUBLE_EQ(geometry.flight_thickness_max, 1.6);
  EXPECT_TRUE(geometry.valid);
  EXPECT_FALSE(geometry.stable);
  EXPECT_TRUE(geometry.frozen);
  EXPECT_EQ(geometry.status, "FINISHED|YELLOW_ALIGNED_FINAL");
  EXPECT_EQ(geometry.last_cloud_stamp.sec, 15U);
  EXPECT_EQ(geometry.last_cloud_stamp.nsec, 7U);
  EXPECT_EQ(geometry.last_extension_stamp.sec, 16U);
  EXPECT_EQ(geometry.last_extension_stamp.nsec, 8U);
}

TEST(BladeGeometryContract, RepresentativeConstruction) {
  BladeGeometry geometry;
  geometry.blade_id = 3;
  geometry.frame_id = "rotor";
  geometry.stamp = TimeStamp{1U, 2U};
  geometry.u_span = Eigen::Vector3d(-2.0, 3.0, -4.0);
  geometry.flight_width_min = -7.0;
  geometry.blade_width_min = -1.0;
  geometry.status = "BUILDING";

  EXPECT_EQ(geometry.blade_id, 3);
  EXPECT_EQ(geometry.frame_id, "rotor");
  EXPECT_EQ(geometry.stamp.nsec, 2U);
  expectVector(geometry.u_span, -2.0, 3.0, -4.0);
  EXPECT_DOUBLE_EQ(geometry.flight_width_min, -7.0);
  EXPECT_DOUBLE_EQ(geometry.blade_width_min, -1.0);
  EXPECT_EQ(geometry.status, "BUILDING");
}

TEST(BladeGeometryContract, BladeBBoxToGeometryPreservesEveryField) {
  expectGeometry(bladeBBoxToGeometry(representativeMessage()));
}

TEST(BladeGeometryContract, GeometryToBladeBBoxPreservesEveryField) {
  const auto message = geometryToBladeBBox(
      bladeBBoxToGeometry(representativeMessage()));
  EXPECT_EQ(message, representativeMessage());
}

TEST(BladeGeometryContract, BothRoundTripsPreserveContract) {
  const auto original_message = representativeMessage();
  EXPECT_EQ(geometryToBladeBBox(bladeBBoxToGeometry(original_message)),
            original_message);

  const BladeGeometry original_geometry = bladeBBoxToGeometry(original_message);
  expectGeometry(bladeBBoxToGeometry(geometryToBladeBBox(original_geometry)));
}

}  // namespace
}  // namespace wtb_perception
int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
