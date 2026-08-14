#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>

#include <gtest/gtest.h>
#include <livox_laser_simulation/CustomMsg.h>

#include <livox_to_pointcloud2/livox_converter.hpp>

namespace
{

livox_laser_simulation::CustomPoint pointAtAngles(const double horizontal_deg,
                                                   const double vertical_deg)
{
  constexpr double kPi = 3.14159265358979323846;
  const double horizontal = horizontal_deg * kPi / 180.0;
  const double vertical = vertical_deg * kPi / 180.0;
  const double horizontal_range = std::cos(vertical);

  livox_laser_simulation::CustomPoint point;
  point.x = static_cast<float>(horizontal_range * std::cos(horizontal));
  point.y = static_cast<float>(horizontal_range * std::sin(horizontal));
  point.z = static_cast<float>(std::sin(vertical));
  point.reflectivity = 42;
  return point;
}

float readFloat(const sensor_msgs::PointCloud2& cloud, const std::size_t point_index,
                const std::size_t field_offset)
{
  float value = 0.0F;
  std::memcpy(&value, cloud.data.data() + point_index * cloud.point_step + field_offset,
              sizeof(value));
  return value;
}

TEST(LivoxConverter, PublishesCroppedPointCloud2AndCroppedLivoxCloud)
{
  livox_laser_simulation::CustomMsg input;
  input.header.frame_id = "livox_link";
  input.timebase = 123456U;
  input.lidar_id = 7U;
  input.points = {
      pointAtAngles(0.0, 0.0),
      pointAtAngles(39.9, 0.0),
      pointAtAngles(-39.9, 39.9),
      pointAtAngles(40.1, 0.0),
      pointAtAngles(0.0, -40.1),
      pointAtAngles(180.0, 0.0),
  };
  livox_laser_simulation::CustomPoint invalid;
  invalid.x = std::numeric_limits<float>::quiet_NaN();
  input.points.push_back(invalid);
  input.point_num = input.points.size();

  livox_to_pointcloud2::LivoxConverter converter;
  const livox_to_pointcloud2::ConversionResult result = converter.convert(input);

  EXPECT_EQ(7U, result.input_count);
  EXPECT_EQ(4U, result.kept_count);
  ASSERT_EQ(4U, result.cropped_pointcloud2->width);
  ASSERT_EQ(4U, result.cropped.point_num);
  ASSERT_EQ(4U, result.cropped.points.size());
  EXPECT_TRUE(result.cropped_pointcloud2->is_dense);
  EXPECT_EQ("livox_link", result.cropped_pointcloud2->header.frame_id);
  EXPECT_EQ("livox_link", result.cropped.header.frame_id);
  EXPECT_EQ(input.timebase, result.cropped.timebase);
  EXPECT_EQ(input.lidar_id, result.cropped.lidar_id);
  EXPECT_FLOAT_EQ(42.0F, readFloat(*result.cropped_pointcloud2, 0, 16));
  EXPECT_EQ(42U, result.cropped.points[0].reflectivity);
}

TEST(LivoxConverter, RangeAffectsBothCroppedOutputsAndFrameOverrideAffectsBoth)
{
  livox_laser_simulation::CustomMsg input;
  input.header.frame_id = "sensor";
  input.points = { pointAtAngles(0.0, 0.0), pointAtAngles(0.0, 0.0) };
  input.points[0].x *= 0.5F;
  input.points[1].x *= 2.0F;
  input.point_num = input.points.size();

  livox_to_pointcloud2::FilterConfig config;
  config.min_range = 1.0;
  config.max_range = 3.0;
  config.output_frame_id = "body";
  livox_to_pointcloud2::LivoxConverter converter(config);
  const livox_to_pointcloud2::ConversionResult result = converter.convert(input);

  EXPECT_EQ(1U, result.cropped_pointcloud2->width);
  ASSERT_EQ(1U, result.cropped.point_num);
  ASSERT_EQ(1U, result.cropped.points.size());
  EXPECT_EQ("body", result.cropped_pointcloud2->header.frame_id);
  EXPECT_EQ("body", result.cropped.header.frame_id);
  EXPECT_FLOAT_EQ(2.0F, result.cropped.points[0].x);
}

TEST(LivoxConverter, DefaultRangeRejectsPointsFartherThanSeventyMetres)
{
  livox_laser_simulation::CustomMsg input;
  input.header.frame_id = "livox_link";
  input.points = {pointAtAngles(0.0, 0.0), pointAtAngles(0.0, 0.0)};
  input.points[0].x = 70.0F;
  input.points[1].x = 70.01F;
  input.point_num = input.points.size();

  livox_to_pointcloud2::LivoxConverter converter;
  const livox_to_pointcloud2::ConversionResult result = converter.convert(input);

  ASSERT_EQ(1U, result.cropped.point_num);
  EXPECT_FLOAT_EQ(70.0F, result.cropped.points[0].x);
}

TEST(LivoxConverter, DefaultHeightFilterRejectsGroundPoints)
{
  livox_laser_simulation::CustomMsg input;
  input.header.frame_id = "livox_link";
  input.points = {pointAtAngles(0.0, 0.0), pointAtAngles(0.0, 0.0)};
  input.points[0].x = 5.0F;
  input.points[0].z = -0.99F;
  input.points[1].x = 5.0F;
  input.points[1].z = -1.01F;
  input.point_num = input.points.size();

  livox_to_pointcloud2::LivoxConverter converter;
  const livox_to_pointcloud2::ConversionResult result = converter.convert(input);

  ASSERT_EQ(1U, result.cropped.point_num);
  EXPECT_FLOAT_EQ(-0.99F, result.cropped.points[0].z);
}

TEST(LivoxConverter, CanPublishUncroppedPointCloud2)
{
  livox_laser_simulation::CustomMsg input;
  input.header.frame_id = "livox_link";
  input.points = { pointAtAngles(0.0, 0.0), pointAtAngles(180.0, 0.0) };
  input.points[0].reflectivity = 12;
  input.points[1].reflectivity = 34;
  input.point_num = input.points.size();

  livox_to_pointcloud2::LivoxConverter converter;
  const sensor_msgs::PointCloud2::Ptr cloud = converter.toPointCloud2(input);

  ASSERT_TRUE(cloud);
  EXPECT_EQ(2U, cloud->width);
  EXPECT_EQ("livox_link", cloud->header.frame_id);
  EXPECT_FLOAT_EQ(12.0F, readFloat(*cloud, 0, 16));
  EXPECT_FLOAT_EQ(34.0F, readFloat(*cloud, 1, 16));
}

TEST(LivoxConverter, CanCropInTiltCompensatedFilterFrameWhilePublishingOriginalPoints)
{
  constexpr double kPi = 3.14159265358979323846;
  const double pitch = 30.0 * kPi / 180.0;

  livox_laser_simulation::CustomPoint body_forward_seen_by_tilted_lidar;
  body_forward_seen_by_tilted_lidar.x = static_cast<float>(std::cos(pitch));
  body_forward_seen_by_tilted_lidar.y = 0.0F;
  body_forward_seen_by_tilted_lidar.z = static_cast<float>(std::sin(pitch));
  body_forward_seen_by_tilted_lidar.reflectivity = 11;

  livox_laser_simulation::CustomPoint lidar_forward_after_body_crop;
  lidar_forward_after_body_crop.x = 1.0F;
  lidar_forward_after_body_crop.y = 0.0F;
  lidar_forward_after_body_crop.z = 0.0F;
  lidar_forward_after_body_crop.reflectivity = 22;

  livox_laser_simulation::CustomMsg input;
  input.header.frame_id = "livox_link";
  input.points = { body_forward_seen_by_tilted_lidar, lidar_forward_after_body_crop };
  input.point_num = input.points.size();

  livox_to_pointcloud2::FilterConfig config;
  config.vertical_fov_deg = 10.0;
  config.use_vertical_fov = true;
  config.filter_frame_pitch = pitch;
  livox_to_pointcloud2::LivoxConverter converter(config);
  const livox_to_pointcloud2::ConversionResult result = converter.convert(input);

  ASSERT_EQ(1U, result.cropped.point_num);
  EXPECT_EQ(11U, result.cropped.points[0].reflectivity);
  EXPECT_FLOAT_EQ(body_forward_seen_by_tilted_lidar.x, result.cropped.points[0].x);
  EXPECT_FLOAT_EQ(body_forward_seen_by_tilted_lidar.z, result.cropped.points[0].z);
  EXPECT_EQ("livox_link", result.cropped.header.frame_id);
}

TEST(LivoxConverter, SupportsAsymmetricVerticalFieldOfView)
{
  livox_laser_simulation::CustomMsg input;
  input.points = {
      pointAtAngles(0.0, -6.9),
      pointAtAngles(0.0, 51.9),
      pointAtAngles(0.0, -7.1),
      pointAtAngles(0.0, 52.1),
  };
  input.point_num = input.points.size();

  livox_to_pointcloud2::FilterConfig config;
  config.use_vertical_fov = true;
  config.vertical_min_angle_deg = -7.0;
  config.vertical_max_angle_deg = 52.0;
  livox_to_pointcloud2::LivoxConverter converter(config);
  const livox_to_pointcloud2::ConversionResult result = converter.convert(input);

  ASSERT_EQ(2U, result.cropped.point_num);
}

}  // namespace

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
