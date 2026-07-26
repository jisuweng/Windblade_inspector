#ifndef WTB_POINTCLOUD_MAPPING_MAPPING_CONFIG_H
#define WTB_POINTCLOUD_MAPPING_MAPPING_CONFIG_H

#include <string>
#include <vector>

#include <ros/node_handle.h>

namespace wtb_pointcloud_mapping
{

struct InputConfig
{
  std::string cloud_topic = "/livox/lidar_filtered";
  std::string odom_topic = "/iris_0/mavros/vision_odom/odom";
  bool use_tf = false;
  std::string world_frame = "map";
  std::string body_frame = "base_link";
  std::string lidar_frame = "livox_frame";
};

struct SyncConfig
{
  double max_time_diff = 0.05;
  bool strict_time_sync = false;
};

struct ExtrinsicConfig
{
  std::vector<double> lidar_to_body_xyz{0.0, 0.0, 0.0};
  std::vector<double> lidar_to_body_rpy{0.0, 0.0, 0.0};
};

struct GlobalCloudConfig
{
  bool enable = true;
  double voxel_leaf_size = 0.10;
  double publish_rate = 2.0;
  int max_points = 3000000;
  // 以当前雷达位置为中心的有限地图窗口。非正值表示该方向不裁剪，
  // 以保持旧 launch 文件的行为；配置文件可显式启用滑动窗口。
  double window_radius_xy = 0.0;
  double window_below = 0.0;
  double window_above = 0.0;
};

struct OccupancyGridConfig
{
  bool enable = true;
  // World-frame cloud after tower removal.  Raw Livox data must never update
  // the occupancy grid, otherwise the tower becomes a permanent obstacle.
  std::string filtered_cloud_topic = "/wtb/cloud_without_tower";
  double resolution = 0.20;
  double log_odds_hit = 0.85;
  double log_odds_miss = -0.40;
  double log_odds_min = -2.0;
  double log_odds_max = 3.5;
  double occupied_threshold = 1.0;
  double free_threshold = -1.0;
  double max_ray_length = 80.0;
  double publish_rate = 2.0;
  // 与 global_cloud 相同的传感器中心滑动窗口。它清除实际的 log-odds
  // 体素，而非仅在发布时隐藏旧点。
  double window_radius_xy = 0.0;
  double window_below = 0.0;
  double window_above = 0.0;
};

struct PathConfig
{
  bool enable = true;
  std::string topic = "/wtb/uav_path";
  double min_distance = 0.05;
  int max_points = 10000;
};

struct DebugConfig
{
  bool print_timing = true;
  bool publish_free_cloud = false;
};

struct MappingConfig
{
  InputConfig input;
  SyncConfig sync;
  ExtrinsicConfig extrinsic;
  GlobalCloudConfig global_cloud;
  OccupancyGridConfig occupancy_grid;
  PathConfig path;
  DebugConfig debug;
};

MappingConfig loadMappingConfig(ros::NodeHandle& nh, ros::NodeHandle& private_nh);

std::vector<double> ensureVector3(const std::vector<double>& input,
                                  const std::vector<double>& fallback);

}  // namespace wtb_pointcloud_mapping

#endif  // WTB_POINTCLOUD_MAPPING_MAPPING_CONFIG_H
