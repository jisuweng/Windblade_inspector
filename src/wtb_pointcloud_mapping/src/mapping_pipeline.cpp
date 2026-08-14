#include "wtb_pointcloud_mapping/mapping_pipeline.h"

#include <algorithm>
#include <cmath>

namespace wtb_pointcloud_mapping
{

namespace
{
ros::Duration periodFromRate(double rate)
{
  if (rate <= 0.0 || !std::isfinite(rate))
  {
    return ros::Duration(0.0);
  }
  return ros::Duration(1.0 / rate);
}

pcl::PointCloud<pcl::PointXYZI>::Ptr transformToWorld(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_lidar,
    const Eigen::Isometry3d& T_map_lidar)
{
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_world(new pcl::PointCloud<pcl::PointXYZI>);
  cloud_world->height = 1;
  cloud_world->is_dense = false;

  if (!cloud_lidar || cloud_lidar->empty())
  {
    cloud_world->width = 0;
    return cloud_world;
  }

  cloud_world->points.reserve(cloud_lidar->points.size());
  for (const auto& point_lidar : cloud_lidar->points)
  {
    if (!std::isfinite(point_lidar.x) || !std::isfinite(point_lidar.y) ||
        !std::isfinite(point_lidar.z))
    {
      continue;
    }

    const Eigen::Vector3d point_map =
        T_map_lidar * Eigen::Vector3d(point_lidar.x, point_lidar.y, point_lidar.z);
    if (!std::isfinite(point_map.x()) || !std::isfinite(point_map.y()) ||
        !std::isfinite(point_map.z()))
    {
      continue;
    }

    pcl::PointXYZI point_world;
    point_world.x = static_cast<float>(point_map.x());
    point_world.y = static_cast<float>(point_map.y());
    point_world.z = static_cast<float>(point_map.z());
    point_world.intensity = point_lidar.intensity;
    cloud_world->points.push_back(point_world);
  }

  cloud_world->width = static_cast<std::uint32_t>(cloud_world->points.size());
  return cloud_world;
}
}  // namespace

MappingPipeline::MappingPipeline()
  : occupancy_grid_(0.2),
    occupancy_publish_period_(periodFromRate(2.0))
{
}

void MappingPipeline::configure(const MappingConfig& config)
{
  occupancy_enable_ = config.occupancy_grid.enable;
  occupancy_max_ray_length_ = config.occupancy_grid.max_ray_length;
  occupancy_window_radius_xy_ = std::max(0.0, config.occupancy_grid.window_radius_xy);
  occupancy_window_below_ = std::max(0.0, config.occupancy_grid.window_below);
  occupancy_window_above_ = std::max(0.0, config.occupancy_grid.window_above);
  occupancy_grid_.setResolution(config.occupancy_grid.resolution);
  occupancy_grid_.setLogOddsParams(config.occupancy_grid.log_odds_hit,
                                   config.occupancy_grid.log_odds_miss,
                                   config.occupancy_grid.log_odds_min,
                                   config.occupancy_grid.log_odds_max,
                                   config.occupancy_grid.occupied_threshold,
                                   config.occupancy_grid.free_threshold);
  occupancy_publish_period_ = periodFromRate(config.occupancy_grid.publish_rate);

  publish_free_cloud_ = config.debug.publish_free_cloud;
}

MappingUpdate MappingPipeline::process(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_lidar,
    const Eigen::Isometry3d& T_map_lidar)
{
  MappingUpdate update;
  update.debug.lidar_points = cloud_lidar ? cloud_lidar->points.size() : 0;
  update.current_cloud_world = transformToWorld(cloud_lidar, T_map_lidar);
  update.debug.world_points =
      update.current_cloud_world ? update.current_cloud_world->points.size() : 0;

  update.debug.occupancy_voxels = occupancy_grid_.size();
  update.debug.occupied_voxels = occupancy_grid_.countOccupied();
  return update;
}

MappingUpdate MappingPipeline::processFilteredOccupancy(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_world,
    const Eigen::Vector3d& sensor_origin_world,
    const ros::Time& now)
{
  MappingUpdate update;
  update.debug.world_points = cloud_world ? cloud_world->points.size() : 0;
  if (!occupancy_enable_ || !cloud_world)
  {
    return update;
  }

  occupancy_grid_.updatePointCloud(sensor_origin_world, cloud_world, occupancy_max_ray_length_);
  occupancy_grid_.pruneOutsideWindow(sensor_origin_world,
                                     occupancy_window_radius_xy_,
                                     occupancy_window_below_,
                                     occupancy_window_above_);
  if (shouldPublish(now, last_occupied_publish_time_, occupancy_publish_period_))
  {
    update.occupied_cloud = occupancy_grid_.getOccupiedCloud();
    update.publish_occupied_cloud = true;
    last_occupied_publish_time_ = now;
  }
  if (publish_free_cloud_ &&
      shouldPublish(now, last_free_publish_time_, occupancy_publish_period_))
  {
    update.free_cloud = occupancy_grid_.getFreeCloud();
    update.publish_free_cloud = true;
    last_free_publish_time_ = now;
  }
  update.debug.occupancy_voxels = occupancy_grid_.size();
  update.debug.occupied_voxels = occupancy_grid_.countOccupied();
  return update;
}

bool MappingPipeline::shouldPublish(const ros::Time& now,
                                    const ros::Time& last_publish,
                                    const ros::Duration& period) const
{
  return period.toSec() <= 0.0 || last_publish.isZero() || (now - last_publish) >= period;
}

}  // namespace wtb_pointcloud_mapping
