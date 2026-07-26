#ifndef WTB_POINTCLOUD_MAPPING_POINTCLOUD_STITCHER_H
#define WTB_POINTCLOUD_MAPPING_POINTCLOUD_STITCHER_H

#include <cstddef>

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace wtb_pointcloud_mapping
{

class PointCloudStitcher
{
public:
  PointCloudStitcher();

  void setGlobalCloudParams(bool enable,
                            double voxel_leaf_size,
                            std::size_t max_points,
                            double window_radius_xy,
                            double window_below,
                            double window_above);

  pcl::PointCloud<pcl::PointXYZI>::Ptr transformToWorld(
      const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_lidar,
      const Eigen::Isometry3d& T_map_lidar);

  void addToGlobalCloud(
      const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_world,
      const Eigen::Vector3d& sensor_origin_world);

  pcl::PointCloud<pcl::PointXYZI>::Ptr getGlobalCloud() const;

  std::size_t globalCloudSize() const;

private:
  void downsampleGlobalCloud();
  void pruneGlobalCloud(const Eigen::Vector3d& sensor_origin_world);

  bool global_enable_;
  double voxel_leaf_size_;
  std::size_t max_points_;
  double window_radius_xy_;
  double window_below_;
  double window_above_;
  int frames_since_downsample_;

  pcl::PointCloud<pcl::PointXYZI>::Ptr global_cloud_;
};

}  // namespace wtb_pointcloud_mapping

#endif  // WTB_POINTCLOUD_MAPPING_POINTCLOUD_STITCHER_H
