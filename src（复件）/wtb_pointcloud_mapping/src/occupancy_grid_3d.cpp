#include "wtb_pointcloud_mapping/occupancy_grid_3d.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace wtb_pointcloud_mapping
{

namespace
{
bool isFiniteVector(const Eigen::Vector3d& v)
{
  return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

pcl::PointCloud<pcl::PointXYZI>::Ptr centersToCloud(const std::vector<Eigen::Vector3d>& centers,
                                                    double intensity)
{
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
  cloud->points.reserve(centers.size());
  for (const auto& center : centers)
  {
    pcl::PointXYZI p;
    p.x = static_cast<float>(center.x());
    p.y = static_cast<float>(center.y());
    p.z = static_cast<float>(center.z());
    p.intensity = static_cast<float>(intensity);
    cloud->points.push_back(p);
  }
  cloud->height = 1;
  cloud->width = static_cast<std::uint32_t>(cloud->points.size());
  cloud->is_dense = false;
  return cloud;
}
}  // namespace

std::size_t VoxelKeyHash::operator()(const VoxelKey& key) const
{
  std::size_t seed = 0;
  const auto mix = [&seed](int value) {
    seed ^= std::hash<int>()(value) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
  };
  mix(key.x);
  mix(key.y);
  mix(key.z);
  return seed;
}

OccupancyGrid3D::OccupancyGrid3D(double resolution)
  : resolution_(0.2),
    inv_resolution_(5.0),
    log_odds_hit_(0.85),
    log_odds_miss_(-0.40),
    log_odds_min_(-2.0),
    log_odds_max_(3.5),
    occupied_threshold_(1.0),
    free_threshold_(-1.0)
{
  setResolution(resolution);
}

void OccupancyGrid3D::setResolution(double resolution)
{
  if (resolution <= 0.0 || !std::isfinite(resolution))
  {
    resolution = 0.2;
  }
  resolution_ = resolution;
  inv_resolution_ = 1.0 / resolution_;
  voxels_.clear();
}

void OccupancyGrid3D::setLogOddsParams(double hit,
                                       double miss,
                                       double min_l,
                                       double max_l,
                                       double occupied_th,
                                       double free_th)
{
  log_odds_hit_ = hit;
  log_odds_miss_ = miss;
  log_odds_min_ = std::min(min_l, max_l);
  log_odds_max_ = std::max(min_l, max_l);
  occupied_threshold_ = occupied_th;
  free_threshold_ = free_th;
}

VoxelKey OccupancyGrid3D::pointToKey(const Eigen::Vector3d& p) const
{
  return VoxelKey{
      static_cast<int>(std::floor(p.x() * inv_resolution_)),
      static_cast<int>(std::floor(p.y() * inv_resolution_)),
      static_cast<int>(std::floor(p.z() * inv_resolution_))};
}

Eigen::Vector3d OccupancyGrid3D::keyToCenter(const VoxelKey& key) const
{
  return Eigen::Vector3d((static_cast<double>(key.x) + 0.5) * resolution_,
                         (static_cast<double>(key.y) + 0.5) * resolution_,
                         (static_cast<double>(key.z) + 0.5) * resolution_);
}

void OccupancyGrid3D::updateRay(const Eigen::Vector3d& sensor_origin,
                                const Eigen::Vector3d& hit_point,
                                double max_ray_length)
{
  if (!isFiniteVector(sensor_origin) || !isFiniteVector(hit_point) ||
      max_ray_length <= 0.0 || !std::isfinite(max_ray_length))
  {
    return;
  }

  Eigen::Vector3d ray = hit_point - sensor_origin;
  const double range = ray.norm();
  if (range < std::numeric_limits<double>::epsilon())
  {
    updateOccupiedVoxel(pointToKey(hit_point));
    return;
  }

  const Eigen::Vector3d dir = ray / range;
  const bool has_hit = range <= max_ray_length;
  const double trace_length = has_hit ? range : max_ray_length;
  const VoxelKey hit_key = pointToKey(hit_point);

  // Conservative discrete ray-casting: mark sampled voxels before the endpoint as free.
  const double step = std::max(resolution_ * 0.5, 1e-6);
  const int num_steps = static_cast<int>(std::floor(trace_length / step));
  for (int i = 0; i <= num_steps; ++i)
  {
    const double s = std::min(static_cast<double>(i) * step, trace_length);
    const Eigen::Vector3d sample = sensor_origin + dir * s;
    const VoxelKey key = pointToKey(sample);
    if (has_hit && key == hit_key)
    {
      continue;
    }
    updateFreeVoxel(key);
  }

  if (has_hit)
  {
    updateOccupiedVoxel(hit_key);
  }
}

void OccupancyGrid3D::updatePointCloud(
    const Eigen::Vector3d& sensor_origin,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_world,
    double max_ray_length)
{
  if (!cloud_world || cloud_world->empty() || !isFiniteVector(sensor_origin))
  {
    return;
  }

  for (const auto& point : cloud_world->points)
  {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
    {
      continue;
    }
    updateRay(sensor_origin, Eigen::Vector3d(point.x, point.y, point.z), max_ray_length);
  }
}

std::size_t OccupancyGrid3D::pruneOutsideWindow(const Eigen::Vector3d& center,
                                                double radius_xy,
                                                double below,
                                                double above)
{
  if (!isFiniteVector(center))
  {
    return 0;
  }
  radius_xy = std::max(0.0, radius_xy);
  below = std::max(0.0, below);
  above = std::max(0.0, above);
  if (radius_xy <= 0.0 && below <= 0.0 && above <= 0.0)
  {
    return 0;
  }

  const double radius_squared = radius_xy * radius_xy;
  std::size_t removed = 0;
  for (auto it = voxels_.begin(); it != voxels_.end();)
  {
    const Eigen::Vector3d point = keyToCenter(it->first);
    const double dx = point.x() - center.x();
    const double dy = point.y() - center.y();
    const bool outside_xy = radius_xy > 0.0 &&
        dx * dx + dy * dy > radius_squared;
    const bool below_window = below > 0.0 && point.z() < center.z() - below;
    const bool above_window = above > 0.0 && point.z() > center.z() + above;
    if (outside_xy || below_window || above_window)
    {
      it = voxels_.erase(it);
      ++removed;
    }
    else
    {
      ++it;
    }
  }
  return removed;
}

std::vector<Eigen::Vector3d> OccupancyGrid3D::getOccupiedCenters() const
{
  std::vector<Eigen::Vector3d> centers;
  centers.reserve(voxels_.size());
  for (const auto& item : voxels_)
  {
    if (isOccupiedData(item.second))
    {
      centers.push_back(keyToCenter(item.first));
    }
  }
  return centers;
}

std::vector<Eigen::Vector3d> OccupancyGrid3D::getFreeCenters() const
{
  std::vector<Eigen::Vector3d> centers;
  centers.reserve(voxels_.size());
  for (const auto& item : voxels_)
  {
    if (isFreeData(item.second))
    {
      centers.push_back(keyToCenter(item.first));
    }
  }
  return centers;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr OccupancyGrid3D::getOccupiedCloud() const
{
  return centersToCloud(getOccupiedCenters(), 100.0);
}

pcl::PointCloud<pcl::PointXYZI>::Ptr OccupancyGrid3D::getFreeCloud() const
{
  return centersToCloud(getFreeCenters(), 20.0);
}

std::size_t OccupancyGrid3D::size() const
{
  return voxels_.size();
}

std::size_t OccupancyGrid3D::countOccupied() const
{
  std::size_t count = 0;
  for (const auto& item : voxels_)
  {
    if (isOccupiedData(item.second))
    {
      ++count;
    }
  }
  return count;
}

bool OccupancyGrid3D::isOccupiedData(const VoxelData& data) const
{
  return data.log_odds >= occupied_threshold_;
}

bool OccupancyGrid3D::isFreeData(const VoxelData& data) const
{
  return data.log_odds <= free_threshold_;
}

void OccupancyGrid3D::updateFreeVoxel(const VoxelKey& key)
{
  VoxelData& data = voxels_[key];
  data.log_odds = clampLogOdds(data.log_odds + log_odds_miss_);
}

void OccupancyGrid3D::updateOccupiedVoxel(const VoxelKey& key)
{
  VoxelData& data = voxels_[key];
  data.log_odds = clampLogOdds(data.log_odds + log_odds_hit_);
}

double OccupancyGrid3D::clampLogOdds(double value) const
{
  return std::max(log_odds_min_, std::min(log_odds_max_, value));
}

}  // namespace wtb_pointcloud_mapping
