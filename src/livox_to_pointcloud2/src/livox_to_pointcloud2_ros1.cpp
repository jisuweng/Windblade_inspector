#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <mutex>
#include <string>

#include <livox_laser_simulation/CustomMsg.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <livox_to_pointcloud2/livox_converter.hpp>

namespace livox_to_pointcloud2
{

class LivoxToPointCloud2
{
public:
  LivoxToPointCloud2() : nh_(), private_nh_("~")
  {
    loadParameters();
    if (publish_debug_pcl2_ && !debug_pcl2_topic_.empty())
    {
      debug_pcl2_publisher_ =
          nh_.advertise<sensor_msgs::PointCloud2>(debug_pcl2_topic_, queue_size_);
    }
    if (publish_map_pcl2_ && !map_pcl2_topic_.empty())
    {
      map_pcl2_publisher_ =
          nh_.advertise<sensor_msgs::PointCloud2>(map_pcl2_topic_, queue_size_);
    }
    cropped_publisher_ =
        nh_.advertise<livox_laser_simulation::CustomMsg>(cropped_topic_, queue_size_);
    odom_subscriber_ = nh_.subscribe(odom_topic_, 20, &LivoxToPointCloud2::odomCallback,
                                     this, ros::TransportHints().tcpNoDelay());
    subscriber_ = nh_.subscribe(input_topic_, queue_size_, &LivoxToPointCloud2::cloudCallback,
                                this, ros::TransportHints().tcpNoDelay());

    const FilterConfig& config = converter_.config();
    ROS_INFO_STREAM("[LivoxToPointCloud2] subscribing to livox_laser_simulation/CustomMsg: "
                    << input_topic_);
    if (publish_debug_pcl2_ && !debug_pcl2_topic_.empty())
    {
      ROS_INFO_STREAM("[LivoxToPointCloud2] cropped debug PointCloud2: " << debug_pcl2_topic_
                      << " (" << map_frame_id_ << " frame)");
    }
    else
    {
      ROS_INFO_STREAM("[LivoxToPointCloud2] cropped debug PointCloud2 output disabled");
    }
    if (publish_map_pcl2_ && !map_pcl2_topic_.empty())
    {
      ROS_INFO_STREAM("[LivoxToPointCloud2] raw map PointCloud2: " << map_pcl2_topic_
                      << " (" << map_frame_id_ << " frame)");
    }
    ROS_INFO_STREAM("[LivoxToPointCloud2] subscribing odom for map PointCloud2: "
                    << odom_topic_);
    ROS_INFO_STREAM("[LivoxToPointCloud2] cropped Livox CustomMsg: " << cropped_topic_);
    ROS_INFO_STREAM("[LivoxToPointCloud2] horizontal_fov=" << config.horizontal_fov_deg
                    << " deg, vertical_fov=" << config.vertical_fov_deg
                    << " deg, use_vertical_fov=" << (config.use_vertical_fov ? "true" : "false")
                    << ", range=[" << config.min_range << ", "
                    << (std::isfinite(config.max_range) ? std::to_string(config.max_range) : "inf")
                    << "] m (" << (config.use_3d_range ? "3D" : "2D horizontal")
                    << "), z=[" << config.z_min << ", " << config.z_max << "]"
                    << ", x_min=" << config.x_min
                    << ", y_abs=" << config.y_abs
                    << ", filter_frame_xyz=[" << config.filter_frame_x << ", "
                    << config.filter_frame_y << ", " << config.filter_frame_z << "]"
                    << ", filter_frame_rpy=[" << config.filter_frame_roll << ", "
                    << config.filter_frame_pitch << ", " << config.filter_frame_yaw << "]"
                    << ", lidar_to_body_xyz=[" << lidar_to_body_x_ << ", "
                    << lidar_to_body_y_ << ", " << lidar_to_body_z_ << "]"
                    << ", lidar_to_body_rpy=[" << lidar_to_body_roll_ << ", "
                    << lidar_to_body_pitch_ << ", " << lidar_to_body_yaw_ << "]"
                    << ", forward_axis=+X");
  }

private:
  struct Point3
  {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
  };

  void loadParameters()
  {
    private_nh_.param<std::string>("input_topic", input_topic_, "/livox/lidar");
    private_nh_.param<std::string>("cropped_topic", cropped_topic_, "/livox/lidar_filtered");
    private_nh_.param<std::string>("debug_pcl2_topic", debug_pcl2_topic_,
                                   "/livox/debug/lidar_filtered_pcl2");
    private_nh_.param<std::string>("map_pcl2_topic", map_pcl2_topic_, "/livox/lidar_pcl2");
    private_nh_.param<std::string>("odom_topic", odom_topic_, "/wtb/odom");
    private_nh_.param<std::string>("map_frame_id", map_frame_id_, "map");
    private_nh_.param<bool>("publish_debug_pcl2", publish_debug_pcl2_, true);
    private_nh_.param<bool>("publish_map_pcl2", publish_map_pcl2_, true);
    private_nh_.param<int>("queue_size", queue_size_, 10);

    FilterConfig config;
    private_nh_.param<double>("horizontal_fov_deg", config.horizontal_fov_deg, 80.0);
    private_nh_.param<double>("vertical_fov_deg", config.vertical_fov_deg, 80.0);
    private_nh_.param<double>("min_range", config.min_range, 0.0);
    private_nh_.param<double>("max_range", config.max_range, -1.0);
    private_nh_.param<bool>("use_3d_range", config.use_3d_range, false);
    private_nh_.param<bool>("use_vertical_fov", config.use_vertical_fov, false);
    private_nh_.param<double>("z_min", config.z_min, config.z_min);
    private_nh_.param<double>("z_max", config.z_max, config.z_max);
    private_nh_.param<double>("x_min", config.x_min, config.x_min);
    private_nh_.param<double>("y_abs", config.y_abs, config.y_abs);
    private_nh_.param<double>("filter_frame_x", config.filter_frame_x, 0.0);
    private_nh_.param<double>("filter_frame_y", config.filter_frame_y, 0.0);
    private_nh_.param<double>("filter_frame_z", config.filter_frame_z, 0.0);
    private_nh_.param<double>("filter_frame_roll", config.filter_frame_roll, 0.0);
    private_nh_.param<double>("filter_frame_pitch", config.filter_frame_pitch, 0.0);
    private_nh_.param<double>("filter_frame_yaw", config.filter_frame_yaw, 0.0);
    private_nh_.param<std::string>("output_frame_id", config.output_frame_id, "");
    converter_.setConfig(config);

    private_nh_.param<double>("lidar_to_body_x", lidar_to_body_x_, config.filter_frame_x);
    private_nh_.param<double>("lidar_to_body_y", lidar_to_body_y_, config.filter_frame_y);
    private_nh_.param<double>("lidar_to_body_z", lidar_to_body_z_, config.filter_frame_z);
    private_nh_.param<double>("lidar_to_body_roll", lidar_to_body_roll_, config.filter_frame_roll);
    private_nh_.param<double>("lidar_to_body_pitch", lidar_to_body_pitch_, config.filter_frame_pitch);
    private_nh_.param<double>("lidar_to_body_yaw", lidar_to_body_yaw_, config.filter_frame_yaw);

    queue_size_ = std::max(1, queue_size_);
  }

  void odomCallback(const nav_msgs::OdometryConstPtr& input)
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    latest_odom_ = *input;
    has_odom_ = true;
  }

  void cloudCallback(const livox_laser_simulation::CustomMsgConstPtr& input)
  {
    const ConversionResult result = converter_.convert(*input);

    sensor_msgs::PointCloud2 cropped_map_pcl2 = *result.cropped_pointcloud2;
    const bool has_cropped_map_cloud = transformPointCloud2ToMap(cropped_map_pcl2);

    sensor_msgs::PointCloud2 raw_map_pcl2 = *converter_.toPointCloud2(*input);
    const bool has_raw_map_cloud = transformPointCloud2ToMap(raw_map_pcl2);

    if (has_cropped_map_cloud && publish_debug_pcl2_ && debug_pcl2_publisher_)
    {
      debug_pcl2_publisher_.publish(cropped_map_pcl2);
    }
    if (has_raw_map_cloud && publish_map_pcl2_ && map_pcl2_publisher_)
    {
      map_pcl2_publisher_.publish(raw_map_pcl2);
    }
    cropped_publisher_.publish(result.cropped);

    const double keep_percentage =
        100.0 * static_cast<double>(result.kept_count) /
        std::max<std::size_t>(1, result.input_count);
    ROS_INFO_STREAM_THROTTLE(5.0, "[LivoxToPointCloud2] converted " << result.input_count
                                                                    << " points, cropped to "
                                                                    << result.kept_count << " ("
                                                                    << keep_percentage
                                                                    << "%), frame_id="
                                                                    << result.cropped.header.frame_id
                                                                    << ", raw_pcl2_frame_id="
                                                                    << (has_raw_map_cloud
                                                                            ? raw_map_pcl2.header.frame_id
                                                                            : "waiting_for_odom")
                                                                    << ", cropped_pcl2_frame_id="
                                                                    << (has_cropped_map_cloud
                                                                            ? cropped_map_pcl2.header.frame_id
                                                                            : "waiting_for_odom"));
  }

  bool getLatestOdom(nav_msgs::Odometry& odom) const
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (!has_odom_)
    {
      return false;
    }
    odom = latest_odom_;
    return true;
  }

  bool transformPointCloud2ToMap(sensor_msgs::PointCloud2& cloud) const
  {
    nav_msgs::Odometry odom;
    if (!getLatestOdom(odom))
    {
      ROS_WARN_THROTTLE(1.0,
                        "[LivoxToPointCloud2] waiting for odom on %s before publishing map PointCloud2",
                        odom_topic_.c_str());
      return false;
    }

    const std::size_t point_count =
        static_cast<std::size_t>(cloud.width) * static_cast<std::size_t>(cloud.height);
    if (cloud.point_step < 12 || cloud.data.size() < point_count * cloud.point_step)
    {
      ROS_WARN_THROTTLE(1.0,
                        "[LivoxToPointCloud2] unexpected PointCloud2 layout; cannot transform to map");
      return false;
    }

    for (std::size_t i = 0; i < point_count; ++i)
    {
      std::uint8_t* point_data = cloud.data.data() + i * cloud.point_step;
      float x = 0.0F;
      float y = 0.0F;
      float z = 0.0F;
      std::memcpy(&x, point_data + 0, sizeof(float));
      std::memcpy(&y, point_data + 4, sizeof(float));
      std::memcpy(&z, point_data + 8, sizeof(float));

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
      {
        continue;
      }

      const Point3 point_map = lidarPointToMap(Point3{x, y, z}, odom);
      x = static_cast<float>(point_map.x);
      y = static_cast<float>(point_map.y);
      z = static_cast<float>(point_map.z);
      std::memcpy(point_data + 0, &x, sizeof(float));
      std::memcpy(point_data + 4, &y, sizeof(float));
      std::memcpy(point_data + 8, &z, sizeof(float));
    }

    cloud.header.frame_id = map_frame_id_;
    return true;
  }

  Point3 lidarPointToMap(const Point3& point_lidar, const nav_msgs::Odometry& odom) const
  {
    const Point3 point_body =
        applyRpyAndTranslation(point_lidar,
                               lidar_to_body_roll_,
                               lidar_to_body_pitch_,
                               lidar_to_body_yaw_,
                               lidar_to_body_x_,
                               lidar_to_body_y_,
                               lidar_to_body_z_);

    double qw = odom.pose.pose.orientation.w;
    double qx = odom.pose.pose.orientation.x;
    double qy = odom.pose.pose.orientation.y;
    double qz = odom.pose.pose.orientation.z;
    const double norm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (norm > 1e-12 && std::isfinite(norm))
    {
      qw /= norm;
      qx /= norm;
      qy /= norm;
      qz /= norm;
    }
    else
    {
      qw = 1.0;
      qx = 0.0;
      qy = 0.0;
      qz = 0.0;
    }

    Point3 point_map = rotateByQuaternion(point_body, qw, qx, qy, qz);
    point_map.x += odom.pose.pose.position.x;
    point_map.y += odom.pose.pose.position.y;
    point_map.z += odom.pose.pose.position.z;
    return point_map;
  }

  static Point3 applyRpyAndTranslation(const Point3& p,
                                       const double roll,
                                       const double pitch,
                                       const double yaw,
                                       const double tx,
                                       const double ty,
                                       const double tz)
  {
    const double cr = std::cos(roll);
    const double sr = std::sin(roll);
    const double cp = std::cos(pitch);
    const double sp = std::sin(pitch);
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);

    Point3 out;
    out.x = cy * cp * p.x + (cy * sp * sr - sy * cr) * p.y +
            (cy * sp * cr + sy * sr) * p.z + tx;
    out.y = sy * cp * p.x + (sy * sp * sr + cy * cr) * p.y +
            (sy * sp * cr - cy * sr) * p.z + ty;
    out.z = -sp * p.x + cp * sr * p.y + cp * cr * p.z + tz;
    return out;
  }

  static Point3 rotateByQuaternion(const Point3& p,
                                   const double qw,
                                   const double qx,
                                   const double qy,
                                   const double qz)
  {
    const double xx = qx * qx;
    const double yy = qy * qy;
    const double zz = qz * qz;
    const double xy = qx * qy;
    const double xz = qx * qz;
    const double yz = qy * qz;
    const double wx = qw * qx;
    const double wy = qw * qy;
    const double wz = qw * qz;

    Point3 out;
    out.x = (1.0 - 2.0 * (yy + zz)) * p.x + 2.0 * (xy - wz) * p.y +
            2.0 * (xz + wy) * p.z;
    out.y = 2.0 * (xy + wz) * p.x + (1.0 - 2.0 * (xx + zz)) * p.y +
            2.0 * (yz - wx) * p.z;
    out.z = 2.0 * (xz - wy) * p.x + 2.0 * (yz + wx) * p.y +
            (1.0 - 2.0 * (xx + yy)) * p.z;
    return out;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber subscriber_;
  ros::Subscriber odom_subscriber_;
  ros::Publisher debug_pcl2_publisher_;
  ros::Publisher map_pcl2_publisher_;
  ros::Publisher cropped_publisher_;
  LivoxConverter converter_;

  std::string input_topic_;
  std::string cropped_topic_;
  std::string debug_pcl2_topic_;
  std::string map_pcl2_topic_;
  std::string odom_topic_;
  std::string map_frame_id_;
  bool publish_debug_pcl2_ = true;
  bool publish_map_pcl2_ = true;
  int queue_size_ = 10;

  double lidar_to_body_x_ = 0.0;
  double lidar_to_body_y_ = 0.0;
  double lidar_to_body_z_ = 0.0;
  double lidar_to_body_roll_ = 0.0;
  double lidar_to_body_pitch_ = 0.0;
  double lidar_to_body_yaw_ = 0.0;

  nav_msgs::Odometry latest_odom_;
  bool has_odom_ = false;
  mutable std::mutex odom_mutex_;
};

}  // namespace livox_to_pointcloud2

int main(int argc, char** argv)
{
  ros::init(argc, argv, "livox_to_pointcloud2");
  livox_to_pointcloud2::LivoxToPointCloud2 node;
  ros::spin();
  return 0;
}
