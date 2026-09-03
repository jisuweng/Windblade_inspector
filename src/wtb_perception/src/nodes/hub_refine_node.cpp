#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Header.h>
#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include "wtb_perception/hub_refine_manager.hpp"

namespace wtb_perception {
namespace {

std::string normalizedFrame(std::string frame) {
  while (!frame.empty() && frame.front() == '/') frame.erase(frame.begin());
  return frame;
}

bool finiteVector(const Eigen::Vector3d& value) {
  return value.array().isFinite().all();
}

geometry_msgs::Point pointMessage(const Eigen::Vector3d& value) {
  geometry_msgs::Point point;
  point.x = value.x();
  point.y = value.y();
  point.z = value.z();
  return point;
}

bool validIdentity(const std_msgs::Header& header) {
  return header.seq > 0 && !header.stamp.isZero() &&
         !normalizedFrame(header.frame_id).empty();
}

bool sameIdentity(const std_msgs::Header& left,
                  const std_msgs::Header& right) {
  return validIdentity(left) && validIdentity(right) &&
         left.seq == right.seq && left.stamp == right.stamp &&
         normalizedFrame(left.frame_id) == normalizedFrame(right.frame_id);
}

}  // namespace

class HubRefineNode {
 public:
  HubRefineNode()
      : private_node_("~"),
        manager_(loadManagerConfig()) {
    loadRuntimeConfig();

    hub_pub_ = node_.advertise<geometry_msgs::PointStamped>(
        "/fermat_hub", 1, true);
    hub_center_pub_ = node_.advertise<geometry_msgs::PointStamped>(
        "/hub_center", 1, true);
    direction_pub_ = node_.advertise<geometry_msgs::PoseArray>(
        "/blade_direction", 1, true);
    bri_pub_ = node_.advertise<geometry_msgs::PoseArray>(
        "/bri_points", 1, true);
    marker_pub_ = node_.advertise<visualization_msgs::MarkerArray>(
        "/fermat_hub_visualization", 1, true);
    target_pub_ = node_.advertise<geometry_msgs::PoseStamped>(
        "/wtb/blade_inspection/target_pose", 1);
    target_identity_pub_ = node_.advertise<std_msgs::Header>(
        target_identity_topic_, 1, true);
    target_ready_pub_ = node_.advertise<std_msgs::Bool>(
        "/wtb/blade_inspection/target_ready", 1, true);
    phase_pub_ = node_.advertise<std_msgs::String>(
        "/wtb/blade_inspection/phase", 1, true);
    converged_pub_ = node_.advertise<std_msgs::Bool>(
        "/wtb/blade_inspection/geometry_converged", 1, true);
    converged_identity_pub_ = node_.advertise<std_msgs::Header>(
        "/wtb/blade_inspection/geometry_converged_identity", 1, true);
    alignment_complete_pub_ = node_.advertise<std_msgs::Bool>(
        "/wtb/blade_inspection/alignment_complete", 1, true);
    oriented_normal_pub_ = node_.advertise<geometry_msgs::Vector3Stamped>(
        "/wtb/blade_inspection/oriented_rotor_normal", 1, true);

    occupancy_sub_ = node_.subscribe(
        occupancy_topic_, 1,
        &HubRefineNode::occupancyCallback, this);
    if (use_blade_cloud_hints_) {
      blade_cloud_sub_ = node_.subscribe(
          blade_cloud_topic_, 1,
          &HubRefineNode::bladeCloudCallback, this);
    }
    normal_sub_ = node_.subscribe(
        "/rotor_normal", 1,
        &HubRefineNode::normalCallback, this);
    plane_sub_ = node_.subscribe(
        rotor_plane_topic_, 1,
        &HubRefineNode::planeCallback, this);
    odometry_sub_ = node_.subscribe(
        odometry_topic_, 1,
        &HubRefineNode::odometryCallback, this);
    stop_sub_ = node_.subscribe(
        climb_stop_topic_, 1,
        &HubRefineNode::stopCallback, this);
    coarse_ready_sub_ = node_.subscribe(
        coarse_ready_topic_, 1,
        &HubRefineNode::coarseReadyCallback, this);
    target_reached_sub_ = node_.subscribe(
        target_reached_topic_, 1,
        &HubRefineNode::targetReachedCallback, this);

    climb_stop_latched_ = !require_climb_stop_;
    publishBool(target_ready_pub_, false);
    target_identity_pub_.publish(std_msgs::Header());
    publishBool(converged_pub_, false);
    converged_identity_pub_.publish(std_msgs::Header());
    publishBool(alignment_complete_pub_, false);
    publishPhase();

    coordinator_timer_ = node_.createTimer(
        ros::Duration(1.0 / coordinator_rate_hz_),
        &HubRefineNode::coordinatorCallback, this);
    heartbeat_timer_ = node_.createTimer(
        ros::Duration(1.0 / target_heartbeat_hz_),
        &HubRefineNode::heartbeatCallback, this);
    ROS_INFO_STREAM("Fermat C++ refinement ready: occupancy="
                    << occupancy_topic_ << " resolution="
                    << std::fixed << std::setprecision(3)
                    << manager_.refinementConfig().resolution_m
                    << "m target_distance=" << target_distance_m_ << "m");
  }

 private:
  FermatRefinementConfig loadRefinementConfig() {
    FermatRefinementConfig config;
    double fallback_resolution = config.resolution_m;
    private_node_.param("fermat/occupancy_resolution", fallback_resolution,
                        fallback_resolution);
    ros::param::param("/occupancy_grid/resolution", config.resolution_m,
                      fallback_resolution);
    config.resolution_m = std::max(0.01, config.resolution_m);

    double value = 1.0;
    private_node_.param("fermat/depth_step_voxels", value, value);
    config.depth_step_m = value * config.resolution_m;
    value = 0.75;
    private_node_.param("fermat/ring_arc_step_voxels", value, value);
    config.ring_arc_step_m = value * config.resolution_m;
    value = 1.0;
    private_node_.param("fermat/ring_normal_base_voxels", value, value);
    config.ring_normal_base_tolerance_m = value * config.resolution_m;
    private_node_.param("fermat/ring_normal_uncertainty_deg",
                        config.ring_normal_uncertainty_deg,
                        config.ring_normal_uncertainty_deg);
    private_node_.param("fermat/axial_consistency_voxels",
                        config.axial_consistency_voxels,
                        config.axial_consistency_voxels);
    value = 3.0;
    private_node_.param("fermat/search_margin_voxels", value, value);
    config.search_margin_m = value * config.resolution_m;
    private_node_.param("fermat/coarse_plane_local_search",
                        config.coarse_plane_local_search,
                        config.coarse_plane_local_search);
    value = 6.0;
    private_node_.param("fermat/coarse_plane_local_band_voxels", value, value);
    config.coarse_plane_local_band_m = value * config.resolution_m;
    private_node_.param("fermat/max_search_depth_m",
                        config.max_search_depth_m, config.max_search_depth_m);
    private_node_.param("fermat/ring_candidate_count",
                        config.ring_candidate_count,
                        config.ring_candidate_count);
    private_node_.param("fermat/locked_radius_neighbor_count",
                        config.locked_radius_neighbor_count,
                        config.locked_radius_neighbor_count);
    value = 1.0;
    private_node_.param("fermat/locked_radius_neighbor_step_voxels",
                        value, value);
    config.locked_radius_neighbor_step_m = value * config.resolution_m;
    private_node_.param("fermat/locked_radius_fallback_failures",
                        config.locked_radius_fallback_failures,
                        config.locked_radius_fallback_failures);
    private_node_.param("fermat/strict_ring_radius_lock",
                        config.strict_ring_radius_lock,
                        config.strict_ring_radius_lock);
    private_node_.param("fermat/ring_quantile_low", config.ring_quantile_low,
                        config.ring_quantile_low);
    private_node_.param("fermat/ring_quantile_high", config.ring_quantile_high,
                        config.ring_quantile_high);
    value = 5.0;
    private_node_.param("fermat/min_ring_radius_voxels", value, value);
    config.min_ring_radius_m = value * config.resolution_m;
    private_node_.param("fermat/min_scale_points_per_blade",
                        config.min_scale_points_per_blade,
                        config.min_scale_points_per_blade);
    value = 3.0;
    private_node_.param("fermat/map_scale_plane_voxels", value, value);
    config.map_scale_plane_half_depth_m = value * config.resolution_m;
    std::vector<double> eps_voxels;
    if (private_node_.getParam("fermat/dbscan_eps_voxels", eps_voxels) &&
        !eps_voxels.empty()) {
      config.dbscan_eps_m.clear();
      for (double eps : eps_voxels) {
        config.dbscan_eps_m.push_back(eps * config.resolution_m);
      }
    }
    private_node_.param("fermat/dbscan_min_samples",
                        config.dbscan_min_samples,
                        config.dbscan_min_samples);
    private_node_.param("fermat/min_cluster_points",
                        config.min_cluster_points,
                        config.min_cluster_points);
    private_node_.param("fermat/min_triangle_area_ratio",
                        config.min_triangle_area_ratio,
                        config.min_triangle_area_ratio);
    private_node_.param("fermat/max_triangle_angle_deg",
                        config.max_triangle_angle_deg,
                        config.max_triangle_angle_deg);
    private_node_.param("fermat/fermat_ray_tolerance_deg",
                        config.fermat_ray_tolerance_deg,
                        config.fermat_ray_tolerance_deg);
    private_node_.param("fermat/validate_front_directions",
                        config.validate_front_directions,
                        config.validate_front_directions);
    private_node_.param("fermat/require_front_direction_reference",
                        config.require_front_direction_reference,
                        config.require_front_direction_reference);
    private_node_.param("fermat/front_direction_tolerance_deg",
                        config.front_direction_tolerance_deg,
                        config.front_direction_tolerance_deg);
    private_node_.param("fermat/direction_convergence_deg",
                        config.convergence_angle_deg,
                        config.convergence_angle_deg);
    private_node_.param("fermat/hub_convergence_voxels",
                        config.hub_convergence_voxels,
                        config.hub_convergence_voxels);
    private_node_.param("fermat/hub_convergence_ring_ratio",
                        config.hub_convergence_ring_ratio,
                        config.hub_convergence_ring_ratio);
    private_node_.param("fermat/normal_convergence_deg",
                        config.normal_convergence_deg,
                        config.normal_convergence_deg);
    return config;
  }

  FermatFsmConfig loadFsmConfig() {
    FermatFsmConfig config;
    private_node_.param("fermat/max_outer_iterations",
                        config.max_outer_iterations,
                        config.max_outer_iterations);
    private_node_.param("fermat/max_search_failures",
                        config.max_search_failures,
                        config.max_search_failures);
    private_node_.param("fermat/target_reach_timeout_s",
                        config.target_reach_timeout_s,
                        config.target_reach_timeout_s);
    private_node_.param("fermat/session_timeout_s",
                        config.session_timeout_s, config.session_timeout_s);
    private_node_.param("fermat/require_climb_stop",
                        config.require_climb_stop,
                        config.require_climb_stop);
    require_climb_stop_ = config.require_climb_stop;
    return config;
  }

  HubRefineManagerConfig loadManagerConfig() {
    HubRefineManagerConfig config;
    config.refinement = loadRefinementConfig();
    config.fsm = loadFsmConfig();
    double target_distance = 15.0;
    private_node_.param("target_distance", target_distance, target_distance);
    private_node_.param("fermat/target_distance", config.target_distance_m,
                        target_distance);
    private_node_.param("fermat/max_target_step_ring_ratio",
                        config.max_target_step_ratio, config.max_target_step_ratio);
    private_node_.param("fermat/odometry_timeout_s", config.odometry_timeout_s,
                        config.odometry_timeout_s);
    config.target_distance_m = std::max(config.refinement.resolution_m,
                                        config.target_distance_m);
    config.max_target_step_ratio = std::max(0.1, config.max_target_step_ratio);
    config.odometry_timeout_s = std::max(0.1, config.odometry_timeout_s);
    return config;
  }

  void loadRuntimeConfig() {
    private_node_.param("fermat/frame_id", frame_id_, std::string("map"));
    frame_id_ = normalizedFrame(frame_id_);
    private_node_.param("fermat/occupancy_topic", occupancy_topic_,
                        std::string("/wtb/occupied_cloud"));
    private_node_.param("fermat/blade_cloud_topic", blade_cloud_topic_,
                        std::string("/blade_cluster_cloud"));
    private_node_.param("fermat/use_blade_cloud_hints",
                        use_blade_cloud_hints_, false);
    private_node_.param("fermat/max_blade_scale_points",
                        max_blade_hint_points_, 50000);
    private_node_.param("fermat/odometry_topic", odometry_topic_,
                        std::string("/wtb/odom"));
    private_node_.param("fermat/climb_stop_topic", climb_stop_topic_,
                        std::string("/wtb/climb/stop"));
    private_node_.param("fermat/coarse_ready_topic", coarse_ready_topic_,
                        std::string(
                            "/wtb/blade_inspection/coarse_geometry_ready"));
    private_node_.param("fermat/rotor_plane_topic", rotor_plane_topic_,
                        std::string("/rotor_plane_point"));
    private_node_.param("fermat/target_reached_topic", target_reached_topic_,
                        std::string(
                            "/wtb/blade_inspection/target_reached_id"));
    private_node_.param("fermat/target_identity_topic", target_identity_topic_,
                        std::string(
                            "/wtb/blade_inspection/target_identity"));
    double shared_target_distance = 15.0;
    private_node_.param("target_distance", shared_target_distance,
                        shared_target_distance);
    private_node_.param("fermat/target_distance", target_distance_m_,
                        shared_target_distance);
    private_node_.param("fermat/max_target_step_ring_ratio",
                        max_target_step_ratio_, 1.0);
    private_node_.param("fermat/odometry_timeout_s", odometry_timeout_s_, 1.0);
    private_node_.param("fermat/coordinator_rate_hz", coordinator_rate_hz_,
                        5.0);
    private_node_.param("fermat/target_heartbeat_hz", target_heartbeat_hz_,
                        5.0);
    private_node_.param("fermat/map_wait_warning_s", map_wait_warning_s_, 5.0);
    target_distance_m_ = std::max(manager_.refinementConfig().resolution_m,
                                  target_distance_m_);
    max_target_step_ratio_ = std::max(0.1, max_target_step_ratio_);
    odometry_timeout_s_ = std::max(0.1, odometry_timeout_s_);
    coordinator_rate_hz_ = std::max(2.0, coordinator_rate_hz_);
    target_heartbeat_hz_ = std::max(2.0, target_heartbeat_hz_);
    map_wait_warning_s_ = std::max(1.0, map_wait_warning_s_);
    max_blade_hint_points_ = std::max(1000, max_blade_hint_points_);
  }

  static void publishBool(const ros::Publisher& publisher, bool value) {
    std_msgs::Bool message;
    message.data = value;
    publisher.publish(message);
  }

  bool frameMatches(const std::string& frame) const {
    return frame_id_.empty() || normalizedFrame(frame) == frame_id_;
  }

  void occupancyCallback(const sensor_msgs::PointCloud2ConstPtr& message) {
    if (!frameMatches(message->header.frame_id)) {
      ROS_ERROR_THROTTLE(2.0,
                         "occupied cloud frame mismatch: expected=%s received=%s",
                         frame_id_.c_str(),
                         normalizedFrame(message->header.frame_id).c_str());
      return;
    }
    std::vector<Eigen::Vector3d> points;
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(*message, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(*message, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(*message, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        const Eigen::Vector3d point(*x, *y, *z);
        if (finiteVector(point)) points.push_back(point);
      }
    } catch (const std::runtime_error& error) {
      ROS_WARN_THROTTLE(2.0, "occupied cloud parse failed: %s",
                        error.what());
      return;
    }
    const ros::Time stamp = message->header.stamp.isZero()
                                ? ros::Time::now()
                                : message->header.stamp;
    std::lock_guard<std::mutex> lock(mutex_);
    ++map_revision_;
    manager_.setOccupancy(std::move(points), map_revision_, stamp.toSec());
    ROS_INFO_THROTTLE(2.0,
                      "occupancy snapshot rev=%lu occupied=%zu resolution=%.3fm",
                      static_cast<unsigned long>(map_revision_),
                      0UL, manager_.refinementConfig().resolution_m);
  }

  static int bladeColorLabel(std::uint32_t packed) {
    const std::uint32_t red = (packed >> 16U) & 0xffU;
    const std::uint32_t green = (packed >> 8U) & 0xffU;
    const std::uint32_t blue = packed & 0xffU;
    if (red >= 180U && green <= 100U && blue <= 100U) return 0;
    if (green >= 160U && red <= 100U && blue <= 130U) return 1;
    if (blue >= 160U && red <= 100U && green <= 150U) return 2;
    return -1;
  }

  void bladeCloudCallback(const sensor_msgs::PointCloud2ConstPtr& message) {
    if (!frameMatches(message->header.frame_id)) {
      ROS_ERROR_THROTTLE(2.0, "blade hint cloud frame mismatch");
      return;
    }
    const sensor_msgs::PointField* rgb_field = nullptr;
    for (const auto& field : message->fields) {
      if (field.name == "rgb") {
        rgb_field = &field;
        break;
      }
    }
    std::vector<Eigen::Vector3d> points;
    std::vector<int> labels;
    points.reserve(std::min<std::size_t>(
        message->width * message->height,
        static_cast<std::size_t>(max_blade_hint_points_)));
    labels.reserve(points.capacity());
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(*message, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(*message, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(*message, "z");
      if (rgb_field != nullptr &&
          rgb_field->datatype == sensor_msgs::PointField::FLOAT32) {
        sensor_msgs::PointCloud2ConstIterator<float> rgb(*message, "rgb");
        for (; x != x.end() &&
               points.size() < static_cast<std::size_t>(max_blade_hint_points_);
             ++x, ++y, ++z, ++rgb) {
          const Eigen::Vector3d point(*x, *y, *z);
          std::uint32_t packed = 0;
          const float raw = *rgb;
          std::memcpy(&packed, &raw, sizeof(packed));
          const int label = bladeColorLabel(packed);
          if (finiteVector(point) && label >= 0) {
            points.push_back(point);
            labels.push_back(label);
          }
        }
      } else if (rgb_field != nullptr &&
                 rgb_field->datatype == sensor_msgs::PointField::UINT32) {
        sensor_msgs::PointCloud2ConstIterator<std::uint32_t> rgb(
            *message, "rgb");
        for (; x != x.end() &&
               points.size() < static_cast<std::size_t>(max_blade_hint_points_);
             ++x, ++y, ++z, ++rgb) {
          const Eigen::Vector3d point(*x, *y, *z);
          const int label = bladeColorLabel(*rgb);
          if (finiteVector(point) && label >= 0) {
            points.push_back(point);
            labels.push_back(label);
          }
        }
      } else {
        ROS_WARN_THROTTLE(2.0,
                          "blade hint cloud has no supported rgb field");
        return;
      }
    } catch (const std::runtime_error& error) {
      ROS_WARN_THROTTLE(2.0, "blade hint cloud parse failed: %s",
                        error.what());
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    manager_.setBladeHints(std::move(points), std::move(labels));
  }

  void normalCallback(const geometry_msgs::Vector3StampedConstPtr& message) {
    if (!frameMatches(message->header.frame_id)) {
      ROS_ERROR_THROTTLE(2.0, "rotor normal frame mismatch");
      return;
    }
    const Eigen::Vector3d normal(message->vector.x, message->vector.y,
                                 message->vector.z);
    if (!finiteVector(normal)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    manager_.setCoarseNormal(normal);
  }

  void planeCallback(const geometry_msgs::PointStampedConstPtr& message) {
    if (!frameMatches(message->header.frame_id)) {
      ROS_ERROR_THROTTLE(2.0, "rotor plane frame mismatch");
      return;
    }
    const Eigen::Vector3d plane(message->point.x, message->point.y,
                                message->point.z);
    if (!finiteVector(plane)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    manager_.setCoarsePlane(plane);
  }

  void odometryCallback(const nav_msgs::OdometryConstPtr& message) {
    const Eigen::Vector3d position(message->pose.pose.position.x,
                                   message->pose.pose.position.y,
                                   message->pose.pose.position.z);
    if (!finiteVector(position)) {
      ROS_ERROR_THROTTLE(1.0, "ignoring non-finite inspection odometry");
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    manager_.setOdometry(position, frameMatches(message->header.frame_id),
                         ros::Time::now().toSec());
  }

  void stopCallback(const std_msgs::BoolConstPtr& message) {
    if (!message->data) return;
    std::lock_guard<std::mutex> lock(mutex_);
    manager_.setClimbStopped(true);
  }

  void coarseReadyCallback(const std_msgs::BoolConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    manager_.setCoarseReady(message->data);
  }

  void targetReachedCallback(const std_msgs::HeaderConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    manager_.acknowledgeTarget(message->seq, message->stamp.toSec());
  }

  void coordinatorCallback(const ros::TimerEvent&) {
    std::lock_guard<std::mutex> lock(mutex_);
    const double now_s = ros::Time::now().toSec();
    const ros::Time target_stamp = monotonicTime(&last_target_stamp_ns_);
    const HubRefineManagerUpdate update = manager_.update(now_s, target_stamp.toSec());
    if (update.phase_changed) publishPhase();
    if (update.publish_geometry) {
      const std_msgs::Header identity = publishGeometry(update.geometry);
      converged_identity_pub_.publish(update.publish_converged ? identity : std_msgs::Header());
      publishBool(converged_pub_, update.publish_converged);
    }
    if (update.target_cleared) { publishBool(target_ready_pub_, false); target_identity_pub_.publish(std_msgs::Header()); }
    if (update.alignment_complete) publishBool(alignment_complete_pub_, true);
    if (update.failed) { ROS_ERROR("Fermat refinement failed safely: %s", update.failure_detail.c_str()); publishBool(converged_pub_, false); converged_identity_pub_.publish(std_msgs::Header()); publishBool(alignment_complete_pub_, false); }
  }

  ros::Time monotonicTime(std::uint64_t* previous_ns) const {
    std::uint64_t now_ns = ros::Time::now().toNSec();
    if (now_ns == 0) now_ns = 1;
    if (now_ns <= *previous_ns) now_ns = *previous_ns + 1;
    *previous_ns = now_ns;
    ros::Time stamp;
    stamp.fromNSec(now_ns);
    return stamp;
  }

  std_msgs::Header publishGeometry(const FermatRefinementResult& result) {
    std_msgs::Header header;
    header.seq = 0;
    header.stamp = monotonicTime(&last_geometry_stamp_ns_);
    header.frame_id = frame_id_;
    geometry_msgs::PointStamped hub;
    hub.header = header;
    hub.point = pointMessage(result.fermat_hub);
    hub_pub_.publish(hub);
    hub_center_pub_.publish(hub);

    geometry_msgs::PoseArray directions;
    geometry_msgs::PoseArray bri;
    directions.header = header;
    bri.header = header;
    for (std::size_t index = 0; index < 3; ++index) {
      geometry_msgs::Pose direction;
      direction.position = pointMessage(result.directions[index]);
      direction.orientation.w = 1.0;
      directions.poses.push_back(direction);
      geometry_msgs::Pose center;
      center.position = pointMessage(result.bri_centers[index]);
      center.orientation.w = 1.0;
      bri.poses.push_back(center);
    }
    direction_pub_.publish(directions);
    bri_pub_.publish(bri);
    geometry_msgs::Vector3Stamped normal;
    normal.header = header;
    normal.vector.x = result.normal.x();
    normal.vector.y = result.normal.y();
    normal.vector.z = result.normal.z();
    oriented_normal_pub_.publish(normal);
    publishMarkers(result, header.stamp);
    header.seq = result.outer_iteration;
    return header;
  }

  geometry_msgs::PoseStamped makeTarget(
      const FermatRefinementResult& result) const {
    geometry_msgs::PoseStamped target;
    target.header.frame_id = frame_id_;
    const Eigen::Vector3d position =
        result.fermat_hub + target_distance_m_ * result.normal;
    target.pose.position = pointMessage(position);
    const Eigen::Vector3d look = result.fermat_hub - position;
    if (std::hypot(look.x(), look.y()) > 1.0e-9) {
      const double yaw = std::atan2(look.y(), look.x());
      target.pose.orientation.z = std::sin(0.5 * yaw);
      target.pose.orientation.w = std::cos(0.5 * yaw);
    } else {
      target.pose.orientation.w = 1.0;
    }
    return target;
  }

  void activateTarget(const FermatRefinementResult& result, bool final_target) {
    active_target_pose_ = makeTarget(result);
    active_target_pose_.header.stamp = monotonicTime(&last_target_stamp_ns_);
    ++target_sequence_;
    if (target_sequence_ == 0) ++target_sequence_;
    active_target_identity_ = std_msgs::Header();
    active_target_identity_.seq = target_sequence_;
    active_target_identity_.stamp = active_target_pose_.header.stamp;
    active_target_identity_.frame_id = frame_id_;
    active_target_ = true;
    pending_target_ack_ = false;
    publishBool(alignment_complete_pub_, false);
    publishTargetHeartbeat();
    ROS_INFO("inspection target id=%u (%s): (%.3f, %.3f, %.3f)",
             target_sequence_, final_target ? "final" : "refinement",
             active_target_pose_.pose.position.x,
             active_target_pose_.pose.position.y,
             active_target_pose_.pose.position.z);
  }

  void heartbeatCallback(const ros::TimerEvent&) {
    std::lock_guard<std::mutex> lock(mutex_);
    publishTargetHeartbeat();
  }

  void publishTargetHeartbeat() {
    if (!active_target_) return;
    publishBool(target_ready_pub_, true);
    target_identity_pub_.publish(active_target_identity_);
    target_pub_.publish(active_target_pose_);
  }

  void publishPhase() {
    std_msgs::String phase;
    phase.data = toString(fsm_.snapshot().phase);
    phase_pub_.publish(phase);
  }

  visualization_msgs::Marker marker(int id, int type,
                                     const ros::Time& stamp) const {
    visualization_msgs::Marker value;
    value.header.frame_id = frame_id_;
    value.header.stamp = stamp;
    value.ns = "paper_fermat_cpp";
    value.id = id;
    value.type = type;
    value.action = visualization_msgs::Marker::ADD;
    value.pose.orientation.w = 1.0;
    return value;
  }

  void publishMarkers(const FermatRefinementResult& result,
                      const ros::Time& stamp) {
    visualization_msgs::MarkerArray output;
    visualization_msgs::Marker clear;
    clear.action = visualization_msgs::Marker::DELETEALL;
    output.markers.push_back(clear);
    auto ring = marker(1, visualization_msgs::Marker::LINE_STRIP, stamp);
    ring.scale.x = std::max(0.03, 0.25 * refinement_.config().resolution_m);
    ring.color.r = 0.15; ring.color.g = 0.75; ring.color.b = 1.0;
    ring.color.a = 0.7;
    for (const auto& point : result.ring_points) {
      ring.points.push_back(pointMessage(point));
    }
    if (!ring.points.empty()) ring.points.push_back(ring.points.front());
    output.markers.push_back(ring);
    auto hits = marker(2, visualization_msgs::Marker::SPHERE_LIST, stamp);
    hits.scale.x = hits.scale.y = hits.scale.z =
        std::max(0.08, refinement_.config().resolution_m);
    hits.color.r = 0.75; hits.color.b = 1.0; hits.color.a = 0.75;
    for (const auto& point : result.bri_hits) {
      hits.points.push_back(pointMessage(point));
    }
    output.markers.push_back(hits);
    auto centers = marker(3, visualization_msgs::Marker::SPHERE_LIST, stamp);
    centers.scale.x = centers.scale.y = centers.scale.z =
        std::max(0.25, 1.5 * refinement_.config().resolution_m);
    centers.color.r = 1.0; centers.color.g = 0.75; centers.color.a = 1.0;
    for (const auto& point : result.bri_centers) {
      centers.points.push_back(pointMessage(point));
    }
    output.markers.push_back(centers);
    auto hub = marker(5, visualization_msgs::Marker::SPHERE, stamp);
    hub.pose.position = pointMessage(result.fermat_hub);
    hub.scale.x = hub.scale.y = hub.scale.z =
        std::max(0.35, 2.0 * refinement_.config().resolution_m);
    hub.color.r = 1.0; hub.color.a = 1.0;
    output.markers.push_back(hub);
    auto rays = marker(8, visualization_msgs::Marker::LINE_LIST, stamp);
    rays.scale.x = std::max(0.04, 0.3 * refinement_.config().resolution_m);
    rays.color.g = 1.0; rays.color.a = 0.85;
    for (const auto& center : result.bri_centers) {
      rays.points.push_back(pointMessage(result.fermat_hub));
      rays.points.push_back(pointMessage(center));
    }
    output.markers.push_back(rays);
    marker_pub_.publish(output);
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  bool require_climb_stop_{true};
  FermatHubRefinement refinement_;
  FermatRefinementFsm fsm_;
  std::mutex mutex_;

  std::string frame_id_;
  std::string occupancy_topic_, blade_cloud_topic_, odometry_topic_;
  std::string climb_stop_topic_;
  std::string coarse_ready_topic_, rotor_plane_topic_;
  std::string target_reached_topic_, target_identity_topic_;
  double target_distance_m_{15.0};
  double max_target_step_ratio_{1.0};
  double odometry_timeout_s_{1.0};
  double coordinator_rate_hz_{5.0};
  double target_heartbeat_hz_{5.0};
  double map_wait_warning_s_{5.0};
  bool use_blade_cloud_hints_{false};
  int max_blade_hint_points_{50000};

  std::vector<Eigen::Vector3d> occupied_points_;
  std::vector<Eigen::Vector3d> blade_hint_points_;
  std::vector<int> blade_hint_labels_;
  std::uint64_t map_revision_{0};
  double map_stamp_s_{0.0};
  Eigen::Vector3d rotor_normal_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d rotor_plane_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d locked_normal_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d hub_reference_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d search_origin_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d odometry_position_{Eigen::Vector3d::Zero()};
  std::string odometry_frame_;
  double odometry_received_s_{-std::numeric_limits<double>::infinity()};
  bool have_rotor_normal_{false};
  bool have_rotor_plane_{false};
  bool have_locked_normal_{false};
  bool have_hub_reference_{false};
  bool have_search_origin_{false};
  bool have_odometry_{false};
  bool climb_stop_latched_{false};
  bool coarse_ready_{false};

  FermatRefinementResult previous_result_;
  bool have_previous_result_{false};
  geometry_msgs::PoseStamped active_target_pose_;
  std_msgs::Header active_target_identity_;
  std_msgs::Header pending_target_identity_;
  bool active_target_{false};
  bool pending_target_ack_{false};
  std::uint32_t target_sequence_{0};
  std::uint64_t last_target_stamp_ns_{0};
  std::uint64_t last_geometry_stamp_ns_{0};

  ros::Subscriber occupancy_sub_, blade_cloud_sub_, normal_sub_, plane_sub_;
  ros::Subscriber odometry_sub_;
  ros::Subscriber stop_sub_, coarse_ready_sub_, target_reached_sub_;
  ros::Publisher hub_pub_, hub_center_pub_, direction_pub_, bri_pub_;
  ros::Publisher marker_pub_, target_pub_, target_identity_pub_;
  ros::Publisher target_ready_pub_, phase_pub_, converged_pub_;
  ros::Publisher converged_identity_pub_, alignment_complete_pub_;
  ros::Publisher oriented_normal_pub_;
  ros::Timer coordinator_timer_, heartbeat_timer_;
};

}  // namespace wtb_perception

int main(int argc, char** argv) {
  ros::init(argc, argv, "fermat_hub_refinement");
  wtb_perception::HubRefineNode node;
  ros::spin();
  return 0;
}
