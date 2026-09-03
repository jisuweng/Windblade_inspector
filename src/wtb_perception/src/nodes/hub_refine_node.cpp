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

#include "wtb_perception/fermat_hub_refinement.hpp"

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

class FermatHubRefinementNode {
 public:
  FermatHubRefinementNode()
      : private_node_("~"),
        refinement_(loadRefinementConfig()),
        fsm_(loadFsmConfig()) {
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
        &FermatHubRefinementNode::occupancyCallback, this);
    if (use_blade_cloud_hints_) {
      blade_cloud_sub_ = node_.subscribe(
          blade_cloud_topic_, 1,
          &FermatHubRefinementNode::bladeCloudCallback, this);
    }
    normal_sub_ = node_.subscribe(
        "/rotor_normal", 1,
        &FermatHubRefinementNode::normalCallback, this);
    plane_sub_ = node_.subscribe(
        rotor_plane_topic_, 1,
        &FermatHubRefinementNode::planeCallback, this);
    odometry_sub_ = node_.subscribe(
        odometry_topic_, 1,
        &FermatHubRefinementNode::odometryCallback, this);
    stop_sub_ = node_.subscribe(
        climb_stop_topic_, 1,
        &FermatHubRefinementNode::stopCallback, this);
    coarse_ready_sub_ = node_.subscribe(
        coarse_ready_topic_, 1,
        &FermatHubRefinementNode::coarseReadyCallback, this);
    target_reached_sub_ = node_.subscribe(
        target_reached_topic_, 1,
        &FermatHubRefinementNode::targetReachedCallback, this);

    climb_stop_latched_ = !require_climb_stop_;
    publishBool(target_ready_pub_, false);
    target_identity_pub_.publish(std_msgs::Header());
    publishBool(converged_pub_, false);
    converged_identity_pub_.publish(std_msgs::Header());
    publishBool(alignment_complete_pub_, false);
    publishPhase();

    coordinator_timer_ = node_.createTimer(
        ros::Duration(1.0 / coordinator_rate_hz_),
        &FermatHubRefinementNode::coordinatorCallback, this);
    heartbeat_timer_ = node_.createTimer(
        ros::Duration(1.0 / target_heartbeat_hz_),
        &FermatHubRefinementNode::heartbeatCallback, this);
    ROS_INFO_STREAM("Fermat C++ refinement ready: occupancy="
                    << occupancy_topic_ << " resolution="
                    << std::fixed << std::setprecision(3)
                    << refinement_.config().resolution_m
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
    target_distance_m_ = std::max(refinement_.config().resolution_m,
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
    occupied_points_ = std::move(points);
    map_stamp_s_ = stamp.toSec();
    ++map_revision_;
    ROS_INFO_THROTTLE(2.0,
                      "occupancy snapshot rev=%lu occupied=%zu resolution=%.3fm",
                      static_cast<unsigned long>(map_revision_),
                      occupied_points_.size(),
                      refinement_.config().resolution_m);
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
    blade_hint_points_ = std::move(points);
    blade_hint_labels_ = std::move(labels);
  }

  void normalCallback(const geometry_msgs::Vector3StampedConstPtr& message) {
    if (!frameMatches(message->header.frame_id)) {
      ROS_ERROR_THROTTLE(2.0, "rotor normal frame mismatch");
      return;
    }
    Eigen::Vector3d normal(message->vector.x, message->vector.y,
                           message->vector.z);
    const double norm = normal.norm();
    if (!finiteVector(normal) || norm <= 1.0e-9) return;
    std::lock_guard<std::mutex> lock(mutex_);
    const FermatPhase phase = fsm_.snapshot().phase;
    if (phase == FermatPhase::WAIT_CLIMB_STOP ||
        phase == FermatPhase::WAIT_COARSE_GEOMETRY) {
      rotor_normal_ = normal / norm;
      have_rotor_normal_ = true;
    }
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
    const FermatPhase phase = fsm_.snapshot().phase;
    if (phase == FermatPhase::WAIT_CLIMB_STOP ||
        phase == FermatPhase::WAIT_COARSE_GEOMETRY) {
      rotor_plane_ = plane;
      have_rotor_plane_ = true;
    }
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
    odometry_position_ = position;
    odometry_frame_ = normalizedFrame(message->header.frame_id);
    odometry_received_s_ = ros::Time::now().toSec();
    have_odometry_ = true;
  }

  void stopCallback(const std_msgs::BoolConstPtr& message) {
    if (!message->data) return;
    std::lock_guard<std::mutex> lock(mutex_);
    climb_stop_latched_ = true;
  }

  void coarseReadyCallback(const std_msgs::BoolConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    coarse_ready_ = message->data;
  }

  void targetReachedCallback(const std_msgs::HeaderConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    const FermatPhase phase = fsm_.snapshot().phase;
    if ((phase == FermatPhase::WAIT_TARGET_REACHED ||
         phase == FermatPhase::WAIT_FINAL_TARGET_REACHED) &&
        active_target_ && sameIdentity(*message, active_target_identity_)) {
      pending_target_ack_ = true;
      pending_target_identity_ = *message;
      return;
    }
    if (phase != FermatPhase::GEOMETRY_CONVERGED &&
        phase != FermatPhase::FAILED_HOLD) {
      ROS_WARN_THROTTLE(2.0,
                        "ignoring stale target ACK seq=%u phase=%s",
                        message->seq, toString(phase).c_str());
    }
  }

  bool odometryValid(double now_s) const {
    const double age = now_s - odometry_received_s_;
    return have_odometry_ && finiteVector(odometry_position_) &&
           (frame_id_.empty() || odometry_frame_ == frame_id_) &&
           std::isfinite(age) && age >= 0.0 && age <= odometry_timeout_s_;
  }

  bool coarseInputsReady(double now_s) const {
    return climb_stop_latched_ && coarse_ready_ &&
           have_rotor_normal_ && have_rotor_plane_ && odometryValid(now_s);
  }

  FermatFsmContext context(double now_s) const {
    FermatFsmContext value;
    value.now_s = now_s;
    value.climb_stop_latched = climb_stop_latched_;
    value.coarse_inputs_ready = coarseInputsReady(now_s);
    value.map_revision = map_revision_;
    value.map_stamp_s = map_stamp_s_;
    value.target_ack_matches = pending_target_ack_ && active_target_ &&
        sameIdentity(pending_target_identity_, active_target_identity_);
    value.target_ack_odometry_valid = odometryValid(now_s);
    return value;
  }

  void coordinatorCallback(const ros::TimerEvent&) {
    std::lock_guard<std::mutex> lock(mutex_);
    const double now_s = ros::Time::now().toSec();
    FermatFsmUpdate update = fsm_.update(context(now_s));
    applyUpdate(update, now_s);
    if (update.run_search) runSearch(now_s);

    if (fsm_.snapshot().phase == FermatPhase::WAIT_COARSE_GEOMETRY &&
        !coarseInputsReady(now_s)) {
      ROS_WARN_THROTTLE(
          3.0, "waiting for coarse normal/plane/odometry before Fermat search");
    } else if (fsm_.snapshot().phase == FermatPhase::WAIT_NEW_OCCUPANCY_MAP &&
               now_s - fsm_.snapshot().phase_started_s > map_wait_warning_s_) {
      ROS_WARN_THROTTLE(
          2.0, "waiting for occupancy acquired after target arrival");
    }
  }

  void applyUpdate(const FermatFsmUpdate& update, double now_s) {
    if (update.reset_session) resetSession();
    if (update.capture_search_origin) {
      if (!odometryValid(now_s)) {
        failImmediately(now_s, "odometry invalid while capturing search origin");
        return;
      }
      search_origin_ = odometry_position_;
      have_search_origin_ = true;
      if (!have_locked_normal_) {
        locked_normal_ = rotor_normal_;
        have_locked_normal_ = true;
        have_hub_reference_ = false;
      }
      ROS_INFO("Fermat search origin captured: (%.3f, %.3f, %.3f)",
               search_origin_.x(), search_origin_.y(), search_origin_.z());
    }
    if (update.alignment_complete) {
      publishBool(alignment_complete_pub_, true);
      ROS_INFO("final precise hub-alignment target reached");
    }
    if (update.changed) {
      publishPhase();
      ROS_INFO("Fermat phase -> %s: %s",
               toString(fsm_.snapshot().phase).c_str(),
               update.reason.c_str());
    }
    if (fsm_.snapshot().phase == FermatPhase::FAILED_HOLD && update.changed) {
      publishFailureState(fsm_.snapshot().failure_detail);
    }
    if (pending_target_ack_) pending_target_ack_ = false;
  }

  void runSearch(double now_s) {
    if (!have_search_origin_ || !have_locked_normal_ || !have_rotor_plane_) {
      failImmediately(now_s, "search inputs became unavailable");
      return;
    }
    FermatRefinementInput input;
    input.occupied_voxel_centers = occupied_points_;
    input.coarse_normal = locked_normal_;
    input.plane_reference = have_hub_reference_ ? hub_reference_
                                                 : rotor_plane_;
    input.search_origin = search_origin_;
    input.blade_hint_points = blade_hint_points_;
    input.blade_hint_labels = blade_hint_labels_;
    input.map_revision = map_revision_;
    const ros::WallTime started = ros::WallTime::now();
    FermatRefinementResult result = refinement_.refine(input);
    const double runtime_ms =
        1000.0 * (ros::WallTime::now() - started).toSec();

    FermatFsmContext search_context = context(now_s);
    search_context.search_completed = true;
    search_context.search_succeeded = result.success;
    search_context.failure_detail = result.reason;
    FermatConvergenceMetrics metrics;
    if (result.success && have_previous_result_) {
      metrics = refinement_.alignAndCheck(&result, previous_result_);
      search_context.geometry_converged = metrics.converged;
      ROS_INFO("Fermat convergence: dir_max=%.3fdeg hub=%.3f/%.3fm normal=%.3fdeg",
               *std::max_element(metrics.direction_errors_deg.begin(),
                                 metrics.direction_errors_deg.end()),
               metrics.hub_change_m, metrics.hub_threshold_m,
               metrics.normal_error_deg);
    }
    if (result.success) {
      const Eigen::Vector3d target_position =
          result.fermat_hub + target_distance_m_ * result.normal;
      const double correction = (target_position - search_origin_).norm();
      const double maximum = std::max(
          6.0 * refinement_.config().resolution_m,
          max_target_step_ratio_ * result.ring_radius_m);
      if (!std::isfinite(correction) || correction > maximum) {
        search_context.search_completed = false;
        search_context.search_succeeded = false;
        search_context.fatal_failure = true;
        std::ostringstream detail;
        detail << "refined target correction " << correction
               << "m exceeds adaptive limit " << maximum << "m";
        search_context.failure_detail = detail.str();
      }
    }

    FermatFsmUpdate update = fsm_.update(search_context);
    if (result.success && !search_context.fatal_failure &&
        (update.publish_geometry || update.publish_target)) {
      result.outer_iteration =
          static_cast<std::uint32_t>(fsm_.snapshot().outer_iteration);
      hub_reference_ = result.fermat_hub;
      have_hub_reference_ = true;
      if (update.publish_geometry) {
        const std_msgs::Header geometry_identity = publishGeometry(result);
        if (update.publish_converged) {
          converged_identity_pub_.publish(geometry_identity);
          publishBool(converged_pub_, true);
        } else {
          converged_identity_pub_.publish(std_msgs::Header());
          publishBool(converged_pub_, false);
        }
      }
      if (update.publish_target) activateTarget(result, update.final_target);
      previous_result_ = result;
      have_previous_result_ = true;
      ROS_INFO("BRI search rev=%lu succeeded: depth=%.2fm radius=%.2fm eps=%.2fm (%.0fms)",
               static_cast<unsigned long>(result.map_revision),
               result.search_depth_m, result.ring_radius_m,
               result.eps_used_m, runtime_ms);
    } else if (!result.success) {
      ROS_WARN("BRI search rev=%lu failed: %s (%.0fms)",
               static_cast<unsigned long>(map_revision_),
               result.reason.c_str(), runtime_ms);
    }
    applyUpdate(update, now_s);
  }

  void failImmediately(double now_s, const std::string& detail) {
    FermatFsmContext failure = context(now_s);
    failure.fatal_failure = true;
    failure.failure_detail = detail;
    applyUpdate(fsm_.update(failure), now_s);
  }

  void resetSession() {
    refinement_.reset();
    have_locked_normal_ = false;
    have_search_origin_ = false;
    have_hub_reference_ = false;
    have_previous_result_ = false;
    active_target_ = false;
    pending_target_ack_ = false;
    publishBool(target_ready_pub_, false);
    target_identity_pub_.publish(std_msgs::Header());
    publishBool(converged_pub_, false);
    converged_identity_pub_.publish(std_msgs::Header());
    publishBool(alignment_complete_pub_, false);
  }

  void publishFailureState(const std::string& detail) {
    ROS_ERROR("Fermat refinement failed safely: %s", detail.c_str());
    active_target_ = false;
    pending_target_ack_ = false;
    publishBool(target_ready_pub_, false);
    target_identity_pub_.publish(std_msgs::Header());
    publishBool(converged_pub_, false);
    converged_identity_pub_.publish(std_msgs::Header());
    publishBool(alignment_complete_pub_, false);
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
  wtb_perception::FermatHubRefinementNode node;
  ros::spin();
  return 0;
}
