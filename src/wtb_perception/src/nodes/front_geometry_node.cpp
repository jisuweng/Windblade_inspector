#include <algorithm>
#include <cmath>
#include <deque>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include "wtb_perception/front_geometry_detector.hpp"

namespace wtb_perception {
namespace {

std::string normalizedFrame(std::string value) {
  while (!value.empty() && value.front() == '/') {
    value.erase(value.begin());
  }
  return value;
}

bool finiteVector(const Eigen::Vector3d& value) {
  return value.array().isFinite().all();
}

geometry_msgs::Point pointMessage(const Eigen::Vector3d& value) {
  geometry_msgs::Point result;
  result.x = value.x();
  result.y = value.y();
  result.z = value.z();
  return result;
}

}  // namespace

class FrontGeometryNode {
 public:
  FrontGeometryNode() : private_node_("~"), detector_(loadConfig()) {
    private_node_.param("frame_id", frame_id_, std::string("map"));
    frame_id_ = normalizedFrame(frame_id_);
    private_node_.param("cloud_topic", cloud_topic_,
                        std::string("/wtb/cloud_without_tower"));
    private_node_.param("odometry_topic", odometry_topic_,
                        std::string("/wtb/odom"));
    private_node_.param("fsm_state_topic", fsm_topic_,
                        std::string("/wtb/climb/fsm_state"));
    private_node_.param("stop_topic", stop_topic_,
                        std::string("/wtb/climb/stop"));
    private_node_.param("stop_position_topic", stop_position_topic_,
                        std::string("/wtb/climb/stop_at_position"));
    private_node_.param("status_topic", status_topic_,
                        std::string("/wtb/front_geometry_stop"));
    private_node_.param("input_timeout_s", input_timeout_s_, 1.0);
    private_node_.param("rate_hz", rate_hz_, 10.0);
    input_timeout_s_ = std::max(0.05, input_timeout_s_);
    rate_hz_ = std::max(1.0, rate_hz_);

    stop_pub_ = node_.advertise<std_msgs::Bool>(stop_topic_, 1, true);
    stop_position_pub_ =
        node_.advertise<std_msgs::Bool>(stop_position_topic_, 1, true);
    candidate_pub_ =
        node_.advertise<std_msgs::Bool>(status_topic_ + "/candidate", 1);
    confirmed_pub_ =
        node_.advertise<std_msgs::Bool>(status_topic_ + "/confirmed", 1, true);
    hub_pub_ = node_.advertise<geometry_msgs::PointStamped>(
        status_topic_ + "/hub", 1);
    normal_pub_ = node_.advertise<geometry_msgs::Vector3Stamped>(
        status_topic_ + "/normal", 1);
    status_pub_ = node_.advertise<std_msgs::String>(status_topic_, 1, true);
    marker_pub_ = node_.advertise<visualization_msgs::MarkerArray>(
        status_topic_ + "/markers", 1, true);
    rotor_normal_pub_ = node_.advertise<geometry_msgs::Vector3Stamped>(
        "/rotor_normal", 1, true);
    rotor_plane_pub_ = node_.advertise<geometry_msgs::PointStamped>(
        "/rotor_plane_point", 1, true);
    coarse_ready_pub_ = node_.advertise<std_msgs::Bool>(
        "/wtb/blade_inspection/coarse_geometry_ready", 1, true);

    cloud_sub_ = node_.subscribe(cloud_topic_, 1,
                                 &FrontGeometryNode::cloudCallback, this);
    odometry_sub_ = node_.subscribe(odometry_topic_, 50,
                                    &FrontGeometryNode::odometryCallback, this);
    fsm_sub_ = node_.subscribe(fsm_topic_, 1,
                               &FrontGeometryNode::fsmCallback, this);
    timer_ = node_.createTimer(ros::Duration(1.0 / rate_hz_),
                               &FrontGeometryNode::timerCallback, this);

    publishBool(stop_pub_, false);
    publishBool(stop_position_pub_, false);
    publishBool(confirmed_pub_, false);
    publishBool(coarse_ready_pub_, false);
    visualization_msgs::MarkerArray clear;
    visualization_msgs::Marker marker;
    marker.action = visualization_msgs::Marker::DELETEALL;
    clear.markers.push_back(marker);
    marker_pub_.publish(clear);
    publishStatus("started", nullptr, "");
    ROS_INFO_STREAM("front geometry C++ node ready: cloud=" << cloud_topic_
                    << " odom=" << odometry_topic_ << " stop=" << stop_topic_);
  }

 private:
  struct CloudFrame {
    double stamp_s{0.0};
    std::vector<Eigen::Vector3d> points;
  };

  struct OdomFrame {
    double stamp_s{0.0};
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  };

  FrontGeometryConfig loadConfig() {
    FrontGeometryConfig value;
    private_node_.param("window_s", value.window_s, value.window_s);
    int vote_window = static_cast<int>(value.vote_window);
    int vote_required = static_cast<int>(value.vote_required);
    int min_cluster_points = static_cast<int>(value.min_cluster_points);
    int max_points = static_cast<int>(value.max_points);
    int seed = static_cast<int>(value.seed);
    private_node_.param("vote_window", vote_window, vote_window);
    private_node_.param("vote_required", vote_required, vote_required);
    private_node_.param("hub_mad_limit_m", value.hub_mad_limit_m,
                        value.hub_mad_limit_m);
    private_node_.param("front_confidence", value.front_confidence,
                        value.front_confidence);
    private_node_.param("voxel_size_m", value.voxel_size_m,
                        value.voxel_size_m);
    private_node_.param("max_points", max_points, max_points);
    private_node_.param("cluster_radius_m", value.cluster_radius_m,
                        value.cluster_radius_m);
    private_node_.param("min_cluster_points", min_cluster_points,
                        min_cluster_points);
    private_node_.param("min_blade_length_m", value.min_blade_length_m,
                        value.min_blade_length_m);
    private_node_.param("blade_angle_tolerance_deg",
                        value.blade_angle_tolerance_deg,
                        value.blade_angle_tolerance_deg);
    private_node_.param("stop_lead_m", value.stop_lead_m,
                        value.stop_lead_m);
    private_node_.param("use_proximity_gate", value.use_proximity_gate,
                        value.use_proximity_gate);
    private_node_.param("confirmation_hold_s", value.confirmation_hold_s,
                        value.confirmation_hold_s);
    private_node_.param("seed", seed, seed);
    value.vote_window = static_cast<std::size_t>(std::max(1, vote_window));
    value.vote_required = static_cast<std::size_t>(std::max(1, vote_required));
    value.min_cluster_points =
        static_cast<std::size_t>(std::max(1, min_cluster_points));
    value.max_points = static_cast<std::size_t>(std::max(0, max_points));
    value.seed = static_cast<std::uint32_t>(std::max(0, seed));
    return value;
  }

  static void publishBool(const ros::Publisher& publisher, bool value) {
    std_msgs::Bool message;
    message.data = value;
    publisher.publish(message);
  }

  bool frameMatches(const std::string& frame) const {
    return frame_id_.empty() || normalizedFrame(frame) == frame_id_;
  }

  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& message) {
    if (!frameMatches(message->header.frame_id)) {
      ROS_WARN_THROTTLE(2.0, "front geometry cloud frame mismatch");
      return;
    }
    const double stamp_s = message->header.stamp.toSec();
    if (!std::isfinite(stamp_s)) return;
    CloudFrame frame;
    frame.stamp_s = stamp_s;
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(*message, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(*message, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(*message, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        const Eigen::Vector3d point(*x, *y, *z);
        if (finiteVector(point)) frame.points.push_back(point);
      }
    } catch (const std::runtime_error& error) {
      ROS_WARN_THROTTLE(2.0, "front geometry cloud decode failed: %s",
                        error.what());
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    clouds_.push_back(std::move(frame));
    const double cutoff = stamp_s - std::max(1.0, detector_.config().window_s) - 0.25;
    while (!clouds_.empty() && clouds_.front().stamp_s < cutoff) {
      clouds_.pop_front();
    }
  }

  void odometryCallback(const nav_msgs::OdometryConstPtr& message) {
    if (!frameMatches(message->header.frame_id)) {
      ROS_WARN_THROTTLE(2.0, "front geometry odometry frame mismatch");
      return;
    }
    OdomFrame frame;
    frame.stamp_s = message->header.stamp.toSec();
    frame.position = Eigen::Vector3d(message->pose.pose.position.x,
                                     message->pose.pose.position.y,
                                     message->pose.pose.position.z);
    if (!std::isfinite(frame.stamp_s) || !finiteVector(frame.position)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    odometry_.push_back(frame);
    const double cutoff = frame.stamp_s -
                          std::max(2.0, detector_.config().window_s + 1.0);
    while (!odometry_.empty() && odometry_.front().stamp_s < cutoff) {
      odometry_.pop_front();
    }
  }

  void fsmCallback(const std_msgs::StringConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    fsm_state_ = message->data;
    fsm_received_ = true;
  }

  bool interpolatePosition(const std::deque<OdomFrame>& frames,
                           double stamp_s, Eigen::Vector3d* position) const {
    if (frames.empty()) return false;
    const OdomFrame* earlier = nullptr;
    for (const auto& frame : frames) {
      if (frame.stamp_s >= stamp_s) {
        if (earlier == nullptr) {
          if (std::abs(frame.stamp_s - stamp_s) > 0.15) return false;
          *position = frame.position;
          return true;
        }
        const double span = frame.stamp_s - earlier->stamp_s;
        if (span <= 1.0e-9) {
          *position = frame.position;
          return true;
        }
        const double ratio = (stamp_s - earlier->stamp_s) / span;
        if (ratio < -1.0e-6 || ratio > 1.000001) return false;
        *position = earlier->position + ratio * (frame.position - earlier->position);
        return true;
      }
      earlier = &frame;
    }
    if (earlier != nullptr && stamp_s - earlier->stamp_s <= 0.15) {
      *position = earlier->position;
      return true;
    }
    return false;
  }

  void publishGeometry(const FrontGeometryObservation& observation) {
    const ros::Time stamp(observation.stamp_s);
    if (finiteVector(observation.hub)) {
      geometry_msgs::PointStamped message;
      message.header.frame_id = frame_id_;
      message.header.stamp = stamp;
      message.point = pointMessage(observation.hub);
      hub_pub_.publish(message);
    }
    if (finiteVector(observation.normal)) {
      geometry_msgs::Vector3Stamped message;
      message.header.frame_id = frame_id_;
      message.header.stamp = stamp;
      message.vector.x = observation.normal.x();
      message.vector.y = observation.normal.y();
      message.vector.z = observation.normal.z();
      normal_pub_.publish(message);
    }
  }

  void publishConfirmedGeometry(double stamp_s) {
    const auto& status = detector_.status();
    geometry_msgs::PointStamped plane;
    plane.header.frame_id = frame_id_;
    plane.header.stamp = ros::Time(stamp_s);
    plane.point = pointMessage(status.representative_hub);
    geometry_msgs::Vector3Stamped normal;
    normal.header = plane.header;
    normal.vector.x = status.representative_normal.x();
    normal.vector.y = status.representative_normal.y();
    normal.vector.z = status.representative_normal.z();
    rotor_normal_pub_.publish(normal);
    rotor_plane_pub_.publish(plane);
    publishBool(coarse_ready_pub_, true);
  }

  visualization_msgs::Marker marker(int id, int type,
                                     const ros::Time& stamp) const {
    visualization_msgs::Marker value;
    value.header.frame_id = frame_id_;
    value.header.stamp = stamp;
    value.ns = "front_geometry_stop";
    value.id = id;
    value.type = type;
    value.action = visualization_msgs::Marker::ADD;
    value.pose.orientation.w = 1.0;
    return value;
  }

  void publishMarkers(const FrontGeometryObservation& observation,
                      const Eigen::Vector3d& vehicle_position) {
    Eigen::Vector3d hub = detector_.status().geometry_confirmed
                              ? detector_.status().representative_hub
                              : observation.hub;
    Eigen::Vector3d normal = detector_.status().geometry_confirmed
                                 ? detector_.status().representative_normal
                                 : observation.normal;
    visualization_msgs::MarkerArray array;
    if (!finiteVector(hub)) {
      visualization_msgs::Marker clear;
      clear.action = visualization_msgs::Marker::DELETEALL;
      array.markers.push_back(clear);
      marker_pub_.publish(array);
      return;
    }
    const ros::Time stamp(observation.stamp_s);
    float red = 0.55F, green = 0.55F, blue = 0.55F;
    if (detector_.status().latched) { red = 1.0F; green = 0.12F; blue = 0.08F; }
    else if (detector_.status().geometry_confirmed) {
      red = 0.10F; green = 1.0F; blue = 0.25F;
    } else if (observation.candidate) {
      red = 1.0F; green = 0.78F; blue = 0.05F;
    }
    auto sphere = marker(0, visualization_msgs::Marker::SPHERE, stamp);
    sphere.pose.position = pointMessage(hub);
    sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.85;
    sphere.color.r = red; sphere.color.g = green; sphere.color.b = blue;
    sphere.color.a = 1.0;
    array.markers.push_back(sphere);
    if (finiteVector(normal) && normal.norm() > 1.0e-9) {
      auto arrow = marker(1, visualization_msgs::Marker::ARROW, stamp);
      arrow.points = {pointMessage(hub), pointMessage(hub + 3.0 * normal)};
      arrow.scale.x = 0.12; arrow.scale.y = 0.28; arrow.scale.z = 0.34;
      arrow.color = sphere.color;
      array.markers.push_back(arrow);
    }
    auto text = marker(3, visualization_msgs::Marker::TEXT_VIEW_FACING, stamp);
    text.pose.position = pointMessage(hub + Eigen::Vector3d(0.0, 0.0, 1.0));
    text.scale.z = 0.55;
    text.color = sphere.color;
    std::ostringstream label;
    label << (detector_.status().latched ? "STOP TRIGGERED" :
              detector_.status().geometry_confirmed ? "HUB LOCKED / APPROACH" :
              observation.candidate ? "FRONT GEOMETRY CANDIDATE" :
                                      "GEOMETRY REJECTED")
          << "\nhub z=" << std::fixed << std::setprecision(2) << hub.z()
          << ", uav z=" << vehicle_position.z()
          << "\n" << detector_.status().reason;
    text.text = label.str();
    array.markers.push_back(text);
    marker_pub_.publish(array);
  }

  void publishStatus(const std::string& state,
                     const FrontGeometryObservation* observation,
                     const std::string& extra) {
    std_msgs::String message;
    std::ostringstream value;
    value << "{\"state\":\"" << state << "\",\"method\":\"FrontGeometry\""
          << ",\"triggered\":"
          << (detector_.status().latched ? "true" : "false")
          << ",\"geometry_confirmed\":"
          << (detector_.status().geometry_confirmed ? "true" : "false")
          << ",\"confirmation\":\"" << detector_.status().reason << "\"";
    if (observation != nullptr) {
      value << ",\"stamp_s\":" << observation->stamp_s
            << ",\"candidate\":" << (observation->candidate ? "true" : "false")
            << ",\"confidence\":" << observation->confidence
            << ",\"reason\":\"" << observation->reason << "\""
            << ",\"runtime_ms\":" << observation->runtime_ms;
    }
    if (!extra.empty()) value << ",\"detail\":\"" << extra << "\"";
    value << "}";
    message.data = value.str();
    status_pub_.publish(message);
  }

  void timerCallback(const ros::TimerEvent&) {
    if (detector_.status().latched) return;
    std::deque<CloudFrame> clouds;
    std::deque<OdomFrame> odometry;
    std::string fsm_state;
    bool fsm_received = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      clouds = clouds_;
      odometry = odometry_;
      fsm_state = fsm_state_;
      fsm_received = fsm_received_;
    }
    if (!fsm_received || fsm_state != "TOWER_CLIMB") {
      detector_.reset(fsm_received ? "waiting_for_TOWER_CLIMB" :
                                     "waiting_for_fsm_state");
      publishStatus(fsm_received ? "WAIT_TOWER_CLIMB" : "WAIT_INPUTS",
                    nullptr, fsm_state);
      return;
    }
    if (clouds.empty() || odometry.empty()) {
      publishStatus("WAIT_INPUTS", nullptr,
                    clouds.empty() ? "cloud" : "odometry");
      return;
    }
    const double stamp_s = clouds.back().stamp_s;
    if ((ros::Time::now().toSec() - stamp_s) > input_timeout_s_) {
      publishStatus("WAIT_INPUTS", nullptr, "fresh_cloud");
      return;
    }
    if (stamp_s <= last_processed_stamp_ + 1.0e-6) return;
    Eigen::Vector3d position;
    if (!interpolatePosition(odometry, stamp_s, &position)) {
      publishStatus("WAIT_INPUTS", nullptr, "synchronized_odometry");
      return;
    }
    FrontGeometryInput input;
    input.stamp_s = stamp_s;
    input.has_sensor_position = true;
    input.sensor_position = position;
    for (const auto& cloud : clouds) {
      if (stamp_s - detector_.config().window_s < cloud.stamp_s &&
          cloud.stamp_s <= stamp_s) {
        input.points.insert(input.points.end(), cloud.points.begin(),
                            cloud.points.end());
      }
    }
    const FrontGeometryObservation observation = detector_.observe(input);
    last_processed_stamp_ = stamp_s;
    publishBool(candidate_pub_, observation.candidate);
    publishGeometry(observation);
    const bool triggered = detector_.update(observation, position.z());
    if (triggered) {
      publishConfirmedGeometry(observation.stamp_s);
      publishBool(stop_pub_, true);
      publishBool(stop_position_pub_, true);
      publishBool(confirmed_pub_, true);
    }
    publishMarkers(observation, position);
    publishStatus(triggered ? "STOP_LATCHED" :
                  detector_.status().geometry_confirmed ? "APPROACHING" :
                                                         "DETECTING",
                  &observation, fsm_state);
    if (triggered) {
      ROS_WARN("FrontGeometry C++ climb stop latched: uav_z=%.3f hub_z=%.3f",
               position.z(), detector_.status().representative_hub.z());
    }
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  FrontGeometryDetector detector_;
  std::mutex mutex_;
  std::deque<CloudFrame> clouds_;
  std::deque<OdomFrame> odometry_;
  std::string fsm_state_;
  bool fsm_received_{false};
  double last_processed_stamp_{-std::numeric_limits<double>::infinity()};
  std::string frame_id_, cloud_topic_, odometry_topic_, fsm_topic_;
  std::string stop_topic_, stop_position_topic_, status_topic_;
  double input_timeout_s_{1.0};
  double rate_hz_{10.0};
  ros::Publisher stop_pub_, stop_position_pub_, candidate_pub_, confirmed_pub_;
  ros::Publisher hub_pub_, normal_pub_, status_pub_, marker_pub_;
  ros::Publisher rotor_normal_pub_, rotor_plane_pub_, coarse_ready_pub_;
  ros::Subscriber cloud_sub_, odometry_sub_, fsm_sub_;
  ros::Timer timer_;
};

}  // namespace wtb_perception

int main(int argc, char** argv) {
  ros::init(argc, argv, "front_geometry_climb_stop");
  wtb_perception::FrontGeometryNode node;
  ros::spin();
  return 0;
}
