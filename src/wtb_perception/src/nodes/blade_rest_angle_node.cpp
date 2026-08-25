#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>

#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/Header.h>
#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include "wtb_perception/blade_rest_angle_estimator.hpp"

namespace wtb_perception {
namespace {

std::string normalizedFrame(std::string frame) {
  while (!frame.empty() && frame.front() == '/') frame.erase(frame.begin());
  return frame;
}

struct MessageIdentity {
  std::uint32_t sequence{0};
  std::uint64_t stamp_ns{0};
  std::string frame;
  bool valid{false};
};

MessageIdentity identity(const std_msgs::Header& header, bool require_sequence) {
  MessageIdentity value;
  value.sequence = header.seq;
  value.stamp_ns = header.stamp.toNSec();
  value.frame = normalizedFrame(header.frame_id);
  value.valid = value.stamp_ns > 0 && !value.frame.empty() &&
                (!require_sequence || value.sequence > 0);
  return value;
}

bool sameBundle(const MessageIdentity& left, const MessageIdentity& right) {
  return left.valid && right.valid && left.stamp_ns == right.stamp_ns &&
         left.frame == right.frame;
}

geometry_msgs::Point point(const Eigen::Vector3d& value) {
  geometry_msgs::Point message;
  message.x = value.x();
  message.y = value.y();
  message.z = value.z();
  return message;
}

}  // namespace

class BladeRestAngleNode {
 public:
  BladeRestAngleNode() : private_node_("~"), estimator_(loadConfig()) {
    private_node_.param("rest_angle/tower_reference_topic",
                        tower_reference_topic_,
                        std::string("/wtb/tower_profile/axis_reference"));
    private_node_.param("rest_angle/tower_reference_ready_topic",
                        tower_ready_topic_,
                        std::string("/wtb/tower_profile/ready"));
    private_node_.param("rest_angle/tower_reference_identity_topic",
                        tower_identity_topic_,
                        std::string("/wtb/tower_profile/axis_reference_identity"));
    private_node_.param("rest_angle/require_tower_reference_ready",
                        require_tower_ready_, true);
    private_node_.param("rate_hz", rate_hz_, 5.0);
    rate_hz_ = std::max(1.0, rate_hz_);

    hub_sub_ = node_.subscribe("/hub_center", 1,
                               &BladeRestAngleNode::hubCallback, this);
    directions_sub_ = node_.subscribe(
        "/blade_direction", 1,
        &BladeRestAngleNode::directionsCallback, this);
    normal_sub_ = node_.subscribe(
        "/wtb/blade_inspection/oriented_rotor_normal", 1,
        &BladeRestAngleNode::normalCallback, this);
    tower_sub_ = node_.subscribe(tower_reference_topic_, 1,
                                 &BladeRestAngleNode::towerCallback, this);
    tower_identity_sub_ = node_.subscribe(
        tower_identity_topic_, 1,
        &BladeRestAngleNode::towerIdentityCallback, this);
    if (!tower_ready_topic_.empty()) {
      tower_ready_sub_ = node_.subscribe(
          tower_ready_topic_, 1,
          &BladeRestAngleNode::towerReadyCallback, this);
    }
    converged_sub_ = node_.subscribe(
        "/wtb/blade_inspection/geometry_converged", 1,
        &BladeRestAngleNode::convergedCallback, this);
    converged_identity_sub_ = node_.subscribe(
        "/wtb/blade_inspection/geometry_converged_identity", 1,
        &BladeRestAngleNode::convergedIdentityCallback, this);

    blade_id_pub_ = node_.advertise<std_msgs::String>("/blade_id", 1, true);
    angle_pub_ = node_.advertise<std_msgs::Float32MultiArray>(
        "/rest_angle", 1, true);
    rotor_angle_pub_ = node_.advertise<std_msgs::Float32>(
        "/wtb/blade_inspection/rotor_rest_angle", 1, true);
    marker_pub_ = node_.advertise<visualization_msgs::MarkerArray>(
        "/blade_rest_angle_markers", 1, true);
    timer_ = node_.createTimer(ros::Duration(1.0 / rate_hz_),
                               &BladeRestAngleNode::timerCallback, this);
    ROS_INFO("blade rest-angle C++ node ready; waiting for converged geometry");
  }

 private:
  BladeRestAngleConfig loadConfig() {
    BladeRestAngleConfig config;
    private_node_.param("rest_angle/allow_gravity_fallback",
                        config.allow_gravity_fallback, false);
    private_node_.param("rest_angle/blade_spacing_target_deg",
                        config.spacing_target_deg, 120.0);
    private_node_.param("rest_angle/blade_spacing_tolerance_deg",
                        config.spacing_tolerance_deg, 15.0);
    return config;
  }

  void hubCallback(const geometry_msgs::PointStampedConstPtr& message) {
    const Eigen::Vector3d value(message->point.x, message->point.y,
                                message->point.z);
    std::lock_guard<std::mutex> lock(mutex_);
    have_hub_ = value.array().isFinite().all();
    if (have_hub_) hub_ = value;
    hub_identity_ = identity(message->header, false);
    published_signature_.clear();
  }

  void normalCallback(const geometry_msgs::Vector3StampedConstPtr& message) {
    Eigen::Vector3d value(message->vector.x, message->vector.y,
                          message->vector.z);
    const double norm = value.norm();
    std::lock_guard<std::mutex> lock(mutex_);
    have_normal_ = value.array().isFinite().all() && norm > 1.0e-9;
    if (have_normal_) normal_ = value / norm;
    normal_identity_ = identity(message->header, false);
    published_signature_.clear();
  }

  void directionsCallback(const geometry_msgs::PoseArrayConstPtr& message) {
    std::array<Eigen::Vector3d, 3> values;
    bool valid = message->poses.size() == 3;
    if (valid) {
      for (std::size_t index = 0; index < 3; ++index) {
        values[index] = Eigen::Vector3d(message->poses[index].position.x,
                                         message->poses[index].position.y,
                                         message->poses[index].position.z);
        if (!values[index].array().isFinite().all() ||
            values[index].norm() <= 1.0e-9) valid = false;
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    have_directions_ = valid;
    if (valid) directions_ = values;
    directions_identity_ = identity(message->header, false);
    published_signature_.clear();
  }

  void towerCallback(const geometry_msgs::PointStampedConstPtr& message) {
    const Eigen::Vector3d value(message->point.x, message->point.y,
                                message->point.z);
    std::lock_guard<std::mutex> lock(mutex_);
    have_tower_ = value.array().isFinite().all();
    if (have_tower_) tower_reference_ = value;
    tower_point_identity_ = identity(message->header, false);
    published_signature_.clear();
  }

  void towerIdentityCallback(const std_msgs::HeaderConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    tower_identity_ = identity(*message, true);
    published_signature_.clear();
  }

  void towerReadyCallback(const std_msgs::BoolConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    tower_ready_ = message->data;
    if (!tower_ready_) {
      have_tower_ = false;
      tower_point_identity_ = MessageIdentity();
      tower_identity_ = MessageIdentity();
    }
    published_signature_.clear();
  }

  void convergedCallback(const std_msgs::BoolConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (geometry_converged_ == message->data) return;
    geometry_converged_ = message->data;
    published_signature_.clear();
    if (!geometry_converged_) {
      converged_identity_ = MessageIdentity();
      publishFailureLocked("WAITING_FOR_FERMAT_CONVERGENCE", true);
    }
  }

  void convergedIdentityCallback(const std_msgs::HeaderConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    converged_identity_ = identity(*message, true);
    published_signature_.clear();
  }

  visualization_msgs::Marker baseMarker(int id, int type,
                                         const ros::Time& stamp,
                                         const std::string& frame) const {
    visualization_msgs::Marker marker;
    marker.header.frame_id = frame;
    marker.header.stamp = stamp;
    marker.ns = "blade_rest_angle";
    marker.id = id;
    marker.type = type;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    return marker;
  }

  void publishResultLocked(const BladeRestAngleResult& result) {
    std_msgs::Float32MultiArray angles;
    for (const double value : result.angles_deg) {
      angles.data.push_back(static_cast<float>(value));
    }
    angle_pub_.publish(angles);
    std_msgs::Float32 rest;
    rest.data = static_cast<float>(result.restAngleDeg());
    rotor_angle_pub_.publish(rest);
    std_msgs::String status;
    std::ostringstream text;
    text << result.reason << " | Blade1=" << std::fixed << std::setprecision(2)
         << result.angles_deg[0] << " deg, Blade2=" << result.angles_deg[1]
         << " deg, Blade3=" << result.angles_deg[2] << " deg";
    status.data = text.str();
    blade_id_pub_.publish(status);

    const ros::Time now = ros::Time::now();
    visualization_msgs::MarkerArray markers;
    visualization_msgs::Marker clear;
    clear.action = visualization_msgs::Marker::DELETEALL;
    markers.markers.push_back(clear);
    auto hub = baseMarker(0, visualization_msgs::Marker::SPHERE, now,
                          converged_identity_.frame);
    hub.pose.position = point(hub_);
    hub.scale.x = hub.scale.y = hub.scale.z = 0.7;
    hub.color.r = 1.0; hub.color.a = 1.0;
    markers.markers.push_back(hub);
    auto zero = baseMarker(1, visualization_msgs::Marker::ARROW, now,
                           converged_identity_.frame);
    zero.points = {point(hub_), point(hub_ + 3.0 * result.zero_axis)};
    zero.scale.x = 0.14; zero.scale.y = 0.35; zero.scale.z = 0.45;
    zero.color.g = 1.0; zero.color.a = 1.0;
    markers.markers.push_back(zero);
    for (std::size_t index = 0; index < 3; ++index) {
      auto arrow = baseMarker(10 + static_cast<int>(index),
                              visualization_msgs::Marker::ARROW, now,
                              converged_identity_.frame);
      const Eigen::Vector3d endpoint =
          hub_ + 8.0 * result.sorted_directions[index];
      arrow.points = {point(hub_), point(endpoint)};
      arrow.scale.x = 0.16; arrow.scale.y = 0.38; arrow.scale.z = 0.48;
      arrow.color.b = 1.0; arrow.color.a = 1.0;
      markers.markers.push_back(arrow);
      auto label = baseMarker(20 + static_cast<int>(index),
                              visualization_msgs::Marker::TEXT_VIEW_FACING,
                              now, converged_identity_.frame);
      label.pose.position = point(endpoint + Eigen::Vector3d(0.0, 0.0, 0.6));
      label.scale.z = 0.55;
      label.color.r = 0.3; label.color.g = 0.8; label.color.b = 1.0;
      label.color.a = 1.0;
      std::ostringstream label_text;
      label_text << "Blade " << index + 1 << "\n" << std::fixed
                 << std::setprecision(1) << result.angles_deg[index] << " deg";
      label.text = label_text.str();
      markers.markers.push_back(label);
    }
    marker_pub_.publish(markers);
  }

  void publishFailureLocked(const std::string& reason, bool waiting = false) {
    std_msgs::String status;
    status.data = waiting ? reason : "FAIL: " + reason;
    blade_id_pub_.publish(status);
    angle_pub_.publish(std_msgs::Float32MultiArray());
    std_msgs::Float32 rest;
    rest.data = std::numeric_limits<float>::quiet_NaN();
    rotor_angle_pub_.publish(rest);
  }

  void timerCallback(const ros::TimerEvent&) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!geometry_converged_) {
      ROS_INFO_THROTTLE(3.0, "rest angle waiting for Fermat convergence");
      return;
    }
    if (!converged_identity_.valid) {
      ROS_WARN_THROTTLE(2.0, "rest angle waiting for valid convergence identity");
      return;
    }
    if (!have_hub_ || !have_normal_ || !have_directions_) {
      ROS_WARN_THROTTLE(2.0, "rest angle waiting for complete Fermat geometry");
      return;
    }
    if (!sameBundle(hub_identity_, converged_identity_) ||
        !sameBundle(normal_identity_, converged_identity_) ||
        !sameBundle(directions_identity_, converged_identity_)) {
      ROS_WARN_THROTTLE(2.0, "rest angle rejected mixed Fermat generations");
      return;
    }
    bool tower_available = have_tower_ && tower_point_identity_.valid &&
                           tower_identity_.valid &&
                           sameBundle(tower_point_identity_, tower_identity_) &&
                           tower_point_identity_.frame == converged_identity_.frame;
    if (require_tower_ready_ && !tower_ready_) tower_available = false;

    BladeRestAngleInput input;
    input.hub = hub_;
    input.normal = normal_;
    input.directions = directions_;
    input.tower_reference_available = tower_available;
    input.tower_reference = tower_reference_;
    const BladeRestAngleResult result = estimator_.estimate(input);
    if (!result.success) {
      if (!tower_available && !estimator_.config().allow_gravity_fallback) {
        ROS_WARN_THROTTLE(2.0, "rest angle waiting for synchronized tower axis");
        return;
      }
      const std::string signature = "failure:" + result.reason;
      if (signature != published_signature_) {
        published_signature_ = signature;
        publishFailureLocked(result.reason);
      }
      return;
    }
    std::ostringstream signature;
    signature << converged_identity_.sequence << ':'
              << converged_identity_.stamp_ns << ':'
              << tower_identity_.sequence << ':';
    for (double angle : result.angles_deg) signature << std::setprecision(8) << angle << ',';
    if (signature.str() == published_signature_) return;
    published_signature_ = signature.str();
    publishResultLocked(result);
    ROS_INFO("ROTOR_REST_ANGLE_FINAL: a_H=%.3fdeg", result.restAngleDeg());
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  BladeRestAngleEstimator estimator_;
  std::mutex mutex_;
  Eigen::Vector3d hub_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d tower_reference_{Eigen::Vector3d::Zero()};
  std::array<Eigen::Vector3d, 3> directions_;
  bool have_hub_{false}, have_normal_{false}, have_directions_{false};
  bool have_tower_{false}, tower_ready_{false}, geometry_converged_{false};
  bool require_tower_ready_{true};
  MessageIdentity hub_identity_, normal_identity_, directions_identity_;
  MessageIdentity tower_point_identity_, tower_identity_, converged_identity_;
  std::string published_signature_;
  std::string tower_reference_topic_, tower_ready_topic_, tower_identity_topic_;
  double rate_hz_{5.0};
  ros::Subscriber hub_sub_, directions_sub_, normal_sub_, tower_sub_;
  ros::Subscriber tower_identity_sub_, tower_ready_sub_;
  ros::Subscriber converged_sub_, converged_identity_sub_;
  ros::Publisher blade_id_pub_, angle_pub_, rotor_angle_pub_, marker_pub_;
  ros::Timer timer_;
};

}  // namespace wtb_perception

int main(int argc, char** argv) {
  ros::init(argc, argv, "blade_rest_angle_estimator");
  wtb_perception::BladeRestAngleNode node;
  ros::spin();
  return 0;
}
