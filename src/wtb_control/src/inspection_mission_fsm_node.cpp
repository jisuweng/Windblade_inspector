#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>

#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/Header.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>

namespace {

bool finite3(const double x, const double y, const double z) {
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

std::string normalizedFrame(const std::string& frame) {
  return (!frame.empty() && frame.front() == '/') ? frame.substr(1) : frame;
}

}  // namespace

class InspectionMissionFsmNode {
 public:
  InspectionMissionFsmNode() : nh_(), private_nh_("~") {
    if (!ros::Time::isValid()) {
      ROS_INFO("[MISSION_FSM_CPP] waiting for valid simulation time");
      ros::Time::waitForValid();
    }
    private_nh_.param("rate", rate_hz_, 20.0);
    private_nh_.param("stale_timeout", stale_timeout_, 1.0);
    private_nh_.param("reference_epoch_grace", reference_epoch_grace_, 0.5);
    private_nh_.param("inspection_blade_count", inspection_blade_count_, 3);
    inspection_blade_count_ = std::max(1, std::min(3, inspection_blade_count_));

    std::string stop_topic;
    std::string state_topic;
    std::string epoch_topic;
    std::string current_blade_topic;
    std::string stage_complete_topic;
    std::string fault_topic;
    std::string target_identity_topic;
    std::string target_reached_topic;
    std::string reference_epoch_topic;
    std::string odom_topic;
    std::string inspection_cloud_topic;
    private_nh_.param<std::string>("stop_topic", stop_topic, "/wtb/climb/stop");
    private_nh_.param<std::string>("fsm_state_topic", state_topic,
                                   "/wtb/climb/fsm_state");
    private_nh_.param<std::string>("fsm_epoch_topic", epoch_topic,
                                   "/wtb/climb/fsm_epoch");
    private_nh_.param<std::string>("current_blade_topic", current_blade_topic,
                                   "/wtb/blade_inspection/current_blade_id");
    private_nh_.param<std::string>("stage_complete_topic", stage_complete_topic,
                                   "/wtb/blade_inspection/stage_complete");
    private_nh_.param<std::string>("fault_topic", fault_topic,
                                   "/wtb/blade_inspection/fault");
    private_nh_.param<std::string>("target_identity_topic", target_identity_topic,
                                   "/wtb/blade_inspection/target_identity");
    private_nh_.param<std::string>("target_reached_topic", target_reached_topic,
                                   "/wtb/blade_inspection/target_reached_id");
    private_nh_.param<std::string>("reference_epoch_topic", reference_epoch_topic,
                                   "/wtb/control/reference_epoch");
    private_nh_.param<std::string>("odom_topic", odom_topic, "/wtb/odom");
    private_nh_.param<std::string>("inspection_cloud_topic", inspection_cloud_topic,
                                   "/wtb/cloud_without_tower");

    state_pub_ = nh_.advertise<std_msgs::String>(state_topic, 1, true);
    epoch_pub_ = nh_.advertise<std_msgs::Header>(epoch_topic, 1, true);
    current_blade_pub_ =
        nh_.advertise<std_msgs::Int32>(current_blade_topic, 1, true);

    stop_sub_ = nh_.subscribe(stop_topic, 1, &InspectionMissionFsmNode::stopCallback, this);
    stage_complete_sub_ = nh_.subscribe(
        stage_complete_topic, 10,
        &InspectionMissionFsmNode::stageCompleteCallback, this);
    fault_sub_ = nh_.subscribe(fault_topic, 10,
                               &InspectionMissionFsmNode::faultCallback, this);
    target_identity_sub_ = nh_.subscribe(
        target_identity_topic, 1,
        &InspectionMissionFsmNode::targetIdentityCallback, this);
    target_reached_sub_ = nh_.subscribe(
        target_reached_topic, 10,
        &InspectionMissionFsmNode::targetReachedCallback, this);
    reference_epoch_sub_ = nh_.subscribe(
        reference_epoch_topic, 1,
        &InspectionMissionFsmNode::referenceEpochCallback, this);
    odom_sub_ = nh_.subscribe(odom_topic, 1,
                              &InspectionMissionFsmNode::odomCallback, this);
    inspection_cloud_sub_ = nh_.subscribe(
        inspection_cloud_topic, 1,
        &InspectionMissionFsmNode::inspectionCloudCallback, this);
    alignment_complete_sub_ = nh_.subscribe(
        "/wtb/blade_inspection/alignment_complete", 1,
        &InspectionMissionFsmNode::alignmentCompleteCallback, this);
    geometry_converged_sub_ = nh_.subscribe(
        "/wtb/blade_inspection/geometry_converged", 1,
        &InspectionMissionFsmNode::geometryConvergedCallback, this);
    rest_angle_sub_ = nh_.subscribe(
        "/rest_angle", 1, &InspectionMissionFsmNode::restAngleCallback, this);
    blade_id_sub_ = nh_.subscribe(
        "/blade_id", 1, &InspectionMissionFsmNode::bladeIdCallback, this);
    hub_sub_ = nh_.subscribe(
        "/hub_center", 1, &InspectionMissionFsmNode::hubCallback, this);
    normal_sub_ = nh_.subscribe(
        "/wtb/blade_inspection/oriented_rotor_normal", 1,
        &InspectionMissionFsmNode::normalCallback, this);
    directions_sub_ = nh_.subscribe(
        "/blade_direction", 1,
        &InspectionMissionFsmNode::directionsCallback, this);
    bri_sub_ = nh_.subscribe(
        "/bri_points", 1, &InspectionMissionFsmNode::briCallback, this);
    px4_ready_sub_ = nh_.subscribe(
        "/wtb/blade_inspection/px4_ready", 1,
        &InspectionMissionFsmNode::px4ReadyCallback, this);

    state_entered_ = ros::Time::now();
    publishStateLocked();
    timer_ = nh_.createTimer(ros::Duration(1.0 / std::max(1.0, rate_hz_)),
                             &InspectionMissionFsmNode::timerCallback, this);
    ROS_INFO("[MISSION_FSM_CPP] started; this node never publishes motion commands");
  }

 private:
  static constexpr const char* kTowerClimb = "TOWER_CLIMB";
  static constexpr const char* kHubEstimationHold = "HUB_ESTIMATION_HOLD";
  static constexpr const char* kHubAlignment = "HUB_ALIGNMENT";
  static constexpr const char* kHubDistanceHold = "HUB_DISTANCE_HOLD";
  static constexpr const char* kBladeWaitReady = "BLADE_WAIT_READY";
  static constexpr const char* kBladeBboxBuild = "BLADE_BBOX_BUILD";
  static constexpr const char* kBladeApproach = "BLADE_APPROACH";
  static constexpr const char* kBladeYellow = "BLADE_YELLOW";
  static constexpr const char* kBladeYellowToRed = "BLADE_YELLOW_TO_RED";
  static constexpr const char* kBladeRed = "BLADE_RED";
  static constexpr const char* kBladeRedToPurple = "BLADE_RED_TO_PURPLE";
  static constexpr const char* kBladePurple = "BLADE_PURPLE";
  static constexpr const char* kBladePurpleToBlue = "BLADE_PURPLE_TO_BLUE";
  static constexpr const char* kBladeBlue = "BLADE_BLUE";
  static constexpr const char* kBladeReturn = "BLADE_RETURN";
  static constexpr const char* kInspectionFinished = "INSPECTION_FINISHED";
  static constexpr const char* kInspectionError = "INSPECTION_ERROR";

  const std::unordered_map<std::string, std::string> next_state_{
      {kBladeBboxBuild, kBladeApproach},
      {kBladeApproach, kBladeYellow},
      {kBladeYellow, kBladeYellowToRed},
      {kBladeYellowToRed, kBladeRed},
      {kBladeRed, kBladeRedToPurple},
      {kBladeRedToPurple, kBladePurple},
      {kBladePurple, kBladePurpleToBlue},
      {kBladePurpleToBlue, kBladeBlue},
      {kBladeBlue, kBladeReturn},
  };

  bool isBladeActive(const std::string& state) const {
    return state == kBladeReturn || next_state_.count(state) > 0;
  }

  bool isHubState(const std::string& state) const {
    return state == kHubEstimationHold || state == kHubAlignment ||
           state == kHubDistanceHold;
  }

  static bool sameIdentity(const std_msgs::Header& lhs,
                           const std_msgs::Header& rhs) {
    return lhs.seq == rhs.seq && lhs.stamp == rhs.stamp &&
           normalizedFrame(lhs.frame_id) == normalizedFrame(rhs.frame_id);
  }

  bool referenceEpochValidLocked(const ros::Time& now) const {
    if (!have_reference_epoch_ || reference_epoch_.seq != epoch_ ||
        reference_epoch_.frame_id != state_) {
      return false;
    }
    const double age = (now - reference_epoch_.stamp).toSec();
    return age >= -0.1 && age <= stale_timeout_;
  }

  void publishStateLocked() {
    std_msgs::String state_message;
    state_message.data = state_;
    state_pub_.publish(state_message);

    std_msgs::Header epoch_message;
    epoch_message.seq = epoch_;
    epoch_message.stamp = state_entered_;
    epoch_message.frame_id = state_;
    epoch_pub_.publish(epoch_message);

    std_msgs::Int32 blade_message;
    blade_message.data = current_blade_id_;
    current_blade_pub_.publish(blade_message);
  }

  void transitionLocked(const std::string& next, const std::string& reason) {
    if (next == state_) {
      return;
    }
    const std::string previous = state_;
    state_ = next;
    state_entered_ = ros::Time::now();
    ++epoch_;
    have_stage_complete_ = false;
    publishStateLocked();
    ROS_WARN_STREAM("[MISSION_FSM_CPP] " << previous << " -> " << next
                    << " (" << reason << ")");
  }

  void stopCallback(const std_msgs::Bool::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_latched_ = stop_latched_ || message->data;
  }

  void stageCompleteCallback(const std_msgs::Header::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_stage_complete_ = *message;
    have_stage_complete_ = true;
  }

  void faultCallback(const std_msgs::String::ConstPtr& message) {
    if (message->data.empty()) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    pending_fault_ = message->data;
  }

  void targetIdentityCallback(const std_msgs::Header::ConstPtr& message) {
    if (message->seq == 0 || message->stamp.isZero()) {
      std::lock_guard<std::mutex> lock(mutex_);
      have_current_target_identity_ = false;
      have_reached_target_identity_ = false;
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    current_target_identity_ = *message;
    current_target_identity_.frame_id = normalizedFrame(message->frame_id);
    have_current_target_identity_ = !current_target_identity_.frame_id.empty();
  }

  void targetReachedCallback(const std_msgs::Header::ConstPtr& message) {
    if (message->seq == 0 || message->stamp.isZero()) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    std_msgs::Header reached = *message;
    reached.frame_id = normalizedFrame(message->frame_id);
    if (!have_current_target_identity_ ||
        !sameIdentity(reached, current_target_identity_)) {
      ROS_WARN_THROTTLE(1.0, "[MISSION_FSM_CPP] ignored stale target ACK");
      return;
    }
    reached_target_identity_ = reached;
    have_reached_target_identity_ = true;
  }

  void referenceEpochCallback(const std_msgs::Header::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    reference_epoch_ = *message;
    have_reference_epoch_ =
        message->seq > 0 && !message->stamp.isZero() &&
        !message->frame_id.empty();
  }

  void odomCallback(const nav_msgs::Odometry::ConstPtr& message) {
    const auto& position = message->pose.pose.position;
    if (normalizedFrame(message->header.frame_id).empty() ||
        !finite3(position.x, position.y, position.z)) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    odom_ = *message;
    odom_received_ = ros::Time::now();
    have_odom_ = true;
  }

  void inspectionCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    if (normalizedFrame(message->header.frame_id).empty()) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    inspection_cloud_header_ = message->header;
    inspection_cloud_received_ = ros::Time::now();
    have_inspection_cloud_ = true;
  }

  void alignmentCompleteCallback(const std_msgs::Bool::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    alignment_complete_ = message->data;
  }

  void geometryConvergedCallback(const std_msgs::Bool::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    geometry_converged_ = message->data;
  }

  void restAngleCallback(const std_msgs::Float32MultiArray::ConstPtr& message) {
    bool valid = message->data.size() == 3;
    for (const float value : message->data) {
      valid = valid && std::isfinite(value);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    rest_angles_ready_ = valid;
  }

  void bladeIdCallback(const std_msgs::String::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    blade_id_ready_ = message->data.find("REST_ANGLE_CONVERGED") == 0;
  }

  void hubCallback(const geometry_msgs::PointStamped::ConstPtr& message) {
    const auto& point = message->point;
    const bool valid = !normalizedFrame(message->header.frame_id).empty() &&
                       finite3(point.x, point.y, point.z);
    std::lock_guard<std::mutex> lock(mutex_);
    hub_ready_ = valid;
  }

  void normalCallback(const geometry_msgs::Vector3Stamped::ConstPtr& message) {
    const auto& vector = message->vector;
    const double norm = std::sqrt(vector.x * vector.x + vector.y * vector.y +
                                  vector.z * vector.z);
    const bool valid = !normalizedFrame(message->header.frame_id).empty() &&
                       finite3(vector.x, vector.y, vector.z) && norm > 1.0e-6;
    std::lock_guard<std::mutex> lock(mutex_);
    normal_ready_ = valid;
  }

  static bool validPoseArray(const geometry_msgs::PoseArray& message,
                             const bool require_nonzero) {
    if (message.poses.size() != 3 ||
        normalizedFrame(message.header.frame_id).empty()) {
      return false;
    }
    for (const auto& pose : message.poses) {
      const auto& point = pose.position;
      if (!finite3(point.x, point.y, point.z)) {
        return false;
      }
      if (require_nonzero &&
          std::sqrt(point.x * point.x + point.y * point.y +
                    point.z * point.z) <= 1.0e-6) {
        return false;
      }
    }
    return true;
  }

  void directionsCallback(const geometry_msgs::PoseArray::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    directions_ready_ = validPoseArray(*message, true);
  }

  void briCallback(const geometry_msgs::PoseArray::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    bri_ready_ = validPoseArray(*message, false);
  }

  void px4ReadyCallback(const std_msgs::Bool::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    px4_ready_ = message->data;
  }

  bool inspectionInputsReadyLocked(const ros::Time& now) const {
    if (!have_odom_ || !have_inspection_cloud_) {
      return false;
    }
    const double odom_age = (now - odom_received_).toSec();
    const double cloud_age = (now - inspection_cloud_received_).toSec();
    const std::string odom_frame = normalizedFrame(odom_.header.frame_id);
    const std::string cloud_frame =
        normalizedFrame(inspection_cloud_header_.frame_id);
    return alignment_complete_ && geometry_converged_ && rest_angles_ready_ &&
           blade_id_ready_ && hub_ready_ && normal_ready_ && directions_ready_ &&
           bri_ready_ && px4_ready_ && odom_age >= 0.0 &&
           odom_age <= stale_timeout_ && cloud_age >= 0.0 &&
           cloud_age <= stale_timeout_ && !odom_frame.empty() &&
           odom_frame == cloud_frame;
  }

  void consumeStageCompletionLocked(const ros::Time& now) {
    if (!have_stage_complete_) {
      return;
    }
    const std_msgs::Header event = pending_stage_complete_;
    have_stage_complete_ = false;
    const double age = (now - event.stamp).toSec();
    if (static_cast<int>(event.seq) != current_blade_id_ ||
        event.frame_id != state_ || event.stamp < state_entered_ ||
        age < -0.1 || age > 2.0) {
      ROS_WARN_STREAM("[MISSION_FSM_CPP] ignored mismatched completion: blade="
                      << event.seq << " state=" << event.frame_id
                      << " age=" << age);
      return;
    }
    if (state_ == kBladeReturn) {
      if (current_blade_id_ < inspection_blade_count_) {
        ++current_blade_id_;
        transitionLocked(kBladeBboxBuild, "start next blade bbox");
      } else {
        transitionLocked(kInspectionFinished, "all blades completed");
      }
      return;
    }
    const auto iterator = next_state_.find(state_);
    if (iterator != next_state_.end()) {
      transitionLocked(iterator->second, "validated stage completion");
    }
  }

  void timerCallback(const ros::TimerEvent&) {
    std::lock_guard<std::mutex> lock(mutex_);
    const ros::Time now = ros::Time::now();
    if (!pending_fault_.empty() &&
        (isBladeActive(state_) || state_ == kBladeBboxBuild)) {
      const std::string reason = pending_fault_;
      pending_fault_.clear();
      transitionLocked(kInspectionError, reason);
      return;
    }

    if (state_ == kTowerClimb && stop_latched_) {
      transitionLocked(kHubEstimationHold, "tower stop latched");
    }
    const bool reached_current_target =
        have_current_target_identity_ && have_reached_target_identity_ &&
        sameIdentity(current_target_identity_, reached_target_identity_);
    const bool reference_valid = referenceEpochValidLocked(now);
    const bool reference_epoch_settled =
        (now - state_entered_).toSec() >= reference_epoch_grace_;

    if (isHubState(state_) && alignment_complete_ &&
        reached_current_target) {
      transitionLocked(kBladeWaitReady,
                       "final hub target reached and alignment complete");
      return;
    }

    if (state_ == kHubEstimationHold) {
      if (reference_valid) {
        transitionLocked(kHubAlignment, "controller accepted hub target");
      }
    } else if (state_ == kHubAlignment) {
      if (!reference_valid && reference_epoch_settled) {
        transitionLocked(kHubEstimationHold, "hub reference invalid");
      } else if (reached_current_target) {
        transitionLocked(kHubDistanceHold, "hub target reached");
      }
    } else if (state_ == kHubDistanceHold) {
      if (!reference_valid && reference_epoch_settled) {
        transitionLocked(kHubEstimationHold, "hub reference expired");
      } else if (have_current_target_identity_ &&
                 !reached_current_target) {
        transitionLocked(kHubAlignment, "new hub target");
      }
    } else if (state_ == kBladeWaitReady) {
      if (inspectionInputsReadyLocked(now)) {
        transitionLocked(kBladeBboxBuild, "inspection inputs ready");
      }
    } else if (isBladeActive(state_) || state_ == kBladeBboxBuild) {
      consumeStageCompletionLocked(now);
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  std::mutex mutex_;

  double rate_hz_{20.0};
  double stale_timeout_{1.0};
  double reference_epoch_grace_{0.5};
  int inspection_blade_count_{3};
  int current_blade_id_{1};
  std::string state_{kTowerClimb};
  ros::Time state_entered_;
  uint32_t epoch_{1};

  bool stop_latched_{false};
  bool alignment_complete_{false};
  bool geometry_converged_{false};
  bool rest_angles_ready_{false};
  bool blade_id_ready_{false};
  bool hub_ready_{false};
  bool normal_ready_{false};
  bool directions_ready_{false};
  bool bri_ready_{false};
  bool px4_ready_{false};
  bool have_current_target_identity_{false};
  bool have_reached_target_identity_{false};
  std_msgs::Header current_target_identity_;
  std_msgs::Header reached_target_identity_;
  bool have_reference_epoch_{false};
  std_msgs::Header reference_epoch_;
  std::string pending_fault_;

  bool have_odom_{false};
  nav_msgs::Odometry odom_;
  ros::Time odom_received_;
  bool have_inspection_cloud_{false};
  std_msgs::Header inspection_cloud_header_;
  ros::Time inspection_cloud_received_;
  bool have_stage_complete_{false};
  std_msgs::Header pending_stage_complete_;

  ros::Publisher state_pub_;
  ros::Publisher epoch_pub_;
  ros::Publisher current_blade_pub_;
  ros::Subscriber stop_sub_;
  ros::Subscriber stage_complete_sub_;
  ros::Subscriber fault_sub_;
  ros::Subscriber target_identity_sub_;
  ros::Subscriber target_reached_sub_;
  ros::Subscriber reference_epoch_sub_;
  ros::Subscriber odom_sub_;
  ros::Subscriber inspection_cloud_sub_;
  ros::Subscriber alignment_complete_sub_;
  ros::Subscriber geometry_converged_sub_;
  ros::Subscriber rest_angle_sub_;
  ros::Subscriber blade_id_sub_;
  ros::Subscriber hub_sub_;
  ros::Subscriber normal_sub_;
  ros::Subscriber directions_sub_;
  ros::Subscriber bri_sub_;
  ros::Subscriber px4_ready_sub_;
  ros::Timer timer_;
};

constexpr const char* InspectionMissionFsmNode::kTowerClimb;
constexpr const char* InspectionMissionFsmNode::kHubEstimationHold;
constexpr const char* InspectionMissionFsmNode::kHubAlignment;
constexpr const char* InspectionMissionFsmNode::kHubDistanceHold;
constexpr const char* InspectionMissionFsmNode::kBladeWaitReady;
constexpr const char* InspectionMissionFsmNode::kBladeBboxBuild;
constexpr const char* InspectionMissionFsmNode::kBladeApproach;
constexpr const char* InspectionMissionFsmNode::kBladeYellow;
constexpr const char* InspectionMissionFsmNode::kBladeYellowToRed;
constexpr const char* InspectionMissionFsmNode::kBladeRed;
constexpr const char* InspectionMissionFsmNode::kBladeRedToPurple;
constexpr const char* InspectionMissionFsmNode::kBladePurple;
constexpr const char* InspectionMissionFsmNode::kBladePurpleToBlue;
constexpr const char* InspectionMissionFsmNode::kBladeBlue;
constexpr const char* InspectionMissionFsmNode::kBladeReturn;
constexpr const char* InspectionMissionFsmNode::kInspectionFinished;
constexpr const char* InspectionMissionFsmNode::kInspectionError;

int main(int argc, char** argv) {
  ros::init(argc, argv, "inspection_mission_fsm_node");
  InspectionMissionFsmNode node;
  ros::spin();
  return 0;
}
