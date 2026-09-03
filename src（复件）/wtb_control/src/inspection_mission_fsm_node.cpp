#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>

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
#include <wtb_interfaces/MissionStatus.h>

#include "wtb_control/controller_utils.hpp"
#include "wtb_control/mission_fsm.hpp"
#include "wtb_control/mission_status_wire.hpp"
#include "wtb_control/terminal_visualizer.hpp"

namespace wtb_control {
namespace {

bool finite3(const double x, const double y, const double z) {
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

bool validPoseArray(const geometry_msgs::PoseArray& message,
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

}  // namespace

class InspectionMissionFsmNode {
 public:
  InspectionMissionFsmNode() : nh_(), private_nh_("~") {
    loadParameters();
    status_dashboard_active_ =
        terminalVisualizationAvailable(status_dashboard_requested_);
    if (!ros::Time::isValid()) {
      if (!status_dashboard_active_) {
        ROS_INFO("[MISSION_FSM_CPP] waiting for valid simulation time");
      }
      ros::Time::waitForValid();
    }
    initializeRosInterfaces();

    mission_fsm_.reset(inspection_blade_count_, ros::Time::now());
    publishStateLocked(mission_fsm_.snapshot());
    timer_ = nh_.createTimer(ros::Duration(1.0 / rate_hz_),
                             &InspectionMissionFsmNode::timerCallback, this);
    if (!status_dashboard_active_) {
      ROS_INFO(
          "[MISSION_FSM_CPP] hierarchical FSM started; no motion publisher");
    }
  }

 private:
  void loadParameters() {
    private_nh_.param("rate", rate_hz_, 20.0);
    private_nh_.param("stale_timeout", stale_timeout_, 1.0);
    private_nh_.param("reference_epoch_grace", reference_epoch_grace_, 0.5);
    private_nh_.param("stage_completion_max_age", stage_completion_max_age_,
                      2.0);
    private_nh_.param("status_dashboard", status_dashboard_requested_, true);
    private_nh_.param("startup_requires_odom", startup_requires_odom_, true);
    private_nh_.param("inspection_blade_count", inspection_blade_count_, 3);
    rate_hz_ = std::max(1.0, rate_hz_);
    stale_timeout_ = std::max(0.05, stale_timeout_);
    reference_epoch_grace_ = std::max(0.0, reference_epoch_grace_);
    stage_completion_max_age_ = std::max(0.1, stage_completion_max_age_);
    inspection_blade_count_ =
        std::max(1, std::min(3, inspection_blade_count_));

    private_nh_.param<std::string>("stop_topic", stop_topic_,
                                   "/wtb/climb/stop");
    private_nh_.param<std::string>("fsm_state_topic", state_topic_,
                                   "/wtb/climb/fsm_state");
    private_nh_.param<std::string>("fsm_epoch_topic", epoch_topic_,
                                   "/wtb/climb/fsm_epoch");
    private_nh_.param<std::string>(
        "current_blade_topic", current_blade_topic_,
        "/wtb/blade_inspection/current_blade_id");
    private_nh_.param<std::string>(
        "stage_complete_topic", stage_complete_topic_,
        "/wtb/blade_inspection/stage_complete");
    private_nh_.param<std::string>("fault_topic", fault_topic_,
                                   "/wtb/blade_inspection/fault");
    private_nh_.param<std::string>(
        "target_identity_topic", target_identity_topic_,
        "/wtb/blade_inspection/target_identity");
    private_nh_.param<std::string>(
        "target_reached_topic", target_reached_topic_,
        "/wtb/blade_inspection/target_reached_id");
    private_nh_.param<std::string>(
        "reference_epoch_topic", reference_epoch_topic_,
        "/wtb/control/reference_epoch");
    private_nh_.param<std::string>("odom_topic", odom_topic_, "/wtb/odom");
    private_nh_.param<std::string>(
        "inspection_cloud_topic", inspection_cloud_topic_,
        "/wtb/cloud_without_tower");

    private_nh_.param<std::string>("mission_state_topic", mission_state_topic_,
                                   "/wtb/mission/state");
    private_nh_.param<std::string>("hub_state_topic", hub_state_topic_,
                                   "/wtb/mission/hub_state");
    private_nh_.param<std::string>("blade_state_topic", blade_state_topic_,
                                   "/wtb/mission/blade_state");
    private_nh_.param<std::string>("blade_segment_topic", blade_segment_topic_,
                                   "/wtb/mission/blade_segment");
    private_nh_.param<std::string>("fault_reason_topic", fault_reason_topic_,
                                   "/wtb/mission/fault_reason");
    private_nh_.param<std::string>("mission_status_topic", mission_status_topic_,
                                   "/wtb/mission/status");
  }

  void initializeRosInterfaces() {
    state_pub_ = nh_.advertise<std_msgs::String>(state_topic_, 1, true);
    epoch_pub_ = nh_.advertise<std_msgs::Header>(epoch_topic_, 1, true);
    current_blade_pub_ =
        nh_.advertise<std_msgs::Int32>(current_blade_topic_, 1, true);
    mission_state_pub_ =
        nh_.advertise<std_msgs::String>(mission_state_topic_, 1, true);
    hub_state_pub_ =
        nh_.advertise<std_msgs::String>(hub_state_topic_, 1, true);
    blade_state_pub_ =
        nh_.advertise<std_msgs::String>(blade_state_topic_, 1, true);
    blade_segment_pub_ =
        nh_.advertise<std_msgs::String>(blade_segment_topic_, 1, true);
    fault_reason_pub_ =
        nh_.advertise<std_msgs::String>(fault_reason_topic_, 1, true);
    mission_status_pub_ =
        nh_.advertise<wtb_interfaces::MissionStatus>(mission_status_topic_, 1,
                                                     true);

    stop_sub_ = nh_.subscribe(stop_topic_, 1,
                              &InspectionMissionFsmNode::stopCallback, this);
    stage_complete_sub_ = nh_.subscribe(
        stage_complete_topic_, 10,
        &InspectionMissionFsmNode::stageCompleteCallback, this);
    fault_sub_ = nh_.subscribe(fault_topic_, 10,
                               &InspectionMissionFsmNode::faultCallback, this);
    target_identity_sub_ = nh_.subscribe(
        target_identity_topic_, 1,
        &InspectionMissionFsmNode::targetIdentityCallback, this);
    target_reached_sub_ = nh_.subscribe(
        target_reached_topic_, 10,
        &InspectionMissionFsmNode::targetReachedCallback, this);
    reference_epoch_sub_ = nh_.subscribe(
        reference_epoch_topic_, 1,
        &InspectionMissionFsmNode::referenceEpochCallback, this);
    odom_sub_ = nh_.subscribe(odom_topic_, 1,
                              &InspectionMissionFsmNode::odomCallback, this);
    inspection_cloud_sub_ = nh_.subscribe(
        inspection_cloud_topic_, 1,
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
    std::lock_guard<std::mutex> lock(mutex_);
    if (message->seq == 0 || message->stamp.isZero()) {
      have_current_target_identity_ = false;
      have_reached_target_identity_ = false;
      return;
    }
    current_target_identity_ = *message;
    current_target_identity_.frame_id = normalizedFrame(message->frame_id);
    have_current_target_identity_ =
        !current_target_identity_.frame_id.empty();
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
    have_reference_epoch_ = message->seq > 0 && !message->stamp.isZero() &&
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

  void inspectionCloudCallback(
      const sensor_msgs::PointCloud2::ConstPtr& message) {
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

  void restAngleCallback(
      const std_msgs::Float32MultiArray::ConstPtr& message) {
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

  void normalCallback(
      const geometry_msgs::Vector3Stamped::ConstPtr& message) {
    const auto& vector = message->vector;
    const double norm = std::sqrt(vector.x * vector.x + vector.y * vector.y +
                                  vector.z * vector.z);
    const bool valid = !normalizedFrame(message->header.frame_id).empty() &&
                       finite3(vector.x, vector.y, vector.z) && norm > 1.0e-6;
    std::lock_guard<std::mutex> lock(mutex_);
    normal_ready_ = valid;
  }

  void directionsCallback(
      const geometry_msgs::PoseArray::ConstPtr& message) {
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

  bool ageFresh(const ros::Time& now, const ros::Time& received) const {
    if (received.isZero()) {
      return false;
    }
    const double age = (now - received).toSec();
    return age >= -0.1 && age <= stale_timeout_;
  }

  bool startupReadyLocked(const ros::Time& now) const {
    return !startup_requires_odom_ ||
           (have_odom_ && ageFresh(now, odom_received_));
  }

  bool inspectionInputsReadyLocked(const ros::Time& now) const {
    if (!have_odom_ || !have_inspection_cloud_ ||
        !ageFresh(now, odom_received_) ||
        !ageFresh(now, inspection_cloud_received_)) {
      return false;
    }
    const std::string odom_frame = normalizedFrame(odom_.header.frame_id);
    const std::string cloud_frame =
        normalizedFrame(inspection_cloud_header_.frame_id);
    return alignment_complete_ && geometry_converged_ && rest_angles_ready_ &&
           blade_id_ready_ && hub_ready_ && normal_ready_ &&
           directions_ready_ && bri_ready_ && px4_ready_ &&
           !odom_frame.empty() && odom_frame == cloud_frame;
  }

  bool referenceEpochValidLocked(const ros::Time& now,
                                 const MissionSnapshot& state) const {
    if (!have_reference_epoch_ ||
        reference_epoch_.seq != state.compatibility_epoch ||
        reference_epoch_.frame_id != state.compatibility_state) {
      return false;
    }
    const double age = (now - reference_epoch_.stamp).toSec();
    return age >= -0.1 && age <= stale_timeout_;
  }

  MissionContext contextLocked(const ros::Time& now) const {
    const MissionSnapshot state = mission_fsm_.snapshot();
    const bool reached_current_target =
        have_current_target_identity_ && have_reached_target_identity_ &&
        sameIdentity(current_target_identity_, reached_target_identity_);

    MissionContext context;
    context.now = now;
    context.system_initialized = true;
    context.startup_ready = startupReadyLocked(now);
    context.tower_stop_confirmed = stop_latched_;
    context.hub_reference_valid = referenceEpochValidLocked(now, state);
    context.hub_reference_epoch_settled =
        (now - state.compatibility_entered).toSec() >=
        reference_epoch_grace_;
    context.hub_alignment_complete = alignment_complete_;
    context.hub_has_current_target = have_current_target_identity_;
    context.hub_reached_current_target = reached_current_target;
    context.blade_inputs_ready = inspectionInputsReadyLocked(now);
    context.have_stage_completion = have_stage_complete_;
    context.completion_blade_id = pending_stage_complete_.seq;
    context.completion_state = pending_stage_complete_.frame_id;
    context.completion_stamp = pending_stage_complete_.stamp;
    context.completion_max_age = stage_completion_max_age_;
    context.pending_fault = pending_fault_;
    return context;
  }

  void publishText(const ros::Publisher& publisher,
                   const std::string& text) const {
    std_msgs::String message;
    message.data = text;
    publisher.publish(message);
  }

  void publishStateLocked(const MissionSnapshot& state) {
    const wtb_interfaces::MissionStatus status =
        makeMissionStatus(state, ros::Time::now());
    mission_status_pub_.publish(status);

    publishText(state_pub_, state.compatibility_state);

    std_msgs::Header epoch_message;
    epoch_message.seq = state.compatibility_epoch;
    epoch_message.stamp = state.compatibility_entered;
    epoch_message.frame_id = state.compatibility_state;
    epoch_pub_.publish(epoch_message);

    std_msgs::Int32 blade_message;
    blade_message.data = state.current_blade_id;
    current_blade_pub_.publish(blade_message);

    publishText(mission_state_pub_, toString(state.mission_state));
    publishText(hub_state_pub_, toString(state.hub_state));
    publishText(blade_state_pub_, toString(state.blade_state));
    publishText(blade_segment_pub_, toString(state.blade_segment));
    std::string fault = toString(state.fault_reason);
    if (!state.fault_detail.empty()) {
      fault += ": " + state.fault_detail;
    }
    publishText(fault_reason_pub_, fault);
  }

  void timerCallback(const ros::TimerEvent&) {
    std::lock_guard<std::mutex> lock(mutex_);
    const ros::Time now = ros::Time::now();
    const MissionSnapshot before = mission_fsm_.snapshot();
    const MissionUpdateResult result = mission_fsm_.update(contextLocked(now));
    const MissionSnapshot after = mission_fsm_.snapshot();

    if (result.consume_fault) {
      pending_fault_.clear();
    }
    if (result.consume_stage_completion || result.compatibility_changed) {
      have_stage_complete_ = false;
    }
    if (result.consume_stage_completion &&
        !result.stage_completion_accepted) {
      ROS_WARN_STREAM("[MISSION_FSM_CPP] ignored mismatched completion: "
                      << result.event_detail);
    }

    if (!result.hierarchy_changed) {
      return;
    }
    publishStateLocked(after);
    if (!status_dashboard_active_) {
      if (result.compatibility_changed) {
        ROS_WARN_STREAM("[MISSION_FSM_CPP] " << before.compatibility_state
                        << " -> " << after.compatibility_state << " ("
                        << result.reason << ")");
      }
      ROS_INFO_STREAM("[MISSION_FSM_CPP] mission="
                      << toString(after.mission_state)
                      << " hub=" << toString(after.hub_state)
                      << " blade=" << toString(after.blade_state)
                      << " segment=" << toString(after.blade_segment)
                      << " blade_id=" << after.current_blade_id);
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  std::mutex mutex_;
  MissionFsm mission_fsm_;

  double rate_hz_{20.0};
  double stale_timeout_{1.0};
  double reference_epoch_grace_{0.5};
  double stage_completion_max_age_{2.0};
  bool status_dashboard_requested_{true};
  bool status_dashboard_active_{false};
  bool startup_requires_odom_{true};
  int inspection_blade_count_{3};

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

  std::string stop_topic_;
  std::string state_topic_;
  std::string epoch_topic_;
  std::string current_blade_topic_;
  std::string stage_complete_topic_;
  std::string fault_topic_;
  std::string target_identity_topic_;
  std::string target_reached_topic_;
  std::string reference_epoch_topic_;
  std::string odom_topic_;
  std::string inspection_cloud_topic_;
  std::string mission_state_topic_;
  std::string hub_state_topic_;
  std::string blade_state_topic_;
  std::string blade_segment_topic_;
  std::string fault_reason_topic_;
  std::string mission_status_topic_;

  ros::Publisher state_pub_;
  ros::Publisher epoch_pub_;
  ros::Publisher current_blade_pub_;
  ros::Publisher mission_state_pub_;
  ros::Publisher hub_state_pub_;
  ros::Publisher blade_state_pub_;
  ros::Publisher blade_segment_pub_;
  ros::Publisher fault_reason_pub_;
  ros::Publisher mission_status_pub_;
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

}  // namespace wtb_control

int main(int argc, char** argv) {
  ros::init(argc, argv, "inspection_mission_fsm_node");
  wtb_control::InspectionMissionFsmNode node;
  ros::spin();
  return 0;
}
