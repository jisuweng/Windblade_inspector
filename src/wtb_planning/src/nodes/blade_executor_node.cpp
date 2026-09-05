#include <algorithm>
#include <memory>
#include <string>

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Header.h>
#include <wtb_interfaces/MissionStatus.h>
#include <wtb_interfaces/InspectionPathArray.h>
#include "wtb_planning/blade_executor_ros.hpp"

namespace wtb_planning {
class BladeExecutorNode {
 public:
  BladeExecutorNode()
      : nh_(), pnh_("~"), executor_(loadBladeExecutorConfig(pnh_)) {
    pnh_.param("publish_rate", rate_, 20.0);
    pnh_.param("inspection_speed", inspection_speed_, 2.0);
    pnh_.param("transition_speed", transition_speed_, 2.0);
    mission_sub_ = nh_.subscribe("/wtb/mission/status", 1, &BladeExecutorNode::mission, this);
    path_sub_ = nh_.subscribe("/blade_inspection/paths", 1, &BladeExecutorNode::path, this);
    odom_sub_ = nh_.subscribe("/wtb/odom", 1, &BladeExecutorNode::odom, this);
    active_pub_ = nh_.advertise<wtb_interfaces::InspectionPoint>("/blade_inspection/active_point", 1);
    pair_pub_ = nh_.advertise<wtb_interfaces::ActivePointPair>("/wtb/blade_inspection/active_point_pair", 1);
    executed_pub_ = nh_.advertise<wtb_interfaces::InspectionPoint>("/blade_inspection/executed_point", 1);
    complete_pub_ = nh_.advertise<std_msgs::Header>("/wtb/blade_inspection/stage_complete", 1);
    speed_pub_ = nh_.advertise<std_msgs::Float32>("/blade_inspection/active_speed", 1);
    timer_ = nh_.createTimer(ros::Duration(1.0 / std::max(1.0, rate_)), &BladeExecutorNode::tick, this);
  }
 private:
  void mission(const wtb_interfaces::MissionStatus::ConstPtr& m) { MissionAuthorityConversion c; std::string e; if (!toExecutionAuthority(*m, &c, &e)) { ROS_WARN_THROTTLE(2.0, "blade executor: %s", e.c_str()); return; } const AuthorityUpdateResult r = executor_.updateAuthority(c.authority); compatibility_state_ = c.compatibility_state; requested_path_ = c.authority.requested_path_id; have_authority_ = true; if (r == AuthorityUpdateResult::ACCEPTED_RESET) have_path_ = false; }
  void path(const wtb_interfaces::InspectionPathArray::ConstPtr& m) {
    if (!have_authority_) return;
    InspectionPathSnapshot s;
    std::string e;
    if (!toInspectionPathSnapshot(*m, requested_path_, &s, &e)) {
      ROS_WARN_THROTTLE(1.0, "[BLADE_EXECUTOR] path adapter rejected: %s",
                        e.c_str());
      return;
    }
    const PathUpdateResult result = executor_.setPath(s);
    if (result.accepted) {
      path_ = s;
      have_path_ = true;
      ROS_INFO_THROTTLE(1.0,
                        "[BLADE_EXECUTOR] path accepted id=%s finalized=%s points=%zu first=%d last=%d",
                        s.path_id.c_str(), s.finalized ? "true" : "false",
                        s.points.size(), s.points.empty() ? -1 : s.points.front().point_index,
                        s.points.empty() ? -1 : s.points.back().point_index);
    } else {
      ROS_WARN_THROTTLE(1.0,
                        "[BLADE_EXECUTOR] path rejected id=%s finalized=%s points=%zu reason=%s",
                        s.path_id.c_str(), s.finalized ? "true" : "false",
                        s.points.size(), result.reason.c_str());
    }
  }
  void odom(const nav_msgs::Odometry::ConstPtr& m) { VehicleStateSnapshot s; std::string e; if (toVehicleStateSnapshot(*m, &s, &e)) executor_.updateVehicle(s); }
  void tick(const ros::TimerEvent&) {
    ExecutionOutput o = executor_.step(ros::Time::now().toSec());
    const ros::Time now = ros::Time::now();
    if (o.state != last_state_) {
      ROS_INFO("[BLADE_EXECUTOR] state=%d path=%s completed=%d active=%s bridge=%s",
               static_cast<int>(o.state), path_.path_id.c_str(),
               path_.path_id.empty() ? -1 : executor_.completedIndex(path_.path_id),
               executor_.hasActiveLogicalPoint() ? "true" : "false",
               executor_.hasActiveBridge() ? "true" : "false");
      last_state_ = o.state;
    }
    if (o.has_active_feedback) {
      active_pub_.publish(toActivePointMessage(o.active_feedback, path_.frame, now));
      speed_pub_.publish(toActiveSpeedMessage(o.active_feedback, inspection_speed_, transition_speed_));
    }
    if (o.has_active_target) pair_pub_.publish(toActivePointPairMessage(o.active_target, path_.frame, now));
    if (o.has_executed_feedback && have_path_) {
      wtb_interfaces::InspectionPoint m;
      std::string e;
      if (toExecutedPointMessage(o.executed_feedback, path_, now, &m, &e)) {
        ROS_INFO("[BLADE_EXECUTOR] executed path=%s index=%d",
                 m.path_id.c_str(), static_cast<int>(m.point_index));
        executed_pub_.publish(m);
      }
    }
    if (o.has_segment_complete) {
      ROS_INFO("[BLADE_EXECUTOR] segment complete path=%s", path_.path_id.c_str());
      complete_pub_.publish(toStageCompleteMessage(o.segment_complete, compatibility_state_, now));
    }
  }
  ros::NodeHandle nh_, pnh_; ros::Subscriber mission_sub_, path_sub_, odom_sub_; ros::Publisher active_pub_, pair_pub_, executed_pub_, complete_pub_, speed_pub_; ros::Timer timer_; BladeExecutor executor_; InspectionPathSnapshot path_; bool have_path_=false; bool have_authority_=false; std::string requested_path_, compatibility_state_; ExecutionState last_state_=ExecutionState::HOLD; double rate_=20.0, inspection_speed_=2.0, transition_speed_=2.0;
};
}
int main(int argc,char**argv){ros::init(argc,argv,"blade_executor_node");wtb_planning::BladeExecutorNode n;ros::spin();return 0;}
