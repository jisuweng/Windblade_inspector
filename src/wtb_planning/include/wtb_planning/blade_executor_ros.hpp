#pragma once

#include <string>

#include <fans_move/InspectionPathArray.h>
#include <fans_move/InspectionPoint.h>
#include <nav_msgs/Odometry.h>
#include <ros/time.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Header.h>
#include <wtb_interfaces/ActivePointPair.h>
#include <wtb_interfaces/MissionStatus.h>

#include "wtb_planning/blade_executor.hpp"

namespace wtb_planning {

struct MissionAuthorityConversion {
  ExecutionAuthority authority;
  std::string compatibility_state;
};

bool toExecutionAuthority(
    const wtb_interfaces::MissionStatus& message,
    MissionAuthorityConversion* conversion, std::string* error);

bool toInspectionPathSnapshot(
    const fans_move::InspectionPathArray& message,
    const std::string& requested_path_id,
    InspectionPathSnapshot* snapshot, std::string* error);

bool toVehicleStateSnapshot(const nav_msgs::Odometry& message,
                            VehicleStateSnapshot* snapshot,
                            std::string* error);

fans_move::InspectionPoint toActivePointMessage(
    const ActivePointFeedback& feedback, const std::string& frame,
    const ros::Time& event_time);

wtb_interfaces::ActivePointPair toActivePointPairMessage(
    const ActiveTarget& target, const std::string& frame,
    const ros::Time& event_time);

bool toExecutedPointMessage(const ExecutedPointFeedback& feedback,
                            const InspectionPathSnapshot& path,
                            const ros::Time& event_time,
                            fans_move::InspectionPoint* message,
                            std::string* error);

std_msgs::Header toStageCompleteMessage(
    const SegmentComplete& completion,
    const std::string& compatibility_state,
    const ros::Time& event_time);

std_msgs::Float32 toActiveSpeedMessage(
    const ActivePointFeedback& feedback, double inspection_speed,
    double transition_speed);

}  // namespace wtb_planning
