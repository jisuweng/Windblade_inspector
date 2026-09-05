#pragma once

#include <string>

#include <nav_msgs/Odometry.h>
#include <ros/node_handle.h>
#include <ros/time.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Header.h>
#include <wtb_interfaces/ActivePointPair.h>
#include <wtb_interfaces/InspectionPathArray.h>
#include <wtb_interfaces/InspectionPoint.h>
#include <wtb_interfaces/MissionStatus.h>

#include "wtb_planning/blade_executor.hpp"

namespace wtb_planning {

struct MissionAuthorityConversion {
  ExecutionAuthority authority;
  std::string compatibility_state;
};

BladeExecutorConfig loadBladeExecutorConfig(const ros::NodeHandle& node);
bool toExecutionAuthority(const wtb_interfaces::MissionStatus&, MissionAuthorityConversion*, std::string*);
bool toInspectionPathSnapshot(const wtb_interfaces::InspectionPathArray&, const std::string&, InspectionPathSnapshot*, std::string*);
bool toVehicleStateSnapshot(const nav_msgs::Odometry&, VehicleStateSnapshot*, std::string*);
wtb_interfaces::InspectionPoint toActivePointMessage(const ActivePointFeedback&, const std::string&, const ros::Time&);
wtb_interfaces::ActivePointPair toActivePointPairMessage(const ActiveTarget&, const std::string&, const ros::Time&);
bool toExecutedPointMessage(const ExecutedPointFeedback&, const InspectionPathSnapshot&, const ros::Time&, wtb_interfaces::InspectionPoint*, std::string*);
std_msgs::Header toStageCompleteMessage(const SegmentComplete&, const std::string&, const ros::Time&);
std_msgs::Float32 toActiveSpeedMessage(const ActivePointFeedback&, double, double);

}  // namespace wtb_planning
