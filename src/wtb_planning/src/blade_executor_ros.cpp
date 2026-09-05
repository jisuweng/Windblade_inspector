#include "wtb_planning/blade_executor_ros.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <geometry_msgs/Point.h>

namespace wtb_planning {
namespace {
using MissionStatus = wtb_interfaces::MissionStatus;
void error(const std::string& value, std::string* out) { if (out) *out = value; }
bool finite(const geometry_msgs::Point& p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }
Eigen::Vector3d eigen(const geometry_msgs::Point& p) { return Eigen::Vector3d(p.x,p.y,p.z); }
geometry_msgs::Point point(const Eigen::Vector3d& p) { geometry_msgs::Point r; r.x=p.x(); r.y=p.y(); r.z=p.z(); return r; }
bool comp(uint8_t v, std::string* s) {
  static const char* names[] = {"", "INIT", "WAIT_READY", "TOWER_CLIMB", "HUB_ESTIMATION_HOLD", "HUB_ALIGNMENT", "HUB_DISTANCE_HOLD", "BLADE_WAIT_READY", "BLADE_BBOX_BUILD", "BLADE_APPROACH", "BLADE_YELLOW", "BLADE_YELLOW_TO_RED", "BLADE_RED", "BLADE_RED_TO_PURPLE", "BLADE_PURPLE", "BLADE_PURPLE_TO_BLUE", "BLADE_BLUE", "BLADE_RETURN", "INSPECTION_FINISHED", "INSPECTION_ERROR"};
  if (v < 1 || v > 19) return false; *s = names[v]; return true;
}
bool mission(uint8_t v, std::string* s) { static const char* n[]={"","INIT","WAIT_READY","TOWER_CLIMB","HUB_PROCESS","BLADE_INSPECTION","FINISHED","ERROR"}; if(v<1||v>7)return false;*s=n[v];return true; }
bool blade(uint8_t v, std::string* s) { static const char* n[]={"","INACTIVE","WAIT_READY","BUILD_BBOX","EXECUTE_PATH","RETURN","COMPLETE","FAILED"}; if(v<1||v>7)return false;*s=n[v];return true; }
bool segment(uint8_t v, std::string* s) { static const char* n[]={"","NONE","APPROACH","YELLOW","YELLOW_TO_RED","RED","RED_TO_PURPLE","PURPLE","PURPLE_TO_BLUE","BLUE"}; if(v<1||v>9)return false;*s=n[v];return true; }
std::string requested(const MissionStatus& m) { if(m.mission_state!=MissionStatus::MISSION_BLADE_INSPECTION)return {}; if(m.blade_state==MissionStatus::BLADE_RETURN)return "return_to_hub_front"; if(m.blade_state!=MissionStatus::BLADE_EXECUTE_PATH)return {}; switch(m.blade_segment){case MissionStatus::BLADE_SEGMENT_APPROACH:return "approach_blade";case MissionStatus::BLADE_SEGMENT_YELLOW:return "yellow";case MissionStatus::BLADE_SEGMENT_YELLOW_TO_RED:return "transition_yellow_to_red";case MissionStatus::BLADE_SEGMENT_RED:return "red";case MissionStatus::BLADE_SEGMENT_RED_TO_PURPLE:return "transition_red_to_purple";case MissionStatus::BLADE_SEGMENT_PURPLE:return "purple";case MissionStatus::BLADE_SEGMENT_PURPLE_TO_BLUE:return "transition_purple_to_blue";case MissionStatus::BLADE_SEGMENT_BLUE:return "blue";default:return {}; } }
wtb_interfaces::InspectionPoint makePoint(const PointIdentity& id,const Eigen::Vector3d& f,const Eigen::Vector3d& o,const std::string& frame,const ros::Time& t){ wtb_interfaces::InspectionPoint m; m.header.frame_id=frame;m.header.stamp=t;m.path_id=id.path_id;m.face_id=id.face_id;m.point_index=static_cast<uint32_t>(id.point_index);m.progress_s=id.progress_s;m.flight_point=point(f);m.observation_point=point(o);m.control_point=m.observation_point;return m; }
}

BladeExecutorConfig loadBladeExecutorConfig(const ros::NodeHandle& node) {
  BladeExecutorConfig config;
  node.param("pass_through_radius", config.pass_through_radius,
             config.pass_through_radius);
  node.param("plane_cross_track_limit", config.plane_cross_track_limit,
             config.plane_cross_track_limit);
  node.param("position_tolerance", config.position_tolerance,
             config.position_tolerance);
  node.param("velocity_tolerance", config.velocity_tolerance,
             config.velocity_tolerance);
  node.param("yaw_tolerance", config.yaw_tolerance, config.yaw_tolerance);
  node.param("point_hold_time", config.point_hold_time,
             config.point_hold_time);
  node.param("continuous_pass_through", config.continuous_pass_through,
             config.continuous_pass_through);
  node.param("check_velocity", config.check_velocity,
             config.check_velocity);
  node.param("check_yaw", config.check_yaw, config.check_yaw);
  node.param("inspection_command_lookahead",
             config.inspection_command_lookahead,
             config.inspection_command_lookahead);
  node.param("transition_command_lookahead",
             config.transition_command_lookahead,
             config.transition_command_lookahead);
  node.param("max_target_jump", config.max_target_jump,
             config.max_target_jump);
  node.param("max_entry_reconnect_distance",
             config.max_entry_reconnect_distance,
             config.max_entry_reconnect_distance);
  node.param("bridge_step", config.bridge_step, config.bridge_step);
  return config;
}

bool toExecutionAuthority(const MissionStatus& m, MissionAuthorityConversion* c, std::string* e) {
  if(!c){error("null output",e);return false;} if(m.epoch==0||m.state_entered_at.isZero()||m.current_blade_id<1||m.current_blade_id>3){error("invalid authority identity",e);return false;}
  MissionAuthorityConversion r; if(!comp(m.compatibility_state,&r.compatibility_state)||!mission(m.mission_state,&r.authority.mission_state)||!blade(m.blade_state,&r.authority.blade_state)||!segment(m.blade_segment,&r.authority.blade_segment)||m.fault_reason>MissionStatus::FAULT_CONTROL_FAILED||m.fault_reason==MissionStatus::FAULT_UNKNOWN){error("unknown authority value",e);return false;}
  r.authority.epoch=m.epoch;r.authority.state_entered_at=m.state_entered_at.toSec();r.authority.current_blade_id=m.current_blade_id;r.authority.requested_path_id=requested(m);r.authority.valid=true;r.authority.fault=m.fault_reason!=MissionStatus::FAULT_NONE||m.mission_state==MissionStatus::MISSION_ERROR||m.blade_state==MissionStatus::BLADE_FAILED;*c=r;error({},e);return true;
}

bool toInspectionPathSnapshot(const wtb_interfaces::InspectionPathArray& a,const std::string& id,InspectionPathSnapshot* out,std::string* e){
  if(!out||id.empty()||a.header.frame_id.empty()||a.header.stamp.isZero()||a.execution_epoch==0U||a.blade_id<1||a.blade_id>3||a.path_version==0U||a.snapshot_seq==0U){error("invalid path snapshot header/output",e);return false;} const wtb_interfaces::InspectionPath* p=nullptr;for(const auto& x:a.paths)if(x.path_id==id){if(p){error("duplicate path",e);return false;}p=&x;} if(!p||p->header.frame_id!=a.header.frame_id||p->header.stamp.isZero()||p->face_id.empty()){error("requested path missing/invalid",e);return false;} InspectionPathSnapshot r;r.frame=a.header.frame_id;r.path_id=id;r.face_id=p->face_id;r.finalized=p->finalized;r.authority_epoch=a.execution_epoch;r.blade_id=a.blade_id;r.path_version=a.path_version;r.snapshot_seq=a.snapshot_seq;r.geometry_realigned=a.geometry_realigned;r.stamp=p->header.stamp.toSec();for(const auto& x:p->points){if(x.header.frame_id!=r.frame||x.path_id!=id||x.face_id!=r.face_id||x.point_index>static_cast<uint32_t>(std::numeric_limits<int32_t>::max())||!std::isfinite(x.progress_s)||!finite(x.flight_point)||!finite(x.observation_point)){error("invalid path point",e);return false;}ExecutionPathPoint q;q.frame=r.frame;q.path_id=id;q.face_id=r.face_id;q.point_index=static_cast<int32_t>(x.point_index);q.progress_s=x.progress_s;q.flight_point=eigen(x.flight_point);q.observation_point=eigen(x.observation_point);r.points.push_back(q);}*out=r;error({},e);return true; }

bool toVehicleStateSnapshot(const nav_msgs::Odometry& m,VehicleStateSnapshot* out,std::string* e){if(!out||m.header.frame_id.empty()||m.header.stamp.isZero()){error("invalid odometry",e);return false;}const auto&p=m.pose.pose.position;const auto&v=m.twist.twist.linear;const auto&q=m.pose.pose.orientation;if(!finite(p)||!std::isfinite(v.x)||!std::isfinite(v.y)||!std::isfinite(v.z)) {error("non-finite odometry",e);return false;}double n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;if(!std::isfinite(n)||n<1e-12){error("invalid orientation",e);return false;}VehicleStateSnapshot r;r.frame=m.header.frame_id;r.position=eigen(p);r.velocity=Eigen::Vector3d(v.x,v.y,v.z);r.yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));r.stamp=m.header.stamp.toSec();r.valid=true;*out=r;error({},e);return true;}
wtb_interfaces::InspectionPoint toActivePointMessage(const ActivePointFeedback& f,const std::string& frame,const ros::Time&t){return makePoint(f.logical,f.flight_point,f.observation_point,frame,t);}
wtb_interfaces::ActivePointPair toActivePointPairMessage(const ActiveTarget& t,const std::string& frame,const ros::Time& time){wtb_interfaces::ActivePointPair m;m.header.frame_id=frame;m.header.stamp=time;m.flight_point=point(t.command_flight_point);m.observation_point=point(t.command_observation_point);return m;}
bool toExecutedPointMessage(const ExecutedPointFeedback& f,const InspectionPathSnapshot& p,const ros::Time&t,wtb_interfaces::InspectionPoint*out,std::string*e){if(!out||t.isZero()){error("invalid executed output/time",e);return false;}for(const auto&x:p.points)if(x.point_index==f.logical.point_index&&x.path_id==f.logical.path_id&&x.face_id==f.logical.face_id){*out=makePoint(f.logical,x.flight_point,x.observation_point,p.frame,t);error({},e);return true;}error("executed point absent",e);return false;}
std_msgs::Header toStageCompleteMessage(const SegmentComplete& c,const std::string& state,const ros::Time&t){std_msgs::Header h;h.seq=static_cast<uint32_t>(c.blade_id);h.frame_id=state;h.stamp=t;return h;}
std_msgs::Float32 toActiveSpeedMessage(const ActivePointFeedback& f,double inspection,double transition){std_msgs::Float32 m;m.data=static_cast<float>(f.logical.face_id=="transition"?transition:inspection);return m;}
}
