#include "wtb_perception/blade/blade_geometry_ros.hpp"

#include <ros/time.h>

namespace wtb_perception {
namespace {

Eigen::Vector3d toEigen(const geometry_msgs::Point& value) {
  return Eigen::Vector3d(value.x, value.y, value.z);
}

Eigen::Vector3d toEigen(const geometry_msgs::Vector3& value) {
  return Eigen::Vector3d(value.x, value.y, value.z);
}

TimeStamp toTimeStamp(const ros::Time& value) {
  return TimeStamp{value.sec, value.nsec};
}

ros::Time toRosTime(const TimeStamp& value) {
  return ros::Time(value.sec, value.nsec);
}

void copyPoint(const Eigen::Vector3d& source, geometry_msgs::Point* target) {
  target->x = source.x();
  target->y = source.y();
  target->z = source.z();
}

void copyVector(const Eigen::Vector3d& source, geometry_msgs::Vector3* target) {
  target->x = source.x();
  target->y = source.y();
  target->z = source.z();
}

}  // namespace

BladeGeometry bladeBBoxToGeometry(const wtb_perception::BladeBBox& message) {
  BladeGeometry geometry;
  geometry.blade_id = message.blade_id;
  geometry.frame_id = message.header.frame_id;
  geometry.stamp = toTimeStamp(message.header.stamp);
  geometry.origin = toEigen(message.origin);
  geometry.u_span = toEigen(message.e_long);
  geometry.u_chord = toEigen(message.e_width);
  geometry.u_normal = toEigen(message.e_thickness);
  geometry.s_min = message.s_min;
  geometry.s_max = message.s_max;
  geometry.blade_width_min = message.blade_width_min;
  geometry.blade_width_max = message.blade_width_max;
  geometry.blade_thickness_min = message.blade_thickness_min;
  geometry.blade_thickness_max = message.blade_thickness_max;
  geometry.flight_width_min = message.flight_width_min;
  geometry.flight_width_max = message.flight_width_max;
  geometry.flight_thickness_min = message.flight_thickness_min;
  geometry.flight_thickness_max = message.flight_thickness_max;
  geometry.valid = message.valid;
  geometry.stable = message.stable;
  geometry.frozen = message.frozen;
  geometry.status = message.status;
  geometry.last_cloud_stamp = toTimeStamp(message.last_cloud_stamp);
  geometry.last_extension_stamp = toTimeStamp(message.last_extension_stamp);
  return geometry;
}

wtb_perception::BladeBBox geometryToBladeBBox(const BladeGeometry& geometry) {
  wtb_perception::BladeBBox message;
  message.header.frame_id = geometry.frame_id;
  message.header.stamp = toRosTime(geometry.stamp);
  message.blade_id = geometry.blade_id;
  copyPoint(geometry.origin, &message.origin);
  copyVector(geometry.u_span, &message.e_long);
  copyVector(geometry.u_chord, &message.e_width);
  copyVector(geometry.u_normal, &message.e_thickness);
  message.s_min = geometry.s_min;
  message.s_max = geometry.s_max;
  message.blade_width_min = geometry.blade_width_min;
  message.blade_width_max = geometry.blade_width_max;
  message.blade_thickness_min = geometry.blade_thickness_min;
  message.blade_thickness_max = geometry.blade_thickness_max;
  message.flight_width_min = geometry.flight_width_min;
  message.flight_width_max = geometry.flight_width_max;
  message.flight_thickness_min = geometry.flight_thickness_min;
  message.flight_thickness_max = geometry.flight_thickness_max;
  message.valid = geometry.valid;
  message.stable = geometry.stable;
  message.frozen = geometry.frozen;
  message.status = geometry.status;
  message.last_cloud_stamp = toRosTime(geometry.last_cloud_stamp);
  message.last_extension_stamp = toRosTime(geometry.last_extension_stamp);
  return message;
}

}  // namespace wtb_perception
