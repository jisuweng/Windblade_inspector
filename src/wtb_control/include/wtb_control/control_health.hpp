#pragma once

#include <mavros_msgs/State.h>
#include <ros/time.h>
#include <wtb_interfaces/ControlHealth.h>

namespace wtb_control {

wtb_interfaces::ControlHealth makeControlHealth(
    const ros::Time& stamp, bool ready, bool have_mavros_state,
    const mavros_msgs::State& mavros_state);

}  // namespace wtb_control
