#include "wtb_control/control_health.hpp"

namespace wtb_control {

wtb_interfaces::ControlHealth makeControlHealth(
    const ros::Time& stamp, const bool ready, const bool have_mavros_state,
    const mavros_msgs::State& mavros_state) {
  wtb_interfaces::ControlHealth health;
  health.header.stamp = stamp;
  health.ready = ready;
  health.mavros_connected = have_mavros_state && mavros_state.connected;
  health.offboard = have_mavros_state && mavros_state.mode == "OFFBOARD";
  return health;
}

}  // namespace wtb_control
