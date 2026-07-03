#!/usr/bin/env python3

import argparse
import sys
import time
from collections import deque

import rosgraph
import rospy
from geometry_msgs.msg import PoseStamped, Twist
from mavros_msgs.msg import ExtendedState, PositionTarget, State
from nav_msgs.msg import Odometry
from std_msgs.msg import String


LANDED_STATE_NAMES = {
    ExtendedState.LANDED_STATE_UNDEFINED: "UNDEFINED",
    ExtendedState.LANDED_STATE_ON_GROUND: "ON_GROUND",
    ExtendedState.LANDED_STATE_IN_AIR: "IN_AIR",
    ExtendedState.LANDED_STATE_TAKEOFF: "TAKEOFF",
    ExtendedState.LANDED_STATE_LANDING: "LANDING",
}


class Watch:
    def __init__(self):
        self.msg = None
        self.count = 0
        self.times = deque(maxlen=300)
        self.first_z = None
        self.last_z = None

    def update(self, msg, z=None):
        self.msg = msg
        self.count += 1
        self.times.append(time.time())
        if z is not None:
            if self.first_z is None:
                self.first_z = z
            self.last_z = z

    def hz(self):
        if len(self.times) < 2:
            return 0.0
        elapsed = self.times[-1] - self.times[0]
        if elapsed <= 0.0:
            return 0.0
        return (len(self.times) - 1) / elapsed

    def age(self):
        if not self.times:
            return None
        return time.time() - self.times[-1]


def normalize_ns(ns):
    ns = ns.strip()
    if not ns:
        ns = "iris_0"
    ns = ns.strip("/")
    return "/" + ns


def topic_counts(master, topic):
    pubs = []
    subs = []
    try:
        publishers, subscribers, _services = master.getSystemState()
    except Exception:
        return pubs, subs

    for name, nodes in publishers:
        if name == topic:
            pubs = nodes
            break
    for name, nodes in subscribers:
        if name == topic:
            subs = nodes
            break
    return pubs, subs


def topic_type(master, topic):
    try:
        for name, msg_type in master.getTopicTypes():
            if name == topic:
                return msg_type
    except Exception:
        pass
    return "unknown"


def status_line(ok, label, detail):
    marker = "OK" if ok else "FAIL"
    print("[{}] {:<24} {}".format(marker, label, detail))


def main():
    parser = argparse.ArgumentParser(
        description="Diagnose PX4/MAVROS takeoff state for the WTBInspector SITL flow."
    )
    parser.add_argument("--ns", default="iris_0", help="MAVROS namespace, default: iris_0")
    parser.add_argument("--vehicle-type", default="iris", help="XTDrone vehicle type")
    parser.add_argument("--vehicle-id", default="0", help="XTDrone vehicle id")
    parser.add_argument("--sample", type=float, default=5.0, help="Seconds to sample topics")
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])

    ns = normalize_ns(args.ns)
    master = rosgraph.Master("/takeoff_state_diagnose")
    try:
        master.getPid()
    except Exception as exc:
        print("Cannot reach ROS master: {}".format(exc))
        print("Start the simulation first, or check ROS_MASTER_URI.")
        return 2

    rospy.init_node("takeoff_state_diagnose", anonymous=True)

    topics = {
        "state": ns + "/mavros/state",
        "extended": ns + "/mavros/extended_state",
        "local_pose": ns + "/mavros/local_position/pose",
        "vision_odom": ns + "/mavros/vision_odom/odom",
        "raw_setpoint": ns + "/mavros/setpoint_raw/local",
        "position_setpoint": ns + "/mavros/setpoint_position/local",
        "xtdrone_cmd": "/xtdrone/{}_{}" .format(args.vehicle_type, args.vehicle_id) + "/cmd",
        "xtdrone_vel": "/xtdrone/{}_{}" .format(args.vehicle_type, args.vehicle_id) + "/cmd_vel_flu",
    }

    state = Watch()
    extended = Watch()
    local_pose = Watch()
    vision_odom = Watch()
    raw_setpoint = Watch()
    pos_setpoint = Watch()
    xt_cmd = Watch()
    xt_vel = Watch()

    rospy.Subscriber(topics["state"], State, state.update, queue_size=10)
    rospy.Subscriber(topics["extended"], ExtendedState, extended.update, queue_size=10)
    rospy.Subscriber(
        topics["local_pose"],
        PoseStamped,
        lambda msg: local_pose.update(msg, msg.pose.position.z),
        queue_size=10,
    )
    rospy.Subscriber(
        topics["vision_odom"],
        Odometry,
        lambda msg: vision_odom.update(msg, msg.pose.pose.position.z),
        queue_size=10,
    )
    rospy.Subscriber(topics["raw_setpoint"], PositionTarget, raw_setpoint.update, queue_size=50)
    rospy.Subscriber(topics["position_setpoint"], PoseStamped, pos_setpoint.update, queue_size=50)
    rospy.Subscriber(topics["xtdrone_cmd"], String, xt_cmd.update, queue_size=20)
    rospy.Subscriber(topics["xtdrone_vel"], Twist, xt_vel.update, queue_size=50)

    print("Sampling takeoff topics for {:.1f}s under namespace {} ...".format(args.sample, ns))
    deadline = time.time() + max(1.0, args.sample)
    rate = rospy.Rate(20)
    while not rospy.is_shutdown() and time.time() < deadline:
        rate.sleep()

    print("\n=== Topic Wiring ===")
    for label, topic in topics.items():
        pubs, subs = topic_counts(master, topic)
        print(
            "{:<18} {:<42} type={} pubs={} subs={}".format(
                label, topic, topic_type(master, topic), len(pubs), len(subs)
            )
        )

    print("\n=== Flight State ===")
    status_line(state.msg is not None, "MAVROS state", "topic={}".format(topics["state"]))
    if state.msg is not None:
        status_line(state.msg.connected, "FCU connected", str(state.msg.connected))
        status_line(state.msg.armed, "armed", str(state.msg.armed))
        status_line(state.msg.mode == "OFFBOARD", "mode", state.msg.mode or "<empty>")

    if extended.msg is not None:
        landed = LANDED_STATE_NAMES.get(extended.msg.landed_state, str(extended.msg.landed_state))
        status_line(extended.msg.landed_state != ExtendedState.LANDED_STATE_ON_GROUND, "landed_state", landed)
    else:
        status_line(False, "extended_state", "no message")

    if local_pose.msg is not None:
        dz = (local_pose.last_z - local_pose.first_z) if local_pose.first_z is not None else 0.0
        status_line(True, "local pose z", "{:.3f} m  delta={:+.3f} m".format(local_pose.last_z, dz))
    else:
        status_line(False, "local pose", "no message")

    if vision_odom.msg is not None:
        dz = (vision_odom.last_z - vision_odom.first_z) if vision_odom.first_z is not None else 0.0
        status_line(True, "vision odom z", "{:.3f} m  delta={:+.3f} m".format(vision_odom.last_z, dz))
    else:
        status_line(False, "vision odom", "no message")

    raw_hz = raw_setpoint.hz()
    pos_hz = pos_setpoint.hz()
    active_setpoint_hz = max(raw_hz, pos_hz)
    xt_cmd_pubs, _xt_cmd_subs = topic_counts(master, topics["xtdrone_cmd"])
    xt_vel_pubs, _xt_vel_subs = topic_counts(master, topics["xtdrone_vel"])
    status_line(active_setpoint_hz >= 2.0, "setpoint stream", "raw={:.1f} Hz  pos={:.1f} Hz".format(raw_hz, pos_hz))
    status_line(xt_cmd.count > 0, "XTDrone cmd seen", "{} messages".format(xt_cmd.count))
    status_line(xt_vel.hz() >= 2.0, "XTDrone vel stream", "{:.1f} Hz".format(xt_vel.hz()))

    print("\n=== Reading ===")
    if state.msg is None:
        print("MAVROS is not publishing state. Start the Gazebo/PX4/MAVROS launch first.")
    elif not state.msg.connected:
        print("MAVROS is up but not connected to PX4. Check PX4 SITL and fcu_url ports.")
    elif active_setpoint_hz < 2.0:
        print("PX4 will usually reject or leave OFFBOARD without a continuous setpoint stream above 2 Hz.")
        print("Start the XTDrone communication bridge, or use scripts/direct_mavros_takeoff.py for a direct MAVROS test.")
    elif raw_hz >= 2.0 and (not xt_vel_pubs or xt_vel.hz() < 2.0):
        print("The XTDrone keyboard velocity input is not alive, but the communication bridge is still")
        print("re-publishing its last raw setpoint. Restart keyboard control or use scripts/direct_mavros_takeoff.py.")
    elif not xt_cmd_pubs:
        print("No XTDrone command publisher is active. ARM/OFFBOARD commands from the keyboard cannot arrive.")
    elif not state.msg.armed:
        print("Setpoints are flowing, but PX4 is not armed. The rotors may only idle/turn slowly.")
    elif state.msg.mode != "OFFBOARD":
        print("PX4 is armed but not in OFFBOARD. It can spin props without accepting climb commands.")
    elif local_pose.msg is not None and abs((local_pose.last_z or 0.0) - (local_pose.first_z or 0.0)) < 0.05:
        print("PX4 looks ready, but height did not change during the sample. Then inspect Gazebo model/motor output.")
    else:
        print("State chain looks healthy during this sample.")

    return 0


if __name__ == "__main__":
    sys.exit(main())
