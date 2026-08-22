#!/usr/bin/env python3
"""Velocity backend for blade inspection; leaves the pose backend untouched."""

import math
import threading
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, Twist
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, String
from visualization_msgs.msg import Marker, MarkerArray

CONTROL_NAMESPACE = "standalone_control_points"
FLIGHT_NAMESPACE = "standalone_flight_points"
ACTIVE_STATES = frozenset((
    "BLADE_APPROACH", "BLADE_YELLOW", "BLADE_YELLOW_TO_RED",
    "BLADE_RED", "BLADE_RED_TO_PURPLE", "BLADE_PURPLE",
    "BLADE_PURPLE_TO_BLUE", "BLADE_BLUE", "BLADE_RETURN"))


def vec(point):
    return np.asarray((point.x, point.y, point.z), dtype=np.float64)


def finite(value):
    return value is not None and value.shape == (3,) and np.all(np.isfinite(value))


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


class BladeVelocityController:
    def __init__(self):
        self.lock = threading.RLock()
        self.points_topic = rospy.get_param("~points_topic", "/blade_inspection/active_point_pair")
        self.wtb_topic = rospy.get_param("~wtb_odom_topic", "/wtb/odom")
        self.pose_topic = rospy.get_param("~local_pose_topic", "/iris_0/mavros/local_position/pose")
        self.state_topic = rospy.get_param("~state_topic", "/iris_0/mavros/state")
        self.cmd_topic = rospy.get_param("~cmd_vel_topic", "/xtdrone/iris_0/cmd_vel_enu")
        self.fsm_topic = rospy.get_param("~fsm_state_topic", "/wtb/climb/fsm_state")
        self.fault_topic = rospy.get_param("~fault_topic", "/wtb/blade_inspection/fault")
        # Reuse the existing tower-FSM handshake; only the motion backend is
        # different, so the coordinator must not need a second ready topic.
        self.ready_topic = rospy.get_param("~ready_topic", "/wtb/blade_inspection/px4_ready")
        self.status_topic = rospy.get_param("~status_topic", "/blade_px4_controller/status")
        self.kp = max(0.05, float(rospy.get_param("~position_kp", 0.6)))
        self.max_speed = max(0.1, float(rospy.get_param("~max_speed", 0.8)))
        self.arrival_radius = max(0.05, float(rospy.get_param("~arrival_radius", 0.35)))
        self.arrival_hold = max(0.0, float(rospy.get_param("~arrival_hold", 0.8)))
        self.yaw_kp = max(0.05, float(rospy.get_param("~yaw_kp", 1.2)))
        self.max_yaw_rate = math.radians(max(
            1.0, float(rospy.get_param("~max_yaw_rate_deg_s", 25.0))))
        self.yaw_tolerance = math.radians(max(
            1.0, float(rospy.get_param("~yaw_tolerance_deg", 8.0))))
        self.target_timeout = max(0.5, float(rospy.get_param("~target_timeout", 3.0)))
        self.pose_timeout = max(0.2, float(rospy.get_param("~pose_timeout", 1.0)))
        self.local = None
        self.local_yaw = 0.0
        self.local_time = rospy.Time(0)
        self.wtb = None
        self.wtb_frame = ""
        self.wtb_time = rospy.Time(0)
        self.target = None
        self.control = None
        self.target_time = rospy.Time(0)
        self.fsm = ""
        self.state = None
        self.arrived_since = None
        self.pub = rospy.Publisher(self.cmd_topic, Twist, queue_size=1)
        self.ready_pub = rospy.Publisher(self.ready_topic, Bool, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher(self.status_topic, String, queue_size=1, latch=True)
        self.fault_pub = rospy.Publisher(self.fault_topic, String, queue_size=1)
        rospy.Subscriber(self.points_topic, MarkerArray, self.points_cb, queue_size=1)
        rospy.Subscriber(self.pose_topic, PoseStamped, self.pose_cb, queue_size=1)
        rospy.Subscriber(self.wtb_topic, Odometry, self.wtb_cb, queue_size=10)
        rospy.Subscriber(self.state_topic, State, self.state_cb, queue_size=1)
        rospy.Subscriber(self.fsm_topic, String, self.fsm_cb, queue_size=1)
        rospy.Timer(rospy.Duration(0.05), self.tick)
        rospy.on_shutdown(self.stop)
        self.ready_pub.publish(Bool(data=False))
        self.status_pub.publish(String(data="WAITING for vehicle inputs"))
        rospy.loginfo(
            "[PX4_BLADE_VEL] started points=%s cmd=%s status=%s",
            self.points_topic, self.cmd_topic, self.status_topic)

    def points_cb(self, message):
        flight = next((m for m in message.markers if m.ns == FLIGHT_NAMESPACE and m.points), None)
        control = next((m for m in message.markers if m.ns == CONTROL_NAMESPACE and m.points), None)
        if flight is None or control is None:
            return
        with self.lock:
            value = vec(flight.points[-1])
            if finite(value):
                self.target = value
                self.control = vec(control.points[-1])
                self.target_time = flight.header.stamp or rospy.Time.now()

    def pose_cb(self, message):
        with self.lock:
            self.local = vec(message.pose.position)
            self.local_yaw = yaw_from_quaternion(message.pose.orientation)
            self.local_time = rospy.Time.now()

    def wtb_cb(self, message):
        with self.lock:
            self.wtb = vec(message.pose.pose.position)
            self.wtb_frame = str(message.header.frame_id or "").lstrip("/")
            self.wtb_time = rospy.Time.now()

    def state_cb(self, message):
        with self.lock:
            self.state = message

    def fsm_cb(self, message):
        with self.lock:
            self.fsm = str(message.data or "")
            if self.fsm not in ACTIVE_STATES:
                self.stop_locked()
                self.target = None
                self.control = None
                self.arrived_since = None

    def stop_locked(self):
        self.pub.publish(Twist())

    def stop(self):
        with self.lock:
            self.stop_locked()

    def tick(self, _event):
        with self.lock:
            active = self.fsm in ACTIVE_STATES
            vehicle_ready = (
                self.state is not None and self.state.connected and
                finite(self.local) and finite(self.wtb) and
                self.wtb_frame == "map" and
                (rospy.Time.now() - self.local_time).to_sec() <= self.pose_timeout and
                (rospy.Time.now() - self.wtb_time).to_sec() <= self.pose_timeout)
            self.ready_pub.publish(Bool(data=bool(vehicle_ready)))
            if not active:
                return
            target_ready = (
                vehicle_ready and self.target is not None and
                (rospy.Time.now() - self.target_time).to_sec() <= self.target_timeout)
            if not target_ready:
                self.stop_locked()
                self.status_pub.publish(String(data="SAFE_STOP waiting input"))
                rospy.logwarn_throttle(
                    2.0,
                    "[PX4_BLADE_VEL] SAFE_STOP state=%s vehicle_ready=%s "
                    "target=%s frame=%s",
                    self.fsm, vehicle_ready, self.target is not None,
                    self.wtb_frame or "<empty>")
                return
            # The planner and its arrival gate both operate in the WTB map
            # frame. ENU velocity vectors are translation invariant, so use
            # the map-frame tracking error directly. Applying a frozen
            # map-to-local translation here can create false arrivals if that
            # transform is re-anchored during the tower/blade handover.
            error = self.target - self.wtb
            distance = float(np.linalg.norm(error))
            look = self.control - self.target
            desired_yaw = self.local_yaw if np.linalg.norm(look[:2]) < 1.0e-6 else math.atan2(look[1], look[0])
            yaw_error = wrap(desired_yaw - self.local_yaw)
            yaw_rate = float(np.clip(self.yaw_kp * yaw_error,
                                     -self.max_yaw_rate, self.max_yaw_rate))
            if distance <= self.arrival_radius and abs(yaw_error) <= self.yaw_tolerance:
                command = Twist()
                self.pub.publish(command)
                if self.arrived_since is None:
                    self.arrived_since = rospy.Time.now()
                self.status_pub.publish(String(data="ARRIVED %.2fm yaw=%.1fdeg" %
                                                (distance, math.degrees(yaw_error))))
                rospy.loginfo_throttle(
                    2.0, "[PX4_BLADE_VEL] ARRIVED distance=%.2fm yaw=%.1fdeg",
                    distance, math.degrees(yaw_error))
                return
            self.arrived_since = None
            velocity = self.kp * error
            speed = float(np.linalg.norm(velocity))
            if speed > self.max_speed:
                velocity *= self.max_speed / speed
            command = Twist()
            command.linear.x, command.linear.y, command.linear.z = velocity.tolist()
            command.angular.z = yaw_rate
            self.pub.publish(command)
            self.status_pub.publish(String(
                data="ACTIVE distance=%.2f speed=%.2f yaw=%.1fdeg" %
                (distance, float(np.linalg.norm(velocity)), math.degrees(yaw_error))))
            rospy.loginfo_throttle(
                2.0, "[PX4_BLADE_VEL] ACTIVE distance=%.2fm speed=%.2fm/s "
                "yaw=%.1fdeg",
                distance, float(np.linalg.norm(velocity)),
                math.degrees(yaw_error))


if __name__ == "__main__":
    rospy.init_node("blade_flight_point_px4_velocity_controller")
    BladeVelocityController()
    rospy.spin()
