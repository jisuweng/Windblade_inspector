#!/usr/bin/env python3

"""FSM controller for tower climb, hub estimation hold and hub alignment.

The node is the only velocity-command owner in the inspection flow.  It first
climbs using the fitted tower/profile surface, latches the climb-stop trigger,
holds still while blade inspection estimates the hub, then approaches and
holds the stable blade-derived target pose.
"""

import argparse
import math
import re
import shutil
import sys
import threading

import numpy as np
import rospy
from geometry_msgs.msg import (PointStamped, PoseArray, PoseStamped, Twist,
                               Vector3Stamped)
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2
from std_msgs.msg import (Bool, Float32MultiArray, Header, Int32, String)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vehicle", default="iris_0")
    parser.add_argument("--odom-topic", default="/wtb/odom")
    parser.add_argument("--profile-reference-topic", default="/wtb/tower_profile/reference")
    parser.add_argument("--front-cloud-topic", default="/wtb/current_cloud_world")
    parser.add_argument("--stop-topic", default="/wtb/climb/stop",
                        help="Latched Bool transition from tower climb to hub-estimation hold.")
    parser.add_argument("--inspection-target-topic", default="/wtb/blade_inspection/target_pose",
                        help="PoseStamped target produced by blade inspection after climb stop.")
    parser.add_argument("--inspection-target-identity-topic",
                        default="/wtb/blade_inspection/target_identity",
                        help=("Top-level std_msgs/Header carrying target business ID "
                              "and immutable target stamp."))
    parser.add_argument("--inspection-target-ready-topic", default="/wtb/blade_inspection/target_ready")
    parser.add_argument("--inspection-target-reached-topic",
                        default="/wtb/blade_inspection/target_reached_id",
                        help=("Top-level std_msgs/Header ACK echoing the complete "
                              "target identity after reach."))
    parser.add_argument("--fsm-status-topic", default="/wtb/climb/fsm_state")
    parser.add_argument("--current-blade-topic",
                        default="/wtb/blade_inspection/current_blade_id")
    parser.add_argument("--stage-complete-topic",
                        default="/wtb/blade_inspection/stage_complete")
    parser.add_argument("--inspection-fault-topic",
                        default="/wtb/blade_inspection/fault")
    parser.add_argument("--inspection-blade-count", type=int, default=3,
                        help="Number of blades to inspect (use 1 for the first flight test).")
    parser.add_argument("--ignore-stop-signal", action="store_true",
                        help="Keep climbing even when --stop-topic becomes true.")
    parser.add_argument("--vel-topic", default=None)
    parser.add_argument("--frame", choices=("auto", "enu", "flu"), default="auto")
    parser.add_argument("--rate", type=float, default=30.0)

    parser.add_argument("--front-plane-enabled", dest="front_plane_enabled", action="store_true",
                        default=True,
                        help="Control distance to the nearest valid surface in front of the UAV.")
    parser.add_argument("--no-front-plane", dest="front_plane_enabled", action="store_false")
    parser.add_argument("--front-min-range", type=float, default=2.0)
    parser.add_argument("--front-max-range", type=float, default=40.0)
    parser.add_argument("--front-half-width", type=float, default=6.0,
                        help="Horizontal half-width of the forward point-cloud window.")
    parser.add_argument("--front-z-window", type=float, default=5.0,
                        help="Vertical half-width of the forward point-cloud window.")
    parser.add_argument("--front-nearest-slab", type=float, default=1.2,
                        help="Keep this depth behind the nearest front return for plane fitting.")
    parser.add_argument("--front-min-points", type=int, default=20)
    parser.add_argument("--front-min-normal-alignment", type=float, default=0.45,
                        help="Reject a fitted plane whose normal is too oblique to the viewing direction.")

    parser.add_argument("--surface-distance", type=float, default=15.0,
                        help="Desired distance from the fitted tower surface, in metres.")
    parser.add_argument("--distance-deadband", type=float, default=0.25)
    parser.add_argument("--min-surface-distance", type=float, default=5.0,
                        help="Stop vertical climbing and move away when closer than this.")
    parser.add_argument("--kp", type=float, default=0.35)
    parser.add_argument("--ki", type=float, default=0.0)
    parser.add_argument("--kd", type=float, default=0.08)
    parser.add_argument("--integral-limit", type=float, default=3.0)
    parser.add_argument("--disable-x-hold", action="store_true",
                        help="Disable world-X hold. Enabled by default for the current map layout.")
    parser.add_argument("--x-hold-kp", type=float, default=0.25)
    parser.add_argument("--x-hold-deadband", type=float, default=0.05)
    parser.add_argument("--max-x-hold-speed", type=float, default=0.25)
    parser.add_argument("--tangent-kp", type=float, default=0.20,
                        help="Side-hold gain that keeps the UAV on its initial side of the tower.")
    parser.add_argument("--max-horizontal-speed", type=float, default=0.5)
    parser.add_argument("--ascend-speed", type=float, default=1.0)
    parser.add_argument("--max-vertical-speed", type=float, default=1.0)
    parser.add_argument("--max-total-speed", type=float, default=1.2)
    parser.add_argument("--inspection-position-kp", type=float, default=0.30)
    parser.add_argument("--inspection-position-deadband", type=float, default=0.20)
    parser.add_argument("--inspection-target-confirmations", type=int, default=3,
                        help="Consecutive geometrically consistent target messages before alignment.")
    parser.add_argument("--inspection-same-id-position-tolerance", type=float, default=0.01,
                        help="Maximum numerical drift allowed for one immutable target ID.")
    parser.add_argument("--inspection-same-id-yaw-tolerance-deg", type=float, default=0.10)
    parser.add_argument("--inspection-arrival-confirmations", type=int, default=15)
    parser.add_argument("--inspection-ack-repeat-period", type=float, default=0.50,
                        help="Repeat an idempotent reached-ID ACK while holding.")
    parser.add_argument("--inspection-yaw-deadband-deg", type=float, default=5.0)
    parser.add_argument("--inspection-hold-exit-distance", type=float, default=0.50)
    parser.add_argument("--landing-stop-z", type=float, default=None,
                        help=("Map-frame Z at which tower descent stops. "
                              "Required to enable descent; omitted means align/hold only."))
    parser.add_argument("--landing-descent-speed", type=float, default=0.45,
                        help="Maximum downward ENU speed during the landing descent.")
    parser.add_argument("--landing-approach-deadband", type=float, default=0.35)
    parser.add_argument("--landing-approach-confirmations", type=int, default=10)
    parser.add_argument("--landing-hold-time", type=float, default=2.0,
                        help="Stable hold time before publishing INSPECTION_FINISHED.")
    parser.add_argument("--yaw-kp", type=float, default=1.2)
    parser.add_argument("--max-yaw-rate", type=float, default=0.6)
    parser.add_argument("--no-yaw-control", action="store_true")

    parser.add_argument("--stale-timeout", type=float, default=1.0)
    parser.add_argument("--target-height", type=float, default=None)
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--subscriber-timeout", type=float, default=5.0)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--no-zero-on-exit", action="store_true")
    parser.add_argument("--no-status-dashboard", dest="status_dashboard", action="store_false",
                        default=True,
                        help="Disable the live terminal status dashboard and use normal ROS logs only.")
    return parser.parse_args()


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def limit_xy(vx, vy, limit):
    speed = math.hypot(vx, vy)
    if limit > 0.0 and speed > limit:
        ratio = limit / speed
        return vx * ratio, vy * ratio
    return vx, vy


def limit_xyz(vx, vy, vz, limit):
    speed = math.sqrt(vx * vx + vy * vy + vz * vz)
    if limit > 0.0 and speed > limit:
        ratio = limit / speed
        return vx * ratio, vy * ratio, vz * ratio
    return vx, vy, vz


def yaw_from_quaternion(q):
    values = np.asarray((q.x, q.y, q.z, q.w), dtype=np.float64)
    norm = float(np.linalg.norm(values))
    if (not np.all(np.isfinite(values)) or not math.isfinite(norm) or
            norm <= 1.0e-9):
        return float("nan")
    x, y, z, w = values / norm
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


def wrap_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class TerminalStatusDashboard:
    """Small, dependency-free live status view for an interactive terminal.

    ROS log files and redirected stdout deliberately keep their usual line based
    output; cursor control is used only for an actual terminal window.
    """

    RESET = "\033[0m"
    TITLE = "\033[1;97m"
    LABEL = "\033[38;5;183m"
    GOOD = "\033[1;92m"
    WARN = "\033[1;93m"
    DIM = "\033[2;37m"

    def __init__(self, enabled):
        self.enabled = bool(enabled and sys.stdout.isatty())
        self.last_render = rospy.Time(0)
        self.last_event = "Waiting for telemetry..."

    def event(self, text):
        self.last_event = str(text)

    @staticmethod
    def _clip(text, width):
        return text if len(text) <= width else text[:max(0, width - 3)] + "..."

    @staticmethod
    def _visible_length(text):
        return len(re.sub(r"\x1b\[[0-9;]*m", "", text))

    def render(self, now, controller, command, distance, reference, error, source, point_count):
        if not self.enabled:
            return
        if (now - self.last_render).to_sec() < 0.20:
            return
        self.last_render = now
        columns = max(72, min(shutil.get_terminal_size((100, 30)).columns, 140))
        inner = columns - 2
        pose = controller.odom.pose.pose if controller.odom is not None else None
        odom_ok = controller.odometry_is_fresh(now)
        source_text = source.replace("_", " ").upper()
        connection = "ONLINE" if odom_ok else "WAITING"
        connection_color = self.GOOD if odom_ok else self.WARN
        state_color = self.GOOD if controller.fsm_state in (
            controller.TOWER_CLIMB, controller.HUB_DISTANCE_HOLD) else self.WARN
        blade_states = {
            controller.BLADE_WAIT_READY,
            controller.BLADE_BBOX_BUILD,
            controller.BLADE_APPROACH,
            controller.BLADE_YELLOW,
            controller.BLADE_YELLOW_TO_RED,
            controller.BLADE_RED,
            controller.BLADE_RED_TO_PURPLE,
            controller.BLADE_PURPLE,
            controller.BLADE_PURPLE_TO_BLUE,
            controller.BLADE_BLUE,
            controller.BLADE_RETURN,
        }
        in_blade_mission = controller.fsm_state in blade_states
        mission = (
            "BLADE %d/%d" % (controller.current_blade_id,
                              controller.inspection_blade_count)
            if in_blade_mission else "TOWER")

        def row(content=""):
            # ANSI colour sequences are not printable terminal columns.
            return "│" + content + " " * max(0, inner - self._visible_length(content)) + "│"

        def separator():
            return "├" + "─" * inner + "┤"

        if pose is None:
            position = "X: ---.---   Y: ---.---   Z: ---.---"
        else:
            position = "X: %8.3f   Y: %8.3f   Z: %8.3f" % (
                pose.position.x, pose.position.y, pose.position.z)
        velocity = "X: %7.3f   Y: %7.3f   Z: %7.3f   YAW: %6.3f" % (
            command.linear.x, command.linear.y, command.linear.z, command.angular.z)
        surface = "DIST: %6s  REF: %6s  ERR: %6s  POINTS: %d" % (
            "--" if distance is None else "%.2f" % distance,
            "--" if reference is None else "%.2f" % reference,
            "--" if error is None else "%.2f" % error, point_count)
        lines = [
            "┌" + "─" * inner + "┐",
            row(self.TITLE + "状态监测器  /  TOWER PROFILE VELOCITY CLIMB" + self.RESET),
            separator(),
            row("UAV: " + self.GOOD + controller.args.vehicle + self.RESET +
                "    CONNECTION: " + connection_color + connection + self.RESET +
                "    FRAME: " + controller.frame.upper()),
            row(self.LABEL + "POSITION  " + self.RESET + position),
            row(self.LABEL + "VELOCITY  " + self.RESET + velocity),
            separator(),
            row("MISSION: " + self.GOOD + mission + self.RESET +
                "    STAGE: " + state_color + controller.fsm_state + self.RESET),
            row("CONTROL: " + self.GOOD + source_text + self.RESET),
            row(self.LABEL + "SURFACE   " + self.RESET + surface),
            row("X HOLD: error=%+.3f m  velocity=%+.3f m/s" % (
                controller.last_x_hold_error, controller.last_x_hold_velocity)),
            separator(),
            row(self.DIM + "EVENT: " + self._clip(self.last_event, max(0, inner - 7)) + self.RESET),
            row(self.DIM + "Ctrl-C to stop; zero velocity is published on exit." + self.RESET),
            "└" + "─" * inner + "┘",
        ]
        # Home + clear keeps the popup a stable dashboard instead of a log stream.
        sys.stdout.write("\033[H\033[2J" + "\n".join(lines) + "\n")
        sys.stdout.flush()


class PID:
    def __init__(self, kp, ki, kd, integral_limit):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = abs(integral_limit)
        self.integral = 0.0
        self.previous_error = None

    def reset(self):
        self.integral = 0.0
        self.previous_error = None

    def update(self, error, dt):
        derivative = 0.0 if dt <= 0.0 or self.previous_error is None else (
            (error - self.previous_error) / dt)
        self.integral = clamp(self.integral + error * max(0.0, dt),
                              -self.integral_limit, self.integral_limit)
        self.previous_error = error
        return self.kp * error + self.ki * self.integral + self.kd * derivative


class TowerProfileVelocityClimb:
    TOWER_CLIMB = "TOWER_CLIMB"
    HUB_ESTIMATION_HOLD = "HUB_ESTIMATION_HOLD"
    HUB_ALIGNMENT = "HUB_ALIGNMENT"
    HUB_DISTANCE_HOLD = "HUB_DISTANCE_HOLD"
    BLADE_WAIT_READY = "BLADE_WAIT_READY"
    BLADE_BBOX_BUILD = "BLADE_BBOX_BUILD"
    BLADE_APPROACH = "BLADE_APPROACH"
    BLADE_YELLOW = "BLADE_YELLOW"
    BLADE_YELLOW_TO_RED = "BLADE_YELLOW_TO_RED"
    BLADE_RED = "BLADE_RED"
    BLADE_RED_TO_PURPLE = "BLADE_RED_TO_PURPLE"
    BLADE_PURPLE = "BLADE_PURPLE"
    BLADE_PURPLE_TO_BLUE = "BLADE_PURPLE_TO_BLUE"
    BLADE_BLUE = "BLADE_BLUE"
    BLADE_RETURN = "BLADE_RETURN"
    TOWER_LANDING_APPROACH = "TOWER_LANDING_APPROACH"
    TOWER_LANDING_ALIGN = "TOWER_LANDING_ALIGN"
    TOWER_DESCENT = "TOWER_DESCENT"
    LANDING_HOLD = "LANDING_HOLD"
    INSPECTION_FINISHED = "INSPECTION_FINISHED"
    INSPECTION_ERROR = "INSPECTION_ERROR"

    INSPECTION_NEXT = {
        BLADE_BBOX_BUILD: BLADE_APPROACH,
        BLADE_APPROACH: BLADE_YELLOW,
        BLADE_YELLOW: BLADE_YELLOW_TO_RED,
        BLADE_YELLOW_TO_RED: BLADE_RED,
        BLADE_RED: BLADE_RED_TO_PURPLE,
        BLADE_RED_TO_PURPLE: BLADE_PURPLE,
        BLADE_PURPLE: BLADE_PURPLE_TO_BLUE,
        BLADE_PURPLE_TO_BLUE: BLADE_BLUE,
        BLADE_BLUE: BLADE_RETURN,
    }
    BLADE_ACTIVE_STATES = frozenset(INSPECTION_NEXT) | {BLADE_RETURN}
    LANDING_STATES = frozenset((
        TOWER_LANDING_APPROACH, TOWER_LANDING_ALIGN,
        TOWER_DESCENT, LANDING_HOLD))

    def __init__(self, args):
        self.args = args
        # ROS订阅回调与主控制循环运行于不同线程；目标/里程计/FSM字段必须
        # 作为一个状态快照读写，避免ready回调在控制计算中途清空目标。
        self._state_lock = threading.RLock()
        self.rate = rospy.Rate(args.rate)
        self.vel_topic = args.vel_topic or "/xtdrone/{}/cmd_vel_enu".format(args.vehicle)
        self.frame = self.resolve_frame(args.frame, self.vel_topic)
        self.odom = None
        self.odom_time = rospy.Time(0)
        self.reference = None
        self.reference_time = rospy.Time(0)
        self.cloud = None
        self.cloud_time = rospy.Time(0)
        self.side_unit = None
        self.x_ref = None
        self.last_x_hold_error = 0.0
        self.last_x_hold_velocity = 0.0
        self.stop_latched = False
        self.fsm_state = self.TOWER_CLIMB
        self.fsm_state_entered = rospy.Time.now()
        self.current_blade_id = 1
        self.inspection_blade_count = max(1, min(3, int(args.inspection_blade_count)))
        self.tower_motion_released = False
        self.landing_approach_confirmations = 0
        self.ever_acknowledged_target_id = None
        self.alignment_complete = False
        self.geometry_converged = False
        self.rest_angles = None
        self.blade_id_ready = False
        self.hub_ready = False
        self.normal_ready = False
        self.directions_ready = False
        self.bri_ready = False
        self.px4_ready = False
        self.inspection_cloud_header = None
        self.inspection_cloud_time = rospy.Time(0)
        self.pending_stage_complete = None
        self.pending_fault = ""
        self.inspection_target_ready = False
        self.target_candidate = None
        self.target_candidate_id = None
        self.target_confirmations = 0
        self.target_identity = None
        self.accepted_target = None
        self.accepted_target_id = None
        self.accepted_target_time = rospy.Time(0)
        self.last_acknowledged_target_id = None
        self.last_ack_publish_time = rospy.Time(0)
        self.target_switch_pending = False
        self.arrival_confirmations = 0
        self.distance_pid = PID(args.kp, args.ki, args.kd, args.integral_limit)
        self.last_update = None
        self.dashboard = TerminalStatusDashboard(args.status_dashboard)

        self.odom_sub = rospy.Subscriber(args.odom_topic, Odometry, self.odom_cb, queue_size=1)
        self.reference_sub = rospy.Subscriber(args.profile_reference_topic, PointStamped,
                                              self.reference_cb, queue_size=1)
        self.cloud_sub = rospy.Subscriber(args.front_cloud_topic, PointCloud2,
                                          self.cloud_cb, queue_size=1)
        self.stop_sub = rospy.Subscriber(args.stop_topic, Bool, self.stop_cb, queue_size=1)
        self.inspection_target_sub = rospy.Subscriber(
            args.inspection_target_topic, PoseStamped, self.inspection_target_cb, queue_size=1)
        self.inspection_target_identity_sub = rospy.Subscriber(
            args.inspection_target_identity_topic, Header,
            self.inspection_target_identity_cb, queue_size=1)
        self.inspection_ready_sub = rospy.Subscriber(
            args.inspection_target_ready_topic, Bool, self.inspection_ready_cb, queue_size=1)
        self.inspection_reached_pub = rospy.Publisher(
            args.inspection_target_reached_topic, Header, queue_size=1)
        self.vel_pub = rospy.Publisher(self.vel_topic, Twist, queue_size=1)
        self.fsm_pub = rospy.Publisher(args.fsm_status_topic, String, queue_size=1, latch=True)
        self.current_blade_pub = rospy.Publisher(
            args.current_blade_topic, Int32, queue_size=1, latch=True)
        rospy.Subscriber(args.stage_complete_topic, Header,
                         self.stage_complete_cb, queue_size=10)
        rospy.Subscriber(args.inspection_fault_topic, String,
                         self.inspection_fault_cb, queue_size=10)
        rospy.Subscriber("/wtb/blade_inspection/alignment_complete", Bool,
                         self.alignment_complete_cb, queue_size=1)
        rospy.Subscriber("/wtb/blade_inspection/geometry_converged", Bool,
                         self.geometry_converged_cb, queue_size=1)
        rospy.Subscriber("/rest_angle", Float32MultiArray,
                         self.rest_angle_cb, queue_size=1)
        rospy.Subscriber("/blade_id", String, self.blade_id_cb, queue_size=1)
        rospy.Subscriber("/hub_center", PointStamped, self.hub_ready_cb, queue_size=1)
        rospy.Subscriber("/wtb/blade_inspection/oriented_rotor_normal",
                         Vector3Stamped, self.normal_ready_cb, queue_size=1)
        rospy.Subscriber("/blade_direction", PoseArray,
                         self.directions_ready_cb, queue_size=1)
        rospy.Subscriber("/bri_points", PoseArray, self.bri_ready_cb, queue_size=1)
        rospy.Subscriber("/wtb/cloud_without_tower", PointCloud2,
                         self.inspection_cloud_cb, queue_size=1)
        rospy.Subscriber("/wtb/blade_inspection/px4_ready", Bool,
                         self.px4_ready_cb, queue_size=1)
        self.fsm_pub.publish(String(data=self.fsm_state))
        self.current_blade_pub.publish(Int32(data=self.current_blade_id))

    @staticmethod
    def resolve_frame(frame_arg, vel_topic):
        if frame_arg != "auto":
            return frame_arg
        return "flu" if vel_topic.endswith("_flu") or "/cmd_vel_flu" in vel_topic else "enu"

    @staticmethod
    def pose_is_finite(pose):
        values = np.asarray((
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w), dtype=np.float64)
        quaternion_norm = float(np.linalg.norm(values[3:]))
        return bool(np.all(np.isfinite(values)) and
                    math.isfinite(quaternion_norm) and
                    quaternion_norm > 1.0e-9)

    def odom_cb(self, msg):
        frame = str(msg.header.frame_id or "").lstrip("/")
        if not frame or not self.pose_is_finite(msg.pose.pose):
            rospy.logerr_throttle(
                1.0, "Ignoring invalid odometry: frame=%s finite_pose=%s",
                frame or "<empty>", self.pose_is_finite(msg.pose.pose))
            return
        msg.header.frame_id = frame
        with self._state_lock:
            self.odom = msg
            self.odom_time = rospy.Time.now()

    def reference_cb(self, msg):
        frame = str(msg.header.frame_id or "").lstrip("/")
        values = np.asarray(
            (msg.point.x, msg.point.y, msg.point.z), dtype=np.float64)
        if not frame or not np.all(np.isfinite(values)):
            rospy.logerr_throttle(
                1.0, "Ignoring invalid tower reference: frame=%s",
                frame or "<empty>")
            return
        msg.header.frame_id = frame
        with self._state_lock:
            self.reference = msg
            self.reference_time = rospy.Time.now()

    def cloud_cb(self, msg):
        frame = str(msg.header.frame_id or "").lstrip("/")
        if not frame:
            rospy.logerr_throttle(1.0, "Ignoring front cloud with empty frame")
            return
        msg.header.frame_id = frame
        with self._state_lock:
            self.cloud = msg
            self.cloud_time = rospy.Time.now()

    @staticmethod
    def _finite_xyz(values):
        return bool(np.all(np.isfinite(np.asarray(values, dtype=np.float64))))

    def alignment_complete_cb(self, msg):
        with self._state_lock:
            self.alignment_complete = bool(msg.data)

    def geometry_converged_cb(self, msg):
        with self._state_lock:
            self.geometry_converged = bool(msg.data)

    def rest_angle_cb(self, msg):
        values = np.asarray(msg.data, dtype=np.float64)
        with self._state_lock:
            self.rest_angles = (values.copy() if values.shape == (3,) and
                                np.all(np.isfinite(values)) else None)

    def blade_id_cb(self, msg):
        status = str(msg.data or "")
        with self._state_lock:
            self.blade_id_ready = status.startswith("REST_ANGLE_CONVERGED")

    def hub_ready_cb(self, msg):
        frame = str(msg.header.frame_id or "").lstrip("/")
        ready = bool(frame and self._finite_xyz(
            (msg.point.x, msg.point.y, msg.point.z)))
        with self._state_lock:
            self.hub_ready = ready

    def normal_ready_cb(self, msg):
        frame = str(msg.header.frame_id or "").lstrip("/")
        values = np.asarray((msg.vector.x, msg.vector.y, msg.vector.z),
                            dtype=np.float64)
        with self._state_lock:
            self.normal_ready = bool(
                frame and np.all(np.isfinite(values)) and
                float(np.linalg.norm(values)) > 1.0e-6)

    def directions_ready_cb(self, msg):
        valid = len(msg.poses) == 3 and bool(
            str(msg.header.frame_id or "").lstrip("/"))
        if valid:
            for pose in msg.poses:
                values = (pose.position.x, pose.position.y, pose.position.z)
                if (not self._finite_xyz(values) or
                        float(np.linalg.norm(values)) <= 1.0e-6):
                    valid = False
                    break
        with self._state_lock:
            self.directions_ready = valid

    def bri_ready_cb(self, msg):
        valid = len(msg.poses) == 3 and bool(
            str(msg.header.frame_id or "").lstrip("/"))
        if valid:
            valid = all(self._finite_xyz(
                (pose.position.x, pose.position.y, pose.position.z))
                        for pose in msg.poses)
        with self._state_lock:
            self.bri_ready = valid

    def inspection_cloud_cb(self, msg):
        frame = str(msg.header.frame_id or "").lstrip("/")
        if not frame:
            return
        with self._state_lock:
            self.inspection_cloud_header = msg.header
            self.inspection_cloud_time = rospy.Time.now()

    def px4_ready_cb(self, msg):
        with self._state_lock:
            self.px4_ready = bool(msg.data)

    def stage_complete_cb(self, msg):
        """Cache a completion event; update_fsm validates it atomically."""
        with self._state_lock:
            self.pending_stage_complete = Header(
                seq=msg.seq, stamp=msg.stamp, frame_id=msg.frame_id)

    def inspection_fault_cb(self, msg):
        text = str(msg.data or "").strip()
        if not text:
            return
        with self._state_lock:
            self.pending_fault = text

    def stop_cb(self, msg):
        with self._state_lock:
            if msg.data and not self.stop_latched and not self.args.ignore_stop_signal:
                self.stop_latched = True
                self.dashboard.event("Climb-stop trigger latched; holding for hub estimation")
                rospy.logwarn("Climb stop trigger latched; entering hub-estimation hold")

    def inspection_target_identity_cb(self, msg):
        target_id = int(msg.seq)
        stamp_ns = int(msg.stamp.to_nsec())
        frame = str(msg.frame_id or "").lstrip("/")
        with self._state_lock:
            if not self.inspection_target_ready or not self.stop_latched:
                return
            odom_frame = (str(self.odom.header.frame_id or "").lstrip("/")
                          if self.odom is not None else "")
            if (target_id <= 0 or stamp_ns <= 0 or not frame or
                    not odom_frame or frame != odom_frame):
                self.target_identity = None
                self.target_switch_pending = self.accepted_target is not None
                rospy.logerr_throttle(
                    1.0, "Rejected target identity: id=%d stamp=%d frame=%s odom=%s",
                    target_id, stamp_ns, frame or "<empty>",
                    odom_frame or "<empty>")
                return
            if (self.accepted_target_id is not None and
                    target_id == self.accepted_target_id and
                    self.accepted_target is not None and
                    stamp_ns != int(self.accepted_target.header.stamp.to_nsec())):
                self.target_identity = None
                self.target_switch_pending = True
                rospy.logerr_throttle(
                    1.0, "Rejected reused inspection target id=%d with a new stamp",
                    target_id)
                return
            self.target_identity = (target_id, stamp_ns, frame)
            if (self.accepted_target_id is not None and
                    self.accepted_target_id != target_id):
                self.target_switch_pending = True

    def inspection_target_cb(self, msg):
        received_at = rospy.Time.now()
        frame = str(msg.header.frame_id or "").lstrip("/")
        stamp_ns = int(msg.header.stamp.to_nsec())
        with self._state_lock:
            if not self.inspection_target_ready or not self.stop_latched:
                return
            odom_frame = (str(self.odom.header.frame_id or "").lstrip("/")
                          if self.odom is not None else "")
            if (not self.pose_is_finite(msg.pose) or not frame or stamp_ns <= 0 or
                    not odom_frame or frame != odom_frame):
                self.target_switch_pending = self.accepted_target is not None
                rospy.logerr_throttle(
                    1.0, "Rejected invalid inspection target pose: frame=%s odom=%s",
                    frame or "<empty>", odom_frame or "<empty>")
                return
            if (self.target_identity is None or
                    self.target_identity[1] != stamp_ns or
                    self.target_identity[2] != frame):
                # identity和Pose来自不同ROS连接，短暂乱序时等待下一次心跳；
                # stamp绑定可保证绝不会把旧位姿配给新ID。
                rospy.logwarn_throttle(
                    1.0, "Waiting for matching target identity for stamp=%d", stamp_ns)
                return
            msg.header.frame_id = frame
            self._accept_inspection_target_sample(
                msg, self.target_identity[0], received_at)

    def _accept_inspection_target_sample(self, msg, target_id, received_at):
        """Accept one pose+identity sample. Caller holds _state_lock."""
        is_new_id = (self.target_candidate is None or
                     self.target_candidate_id != target_id)
        if is_new_id:
            self.target_confirmations = 1
            self.arrival_confirmations = 0
            self.target_switch_pending = (
                self.accepted_target_id is not None and
                self.accepted_target_id != target_id)
        else:
            old = self.target_candidate.pose.position
            new = msg.pose.position
            position_jump = math.sqrt((new.x - old.x) ** 2 +
                                      (new.y - old.y) ** 2 +
                                      (new.z - old.z) ** 2)
            old_yaw = yaw_from_quaternion(self.target_candidate.pose.orientation)
            new_yaw = yaw_from_quaternion(msg.pose.orientation)
            yaw_jump = abs(math.degrees(wrap_angle(new_yaw - old_yaw)))
            if (position_jump > abs(
                    self.args.inspection_same_id_position_tolerance) or
                    yaw_jump > abs(
                        self.args.inspection_same_id_yaw_tolerance_deg)):
                self.arrival_confirmations = 0
                self.target_switch_pending = True
                if self.accepted_target_id == target_id:
                    # 已接受ID的位姿不可变；继续保持已接受快照但立即停机。
                    self.target_confirmations = 0
                    self.dashboard.event(
                        "Rejected mutable inspection target id=%d" % target_id)
                    rospy.logerr_throttle(
                        1.0, "Inspection target id=%d changed in place: %.3fm %.3fdeg; "
                        "a new ID is required", target_id, position_jump, yaw_jump)
                    return
                # 新ID仍在跨topic确认期；一次乱序样本只重置候选，不会死锁。
                self.target_candidate = msg
                self.target_candidate_id = target_id
                self.target_confirmations = 1
                return
            self.target_confirmations += 1
        self.target_candidate = msg
        self.target_candidate_id = target_id
        if self.target_confirmations >= max(
                1, self.args.inspection_target_confirmations):
            accepted_new_id = self.accepted_target_id != target_id
            if accepted_new_id:
                self.accepted_target = msg
                self.accepted_target_id = target_id
            # 同一 ID 的心跳只刷新时效，绝不改写已经接受的目标位姿。
            self.accepted_target_time = received_at
            self.target_switch_pending = False
            if accepted_new_id:
                self.arrival_confirmations = 0
                self.dashboard.event(
                    "Accepted inspection target id=%d" % target_id)
                rospy.loginfo("Accepted inspection target id=%d", target_id)

    def inspection_ready_cb(self, msg):
        with self._state_lock:
            self.inspection_target_ready = bool(msg.data)
            if not self.inspection_target_ready:
                self.target_identity = None
                self.target_candidate = None
                self.target_candidate_id = None
                self.target_confirmations = 0
                self.accepted_target = None
                self.accepted_target_id = None
                self.accepted_target_time = rospy.Time(0)
                self.last_acknowledged_target_id = None
                self.last_ack_publish_time = rospy.Time(0)
                self.target_switch_pending = False
                self.arrival_confirmations = 0

    def acknowledge_inspection_target(self, force=False):
        """发布完整且幂等的到位身份；保持阶段低频重发以抵抗消息丢失。"""
        with self._state_lock:
            if self.accepted_target_id is None or self.accepted_target is None:
                return
            target_id = int(self.accepted_target_id)
            if self.last_acknowledged_target_id == target_id and not force:
                return
            target_stamp = self.accepted_target.header.stamp
            target_frame = str(
                self.accepted_target.header.frame_id or "").lstrip("/")
            if target_id <= 0 or target_stamp.to_nsec() <= 0 or not target_frame:
                rospy.logerr_throttle(
                    1.0, "Cannot ACK invalid inspection identity: id=%d frame=%s",
                    target_id, target_frame or "<empty>")
                return
            acknowledgement = Header()
            acknowledgement.seq = target_id
            acknowledgement.stamp = target_stamp
            acknowledgement.frame_id = target_frame
            self.inspection_reached_pub.publish(acknowledgement)
            self.last_acknowledged_target_id = target_id
            self.ever_acknowledged_target_id = target_id
            self.last_ack_publish_time = rospy.Time.now()
            self.dashboard.event("Inspection target id=%d reached" % target_id)
            rospy.loginfo_throttle(
                1.0, "Inspection target id=%d reached; ACK published", target_id)

    def inspection_target_is_fresh(self, now):
        with self._state_lock:
            if self.accepted_target is None or self.target_switch_pending:
                return False
            target_age = (now - self.accepted_target_time).to_sec()
            if target_age < 0.0 or target_age > max(
                    0.01, self.args.stale_timeout):
                return False
            target_frame = str(
                self.accepted_target.header.frame_id or "").lstrip("/")
            odom_frame = (str(self.odom.header.frame_id or "").lstrip("/")
                          if self.odom is not None else "")
            if (not target_frame or not odom_frame or target_frame != odom_frame or
                    not self.pose_is_finite(self.accepted_target.pose) or
                    self.odom is None or not self.pose_is_finite(self.odom.pose.pose)):
                rospy.logerr_throttle(
                    1.0, "Inspection target/odometry invalid: odom_frame=%s target_frame=%s",
                    odom_frame or "<empty>", target_frame or "<empty>")
                return False
            return True

    def odometry_is_fresh(self, now):
        with self._state_lock:
            age = (now - self.odom_time).to_sec()
            return (self.odom is not None and
                    bool(str(self.odom.header.frame_id or "").lstrip("/")) and
                    self.pose_is_finite(self.odom.pose.pose) and 0.0 <= age <= max(
                        0.01, self.args.stale_timeout))

    def transition(self, new_state, reason):
        if new_state == self.fsm_state:
            return
        old_state = self.fsm_state
        self.fsm_state = new_state
        self.fsm_state_entered = rospy.Time.now()
        self.pending_stage_complete = None
        self.arrival_confirmations = 0
        self.distance_pid.reset()
        self.last_update = None
        self.fsm_pub.publish(String(data=new_state))
        self.dashboard.event("FSM: %s -> %s (%s)" % (old_state, new_state, reason))
        rospy.logwarn("Climb FSM: %s -> %s (%s)", old_state, new_state, reason)

    def inspection_inputs_ready(self, now):
        """All geometry required by the first blade must be present and fresh."""
        cloud_age = (now - self.inspection_cloud_time).to_sec()
        odom_frame = (str(self.odom.header.frame_id or "").lstrip("/")
                      if self.odom is not None else "")
        cloud_frame = (str(self.inspection_cloud_header.frame_id or "").lstrip("/")
                       if self.inspection_cloud_header is not None else "")
        return bool(
            self.alignment_complete and self.geometry_converged and
            self.rest_angles is not None and self.blade_id_ready and
            self.hub_ready and self.normal_ready and self.directions_ready and
            self.bri_ready and self.odometry_is_fresh(now) and
            self.px4_ready and
            0.0 <= cloud_age <= max(0.01, self.args.stale_timeout) and
            odom_frame and cloud_frame and odom_frame == cloud_frame)

    def release_tower_motion(self):
        """Pause tower commands while blade execution owns the velocity loop."""
        if self.tower_motion_released:
            return
        if not self.args.dry_run and self.vel_pub is not None:
            self.vel_pub.publish(Twist())
        self.tower_motion_released = True
        self.distance_pid.reset()
        self.last_update = None
        self.dashboard.event("Tower motion publisher permanently released")
        rospy.logwarn(
            "Tower motion paused for blade inspection; publisher retained for landing: %s",
            self.vel_topic)

    def resume_tower_motion(self):
        """Resume the retained velocity publisher for the landing sequence."""
        self.tower_motion_released = False
        self.distance_pid.reset()
        self.last_update = None
        self.side_unit = None
        self.x_ref = None
        rospy.logwarn("Tower motion resumed for landing FSM")

    def _consume_stage_completion(self, now):
        event = self.pending_stage_complete
        if event is None:
            return
        self.pending_stage_complete = None
        event_state = str(event.frame_id or "").strip()
        event_age = (now - event.stamp).to_sec()
        if (int(event.seq) != self.current_blade_id or
                event_state != self.fsm_state or
                event.stamp < self.fsm_state_entered or
                event_age < -0.1 or event_age > 2.0):
            rospy.logwarn(
                "Ignored stale/mismatched inspection completion: blade=%d state=%s "
                "age=%.2f; expected blade=%d state=%s",
                int(event.seq), event_state or "<empty>", event_age,
                self.current_blade_id, self.fsm_state)
            return
        if self.fsm_state == self.BLADE_RETURN:
            if self.current_blade_id < self.inspection_blade_count:
                self.current_blade_id += 1
                self.current_blade_pub.publish(
                    Int32(data=self.current_blade_id))
                self.transition(
                    self.BLADE_BBOX_BUILD,
                    "previous blade returned; build next blade bbox")
            else:
                self.transition(
                    self.TOWER_LANDING_APPROACH,
                    "all requested blades returned; approach tower landing entry")
                self.resume_tower_motion()
            return
        next_state = self.INSPECTION_NEXT.get(self.fsm_state)
        if next_state is not None:
            self.transition(next_state, "validated stage completion")

    def target_errors(self):
        with self._state_lock:
            if (self.odom is None or self.accepted_target is None or
                    not self.pose_is_finite(self.odom.pose.pose) or
                    not self.pose_is_finite(self.accepted_target.pose)):
                return float("inf"), float("inf")
            pose = self.odom.pose.pose
            target = self.accepted_target.pose
            position_error = math.sqrt(
                (target.position.x - pose.position.x) ** 2 +
                (target.position.y - pose.position.y) ** 2 +
                (target.position.z - pose.position.z) ** 2)
            yaw_error = abs(math.degrees(wrap_angle(
                yaw_from_quaternion(target.orientation) -
                yaw_from_quaternion(pose.orientation))))
            return position_error, yaw_error

    def update_fsm(self, now):
        with self._state_lock:
            if (self.pending_fault and
                    (self.fsm_state in self.BLADE_ACTIVE_STATES or
                     self.fsm_state == self.BLADE_BBOX_BUILD)):
                reason = self.pending_fault
                self.pending_fault = ""
                self.transition(self.INSPECTION_ERROR, reason)
                return

            if self.tower_motion_released:
                if self.fsm_state == self.BLADE_WAIT_READY:
                    if self.inspection_inputs_ready(now):
                        self.transition(
                            self.BLADE_BBOX_BUILD,
                            "rest angle and inspection geometry ready")
                elif (self.fsm_state in self.BLADE_ACTIVE_STATES or
                      self.fsm_state == self.BLADE_BBOX_BUILD):
                    self._consume_stage_completion(now)
                return

            if self.fsm_state == self.TOWER_CLIMB and self.stop_latched:
                self.transition(self.HUB_ESTIMATION_HOLD, "climb stop latched")

            if (self.fsm_state in (
                    self.HUB_ESTIMATION_HOLD, self.HUB_ALIGNMENT,
                    self.HUB_DISTANCE_HOLD) and
                    self.alignment_complete and
                    self.ever_acknowledged_target_id is not None):
                self.release_tower_motion()
                self.transition(
                    self.BLADE_WAIT_READY,
                    "final Fermat target confirmed; tower control released")
                return

            target_fresh = self.inspection_target_is_fresh(now)
            if self.fsm_state == self.HUB_ESTIMATION_HOLD:
                if target_fresh:
                    self.transition(self.HUB_ALIGNMENT, "stable hub target accepted")
            elif self.fsm_state == self.HUB_ALIGNMENT:
                if not target_fresh:
                    self.transition(self.HUB_ESTIMATION_HOLD, "hub target stale")
                else:
                    position_error, yaw_error = self.target_errors()
                    arrived = (
                        position_error <= abs(
                            self.args.inspection_position_deadband) and
                        (self.args.no_yaw_control or
                         yaw_error <= abs(
                             self.args.inspection_yaw_deadband_deg)))
                    self.arrival_confirmations = (
                        self.arrival_confirmations + 1 if arrived else 0)
                    if self.arrival_confirmations >= max(
                            1, self.args.inspection_arrival_confirmations):
                        self.acknowledge_inspection_target()
                        self.transition(
                            self.HUB_DISTANCE_HOLD, "target reached and stable")
            elif self.fsm_state == self.HUB_DISTANCE_HOLD:
                if not target_fresh:
                    self.transition(
                        self.HUB_ESTIMATION_HOLD, "hub target stale while holding")
                elif self.accepted_target_id != self.last_acknowledged_target_id:
                    # 即使新目标与旧目标位置几乎相同，也必须重新完成一次到位握手，
                    # 外层 Fermat 迭代才可使用到位后的新地图。
                    self.transition(
                        self.HUB_ALIGNMENT, "new numbered inspection target")
                elif self.target_errors()[0] > max(
                        abs(self.args.inspection_hold_exit_distance),
                        abs(self.args.inspection_position_deadband)):
                    self.transition(
                        self.HUB_ALIGNMENT, "position left hold tolerance")
                elif (now - self.last_ack_publish_time).to_sec() >= max(
                        0.05, abs(self.args.inspection_ack_repeat_period)):
                    self.acknowledge_inspection_target(force=True)

    def inputs_fresh(self, now):
        timeout = max(0.01, self.args.stale_timeout)
        if not self.odometry_is_fresh(now):
            if self.odom is not None:
                rospy.logwarn_throttle(1.0, "Tower-profile climb: odometry is stale")
            return False
        cloud_age = ((now - self.cloud_time).to_sec()
                     if self.cloud is not None else float("inf"))
        reference_age = ((now - self.reference_time).to_sec()
                         if self.reference is not None else float("inf"))
        cloud_fresh = self.cloud is not None and 0.0 <= cloud_age <= timeout
        reference_fresh = (
            self.reference is not None and 0.0 <= reference_age <= timeout)
        if not cloud_fresh and not reference_fresh:
            rospy.logwarn_throttle(1.0, "Tower-profile climb: no fresh front cloud or tower model")
            return False
        if reference_fresh and self.reference.header.frame_id and self.odom.header.frame_id and (
                self.reference.header.frame_id != self.odom.header.frame_id):
            rospy.logerr_throttle(1.0, "Tower-profile climb frame mismatch: odom=%s reference=%s",
                                  self.odom.header.frame_id, self.reference.header.frame_id)
            return False
        return True

    def reference_is_fresh(self, now):
        if self.reference is None:
            return False
        age = (now - self.reference_time).to_sec()
        if age < 0.0 or age > max(0.01, self.args.stale_timeout):
            rospy.logwarn_throttle(1.0, "Tower-profile climb: tower model reference is stale")
            return False
        return True

    def wait_for_inputs(self):
        rospy.loginfo("Waiting for odom: %s", self.args.odom_topic)
        rospy.loginfo("Front surface cloud: %s", self.args.front_cloud_topic)
        rospy.loginfo("Tower-model fallback: %s", self.args.profile_reference_topic)
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            if self.startup_inputs_ready(now):
                return
            self.dashboard.render(now, self, Twist(), None, None, None,
                                  "waiting_for_inputs", 0)
            self.rate.sleep()

    def startup_inputs_ready(self, now):
        """Allow a post-stop restart to enter HOLD without stale climb inputs."""
        # /wtb/climb/stop是latched。节点若在停机后重启，只需新鲜里程计
        # 即可直接进入安全HOLD；不能再等待可能已停止更新的爬升点云。
        with self._state_lock:
            stopped = self.stop_latched
        return ((stopped and self.odometry_is_fresh(now)) or
                self.inputs_fresh(now))

    def wait_for_subscriber(self):
        if self.args.subscriber_timeout <= 0.0 or self.args.dry_run:
            return
        start = rospy.Time.now()
        while not rospy.is_shutdown():
            if self.vel_pub is None or self.vel_pub.get_num_connections() > 0:
                return
            if (rospy.Time.now() - start).to_sec() >= self.args.subscriber_timeout:
                rospy.logwarn("No subscriber on %s; publishing anyway", self.vel_topic)
                return
            self.dashboard.render(rospy.Time.now(), self, Twist(), None, None, None,
                                  "waiting_for_velocity_subscriber", 0)
            self.rate.sleep()

    def publish(self, twist):
        if (not self.args.dry_run and not self.tower_motion_released and
                self.vel_pub is not None):
            self.vel_pub.publish(twist)

    def publish_zero_burst(self):
        if (self.args.dry_run or self.args.no_zero_on_exit or
                self.tower_motion_released or self.vel_pub is None):
            return
        for _ in range(10):
            self.vel_pub.publish(Twist())
            rospy.sleep(0.03)

    def output_xy(self, vx, vy, pose):
        if self.frame == "enu":
            return vx, vy
        yaw = yaw_from_quaternion(pose.orientation)
        return (math.cos(yaw) * vx + math.sin(yaw) * vy,
                -math.sin(yaw) * vx + math.cos(yaw) * vy)

    def x_hold_velocity(self, x):
        """Keep the initial map-X position while Y/front distance is regulated."""
        self.last_x_hold_error = 0.0
        self.last_x_hold_velocity = 0.0
        if self.args.disable_x_hold:
            return 0.0
        if self.x_ref is None:
            self.x_ref = x
            rospy.loginfo("Tower-profile X hold reference initialized: x_ref=%.3f", self.x_ref)
            return 0.0
        error = self.x_ref - x
        self.last_x_hold_error = error
        if abs(error) <= abs(self.args.x_hold_deadband):
            return 0.0
        velocity = clamp(self.args.x_hold_kp * error,
                         -abs(self.args.max_x_hold_speed),
                         abs(self.args.max_x_hold_speed))
        self.last_x_hold_velocity = velocity
        return velocity

    def distance_control(self, distance, now):
        """Return radial/normal speed and whether vertical climbing is unsafe."""
        distance_error = self.args.surface_distance - distance
        dt = 0.0 if self.last_update is None else (now - self.last_update).to_sec()
        self.last_update = now
        speed = 0.0 if abs(distance_error) <= abs(self.args.distance_deadband) else (
            self.distance_pid.update(distance_error, dt))
        too_close = (self.args.min_surface_distance > 0.0 and
                     distance <= self.args.min_surface_distance)
        if too_close:
            speed = max(abs(speed), abs(self.args.max_horizontal_speed))
        return speed, too_close, distance_error

    def climb_vertical_speed(self, too_close):
        if too_close:
            return 0.0
        return clamp(abs(self.args.ascend_speed), 0.0, abs(self.args.max_vertical_speed))

    def yaw_rate_toward(self, target_x, target_y, pose):
        if self.args.no_yaw_control:
            return 0.0
        target_yaw = math.atan2(target_y - pose.position.y, target_x - pose.position.x)
        yaw_error = wrap_angle(target_yaw - yaw_from_quaternion(pose.orientation))
        return clamp(self.args.yaw_kp * yaw_error,
                     -abs(self.args.max_yaw_rate), abs(self.args.max_yaw_rate))

    def velocity_command(self, vx, vy, vz, yaw_rate, pose):
        command = Twist()
        command.linear.x, command.linear.y = self.output_xy(vx, vy, pose)
        command.linear.z = vz
        command.angular.z = yaw_rate
        return command

    def front_plane(self, now, pose):
        """Fit the first sufficiently broad surface in the current view."""
        if not self.args.front_plane_enabled or self.cloud is None:
            return None
        cloud_age = (now - self.cloud_time).to_sec()
        if cloud_age < 0.0 or cloud_age > max(0.01, self.args.stale_timeout):
            return None
        if self.cloud.header.frame_id and self.odom.header.frame_id and (
                self.cloud.header.frame_id != self.odom.header.frame_id):
            rospy.logerr_throttle(1.0, "Front-cloud frame mismatch: odom=%s cloud=%s",
                                  self.odom.header.frame_id, self.cloud.header.frame_id)
            return None
        try:
            points = np.asarray(list(pc2.read_points(
                self.cloud, field_names=("x", "y", "z"), skip_nans=True)), dtype=np.float64)
        except Exception as exc:
            rospy.logwarn_throttle(1.0, "Cannot read front cloud: %s", exc)
            return None
        if points.ndim != 2 or points.shape[0] < self.args.front_min_points:
            return None

        yaw = yaw_from_quaternion(pose.orientation)
        forward = np.asarray((math.cos(yaw), math.sin(yaw), 0.0))
        lateral = np.asarray((-forward[1], forward[0], 0.0))
        position = np.asarray((pose.position.x, pose.position.y, pose.position.z))
        delta = points - position
        depth = delta.dot(forward)
        side = np.abs(delta.dot(lateral))
        vertical = np.abs(delta[:, 2])
        valid = ((depth >= self.args.front_min_range) &
                 (depth <= self.args.front_max_range) &
                 (side <= self.args.front_half_width) &
                 (vertical <= self.args.front_z_window))
        candidates = points[valid]
        candidate_depth = depth[valid]
        if candidates.shape[0] < self.args.front_min_points:
            return None

        # Use only the foremost return layer.  This is what changes naturally
        # from tower skin to blade or hub skin as the UAV climbs.
        first_depth = float(np.percentile(candidate_depth, 5.0))
        surface = candidates[candidate_depth <= first_depth + self.args.front_nearest_slab]
        if surface.shape[0] < self.args.front_min_points:
            return None
        centroid = np.mean(surface, axis=0)
        centered = surface - centroid
        try:
            _, _, vectors = np.linalg.svd(centered, full_matrices=False)
        except np.linalg.LinAlgError:
            return None
        normal = vectors[-1]
        normal_norm = float(np.linalg.norm(normal))
        if normal_norm < 1e-6:
            return None
        normal /= normal_norm
        to_uav = position - centroid
        if float(np.dot(normal, to_uav)) < 0.0:
            normal = -normal
        alignment = abs(float(np.dot(normal, forward)))
        horizontal_norm = math.hypot(normal[0], normal[1])
        if (alignment < self.args.front_min_normal_alignment or horizontal_norm < 0.15):
            return None
        distance = abs(float(np.dot(position - centroid, normal)))
        return centroid, normal, distance, int(surface.shape[0])

    def make_front_plane_command(self, now, pose, plane):
        centroid, normal, distance, point_count = plane
        speed, too_close, distance_error = self.distance_control(distance, now)

        normal_xy = np.asarray((normal[0], normal[1]))
        normal_xy /= np.linalg.norm(normal_xy)
        vx = speed * normal_xy[0] + self.x_hold_velocity(pose.position.x)
        vy = speed * normal_xy[1]
        vx, vy = limit_xy(vx, vy, abs(self.args.max_horizontal_speed))
        vz = self.climb_vertical_speed(too_close)
        vx, vy, vz = limit_xyz(vx, vy, vz, abs(self.args.max_total_speed))
        yaw_rate = self.yaw_rate_toward(centroid[0], centroid[1], pose)
        command = self.velocity_command(vx, vy, vz, yaw_rate, pose)
        return command, distance, self.args.surface_distance, distance_error, point_count

    def make_tower_command(self, now):
        pose = self.odom.pose.pose
        center_x = self.reference.point.x
        center_y = self.reference.point.y
        tower_radius = max(0.0, self.reference.point.z)
        out_x = pose.position.x - center_x
        out_y = pose.position.y - center_y
        centre_distance = math.hypot(out_x, out_y)
        if centre_distance < 1e-3:
            rospy.logerr_throttle(1.0, "UAV is at the fitted tower centre; holding position")
            return Twist(), None, None, None

        radial_x = out_x / centre_distance
        radial_y = out_y / centre_distance
        if self.side_unit is None:
            self.side_unit = (radial_x, radial_y)
            rospy.loginfo("Tower-profile side reference: (%.3f, %.3f)", radial_x, radial_y)

        surface_distance = max(0.0, centre_distance - tower_radius)
        radial_speed, too_close, distance_error = self.distance_control(surface_distance, now)

        # Keep the original side of the tower.  This removes tangential drift
        # while the radial PID controls the requested surface distance.
        tangent_x = -self.side_unit[1]
        tangent_y = self.side_unit[0]
        tangent_error = out_x * tangent_x + out_y * tangent_y
        tangent_speed = -self.args.tangent_kp * tangent_error

        vx = radial_speed * radial_x + tangent_speed * tangent_x
        vx += self.x_hold_velocity(pose.position.x)
        vy = radial_speed * radial_y + tangent_speed * tangent_y
        vx, vy = limit_xy(vx, vy, abs(self.args.max_horizontal_speed))
        vz = self.climb_vertical_speed(too_close)
        vx, vy, vz = limit_xyz(vx, vy, vz, abs(self.args.max_total_speed))
        yaw_rate = self.yaw_rate_toward(center_x, center_y, pose)
        command = self.velocity_command(vx, vy, vz, yaw_rate, pose)
        return command, surface_distance, self.args.surface_distance, distance_error

    def make_command(self, now):
        pose = self.odom.pose.pose
        plane = self.front_plane(now, pose)
        if plane is not None:
            command, distance, reference, error, points = self.make_front_plane_command(
                now, pose, plane)
            return command, distance, reference, error, "front_plane", points
        if self.reference_is_fresh(now):
            command, distance, reference, error = self.make_tower_command(now)
            return command, distance, reference, error, "tower_fallback", 0
        return Twist(), None, None, None, "no_surface", 0

    def make_inspection_command(self):
        """Move only toward the stable blade-derived target after the climb has stopped."""
        with self._state_lock:
            if (self.odom is None or self.accepted_target is None or
                    not self.pose_is_finite(self.odom.pose.pose) or
                    not self.pose_is_finite(self.accepted_target.pose)):
                return Twist(), None
            pose = self.odom.pose.pose
            accepted_target = self.accepted_target
            target = accepted_target.pose.position
            error = np.asarray((target.x - pose.position.x,
                                target.y - pose.position.y,
                                target.z - pose.position.z), dtype=np.float64)
            distance = float(np.linalg.norm(error))
            velocity = np.zeros(3, dtype=np.float64)
            if distance > abs(self.args.inspection_position_deadband):
                velocity = self.args.inspection_position_kp * error
                velocity = np.asarray(limit_xyz(
                    velocity[0], velocity[1], velocity[2],
                    abs(self.args.max_total_speed)))
            command = Twist()
            command.linear.x, command.linear.y = self.output_xy(
                velocity[0], velocity[1], pose)
            command.linear.z = velocity[2]
            if not self.args.no_yaw_control:
                yaw = yaw_from_quaternion(accepted_target.pose.orientation)
                yaw_error = wrap_angle(yaw - yaw_from_quaternion(pose.orientation))
                command.angular.z = clamp(
                    self.args.yaw_kp * yaw_error,
                    -abs(self.args.max_yaw_rate), abs(self.args.max_yaw_rate))
            command_values = np.asarray((
                command.linear.x, command.linear.y, command.linear.z,
                command.angular.z), dtype=np.float64)
            if not np.all(np.isfinite(command_values)):
                rospy.logerr_throttle(
                    1.0, "Non-finite inspection command rejected; holding")
                return Twist(), None
            return command, distance

    def run(self):
        self.dashboard.event("Starting; waiting for odometry and tower surface inputs")
        rospy.loginfo("Tower-profile climb: output=%s frame=%s", self.vel_topic, self.frame)
        self.wait_for_inputs()
        self.wait_for_subscriber()
        start = rospy.Time.now()
        try:
            while not rospy.is_shutdown():
                now = rospy.Time.now()
                if self.args.duration > 0.0 and (now - start).to_sec() >= self.args.duration:
                    rospy.loginfo("Configured duration reached")
                    break
                if (self.args.target_height is not None and self.odom is not None and
                        self.odom.pose.pose.position.z >= self.args.target_height):
                    rospy.loginfo("Target height reached")
                    break
                if self.tower_motion_released:
                    # The tower node remains the sole mission FSM owner, but it
                    # must never recreate or publish a velocity command after
                    # the precise hub handoff.
                    self.update_fsm(now)
                    command = Twist()
                    self.dashboard.render(
                        now, self, command, None, None, None,
                        "inspection_fsm_only", 0)
                    self.rate.sleep()
                    continue
                if not self.odometry_is_fresh(now):
                    self.distance_pid.reset()
                    command = Twist()
                    self.publish(command)
                    self.dashboard.event("Odometry unavailable; commanding a safe hold")
                    self.dashboard.render(now, self, command, None, None, None,
                                          "odometry_unavailable_hold", 0)
                    rospy.logwarn_throttle(1.0, "Climb FSM %s: odometry unavailable; holding",
                                           self.fsm_state)
                    self.rate.sleep()
                    continue

                self.update_fsm(now)
                if self.fsm_state == self.TOWER_CLIMB:
                    if not self.inputs_fresh(now):
                        command = Twist()
                        distance = reference = error = None
                        source = "tower_inputs_stale_hold"
                        point_count = 0
                    else:
                        command, distance, reference, error, source, point_count = self.make_command(now)
                elif self.fsm_state == self.HUB_ESTIMATION_HOLD:
                    command = Twist()
                    distance = reference = error = None
                    source = "hub_estimation_hold"
                    point_count = 0
                else:
                    command, target_error = self.make_inspection_command()
                    distance = target_error
                    reference = 0.0
                    error = target_error
                    source = self.fsm_state.lower()
                    point_count = 0
                self.publish(command)
                self.dashboard.render(now, self, command, distance, reference, error,
                                      source, point_count)
                # The dashboard already shows this high-rate telemetry.  Do
                # not append the former line-based status underneath it in an
                # interactive terminal; redirected logs retain the text form.
                if not self.dashboard.enabled and distance is not None:
                    rospy.loginfo_throttle(
                        0.5,
                        "tower profile vel %s source=%s points=%d: vx=%.2f vy=%.2f vz=%.2f dist=%.2f ref=%.2f err=%.2f x_err=%.2f x_hold_v=%.2f",
                        self.frame, source, point_count,
                        command.linear.x, command.linear.y, command.linear.z,
                        distance, reference, error,
                        self.last_x_hold_error, self.last_x_hold_velocity)
                elif not self.dashboard.enabled:
                    rospy.loginfo_throttle(1.0, "Climb FSM %s source=%s: holding",
                                           self.fsm_state, source)
                self.rate.sleep()
        finally:
            self.publish_zero_burst()


def main():
    args = parse_args()
    rospy.init_node("tower_profile_velocity_climb")
    TowerProfileVelocityClimb(args).run()


if __name__ == "__main__":
    main()
