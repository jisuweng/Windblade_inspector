#!/usr/bin/env python3
"""Fly a front-to-back inspection route around each turbine blade."""

import argparse
import math
import os
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import JointState
from std_msgs.msg import String


REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
DEFAULT_URDF = os.path.join(
    REPO_ROOT,
    "src",
    "fans_model",
    "wind_generator_description",
    "urdf",
    "wind_generator.xacro",
)


def parse_args():
    parser = argparse.ArgumentParser(description="Demo flight: one blade-outline loop per blade.")
    parser.add_argument("--vehicle", default="iris_0")
    parser.add_argument("--odom-topic", default="/wtb/odom")
    parser.add_argument("--vel-topic", default=None)
    parser.add_argument("--urdf", default=DEFAULT_URDF)
    parser.add_argument("--model-frame", default="world")
    parser.add_argument("--model-x", type=float, default=0.0)
    parser.add_argument("--model-y", type=float, default=0.0)
    parser.add_argument("--model-z", type=float, default=0.0)
    parser.add_argument("--model-yaw-deg", type=float, default=0.0)
    parser.add_argument("--blade-angle-deg", type=float, default=None)
    parser.add_argument("--blade-angle-rad", type=float, default=None)
    parser.add_argument("--joint-state-topic", default="/joint_states")
    parser.add_argument("--joint-name", default="fans_joint")
    parser.add_argument("--joint-state-timeout", type=float, default=1.0)
    parser.add_argument("--no-current-blade-angle", action="store_true")
    parser.add_argument("--blade-count", type=int, default=3)
    parser.add_argument("--blade-root-fraction", type=float, default=0.18)
    parser.add_argument("--blade-tip-fraction", type=float, default=0.94)
    parser.add_argument("--stand-off", type=float, default=14.0)
    parser.add_argument("--hub-stand-off", type=float, default=None)
    parser.add_argument("--side-offset", type=float, default=8.0)
    parser.add_argument("--speed", "--inspection-speed", dest="speed", type=float, default=1.2)
    parser.add_argument("--transition-speed", type=float, default=1.5)
    parser.add_argument("--hub-speed", type=float, default=None)
    parser.add_argument("--return-speed", type=float, default=1.2)
    parser.add_argument("--clockwise", action="store_true")
    parser.add_argument("--rate", type=float, default=30.0)
    parser.add_argument("--kp", type=float, default=0.45)
    parser.add_argument("--yaw-kp", type=float, default=1.2)
    parser.add_argument("--max-speed", type=float, default=2.2)
    parser.add_argument("--max-yaw-rate", type=float, default=0.8)
    parser.add_argument("--transition-deadband", type=float, default=0.8)
    parser.add_argument("--transition-timeout", type=float, default=45.0)
    parser.add_argument("--hub-deadband", type=float, default=0.8)
    parser.add_argument("--hub-timeout", type=float, default=90.0)
    parser.add_argument("--return-deadband", type=float, default=0.8)
    parser.add_argument("--return-timeout", type=float, default=90.0)
    parser.add_argument("--subscriber-timeout", type=float, default=5.0)
    parser.add_argument("--entry-samples", type=int, default=360)
    parser.add_argument("--path-sample-step", type=float, default=1.0)
    parser.add_argument("--path-lookahead-distance", type=float, default=1.2)
    parser.add_argument("--plan-topic", default="/wtb/blade_inspection_plan")
    parser.add_argument("--actual-path-topic", default="/wtb/blade_inspection_actual_path")
    parser.add_argument("--actual-path-min-distance", type=float, default=0.4)
    parser.add_argument("--no-path-publish", action="store_true")
    parser.add_argument("--allow-missing-tf", action="store_true")
    parser.add_argument("--no-hub-approach", action="store_true")
    parser.add_argument("--no-back-return", action="store_true")
    parser.add_argument("--no-return-home", action="store_true")
    parser.add_argument("--no-spiral-descend", action="store_true")
    parser.add_argument("--spiral-radius", type=float, default=14.0)
    parser.add_argument("--spiral-bottom-z", type=float, default=3.0)
    parser.add_argument("--spiral-tangent-speed", type=float, default=1.8)
    parser.add_argument("--spiral-descend-speed", type=float, default=0.8)
    parser.add_argument("--spiral-min-turns", type=float, default=5.0)
    parser.add_argument("--spiral-timeout", type=float, default=420.0)
    parser.add_argument("--spiral-clockwise", action="store_true")
    parser.add_argument("--no-auto-land", action="store_true")
    parser.add_argument("--land-cmd-topic", default=None)
    parser.add_argument("--land-command", default="AUTO.LAND")
    parser.add_argument("--land-repeat", type=int, default=5)
    parser.add_argument("--land-repeat-interval", type=float, default=0.2)
    parser.add_argument("--land-subscriber-timeout", type=float, default=3.0)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--no-zero-on-exit", action="store_true")
    return parser.parse_args()


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def wrap_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def unit(vec):
    arr = np.asarray(vec, dtype=float)
    norm = np.linalg.norm(arr)
    if norm < 1e-9:
        raise ValueError("Cannot normalize near-zero vector")
    return arr / norm


def limit_vector(vec, limit):
    norm = np.linalg.norm(vec)
    if norm > limit > 0.0:
        return vec * (limit / norm)
    return vec


def parse_vector(raw):
    if raw is None:
        return np.zeros(3)
    values = [float(item) for item in raw.split()]
    if len(values) != 3:
        raise ValueError("Expected 3 values, got {!r}".format(raw))
    return np.array(values, dtype=float)


def parse_origin(element):
    origin = element.find("origin")
    if origin is None:
        return np.zeros(3), np.zeros(3)
    return parse_vector(origin.get("xyz")), parse_vector(origin.get("rpy"))


def rpy_to_matrix(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def make_transform(xyz, rpy):
    transform = np.eye(4)
    transform[:3, :3] = rpy_to_matrix(rpy)
    transform[:3, 3] = xyz
    return transform


def rotation_about_z(angle):
    c = math.cos(angle)
    s = math.sin(angle)
    transform = np.eye(4)
    transform[:3, :3] = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return transform


def quaternion_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        return np.eye(3)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ]
    )


def transform_from_ros(tf_msg):
    transform = np.eye(4)
    transform[:3, :3] = quaternion_to_matrix(tf_msg.transform.rotation)
    t = tf_msg.transform.translation
    transform[:3, 3] = np.array([t.x, t.y, t.z], dtype=float)
    return transform


def transform_point(transform, point):
    vec = np.ones(4)
    vec[:3] = point
    return (transform @ vec)[:3]


def transform_vector(transform, vector):
    return transform[:3, :3] @ vector


def joint_transform(robot, joint_name):
    joint = robot.find("./joint[@name='{}']".format(joint_name))
    if joint is None:
        raise ValueError("Joint not found in URDF: {}".format(joint_name))
    xyz, rpy = parse_origin(joint)
    return make_transform(xyz, rpy)


def resolve_mesh_path(filename, urdf_dir):
    path = filename.replace("file://", "").strip()
    if not os.path.isabs(path):
        path = os.path.join(urdf_dir, path)
    return os.path.abspath(os.path.expanduser(path))


def load_binary_stl_vertices(path):
    with open(path, "rb") as handle:
        handle.read(80)
        count_bytes = handle.read(4)
        if len(count_bytes) != 4:
            raise ValueError("Not a binary STL: {}".format(path))
        triangle_count = struct.unpack("<I", count_bytes)[0]
        if os.path.getsize(path) != 84 + triangle_count * 50:
            raise ValueError("Unexpected STL size: {}".format(path))
        vertices = []
        for _ in range(triangle_count):
            values = struct.unpack("<12fH", handle.read(50))
            vertices.extend((values[3:6], values[6:9], values[9:12]))
    return np.asarray(vertices, dtype=float)


def rotor_mesh_path(robot, urdf_dir):
    link = robot.find("./link[@name='wind_generator_rotor_link']")
    if link is None:
        raise ValueError("wind_generator_rotor_link not found")
    mesh = link.find("./visual/geometry/mesh")
    if mesh is None or not mesh.get("filename"):
        raise ValueError("Rotor mesh not found")
    return resolve_mesh_path(mesh.get("filename"), urdf_dir)


def current_blade_angle(args):
    if args.blade_angle_rad is not None:
        return float(args.blade_angle_rad)
    if args.blade_angle_deg is not None:
        return math.radians(float(args.blade_angle_deg))
    if args.no_current_blade_angle:
        return 0.0
    try:
        msg = rospy.wait_for_message(
            args.joint_state_topic,
            JointState,
            timeout=max(args.joint_state_timeout, 0.05),
        )
    except rospy.ROSException:
        rospy.logwarn(
            "No joint state from %s within %.2fs; using blade angle 0. Use --blade-angle-deg to override.",
            args.joint_state_topic,
            args.joint_state_timeout,
        )
        return 0.0
    try:
        index = list(msg.name).index(args.joint_name)
    except ValueError:
        rospy.logwarn("Joint %s not found in %s; using blade angle 0", args.joint_name, args.joint_state_topic)
        return 0.0
    if index >= len(msg.position):
        rospy.logwarn("Joint %s has no position value; using blade angle 0", args.joint_name)
        return 0.0
    angle = float(msg.position[index])
    rospy.loginfo("Using current %s angle: %.3f rad (%.1f deg)", args.joint_name, angle, math.degrees(angle))
    return angle


def angle_delta(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def circular_mean(angles):
    return math.atan2(np.sin(angles).mean(), np.cos(angles).mean())


def cluster_blade_angles(rotor_points, blade_count):
    radial = np.linalg.norm(rotor_points[:, :2], axis=1)
    max_radius = radial.max()
    selected = rotor_points[radial > max_radius * 0.75]
    angles = np.arctan2(selected[:, 1], selected[:, 0])

    bins = np.linspace(-math.pi, math.pi, 73)
    hist, edges = np.histogram(angles, bins=bins)
    centers = []
    for idx in np.argsort(hist)[::-1]:
        if hist[idx] == 0:
            break
        candidate = 0.5 * (edges[idx] + edges[idx + 1])
        if all(abs(angle_delta(candidate, center)) > math.radians(35.0) for center in centers):
            centers.append(candidate)
        if len(centers) == blade_count:
            break
    if len(centers) < blade_count:
        centers = [2.0 * math.pi * i / blade_count for i in range(blade_count)]
    centers = np.asarray(centers[:blade_count], dtype=float)

    for _ in range(16):
        deltas = np.abs(
            np.arctan2(
                np.sin(angles[:, None] - centers[None, :]),
                np.cos(angles[:, None] - centers[None, :]),
            )
        )
        labels = np.argmin(deltas, axis=1)
        updated = centers.copy()
        for label in range(blade_count):
            group = angles[labels == label]
            if len(group):
                updated[label] = circular_mean(group)
        if max(abs(angle_delta(a, b)) for a, b in zip(updated, centers)) < 1e-5:
            centers = updated
            break
        centers = updated
    return centers


def load_blade_orbits(args, blade_angle):
    urdf_path = os.path.abspath(os.path.expanduser(args.urdf))
    urdf_dir = os.path.dirname(urdf_path)
    robot = ET.parse(urdf_path).getroot()
    rotor_points = load_binary_stl_vertices(rotor_mesh_path(robot, urdf_dir))

    spawn_transform = make_transform(
        np.array([args.model_x, args.model_y, args.model_z], dtype=float),
        np.array([0.0, 0.0, math.radians(args.model_yaw_deg)], dtype=float),
    )
    rotor_transform = (
        spawn_transform
        @ joint_transform(robot, "base_joint")
        @ joint_transform(robot, "fans_joint")
        @ rotation_about_z(blade_angle)
    )

    hub = rotor_transform[:3, 3]
    rotor_front = unit(rotor_transform[:3, :3] @ np.array([0.0, 0.0, 1.0]))
    if rotor_front[1] > 0.0:
        rotor_front = -rotor_front
    blade_radius = float(np.linalg.norm(rotor_points[:, :2], axis=1).max())
    root_radius = blade_radius * clamp(args.blade_root_fraction, 0.02, 0.8)
    tip_radius = blade_radius * clamp(args.blade_tip_fraction, 0.1, 0.99)
    if tip_radius <= root_radius:
        tip_radius = min(blade_radius * 0.95, root_radius + 5.0)

    blades = []
    for angle in cluster_blade_angles(rotor_points, args.blade_count):
        local_dir = np.array([math.cos(angle), math.sin(angle), 0.0])
        blade_axis = unit(rotor_transform[:3, :3] @ local_dir)
        side = unit(np.cross(rotor_front, blade_axis))
        root = hub + blade_axis * root_radius
        tip = hub + blade_axis * tip_radius
        center = 0.5 * (root + tip)
        blades.append(
            {
                "hub": hub,
                "center": center,
                "root": root,
                "tip": tip,
                "axis": blade_axis,
                "front": rotor_front,
                "side": side,
            }
        )

    blades.sort(key=lambda blade: (-blade["axis"][2], -blade["axis"][0]))
    return hub, blade_radius, blades


def transform_blades(hub, blades, transform):
    transformed = []
    for blade in blades:
        transformed.append(
            {
                "hub": transform_point(transform, blade["hub"]),
                "center": transform_point(transform, blade["center"]),
                "root": transform_point(transform, blade["root"]),
                "tip": transform_point(transform, blade["tip"]),
                "axis": unit(transform_vector(transform, blade["axis"])),
                "front": unit(transform_vector(transform, blade["front"])),
                "side": unit(transform_vector(transform, blade["side"])),
            }
        )
    return transform_point(transform, hub), transformed


class BladeOrbitDemo:
    def __init__(self, args):
        self.args = args
        self.rate = rospy.Rate(max(args.rate, 1.0))
        self.vel_topic = args.vel_topic or "/xtdrone/{}/cmd_vel_enu".format(args.vehicle)
        self.land_cmd_topic = args.land_cmd_topic or "/xtdrone/{}/cmd".format(args.vehicle)
        self.odom = None
        self.odom_time = rospy.Time(0)
        self.actual_path = Path()
        self.actual_path.header.frame_id = ""
        self.odom_sub = rospy.Subscriber(args.odom_topic, Odometry, self.odom_cb, queue_size=1)
        self.vel_pub = rospy.Publisher(self.vel_topic, Twist, queue_size=1)
        self.land_cmd_pub = rospy.Publisher(self.land_cmd_topic, String, queue_size=3)
        self.plan_pub = None
        self.actual_path_pub = None
        if not args.no_path_publish:
            self.plan_pub = rospy.Publisher(args.plan_topic, Path, queue_size=1, latch=True)
            self.actual_path_pub = rospy.Publisher(args.actual_path_topic, Path, queue_size=1, latch=True)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

    def odom_cb(self, msg):
        self.odom = msg
        self.odom_time = rospy.Time.now()
        self.update_actual_path(msg)

    def update_actual_path(self, msg):
        if self.actual_path_pub is None:
            return
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose
        if not self.actual_path.poses:
            self.actual_path.header = pose.header
            self.actual_path.poses.append(pose)
        elif len(self.actual_path.poses) == 1:
            self.actual_path.header = pose.header
            self.actual_path.poses.append(pose)
        else:
            last_fixed = self.actual_path.poses[-2].pose.position
            cur = pose.pose.position
            distance = math.sqrt(
                (cur.x - last_fixed.x) ** 2
                + (cur.y - last_fixed.y) ** 2
                + (cur.z - last_fixed.z) ** 2
            )
            if distance >= abs(self.args.actual_path_min_distance):
                self.actual_path.header = pose.header
                self.actual_path.poses.append(pose)
            else:
                self.actual_path.header = pose.header
                self.actual_path.poses[-1] = pose
        self.actual_path_pub.publish(self.actual_path)

    def wait_for_odom(self):
        rospy.loginfo("Waiting for odom: %s", self.args.odom_topic)
        while not rospy.is_shutdown() and self.odom is None:
            self.rate.sleep()

    def wait_for_subscriber(self):
        if self.args.subscriber_timeout <= 0.0 or self.args.dry_run:
            return
        rospy.loginfo("Waiting for velocity subscriber: %s", self.vel_topic)
        start = rospy.Time.now()
        while not rospy.is_shutdown():
            if self.vel_pub.get_num_connections() > 0:
                return
            if (rospy.Time.now() - start).to_sec() > self.args.subscriber_timeout:
                rospy.logwarn("No subscriber on %s after timeout; publishing anyway", self.vel_topic)
                return
            self.rate.sleep()

    def wait_for_land_subscriber(self):
        if self.args.land_subscriber_timeout <= 0.0 or self.args.dry_run:
            return
        rospy.loginfo("Waiting for command subscriber: %s", self.land_cmd_topic)
        start = rospy.Time.now()
        while not rospy.is_shutdown():
            if self.land_cmd_pub.get_num_connections() > 0:
                return
            if (rospy.Time.now() - start).to_sec() > self.args.land_subscriber_timeout:
                rospy.logwarn("No subscriber on %s after timeout; sending land command anyway", self.land_cmd_topic)
                return
            self.rate.sleep()

    def model_to_control_transform(self):
        target_frame = self.odom.header.frame_id or self.args.model_frame
        source_frame = self.args.model_frame
        if target_frame == source_frame:
            return np.eye(4), target_frame
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                rospy.Time(0),
                rospy.Duration(1.0),
            )
            rospy.loginfo("Planning in %s frame using TF %s -> %s", target_frame, source_frame, target_frame)
            return transform_from_ros(tf_msg), target_frame
        except Exception as exc:
            if self.args.allow_missing_tf:
                rospy.logwarn(
                    "Could not transform model frame %s to odom frame %s: %s. Planning without frame transform.",
                    source_frame,
                    target_frame,
                    exc,
                )
                return np.eye(4), source_frame
            raise RuntimeError(
                "Could not transform model frame {} to odom frame {}: {}. "
                "Start wtb_mapping/initial_pose_frame, use --odom-topic /iris_0/mavros/vision_odom/odom, "
                "or pass --allow-missing-tf if the frames are already aligned.".format(
                    source_frame,
                    target_frame,
                    exc,
                )
            )

    def current_position(self):
        p = self.odom.pose.pose.position
        return np.array([p.x, p.y, p.z], dtype=float)

    def face_target_yaw_rate(self, target):
        p = self.odom.pose.pose.position
        yaw = yaw_from_quaternion(self.odom.pose.pose.orientation)
        target_yaw = math.atan2(target[1] - p.y, target[0] - p.x)
        return clamp(
            self.args.yaw_kp * wrap_angle(target_yaw - yaw),
            -abs(self.args.max_yaw_rate),
            abs(self.args.max_yaw_rate),
        )

    def publish_velocity(self, velocity, yaw_rate):
        cmd = Twist()
        cmd.linear.x = float(velocity[0])
        cmd.linear.y = float(velocity[1])
        cmd.linear.z = float(velocity[2])
        cmd.angular.z = float(yaw_rate)
        if not self.args.dry_run:
            self.vel_pub.publish(cmd)
        return cmd

    def pose_stamped(self, frame_id, point):
        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = frame_id
        pose.pose.position.x = float(point[0])
        pose.pose.position.y = float(point[1])
        pose.pose.position.z = float(point[2])
        pose.pose.orientation.w = 1.0
        return pose

    def surface_offsets(self, blade):
        radius = max(abs(self.args.stand_off), 0.1)
        side_radius = max(abs(self.args.side_offset), 0.1)
        return {
            "A": blade["front"] * radius - blade["side"] * side_radius,
            "B": -blade["front"] * radius + blade["side"] * side_radius,
        }

    def route_step_state(self, step, distance):
        kind = step["kind"]
        blade = step.get("blade")
        if kind == "face":
            offsets = self.surface_offsets(blade)
            offset = offsets[step["face"]]
            length = step["length"]
            s = clamp(distance, 0.0, length)
            if step["direction"] == "hub_to_tip":
                point = blade["hub"] + blade["axis"] * s
                tangent = blade["axis"]
            else:
                point = blade["tip"] - blade["axis"] * s
                tangent = -blade["axis"]
            return point, point + offset, tangent, length

        if kind == "tip_turn":
            offsets = self.surface_offsets(blade)
            start_offset = offsets["A"]
            turn_radius = float(np.linalg.norm(start_offset))
            length = math.pi * turn_radius
            s = clamp(distance, 0.0, length)
            if step["direction"] == "A_to_B":
                theta = s / turn_radius
                tangent = unit(-math.sin(theta) * start_offset + math.cos(theta) * blade["axis"] * turn_radius)
            else:
                theta = math.pi - s / turn_radius
                tangent = unit(math.sin(theta) * start_offset - math.cos(theta) * blade["axis"] * turn_radius)
            position = blade["tip"] + math.cos(theta) * start_offset + math.sin(theta) * blade["axis"] * turn_radius
            return blade["tip"], position, tangent, length

        if kind == "hub_arc":
            return self.hub_arc_state(step["hub"], step["start_offset"], step["end_offset"], distance)

        raise ValueError("Unknown route step kind: {}".format(kind))

    def hub_arc_state(self, hub, start_offset, end_offset, distance):
        start_len = float(np.linalg.norm(start_offset))
        end_len = float(np.linalg.norm(end_offset))
        if start_len < 1e-6 or end_len < 1e-6:
            total = max(float(np.linalg.norm(end_offset - start_offset)), 0.1)
            u = clamp(distance / total, 0.0, 1.0)
            position = hub + (1.0 - u) * start_offset + u * end_offset
            tangent = unit(end_offset - start_offset)
            return hub, position, tangent, total

        start_dir = start_offset / start_len
        end_dir = end_offset / end_len
        dot = clamp(float(np.dot(start_dir, end_dir)), -1.0, 1.0)
        angle = math.acos(dot)
        if np.linalg.norm(end_offset - start_offset) < 1e-6:
            tangent_vec = np.cross(start_dir, np.array([0.0, 0.0, 1.0]))
            if np.linalg.norm(tangent_vec) < 1e-6:
                tangent_vec = np.cross(start_dir, np.array([0.0, 1.0, 0.0]))
            tangent = unit(tangent_vec)
            return hub, hub + start_offset, tangent, 0.1
        total = max(angle * max(start_len, end_len) + abs(end_len - start_len), 0.1)
        u = clamp(distance / total, 0.0, 1.0)

        def offset_at(alpha):
            if angle < 1e-5:
                direction = unit((1.0 - alpha) * start_dir + alpha * end_dir)
            elif abs(math.sin(angle)) < 1e-5:
                perp = np.cross(start_dir, np.array([0.0, 0.0, 1.0]))
                if np.linalg.norm(perp) < 1e-6:
                    perp = np.cross(start_dir, np.array([0.0, 1.0, 0.0]))
                perp = unit(perp)
                direction = math.cos(math.pi * alpha) * start_dir + math.sin(math.pi * alpha) * perp
            else:
                denom = math.sin(angle)
                direction = (
                    math.sin((1.0 - alpha) * angle) * start_dir
                    + math.sin(alpha * angle) * end_dir
                ) / denom
            length = (1.0 - alpha) * start_len + alpha * end_len
            return direction * length

        offset = offset_at(u)
        next_offset = offset_at(min(1.0, u + 0.01))
        delta = next_offset - offset
        if np.linalg.norm(delta) < 1e-6:
            delta = end_offset - start_offset
        return hub, hub + offset, unit(delta), total

    def make_face_step(self, blade_index, blade, face, direction):
        length = float(np.linalg.norm(blade["tip"] - blade["hub"]))
        return {
            "kind": "face",
            "label": "{}{}".format(blade_index, face),
            "blade_index": blade_index,
            "blade": blade,
            "face": face,
            "direction": direction,
            "length": length,
        }

    def make_tip_turn_step(self, blade_index, blade, direction):
        return {
            "kind": "tip_turn",
            "label": "{} tip {}".format(blade_index, direction),
            "blade_index": blade_index,
            "blade": blade,
            "direction": direction,
        }

    def make_hub_arc_step(self, label, hub, start_offset, end_offset):
        return {
            "kind": "hub_arc",
            "label": label,
            "hub": hub,
            "start_offset": start_offset,
            "end_offset": end_offset,
        }

    def build_inspection_route(self, blades, hub_position):
        steps = []
        if len(blades) < 3:
            rospy.logwarn("Expected 3 blades, got %d; using available blades in order", len(blades))
        ordered = blades[:3]
        if not ordered:
            return steps

        offsets = [self.surface_offsets(blade) for blade in ordered]
        hub_offset = hub_position - ordered[0]["hub"]

        steps.append(self.make_hub_arc_step("hub center to 1A", ordered[0]["hub"], hub_offset, offsets[0]["A"]))
        steps.append(self.make_face_step(1, ordered[0], "A", "hub_to_tip"))
        steps.append(self.make_tip_turn_step(1, ordered[0], "A_to_B"))
        steps.append(self.make_face_step(1, ordered[0], "B", "tip_to_hub"))

        if len(ordered) >= 2:
            steps.append(self.make_hub_arc_step("hub arc 1B to 2B", ordered[0]["hub"], offsets[0]["B"], offsets[1]["B"]))
            steps.append(self.make_face_step(2, ordered[1], "B", "hub_to_tip"))
            steps.append(self.make_tip_turn_step(2, ordered[1], "B_to_A"))
            steps.append(self.make_face_step(2, ordered[1], "A", "tip_to_hub"))

        if len(ordered) >= 3:
            steps.append(self.make_hub_arc_step("hub arc 2A to 3A", ordered[1]["hub"], offsets[1]["A"], offsets[2]["A"]))
            steps.append(self.make_face_step(3, ordered[2], "A", "hub_to_tip"))
            steps.append(self.make_tip_turn_step(3, ordered[2], "A_to_B"))
            steps.append(self.make_face_step(3, ordered[2], "B", "tip_to_hub"))

        last_blade = ordered[min(len(ordered), 3) - 1]
        last_offsets = self.surface_offsets(last_blade)
        last_face = "B" if len(ordered) != 2 else "A"
        steps.append(
            self.make_hub_arc_step(
                "hub center",
                last_blade["hub"],
                last_offsets[last_face],
                hub_position - last_blade["hub"],
            )
        )
        return steps

    def spiral_start_position(self, tower_center, from_position):
        radius = max(abs(self.args.spiral_radius), abs(self.args.stand_off), 1.0)
        radial = np.array(
            [
                from_position[0] - tower_center[0],
                from_position[1] - tower_center[1],
            ],
            dtype=float,
        )
        radial_norm = float(np.linalg.norm(radial))
        if radial_norm < 1e-6:
            radial = np.array([1.0, 0.0], dtype=float)
            radial_norm = 1.0
        radial = radial / radial_norm
        return np.array(
            [
                tower_center[0] + radial[0] * radius,
                tower_center[1] + radial[1] * radius,
                from_position[2],
            ],
            dtype=float,
        )

    def tower_spiral_setup(self, tower_center, from_position):
        start = self.spiral_start_position(tower_center, from_position)
        radius = float(np.linalg.norm(start[:2] - tower_center[:2]))
        start_z = float(start[2])
        bottom_z = min(float(self.args.spiral_bottom_z), start_z)
        height = max(start_z - bottom_z, 0.0)
        tangent_speed = max(abs(self.args.spiral_tangent_speed), 0.1)
        descend_speed = max(abs(self.args.spiral_descend_speed), 0.05)
        angular_rate = tangent_speed / max(radius, 0.1)
        min_angle = max(abs(self.args.spiral_min_turns), 0.0) * 2.0 * math.pi
        natural_angle = angular_rate * (height / descend_speed) if height > 0.0 else 0.0
        angle_span = max(natural_angle, min_angle if height > 0.0 else 0.0)
        start_angle = math.atan2(start[1] - tower_center[1], start[0] - tower_center[0])
        direction = -1.0 if self.args.spiral_clockwise else 1.0
        return {
            "center": np.array(tower_center, dtype=float),
            "start": start,
            "radius": radius,
            "start_z": start_z,
            "bottom_z": bottom_z,
            "height": height,
            "angle_span": angle_span,
            "start_angle": start_angle,
            "direction": direction,
            "angular_rate": angular_rate,
            "tangent_speed": tangent_speed,
            "vertical_speed": height * angular_rate / angle_span if angle_span > 1e-6 else 0.0,
        }

    def tower_spiral_state(self, setup, angle_progress):
        if setup["angle_span"] <= 1e-6:
            return setup["start"], np.zeros(3), setup["center"]
        progress = clamp(angle_progress, 0.0, setup["angle_span"])
        ratio = progress / setup["angle_span"]
        angle = setup["start_angle"] + setup["direction"] * progress
        radius = setup["radius"]
        center = setup["center"]
        position = np.array(
            [
                center[0] + radius * math.cos(angle),
                center[1] + radius * math.sin(angle),
                setup["start_z"] - setup["height"] * ratio,
            ],
            dtype=float,
        )
        tangent = np.array(
            [
                -math.sin(angle) * setup["direction"],
                math.cos(angle) * setup["direction"],
                0.0,
            ],
            dtype=float,
        )
        look_at = np.array([center[0], center[1], position[2]], dtype=float)
        return position, tangent, look_at

    def append_tower_spiral_plan(self, path, frame_id, current, tower_center):
        setup = self.tower_spiral_setup(tower_center, current)
        if setup["height"] <= abs(self.args.transition_deadband):
            return current
        start = setup["start"]
        if np.linalg.norm(start - current) > 0.1:
            path.poses.append(self.pose_stamped(frame_id, current))
            path.poses.append(self.pose_stamped(frame_id, start))
        arc_length = setup["angle_span"] * setup["radius"]
        step = max(abs(self.args.path_sample_step), 0.2)
        sample_count = max(int(math.ceil(arc_length / step)), 24)
        final_position = start
        for i in range(sample_count + 1):
            progress = setup["angle_span"] * float(i) / float(sample_count)
            final_position, _, _ = self.tower_spiral_state(setup, progress)
            path.poses.append(self.pose_stamped(frame_id, final_position))
        return final_position

    def publish_plan_path(self, frame_id, steps, hub_position=None, spiral_center=None):
        if self.plan_pub is None:
            return
        path = Path()
        path.header.stamp = rospy.Time.now()
        path.header.frame_id = frame_id
        step = max(abs(self.args.path_sample_step), 0.2)
        current = self.current_position()
        if hub_position is not None and np.linalg.norm(hub_position - current) > 0.1:
            path.poses.append(self.pose_stamped(frame_id, current))
            path.poses.append(self.pose_stamped(frame_id, hub_position))
            current = hub_position
        for step_info in steps:
            _, start_point, _, total = self.route_step_state(step_info, 0.0)
            if np.linalg.norm(start_point - current) > 0.1:
                path.poses.append(self.pose_stamped(frame_id, current))
                path.poses.append(self.pose_stamped(frame_id, start_point))
            sample_count = max(int(math.ceil(total / step)), 12)
            for i in range(sample_count + 1):
                travel = total * float(i) / float(sample_count)
                _, target, _, _ = self.route_step_state(step_info, travel)
                path.poses.append(self.pose_stamped(frame_id, target))
            _, current, _, _ = self.route_step_state(step_info, total)
        if spiral_center is not None and not self.args.no_spiral_descend:
            current = self.append_tower_spiral_plan(path, frame_id, current, spiral_center)
        self.plan_pub.publish(path)
        rospy.loginfo("Published planned blade inspection path: %s (%d poses)", self.args.plan_topic, len(path.poses))

    def follow_route_step(self, step_info):
        label = step_info["label"]
        speed_limit = self.args.transition_speed if step_info["kind"] == "hub_arc" else self.args.speed
        speed = max(abs(speed_limit), 0.1)
        _, start_point, _, total = self.route_step_state(step_info, 0.0)
        if np.linalg.norm(start_point - self.current_position()) > abs(self.args.transition_deadband):
            look_at, _, _, _ = self.route_step_state(step_info, 0.0)
            self.move_to_point(
                "{} start".format(label),
                look_at,
                start_point,
                self.args.transition_speed,
                self.args.transition_timeout,
                self.args.transition_deadband,
            )

        travel = 0.0
        last_time = rospy.Time.now()
        lookahead = max(abs(self.args.path_lookahead_distance), abs(self.args.transition_deadband))
        rospy.loginfo("Route step %s: length=%.1f speed=%.1f", label, total, speed)
        while not rospy.is_shutdown() and travel < total:
            now = rospy.Time.now()
            dt = max((now - last_time).to_sec(), 0.0)
            last_time = now
            look_at, target, tangent, _ = self.route_step_state(step_info, travel)
            error = target - self.current_position()
            error_distance = float(np.linalg.norm(error))
            velocity = limit_vector(speed * tangent + self.args.kp * error, abs(self.args.max_speed))
            yaw_rate = self.face_target_yaw_rate(look_at)
            cmd = self.publish_velocity(velocity, yaw_rate)
            rospy.loginfo_throttle(
                0.5,
                "%s: travel=%.1f/%.1f err=%.2f target=(%.2f, %.2f, %.2f) vel=(%.2f, %.2f, %.2f)",
                label,
                travel,
                total,
                error_distance,
                target[0],
                target[1],
                target[2],
                cmd.linear.x,
                cmd.linear.y,
                cmd.linear.z,
            )
            if error_distance <= lookahead:
                travel = min(total, travel + speed * dt)
            self.rate.sleep()

        look_at, target, _, _ = self.route_step_state(step_info, total)
        self.move_to_point(
            "{} finish".format(label),
            look_at,
            target,
            self.args.transition_speed,
            self.args.transition_timeout,
            self.args.transition_deadband,
        )

    def follow_tower_spiral(self, tower_center, from_position):
        if self.args.no_spiral_descend:
            return
        setup = self.tower_spiral_setup(tower_center, from_position)
        if setup["height"] <= abs(self.args.transition_deadband):
            rospy.loginfo("Skip tower spiral descent: already near target altitude")
            return

        self.move_to_point(
            "tower spiral approach",
            tower_center,
            setup["start"],
            self.args.transition_speed,
            self.args.transition_timeout,
            self.args.transition_deadband,
        )

        progress = 0.0
        last_time = rospy.Time.now()
        start_time = last_time
        lookahead = max(abs(self.args.path_lookahead_distance), abs(self.args.transition_deadband))
        rospy.loginfo(
            "Tower spiral descent: radius=%.1f start_z=%.1f bottom_z=%.1f turns=%.2f tangent_speed=%.1f vertical_speed=%.2f",
            setup["radius"],
            setup["start_z"],
            setup["bottom_z"],
            setup["angle_span"] / (2.0 * math.pi) if setup["angle_span"] > 1e-6 else 0.0,
            setup["tangent_speed"],
            setup["vertical_speed"],
        )

        while not rospy.is_shutdown() and progress < setup["angle_span"]:
            now = rospy.Time.now()
            if self.args.spiral_timeout > 0.0 and (now - start_time).to_sec() > self.args.spiral_timeout:
                rospy.logwarn("tower spiral descent timeout; moving to final spiral point")
                break
            dt = max((now - last_time).to_sec(), 0.0)
            last_time = now

            target, tangent, look_at = self.tower_spiral_state(setup, progress)
            error = target - self.current_position()
            error_distance = float(np.linalg.norm(error))
            feedforward = setup["tangent_speed"] * tangent + np.array(
                [0.0, 0.0, -setup["vertical_speed"]],
                dtype=float,
            )
            velocity = limit_vector(feedforward + self.args.kp * error, abs(self.args.max_speed))
            yaw_rate = self.face_target_yaw_rate(look_at)
            cmd = self.publish_velocity(velocity, yaw_rate)
            rospy.loginfo_throttle(
                0.5,
                "tower spiral: progress=%.1f/%.1f err=%.2f target=(%.2f, %.2f, %.2f) vel=(%.2f, %.2f, %.2f)",
                progress,
                setup["angle_span"],
                error_distance,
                target[0],
                target[1],
                target[2],
                cmd.linear.x,
                cmd.linear.y,
                cmd.linear.z,
            )
            if error_distance <= lookahead:
                progress = min(setup["angle_span"], progress + setup["angular_rate"] * dt)
            self.rate.sleep()

        final_position, _, look_at = self.tower_spiral_state(setup, setup["angle_span"])
        self.move_to_point(
            "tower spiral finish",
            look_at,
            final_position,
            self.args.transition_speed,
            self.args.transition_timeout,
            self.args.transition_deadband,
        )

    def publish_zero_burst(self):
        if self.args.no_zero_on_exit or self.args.dry_run:
            return
        zero = Twist()
        for _ in range(12):
            self.vel_pub.publish(zero)
            rospy.sleep(0.03)

    def send_land_command(self):
        if self.args.no_auto_land:
            return
        self.wait_for_land_subscriber()
        msg = String()
        msg.data = self.args.land_command
        repeat = max(int(self.args.land_repeat), 1)
        interval = max(float(self.args.land_repeat_interval), 0.0)
        rospy.loginfo("Sending land command %s on %s", msg.data, self.land_cmd_topic)
        if self.args.dry_run:
            return
        for _ in range(repeat):
            self.land_cmd_pub.publish(msg)
            rospy.sleep(interval)

    def move_to_point(self, label, look_at, target, speed_limit, timeout, deadband):
        start_time = rospy.Time.now()
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            error = target - self.current_position()
            distance = float(np.linalg.norm(error))
            if distance <= abs(deadband):
                return True
            if timeout > 0.0:
                if (now - start_time).to_sec() >= timeout:
                    rospy.logwarn("%s timeout; continuing", label)
                    return False

            velocity = limit_vector(self.args.kp * error, min(abs(speed_limit), abs(self.args.max_speed)))
            yaw_rate = self.face_target_yaw_rate(look_at)
            cmd = self.publish_velocity(velocity, yaw_rate)
            rospy.loginfo_throttle(
                0.5,
                "%s: dist=%.2f vel=(%.2f, %.2f, %.2f)",
                label,
                distance,
                cmd.linear.x,
                cmd.linear.y,
                cmd.linear.z,
            )
            self.rate.sleep()
        return False

    def move_to_hub(self, hub, hub_position):
        speed = self.args.hub_speed if self.args.hub_speed is not None else self.args.transition_speed
        return self.move_to_point(
            "hub approach",
            hub,
            hub_position,
            speed,
            self.args.hub_timeout,
            self.args.hub_deadband,
        )

    def run(self):
        self.wait_for_odom()
        blade_angle = current_blade_angle(self.args)
        hub, blade_radius, blades = load_blade_orbits(self.args, blade_angle)
        model_to_control, frame_id = self.model_to_control_transform()
        hub, blades = transform_blades(hub, blades, model_to_control)
        rospy.loginfo(
            "Loaded %d blades from model. hub=(%.2f, %.2f, %.2f), blade_radius=%.2f, plan_frame=%s",
            len(blades),
            hub[0],
            hub[1],
            hub[2],
            blade_radius,
            frame_id,
        )
        self.wait_for_subscriber()

        hub_front = blades[0]["front"] if blades else np.array([0.0, -1.0, 0.0])
        hub_stand_off = (
            abs(self.args.hub_stand_off)
            if self.args.hub_stand_off is not None
            else abs(self.args.stand_off)
        )
        safe_hub_position = hub + hub_front * hub_stand_off
        hub_position = None if self.args.no_hub_approach else safe_hub_position
        route_steps = self.build_inspection_route(blades, safe_hub_position)

        self.publish_plan_path(
            frame_id,
            route_steps,
            hub_position,
            hub,
        )

        try:
            if hub_position is not None:
                rospy.loginfo(
                    "Flying to hub observation point: (%.2f, %.2f, %.2f)",
                    hub_position[0],
                    hub_position[1],
                    hub_position[2],
                )
                self.move_to_hub(hub, hub_position)
            for step_info in route_steps:
                self.follow_route_step(step_info)
            rospy.loginfo(
                "Inspection route finished at hub observation point: (%.2f, %.2f, %.2f)",
                safe_hub_position[0],
                safe_hub_position[1],
                safe_hub_position[2],
            )
            self.move_to_hub(hub, safe_hub_position)
            self.follow_tower_spiral(hub, safe_hub_position)
            self.publish_zero_burst()
            self.send_land_command()
        finally:
            self.publish_zero_burst()


def main():
    args = parse_args()
    rospy.init_node("model_orbit_once")
    try:
        BladeOrbitDemo(args).run()
    except (OSError, ValueError, RuntimeError, ET.ParseError) as exc:
        rospy.logerr("%s", exc)
        sys.exit(1)


if __name__ == "__main__":
    main()
