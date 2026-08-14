#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""指定单叶片的论文式前缘巡检测试节点。

这个脚本刻意不依赖新 Catkin 包，可以直接从工作空间运行。模型真值只用于
确定轮毂、风轮法向、叶片编号和初始方向；进入 LEADING_EDGE_TRACK 后，控制
点和展向只能由实时点云更新。

推荐使用顺序：

  1. python3 scripts/leading_edge_inspection_test.py --self-test
  2. python3 scripts/leading_edge_inspection_test.py --blade-index 1 \
       --blade-angle-deg 0
  3. 确认 RViz 预览无误、上一速度控制器已停止后，追加 --execute

默认模式绝不会发布非零速度。--execute 模式发现输入失效、距离过近或存在
第二个速度发布者时进入 ABORT_HOLD，并持续发布零速度。
"""

import argparse
from collections import deque
from dataclasses import dataclass
import math
import os
import struct
import sys
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np

import rosgraph
import rospy
import rospkg
import sensor_msgs.point_cloud2 as pc2
import tf2_ros
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, PointStamped, Twist, Vector3Stamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


EPS = 1.0e-9
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(SCRIPT_DIR)
DEFAULT_URDF = os.path.join(
    REPO_ROOT,
    "src",
    "fans_model",
    "wind_generator_description",
    "urdf",
    "wind_generator.xacro",
)


def clamp(value, lower, upper):
    return max(lower, min(upper, float(value)))


def unit(vector):
    value = np.asarray(vector, dtype=np.float64)
    norm = float(np.linalg.norm(value))
    if not np.all(np.isfinite(value)) or not math.isfinite(norm) or norm <= EPS:
        return None
    return value / norm


def wrap_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def angle_between(first, second):
    a = unit(first)
    b = unit(second)
    if a is None or b is None:
        return float("inf")
    return math.degrees(math.acos(clamp(float(np.dot(a, b)), -1.0, 1.0)))


def rpy_matrix(rpy):
    roll, pitch, yaw = (float(value) for value in rpy)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.asarray(((1.0, 0.0, 0.0), (0.0, cr, -sr), (0.0, sr, cr)))
    ry = np.asarray(((cp, 0.0, sp), (0.0, 1.0, 0.0), (-sp, 0.0, cp)))
    rz = np.asarray(((cy, -sy, 0.0), (sy, cy, 0.0), (0.0, 0.0, 1.0)))
    return rz @ ry @ rx


def transform_matrix(xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)):
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = rpy_matrix(rpy)
    result[:3, 3] = np.asarray(xyz, dtype=np.float64)
    return result


def axis_angle_matrix(axis, angle):
    direction = unit(axis)
    if direction is None:
        raise ValueError("rotation axis is degenerate")
    x, y, z = direction
    c, s = math.cos(float(angle)), math.sin(float(angle))
    one_c = 1.0 - c
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = np.asarray((
        (c + x * x * one_c, x * y * one_c - z * s, x * z * one_c + y * s),
        (y * x * one_c + z * s, c + y * y * one_c, y * z * one_c - x * s),
        (z * x * one_c - y * s, z * y * one_c + x * s, c + z * z * one_c),
    ))
    return result


def quaternion_matrix(quaternion):
    values = np.asarray(quaternion, dtype=np.float64)
    norm = float(np.linalg.norm(values))
    if not np.all(np.isfinite(values)) or norm <= EPS:
        raise ValueError("invalid quaternion")
    x, y, z, w = values / norm
    return np.asarray((
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
         2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z),
         2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
         1.0 - 2.0 * (x * x + y * y)),
    ))


def transform_from_ros(message):
    result = np.eye(4, dtype=np.float64)
    translation = message.transform.translation
    rotation = message.transform.rotation
    result[:3, :3] = quaternion_matrix((rotation.x, rotation.y, rotation.z, rotation.w))
    result[:3, 3] = np.asarray((translation.x, translation.y, translation.z))
    return result


def transform_point(transform, point):
    value = np.ones(4, dtype=np.float64)
    value[:3] = np.asarray(point, dtype=np.float64)
    return (np.asarray(transform, dtype=np.float64) @ value)[:3]


def transform_vector(transform, vector):
    return np.asarray(transform, dtype=np.float64)[:3, :3] @ np.asarray(
        vector, dtype=np.float64)


def limit_vector(vector, maximum):
    value = np.asarray(vector, dtype=np.float64)
    norm = float(np.linalg.norm(value))
    if maximum > 0.0 and norm > float(maximum):
        return value * (float(maximum) / norm)
    return value


def yaw_from_quaternion(quaternion):
    values = np.asarray(
        (quaternion.x, quaternion.y, quaternion.z, quaternion.w),
        dtype=np.float64,
    )
    norm = float(np.linalg.norm(values))
    if not np.all(np.isfinite(values)) or norm <= EPS:
        return float("nan")
    x, y, z, w = values / norm
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


def point_message(value):
    return Point(float(value[0]), float(value[1]), float(value[2]))


def normalize_frame(frame):
    return str(frame or "").lstrip("/")


def finite_pose(pose):
    values = np.asarray((
        pose.position.x, pose.position.y, pose.position.z,
        pose.orientation.x, pose.orientation.y,
        pose.orientation.z, pose.orientation.w,
    ), dtype=np.float64)
    return bool(np.all(np.isfinite(values)) and
                float(np.linalg.norm(values[3:])) > EPS)


def parse_triplet(text, default):
    if not text:
        return np.asarray(default, dtype=np.float64)
    values = [float(item) for item in text.split()]
    if len(values) != 3:
        raise ValueError("expected three values, got %r" % text)
    return np.asarray(values, dtype=np.float64)


def origin_transform(element):
    origin = element.find("origin")
    if origin is None:
        return np.eye(4, dtype=np.float64)
    xyz = parse_triplet(origin.get("xyz"), (0.0, 0.0, 0.0))
    rpy = parse_triplet(origin.get("rpy"), (0.0, 0.0, 0.0))
    return transform_matrix(xyz, rpy)


def joint_chain_transform(robot, root_link, target_parent):
    by_child = {}
    for joint in robot.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is not None and child is not None:
            by_child[child.get("link")] = (parent.get("link"), joint)
    chain = []
    link = target_parent
    visited = set()
    while link != root_link:
        if link in visited or link not in by_child:
            raise ValueError("cannot resolve URDF chain %s -> %s" %
                             (root_link, target_parent))
        visited.add(link)
        parent_link, joint = by_child[link]
        chain.append(joint)
        link = parent_link
    result = np.eye(4, dtype=np.float64)
    for joint in reversed(chain):
        result = result @ origin_transform(joint)
    return result


def resolve_mesh_path(filename, urdf_dir):
    if filename.startswith("package://"):
        package_and_path = filename[len("package://"):].split("/", 1)
        if len(package_and_path) != 2:
            raise ValueError("invalid package mesh URI: %s" % filename)
        root = rospkg.RosPack().get_path(package_and_path[0])
        return os.path.join(root, package_and_path[1])
    if filename.startswith("file://"):
        filename = filename[len("file://"):]
    if not os.path.isabs(filename):
        filename = os.path.join(urdf_dir, filename)
    return os.path.abspath(filename)


def load_stl_vertices(path):
    with open(path, "rb") as stream:
        raw = stream.read()
    if len(raw) >= 84:
        triangle_count = struct.unpack_from("<I", raw, 80)[0]
        if 84 + triangle_count * 50 == len(raw):
            vertices = np.empty((triangle_count * 3, 3), dtype=np.float64)
            offset = 84
            for triangle in range(triangle_count):
                values = struct.unpack_from("<12fH", raw, offset)
                vertices[3 * triangle:3 * triangle + 3] = np.asarray(
                    values[3:12]).reshape(3, 3)
                offset += 50
            return vertices
    vertices = []
    for line in raw.decode("utf-8", errors="ignore").splitlines():
        fields = line.strip().split()
        if len(fields) == 4 and fields[0].lower() == "vertex":
            vertices.append(tuple(float(value) for value in fields[1:]))
    if not vertices:
        raise ValueError("STL contains no vertices: %s" % path)
    return np.asarray(vertices, dtype=np.float64)


def circular_mean(angles):
    return math.atan2(float(np.mean(np.sin(angles))),
                      float(np.mean(np.cos(angles))))


def cluster_blade_phases(vertices):
    points = np.asarray(vertices, dtype=np.float64)
    radii = np.linalg.norm(points[:, :2], axis=1)
    rotor_radius = float(np.max(radii))
    angles = np.arctan2(
        points[radii >= max(1.0, 0.20 * rotor_radius), 1],
        points[radii >= max(1.0, 0.20 * rotor_radius), 0],
    )
    if angles.size < 30:
        raise ValueError("rotor mesh has too few outboard vertices")
    centers = np.asarray((0.0, 2.0 * math.pi / 3.0, 4.0 * math.pi / 3.0))
    for _ in range(50):
        delta = np.angle(np.exp(1j * (angles[:, None] - centers[None, :])))
        labels = np.argmin(np.abs(delta), axis=1)
        updated = centers.copy()
        for label in range(3):
            group = angles[labels == label]
            if group.size:
                updated[label] = circular_mean(group)
        change = np.max(np.abs(np.angle(np.exp(1j * (updated - centers)))))
        centers = updated
        if change < 1.0e-7:
            break
    return centers, rotor_radius


@dataclass
class ManualRotorGeometry:
    hub: np.ndarray
    rotor_normal: np.ndarray
    blade_directions: tuple
    selected_direction: np.ndarray
    root: np.ndarray
    nominal_tip: np.ndarray
    rotor_radius: float
    root_radius: float
    tip_radius: float

    def transformed(self, transform):
        return ManualRotorGeometry(
            hub=transform_point(transform, self.hub),
            rotor_normal=unit(transform_vector(transform, self.rotor_normal)),
            blade_directions=tuple(
                unit(transform_vector(transform, item))
                for item in self.blade_directions),
            selected_direction=unit(
                transform_vector(transform, self.selected_direction)),
            root=transform_point(transform, self.root),
            nominal_tip=transform_point(transform, self.nominal_tip),
            rotor_radius=self.rotor_radius,
            root_radius=self.root_radius,
            tip_radius=self.tip_radius,
        )


def load_urdf_xml(path):
    try:
        import xacro
        return xacro.process_file(path).toxml()
    except Exception:
        with open(path, "r", encoding="utf-8") as stream:
            return stream.read()


def build_manual_geometry(urdf_path, blade_index, blade_angle_rad,
                          model_transform, rotor_radius, root_radius,
                          tip_fraction, joint_name="fans_joint"):
    if blade_index not in (1, 2, 3):
        raise ValueError("blade_index must be 1, 2 or 3")
    xml = load_urdf_xml(urdf_path)
    robot = ET.fromstring(xml)
    joint = next((item for item in robot.findall("joint")
                  if item.get("name") == joint_name), None)
    if joint is None:
        raise ValueError("URDF joint not found: %s" % joint_name)
    parent = joint.find("parent")
    child = joint.find("child")
    if parent is None or child is None:
        raise ValueError("joint has no parent/child: %s" % joint_name)
    axis_element = joint.find("axis")
    axis = parse_triplet(
        axis_element.get("xyz") if axis_element is not None else None,
        (0.0, 0.0, 1.0),
    )
    roots = {link.get("name") for link in robot.findall("link")}
    child_links = {
        item.find("child").get("link")
        for item in robot.findall("joint") if item.find("child") is not None
    }
    root_candidates = roots - child_links
    root_link = "wind_generator_world" if "wind_generator_world" in roots else next(
        iter(root_candidates))
    model_to_joint = (np.asarray(model_transform, dtype=np.float64) @
                      joint_chain_transform(robot, root_link, parent.get("link")) @
                      origin_transform(joint))
    rotor_link = next((item for item in robot.findall("link")
                       if item.get("name") == child.get("link")), None)
    if rotor_link is None:
        raise ValueError("rotor link is missing")
    mesh = rotor_link.find("visual/geometry/mesh")
    if mesh is None or not mesh.get("filename"):
        raise ValueError("rotor link has no visual mesh")
    vertices = load_stl_vertices(resolve_mesh_path(
        mesh.get("filename"), os.path.dirname(os.path.abspath(urdf_path))))
    phases, measured_radius = cluster_blade_phases(vertices)
    radius = measured_radius if rotor_radius <= 0.0 else float(rotor_radius)
    root_radius = float(root_radius)
    tip_radius = clamp(tip_fraction, 0.1, 1.0) * radius
    if root_radius < 0.0 or root_radius >= tip_radius:
        raise ValueError("invalid root/tip radii")
    normal = unit(transform_vector(model_to_joint, axis))
    gravity = np.asarray((0.0, 0.0, 1.0))
    gravity_in_plane = unit(gravity - np.dot(gravity, normal) * normal)
    if normal is None or gravity_in_plane is None:
        raise ValueError("cannot construct rotor plane")
    local_phases = [np.asarray((math.cos(value), math.sin(value), 0.0))
                    for value in phases]
    zero_world = [unit(transform_vector(model_to_joint, item))
                  for item in local_phases]
    blade1_local = local_phases[int(np.argmax(
        [np.dot(item, gravity_in_plane) for item in zero_world]))]
    angle_rotation = axis_angle_matrix(axis, blade_angle_rad)
    directions = []
    for index in range(3):
        physical_rotation = axis_angle_matrix(axis, index * 2.0 * math.pi / 3.0)
        local = transform_vector(angle_rotation @ physical_rotation, blade1_local)
        directions.append(unit(transform_vector(model_to_joint, local)))
    selected = directions[blade_index - 1]
    hub = model_to_joint[:3, 3].copy()
    return ManualRotorGeometry(
        hub=hub,
        rotor_normal=normal,
        blade_directions=tuple(directions),
        selected_direction=selected,
        root=hub + root_radius * selected,
        nominal_tip=hub + tip_radius * selected,
        rotor_radius=radius,
        root_radius=root_radius,
        tip_radius=tip_radius,
    )


def voxel_downsample(points, leaf_size):
    values = np.asarray(points, dtype=np.float64)
    if values.size == 0:
        return np.empty((0, 3), dtype=np.float64)
    values = values[np.all(np.isfinite(values), axis=1)]
    if values.size == 0 or leaf_size <= 0.0:
        return values.copy()
    keys = np.floor(values / float(leaf_size)).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return values[np.sort(first)]


@dataclass
class BladeLineEstimate:
    line_point: np.ndarray
    direction: np.ndarray
    coarse_control: np.ndarray
    refined_control: np.ndarray
    inlier_count: int
    refinement_count: int
    residual: float


def fit_line_ransac(points, reference_direction, query_position,
                    iterations=120, distance_threshold=1.0,
                    min_inliers=30, max_direction_angle_deg=20.0,
                    refinement_radius=1.5, rng=None):
    values = np.asarray(points, dtype=np.float64)
    values = values[np.all(np.isfinite(values), axis=1)]
    reference = unit(reference_direction)
    query = np.asarray(query_position, dtype=np.float64)
    if reference is None or values.shape[0] < max(2, int(min_inliers)):
        return None
    random = np.random.RandomState(0) if rng is None else rng
    cosine_limit = math.cos(math.radians(float(max_direction_angle_deg)))
    best_ids = None
    best_score = (-1, float("-inf"))
    for _ in range(max(1, int(iterations))):
        pair = random.choice(values.shape[0], 2, replace=False)
        direction = unit(values[pair[1]] - values[pair[0]])
        if direction is None:
            continue
        if np.dot(direction, reference) < 0.0:
            direction = -direction
        if np.dot(direction, reference) < cosine_limit:
            continue
        distances = np.linalg.norm(
            np.cross(values - values[pair[0]], direction), axis=1)
        ids = np.flatnonzero(distances <= float(distance_threshold))
        if ids.size < int(min_inliers):
            continue
        score = (int(ids.size), -float(np.median(distances[ids])))
        if score > best_score:
            best_score = score
            best_ids = ids
    if best_ids is None:
        return None
    inliers = values[best_ids]
    centroid = np.mean(inliers, axis=0)
    covariance = (inliers - centroid).T @ (inliers - centroid)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    direction = unit(eigenvectors[:, int(np.argmax(eigenvalues))])
    if direction is None:
        return None
    if np.dot(direction, reference) < 0.0:
        direction = -direction
    if np.dot(direction, reference) < cosine_limit:
        return None
    distances = np.linalg.norm(np.cross(values - centroid, direction), axis=1)
    ids = np.flatnonzero(distances <= float(distance_threshold))
    if ids.size < int(min_inliers):
        return None
    coarse = centroid + np.dot(query - centroid, direction) * direction
    refinement_ids = np.flatnonzero(
        np.linalg.norm(values - coarse, axis=1) <= float(refinement_radius))
    if refinement_ids.size < max(3, int(min_inliers) // 5):
        return None
    refined = np.mean(values[refinement_ids], axis=0)
    return BladeLineEstimate(
        line_point=centroid,
        direction=direction,
        coarse_control=coarse,
        refined_control=refined,
        inlier_count=int(ids.size),
        refinement_count=int(refinement_ids.size),
        residual=float(np.median(distances[ids])),
    )


def search_tip_in_cylinder(occupied_points, control_point, span_direction,
                           radius=2.5, forward_length=12.0,
                           minimum_forward=0.2):
    values = np.asarray(occupied_points, dtype=np.float64)
    if values.size == 0:
        return None, 0
    values = values[np.all(np.isfinite(values), axis=1)]
    direction = unit(span_direction)
    if values.size == 0 or direction is None:
        return None, 0
    relative = values - np.asarray(control_point, dtype=np.float64)
    axial = relative @ direction
    radial = np.linalg.norm(relative - axial[:, None] * direction, axis=1)
    ids = np.flatnonzero(
        (axial >= float(minimum_forward)) &
        (axial <= float(forward_length)) &
        (radial <= float(radius)))
    if ids.size == 0:
        return None, 0
    farthest = ids[int(np.argmax(axial[ids]))]
    return values[farthest].copy(), int(ids.size)


class PID:
    def __init__(self, kp, ki, kd, integral_limit=3.0):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.integral_limit = abs(float(integral_limit))
        self.integral = 0.0
        self.previous_error = None

    def reset(self):
        self.integral = 0.0
        self.previous_error = None

    def update(self, error, dt):
        error = float(error)
        dt = float(dt)
        derivative = 0.0
        if dt > EPS:
            self.integral = clamp(
                self.integral + error * dt,
                -self.integral_limit,
                self.integral_limit,
            )
            if self.previous_error is not None:
                derivative = (error - self.previous_error) / dt
        self.previous_error = error
        return self.kp * error + self.ki * self.integral + self.kd * derivative


@dataclass
class ServoCommand:
    velocity: np.ndarray
    span: np.ndarray
    chord: np.ndarray
    normal: np.ndarray
    chord_error: float
    normal_error: float
    distance: float


def compute_servo_command(drone_position, control_point, span_direction,
                          rotor_front, stand_off, inspection_speed,
                          chord_pid, normal_pid, dt,
                          correction_limit=0.5, total_speed_limit=1.2):
    position = np.asarray(drone_position, dtype=np.float64)
    control = np.asarray(control_point, dtype=np.float64)
    span = unit(span_direction)
    front = unit(rotor_front)
    if span is None or front is None:
        raise ValueError("servo basis contains a degenerate vector")
    chord = unit(front - np.dot(front, span) * span)
    if chord is None:
        raise ValueError("rotor front is parallel to blade span")
    normal = unit(np.cross(span, chord))
    if normal is None:
        raise ValueError("servo normal is degenerate")
    target = control + float(stand_off) * chord
    error = target - position
    chord_error = float(np.dot(error, chord))
    normal_error = float(np.dot(error, normal))
    chord_speed = clamp(chord_pid.update(chord_error, dt),
                        -abs(correction_limit), abs(correction_limit))
    normal_speed = clamp(normal_pid.update(normal_error, dt),
                         -abs(correction_limit), abs(correction_limit))
    velocity = (float(inspection_speed) * span + chord_speed * chord +
                normal_speed * normal)
    return ServoCommand(
        velocity=limit_vector(velocity, abs(total_speed_limit)),
        span=span,
        chord=chord,
        normal=normal,
        chord_error=chord_error,
        normal_error=normal_error,
        distance=float(np.linalg.norm(control - position)),
    )


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true",
                        help="运行离线几何/感知/控制测试后退出")
    parser.add_argument("--execute", action="store_true",
                        help="允许发布非零速度；不加时只做RViz预览")
    parser.add_argument("--vehicle", default="iris_0")
    parser.add_argument("--blade-index", type=int, choices=(1, 2, 3), default=1)
    parser.add_argument("--blade-angle-deg", type=float, default=0.0)
    parser.add_argument("--joint-name", default="fans_joint")
    parser.add_argument("--joint-state-topic", default="/joint_states")
    parser.add_argument("--angle-tolerance-deg", type=float, default=1.0)

    parser.add_argument("--urdf", default=DEFAULT_URDF)
    parser.add_argument("--model-frame", default="world")
    parser.add_argument("--model-x", type=float, default=0.0)
    parser.add_argument("--model-y", type=float, default=0.0)
    parser.add_argument("--model-z", type=float, default=0.0)
    parser.add_argument("--model-yaw-deg", type=float, default=0.0)
    parser.add_argument("--rotor-radius", type=float, default=42.4)
    parser.add_argument("--root-radius", type=float, default=7.6)
    parser.add_argument("--tip-fraction", type=float, default=0.94)

    parser.add_argument("--odom-topic", default="/wtb/odom")
    parser.add_argument("--cloud-topic", default="/wtb/current_cloud_world")
    parser.add_argument("--occupied-topic", default="/wtb/occupied_cloud")
    parser.add_argument("--vel-topic", default=None)
    parser.add_argument("--topic-prefix", default="/wtb/leading_edge")
    parser.add_argument("--rate", type=float, default=30.0)
    parser.add_argument("--perception-rate", type=float, default=5.0)

    parser.add_argument("--cloud-window", type=float, default=1.0)
    parser.add_argument("--voxel-size", type=float, default=0.20)
    parser.add_argument("--plane-half-depth", type=float, default=2.5)
    parser.add_argument("--blade-corridor-radius", type=float, default=4.0)
    parser.add_argument("--local-back", type=float, default=4.0)
    parser.add_argument("--local-forward", type=float, default=10.0)
    parser.add_argument("--local-radius", type=float, default=4.0)
    parser.add_argument("--ransac-iterations", type=int, default=120)
    parser.add_argument("--ransac-distance", type=float, default=1.0)
    parser.add_argument("--ransac-min-inliers", type=int, default=30)
    parser.add_argument("--direction-tolerance-deg", type=float, default=20.0)
    parser.add_argument("--refinement-radius", type=float, default=1.5)
    parser.add_argument("--geometry-alpha", type=float, default=0.35)
    parser.add_argument("--max-control-jump", type=float, default=2.0)
    parser.add_argument("--max-backtrack", type=float, default=0.5)
    parser.add_argument("--live-fit-confirmations", type=int, default=3)
    parser.add_argument("--path-spacing", type=float, default=0.5)

    parser.add_argument("--tip-search-radius", type=float, default=2.5)
    parser.add_argument("--tip-search-length", type=float, default=12.0)
    parser.add_argument("--tip-min-progress-ratio", type=float, default=0.70)
    parser.add_argument("--tip-empty-confirmations", type=int, default=5)
    parser.add_argument("--tip-hard-limit-ratio", type=float, default=1.05)

    parser.add_argument("--stand-off", type=float, default=15.0)
    parser.add_argument("--inspection-speed", type=float, default=1.0)
    parser.add_argument("--kp", type=float, default=0.35)
    parser.add_argument("--ki", type=float, default=0.0)
    parser.add_argument("--kd", type=float, default=0.08)
    parser.add_argument("--integral-limit", type=float, default=3.0)
    parser.add_argument("--correction-limit", type=float, default=0.5)
    parser.add_argument("--max-total-speed", type=float, default=1.2)
    parser.add_argument("--root-kp", type=float, default=0.30)
    parser.add_argument("--root-max-speed", type=float, default=0.60)
    parser.add_argument("--root-deadband", type=float, default=0.50)
    parser.add_argument("--root-arrival-confirmations", type=int, default=10)
    parser.add_argument("--root-timeout", type=float, default=60.0)
    parser.add_argument("--yaw-kp", type=float, default=1.2)
    parser.add_argument("--max-yaw-rate", type=float, default=0.6)

    parser.add_argument("--start-position-tolerance", type=float, default=3.0)
    parser.add_argument("--minimum-blade-distance", type=float, default=5.0)
    parser.add_argument("--odom-timeout", type=float, default=0.5)
    parser.add_argument("--cloud-timeout", type=float, default=1.0)
    parser.add_argument("--geometry-hold-time", type=float, default=0.5)
    parser.add_argument("--geometry-timeout", type=float, default=1.0)
    parser.add_argument("--occupied-timeout", type=float, default=2.0)
    parser.add_argument("--tip-confirm-timeout", type=float, default=8.0)
    parser.add_argument("--subscriber-timeout", type=float, default=5.0)
    parser.add_argument("--no-ownership-check", action="store_true",
                        help="仅用于排障；实飞不建议关闭速度发布者检查")
    return parser.parse_args(argv)


@dataclass
class CloudFrame:
    points: np.ndarray
    frame_id: str
    received: rospy.Time


class MetricsAccumulator:
    def __init__(self):
        self.samples = 0
        self.distance_error_sum = 0.0
        self.lateral_error_sum = 0.0
        self.speed_error_sum = 0.0

    def add(self, chord_error, normal_error, measured_speed, reference_speed):
        values = (chord_error, normal_error, measured_speed, reference_speed)
        if not all(math.isfinite(float(value)) for value in values):
            return
        self.samples += 1
        self.distance_error_sum += abs(float(chord_error))
        self.lateral_error_sum += abs(float(normal_error))
        self.speed_error_sum += abs(float(measured_speed) - float(reference_speed))

    def values(self):
        if self.samples <= 0:
            return float("nan"), float("nan"), float("nan")
        divisor = float(self.samples)
        return (
            self.distance_error_sum / divisor,
            self.lateral_error_sum / divisor,
            self.speed_error_sum / divisor,
        )


class LeadingEdgeInspectionTest:
    PRECHECK = "PRECHECK"
    ROOT_APPROACH = "ROOT_APPROACH"
    LEADING_EDGE_TRACK = "LEADING_EDGE_TRACK"
    TIP_CONFIRM = "TIP_CONFIRM"
    HOLD = "HOLD"
    ABORT_HOLD = "ABORT_HOLD"

    def __init__(self, args):
        self.args = args
        self.vel_topic = args.vel_topic or "/xtdrone/{}/cmd_vel_enu".format(args.vehicle)
        self.prefix = args.topic_prefix.rstrip("/")
        self.lock = threading.RLock()
        self.random = np.random.RandomState(20260723)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.odom = None
        self.odom_received = rospy.Time(0)
        self.cloud_frames = deque()
        self.latest_cloud_received = rospy.Time(0)
        self.cloud_frame_id = ""
        self.occupied_points = np.empty((0, 3), dtype=np.float64)
        self.occupied_received = rospy.Time(0)
        self.occupied_frame_id = ""
        self.occupied_revision = 0
        self.processed_occupied_revision = -1
        self.joint_angle = None
        self.joint_received = rospy.Time(0)
        self.input_error = None

        spawn = transform_matrix(
            (args.model_x, args.model_y, args.model_z),
            (0.0, 0.0, math.radians(args.model_yaw_deg)),
        )
        self.model_geometry = build_manual_geometry(
            os.path.abspath(os.path.expanduser(args.urdf)),
            args.blade_index,
            math.radians(args.blade_angle_deg),
            spawn,
            args.rotor_radius,
            args.root_radius,
            args.tip_fraction,
            args.joint_name,
        )
        self.geometry = None
        self.frame_id = ""
        self.expected_hub_front = None
        self.root_target = None

        self.state = self.PRECHECK
        self.state_reason = "waiting for inputs"
        self.state_entered = rospy.Time.now()
        self.last_status_text = None
        self.preview_ready = False
        self.command_started = False
        self.shutdown_started = False

        self.control_point = None
        self.span_direction = None
        self.geometry_received = rospy.Time(0)
        self.live_fit_count = 0
        self.live_geometry_ready = False
        self.last_fit = None
        self.progress = float(args.root_radius)
        self.control_points = []
        self.estimated_tip = None
        self.tip_support_count = 0
        self.tip_empty_count = 0
        self.root_arrival_count = 0
        self.tip_confirm_started = rospy.Time(0)
        self.last_perception_time = rospy.Time(0)
        self.last_control_time = rospy.Time(0)
        self.last_owner_check = rospy.Time(0)
        self.last_command = Twist()

        self.chord_pid = PID(args.kp, args.ki, args.kd, args.integral_limit)
        self.normal_pid = PID(args.kp, args.ki, args.kd, args.integral_limit)
        self.metrics = MetricsAccumulator()
        self.current_servo = None

        self.vel_pub = rospy.Publisher(self.vel_topic, Twist, queue_size=1)
        self.status_pub = rospy.Publisher(
            self.prefix + "/status", String, queue_size=1, latch=True)
        self.control_pub = rospy.Publisher(
            self.prefix + "/control_point", PointStamped, queue_size=1)
        self.span_pub = rospy.Publisher(
            self.prefix + "/span_direction", Vector3Stamped, queue_size=1)
        self.tip_pub = rospy.Publisher(
            self.prefix + "/estimated_tip", PointStamped, queue_size=1)
        self.path_pub = rospy.Publisher(
            self.prefix + "/estimated_blade_path", Path, queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher(
            self.prefix + "/markers", MarkerArray, queue_size=1, latch=True)
        self.diagnostic_pub = rospy.Publisher(
            self.prefix + "/diagnostics", DiagnosticArray, queue_size=1)

        self.odom_sub = rospy.Subscriber(
            args.odom_topic, Odometry, self.odom_cb, queue_size=5)
        self.cloud_sub = rospy.Subscriber(
            args.cloud_topic, PointCloud2, self.cloud_cb, queue_size=1)
        self.occupied_sub = rospy.Subscriber(
            args.occupied_topic, PointCloud2, self.occupied_cb, queue_size=1)
        self.joint_sub = rospy.Subscriber(
            args.joint_state_topic, JointState, self.joint_cb, queue_size=5)

        rospy.on_shutdown(self.shutdown)
        self.publish_status(force=True)
        rospy.loginfo(
            "leading-edge test ready: blade=%d angle=%.3fdeg execute=%s vel=%s",
            args.blade_index, args.blade_angle_deg, args.execute, self.vel_topic)

    @staticmethod
    def cloud_to_numpy(message):
        points = list(pc2.read_points(
            message, field_names=("x", "y", "z"), skip_nans=True))
        if not points:
            return np.empty((0, 3), dtype=np.float64)
        result = np.asarray(points, dtype=np.float64)
        return result[np.all(np.isfinite(result), axis=1)]

    def set_input_error(self, message):
        with self.lock:
            self.input_error = str(message)
        rospy.logerr_throttle(1.0, "%s", message)

    def odom_cb(self, message):
        frame = normalize_frame(message.header.frame_id)
        if not frame or not finite_pose(message.pose.pose):
            self.set_input_error("invalid odometry frame or pose")
            return
        message.header.frame_id = frame
        with self.lock:
            self.odom = message
            self.odom_received = rospy.Time.now()

    def cloud_cb(self, message):
        frame = normalize_frame(message.header.frame_id)
        if not frame:
            self.set_input_error("current cloud has an empty frame")
            return
        try:
            points = self.cloud_to_numpy(message)
        except Exception as exc:
            self.set_input_error("current cloud parse failed: %s" % exc)
            return
        received = rospy.Time.now()
        with self.lock:
            if self.cloud_frame_id and frame != self.cloud_frame_id:
                self.input_error = "current cloud frame changed: %s -> %s" % (
                    self.cloud_frame_id, frame)
            self.cloud_frame_id = frame
            self.latest_cloud_received = received
            self.cloud_frames.append(CloudFrame(points, frame, received))
            while self.cloud_frames:
                age = (received - self.cloud_frames[0].received).to_sec()
                if age < 0.0:
                    self.cloud_frames.clear()
                    self.cloud_frames.append(CloudFrame(points, frame, received))
                    break
                if age <= max(0.1, self.args.cloud_window):
                    break
                self.cloud_frames.popleft()

    def occupied_cb(self, message):
        frame = normalize_frame(message.header.frame_id)
        if not frame:
            self.set_input_error("occupied cloud has an empty frame")
            return
        try:
            points = self.cloud_to_numpy(message)
        except Exception as exc:
            self.set_input_error("occupied cloud parse failed: %s" % exc)
            return
        with self.lock:
            if self.occupied_frame_id and frame != self.occupied_frame_id:
                self.input_error = "occupied frame changed: %s -> %s" % (
                    self.occupied_frame_id, frame)
            self.occupied_points = points
            self.occupied_frame_id = frame
            self.occupied_received = rospy.Time.now()
            self.occupied_revision += 1

    def joint_cb(self, message):
        try:
            index = message.name.index(self.args.joint_name)
        except ValueError:
            return
        if index >= len(message.position):
            return
        angle = float(message.position[index])
        if not math.isfinite(angle):
            self.set_input_error("fans_joint angle is non-finite")
            return
        with self.lock:
            self.joint_angle = angle
            self.joint_received = rospy.Time.now()

    def snapshot(self):
        with self.lock:
            return {
                "odom": self.odom,
                "odom_received": self.odom_received,
                "cloud_frames": list(self.cloud_frames),
                "latest_cloud_received": self.latest_cloud_received,
                "cloud_frame_id": self.cloud_frame_id,
                "occupied_points": self.occupied_points.copy(),
                "occupied_received": self.occupied_received,
                "occupied_frame_id": self.occupied_frame_id,
                "occupied_revision": self.occupied_revision,
                "joint_angle": self.joint_angle,
                "joint_received": self.joint_received,
                "input_error": self.input_error,
            }

    @staticmethod
    def age(now, received):
        if received == rospy.Time(0):
            return float("inf")
        value = (now - received).to_sec()
        return value if value >= 0.0 else float("inf")

    def current_position(self, odom=None):
        message = self.odom if odom is None else odom
        point = message.pose.pose.position
        return np.asarray((point.x, point.y, point.z), dtype=np.float64)

    def initialize_geometry(self, snapshot):
        if self.geometry is not None or snapshot["odom"] is None:
            return self.geometry is not None
        target_frame = normalize_frame(snapshot["odom"].header.frame_id)
        source_frame = normalize_frame(self.args.model_frame)
        try:
            if target_frame == source_frame:
                transform = np.eye(4, dtype=np.float64)
            else:
                tf_message = self.tf_buffer.lookup_transform(
                    target_frame, source_frame, rospy.Time(0), rospy.Duration(1.0))
                transform = transform_from_ros(tf_message)
        except Exception as exc:
            rospy.logwarn_throttle(
                2.0, "waiting for model transform %s -> %s: %s",
                source_frame, target_frame, exc)
            return False
        geometry = self.model_geometry.transformed(transform)
        position = self.current_position(snapshot["odom"])
        if np.dot(position - geometry.hub, geometry.rotor_normal) < 0.0:
            geometry.rotor_normal = -geometry.rotor_normal
        self.geometry = geometry
        self.frame_id = target_frame
        self.expected_hub_front = geometry.hub + self.args.stand_off * geometry.rotor_normal
        self.root_target = geometry.root + self.args.stand_off * geometry.rotor_normal
        self.control_point = geometry.root.copy()
        self.span_direction = geometry.selected_direction.copy()
        self.progress = geometry.root_radius
        self.control_points = [geometry.root.copy()]
        self.publish_geometry_outputs(rospy.Time.now())
        rospy.loginfo(
            "manual geometry in %s: hub=(%.3f %.3f %.3f) radius=%.3f "
            "root=%.3f tip=%.3f front=(%.3f %.3f %.3f)",
            self.frame_id, geometry.hub[0], geometry.hub[1], geometry.hub[2],
            geometry.rotor_radius, geometry.root_radius, geometry.tip_radius,
            geometry.rotor_normal[0], geometry.rotor_normal[1],
            geometry.rotor_normal[2])
        return True

    def angle_matches(self, joint_angle):
        if joint_angle is None:
            return False, float("inf")
        error = abs(math.degrees(wrap_angle(
            float(joint_angle) - math.radians(self.args.blade_angle_deg))))
        return error <= abs(self.args.angle_tolerance_deg), error

    def velocity_publishers(self):
        try:
            publishers, _subscribers, _services = rosgraph.Master(
                rospy.get_name()).getSystemState()
            resolved = rospy.resolve_name(self.vel_topic)
            nodes = []
            for topic, topic_nodes in publishers:
                if rospy.resolve_name(topic) == resolved:
                    nodes.extend(topic_nodes)
            own_name = rospy.get_name()
            return sorted(set(node for node in nodes if node != own_name))
        except Exception as exc:
            rospy.logerr_throttle(1.0, "velocity ownership query failed: %s", exc)
            return None

    def precheck(self, now, snapshot):
        if snapshot["input_error"]:
            return False, snapshot["input_error"]
        if snapshot["odom"] is None:
            return False, "waiting for odometry"
        if self.age(now, snapshot["odom_received"]) > self.args.odom_timeout:
            return False, "odometry is stale"
        if not self.initialize_geometry(snapshot):
            return False, "waiting for model TF"
        frames = (self.frame_id, snapshot["cloud_frame_id"],
                  snapshot["occupied_frame_id"])
        if not all(frames) or len(set(frames)) != 1:
            return False, "frame mismatch: odom=%s cloud=%s occupied=%s" % frames
        if self.age(now, snapshot["latest_cloud_received"]) > self.args.cloud_timeout:
            return False, "current cloud is stale"
        if self.age(now, snapshot["occupied_received"]) > self.args.occupied_timeout:
            return False, "occupied cloud is stale"
        matches, angle_error = self.angle_matches(snapshot["joint_angle"])
        if not matches:
            if snapshot["joint_angle"] is None:
                return False, "waiting for fans_joint"
            return False, "fans_joint mismatch %.3fdeg > %.3fdeg" % (
                angle_error, self.args.angle_tolerance_deg)
        start_error = float(np.linalg.norm(
            self.current_position(snapshot["odom"]) - self.expected_hub_front))
        if start_error > abs(self.args.start_position_tolerance):
            return False, "UAV is %.2fm from expected hub-front start (limit %.2fm)" % (
                start_error, self.args.start_position_tolerance)
        if self.args.execute and not self.args.no_ownership_check:
            owners = self.velocity_publishers()
            if owners is None:
                return False, "cannot verify velocity ownership"
            if owners:
                return False, "other velocity publishers: %s" % ", ".join(owners)
        return True, "all inputs ready"

    def transition(self, state, reason):
        if state == self.state and reason == self.state_reason:
            return
        old_state = self.state
        self.state = state
        self.state_reason = str(reason)
        self.state_entered = rospy.Time.now()
        if state != self.LEADING_EDGE_TRACK:
            self.chord_pid.reset()
            self.normal_pid.reset()
            self.last_control_time = rospy.Time(0)
        if state == self.TIP_CONFIRM:
            self.tip_confirm_started = self.state_entered
        rospy.logwarn("leading-edge FSM: %s -> %s (%s)",
                      old_state, state, reason)
        self.publish_status(force=True)

    def abort(self, reason):
        if self.state != self.ABORT_HOLD:
            self.transition(self.ABORT_HOLD, reason)

    def crop_target_blade(self, points):
        if self.geometry is None or self.control_point is None:
            return np.empty((0, 3), dtype=np.float64)
        values = np.asarray(points, dtype=np.float64)
        relative_hub = values - self.geometry.hub
        plane_depth = relative_hub @ self.geometry.rotor_normal
        initial_axial = relative_hub @ self.geometry.selected_direction
        plane_lateral_vector = (
            relative_hub - initial_axial[:, None] * self.geometry.selected_direction -
            plane_depth[:, None] * self.geometry.rotor_normal)
        branch_lateral = np.linalg.norm(plane_lateral_vector, axis=1)
        branch_mask = (
            (np.abs(plane_depth) <= abs(self.args.plane_half_depth)) &
            (initial_axial >= self.geometry.root_radius - self.args.local_back) &
            (initial_axial <= self.geometry.tip_radius + 2.0) &
            (branch_lateral <= abs(self.args.blade_corridor_radius)))
        branch = values[branch_mask]
        if branch.size == 0:
            return branch.reshape(0, 3)
        local = branch - self.control_point
        along = local @ self.span_direction
        orthogonal = np.linalg.norm(
            local - along[:, None] * self.span_direction, axis=1)
        mask = (
            (along >= -abs(self.args.local_back)) &
            (along <= abs(self.args.local_forward)) &
            (orthogonal <= abs(self.args.local_radius)))
        return branch[mask]

    def update_perception(self, now, snapshot):
        if self.geometry is None or snapshot["odom"] is None:
            return
        frames = snapshot["cloud_frames"]
        if not frames:
            return
        points = np.concatenate([item.points for item in frames if item.points.size], axis=0) \
            if any(item.points.size for item in frames) else np.empty((0, 3))
        points = voxel_downsample(points, self.args.voxel_size)
        roi = self.crop_target_blade(points)
        estimate = fit_line_ransac(
            roi,
            self.span_direction,
            self.current_position(snapshot["odom"]),
            self.args.ransac_iterations,
            self.args.ransac_distance,
            self.args.ransac_min_inliers,
            self.args.direction_tolerance_deg,
            self.args.refinement_radius,
            self.random,
        )
        accepted = False
        if estimate is not None:
            new_progress = float(np.dot(
                estimate.refined_control - self.geometry.hub,
                self.geometry.selected_direction))
            jump = float(np.linalg.norm(estimate.refined_control - self.control_point))
            forward_delta = float(np.dot(
                estimate.refined_control - self.control_point,
                self.span_direction))
            accepted = (
                new_progress >= self.progress - abs(self.args.max_backtrack) and
                jump <= abs(self.args.max_control_jump) and
                forward_delta >= -abs(self.args.max_backtrack) and
                angle_between(estimate.direction, self.span_direction) <=
                abs(self.args.direction_tolerance_deg))
            if accepted:
                alpha = clamp(self.args.geometry_alpha, 0.0, 1.0)
                control = ((1.0 - alpha) * self.control_point +
                           alpha * estimate.refined_control)
                direction = unit((1.0 - alpha) * self.span_direction +
                                 alpha * estimate.direction)
                filtered_progress = float(np.dot(
                    control - self.geometry.hub,
                    self.geometry.selected_direction))
                if direction is not None and filtered_progress >= (
                        self.progress - abs(self.args.max_backtrack)):
                    self.control_point = control
                    self.span_direction = direction
                    self.progress = max(self.progress, filtered_progress)
                    self.geometry_received = now
                    self.last_fit = estimate
                    self.live_fit_count += 1
                    if self.live_fit_count >= max(1, self.args.live_fit_confirmations):
                        self.live_geometry_ready = True
                    if (not self.control_points or
                            np.linalg.norm(control - self.control_points[-1]) >=
                            abs(self.args.path_spacing)):
                        self.control_points.append(control.copy())
                else:
                    accepted = False
        if not accepted:
            self.live_fit_count = 0

        revision = snapshot["occupied_revision"]
        if self.live_geometry_ready and revision != self.processed_occupied_revision:
            self.processed_occupied_revision = revision
            tip, support = search_tip_in_cylinder(
                snapshot["occupied_points"],
                self.control_point,
                self.span_direction,
                self.args.tip_search_radius,
                self.args.tip_search_length,
            )
            self.estimated_tip = tip
            self.tip_support_count = support
            threshold = (
                self.geometry.root_radius +
                clamp(self.args.tip_min_progress_ratio, 0.0, 1.0) *
                (self.geometry.tip_radius - self.geometry.root_radius))
            if self.progress >= threshold:
                if tip is None:
                    self.tip_empty_count += 1
                    if self.state == self.LEADING_EDGE_TRACK:
                        self.transition(self.TIP_CONFIRM,
                                        "first empty forward tip cylinder")
                else:
                    self.tip_empty_count = 0
                    if (self.state == self.TIP_CONFIRM and
                            self.age(now, self.geometry_received) <=
                            self.args.geometry_hold_time):
                        self.transition(self.LEADING_EDGE_TRACK,
                                        "blade structure reappeared")
            else:
                self.tip_empty_count = 0

        if self.progress >= self.args.tip_hard_limit_ratio * self.geometry.tip_radius:
            self.tip_empty_count = max(
                self.tip_empty_count, self.args.tip_empty_confirmations)
            if self.state == self.LEADING_EDGE_TRACK:
                self.transition(self.TIP_CONFIRM, "nominal tip hard limit reached")
        self.publish_geometry_outputs(now)

    def publish_twist(self, velocity, yaw_rate):
        message = Twist()
        message.linear.x = float(velocity[0])
        message.linear.y = float(velocity[1])
        message.linear.z = float(velocity[2])
        message.angular.z = float(yaw_rate)
        self.last_command = message
        if self.args.execute:
            self.vel_pub.publish(message)

    def publish_zero(self):
        self.last_command = Twist()
        if self.args.execute:
            self.vel_pub.publish(self.last_command)

    def yaw_rate_toward(self, target, odom):
        position = self.current_position(odom)
        delta = np.asarray(target, dtype=np.float64) - position
        if math.hypot(float(delta[0]), float(delta[1])) <= EPS:
            return 0.0
        current_yaw = yaw_from_quaternion(odom.pose.pose.orientation)
        if not math.isfinite(current_yaw):
            raise ValueError("odometry yaw is invalid")
        target_yaw = math.atan2(float(delta[1]), float(delta[0]))
        return clamp(
            self.args.yaw_kp * wrap_angle(target_yaw - current_yaw),
            -abs(self.args.max_yaw_rate),
            abs(self.args.max_yaw_rate),
        )

    def safety_check(self, now, snapshot):
        if snapshot["input_error"]:
            return snapshot["input_error"]
        if snapshot["odom"] is None or self.age(
                now, snapshot["odom_received"]) > self.args.odom_timeout:
            return "odometry timeout"
        if self.age(now, snapshot["latest_cloud_received"]) > self.args.cloud_timeout:
            return "current cloud timeout"
        if self.age(now, snapshot["occupied_received"]) > self.args.occupied_timeout:
            return "occupied cloud timeout"
        frames = (self.frame_id, snapshot["cloud_frame_id"],
                  snapshot["occupied_frame_id"])
        if not all(frames) or len(set(frames)) != 1:
            return "runtime frame mismatch: %s" % (frames,)
        matches, error = self.angle_matches(snapshot["joint_angle"])
        if not matches:
            return "fans_joint moved/mismatched by %.3fdeg" % error
        if (not self.args.no_ownership_check and
                (self.last_owner_check == rospy.Time(0) or
                 self.age(now, self.last_owner_check) >= 1.0)):
            self.last_owner_check = now
            owners = self.velocity_publishers()
            if owners is None:
                return "cannot verify velocity ownership"
            if owners:
                return "another velocity publisher appeared: %s" % ", ".join(owners)
        return None

    def measured_speed(self, odom):
        linear = odom.twist.twist.linear
        values = np.asarray((linear.x, linear.y, linear.z), dtype=np.float64)
        return float(np.linalg.norm(values)) if np.all(np.isfinite(values)) else float("nan")

    def update_control(self, now, snapshot):
        if self.state == self.PRECHECK:
            ready, reason = self.precheck(now, snapshot)
            self.state_reason = reason
            self.preview_ready = ready
            if ready and self.args.execute:
                self.command_started = True
                self.transition(self.ROOT_APPROACH, "precheck passed")
            return

        if not self.args.execute:
            return
        if self.state in (self.HOLD, self.ABORT_HOLD):
            self.publish_zero()
            return
        failure = self.safety_check(now, snapshot)
        if failure:
            self.abort(failure)
            self.publish_zero()
            return
        odom = snapshot["odom"]
        position = self.current_position(odom)

        if self.state == self.ROOT_APPROACH:
            elapsed = self.age(now, self.state_entered)
            if elapsed > self.args.root_timeout:
                self.abort("root approach/live-fit timeout")
                self.publish_zero()
                return
            error = self.root_target - position
            distance = float(np.linalg.norm(error))
            if distance <= abs(self.args.root_deadband):
                self.root_arrival_count += 1
                self.publish_zero()
                if (self.root_arrival_count >= max(
                        1, self.args.root_arrival_confirmations) and
                        self.live_geometry_ready and
                        self.age(now, self.geometry_received) <=
                        self.args.geometry_hold_time):
                    self.transition(self.LEADING_EDGE_TRACK,
                                    "root reached and live point-cloud geometry locked")
                return
            self.root_arrival_count = 0
            velocity = limit_vector(self.args.root_kp * error,
                                    abs(self.args.root_max_speed))
            try:
                yaw_rate = self.yaw_rate_toward(self.geometry.root, odom)
            except ValueError as exc:
                self.abort(str(exc))
                self.publish_zero()
                return
            self.publish_twist(velocity, yaw_rate)
            return

        if self.state == self.TIP_CONFIRM:
            self.publish_zero()
            if self.tip_empty_count >= max(1, self.args.tip_empty_confirmations):
                self.transition(self.HOLD, "tip confirmed by consecutive empty maps")
            elif self.age(now, self.tip_confirm_started) > self.args.tip_confirm_timeout:
                self.abort("tip confirmation timeout")
            return

        if self.state != self.LEADING_EDGE_TRACK:
            self.publish_zero()
            return
        geometry_age = self.age(now, self.geometry_received)
        if geometry_age > self.args.geometry_timeout:
            threshold = (
                self.geometry.root_radius + self.args.tip_min_progress_ratio *
                (self.geometry.tip_radius - self.geometry.root_radius))
            if self.progress >= threshold:
                self.transition(self.TIP_CONFIRM,
                                "geometry ended inside nominal tip region")
            else:
                self.abort("live blade geometry timeout")
            self.publish_zero()
            return
        if geometry_age > self.args.geometry_hold_time:
            self.publish_zero()
            return
        dt = 1.0 / max(self.args.rate, 1.0)
        if self.last_control_time != rospy.Time(0):
            measured_dt = (now - self.last_control_time).to_sec()
            if 0.0 < measured_dt < 1.0:
                dt = measured_dt
        self.last_control_time = now
        try:
            command = compute_servo_command(
                position,
                self.control_point,
                self.span_direction,
                self.geometry.rotor_normal,
                self.args.stand_off,
                self.args.inspection_speed,
                self.chord_pid,
                self.normal_pid,
                dt,
                self.args.correction_limit,
                self.args.max_total_speed,
            )
            yaw_rate = self.yaw_rate_toward(self.control_point, odom)
        except ValueError as exc:
            self.abort(str(exc))
            self.publish_zero()
            return
        self.current_servo = command
        if command.distance < abs(self.args.minimum_blade_distance):
            self.abort("blade distance %.3fm is below %.3fm" %
                       (command.distance, self.args.minimum_blade_distance))
            self.publish_zero()
            return
        self.publish_twist(command.velocity, yaw_rate)
        if self.progress >= self.geometry.root_radius + 5.0:
            self.metrics.add(
                command.chord_error,
                command.normal_error,
                self.measured_speed(odom),
                self.args.inspection_speed,
            )

    def status_text(self):
        mode = "EXECUTE" if self.args.execute else "PREVIEW_ONLY"
        progress = "--" if self.geometry is None else "%.2f/%.2fm" % (
            self.progress, self.geometry.tip_radius)
        fit = "--"
        if self.last_fit is not None:
            fit = "%d pts residual=%.3fm" % (
                self.last_fit.inlier_count, self.last_fit.residual)
        return (
            "mode=%s state=%s reason=%s blade=%d angle=%.3fdeg "
            "progress=%s live=%s(%d/%d) fit=%s tip_support=%d tip_empty=%d" % (
                mode,
                self.state,
                self.state_reason,
                self.args.blade_index,
                self.args.blade_angle_deg,
                progress,
                self.live_geometry_ready,
                self.live_fit_count,
                self.args.live_fit_confirmations,
                fit,
                self.tip_support_count,
                self.tip_empty_count,
            ))

    def publish_status(self, force=False):
        text = self.status_text()
        if force or text != self.last_status_text:
            self.status_pub.publish(String(data=text))
            self.last_status_text = text

    def stamped_point(self, value, stamp):
        message = PointStamped()
        message.header.stamp = stamp
        message.header.frame_id = self.frame_id
        message.point = point_message(value)
        return message

    def stamped_vector(self, value, stamp):
        message = Vector3Stamped()
        message.header.stamp = stamp
        message.header.frame_id = self.frame_id
        message.vector.x = float(value[0])
        message.vector.y = float(value[1])
        message.vector.z = float(value[2])
        return message

    def publish_geometry_outputs(self, stamp):
        if self.geometry is None or not self.frame_id:
            return
        if self.control_point is not None:
            self.control_pub.publish(self.stamped_point(self.control_point, stamp))
        if self.span_direction is not None:
            self.span_pub.publish(self.stamped_vector(self.span_direction, stamp))
        if self.estimated_tip is not None:
            self.tip_pub.publish(self.stamped_point(self.estimated_tip, stamp))
        path = Path()
        path.header.stamp = stamp
        path.header.frame_id = self.frame_id
        for value in self.control_points:
            pose = self._path_pose(value, stamp)
            path.poses.append(pose)
        self.path_pub.publish(path)
        self.publish_markers(stamp)

    def _path_pose(self, value, stamp):
        from geometry_msgs.msg import PoseStamped
        message = PoseStamped()
        message.header.stamp = stamp
        message.header.frame_id = self.frame_id
        message.pose.position = point_message(value)
        message.pose.orientation.w = 1.0
        return message

    def base_marker(self, marker_id, marker_type, stamp, namespace="leading_edge"):
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self.frame_id
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.color.a = 0.95
        return marker

    def arrow_marker(self, marker_id, start, end, stamp, color, width=0.18,
                     namespace="leading_edge"):
        marker = self.base_marker(marker_id, Marker.ARROW, stamp, namespace)
        marker.points = [point_message(start), point_message(end)]
        marker.scale.x = float(width)
        marker.scale.y = float(2.0 * width)
        marker.scale.z = float(3.0 * width)
        marker.color.r, marker.color.g, marker.color.b = color
        return marker

    def sphere_marker(self, marker_id, position, stamp, color, scale,
                      namespace="leading_edge"):
        marker = self.base_marker(marker_id, Marker.SPHERE, stamp, namespace)
        marker.pose.position = point_message(position)
        marker.scale.x = marker.scale.y = marker.scale.z = float(scale)
        marker.color.r, marker.color.g, marker.color.b = color
        return marker

    def publish_markers(self, stamp):
        if self.geometry is None:
            return
        result = MarkerArray()
        delete = Marker()
        delete.action = Marker.DELETEALL
        result.markers.append(delete)
        geometry = self.geometry
        result.markers.append(self.sphere_marker(
            0, geometry.hub, stamp, (1.0, 0.7, 0.0), 1.0))
        result.markers.append(self.arrow_marker(
            1, geometry.hub,
            geometry.hub + 6.0 * geometry.rotor_normal,
            stamp, (1.0, 0.1, 0.1), 0.25))
        result.markers.append(self.sphere_marker(
            2, self.expected_hub_front, stamp, (0.2, 0.7, 1.0), 0.8))
        result.markers.append(self.sphere_marker(
            3, geometry.root, stamp, (1.0, 0.0, 1.0), 0.9))
        result.markers.append(self.sphere_marker(
            4, geometry.nominal_tip, stamp, (0.9, 0.5, 0.0), 0.9))
        for index, direction in enumerate(geometry.blade_directions):
            selected = index + 1 == self.args.blade_index
            color = (0.1, 1.0, 0.2) if selected else (0.55, 0.55, 0.55)
            result.markers.append(self.arrow_marker(
                10 + index,
                geometry.hub,
                geometry.hub + geometry.tip_radius * direction,
                stamp,
                color,
                0.30 if selected else 0.16,
                "blade_preview",
            ))
            label = self.base_marker(
                20 + index, Marker.TEXT_VIEW_FACING, stamp, "blade_preview")
            label.pose.position = point_message(
                geometry.hub + 0.72 * geometry.tip_radius * direction)
            label.scale.z = 1.2
            label.color.r, label.color.g, label.color.b = color
            label.text = "Blade %d%s" % (
                index + 1, "  SELECTED" if selected else "")
            result.markers.append(label)
        if self.control_point is not None:
            result.markers.append(self.sphere_marker(
                30, self.control_point, stamp, (0.5, 0.0, 1.0), 0.75))
            result.markers.append(self.arrow_marker(
                31, self.control_point,
                self.control_point + 4.0 * self.span_direction,
                stamp, (1.0, 0.5, 0.0), 0.22))
            chord = unit(
                geometry.rotor_normal -
                np.dot(geometry.rotor_normal, self.span_direction) *
                self.span_direction)
            if chord is not None:
                normal = unit(np.cross(self.span_direction, chord))
                result.markers.append(self.arrow_marker(
                    32, self.control_point,
                    self.control_point + 4.0 * chord,
                    stamp, (0.0, 0.8, 1.0), 0.18))
                if normal is not None:
                    result.markers.append(self.arrow_marker(
                        33, self.control_point,
                        self.control_point + 4.0 * normal,
                        stamp, (0.1, 0.3, 1.0), 0.18))
        if self.estimated_tip is not None:
            result.markers.append(self.sphere_marker(
                34, self.estimated_tip, stamp, (1.0, 0.0, 0.0), 0.70))
        if self.control_points:
            path = self.base_marker(40, Marker.LINE_STRIP, stamp)
            path.scale.x = 0.25
            path.color.r = 0.65
            path.color.b = 1.0
            path.points = [point_message(item) for item in self.control_points]
            result.markers.append(path)
        status = self.base_marker(50, Marker.TEXT_VIEW_FACING, stamp)
        status.pose.position = point_message(
            geometry.hub + np.asarray((0.0, 0.0, 5.0)))
        status.scale.z = 0.8
        if self.state == self.ABORT_HOLD:
            status.color.r = 1.0
        elif self.state == self.HOLD:
            status.color.g = 1.0
        else:
            status.color.r = 0.2
            status.color.g = 0.9
            status.color.b = 1.0
        status.text = "%s\n%s" % (self.state, self.state_reason)
        result.markers.append(status)
        self.marker_pub.publish(result)

    def publish_diagnostics(self, stamp, snapshot):
        message = DiagnosticArray()
        message.header.stamp = stamp
        status = DiagnosticStatus()
        status.name = "WTB leading-edge inspection test"
        status.hardware_id = self.args.vehicle
        status.message = self.state_reason
        if self.state == self.ABORT_HOLD:
            status.level = DiagnosticStatus.ERROR
        elif self.state in (self.PRECHECK, self.TIP_CONFIRM):
            status.level = DiagnosticStatus.WARN
        else:
            status.level = DiagnosticStatus.OK
        distance_mae, lateral_mae, speed_mae = self.metrics.values()
        geometry_age = self.age(stamp, self.geometry_received)
        values = {
            "mode": "execute" if self.args.execute else "preview",
            "state": self.state,
            "blade_index": self.args.blade_index,
            "blade_angle_deg": "%.6f" % self.args.blade_angle_deg,
            "progress_m": "%.6f" % self.progress,
            "live_geometry": self.live_geometry_ready,
            "geometry_age_s": "%.6f" % geometry_age,
            "tip_support": self.tip_support_count,
            "tip_empty_count": self.tip_empty_count,
            "metric_samples": self.metrics.samples,
            "distance_mae_m": "%.6f" % distance_mae,
            "lateral_mae_m": "%.6f" % lateral_mae,
            "speed_mae_mps": "%.6f" % speed_mae,
            "odom_age_s": "%.6f" % self.age(stamp, snapshot["odom_received"]),
            "cloud_age_s": "%.6f" % self.age(
                stamp, snapshot["latest_cloud_received"]),
            "occupied_age_s": "%.6f" % self.age(
                stamp, snapshot["occupied_received"]),
        }
        if self.current_servo is not None:
            values.update({
                "chord_error_m": "%.6f" % self.current_servo.chord_error,
                "normal_error_m": "%.6f" % self.current_servo.normal_error,
                "blade_distance_m": "%.6f" % self.current_servo.distance,
            })
        status.values = [KeyValue(key=str(key), value=str(value))
                         for key, value in values.items()]
        message.status = [status]
        self.diagnostic_pub.publish(message)

    def wait_for_velocity_subscriber(self):
        if not self.args.execute or self.args.subscriber_timeout <= 0.0:
            return
        started = time.monotonic()
        while not rospy.is_shutdown() and self.vel_pub.get_num_connections() == 0:
            if time.monotonic() - started >= self.args.subscriber_timeout:
                rospy.logwarn("no subscriber on %s after %.1fs; precheck will continue",
                              self.vel_topic, self.args.subscriber_timeout)
                return
            rospy.sleep(0.05)

    def run(self):
        self.wait_for_velocity_subscriber()
        rate = rospy.Rate(max(1.0, self.args.rate))
        perception_period = 1.0 / max(0.1, self.args.perception_rate)
        diagnostic_period = 0.2
        last_diagnostic = rospy.Time(0)
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            snapshot = self.snapshot()
            if (self.last_perception_time == rospy.Time(0) or
                    self.age(now, self.last_perception_time) >= perception_period):
                self.last_perception_time = now
                if self.state not in (self.HOLD, self.ABORT_HOLD):
                    self.update_perception(now, snapshot)
            self.update_control(now, snapshot)
            self.publish_status()
            if (last_diagnostic == rospy.Time(0) or
                    self.age(now, last_diagnostic) >= diagnostic_period):
                last_diagnostic = now
                self.publish_diagnostics(now, snapshot)
                self.publish_geometry_outputs(now)
            rospy.loginfo_throttle(1.0, "%s", self.status_text())
            rate.sleep()

    def shutdown(self):
        if self.shutdown_started:
            return
        self.shutdown_started = True
        if not self.args.execute:
            return
        zero = Twist()
        for _ in range(12):
            try:
                self.vel_pub.publish(zero)
                time.sleep(0.03)
            except Exception:
                break


def assert_close(value, expected, tolerance, message):
    if abs(float(value) - float(expected)) > float(tolerance):
        raise RuntimeError("%s: got %.9f expected %.9f tolerance %.9f" %
                           (message, value, expected, tolerance))


def run_self_tests(args):
    print("[1/5] manual rotor geometry")
    spawn = transform_matrix(
        (args.model_x, args.model_y, args.model_z),
        (0.0, 0.0, math.radians(args.model_yaw_deg)),
    )
    geometry = build_manual_geometry(
        os.path.abspath(os.path.expanduser(args.urdf)),
        1,
        0.0,
        spawn,
        args.rotor_radius,
        args.root_radius,
        args.tip_fraction,
        args.joint_name,
    )
    if geometry.selected_direction[2] < 0.95:
        raise RuntimeError("Blade 1 is not the upper blade at 0deg")
    for first in range(3):
        for second in range(first + 1, 3):
            assert_close(
                np.dot(geometry.blade_directions[first],
                       geometry.blade_directions[second]),
                -0.5,
                0.02,
                "blade spacing dot product",
            )
    assert_close(geometry.rotor_radius, args.rotor_radius, 1.0e-6,
                 "configured rotor radius")

    print("[2/5] angle convention")
    rotated = build_manual_geometry(
        os.path.abspath(os.path.expanduser(args.urdf)),
        1,
        math.radians(30.0),
        spawn,
        args.rotor_radius,
        args.root_radius,
        args.tip_fraction,
        args.joint_name,
    )
    assert_close(angle_between(
        geometry.selected_direction, rotated.selected_direction),
        30.0, 0.05, "joint angle rotation")

    print("[3/5] RANSAC line and spherical refinement")
    random = np.random.RandomState(7)
    true_direction = unit((0.25, -0.10, 0.963))
    line_point = np.asarray((2.0, -3.0, 8.0))
    helper = unit(np.cross(true_direction, (0.0, 1.0, 0.0)))
    helper2 = unit(np.cross(true_direction, helper))
    samples = []
    for distance in np.linspace(-6.0, 6.0, 260):
        samples.append(
            line_point + distance * true_direction +
            random.normal(0.0, 0.08) * helper +
            random.normal(0.0, 0.08) * helper2)
    samples.extend(random.uniform(-12.0, 12.0, size=(100, 3)))
    query = line_point + 1.5 * true_direction + 10.0 * helper
    estimate = fit_line_ransac(
        np.asarray(samples), true_direction, query,
        iterations=160, distance_threshold=0.35, min_inliers=120,
        max_direction_angle_deg=10.0, refinement_radius=1.5,
        rng=np.random.RandomState(9))
    if estimate is None:
        raise RuntimeError("synthetic blade line was not fitted")
    if angle_between(estimate.direction, true_direction) > 1.0:
        raise RuntimeError("RANSAC direction error exceeds 1deg")
    if np.linalg.norm(np.cross(
            estimate.refined_control - line_point, true_direction)) > 0.20:
        raise RuntimeError("refined control point is too far from true line")

    print("[4/5] triaxial servo signs")
    chord_pid = PID(0.35, 0.0, 0.08)
    normal_pid = PID(0.35, 0.0, 0.08)
    command = compute_servo_command(
        (0.0, 10.0, 2.0),
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        15.0,
        1.0,
        chord_pid,
        normal_pid,
        0.05,
        correction_limit=0.5,
        total_speed_limit=1.2,
    )
    if command.velocity[0] <= 0.0 or command.velocity[1] <= 0.0:
        raise RuntimeError("servo did not move toward tip/out to stand-off")
    if command.velocity[2] >= 0.0:
        raise RuntimeError("servo normal correction has the wrong sign")
    if np.linalg.norm(command.velocity) > 1.200001:
        raise RuntimeError("servo total speed limiter failed")

    print("[5/5] occupied-cylinder tip search and angle wrapping")
    occupied = np.asarray((
        (1.0, 0.1, 0.0),
        (4.0, 0.2, 0.0),
        (8.0, -0.1, 0.0),
        (11.5, 2.4, 0.0),
        (9.0, 3.0, 0.0),
        (-2.0, 0.0, 0.0),
    ))
    tip, support = search_tip_in_cylinder(
        occupied, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 2.5, 12.0)
    if support != 4 or tip is None:
        raise RuntimeError("tip cylinder selected the wrong point count")
    assert_close(tip[0], 11.5, 1.0e-9, "farthest tip coordinate")
    assert_close(math.degrees(wrap_angle(math.radians(361.0))),
                 1.0, 1.0e-9, "joint angle wrapping")
    print("All leading-edge self-tests passed.")


def main(argv=None):
    args = parse_args(argv)
    if args.self_test:
        run_self_tests(args)
        return 0
    rospy.init_node("leading_edge_inspection_test")
    try:
        LeadingEdgeInspectionTest(args).run()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        pass
    except Exception as exc:
        rospy.logfatal("leading-edge test failed: %s", exc)
        raise
    return 0


if __name__ == "__main__":
    sys.exit(main())
