#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""独立生成叶片控制点和飞行点，并在RViz中实时显示。

本节点不负责叶片识别、动态包围盒增长或无人机控制，只读取现有节点已经
发布的动态包围盒和叶片点云：

  /blade_bbox   -> 当前动态巡检包围盒
  /blade_points -> 当前累计叶片点云

每隔固定时间，在无人机当前展向截面计算叶片宽度中点作为控制点，再根据
无人机相对叶片的横截面方向，投影到+c、-c、+h、-h四个长面中对应的近侧
面，得到飞行点。叶根和当前叶尖额外各生成一组控制点/飞行点。
"""

import copy
import math
import os
import sys
import threading

_WORKSPACE_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
_GENERATED_PYTHON = os.path.join(
    _WORKSPACE_ROOT, "devel", "lib", "python3", "dist-packages")
if os.path.isdir(_GENERATED_PYTHON) and _GENERATED_PYTHON not in sys.path:
    sys.path.insert(0, _GENERATED_PYTHON)

import numpy as np
import rospy
try:
    from gazebo_msgs.msg import ModelStates
except ImportError:
    ModelStates = None
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Vector3Stamped
try:
    from wtb_perception.msg import BladeBBox
    from wtb_planning.msg import InspectionPath, InspectionPathArray
    from wtb_msgs.msg import (
        InspectionPoint)
except ModuleNotFoundError as exc:
    raise RuntimeError(
        "未找到已编译的叶片巡检消息，请先在工作区执行: "
        "catkin build wtb_msgs wtb_perception wtb_planning") from exc
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import ColorRGBA, Int32, String
from visualization_msgs.msg import Marker, MarkerArray


# ============================== 默认ROS接口 ==============================
DEFAULT_BBOX_TOPIC = "/blade_bbox"
DEFAULT_BLADE_POINTS_TOPIC = "/blade_points"
DEFAULT_HUB_TOPIC = "/hub_center"
DEFAULT_ROTOR_NORMAL_TOPIC = "/rotor_normal"
DEFAULT_SELECTED_BLADE_TOPIC = "/blade_bbox/selected_blade_id"
DEFAULT_UAV_POSE_TOPIC = "/iris_0/mavros/local_position/pose"
DEFAULT_GAZEBO_MODEL_STATES_TOPIC = "/gazebo/model_states"

DEFAULT_MARKERS_TOPIC = "/standalone_control_flight_points"
DEFAULT_STATUS_TOPIC = "/standalone_control_flight_status"
DEFAULT_SNAKE_PATHS_TOPIC = "/blade_inspection/paths"
DEFAULT_SNAKE_MARKERS_TOPIC = "/blade_inspection/path_markers"
DEFAULT_APPROACH_POINT_TOPIC = "/blade2_approach_point"
DEFAULT_REQUESTED_PATH_TOPIC = "/blade_inspection/requested_path"
DEFAULT_ACTIVE_POINT_TOPIC = "/blade_inspection/active_point"
DEFAULT_TRANSITION_START_TOPIC = "/blade_inspection/transition_start"

FSM_PATHS = {
    "BLADE_APPROACH": "approach_blade",
    "BLADE_YELLOW": "yellow",
    "BLADE_YELLOW_TO_RED": "transition_yellow_to_red",
    "BLADE_RED": "red",
    "BLADE_RED_TO_PURPLE": "transition_red_to_purple",
    "BLADE_PURPLE": "purple",
    "BLADE_PURPLE_TO_BLUE": "transition_purple_to_blue",
    "BLADE_BLUE": "blue",
    "BLADE_RETURN": "return_to_hub_front",
}


# ============================== 默认算法参数 ==============================
DEFAULT_UAV_MODEL_NAME = "iris_0"
DEFAULT_WORLD_FRAME = "map"
PREFER_GAZEBO_MODEL_POSE = True

SAMPLE_PERIOD_S = 1.0
SPAN_WINDOW_M = 0.50
MIN_SECTION_POINTS = 3
LOW_PERCENTILE = 2.0
HIGH_PERCENTILE = 98.0
MAX_SAVED_POINTS = 5000
BBOX_UNIQUE_TOLERANCE_M = 1.0e-4
RESET_SPAN_TOLERANCE_M = 0.50

CONTROL_POINT_SCALE_M = 0.24
FLIGHT_POINT_SCALE_M = 0.30
PROJECTION_LINE_WIDTH_M = 0.08
TEXT_HEIGHT_M = 0.55
PUBLISH_RATE_HZ = 10.0
LOG_PERIOD_S = 1.0

ALGORITHM_REVISION = (
    "20260729-control-flight-four-faces-v18-speed-aware-buffer")
VECTOR_EPSILON = 1.0e-8

# 新四面蛇形模式参数。legacy模式仍可通过~generation_mode:=legacy使用。
GENERATION_MODE = "snake"
SNAKE_PATH_POINT_SPACING_M = 0.50
TRANSITION_POINT_SPACING_M = 0.30
TRANSITION_SAFETY_OFFSET_M = 0.50
MIN_VIEW_DISTANCE_M = 1.0
MIN_BLADE_CLEARANCE_M = 0.50
CONTROL_SMOOTH_WINDOW = 3
AXIS_CHANGE_LIMIT_DEG = 10.0
# 每个展向切片只在对应叶片面的边界带内寻找观察点。边界带取截面
# 点数的15%，既能避开单个离群极值，又能让观察点落在真实叶片点云上。
SURFACE_BAND_FRACTION = 0.15
# /blade_points来自多视角累计，可能比最初锁定的物理横截面更完整。
# 生成路径时使用同样的宽椭圆走廊，避免第二次把新补入的叶片表面删掉。
SECTION_GATE_MULTIPLIER = 0.75
SECTION_GATE_SPAN_EXPANSION_RATIO = 0.03
MAX_SECTION_GATE_SPAN_EXPANSION_M = 1.00
TIP_PROBE_DISTANCE_M = 0.80
TIP_PROBE_CLOUD_TIMEOUT_S = 1.0
# 后续观察面逐截面提取极值时允许超出真实叶片边界的最大噪声余量。
# 该余量独立于10倍飞行盒，防止红/紫面把塔筒残点当成叶片表面。
SECTION_CHORD_GATE_MARGIN_M = 0.35
SECTION_NORMAL_GATE_MARGIN_M = 0.25

# 与/inspection_paths的颜色和局部面定义保持一致。
FACE_PLUS_CHORD = "+c"
FACE_MINUS_CHORD = "-c"
FACE_PLUS_NORMAL = "+h"
FACE_MINUS_NORMAL = "-h"
FACE_INFO = {
    FACE_PLUS_CHORD: ("RED", (1.0, 0.0, 0.0)),
    FACE_MINUS_CHORD: ("BLUE", (0.0, 0.3, 1.0)),
    FACE_PLUS_NORMAL: ("YELLOW", (1.0, 0.9, 0.0)),
    FACE_MINUS_NORMAL: ("PURPLE", (0.7, 0.1, 1.0)),
}


def normalize(vector):
    """返回单位向量；无效或长度过小时返回None。"""
    value = np.asarray(vector, dtype=np.float64)
    norm = float(np.linalg.norm(value))
    if not np.all(np.isfinite(value)) or norm < VECTOR_EPSILON:
        return None
    return value / norm


def ros_point(value):
    """numpy三维坐标转换为geometry_msgs/Point。"""
    point = Point()
    point.x = float(value[0])
    point.y = float(value[1])
    point.z = float(value[2])
    return point


def point_array(point):
    """geometry_msgs/Point转换为numpy三维坐标。"""
    return np.asarray((point.x, point.y, point.z), dtype=np.float64)


def ros_color(rgb, alpha=1.0):
    """RGB元组转换为RViz逐点颜色。"""
    color = ColorRGBA()
    color.r, color.g, color.b = [float(value) for value in rgb]
    color.a = float(alpha)
    return color


class GeneratorConfig:
    """集中读取全部私有ROS参数。"""

    def __init__(self):
        self.bbox_topic = rospy.get_param("~bbox_topic", DEFAULT_BBOX_TOPIC)
        self.blade_points_topic = rospy.get_param(
            "~blade_points_topic", DEFAULT_BLADE_POINTS_TOPIC)
        self.hub_topic = rospy.get_param("~hub_topic", DEFAULT_HUB_TOPIC)
        self.rotor_normal_topic = rospy.get_param(
            "~rotor_normal_topic", DEFAULT_ROTOR_NORMAL_TOPIC)
        self.selected_blade_topic = rospy.get_param(
            "~selected_blade_topic", DEFAULT_SELECTED_BLADE_TOPIC)
        self.uav_pose_topic = rospy.get_param(
            "~uav_pose_topic", DEFAULT_UAV_POSE_TOPIC)
        self.gazebo_model_states_topic = rospy.get_param(
            "~gazebo_model_states_topic", DEFAULT_GAZEBO_MODEL_STATES_TOPIC)

        self.markers_topic = rospy.get_param(
            "~markers_topic", DEFAULT_MARKERS_TOPIC)
        self.status_topic = rospy.get_param(
            "~status_topic", DEFAULT_STATUS_TOPIC)

        self.uav_model_name = str(rospy.get_param(
            "~uav_model_name", DEFAULT_UAV_MODEL_NAME))
        self.world_frame = str(rospy.get_param(
            "~world_frame", DEFAULT_WORLD_FRAME))
        self.prefer_gazebo_model_pose = bool(rospy.get_param(
            "~prefer_gazebo_model_pose", PREFER_GAZEBO_MODEL_POSE))

        self.sample_period = max(0.05, float(rospy.get_param(
            "~sample_period", SAMPLE_PERIOD_S)))
        self.span_window = max(0.05, float(rospy.get_param(
            "~span_window", SPAN_WINDOW_M)))
        self.min_section_points = max(3, int(rospy.get_param(
            "~min_section_points", MIN_SECTION_POINTS)))
        self.low_percentile = float(np.clip(rospy.get_param(
            "~low_percentile", LOW_PERCENTILE), 0.0, 20.0))
        self.high_percentile = float(np.clip(rospy.get_param(
            "~high_percentile", HIGH_PERCENTILE), 80.0, 100.0))
        self.max_saved_points = max(1, int(rospy.get_param(
            "~max_saved_points", MAX_SAVED_POINTS)))
        self.reset_span_tolerance = max(0.05, float(rospy.get_param(
            "~reset_span_tolerance", RESET_SPAN_TOLERANCE_M)))

        self.control_point_scale = max(0.03, float(rospy.get_param(
            "~control_point_scale", CONTROL_POINT_SCALE_M)))
        self.flight_point_scale = max(0.03, float(rospy.get_param(
            "~flight_point_scale", FLIGHT_POINT_SCALE_M)))
        self.projection_line_width = max(0.01, float(rospy.get_param(
            "~projection_line_width", PROJECTION_LINE_WIDTH_M)))
        self.text_height = max(0.1, float(rospy.get_param(
            "~text_height", TEXT_HEIGHT_M)))
        self.publish_rate = max(1.0, float(rospy.get_param(
            "~publish_rate", PUBLISH_RATE_HZ)))
        self.log_period = max(0.1, float(rospy.get_param(
            "~log_period", LOG_PERIOD_S)))


class BladeControlFlightPointGenerator:
    """从已有包围盒和叶片点云独立生成控制点/飞行点。"""

    def __init__(self):
        self.config = GeneratorConfig()
        self.lock = threading.RLock()

        # 输入缓存全部使用世界坐标，不在本节点重新识别叶片。
        self.bbox_corners = None
        self.bbox_frame = self.config.world_frame
        self.blade_points = np.empty((0, 3), dtype=np.float64)
        self.blade_points_frame = ""
        self.hub_center = None
        self.rotor_normal = None
        self.uav_position = None
        self.mavros_uav_position = None
        self.gazebo_uav_position = None
        self.uav_position_source = "waiting"
        self.blade_id = 0

        # 历史控制点和飞行点按1秒采样保存。
        self.control_points = []
        self.flight_points = []
        self.flight_point_faces = []
        self.control_segments = []
        self.last_sample_time = None
        self.last_s_min = None
        self.last_s_max = None
        self.last_geometry = None
        self.active_face = None
        self.waiting_reason = "等待输入"

        self.markers_pub = rospy.Publisher(
            self.config.markers_topic, MarkerArray, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher(
            self.config.status_topic, Marker, queue_size=1, latch=True)

        # 即使Gazebo处于暂停状态，也先清除上一个进程遗留的Marker。
        delete = Marker()
        delete.action = Marker.DELETEALL
        self.markers_pub.publish(MarkerArray(markers=[delete]))

        rospy.Subscriber(
            self.config.bbox_topic, Marker, self._bbox_callback, queue_size=1)
        rospy.Subscriber(
            self.config.blade_points_topic, PointCloud2,
            self._blade_points_callback, queue_size=1, buff_size=2 ** 25)
        rospy.Subscriber(
            self.config.hub_topic, PointStamped,
            self._hub_callback, queue_size=1)
        rospy.Subscriber(
            self.config.rotor_normal_topic, Vector3Stamped,
            self._normal_callback, queue_size=1)
        rospy.Subscriber(
            self.config.selected_blade_topic, Int32,
            self._blade_id_callback, queue_size=1)
        rospy.Subscriber(
            self.config.uav_pose_topic, PoseStamped,
            self._uav_pose_callback, queue_size=1)
        if self.config.prefer_gazebo_model_pose and ModelStates is not None:
            rospy.Subscriber(
                self.config.gazebo_model_states_topic, ModelStates,
                self._gazebo_states_callback, queue_size=1)

        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.config.publish_rate),
            self._timer_callback)

        rospy.loginfo(
            "[CONTROL_FLIGHT] standalone generator ready\n"
            "  revision: %s\n"
            "  bbox: %s\n"
            "  blade_points: %s\n"
            "  output: %s\n"
            "  sample_period: %.2fs",
            ALGORITHM_REVISION, self.config.bbox_topic,
            self.config.blade_points_topic, self.config.markers_topic,
            self.config.sample_period)

    # ================================ 输入回调 ================================
    @staticmethod
    def _unique_marker_points(points):
        """从LINE_LIST重复端点中恢复包围盒8个唯一角点。"""
        unique = []
        for item in points:
            value = np.asarray((item.x, item.y, item.z), dtype=np.float64)
            if not np.all(np.isfinite(value)):
                continue
            if all(np.linalg.norm(value - old) > BBOX_UNIQUE_TOLERANCE_M
                   for old in unique):
                unique.append(value)
        return np.asarray(unique, dtype=np.float64)

    def _bbox_callback(self, message):
        if message.action in (Marker.DELETE, Marker.DELETEALL):
            return
        corners = self._unique_marker_points(message.points)
        if len(corners) != 8:
            rospy.logwarn_throttle(
                2.0, "[CONTROL_FLIGHT] /blade_bbox角点数量异常: %d/8",
                len(corners))
            return
        with self.lock:
            self.bbox_corners = corners
            if message.header.frame_id:
                self.bbox_frame = message.header.frame_id

    def _blade_points_callback(self, message):
        values = list(point_cloud2.read_points(
            message, field_names=("x", "y", "z"), skip_nans=True))
        if not values:
            return
        points = np.asarray(values, dtype=np.float64)
        points = points[np.all(np.isfinite(points), axis=1)]
        if len(points) == 0:
            return
        with self.lock:
            self.blade_points = points
            self.blade_points_frame = (
                message.header.frame_id or self.bbox_frame)

    def _hub_callback(self, message):
        value = np.asarray(
            (message.point.x, message.point.y, message.point.z),
            dtype=np.float64)
        if not np.all(np.isfinite(value)):
            return
        with self.lock:
            self.hub_center = value

    def _normal_callback(self, message):
        value = normalize(
            (message.vector.x, message.vector.y, message.vector.z))
        if value is None:
            return
        with self.lock:
            self.rotor_normal = value

    def _blade_id_callback(self, message):
        blade_id = int(message.data)
        with self.lock:
            if self.blade_id != 0 and blade_id != self.blade_id:
                self._clear_history_locked("Blade ID切换")
            self.blade_id = blade_id

    def _uav_pose_callback(self, message):
        """MAVROS局部位姿只在没有Gazebo世界位姿时使用。"""
        value = np.asarray(
            (message.pose.position.x, message.pose.position.y,
             message.pose.position.z), dtype=np.float64)
        if not np.all(np.isfinite(value)):
            return
        with self.lock:
            self.mavros_uav_position = value
            if (not self.config.prefer_gazebo_model_pose or
                    self.gazebo_uav_position is None):
                self.uav_position = value
                self.uav_position_source = "mavros_local"

    def _gazebo_states_callback(self, message):
        """仿真优先使用与配准点云相同原点的Gazebo世界位姿。"""
        try:
            index = message.name.index(self.config.uav_model_name)
        except ValueError:
            rospy.logwarn_throttle(
                5.0, "[CONTROL_FLIGHT] Gazebo中没有模型%s",
                self.config.uav_model_name)
            return
        pose = message.pose[index]
        value = np.asarray(
            (pose.position.x, pose.position.y, pose.position.z),
            dtype=np.float64)
        if not np.all(np.isfinite(value)):
            return
        with self.lock:
            self.gazebo_uav_position = value
            self.uav_position = value
            self.uav_position_source = "gazebo_world"

    # =============================== 坐标与几何 ===============================
    def _clear_history_locked(self, reason):
        self.control_points = []
        self.flight_points = []
        self.flight_point_faces = []
        self.control_segments = []
        self.last_sample_time = None
        self.last_s_min = None
        self.last_s_max = None
        self.active_face = None
        rospy.loginfo("[CONTROL_FLIGHT] 清空历史点: %s", reason)

    def _build_geometry_locked(self):
        """由现有盒子、Hub和法向恢复(span,chord,normal)及局部边界。"""
        if self.bbox_corners is None:
            self.waiting_reason = "等待 /blade_bbox"
            return None
        if self.hub_center is None:
            self.waiting_reason = "等待 /hub_center"
            return None
        if self.rotor_normal is None:
            self.waiting_reason = "等待 /rotor_normal"
            return None

        normal = self.rotor_normal.copy()
        box_center = np.mean(self.bbox_corners, axis=0)
        span_hint = box_center - self.hub_center
        span_hint -= np.dot(span_hint, normal) * normal
        span = normalize(span_hint)

        # 盒子中心过近时，使用叶片点云在转子平面内的主方向兜底。
        if span is None and len(self.blade_points) >= 3:
            centered = self.blade_points - np.mean(self.blade_points, axis=0)
            centered -= np.outer(np.dot(centered, normal), normal)
            covariance = np.dot(centered.T, centered)
            eigenvalues, eigenvectors = np.linalg.eigh(covariance)
            span = normalize(eigenvectors[:, int(np.argmax(eigenvalues))])
        if span is None:
            self.waiting_reason = "无法恢复叶片展向"
            return None

        # span必须保持Hub指向盒子/叶尖，防止起点终点交换。
        if np.dot(span, box_center - self.hub_center) < 0.0:
            span = -span
        chord = normalize(np.cross(normal, span))
        if chord is None:
            self.waiting_reason = "叶片局部坐标退化"
            return None
        span = normalize(np.cross(chord, normal))

        delta = self.bbox_corners - self.hub_center
        local_corners = np.column_stack((
            np.dot(delta, span), np.dot(delta, chord),
            np.dot(delta, normal)))
        bounds = (
            float(np.min(local_corners[:, 0])),
            float(np.max(local_corners[:, 0])),
            float(np.min(local_corners[:, 1])),
            float(np.max(local_corners[:, 1])),
            float(np.min(local_corners[:, 2])),
            float(np.max(local_corners[:, 2])))
        return self.hub_center.copy(), span, chord, normal, bounds

    @staticmethod
    def _project_world(points, hub, span, chord, normal):
        delta = np.asarray(points, dtype=np.float64) - hub
        return np.column_stack((
            np.dot(delta, span), np.dot(delta, chord),
            np.dot(delta, normal)))

    @staticmethod
    def _local_to_world(local, hub, span, chord, normal):
        values = np.asarray(local, dtype=np.float64)
        return (hub + values[..., 0, None] * span +
                values[..., 1, None] * chord +
                values[..., 2, None] * normal)

    def _estimate_control_local_locked(self, geometry, face):
        """在UAV朝向侧生成位于叶片宽度中间的表面控制点。

        展向坐标固定在UAV当前位置，横向坐标固定在截面稳健宽度中点；
        再使用中点邻域点估计朝向侧表面深度。这样不会因离散点云恰好
        缺少中点采样而把控制点拉向叶片一侧。
        """
        hub, span, chord, normal, bounds = geometry
        s_min, s_max, c_min, c_max, h_min, h_max = bounds
        if self.uav_position is None:
            self.waiting_reason = "等待无人机世界位姿"
            return None
        if len(self.blade_points) < self.config.min_section_points:
            self.waiting_reason = "叶片点云数量不足"
            return None
        if (self.blade_points_frame and self.bbox_frame and
                self.blade_points_frame != self.bbox_frame):
            self.waiting_reason = "点云与包围盒frame不一致"
            return None

        local_points = self._project_world(
            self.blade_points, hub, span, chord, normal)
        uav_s = float(np.dot(self.uav_position - hub, span))
        sample_s = float(np.clip(uav_s, s_min, s_max))
        mask = np.abs(local_points[:, 0] - sample_s) <= self.config.span_window
        section = local_points[mask]

        # 当前截面过稀时，选取展向距离最近的点组成局部截面。
        if len(section) < self.config.min_section_points:
            order = np.argsort(np.abs(local_points[:, 0] - sample_s))
            count = min(len(local_points), max(
                self.config.min_section_points, 20))
            section = local_points[order[:count]]
        if len(section) < self.config.min_section_points:
            self.waiting_reason = "当前展向截面点云不足"
            return None

        c_low, h_low = np.percentile(
            section[:, 1:3], self.config.low_percentile, axis=0)
        c_high, h_high = np.percentile(
            section[:, 1:3], self.config.high_percentile, axis=0)
        # 面内坐标使用整个真实叶片包围盒的几何中线，不再跟随某个
        # 截面点云的单侧覆盖偏移。截面点云仍用于严格确认当前s位置
        # 确实存在可观察叶片点。
        c_mid = 0.5 * float(c_min + c_max)
        h_mid = 0.5 * float(h_min + h_max)

        if face == FACE_PLUS_CHORD:
            surface_axis, transverse_axis = 1, 2
            transverse_mid = h_mid
            transverse_scale = max(float(h_high - h_low), 0.02)
            surface_percentile = self.config.high_percentile
        elif face == FACE_MINUS_CHORD:
            surface_axis, transverse_axis = 1, 2
            transverse_mid = h_mid
            transverse_scale = max(float(h_high - h_low), 0.02)
            surface_percentile = self.config.low_percentile
        elif face == FACE_PLUS_NORMAL:
            surface_axis, transverse_axis = 2, 1
            transverse_mid = c_mid
            transverse_scale = max(float(c_high - c_low), 0.02)
            surface_percentile = self.config.high_percentile
        elif face == FACE_MINUS_NORMAL:
            surface_axis, transverse_axis = 2, 1
            transverse_mid = c_mid
            transverse_scale = max(float(c_high - c_low), 0.02)
            surface_percentile = self.config.low_percentile
        else:
            self.waiting_reason = "无法确定控制点所在叶片表面"
            return None

        # 只用(s,横向)最接近目标中点的局部邻域估计表面深度，避免叶片
        # 扭转或截面弯曲时使用整个截面的单一极值。
        span_scale = max(self.config.span_window, 0.05)
        proximity = (
            ((section[:, 0] - sample_s) / span_scale) ** 2 +
            ((section[:, transverse_axis] - transverse_mid) /
             transverse_scale) ** 2)
        neighbor_count = min(
            len(section), max(self.config.min_section_points,
                              min(64, int(2.0 * np.sqrt(len(section))))))
        if neighbor_count < len(section):
            indices = np.argpartition(
                proximity, neighbor_count - 1)[:neighbor_count]
            neighborhood = section[indices]
        else:
            neighborhood = section
        surface_value = float(np.percentile(
            neighborhood[:, surface_axis], surface_percentile))

        control = np.asarray((sample_s, c_mid, h_mid), dtype=np.float64)
        control[transverse_axis] = transverse_mid
        control[surface_axis] = surface_value
        return control

    @staticmethod
    def _select_cross_face(uav_c, uav_h, bounds):
        """根据UAV相对盒心的归一化方向选择四个长面之一。

        归一化可以兼容非正方形横截面。弦向占比更大时选择+c/-c面，
        法向占比更大时选择+h/-h面。
        """
        _, _, c_min, c_max, h_min, h_max = bounds
        c_center = 0.5 * (c_min + c_max)
        h_center = 0.5 * (h_min + h_max)
        c_half = max(0.5 * (c_max - c_min), VECTOR_EPSILON)
        h_half = max(0.5 * (h_max - h_min), VECTOR_EPSILON)
        c_delta = float(uav_c - c_center)
        h_delta = float(uav_h - h_center)
        c_score = abs(c_delta) / c_half
        h_score = abs(h_delta) / h_half

        if c_score >= h_score:
            return FACE_PLUS_CHORD if c_delta >= 0.0 else FACE_MINUS_CHORD
        return FACE_PLUS_NORMAL if h_delta >= 0.0 else FACE_MINUS_NORMAL

    def _select_uav_face_locked(self, geometry):
        """把UAV世界位置转换到叶片横截面并选择对应巡检面。"""
        if self.uav_position is None:
            return None
        hub, span, chord, normal, bounds = geometry
        uav_delta = self.uav_position - hub
        uav_c = float(np.dot(uav_delta, chord))
        uav_h = float(np.dot(uav_delta, normal))
        return self._select_cross_face(uav_c, uav_h, bounds)

    def _flight_local_locked(self, control_local, geometry, face=None):
        """把叶片控制点投影到UAV方向对应的四个巡检长面之一。"""
        hub, span, chord, normal, bounds = geometry
        _, _, c_min, c_max, h_min, h_max = bounds
        if face is None:
            face = self._select_uav_face_locked(geometry)
        if face is None:
            return None
        result = control_local.copy()
        if face == FACE_PLUS_CHORD:
            result[1] = c_max
        elif face == FACE_MINUS_CHORD:
            result[1] = c_min
        elif face == FACE_PLUS_NORMAL:
            result[2] = h_max
        elif face == FACE_MINUS_NORMAL:
            result[2] = h_min
        else:
            raise ValueError("未知巡检面: %s" % face)
        return result

    def _check_bbox_reset_locked(self, geometry):
        s_min, s_max = geometry[4][0], geometry[4][1]
        reset = False
        if self.last_s_min is not None:
            reset = (
                abs(s_min - self.last_s_min) >
                self.config.reset_span_tolerance or
                s_max < self.last_s_max - self.config.reset_span_tolerance)
        if reset:
            self._clear_history_locked("检测到包围盒重新初始化")
        self.last_s_min = s_min
        self.last_s_max = s_max

    # ================================ 点生成 =================================
    def _sample_locked(self, now_sec, geometry):
        if (self.last_sample_time is not None and
                now_sec < self.last_sample_time):
            self._clear_history_locked("ROS时间回退")
        if (self.last_sample_time is not None and
                now_sec - self.last_sample_time < self.config.sample_period):
            return

        face = self.active_face or self._select_uav_face_locked(geometry)
        if face is None:
            self.waiting_reason = "无法判断UAV所在巡检面"
            return
        control_local = self._estimate_control_local_locked(geometry, face)
        if control_local is None:
            return
        flight_local = self._flight_local_locked(
            control_local, geometry, face)
        hub, span, chord, normal, _ = geometry
        pair_world = self._local_to_world(
            np.vstack((control_local, flight_local)), hub,
            span, chord, normal)
        control_world, flight_world = pair_world[0], pair_world[1]

        self.control_points.append(control_world.copy())
        self.flight_points.append(flight_world.copy())
        self.flight_point_faces.append(face)
        self.control_segments.append(
            (control_world.copy(), flight_world.copy()))
        if len(self.control_points) > self.config.max_saved_points:
            self.control_points = self.control_points[-self.config.max_saved_points:]
            self.flight_points = self.flight_points[-self.config.max_saved_points:]
            self.flight_point_faces = self.flight_point_faces[
                -self.config.max_saved_points:]
            self.control_segments = self.control_segments[-self.config.max_saved_points:]
        self.last_sample_time = now_sec
        self.waiting_reason = "RUNNING"

    # ================================ RViz显示 ================================
    @staticmethod
    def _base_marker(frame_id, stamp, namespace, marker_id, marker_type):
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = stamp
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def _publish_markers_locked(self, stamp):
        frame_id = self.bbox_frame or self.config.world_frame
        markers = MarkerArray()
        delete = Marker()
        delete.action = Marker.DELETEALL
        markers.markers.append(delete)

        control = self._base_marker(
            frame_id, stamp, "standalone_control_points", 0,
            Marker.SPHERE_LIST)
        control.scale.x = control.scale.y = control.scale.z = (
            self.config.control_point_scale)
        control.color.r, control.color.g = 0.0, 1.0
        control.color.b, control.color.a = 1.0, 1.0
        control.points = [ros_point(value) for value in self.control_points]
        markers.markers.append(control)

        flight = self._base_marker(
            frame_id, stamp, "standalone_flight_points", 1,
            Marker.SPHERE_LIST)
        flight.scale.x = flight.scale.y = flight.scale.z = (
            self.config.flight_point_scale)
        flight.color.r, flight.color.g = 1.0, 0.1
        flight.color.b, flight.color.a = 0.8, 1.0
        flight.points = [ros_point(value) for value in self.flight_points]
        flight.colors = [
            ros_color(FACE_INFO.get(face, ("", (1.0, 0.1, 0.8)))[1])
            for face in self.flight_point_faces
        ]
        markers.markers.append(flight)

        lines = self._base_marker(
            frame_id, stamp, "standalone_projection_lines", 2,
            Marker.LINE_LIST)
        lines.scale.x = self.config.projection_line_width
        lines.color.r, lines.color.g = 1.0, 1.0
        lines.color.b, lines.color.a = 0.1, 0.9
        for first, second in self.control_segments:
            lines.points.extend((ros_point(first), ros_point(second)))
        markers.markers.append(lines)

        self.markers_pub.publish(markers)

    def _publish_status_locked(self, stamp, geometry):
        frame_id = self.bbox_frame or self.config.world_frame
        marker = self._base_marker(
            frame_id, stamp, "standalone_control_flight_status", 0,
            Marker.TEXT_VIEW_FACING)
        marker.scale.z = self.config.text_height
        marker.color.r, marker.color.g = 0.2, 1.0
        marker.color.b, marker.color.a = 0.8, 1.0

        if geometry is not None:
            hub, span, chord, normal, bounds = geometry
            s_min, s_max, c_min, c_max, h_min, h_max = bounds
            text_local = np.asarray((
                0.5 * (s_min + s_max), c_max + self.config.text_height,
                0.5 * (h_min + h_max)), dtype=np.float64)
            text_world = self._local_to_world(
                text_local[None, :], hub, span, chord, normal)[0]
            marker.pose.position = ros_point(text_world)
            if self.active_face is None:
                side = "--"
            else:
                color_name = FACE_INFO[self.active_face][0]
                side = "%s %s" % (color_name, self.active_face)
            marker.text = (
                "Standalone Control / Flight\n"
                "Blade ID: %d\nSamples: %d\n"
                "Period: %.1f s\nUAV source: %s\n"
                "Flight side: %s\nStatus: %s" % (
                    self.blade_id, len(self.control_points),
                    self.config.sample_period, self.uav_position_source,
                    side, self.waiting_reason))
        else:
            marker.header.frame_id = self.config.world_frame
            marker.pose.position.z = 2.0
            marker.text = "Standalone Control / Flight\n" + self.waiting_reason
        self.status_pub.publish(marker)

    def _timer_callback(self, _event):
        stamp = rospy.Time.now()
        now_sec = float(stamp.to_sec())
        with self.lock:
            geometry = self._build_geometry_locked()
            if geometry is not None:
                self._check_bbox_reset_locked(geometry)
                self.active_face = self._select_uav_face_locked(geometry)
                self._sample_locked(now_sec, geometry)
                self.last_geometry = geometry
            self._publish_markers_locked(stamp)
            self._publish_status_locked(stamp, geometry)

            rospy.loginfo_throttle(
                self.config.log_period,
                "[CONTROL_FLIGHT] Blade=%d samples=%d source=%s face=%s status=%s",
                self.blade_id, len(self.control_points),
                self.uav_position_source,
                self.active_face or "--", self.waiting_reason)


class BladeSnakePathGenerator:
    """根据结构化包围盒生成固定四色蛇形路线及安全端部转移。

    每个InspectionPoint同时保存flight_point和observation_point，因此
    两者天然共用path_id、point_index、progress_s和时间戳，不会错位。
    control_point仅作为工程旧命名的兼容别名。
    """

    PATH_ORDER = (
        "approach_blade",
        "yellow", "transition_yellow_to_red", "red",
        "transition_red_to_purple", "purple",
        "transition_purple_to_blue", "blue",
        "return_to_hub_front")
    FACE_COLORS = {
        "yellow": (1.0, 0.9, 0.0),
        "red": (1.0, 0.0, 0.0),
        "purple": (0.7, 0.1, 1.0),
        "blue": (0.0, 0.3, 1.0),
        "transition": (1.0, 0.55, 0.0),
    }

    def __init__(self):
        self.lock = threading.RLock()
        self.bbox_topic = rospy.get_param(
            "~bbox_state_topic", "/blade_bbox/state")
        self.blade_points_topic = rospy.get_param(
            "~blade_points_topic", DEFAULT_BLADE_POINTS_TOPIC)
        self.paths_topic = rospy.get_param(
            "~snake_paths_topic", DEFAULT_SNAKE_PATHS_TOPIC)
        self.markers_topic = rospy.get_param(
            "~snake_markers_topic", DEFAULT_SNAKE_MARKERS_TOPIC)
        self.approach_topic = rospy.get_param(
            "~approach_point_topic", DEFAULT_APPROACH_POINT_TOPIC)
        self.requested_path_topic = rospy.get_param(
            "~requested_path_topic", DEFAULT_REQUESTED_PATH_TOPIC)
        self.active_point_topic = rospy.get_param(
            "~active_point_topic", DEFAULT_ACTIVE_POINT_TOPIC)
        self.transition_start_topic = rospy.get_param(
            "~transition_start_topic", DEFAULT_TRANSITION_START_TOPIC)
        self.fsm_state_topic = str(rospy.get_param(
            "~fsm_state_topic", "/wtb/climb/fsm_state"))
        self.current_blade_topic = str(rospy.get_param(
            "~current_blade_topic",
            "/wtb/blade_inspection/current_blade_id"))
        self.path_spacing = max(0.05, float(rospy.get_param(
            "~path_point_spacing", SNAKE_PATH_POINT_SPACING_M)))
        self.transition_spacing = max(0.05, float(rospy.get_param(
            "~transition_point_spacing", TRANSITION_POINT_SPACING_M)))
        self.transition_safety = max(0.05, float(rospy.get_param(
            "~transition_safety_offset", TRANSITION_SAFETY_OFFSET_M)))
        self.min_view_distance = max(0.05, float(rospy.get_param(
            "~min_view_distance", MIN_VIEW_DISTANCE_M)))
        self.min_blade_clearance = max(0.0, float(rospy.get_param(
            "~min_blade_clearance", MIN_BLADE_CLEARANCE_M)))
        self.span_window = max(0.05, float(rospy.get_param(
            "~span_window", SPAN_WINDOW_M)))
        self.min_section_points = max(3, int(rospy.get_param(
            "~min_section_points", MIN_SECTION_POINTS)))
        self.rolling_lookahead_points = max(1, int(rospy.get_param(
            "~rolling_lookahead_points", 8)))
        # 固定8个点只对应4m路径。飞控使用2.2m指令前视后，留给滚动
        # 规划补点的距离不足1秒。按“任务速度×缓冲时间+指令前视”动态
        # 计算储备点数，使提速后仍有稳定的前方路径队列。
        self.rolling_buffer_seconds = max(0.5, float(rospy.get_param(
            "~rolling_buffer_seconds", 3.0)))
        self.rolling_inspection_speed = max(0.05, float(rospy.get_param(
            "~rolling_inspection_speed", 2.0)))
        self.rolling_transition_speed = max(0.05, float(rospy.get_param(
            "~rolling_transition_speed", 2.0)))
        self.rolling_inspection_command_lookahead = max(
            0.0, float(rospy.get_param(
                "~rolling_inspection_command_lookahead", 2.2)))
        self.rolling_transition_command_lookahead = max(
            0.0, float(rospy.get_param(
                "~rolling_transition_command_lookahead", 0.8)))
        self.rolling_min_section_points = max(
            self.min_section_points, int(rospy.get_param(
                "~rolling_min_section_points", 6)))
        self.low_percentile = float(np.clip(rospy.get_param(
            "~low_percentile", LOW_PERCENTILE), 0.0, 20.0))
        self.high_percentile = float(np.clip(rospy.get_param(
            "~high_percentile", HIGH_PERCENTILE), 80.0, 100.0))
        self.control_smooth_window = max(1, int(rospy.get_param(
            "~control_smooth_window", CONTROL_SMOOTH_WINDOW)))
        self.surface_band_fraction = float(np.clip(rospy.get_param(
            "~surface_band_fraction", SURFACE_BAND_FRACTION),
            0.05, 0.35))
        self.section_gate_multiplier = max(0.75, float(rospy.get_param(
            "~section_gate_multiplier", SECTION_GATE_MULTIPLIER)))
        self.section_gate_span_expansion_ratio = max(0.0, float(
            rospy.get_param("~section_gate_span_expansion_ratio",
                            SECTION_GATE_SPAN_EXPANSION_RATIO)))
        self.max_section_gate_span_expansion = max(0.0, float(
            rospy.get_param("~max_section_gate_span_expansion",
                            MAX_SECTION_GATE_SPAN_EXPANSION_M)))
        self.section_chord_gate_margin = max(0.0, float(rospy.get_param(
            "~section_chord_gate_margin",
            SECTION_CHORD_GATE_MARGIN_M)))
        self.section_normal_gate_margin = max(0.0, float(rospy.get_param(
            "~section_normal_gate_margin",
            SECTION_NORMAL_GATE_MARGIN_M)))
        self.axis_change_limit = math.radians(max(1.0, float(
            rospy.get_param("~axis_change_limit_deg",
                            AXIS_CHANGE_LIMIT_DEG))))
        self.tip_probe_distance = max(0.1, float(rospy.get_param(
            "~tip_probe_distance", TIP_PROBE_DISTANCE_M)))
        self.tip_probe_cloud_timeout = max(0.2, float(rospy.get_param(
            "~tip_probe_cloud_timeout", TIP_PROBE_CLOUD_TIMEOUT_S)))
        self.publish_rate = max(1.0, float(rospy.get_param(
            "~publish_rate", PUBLISH_RATE_HZ)))

        self.bbox = None
        self.active_blade_id = 0
        self.transition_start = None
        self.blade_points = np.empty((0, 3), dtype=np.float64)
        self.blade_points_frame = ""
        self.blade_points_stamp = rospy.Time(0)
        # 切换Blade ID后，只接收不早于新包围盒的/blade_points，
        # 防止新包围盒与上一片锁存点云短暂配对。
        self.required_blade_points_stamp = rospy.Time(0)
        self.last_axes = None
        # 飞行盒横截面在橙色接近段开始时锁定。本轮仍允许s_max增长，
        # 但+c/-c/+h/-h四个飞行面不再随累计点云前后移动。
        self.locked_flight_bounds = None
        self.last_paths = {}
        # 保存本轮已经实际请求过的路径，用于持续显示已完成面的飞行点、
        # 观察点和连线；绝不包含尚未请求的后续面。
        self.display_paths = {}
        # 已完成叶片的路径单独归档，切到下一片时仍在RViz保留。
        self.archived_display_paths = []
        # 每条路径允许在RViz显示到的点数。当前段随飞机目标索引逐点增长，
        # 已完成段在换面时固定为整段长度。
        self.visible_point_counts = {}
        self.active_point_indices = {}
        self.path_total_counts = {}
        # Yellow末端探测只允许一个有界探测点；真实包围盒一旦继续增长，
        # 立即清除探测状态并回到正常滚动路径。
        self.tip_probe_base_s = None
        self.tip_probe_index = None
        self.tip_probe_completed = False
        # 圆弧转移段首次生成后锁定完整世界坐标路径。后续点云只负责
        # 累计叶片表面，不能让正在执行的圆弧重新采样、缩短或变形。
        self.transition_path_cache = {}
        self.path_version = 0
        self.last_path_signature = None
        # 任务状态机按需请求当前段。空字符串表示尚未开始或任务已结束。
        self.requested_path_id = ""
        self.master_state = ""
        self.master_blade_id = 0
        self.waiting_reason = "等待结构化包围盒"

        self.paths_pub = rospy.Publisher(
            self.paths_topic, InspectionPathArray, queue_size=1, latch=True)
        self.markers_pub = rospy.Publisher(
            self.markers_topic, MarkerArray, queue_size=1, latch=True)
        self.approach_pub = rospy.Publisher(
            self.approach_topic, PointStamped, queue_size=1, latch=True)
        rospy.Subscriber(self.bbox_topic, BladeBBox,
                         self._bbox_callback, queue_size=1)
        rospy.Subscriber(self.blade_points_topic, PointCloud2,
                         self._blade_points_callback, queue_size=1,
                         buff_size=2 ** 25)
        rospy.Subscriber(self.requested_path_topic, String,
                         self._requested_path_callback, queue_size=1)
        rospy.Subscriber(self.active_point_topic, InspectionPoint,
                         self._active_point_callback, queue_size=1)
        rospy.Subscriber(self.transition_start_topic, PointStamped,
                         self._transition_start_callback, queue_size=1)
        rospy.Subscriber(self.fsm_state_topic, String,
                         self._fsm_state_callback, queue_size=1)
        rospy.Subscriber(self.current_blade_topic, Int32,
                         self._current_blade_callback, queue_size=1)
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.publish_rate), self._timer_callback)
        rospy.loginfo(
            "[SNAKE_PATH] ready bbox=%s cloud=%s request=%s active=%s "
            "output=%s",
            self.bbox_topic, self.blade_points_topic,
            self.requested_path_topic, self.active_point_topic,
            self.paths_topic)

    def _transition_start_callback(self, message):
        start = point_array(message.point)
        if not np.all(np.isfinite(start)):
            return
        with self.lock:
            self.transition_start = start

    def _fsm_state_callback(self, message):
        state = str(message.data or "").strip()
        requested = FSM_PATHS.get(state, "")
        with self.lock:
            if state == self.master_state:
                return
            self.master_state = state
            self.last_paths = {}
        self._requested_path_callback(String(data=requested))

    def _current_blade_callback(self, message):
        blade_id = int(message.data)
        if not 1 <= blade_id <= 3:
            return
        with self.lock:
            if blade_id == self.master_blade_id:
                return
            self.master_blade_id = blade_id
            self._reset_current_blade_paths_locked(
                archive=True, required_cloud_stamp=rospy.Time.now())
            self.bbox = None
            self.active_blade_id = blade_id
            self.requested_path_id = FSM_PATHS.get(self.master_state, "")
            self.waiting_reason = "等待Blade%d的新观察盒和点云" % blade_id

    def _reset_current_blade_paths_locked(
            self, archive=True, required_cloud_stamp=None):
        """重置当前叶片计算缓存；已完成可视化按Blade ID归档。"""
        if archive and self.active_blade_id and self.display_paths:
            for path_id, path in self.display_paths.items():
                self.archived_display_paths.append(
                    (int(self.active_blade_id), path_id,
                     copy.deepcopy(path)))
        self.last_axes = None
        self.locked_flight_bounds = None
        self.last_paths = {}
        self.display_paths = {}
        self.visible_point_counts = {}
        self.active_point_indices = {}
        self.path_total_counts = {}
        self.transition_path_cache = {}
        self.tip_probe_base_s = None
        self.tip_probe_index = None
        self.tip_probe_completed = False
        self.last_path_signature = None
        # 三叶片顺序切换时，旧叶片累计云不得参与新叶片的任何截面计算。
        self.blade_points = np.empty((0, 3), dtype=np.float64)
        self.blade_points_frame = ""
        self.blade_points_stamp = rospy.Time(0)
        self.required_blade_points_stamp = (
            rospy.Time(0) if required_cloud_stamp is None
            else required_cloud_stamp)

    def _active_point_callback(self, message):
        """当前执行目标每推进一个索引，RViz才多显示一个点对。"""
        path_id = str(message.path_id).strip()
        if path_id not in self.PATH_ORDER:
            return
        visible_count = max(0, int(message.point_index) + 1)
        with self.lock:
            self.visible_point_counts[path_id] = max(
                self.visible_point_counts.get(path_id, 0),
                visible_count)
            self.active_point_indices[path_id] = max(
                self.active_point_indices.get(path_id, -1),
                int(message.point_index))

    def _requested_path_callback(self, message):
        """切换按需规划段；历史路径保留到下一轮黄色面开始。"""
        requested = str(message.data).strip()
        if requested and requested not in self.PATH_ORDER:
            rospy.logwarn("[SNAKE_PATH] 忽略未知路径请求: %s", requested)
            return
        with self.lock:
            expected = FSM_PATHS.get(self.master_state, "")
            if self.master_state and requested != expected:
                rospy.logwarn_throttle(
                    2.0, "[SNAKE_PATH] 忽略与总FSM不一致的路径请求: "
                    "%s (expected=%s state=%s)", requested or "NONE",
                    expected or "NONE", self.master_state)
                return
            if requested == self.requested_path_id:
                return
            previous = self.requested_path_id
            if previous and requested and previous != requested:
                # 正常换段发生在上一段全部到达之后，此时把上一段完整固定。
                previous_path = self.display_paths.get(previous)
                if previous_path is not None:
                    self.visible_point_counts[previous] = len(
                        previous_path.points)
            # approach_blade是一片叶片的新轮次入口。如果Blade ID没有
            # 改变（例如同一片重新启动），也必须清除本轮计算缓存；归档
            # 路径继续显示，不会误参与新一轮控制。
            if requested == "approach_blade" and previous == "":
                required_stamp = (
                    None if self.bbox is None
                    else self.bbox.header.stamp)
                self._reset_current_blade_paths_locked(
                    archive=True, required_cloud_stamp=required_stamp)
            if not requested:
                # 下一片叶片必须重新收到任务节点发布的实时无人机起点。
                self.transition_start = None
            self.requested_path_id = requested
            if requested != "yellow":
                self.tip_probe_base_s = None
                self.tip_probe_index = None
                self.tip_probe_completed = False
            self.last_path_signature = None
            self.waiting_reason = (
                "等待任务请求当前路径" if not requested
                else "准备路径 " + requested)
            rospy.loginfo("[SNAKE_PATH] 当前按需规划段: %s",
                          requested or "NONE")

    def _bbox_callback(self, message):
        if not message.valid:
            return
        with self.lock:
            blade_id = int(message.blade_id)
            if self.master_blade_id and blade_id != self.master_blade_id:
                return
            if self.active_blade_id and blade_id != self.active_blade_id:
                self._reset_current_blade_paths_locked(
                    archive=True,
                    required_cloud_stamp=message.header.stamp)
            elif self.bbox is not None:
                new_status = str(message.status)
                old_status = str(self.bbox.status)
                new_alignment = (
                    new_status.split("|", 1)[1]
                    if "|" in new_status else "")
                old_alignment = (
                    old_status.split("|", 1)[1]
                    if "|" in old_status else "")
                alignment_update = (
                    new_alignment.startswith("YELLOW_ALIGNED_") and
                    new_alignment != old_alignment)
                old_long = normalize(self._vector(self.bbox.e_long))
                new_long = normalize(self._vector(message.e_long))
                if ((message.frozen or alignment_update) and
                        old_long is not None and new_long is not None):
                    angle = math.degrees(math.acos(float(np.clip(
                        abs(np.dot(old_long, new_long)), -1.0, 1.0))))
                    if alignment_update or angle >= 0.25:
                        # 黄色面巡检一部分后即可用实际观察点提前修正。
                        # 已经下发的黄色前缀会在_build_paths_locked中保持
                        # 原世界坐标，只允许尚未执行的后缀转入新方向。
                        self.last_axes = None
                        if message.frozen:
                            # 最终确认后允许后续三面直接使用重建横截面。
                            self.locked_flight_bounds = None
                        else:
                            # 早期对齐后立即采用新正交坐标下的同一10倍
                            # 净空边界；已执行黄色点仍由世界坐标前缀锁定。
                            self.locked_flight_bounds = (
                                float(message.flight_width_min),
                                float(message.flight_width_max),
                                float(message.flight_thickness_min),
                                float(message.flight_thickness_max))
                        self.transition_path_cache.clear()
                        for path_id in (
                                "transition_yellow_to_red", "red",
                                "transition_red_to_purple", "purple",
                                "transition_purple_to_blue", "blue",
                                "return_to_hub_front"):
                            self.display_paths.pop(path_id, None)
                            self.visible_point_counts.pop(path_id, None)
                            self.active_point_indices.pop(path_id, None)
                            self.path_total_counts.pop(path_id, None)
                        self.last_path_signature = None
                        rospy.logwarn(
                            "[SNAKE_PATH] 接受黄色观察点%s展向校正: "
                            "%.2fdeg；锁定已执行黄色前缀，重建后续路径",
                            "最终" if message.frozen else "早期",
                            angle)
            self.active_blade_id = blade_id
            self.bbox = message

    def _blade_points_callback(self, message):
        with self.lock:
            required_stamp = self.required_blade_points_stamp
        if (required_stamp != rospy.Time(0) and
                message.header.stamp < required_stamp):
            rospy.loginfo_throttle(
                1.0, "[SNAKE_PATH] 丢弃上一片叶片的迟到点云")
            return
        values = list(point_cloud2.read_points(
            message, field_names=("x", "y", "z"), skip_nans=True))
        if not values:
            return
        with self.lock:
            # 解析点云期间可能刚好发生Blade切换，因此进入锁后再次核验。
            if (self.required_blade_points_stamp != rospy.Time(0) and
                    message.header.stamp <
                    self.required_blade_points_stamp):
                return
            self.blade_points = np.asarray(values, dtype=np.float64)
            self.blade_points_frame = message.header.frame_id
            self.blade_points_stamp = message.header.stamp
            self.required_blade_points_stamp = rospy.Time(0)

    @staticmethod
    def _vector(message):
        return np.asarray((message.x, message.y, message.z), dtype=np.float64)

    def _geometry_locked(self):
        if self.bbox is None or not self.bbox.valid:
            self.waiting_reason = "等待有效 /blade_bbox/state"
            return None
        origin = np.asarray(
            (self.bbox.origin.x, self.bbox.origin.y, self.bbox.origin.z),
            dtype=np.float64)
        e_long = normalize(self._vector(self.bbox.e_long))
        e_width = normalize(self._vector(self.bbox.e_width))
        e_thickness = normalize(self._vector(self.bbox.e_thickness))
        if any(value is None for value in (e_long, e_width, e_thickness)):
            self.waiting_reason = "包围盒局部轴无效"
            return None
        # 去除小量非正交误差，并用叉乘强制右手系。
        e_width = normalize(e_width - np.dot(e_width, e_long) * e_long)
        right_thickness = normalize(np.cross(e_long, e_width))
        if e_width is None or right_thickness is None:
            self.waiting_reason = "包围盒局部坐标退化"
            return None
        if np.dot(right_thickness, e_thickness) < 0.0:
            # 拒绝让颜色交换：只修正厚度轴，不翻转已经命名的width轴。
            right_thickness = -right_thickness
            e_width = -e_width
            right_thickness = normalize(np.cross(e_long, e_width))

        axes = np.vstack((e_long, e_width, right_thickness))
        if self.last_axes is not None:
            changes = [math.acos(float(np.clip(
                np.dot(axes[index], self.last_axes[index]), -1.0, 1.0)))
                       for index in range(3)]
            if max(changes) > self.axis_change_limit:
                self.waiting_reason = (
                    "局部轴突变%.1fdeg，保持上一组路径" %
                    math.degrees(max(changes)))
                return None
        self.last_axes = axes.copy()
        bounds = (
            float(self.bbox.s_min), float(self.bbox.s_max),
            float(self.bbox.blade_width_min),
            float(self.bbox.blade_width_max),
            float(self.bbox.blade_thickness_min),
            float(self.bbox.blade_thickness_max),
            float(self.bbox.flight_width_min),
            float(self.bbox.flight_width_max),
            float(self.bbox.flight_thickness_min),
            float(self.bbox.flight_thickness_max))
        if (self.requested_path_id == "approach_blade" and
                self.locked_flight_bounds is None):
            self.locked_flight_bounds = tuple(bounds[6:10])
            rospy.loginfo(
                "[SNAKE_PATH] 锁定Blade%d飞行横截面 "
                "c=[%.2f, %.2f] h=[%.2f, %.2f]，仅允许展向继续增长",
                int(self.bbox.blade_id),
                self.locked_flight_bounds[0],
                self.locked_flight_bounds[1],
                self.locked_flight_bounds[2],
                self.locked_flight_bounds[3])
        if self.locked_flight_bounds is not None:
            # blade c/h边界继续用于观察点提取；只替换飞行面边界。
            bounds = tuple(bounds[:6]) + tuple(
                self.locked_flight_bounds)
        if bounds[1] <= bounds[0] or bounds[3] <= bounds[2] or \
                bounds[5] <= bounds[4] or bounds[7] <= bounds[6] or \
                bounds[9] <= bounds[8]:
            self.waiting_reason = "包围盒尺寸无效"
            return None
        return origin, axes[0], axes[1], axes[2], bounds

    @staticmethod
    def _local_to_world(local, geometry):
        origin, e_long, e_width, e_thickness, _ = geometry
        values = np.asarray(local, dtype=np.float64)
        return (origin + values[..., 0, None] * e_long +
                values[..., 1, None] * e_width +
                values[..., 2, None] * e_thickness)

    @staticmethod
    def _world_to_local(points, geometry):
        origin, e_long, e_width, e_thickness, _ = geometry
        delta = np.asarray(points, dtype=np.float64) - origin
        return np.column_stack((
            np.dot(delta, e_long), np.dot(delta, e_width),
            np.dot(delta, e_thickness)))

    def _sample_s(self, s_min, s_max, ascending, finalized):
        """动态黄色路径使用固定根部网格，只在末端追加，不移动旧采样点。"""
        count = int(math.floor(max(0.0, s_max - s_min) /
                               self.path_spacing))
        values = s_min + np.arange(count + 1, dtype=np.float64) * \
            self.path_spacing
        values = values[values <= s_max + 1.0e-8]
        if len(values) == 0:
            values = np.asarray((s_min,), dtype=np.float64)
        if finalized and s_max - values[-1] > 1.0e-4:
            values = np.append(values, s_max)
        return values if ascending else values[::-1]

    def _section_control_local(
            self, sample_s, face, local_cloud, bounds, strict=False):
        """从真实叶片截面边界带中选择观察点。

        飞行盒横截面是叶片宽度的10倍，但它只表示无人机净空。输入的
        /blade_points已经由规划器使用连续中心线门控，本节点不能再用
        初始化时锁定的固定c/h中心进行第二次过滤，否则规划器刚补入的
        弯曲叶片表面会在生成观察点时再次被删掉。

        旧实现把观察点固定到整个包围盒中线，叶片扭转或截面渐缩时，
        中线可能落到点云外。现在先取对应面的外侧边界带，再从边界带
        中利用横向几何中点附近的一组实测点估计表面深度，因此观察点
        位于拟合叶片面的中部，不会被绿色安全盒的几何中线拉离叶片。
        """
        _, _, c_min, c_max, h_min, h_max, _, _, _, _ = bounds
        section = local_cloud[
            np.abs(local_cloud[:, 0] - sample_s) <= self.span_window]
        required_points = (
            self.rolling_min_section_points
            if strict else self.min_section_points)
        if strict and len(section) < required_points:
            return None
        if len(section) < self.min_section_points and len(local_cloud):
            order = np.argsort(np.abs(local_cloud[:, 0] - sample_s))
            section = local_cloud[order[:min(
                len(local_cloud), max(self.min_section_points, 24))]]
        if len(section) >= self.min_section_points:
            if face == "yellow":
                surface_axis, choose_high = 2, True
            elif face == "red":
                surface_axis, choose_high = 1, True
            elif face == "purple":
                surface_axis, choose_high = 2, False
            elif face == "blue":
                surface_axis, choose_high = 1, False
            else:
                return np.median(section, axis=0)

            # 不直接使用单个最大/最小点。先选外侧固定比例的边界带，
            # 再取靠近边界带二维中位中心的真实点，兼顾抗离群和贴面。
            candidate_count = max(
                self.min_section_points,
                int(math.ceil(
                    self.surface_band_fraction * float(len(section)))))
            candidate_count = min(len(section), candidate_count)
            order = np.argsort(section[:, surface_axis])
            edge_indices = (
                order[-candidate_count:] if choose_high
                else order[:candidate_count])
            edge_limit = (
                float(np.min(section[edge_indices, surface_axis]))
                if choose_high
                else float(np.max(section[edge_indices, surface_axis])))
            # 平面或近似平面上的大量点可能拥有相同边界坐标。必须把
            # 与分位阈值并列的点全部保留，否则数组输入顺序会随机决定
            # “面中间”，造成观察点沿横向跳到一侧。
            edge_tolerance = max(
                1.0e-4,
                0.01 * float(np.ptp(section[:, surface_axis])))
            if choose_high:
                candidates = section[
                    section[:, surface_axis] >=
                    edge_limit - edge_tolerance]
            else:
                candidates = section[
                    section[:, surface_axis] <=
                    edge_limit + edge_tolerance]
            # “面中间”使用完整截面的稳健横向中点，而不是当前边界带
            # 自己的中位数。这样即使某一侧点密度更高，观察点也不会被
            # 点数多的一边拉偏。
            robust_low = np.percentile(section[:, 1:3], 5.0, axis=0)
            robust_high = np.percentile(section[:, 1:3], 95.0, axis=0)
            if surface_axis == 2:
                transverse_axis = 1
                transverse_target = 0.5 * float(
                    robust_low[0] + robust_high[0])
                transverse_scale = max(float(
                    robust_high[0] - robust_low[0]), 0.05)
            else:
                transverse_axis = 2
                transverse_target = 0.5 * float(
                    robust_low[1] + robust_high[1])
                transverse_scale = max(float(
                    robust_high[1] - robust_low[1]), 0.05)

            # 在横向中点附近选一小组真实表面点，用其稳健中位数估计
            # 当前面的深度。最终观察点固定在sample_s和横向几何中点，
            # 但面法向坐标来自局部实测表面，因此既居中又贴在叶片面上。
            span_scale = max(self.span_window, 0.05)
            score = (
                ((candidates[:, 0] - sample_s) / span_scale) ** 2 +
                ((candidates[:, transverse_axis] -
                  transverse_target) / transverse_scale) ** 2)
            neighbor_count = min(
                len(candidates),
                max(3, int(math.ceil(0.20 * len(candidates)))))
            if neighbor_count < len(candidates):
                neighbor_indices = np.argpartition(
                    score, neighbor_count - 1)[:neighbor_count]
                surface_neighbors = candidates[neighbor_indices]
            else:
                surface_neighbors = candidates
            surface_value = float(np.median(
                surface_neighbors[:, surface_axis]))
            observation = np.asarray(
                (sample_s, transverse_target, surface_value)
                if surface_axis == 2
                else (sample_s, surface_value, transverse_target),
                dtype=np.float64)
            return observation

        # 非严格模式下才允许几何兜底，主要用于已经稳定后的稀疏叶尖。
        # 兜底仍使用真实叶片盒，而不是10倍飞行盒。
        c_mid = 0.5 * float(c_min + c_max)
        h_mid = 0.5 * float(h_min + h_max)
        if face == "yellow":
            return np.asarray((sample_s, c_mid, h_max))
        if face == "red":
            return np.asarray((sample_s, c_max, h_mid))
        if face == "purple":
            return np.asarray((sample_s, c_mid, h_min))
        if face == "blue":
            return np.asarray((sample_s, c_min, h_mid))
        return np.asarray((sample_s, c_mid, h_mid))

    @staticmethod
    def _face_flight_local(sample_s, face, bounds, control):
        """从真实观察点沿当前面法向偏移统一净空生成飞行点。

        绿色观察盒是安全包络，不再把飞行点硬投影到它的中线或外表面。
        统一净空取物理叶片盒到10倍安全盒四面的稳健中值，使黄/红/
        紫/蓝四个面的flight-observation距离一致，同时允许轨迹跟随
        叶片的扭转和渐缩。
        """
        _, _, c_min, c_max, h_min, h_max, \
            fc_min, fc_max, fh_min, fh_max = bounds
        control = np.asarray(control, dtype=np.float64)
        clearances = np.asarray((
            float(fh_max - h_max),
            float(fc_max - c_max),
            float(h_min - fh_min),
            float(c_min - fc_min)), dtype=np.float64)
        clearances = clearances[
            np.isfinite(clearances) & (clearances > 0.0)]
        clearance = (
            float(np.median(clearances))
            if len(clearances) else MIN_VIEW_DISTANCE_M)
        return control + clearance * \
            BladeSnakePathGenerator._face_outward(face)

    @staticmethod
    def _face_outward(face):
        return {
            "yellow": np.asarray((0.0, 0.0, 1.0)),
            "red": np.asarray((0.0, 1.0, 0.0)),
            "purple": np.asarray((0.0, 0.0, -1.0)),
            "blue": np.asarray((0.0, -1.0, 0.0)),
        }[face]

    def _enforce_clearance(self, flight, control, face, local_cloud):
        outward = self._face_outward(face)
        view_distance = float(np.linalg.norm(flight - control))
        if view_distance < self.min_view_distance:
            flight = flight + (
                self.min_view_distance - view_distance) * outward
        if self.min_blade_clearance > 0.0 and len(local_cloud):
            near = local_cloud[
                np.abs(local_cloud[:, 0] - flight[0]) <=
                max(self.span_window, self.path_spacing)]
            if len(near):
                clearance = float(np.min(np.linalg.norm(
                    near - flight[None, :], axis=1)))
                if clearance < self.min_blade_clearance:
                    flight = flight + (
                        self.min_blade_clearance - clearance) * outward
        return flight

    def _smooth_controls(self, controls):
        controls = np.asarray(controls, dtype=np.float64)
        if len(controls) < 3 or self.control_smooth_window <= 1:
            return controls
        window = min(self.control_smooth_window, len(controls))
        if window % 2 == 0:
            window -= 1
        if window <= 1:
            return controls
        half = window // 2
        padded = np.pad(controls, ((half, half), (0, 0)), mode="edge")
        kernel = np.ones(window) / float(window)
        smoothed = np.column_stack([
            np.convolve(padded[:, axis], kernel, mode="valid")
            for axis in range(3)])
        # 展向采样位置不能被平滑改变，否则flight-control会出现展向
        # 分量，破坏逐点正对关系。只平滑截面的c/h坐标。
        smoothed[:, 0] = controls[:, 0]
        return smoothed

    def _rolling_window_points(self, path_id):
        """根据速度和点间距计算当前段必须保留的前方路径点数。"""
        is_transition = path_id.startswith("transition_") or \
            path_id in ("approach_blade", "return_to_hub_front")
        if is_transition:
            spacing = self.transition_spacing
            speed = self.rolling_transition_speed
            command_lookahead = \
                self.rolling_transition_command_lookahead
        else:
            spacing = self.path_spacing
            speed = self.rolling_inspection_speed
            command_lookahead = \
                self.rolling_inspection_command_lookahead
        reserve_distance = (
            speed * self.rolling_buffer_seconds + command_lookahead)
        dynamic_points = int(math.ceil(
            reserve_distance / max(spacing, VECTOR_EPSILON))) + 1
        return max(self.rolling_lookahead_points, dynamic_points)

    def _rolling_limit(self, path_id, total_count):
        """当前目标之前已执行，之后保留按速度计算的有限前视缓存。"""
        active_index = self.active_point_indices.get(path_id, -1)
        window_points = self._rolling_window_points(path_id)
        requested_count = max(
            window_points,
            active_index + 1 + window_points)
        return min(int(total_count), int(requested_count))

    def _main_local_path(self, path_id, face, geometry, local_cloud):
        bounds = geometry[4]
        s_min, s_max = bounds[0], bounds[1]
        ascending = face in ("yellow", "purple")
        all_s_values = self._sample_s(
            s_min, s_max, ascending, bool(self.bbox.stable))
        total_count = len(all_s_values)
        publish_limit = self._rolling_limit(path_id, total_count)
        previous_count = len(
            self.display_paths.get(path_id, InspectionPath()).points)
        s_values = []
        controls = []
        for index, value in enumerate(all_s_values[:publish_limit]):
            # 已经发布过的前缀允许复算；只有首次追加的新点必须在其展向
            # 截面内真正拥有足够点云，否则停止扩展并等待下一帧。
            # 观察盒稳定后，叶尖末端天然可能少于rolling阈值；此时
            # planner已经完成几何稳定确认，允许使用末端截面/最终边界
            # 兜底生成点，否则released永远小于total而无法换面。
            strict_new_section = (
                index >= previous_count and not bool(self.bbox.stable))
            control = self._section_control_local(
                value, face, local_cloud, bounds,
                strict=strict_new_section)
            if control is None:
                self.waiting_reason = (
                    "ROLLING %s等待截面点云: index=%d s=%.2f" %
                    (path_id, index, value))
                break
            s_values.append(value)
            controls.append(control)
        s_values = np.asarray(s_values, dtype=np.float64)
        controls = np.asarray(controls, dtype=np.float64).reshape((-1, 3))
        # 不再对观察点c/h做普通移动平均。移动平均会把真实表面点重新
        # 推到叶片外或内部；边界带中位点选择本身已经提供了稳健性。
        flights = []
        for value, control in zip(s_values, controls):
            flight = self._face_flight_local(
                value, face, bounds, control)
            flights.append(self._enforce_clearance(
                flight, control, face, local_cloud))
        return (np.asarray(flights, dtype=np.float64).reshape((-1, 3)),
                controls, total_count)

    @staticmethod
    def _polyline_samples(vertices, spacing):
        result = [np.asarray(vertices[0], dtype=np.float64)]
        for start, end in zip(vertices[:-1], vertices[1:]):
            start = np.asarray(start, dtype=np.float64)
            end = np.asarray(end, dtype=np.float64)
            length = float(np.linalg.norm(end - start))
            count = max(1, int(math.ceil(length / spacing)))
            for index in range(1, count + 1):
                result.append(start + (end - start) *
                              (float(index) / float(count)))
        return np.asarray(result, dtype=np.float64)

    def _quadratic_arc_samples(self, first, control, second):
        """生成严格通过首尾点的二次Bezier转移弧并按固定距离重采样。"""
        first = np.asarray(first, dtype=np.float64)
        control = np.asarray(control, dtype=np.float64)
        second = np.asarray(second, dtype=np.float64)
        dense_count = max(
            40, int(math.ceil(
                (np.linalg.norm(control - first) +
                 np.linalg.norm(second - control)) /
                max(0.05, self.transition_spacing))) * 8)
        values = np.linspace(0.0, 1.0, dense_count + 1)
        dense = (
            ((1.0 - values) ** 2)[:, None] * first[None, :] +
            (2.0 * (1.0 - values) * values)[:, None] *
            control[None, :] +
            (values ** 2)[:, None] * second[None, :])
        progress = self._progress(dense)
        total = float(progress[-1])
        if total < VECTOR_EPSILON:
            return np.asarray((first, second), dtype=np.float64)
        sample_count = max(
            1, int(math.ceil(total / self.transition_spacing)))
        targets = np.linspace(0.0, total, sample_count + 1)
        sampled = np.column_stack([
            np.interp(targets, progress, dense[:, axis])
            for axis in range(3)])
        sampled[0] = first
        sampled[-1] = second
        return sampled

    def _transition_arc_samples(
            self, path_id, first, second, bounds):
        """在局部c-h截面生成与相邻自适应巡检段一致的转移弧。

        主巡检飞行点由“表面观察点+统一净空”产生，因此转场也必须只
        使用两个实际端点。旧实现重新以10倍绿色盒中心和半径画椭圆，
        会在端点已经自适应移动后生成十几到几十米的巨大扇形。

        三个面间转场使用相邻端点的外侧直角作为二次Bezier控制点：
        曲线严格连接两段、始终留在两个外侧方向构成的安全象限内，
        且长度受端点距离约束，不再受绿色显示盒尺寸影响。
        """
        first = np.asarray(first, dtype=np.float64)
        second = np.asarray(second, dtype=np.float64)
        if path_id in (
                "transition_yellow_to_red",
                "transition_red_to_purple",
                "transition_purple_to_blue"):
            corner = 0.5 * (first + second)
            if path_id == "transition_yellow_to_red":
                corner[1] = second[1]
                corner[2] = first[2]
            elif path_id == "transition_red_to_purple":
                corner[1] = first[1]
                corner[2] = second[2]
            else:
                corner[1] = second[1]
                corner[2] = first[2]
            return self._quadratic_arc_samples(
                first, corner, second)

        # 返回轮毂正前方仍使用已锁定观察盒的外侧四分之一椭圆。
        _, _, _, _, _, _, fc_min, fc_max, fh_min, fh_max = bounds
        c_mid = 0.5 * (fc_min + fc_max)
        h_mid = 0.5 * (fh_min + fh_max)
        dense_count = 181
        angle = np.linspace(0.0, 0.5 * math.pi, dense_count)
        bulge = self.transition_safety * np.sin(2.0 * angle)
        s_value = np.linspace(float(first[0]), float(second[0]), dense_count)

        if path_id in (
                "transition_yellow_to_red",
                "transition_purple_to_blue"):
            # +h -> +c，以及-h -> -c。
            radius_c = abs(float(second[1]) - c_mid)
            radius_h = abs(float(first[2]) - h_mid)
            sign_c = 1.0 if float(second[1]) >= c_mid else -1.0
            sign_h = 1.0 if float(first[2]) >= h_mid else -1.0
            c_value = c_mid + sign_c * (
                radius_c + bulge) * np.sin(angle)
            h_value = h_mid + sign_h * (
                radius_h + bulge) * np.cos(angle)
        elif path_id == "transition_red_to_purple":
            # +c -> -h。
            radius_c = abs(float(first[1]) - c_mid)
            radius_h = abs(float(second[2]) - h_mid)
            sign_c = 1.0 if float(first[1]) >= c_mid else -1.0
            sign_h = 1.0 if float(second[2]) >= h_mid else -1.0
            c_value = c_mid + sign_c * (
                radius_c + bulge) * np.cos(angle)
            h_value = h_mid + sign_h * (
                radius_h + bulge) * np.sin(angle)
        elif path_id == "return_to_hub_front":
            # 蓝色-c面叶根 -> 轮毂正前方+h。沿观察盒外侧走四分之一
            # 椭圆，并同步把展向坐标从叶根s_min收回到Hub的s=0。
            radius_c = abs(float(first[1]) - c_mid)
            radius_h = abs(float(second[2]) - h_mid)
            sign_c = 1.0 if float(first[1]) >= c_mid else -1.0
            sign_h = 1.0 if float(second[2]) >= h_mid else -1.0
            c_value = c_mid + sign_c * (
                radius_c + bulge) * np.cos(angle)
            h_value = h_mid + sign_h * (
                radius_h + bulge) * np.sin(angle)
        else:
            raise ValueError("未知转移路径: %s" % path_id)

        dense = np.column_stack((s_value, c_value, h_value))
        # 数值计算后再次钉住端点，确保与相邻面路径完全连续。
        dense[0] = first
        dense[-1] = second
        progress = self._progress(dense)
        total = float(progress[-1])
        if total < VECTOR_EPSILON:
            return np.asarray((first, second), dtype=np.float64)
        sample_count = max(1, int(math.ceil(
            total / self.transition_spacing)))
        targets = np.linspace(0.0, total, sample_count + 1)
        sampled = np.column_stack([
            np.interp(targets, progress, dense[:, axis])
            for axis in range(3)])
        sampled[0] = first
        sampled[-1] = second
        return sampled

    def _transition_local_path(self, path_id, main_paths, bounds):
        """使用平滑外扩弧线连接相邻面。"""
        if path_id == "transition_yellow_to_red":
            first, second = main_paths["yellow"][0][-1], main_paths["red"][0][0]
            control_first = main_paths["yellow"][1][-1]
            control_second = main_paths["red"][1][0]
        elif path_id == "transition_red_to_purple":
            first, second = main_paths["red"][0][-1], main_paths["purple"][0][0]
            control_first = main_paths["red"][1][-1]
            control_second = main_paths["purple"][1][0]
        elif path_id == "transition_purple_to_blue":
            first, second = main_paths["purple"][0][-1], main_paths["blue"][0][0]
            control_first = main_paths["purple"][1][-1]
            control_second = main_paths["blue"][1][0]
        else:
            raise ValueError("未知转移路径: %s" % path_id)
        flights = self._transition_arc_samples(
            path_id, first, second, bounds)
        progress = self._progress(flights)
        total = max(float(progress[-1]), VECTOR_EPSILON)
        controls = np.asarray([
            control_first + (control_second - control_first) * (value / total)
            for value in progress], dtype=np.float64)
        return flights, controls

    def _single_face_pair_local(self, face, sample_s, geometry, local_cloud):
        """只计算目标面入口的一个点对，不提前生成目标面的整条蛇形线。"""
        bounds = geometry[4]
        control = self._section_control_local(
            sample_s, face, local_cloud, bounds)
        flight = self._face_flight_local(
            sample_s, face, bounds, control)
        flight = self._enforce_clearance(
            flight, control, face, local_cloud)
        return flight, control

    def _requested_transition_local_path(
            self, path_id, geometry, local_cloud):
        """按需生成外侧转移段；目标面仅计算入口点，不规划其巡检路径。"""
        bounds = geometry[4]
        s_min, s_max = bounds[0], bounds[1]
        if path_id == "approach_blade":
            # 首点严格采用任务节点发布的无人机实时位置，因此切换叶片后
            # 不会先回到上一轮遗留首点。路径经轮毂正前方外扩控制点，
            # 再以平滑弧线抵达当前叶片黄色面根部入口。
            if self.transition_start is None:
                first = np.asarray(
                    (0.0, 0.0,
                     max(float(bounds[9]), self.min_view_distance)),
                    dtype=np.float64)
            else:
                first = self._world_to_local(
                    np.asarray([self.transition_start]), geometry)[0]
            second, control_second = self._single_face_pair_local(
                "yellow", s_min, geometry, local_cloud)
            # 旧控制点固定在Hub正前方(s=0)，当起点和黄色入口位于它的
            # 同一侧时，Bezier会先越过最近位置再折返。控制点先在直达
            # 方向的垂直方向产生小量圆滑外扩，然后逐坐标限制在起点与
            # 终点之间。对二次Bezier而言，这能保证s/c/h三个局部坐标
            # 都单调趋近终点，尤其不会沿转子法向先前进再后退。
            delta = second - first
            delta_norm = float(np.linalg.norm(delta))
            outward = np.asarray((0.0, 0.0, 1.0), dtype=np.float64)
            if delta_norm > VECTOR_EPSILON:
                direction = delta / delta_norm
                outward = outward - float(np.dot(
                    outward, direction)) * direction
                outward_norm = float(np.linalg.norm(outward))
                if outward_norm < VECTOR_EPSILON:
                    outward = np.asarray(
                        (0.0, 1.0, 0.0), dtype=np.float64)
                    outward = outward - float(np.dot(
                        outward, direction)) * direction
                    outward_norm = float(np.linalg.norm(outward))
                if outward_norm > VECTOR_EPSILON:
                    outward /= outward_norm
            arc_control = (
                0.5 * (first + second) +
                self.transition_safety * outward)
            lower = np.minimum(first, second)
            upper = np.maximum(first, second)
            arc_control = np.clip(arc_control, lower, upper)
            flights = self._quadratic_arc_samples(
                first, arc_control, second)
            # 最终以“到入口的剩余距离”再做一次硬校验。若浮点重采样或
            # 极端坐标关系仍产生任一点远离入口，立即退化为等距直达段；
            # 安全性优先于接近段的弧形外观。
            remaining = np.linalg.norm(
                flights - second[None, :], axis=1)
            if np.any(np.diff(remaining) > 1.0e-6):
                rospy.logwarn_throttle(
                    2.0, "[SNAKE_PATH] 接近曲线存在回退，"
                    "自动使用单调直达路径")
                flights = self._quadratic_arc_samples(
                    first, 0.5 * (first + second), second)
            progress = self._progress(flights)
            total = max(float(progress[-1]), VECTOR_EPSILON)
            control_first = np.zeros(3, dtype=np.float64)
            controls = np.asarray([
                control_first + (control_second - control_first) *
                (value / total)
                for value in progress], dtype=np.float64)
            return flights, controls

        if path_id == "return_to_hub_front":
            # 起点严格复用蓝色面末点，避免换段跳变。
            # display_paths会在请求切换后继续保存上一段；last_paths只保存
            # 最近一次10Hz计算结果，切换后的第二帧就不再是blue。这里必须
            # 使用持久显示缓存，否则返回路径入口只会在第一帧连续。
            previous_path = self.display_paths.get("blue")
            if previous_path is not None and previous_path.points:
                previous_item = previous_path.points[-1]
                first = self._world_to_local(
                    np.asarray([point_array(
                        previous_item.flight_point)]), geometry)[0]
                control_first = self._world_to_local(
                    np.asarray([point_array(
                        previous_item.observation_point)]), geometry)[0]
            else:
                first, control_first = self._single_face_pair_local(
                    "blue", s_min, geometry, local_cloud)

            # bbox.origin就是轮毂中心。e_thickness使用已锁定且朝向UAV
            # 的转子法向，因此+h为轮毂正前方；距离沿用观察盒前表面。
            front_distance = max(
                float(bounds[9]), self.min_view_distance)
            second = np.asarray(
                (0.0, 0.0, front_distance), dtype=np.float64)
            control_second = np.zeros(3, dtype=np.float64)
            flights = self._transition_arc_samples(
                path_id, first, second, bounds)
            progress = self._progress(flights)
            total = max(float(progress[-1]), VECTOR_EPSILON)
            controls = np.asarray([
                control_first + (control_second - control_first) *
                (value / total)
                for value in progress], dtype=np.float64)
            return flights, controls

        transition_info = {
            "transition_yellow_to_red": (
                "yellow", "red", s_max),
            "transition_red_to_purple": (
                "red", "purple", s_min),
            "transition_purple_to_blue": (
                "purple", "blue", s_max),
        }
        if path_id not in transition_info:
            raise ValueError("未知转移路径: %s" % path_id)
        previous_face, next_face, sample_s = \
            transition_info[path_id]

        # 优先复用刚执行完的上一个面末点，保证转移段首点没有跳变。
        # 请求切换后last_paths很快变为当前transition，不能继续代表上一面。
        # display_paths保留已执行面，能保证转移段每次生成都复用同一末点。
        previous_path = self.display_paths.get(previous_face)
        if previous_path is not None and previous_path.points:
            previous_item = previous_path.points[-1]
            first = self._world_to_local(
                np.asarray([point_array(
                    previous_item.flight_point)]), geometry)[0]
            control_first = self._world_to_local(
                np.asarray([point_array(
                    previous_item.observation_point)]), geometry)[0]
        else:
            first, control_first = self._single_face_pair_local(
                previous_face, sample_s, geometry, local_cloud)
        second, control_second = self._single_face_pair_local(
            next_face, sample_s, geometry, local_cloud)

        flights = self._transition_arc_samples(
            path_id, first, second, bounds)
        progress = self._progress(flights)
        total = max(float(progress[-1]), VECTOR_EPSILON)
        controls = np.asarray([
            control_first + (control_second - control_first) * (value / total)
            for value in progress], dtype=np.float64)
        return flights, controls

    @staticmethod
    def _progress(points):
        if len(points) == 0:
            return np.empty(0)
        if len(points) == 1:
            return np.zeros(1)
        lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        return np.concatenate(([0.0], np.cumsum(lengths)))

    def _make_path_message(self, path_id, face_id, direction,
                           flights_local, controls_local, geometry, stamp):
        message = InspectionPath()
        message.header.frame_id = self.bbox.header.frame_id
        message.header.stamp = stamp
        message.path_id = path_id
        message.face_id = face_id
        message.direction = direction
        message.finalized = False
        flights_local = np.asarray(
            flights_local, dtype=np.float64).reshape((-1, 3))
        controls_local = np.asarray(
            controls_local, dtype=np.float64).reshape((-1, 3))
        flights = self._local_to_world(flights_local, geometry)
        controls = self._local_to_world(controls_local, geometry)
        progress = self._progress(flights)
        for index, (flight, control, value) in enumerate(
                zip(flights, controls, progress)):
            point = InspectionPoint()
            point.header = message.header
            point.path_id = path_id
            point.face_id = face_id
            point.point_index = index
            point.flight_point = ros_point(flight)
            point.observation_point = ros_point(control)
            point.control_point = ros_point(control)
            point.progress_s = float(value)
            message.points.append(point)
        return message

    def _append_tip_probe_locked(self, result, total_count, geometry,
                                 local_cloud, active_index):
        """在黄色有限前视末端追加一个受限探测点。

        探测点沿叶片展向外推，但不改变BBOX长度。只有探测点执行完成、
        且BBOX在探测期间没有继续增长，调用方才会把路径标记为完成。
        """
        if self.requested_path_id != "yellow" or bool(self.bbox.stable):
            return False
        if len(result.points) == 0 or active_index < total_count - 1:
            return False
        now = rospy.Time.now()
        if (self.blade_points_stamp == rospy.Time(0) or
                (now - self.blade_points_stamp).to_sec() >
                self.tip_probe_cloud_timeout):
            self.waiting_reason = "等待新鲜点云后进行叶尖探测"
            return False

        current_s = float(self.bbox.s_max)
        if (self.tip_probe_base_s is not None and
                current_s > self.tip_probe_base_s + 0.05):
            rospy.loginfo("[SNAKE_PATH] BBOX继续增长，取消叶尖探测: %.2f->%.2fm",
                          self.tip_probe_base_s, current_s)
            self.tip_probe_base_s = None
            self.tip_probe_index = None
            self.tip_probe_completed = False
            return False

        if self.tip_probe_index is None:
            # 如果探测截面仍能由真实点云生成，优先等待BBOX正常扩展，
            # 不用合成点掩盖一个尚未完成的叶片截面。
            probe_s = current_s + self.tip_probe_distance
            local_probe_cloud = self._world_to_local(
                self.blade_points, geometry)
            if self._section_control_local(
                    probe_s, "yellow", local_probe_cloud, geometry[4],
                    strict=True) is not None:
                self.waiting_reason = "探测截面仍有叶片点，等待BBOX继续增长"
                return False
            self.tip_probe_base_s = current_s
            self.tip_probe_index = total_count
            self.tip_probe_completed = False
            rospy.logwarn(
                "[SNAKE_PATH] 黄色末端无有效控制点，追加%.2fm有界探测点",
                self.tip_probe_distance)

        if self.tip_probe_index is None:
            return False
        e_long = normalize(np.asarray(geometry[1], dtype=np.float64))
        if e_long is None:
            return False
        if len(result.points) <= self.tip_probe_index:
            previous = result.points[-1]
            flight = point_array(previous.flight_point) + \
                self.tip_probe_distance * e_long
            observation = point_array(previous.observation_point) + \
                self.tip_probe_distance * e_long
            # 叶尖探测仍需遵守与当前点云的最小安全间距，避免把
            # “无新控制点”误判成可以穿过机舱/轮毂残留点。
            flight = self._enforce_clearance(
                flight, observation, "yellow", local_cloud)
            probe = copy.deepcopy(previous)
            probe.point_index = int(self.tip_probe_index)
            probe.flight_point = ros_point(flight)
            probe.observation_point = ros_point(observation)
            probe.control_point = copy.deepcopy(probe.observation_point)
            probe.progress_s = float(
                previous.progress_s + self.tip_probe_distance)
            result.points.append(probe)
        if active_index >= self.tip_probe_index:
            self.tip_probe_completed = True
        return True

    def _build_paths_locked(self, geometry):
        """只构造状态机当前请求的一条路径，禁止提前规划后续三个面。"""
        if len(self.blade_points) < self.min_section_points:
            self.waiting_reason = "等待当前Blade的新/blade_points"
            return None
        if (self.blade_points_frame and self.bbox.header.frame_id and
                self.blade_points_frame != self.bbox.header.frame_id):
            self.waiting_reason = "blade_points与bbox frame不一致"
            return None
        path_id = self.requested_path_id
        if not path_id:
            self.waiting_reason = "等待 /blade_inspection/requested_path"
            return None
        if path_id == "approach_blade" and self.transition_start is None:
            self.waiting_reason = "等待当前Blade的实时无人机接近起点"
            return None
        local_cloud = self._world_to_local(self.blade_points, geometry)
        main_info = {
            "yellow": ("yellow", "bottom_to_top"),
            "red": ("red", "top_to_bottom"),
            "purple": ("purple", "bottom_to_top"),
            "blue": ("blue", "top_to_bottom"),
        }
        transition_info = {
            "approach_blade":
                ("transition", "current_to_blade_root"),
            "transition_yellow_to_red":
                ("transition", "yellow_top_to_red_top"),
            "transition_red_to_purple":
                ("transition", "red_bottom_to_purple_bottom"),
            "transition_purple_to_blue":
                ("transition", "purple_top_to_blue_top"),
            "return_to_hub_front":
                ("transition", "blue_bottom_to_hub_front"),
        }
        cached_transition = None
        if path_id in main_info:
            face_id, direction = main_info[path_id]
            flights_local, controls_local, total_count = \
                self._main_local_path(
                    path_id, face_id, geometry, local_cloud)
            pair = flights_local, controls_local
            incoming = {
                "yellow": "approach_blade",
                "red": "transition_yellow_to_red",
                "purple": "transition_red_to_purple",
                "blue": "transition_purple_to_blue",
            }.get(path_id)
            # 上一段必须从持久缓存读取。过去使用last_paths时，仅切换后的
            # 第一帧能把当前面首点钉在上一段末点；10Hz下一帧last_paths
            # 已变成本面，入口钉扎随即丢失，可能产生数米跳变。
            previous_path = self.display_paths.get(incoming)
            if (previous_path is not None and previous_path.points and
                    len(pair[0]) > 0):
                # 到达对应面后才生成该面；首点严格复用换面弧线终点，
                # 防止截面控制点平滑让新面入口产生二次小跳变。
                previous_item = previous_path.points[-1]
                flights_local = np.asarray(pair[0], dtype=np.float64).copy()
                controls_local = np.asarray(pair[1], dtype=np.float64).copy()
                flights_local[0] = self._world_to_local(
                    np.asarray([point_array(
                        previous_item.flight_point)]), geometry)[0]
                controls_local[0] = self._world_to_local(
                    np.asarray([point_array(
                        previous_item.observation_point)]), geometry)[0]
                pair = flights_local, controls_local
        elif path_id in transition_info:
            face_id, direction = transition_info[path_id]
            cached_transition = self.transition_path_cache.get(path_id)
            if cached_transition is None:
                full_pair = self._requested_transition_local_path(
                    path_id, geometry, local_cloud)
                cached_transition = self._make_path_message(
                    path_id, face_id, direction,
                    full_pair[0], full_pair[1], geometry,
                    self.bbox.header.stamp)
                self.transition_path_cache[path_id] = copy.deepcopy(
                    cached_transition)
            total_count = len(cached_transition.points)
            publish_limit = self._rolling_limit(path_id, total_count)
        else:
            self.waiting_reason = "未知按需路径: " + path_id
            return None
        if cached_transition is not None:
            result = copy.deepcopy(cached_transition)
            result.header.stamp = self.bbox.header.stamp
            result.points = result.points[:publish_limit]
        else:
            stamp = self.bbox.header.stamp
            result = self._make_path_message(
                path_id, face_id, direction, pair[0], pair[1],
                geometry, stamp)
        # 已经实际执行完成的点完全锁定；新点云只允许更新当前点及其前方
        # 尚未执行的有限前视点。
        previous_path = self.display_paths.get(path_id)
        active_index = self.active_point_indices.get(path_id, -1)
        # 活动点已经下发给飞控后也必须锁定。过去只锁定到
        # active_index-1，当前目标会随截面更新轻微移动，进而改变整条
        # 路径的累计长度并被任务节点误判为“缩短”。
        locked_count = max(0, active_index + 1)
        if previous_path is not None:
            for index in range(min(
                    locked_count, len(previous_path.points),
                    len(result.points))):
                result.points[index] = copy.deepcopy(
                    previous_path.points[index])
        released_count = len(result.points)
        self._append_tip_probe_locked(
            result, total_count, geometry, local_cloud, active_index)
        if (path_id == "yellow" and self.tip_probe_completed and
                self.tip_probe_base_s is not None and
                float(self.bbox.s_max) <= self.tip_probe_base_s + 0.05):
            result.finalized = True
            self.waiting_reason = "叶尖探测完成，冻结黄色末端"
        else:
            result.finalized = bool(
                released_count >= total_count and
                (path_id != "yellow" or self.bbox.stable))
        released_count = len(result.points)
        effective_total_count = max(int(total_count), len(result.points))
        self.path_total_counts[path_id] = effective_total_count
        self.waiting_reason = (
            "ROLLING %s released=%d/%d ahead=%dpts finalized=%s" %
            (path_id, released_count, effective_total_count,
             max(0, released_count - active_index - 1),
             result.finalized))
        return {path_id: result}

    def _publish_paths_locked(self, paths):
        path_id = self.requested_path_id
        signature_values = [
            float(self.bbox.s_min), float(self.bbox.s_max),
            float(self.bbox.flight_width_min),
            float(self.bbox.flight_width_max),
            float(self.bbox.flight_thickness_min),
            float(self.bbox.flight_thickness_max),
            1.0 if self.bbox.stable else 0.0,
            float(len(paths[path_id].points))]
        signature = (path_id,) + tuple(
            round(value, 4) for value in signature_values)
        if signature != self.last_path_signature:
            self.path_version += 1
            self.last_path_signature = signature
        message = InspectionPathArray()
        message.header = self.bbox.header
        message.path_version = self.path_version
        message.bbox_stable = bool(self.bbox.stable)
        message.paths = [paths[path_id]]
        self.paths_pub.publish(message)
        if path_id == "yellow" and paths[path_id].points:
            yellow = paths[path_id]
            approach = PointStamped()
            approach.header = yellow.header
            approach.point = yellow.points[0].flight_point
            self.approach_pub.publish(approach)

    @staticmethod
    def _base_marker(header, namespace, marker_id, marker_type):
        marker = Marker()
        marker.header = header
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def _publish_markers_locked(self, paths):
        markers = MarkerArray()
        delete = Marker()
        delete.action = Marker.DELETEALL
        markers.markers.append(delete)
        records = []
        for blade_id, path_id, path in self.archived_display_paths:
            records.append((blade_id, path_id, path, len(path.points)))
        for path_id in self.PATH_ORDER:
            if path_id not in paths:
                continue
            path = paths[path_id]
            visible_count = min(
                len(path.points),
                max(0, self.visible_point_counts.get(path_id, 0)))
            records.append((
                int(self.active_blade_id), path_id, path, visible_count))
        for path_index, (blade_id, path_id, path, visible_count) in enumerate(
                records):
            visible_points = path.points[:visible_count]
            face = path.face_id
            color = self.FACE_COLORS.get(face, self.FACE_COLORS["transition"])
            marker_suffix = "blade%d_%s" % (blade_id, path_id)
            flight_line = self._base_marker(
                path.header, "snake_flight_" + marker_suffix,
                10 * path_index, Marker.LINE_STRIP)
            flight_line.scale.x = 0.12 if face != "transition" else 0.08
            flight_line.color.r, flight_line.color.g, flight_line.color.b = color
            flight_line.color.a = 1.0
            flight_line.points = [
                item.flight_point for item in visible_points]
            markers.markers.append(flight_line)

            flight_points = self._base_marker(
                path.header, "snake_flight_points_" + marker_suffix,
                10 * path_index + 1, Marker.SPHERE_LIST)
            flight_points.scale.x = flight_points.scale.y = \
                flight_points.scale.z = 0.20
            flight_points.color.r, flight_points.color.g, \
                flight_points.color.b = color
            flight_points.color.a = 0.95
            flight_points.points = [
                item.flight_point for item in visible_points]
            markers.markers.append(flight_points)

            control_points = self._base_marker(
                path.header, "snake_control_points_" + marker_suffix,
                10 * path_index + 2, Marker.SPHERE_LIST)
            control_points.scale.x = control_points.scale.y = \
                control_points.scale.z = 0.11
            control_points.color.r, control_points.color.g, \
                control_points.color.b = color
            control_points.color.a = 0.75
            control_points.points = [
                item.observation_point for item in visible_points]
            markers.markers.append(control_points)

            pairs = self._base_marker(
                path.header, "snake_pair_lines_" + marker_suffix,
                10 * path_index + 3, Marker.LINE_LIST)
            pairs.scale.x = 0.025
            pairs.color.r, pairs.color.g, pairs.color.b = color
            pairs.color.a = 0.25
            for item in visible_points:
                pairs.points.extend((
                    item.flight_point, item.observation_point))
            markers.markers.append(pairs)
        self.markers_pub.publish(markers)

    def _timer_callback(self, _event):
        with self.lock:
            geometry = self._geometry_locked()
            if geometry is None:
                rospy.logwarn_throttle(
                    2.0, "[SNAKE_PATH] %s", self.waiting_reason)
                return
            paths = self._build_paths_locked(geometry)
            if paths is None:
                return
            self.last_paths = paths
            self.display_paths.update(paths)
            self._publish_paths_locked(paths)
            self._publish_markers_locked(self.display_paths)
            path_id = self.requested_path_id
            current_path = paths[path_id]
            view_distances = [
                float(np.linalg.norm(
                    point_array(item.flight_point) -
                    point_array(item.observation_point)))
                for item in current_path.points]
            view_min = min(view_distances) if view_distances else float("nan")
            view_max = max(view_distances) if view_distances else float("nan")
            rospy.loginfo_throttle(
                1.0, "[SNAKE_PATH] Blade%d rolling=%s released=%d/%d "
                "ahead=%dpts/%dpts finalized=%s stable=%s "
                "view=%.2f~%.2fm",
                self.bbox.blade_id, path_id,
                len(current_path.points),
                self.path_total_counts.get(path_id, 0),
                max(0, len(current_path.points) -
                    self.active_point_indices.get(path_id, -1) - 1),
                self._rolling_window_points(path_id),
                current_path.finalized, self.bbox.stable,
                view_min, view_max)


def main():
    rospy.init_node("blade_control_flight_point_generator")
    mode = str(rospy.get_param(
        "~generation_mode", GENERATION_MODE)).strip().lower()
    if mode == "legacy":
        BladeControlFlightPointGenerator()
    elif mode == "snake":
        BladeSnakePathGenerator()
    else:
        raise ValueError("~generation_mode只允许snake或legacy")
    rospy.spin()


if __name__ == "__main__":
    main()
