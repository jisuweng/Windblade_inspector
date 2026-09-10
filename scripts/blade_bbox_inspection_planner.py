#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单叶片动态包围盒与四长面中心巡检轨迹规划节点。

节点只消费已有的Hub、转子法向、叶片方向、Blade ID和无人机位姿，
不重新检测转子几何，也不发布任何飞行控制命令。处理流程为：

目标叶片局部ROI -> 叶根包围盒初始化 -> 无人机展向位置门控
-> 连续点云驱动包围盒增长 -> 四个长面中心轨迹 -> RViz实时显示。
"""

import itertools
import math
import os
import struct
import sys
import threading
from collections import deque

_WORKSPACE_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
_GENERATED_PYTHON = os.path.join(
    _WORKSPACE_ROOT, "devel", "lib", "python3", "dist-packages")
if os.path.isdir(_GENERATED_PYTHON) and _GENERATED_PYTHON not in sys.path:
    sys.path.insert(0, _GENERATED_PYTHON)

import numpy as np
import rospy
from geometry_msgs.msg import Point, PointStamped, PoseArray
from geometry_msgs.msg import Vector3, Vector3Stamped
try:
    from wtb_perception.msg import BladeBBox
    from wtb_msgs.msg import InspectionPoint
except ModuleNotFoundError as exc:
    raise RuntimeError(
        "未找到已编译的叶片巡检消息，请先在工作区执行: "
        "catkin build wtb_msgs wtb_perception") from exc
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Float32, Float32MultiArray, Header, Int32, String
from std_srvs.srv import SetBool, SetBoolResponse
from visualization_msgs.msg import Marker, MarkerArray
from wtb_perception.blade_bbox_tracker import BladeBBoxTracker


# ============================== 默认ROS接口 ==============================
DEFAULT_CLOUD_TOPIC = "/wtb/cloud_without_tower"
DEFAULT_HUB_TOPIC = "/hub_center"
DEFAULT_ROTOR_NORMAL_TOPIC = "/wtb/blade_inspection/oriented_rotor_normal"
DEFAULT_BLADE_DIRECTION_TOPIC = "/blade_direction"
DEFAULT_BLADE_ID_TOPIC = "/blade_id"
DEFAULT_FRONT_BLADE_ID_TOPIC = "/wtb/blade_inspection/current_blade_id"
DEFAULT_REST_ANGLE_TOPIC = "/rest_angle"
DEFAULT_UAV_POSE_TOPIC = "/wtb/odom"
DEFAULT_HUB_CIRCLE_RADIUS_TOPIC = "/hub_circle_radius"

DEFAULT_BBOX_TOPIC = "/blade_bbox"
DEFAULT_BLADE_POINTS_TOPIC = "/blade_points"
DEFAULT_INSPECTION_PATHS_TOPIC = "/inspection_paths"
DEFAULT_STATUS_MARKER_TOPIC = "/blade_bbox_status"
DEFAULT_SELECTED_BLADE_TOPIC = "/blade_bbox/selected_blade_id"
DEFAULT_BBOX_STATE_TOPIC = "/blade_bbox/state"
DEFAULT_PLANNER_ENABLE_TOPIC = "/blade_inspection/planner_enabled"
DEFAULT_REQUESTED_PATH_TOPIC = "/blade_inspection/requested_path"
DEFAULT_ACTIVE_POINT_TOPIC = "/blade_inspection/active_point"
DEFAULT_BBOX_FREEZE_SERVICE = "/blade_bbox/freeze"


# ============================== 默认算法参数 ==============================
BLADE_COUNT = 3
DEFAULT_FRONT_BLADE_ID = 1

# root_s_min/root_s_max定义叶根初始化窗口长度。默认使用UAV当前展向位置
# 作为叶根锚点，避免Hub附近点满足最小点数后被误当成叶片根部。
ROOT_S_MIN_M = 0.0
ROOT_S_MAX_M = 1.0
# 实体叶根通常位于Hub半径之外。固定0~1m无点时，沿正展向搜索第一个
# 长度仍为1m的有效窗口；这只校准叶根偏移，不改变s的Hub参考定义。
AUTO_ROOT_SEARCH = True
ROOT_SEARCH_MAX_M = 6.0
ROOT_SEARCH_STEP_M = 0.25
# 固定搜索上限不足时，根据UAV当前展向位置向前增加少量余量。这样可兼容
# 轮毂半径较大的模型，同时避免直接搜索到整片叶尖或远处背景。
ROOT_SEARCH_UAV_MARGIN_M = 2.0
ROOT_USE_UAV_ANCHOR = True
# 从UAV锚点向Hub方向按截面轮廓自适应回溯，不使用固定米数。
ROOT_ADAPTIVE_BACKTRACK = True
ROOT_PROFILE_BIN_WIDTH_RATIO = 0.10
ROOT_PROFILE_MIN_BIN_M = 0.05
ROOT_PROFILE_MAX_BIN_M = 0.25
ROOT_PROFILE_MAX_CROSS_GROWTH = 3.0
ROOT_PROFILE_MAX_CENTER_SHIFT_RATIO = 1.5
ROOT_PROFILE_MIN_POINTS = 2
# 优先读取上游RANSAC轮毂圆半径，以圆周外缘作为叶根物理下界。
USE_HUB_CIRCLE_ROOT = False
REQUIRE_HUB_CIRCLE_RADIUS = False
HUB_CIRCLE_ROOT_SCALE = 1.0
HUB_CIRCLE_ROOT_MARGIN_M = 0.30
# blade_direction有时只提供无向轴，符号可能为叶尖->叶根。初始化时只用
# 实体叶根点消除正负二义性，不重新估计叶片方向或Blade ID。
AUTO_ORIENT_SPAN_FROM_CLOUD = True
# 根据Hub->UAV在转子平面内的朝向，从已有Blade1~3方向中选择当前叶片。
AUTO_SELECT_FRONT_BLADE = False
AUTO_SELECT_MAX_ANGLE_DEG = 45.0
AUTO_SELECT_STABLE_FRAMES = 2
AUTO_SELECT_MIN_RADIAL_DISTANCE_M = 0.50
MAX_BLADE_SPAN_M = 65.0
# 无人机位于叶根、尚未沿展向移动时通常只能看到一个稀疏横截面；3点
# 足以建立受最小尺寸保护的启动盒，2点仍保持等待。
INITIAL_MIN_POINTS = 3
MIN_FRAME_BLADE_POINTS = 5
# 初始化前累计一段已配准点云，改善叶根横截面单帧只有少量点的问题。
INITIAL_ACCUMULATION_DURATION_S = 2.0

# 初始宽ROI只负责寻找叶根；初始化后改用当前包围盒附近的连续走廊。
INITIAL_CHORD_HALF_WIDTH_M = 4.0
INITIAL_NORMAL_HALF_THICKNESS_M = 1.2
CHORD_CONTINUITY_MARGIN_M = 0.60
NORMAL_CONTINUITY_MARGIN_M = 0.35
CONTINUITY_BACKTRACK_M = 0.50
MAX_CONTINUITY_GAP_M = 0.80
MIN_NEW_POINTS = 3
MIN_EXTENSION_M = 0.05

# 无人机只允许使用其当前展向位置前方有限范围内的点，避免整片叶片点云
# 在第一帧就把包围盒直接扩展到叶尖。
UAV_FORWARD_LOOKAHEAD_M = 4.0
UAV_START_DISTANCE_M = 0.50
FINISH_UAV_LAG_M = 1.5
NO_NEW_POINT_FRAMES = 3
BBOX_LENGTH_EPSILON_M = 0.05
STABLE_DURATION_S = 2.0
NO_NEW_CLOUD_TIMEOUT_S = 2.0
REQUIRE_MISSION_ENABLE = False

# 抑制包围盒尺寸突变，并对s_max进行单调滑动平均。
MAX_SPAN_GROWTH_PER_FRAME_M = 2.00
MAX_LATERAL_GROWTH_PER_FRAME_M = 0.15
S_MAX_SMOOTH_WINDOW = 2
BOUND_LOW_PERCENTILE = 2.0
BOUND_HIGH_PERCENTILE = 98.0
BBOX_CHORD_PADDING_M = 0.05
BBOX_NORMAL_PADDING_M = 0.03
MIN_BBOX_CROSS_SIZE_M = 0.03

# 累计点用于/blade_points显示和稳健横截面范围估计。
ACCUMULATED_VOXEL_SIZE_M = 0.05
MAX_ACCUMULATED_POINTS = 80000
# 包围盒完成后仍累计其他观察面的叶片点，但不再改变已完成的盒子长度。
ACCUMULATE_AFTER_FINISHED = True
FINISHED_ACCUMULATION_SPAN_MARGIN_M = 0.15
# 多面观察的基础接收区保持紧凑，避免叶根附近串入轮毂、塔筒和相邻
# 叶片；随后只随展向距离逐步放宽，容纳叶尖弯曲和扭转。
MULTIVIEW_CHORD_WIDTH_MULTIPLIER = 0.75
MULTIVIEW_NORMAL_WIDTH_MULTIPLIER = 0.75
CROSS_GATE_SPAN_EXPANSION_RATIO = 0.03
MAX_CROSS_GATE_SPAN_EXPANSION_M = 1.00
# 用已确认叶片点按展向分箱建立弯曲中心线。叶尖外推斜率受限，避免
# 少量错误点使中心线突然转向其它结构。
CENTERLINE_BIN_WIDTH_M = 1.00
CENTERLINE_MIN_BIN_POINTS = 5
CENTERLINE_EXTRAPOLATION_BINS = 6
CENTERLINE_MAX_CROSS_SLOPE = 0.20

# 四条轨迹沿展向等距采样。standoff默认为0，即严格位于四个长面中心。
PATH_POINT_SPACING_M = 0.50
PATH_STANDOFF_M = 0.0
# 巡检盒与检测盒分离：以实时叶片弦向宽度为基准确定巡检总宽度，
# 再把由此得到的同一净空距离加到c/h四侧，保证四个面距叶片一致。
# 塔筒点由上游/cloud_without_tower剔除，此处保持任务要求的10倍范围。
INSPECTION_BBOX_WIDTH_MULTIPLIER = 10.0

# 黄色面实际执行完成后，利用其观察点轨迹修正叶片展向。该信息来自
# 已经贴合叶片的黄色观察点，比受不规则点云影响的单个BRI方向稳定。
YELLOW_DIRECTION_CORRECTION_ENABLED = True
YELLOW_DIRECTION_MIN_POINTS = 6
YELLOW_DIRECTION_MIN_LENGTH_M = 3.0
YELLOW_DIRECTION_EARLY_CORRECTION_ENABLED = True
YELLOW_DIRECTION_EARLY_MIN_POINTS = 10
YELLOW_DIRECTION_EARLY_MIN_LENGTH_M = 5.0
# 黄色面巡检过程中每覆盖一段距离就渐进更新一次观察盒。单次只允许
# 小角度旋转，避免未来路径突然跳动；最终冻结时仍做一次全局确认。
YELLOW_DIRECTION_PROGRESSIVE_ENABLED = True
YELLOW_DIRECTION_PROGRESSIVE_POINT_INTERVAL = 8
YELLOW_DIRECTION_PROGRESSIVE_LENGTH_INTERVAL_M = 3.0
YELLOW_DIRECTION_PROGRESSIVE_MAX_STEP_DEG = 3.0
YELLOW_DIRECTION_PROGRESSIVE_MIN_STEP_DEG = 0.20
# 即使只差很小角度也执行最终对齐；用户要求观察盒长边与黄色观察点
# 序列严格平行，而不是只在偏差超过某个角度时才近似修正。
YELLOW_DIRECTION_MIN_ANGLE_DEG = 0.0
YELLOW_DIRECTION_MAX_ANGLE_DEG = 35.0
YELLOW_DIRECTION_MIN_LINEARITY = 4.0

# RViz显示参数。
BBOX_LINE_WIDTH_M = 0.10
PATH_LINE_WIDTH_M = 0.16
TEXT_HEIGHT_M = 0.60
MARKER_ALPHA = 1.0
LOG_PERIOD_S = 1.0
ALGORITHM_REVISION = (
    "20260728-bbox-planner-v35-progressive-yellow-alignment")
VECTOR_EPSILON = 1.0e-8


XYZRGB_FIELDS = [
    PointField("x", 0, PointField.FLOAT32, 1),
    PointField("y", 4, PointField.FLOAT32, 1),
    PointField("z", 8, PointField.FLOAT32, 1),
    PointField("rgb", 12, PointField.FLOAT32, 1),
]


def normalize(vector):
    """返回三维单位向量；输入异常时返回None。"""
    vector = np.asarray(vector, dtype=np.float64)
    length = float(np.linalg.norm(vector))
    if vector.shape != (3,) or not np.isfinite(length) or length < VECTOR_EPSILON:
        return None
    return vector / length


def circular_error_deg(first, second):
    """计算两个0~360度角之间的最小圆周误差。"""
    return abs((float(first) - float(second) + 180.0) % 360.0 - 180.0)


def ros_point(vector):
    """numpy三维坐标转换为geometry_msgs/Point。"""
    return Point(x=float(vector[0]), y=float(vector[1]), z=float(vector[2]))


def packed_rgb(red, green, blue):
    """将8位RGB打包成PointCloud2常用的FLOAT32 rgb字段。"""
    integer = (int(red) << 16) | (int(green) << 8) | int(blue)
    return struct.unpack("f", struct.pack("I", integer))[0]


GREEN_RGB = packed_rgb(0, 255, 0)


class PlannerConfig:
    """集中读取、校验全部私有ROS参数。"""

    def __init__(self):
        # 输入接口；若现场话题不同，只需通过私有参数重映射。
        self.cloud_topic = rospy.get_param(
            "~cloud_topic", DEFAULT_CLOUD_TOPIC)
        self.hub_topic = rospy.get_param(
            "~hub_topic", DEFAULT_HUB_TOPIC)
        self.rotor_normal_topic = rospy.get_param(
            "~rotor_normal_topic", DEFAULT_ROTOR_NORMAL_TOPIC)
        self.blade_direction_topic = rospy.get_param(
            "~blade_direction_topic", DEFAULT_BLADE_DIRECTION_TOPIC)
        self.blade_id_topic = rospy.get_param(
            "~blade_id_topic", DEFAULT_BLADE_ID_TOPIC)
        self.front_blade_id_topic = rospy.get_param(
            "~front_blade_id_topic", DEFAULT_FRONT_BLADE_ID_TOPIC)
        self.rest_angle_topic = rospy.get_param(
            "~rest_angle_topic", DEFAULT_REST_ANGLE_TOPIC)
        self.uav_pose_topic = rospy.get_param(
            "~uav_pose_topic", DEFAULT_UAV_POSE_TOPIC)
        self.hub_circle_radius_topic = rospy.get_param(
            "~hub_circle_radius_topic", DEFAULT_HUB_CIRCLE_RADIUS_TOPIC)
        self.fsm_state_topic = str(rospy.get_param(
            "~fsm_state_topic", "/wtb/climb/fsm_state"))
        self.bri_points_topic = str(rospy.get_param(
            "~bri_points_topic", "/bri_points"))
        self.tower_reference_topic = str(rospy.get_param(
            "~tower_reference_topic", "/wtb/tower_profile/axis_reference"))

        # 输出接口。
        self.bbox_topic = rospy.get_param(
            "~bbox_topic", DEFAULT_BBOX_TOPIC)
        self.blade_points_topic = rospy.get_param(
            "~blade_points_topic", DEFAULT_BLADE_POINTS_TOPIC)
        self.inspection_paths_topic = rospy.get_param(
            "~inspection_paths_topic", DEFAULT_INSPECTION_PATHS_TOPIC)
        self.status_marker_topic = rospy.get_param(
            "~status_marker_topic", DEFAULT_STATUS_MARKER_TOPIC)
        self.selected_blade_topic = rospy.get_param(
            "~selected_blade_topic", DEFAULT_SELECTED_BLADE_TOPIC)
        self.bbox_state_topic = rospy.get_param(
            "~bbox_state_topic", DEFAULT_BBOX_STATE_TOPIC)
        self.planner_enable_topic = rospy.get_param(
            "~planner_enable_topic", DEFAULT_PLANNER_ENABLE_TOPIC)
        self.requested_path_topic = rospy.get_param(
            "~requested_path_topic", DEFAULT_REQUESTED_PATH_TOPIC)
        self.active_point_topic = rospy.get_param(
            "~active_point_topic", DEFAULT_ACTIVE_POINT_TOPIC)
        self.bbox_freeze_service = rospy.get_param(
            "~bbox_freeze_service", DEFAULT_BBOX_FREEZE_SERVICE)

        # 叶片与ROI参数。
        self.front_blade_id = int(np.clip(rospy.get_param(
            "~front_blade_id", DEFAULT_FRONT_BLADE_ID), 1, BLADE_COUNT))
        self.root_s_min = float(rospy.get_param(
            "~root_s_min", ROOT_S_MIN_M))
        self.root_s_max = max(self.root_s_min + 0.05, float(rospy.get_param(
            "~root_s_max", ROOT_S_MAX_M)))
        self.auto_root_search = bool(rospy.get_param(
            "~auto_root_search", AUTO_ROOT_SEARCH))
        self.root_search_max = max(self.root_s_max, float(rospy.get_param(
            "~root_search_max", ROOT_SEARCH_MAX_M)))
        self.root_search_step = max(0.05, float(rospy.get_param(
            "~root_search_step", ROOT_SEARCH_STEP_M)))
        self.root_search_uav_margin = max(0.0, float(rospy.get_param(
            "~root_search_uav_margin", ROOT_SEARCH_UAV_MARGIN_M)))
        self.root_use_uav_anchor = bool(rospy.get_param(
            "~root_use_uav_anchor", ROOT_USE_UAV_ANCHOR))
        self.root_adaptive_backtrack = bool(rospy.get_param(
            "~root_adaptive_backtrack", ROOT_ADAPTIVE_BACKTRACK))
        self.root_profile_bin_width_ratio = max(0.01, float(
            rospy.get_param("~root_profile_bin_width_ratio",
                            ROOT_PROFILE_BIN_WIDTH_RATIO)))
        self.root_profile_min_bin = max(0.01, float(rospy.get_param(
            "~root_profile_min_bin", ROOT_PROFILE_MIN_BIN_M)))
        self.root_profile_max_bin = max(
            self.root_profile_min_bin, float(rospy.get_param(
                "~root_profile_max_bin", ROOT_PROFILE_MAX_BIN_M)))
        self.root_profile_max_cross_growth = max(1.1, float(
            rospy.get_param("~root_profile_max_cross_growth",
                            ROOT_PROFILE_MAX_CROSS_GROWTH)))
        self.root_profile_max_center_shift_ratio = max(0.1, float(
            rospy.get_param("~root_profile_max_center_shift_ratio",
                            ROOT_PROFILE_MAX_CENTER_SHIFT_RATIO)))
        self.root_profile_min_points = max(1, int(rospy.get_param(
            "~root_profile_min_points", ROOT_PROFILE_MIN_POINTS)))
        self.use_hub_circle_root = bool(rospy.get_param(
            "~use_hub_circle_root", USE_HUB_CIRCLE_ROOT))
        self.require_hub_circle_radius = bool(rospy.get_param(
            "~require_hub_circle_radius", REQUIRE_HUB_CIRCLE_RADIUS))
        self.hub_circle_root_scale = max(0.1, float(rospy.get_param(
            "~hub_circle_root_scale", HUB_CIRCLE_ROOT_SCALE)))
        self.hub_circle_root_margin = float(rospy.get_param(
            "~hub_circle_root_margin", HUB_CIRCLE_ROOT_MARGIN_M))
        self.auto_orient_span_from_cloud = bool(rospy.get_param(
            "~auto_orient_span_from_cloud", AUTO_ORIENT_SPAN_FROM_CLOUD))
        self.auto_select_front_blade = bool(rospy.get_param(
            "~auto_select_front_blade", AUTO_SELECT_FRONT_BLADE))
        self.auto_select_max_angle_deg = float(np.clip(rospy.get_param(
            "~auto_select_max_angle_deg", AUTO_SELECT_MAX_ANGLE_DEG),
            1.0, 89.0))
        self.auto_select_stable_frames = max(1, int(rospy.get_param(
            "~auto_select_stable_frames", AUTO_SELECT_STABLE_FRAMES)))
        self.auto_select_min_radial_distance = max(0.0, float(
            rospy.get_param("~auto_select_min_radial_distance",
                            AUTO_SELECT_MIN_RADIAL_DISTANCE_M)))
        self.max_blade_span = max(self.root_s_max, float(rospy.get_param(
            "~max_blade_span", MAX_BLADE_SPAN_M)))
        self.initial_min_points = max(3, int(rospy.get_param(
            "~initial_min_points", INITIAL_MIN_POINTS)))
        self.min_frame_blade_points = max(1, int(rospy.get_param(
            "~min_frame_blade_points", MIN_FRAME_BLADE_POINTS)))
        self.initial_accumulation_duration = max(0.0, float(
            rospy.get_param("~initial_accumulation_duration",
                            INITIAL_ACCUMULATION_DURATION_S)))
        self.initial_chord_half_width = max(0.1, float(rospy.get_param(
            "~initial_chord_half_width", INITIAL_CHORD_HALF_WIDTH_M)))
        self.initial_normal_half_thickness = max(0.05, float(rospy.get_param(
            "~initial_normal_half_thickness",
            INITIAL_NORMAL_HALF_THICKNESS_M)))

        # 连续增长参数。
        self.chord_continuity_margin = max(0.0, float(rospy.get_param(
            "~chord_continuity_margin", CHORD_CONTINUITY_MARGIN_M)))
        self.normal_continuity_margin = max(0.0, float(rospy.get_param(
            "~normal_continuity_margin", NORMAL_CONTINUITY_MARGIN_M)))
        self.continuity_backtrack = max(0.0, float(rospy.get_param(
            "~continuity_backtrack", CONTINUITY_BACKTRACK_M)))
        self.max_continuity_gap = max(0.05, float(rospy.get_param(
            "~max_continuity_gap", MAX_CONTINUITY_GAP_M)))
        self.min_new_points = max(1, int(rospy.get_param(
            "~min_new_points", MIN_NEW_POINTS)))
        self.min_extension = max(0.001, float(rospy.get_param(
            "~min_extension", MIN_EXTENSION_M)))

        # 无人机门控与结束判定。
        self.uav_forward_lookahead = max(0.0, float(rospy.get_param(
            "~uav_forward_lookahead", UAV_FORWARD_LOOKAHEAD_M)))
        self.uav_start_distance = max(0.0, float(rospy.get_param(
            "~uav_start_distance", UAV_START_DISTANCE_M)))
        self.finish_uav_lag = max(0.0, float(rospy.get_param(
            "~finish_uav_lag", FINISH_UAV_LAG_M)))
        self.no_new_point_frames = max(1, int(rospy.get_param(
            "~no_new_point_frames", NO_NEW_POINT_FRAMES)))
        self.bbox_length_epsilon = max(0.001, float(rospy.get_param(
            "~bbox_length_epsilon", BBOX_LENGTH_EPSILON_M)))
        self.stable_duration = max(0.0, float(rospy.get_param(
            "~stable_duration", STABLE_DURATION_S)))
        self.no_new_cloud_timeout = max(0.1, float(rospy.get_param(
            "~no_new_cloud_timeout", NO_NEW_CLOUD_TIMEOUT_S)))
        self.require_mission_enable = bool(rospy.get_param(
            "~require_mission_enable", REQUIRE_MISSION_ENABLE))

        # 平滑、突变限制与稳健边界。
        self.max_span_growth = max(self.min_extension, float(rospy.get_param(
            "~max_span_growth_per_frame", MAX_SPAN_GROWTH_PER_FRAME_M)))
        self.max_lateral_growth = max(0.001, float(rospy.get_param(
            "~max_lateral_growth_per_frame",
            MAX_LATERAL_GROWTH_PER_FRAME_M)))
        self.s_max_smooth_window = max(1, int(rospy.get_param(
            "~s_max_smooth_window", S_MAX_SMOOTH_WINDOW)))
        self.bound_low_percentile = float(np.clip(rospy.get_param(
            "~bound_low_percentile", BOUND_LOW_PERCENTILE), 0.0, 20.0))
        self.bound_high_percentile = float(np.clip(rospy.get_param(
            "~bound_high_percentile", BOUND_HIGH_PERCENTILE), 80.0, 100.0))
        self.bbox_chord_padding = max(0.0, float(rospy.get_param(
            "~bbox_chord_padding", BBOX_CHORD_PADDING_M)))
        self.bbox_normal_padding = max(0.0, float(rospy.get_param(
            "~bbox_normal_padding", BBOX_NORMAL_PADDING_M)))
        self.min_bbox_cross_size = max(0.001, float(rospy.get_param(
            "~min_bbox_cross_size", MIN_BBOX_CROSS_SIZE_M)))

        # 累计点云与轨迹参数。
        self.accumulated_voxel_size = max(0.0, float(rospy.get_param(
            "~accumulated_voxel_size", ACCUMULATED_VOXEL_SIZE_M)))
        self.max_accumulated_points = max(1000, int(rospy.get_param(
            "~max_accumulated_points", MAX_ACCUMULATED_POINTS)))
        self.accumulate_after_finished = bool(rospy.get_param(
            "~accumulate_after_finished", ACCUMULATE_AFTER_FINISHED))
        self.finished_accumulation_span_margin = max(0.0, float(
            rospy.get_param("~finished_accumulation_span_margin",
                            FINISHED_ACCUMULATION_SPAN_MARGIN_M)))
        self.multiview_chord_width_multiplier = max(0.5, float(
            rospy.get_param("~multiview_chord_width_multiplier",
                            MULTIVIEW_CHORD_WIDTH_MULTIPLIER)))
        self.multiview_normal_width_multiplier = max(0.5, float(
            rospy.get_param("~multiview_normal_width_multiplier",
                            MULTIVIEW_NORMAL_WIDTH_MULTIPLIER)))
        self.cross_gate_span_expansion_ratio = max(0.0, float(
            rospy.get_param("~cross_gate_span_expansion_ratio",
                            CROSS_GATE_SPAN_EXPANSION_RATIO)))
        self.max_cross_gate_span_expansion = max(0.0, float(
            rospy.get_param("~max_cross_gate_span_expansion",
                            MAX_CROSS_GATE_SPAN_EXPANSION_M)))
        self.centerline_bin_width = max(0.20, float(rospy.get_param(
            "~centerline_bin_width", CENTERLINE_BIN_WIDTH_M)))
        self.centerline_min_bin_points = max(3, int(rospy.get_param(
            "~centerline_min_bin_points", CENTERLINE_MIN_BIN_POINTS)))
        self.centerline_extrapolation_bins = max(2, int(rospy.get_param(
            "~centerline_extrapolation_bins",
            CENTERLINE_EXTRAPOLATION_BINS)))
        self.centerline_max_cross_slope = max(0.01, float(
            rospy.get_param("~centerline_max_cross_slope",
                            CENTERLINE_MAX_CROSS_SLOPE)))
        self.path_point_spacing = max(0.05, float(rospy.get_param(
            "~path_point_spacing", PATH_POINT_SPACING_M)))
        self.path_standoff = max(0.0, float(rospy.get_param(
            "~path_standoff", PATH_STANDOFF_M)))
        self.inspection_bbox_width_multiplier = max(1.0, float(
            rospy.get_param("~inspection_bbox_width_multiplier",
                            INSPECTION_BBOX_WIDTH_MULTIPLIER)))
        self.yellow_direction_correction_enabled = bool(rospy.get_param(
            "~yellow_direction_correction_enabled",
            YELLOW_DIRECTION_CORRECTION_ENABLED))
        self.yellow_direction_min_points = max(3, int(rospy.get_param(
            "~yellow_direction_min_points",
            YELLOW_DIRECTION_MIN_POINTS)))
        self.yellow_direction_min_length = max(0.5, float(rospy.get_param(
            "~yellow_direction_min_length",
            YELLOW_DIRECTION_MIN_LENGTH_M)))
        self.yellow_direction_early_correction_enabled = bool(
            rospy.get_param(
                "~yellow_direction_early_correction_enabled",
                YELLOW_DIRECTION_EARLY_CORRECTION_ENABLED))
        self.yellow_direction_early_min_points = max(
            3, int(rospy.get_param(
                "~yellow_direction_early_min_points",
                YELLOW_DIRECTION_EARLY_MIN_POINTS)))
        self.yellow_direction_early_min_length = max(
            0.5, float(rospy.get_param(
                "~yellow_direction_early_min_length",
                YELLOW_DIRECTION_EARLY_MIN_LENGTH_M)))
        self.yellow_direction_progressive_enabled = bool(
            rospy.get_param(
                "~yellow_direction_progressive_enabled",
                YELLOW_DIRECTION_PROGRESSIVE_ENABLED))
        self.yellow_direction_progressive_point_interval = max(
            3, int(rospy.get_param(
                "~yellow_direction_progressive_point_interval",
                YELLOW_DIRECTION_PROGRESSIVE_POINT_INTERVAL)))
        self.yellow_direction_progressive_length_interval = max(
            0.5, float(rospy.get_param(
                "~yellow_direction_progressive_length_interval",
                YELLOW_DIRECTION_PROGRESSIVE_LENGTH_INTERVAL_M)))
        self.yellow_direction_progressive_max_step_deg = max(
            0.25, float(rospy.get_param(
                "~yellow_direction_progressive_max_step_deg",
                YELLOW_DIRECTION_PROGRESSIVE_MAX_STEP_DEG)))
        self.yellow_direction_progressive_min_step_deg = max(
            0.0, float(rospy.get_param(
                "~yellow_direction_progressive_min_step_deg",
                YELLOW_DIRECTION_PROGRESSIVE_MIN_STEP_DEG)))
        self.yellow_direction_min_angle_deg = max(0.0, float(
            rospy.get_param("~yellow_direction_min_angle_deg",
                            YELLOW_DIRECTION_MIN_ANGLE_DEG)))
        self.yellow_direction_max_angle_deg = float(np.clip(
            rospy.get_param("~yellow_direction_max_angle_deg",
                            YELLOW_DIRECTION_MAX_ANGLE_DEG),
            self.yellow_direction_min_angle_deg, 89.0))
        self.yellow_direction_min_linearity = max(1.0, float(
            rospy.get_param("~yellow_direction_min_linearity",
                            YELLOW_DIRECTION_MIN_LINEARITY)))

        # 显示与运行参数。
        self.bbox_line_width = max(0.01, float(rospy.get_param(
            "~bbox_line_width", BBOX_LINE_WIDTH_M)))
        self.path_line_width = max(0.01, float(rospy.get_param(
            "~path_line_width", PATH_LINE_WIDTH_M)))
        self.text_height = max(0.1, float(rospy.get_param(
            "~text_height", TEXT_HEIGHT_M)))
        self.marker_alpha = float(np.clip(rospy.get_param(
            "~marker_alpha", MARKER_ALPHA), 0.05, 1.0))
        self.log_period = max(0.1, float(rospy.get_param(
            "~log_period", LOG_PERIOD_S)))
        self.strict_frame_match = bool(rospy.get_param(
            "~strict_frame_match", True))

        # 可选静态接口。当相应topic不存在时，可通过参数直接提供已有结果。
        self.static_hub_center = self._optional_vector("~static_hub_center")
        self.static_rotor_normal = self._optional_vector(
            "~static_rotor_normal", normalize_value=True)
        self.static_blade_direction = self._optional_vector(
            "~static_blade_direction", normalize_value=True)
        self.static_uav_position = self._optional_vector(
            "~static_uav_position")
        static_radius = float(rospy.get_param(
            "~static_hub_circle_radius", -1.0))
        self.static_hub_circle_radius = (
            static_radius if np.isfinite(static_radius) and
            static_radius > 0.0 else None)
        self.static_frame_id = str(rospy.get_param(
            "~static_frame_id", "map"))

    @staticmethod
    def _optional_vector(name, normalize_value=False):
        value = rospy.get_param(name, [])
        if not isinstance(value, (list, tuple)) or len(value) != 3:
            return None
        vector = np.asarray(value, dtype=np.float64)
        if not np.all(np.isfinite(vector)):
            return None
        return normalize(vector) if normalize_value else vector


class BladeBBoxInspectionPlanner:
    """维护单叶片动态包围盒并生成四条长面中心轨迹。"""

    STATUS_BUILDING = "BUILDING"
    STATUS_FINISHED = "FINISHED"

    def __init__(self):
        self.config = PlannerConfig()
        self.lock = threading.RLock()
        self.tracker = BladeBBoxTracker(self.config)

        # 上游接口缓存；不会在本节点内重新估计这些量。
        self.hub_center = (None if self.config.static_hub_center is None
                           else self.config.static_hub_center.copy())
        self.rotor_normal = (None if self.config.static_rotor_normal is None
                             else self.config.static_rotor_normal.copy())
        self.raw_blade_directions = None
        self.static_blade_direction = (
            None if self.config.static_blade_direction is None
            else self.config.static_blade_direction.copy())
        self.rest_angles = None
        self.front_blade_id = self.config.front_blade_id
        self.external_front_blade_id = self.front_blade_id
        self.blade_id_status = "WAITING"
        self.master_state = ""
        self.bri_points = None
        self.bri_root_s = None
        self.tower_reference = None
        self.tower_reference_frame = ""
        self.uav_position = (None if self.config.static_uav_position is None
                             else self.config.static_uav_position.copy())
        self.uav_position_source = (
            "static" if self.uav_position is not None else "waiting")
        self.hub_circle_radius = self.config.static_hub_circle_radius
        self.root_anchor_source = "waiting"

        self.geometry_frame = (self.config.static_frame_id
                               if self.hub_center is not None else "")
        self.uav_frame = (self.config.static_frame_id
                          if self.uav_position is not None else "")
        self.auto_candidate_id = None
        self.auto_candidate_count = 0
        self.selection_angle_deg = None
        self.selection_source = "front_blade_id"
        self.last_uav_span_sign = None

        # 初始化成功后锁定本轮巡检局部坐标，避免上游小幅抖动扭曲已累计盒子。
        self.bbox_hub = None
        self.u_span = None
        self.u_chord = None
        self.u_normal = None
        self.bbox_frame = "map"

        self.initialized = False
        self.status = self.STATUS_BUILDING
        self.finished_announced = False
        self.planner_enabled = False
        self.bbox_frozen = False
        self.stable_candidate_since = None
        self.last_valid_cloud_stamp = rospy.Time(0)
        self.last_extension_stamp = rospy.Time(0)
        self.last_stability_length = None
        self.inspection_started = False
        self.initial_uav_s = None
        self.max_uav_s = None
        self.no_new_count = 0
        self.s_max_history = deque(maxlen=self.config.s_max_smooth_window)

        self.s_min = None
        self.s_max = None
        self.c_min = None
        self.c_max = None
        self.h_min = None
        self.h_max = None
        # 橙色接近段开始时锁定飞行盒横截面。后续点云仍可增加s_max，
        # 但绿色RViz盒和四面飞行边界必须保持为同一组数值。
        self.locked_inspection_cross_bounds = None
        self.accumulated_points = np.empty((0, 3), dtype=np.float64)
        # 仅用于包围盒初始化。元素为(点云时间秒, 世界坐标点数组)。
        self.initial_cloud_buffer = deque()
        self.initial_accumulation_start_time = None
        self.last_path_point_count = 0
        self.last_accumulation_accepted = 0
        self.last_accumulation_added = 0
        self.last_accumulation_bounds = None
        # 黄色面的实际活动观察点，按point_index去重保存。黄色完成后
        # 用这些点的主方向修正本轮展向，再为红/紫/蓝面冻结观察盒。
        self.yellow_observation_points = {}
        self.yellow_direction_corrected = False
        self.yellow_direction_early_corrected = False
        self.yellow_direction_finalized = False
        self.yellow_direction_reference_span = None
        self.yellow_direction_correction_deg = 0.0
        self.yellow_direction_parallel_error_deg = None
        self.yellow_progressive_update_count = 0
        self.yellow_progressive_last_point_count = 0
        self.yellow_progressive_last_length = 0.0

        # 输出全部为感知/规划可视化，不包含控制命令。
        self.bbox_pub = rospy.Publisher(
            self.config.bbox_topic, Marker, queue_size=1)
        self.blade_points_pub = rospy.Publisher(
            self.config.blade_points_topic, PointCloud2, queue_size=1)
        self.paths_pub = rospy.Publisher(
            self.config.inspection_paths_topic, MarkerArray, queue_size=1)
        self.status_pub = rospy.Publisher(
            self.config.status_marker_topic, Marker, queue_size=1)
        self.selected_blade_pub = rospy.Publisher(
            self.config.selected_blade_topic, Int32,
            queue_size=1, latch=True)
        self.bbox_state_pub = rospy.Publisher(
            self.config.bbox_state_topic, BladeBBox,
            queue_size=1, latch=True)

        rospy.Subscriber(self.config.hub_topic, PointStamped,
                         self._hub_callback, queue_size=1)
        rospy.Subscriber(self.config.rotor_normal_topic, Vector3Stamped,
                         self._normal_callback, queue_size=1)
        rospy.Subscriber(self.config.blade_direction_topic, PoseArray,
                         self._blade_direction_callback, queue_size=1)
        rospy.Subscriber(self.config.blade_id_topic, String,
                         self._blade_id_callback, queue_size=1)
        rospy.Subscriber(self.config.front_blade_id_topic, Int32,
                         self._front_blade_id_callback, queue_size=1)
        rospy.Subscriber(self.config.rest_angle_topic, Float32MultiArray,
                         self._rest_angle_callback, queue_size=1)
        rospy.Subscriber(self.config.uav_pose_topic, Odometry,
                         self._uav_pose_callback, queue_size=1)
        # The inspection geometry and cloud are in the translated WTB map.
        # Gazebo world pose is intentionally not subscribed here.
        rospy.Subscriber(self.config.hub_circle_radius_topic, Float32,
                         self._hub_circle_radius_callback, queue_size=1)
        rospy.Subscriber(self.config.fsm_state_topic, String,
                         self._fsm_state_callback, queue_size=1)
        rospy.Subscriber(self.config.bri_points_topic, PoseArray,
                         self._bri_points_callback, queue_size=1)
        rospy.Subscriber(self.config.tower_reference_topic, PointStamped,
                         self._tower_reference_callback, queue_size=1)
        rospy.Subscriber(self.config.requested_path_topic, String,
                         self._requested_path_callback, queue_size=1)
        rospy.Subscriber(self.config.active_point_topic, InspectionPoint,
                         self._active_point_callback, queue_size=10)
        rospy.Subscriber(self.config.cloud_topic, PointCloud2,
                         self._cloud_callback, queue_size=1,
                         buff_size=2 ** 26)
        self.freeze_service = rospy.Service(
            self.config.bbox_freeze_service, SetBool,
            self._freeze_service_callback)

        rospy.loginfo(
            "[BBOX] planner ready\n"
            "  revision: %s\n"
            "  cloud: %s\n"
            "  uav_pose: %s\n"
            "  front_blade: %d\n"
            "  outputs: %s, %s, %s, %s\n"
            "  structured bbox: %s\n"
            "  mission gate: %s enabled=%s\n"
            "  internal control/flight points: disabled",
            ALGORITHM_REVISION, self.config.cloud_topic,
            self.config.uav_pose_topic,
            self.front_blade_id,
            self.config.bbox_topic, self.config.blade_points_topic,
            self.config.inspection_paths_topic,
            self.config.status_marker_topic,
            self.config.bbox_state_topic,
            self.config.planner_enable_topic, self.planner_enabled)
        self.selected_blade_pub.publish(Int32(data=self.front_blade_id))

    # ============================== 输入回调 ==============================
    def _hub_callback(self, message):
        hub = np.asarray((message.point.x, message.point.y, message.point.z),
                         dtype=np.float64)
        if not np.all(np.isfinite(hub)):
            return
        with self.lock:
            self.hub_center = hub
            if message.header.frame_id:
                self.geometry_frame = message.header.frame_id

    def _normal_callback(self, message):
        normal = normalize((message.vector.x, message.vector.y,
                            message.vector.z))
        if normal is None:
            return
        with self.lock:
            # 法向符号连续，防止u_chord随上游法向翻转。
            if self.rotor_normal is not None and np.dot(
                    normal, self.rotor_normal) < 0.0:
                normal = -normal
            self.rotor_normal = normal
            if message.header.frame_id:
                self.geometry_frame = message.header.frame_id

    def _blade_direction_callback(self, message):
        if len(message.poses) != BLADE_COUNT:
            rospy.logwarn_throttle(
                2.0, "[BBOX] blade_direction数量=%d，需要3条",
                len(message.poses))
            return
        directions = []
        for pose in message.poses:
            direction = normalize((pose.position.x, pose.position.y,
                                   pose.position.z))
            if direction is None:
                rospy.logwarn_throttle(2.0, "[BBOX] 收到零长度叶片方向")
                return
            directions.append(direction)
        with self.lock:
            self.raw_blade_directions = np.asarray(directions)
            if message.header.frame_id:
                self.geometry_frame = message.header.frame_id

    def _blade_id_callback(self, message):
        # 当前项目/blade_id是停机角节点发布的可读状态字符串。
        with self.lock:
            self.blade_id_status = str(message.data)

    def _rest_angle_callback(self, message):
        values = np.asarray(message.data, dtype=np.float64)
        if len(values) == BLADE_COUNT and np.all(np.isfinite(values)):
            with self.lock:
                self.rest_angles = values % 360.0

    def _fsm_state_callback(self, message):
        state = str(message.data or "").strip()
        active = state.startswith("BLADE_") and state != "BLADE_WAIT_READY"
        with self.lock:
            previous = self.master_state
            self.master_state = state
            if active == self.planner_enabled:
                return
            self.planner_enabled = active
            if active:
                rospy.loginfo(
                    "[BBOX] master FSM=%s，启用Blade%d观察盒处理",
                    state, self.front_blade_id)
                if previous in ("", "BLADE_WAIT_READY"):
                    self._reset_inspection_locked()
            else:
                rospy.loginfo("[BBOX] master FSM=%s，停止点云处理", state)

    def _bri_points_callback(self, message):
        if len(message.poses) != BLADE_COUNT:
            return
        points = np.asarray([
            (pose.position.x, pose.position.y, pose.position.z)
            for pose in message.poses], dtype=np.float64)
        if not np.all(np.isfinite(points)):
            return
        with self.lock:
            self.bri_points = points
            if message.header.frame_id:
                self.geometry_frame = message.header.frame_id

    def _tower_reference_callback(self, message):
        point = np.asarray((message.point.x, message.point.y, message.point.z),
                           dtype=np.float64)
        if not np.all(np.isfinite(point)):
            return
        with self.lock:
            self.tower_reference = point
            self.tower_reference_frame = str(
                message.header.frame_id or "").lstrip("/")

    def _front_blade_id_callback(self, message):
        blade_id = int(message.data)
        if not 1 <= blade_id <= BLADE_COUNT:
            rospy.logwarn_throttle(
                2.0, "[BBOX] front_blade_id=%d无效，只允许1~3", blade_id)
            return
        with self.lock:
            self.external_front_blade_id = blade_id
            # 自动模式一旦根据UAV方位确定叶片，/front_blade_id只保留为
            # 上游参考，不再反向覆盖自动结果，避免两个来源来回重置包围盒。
            if (self.config.auto_select_front_blade and
                    self.selection_source == "uav_orientation"):
                if blade_id != self.front_blade_id:
                    rospy.loginfo_throttle(
                        2.0, "[BBOX] 保持UAV朝向选择Blade%d，"
                        "忽略外部front_blade_id=%d",
                        self.front_blade_id, blade_id)
                return
            if blade_id != self.front_blade_id:
                rospy.loginfo("[BBOX] 当前巡检叶片切换为Blade %d，重置包围盒",
                              blade_id)
                self.front_blade_id = blade_id
                self.selection_source = "front_blade_id"
                self._reset_inspection_locked()

    def _uav_pose_callback(self, message):
        """缓存WTB map里程计；规划层禁止使用Gazebo或MAVROS局部坐标。"""
        pose = message.pose.pose
        position = np.asarray((pose.position.x, pose.position.y,
                               pose.position.z), dtype=np.float64)
        if not np.all(np.isfinite(position)):
            return
        with self.lock:
            if self.config.static_uav_position is None:
                self.uav_position = position
                self.uav_position_source = "wtb_odom"
                if message.header.frame_id:
                    self.uav_frame = str(message.header.frame_id).lstrip("/")

    def _hub_circle_radius_callback(self, message):
        """缓存上游已经完成RANSAC与圆族稳定验证的轮毂圆半径。"""
        radius = float(message.data)
        if (not np.isfinite(radius) or radius <= 0.0 or
                radius > self.config.max_blade_span):
            rospy.logwarn_throttle(
                2.0, "[BBOX] 忽略无效hub_circle_radius=%.3f", radius)
            return
        with self.lock:
            self.hub_circle_radius = radius

    def _planner_enable_callback(self, message):
        """任务协调节点到达叶片2后才允许动态包围盒开始工作。"""
        enabled = bool(message.data)
        with self.lock:
            if enabled == self.planner_enabled:
                return
            self.planner_enabled = enabled
            if enabled:
                rospy.loginfo("[BBOX] 收到任务使能，开始构建Blade%d包围盒",
                              self.front_blade_id)
                self._reset_inspection_locked()
            else:
                rospy.logwarn("[BBOX] 任务未使能，停止包围盒更新并清除本轮结果")
                self._reset_inspection_locked()

    def _requested_path_callback(self, message):
        """橙色接近段开始时锁定显示盒与飞行面的共同横截面。

        过去只有路径生成器锁定flight bounds，而规划器仍随新点云扩大
        绿色观察盒，导致已经在旧边界上的飞机视觉上落入新盒子内部。
        此处让规划器成为锁定边界的唯一来源，同时继续允许s_max增长。
        """
        requested = str(message.data).strip()
        if requested != "approach_blade":
            return
        with self.lock:
            if (not self.initialized or
                    self.locked_inspection_cross_bounds is not None):
                return
            self.locked_inspection_cross_bounds = tuple(
                self._inspection_cross_bounds_locked())
            bounds = self.locked_inspection_cross_bounds
            rospy.loginfo(
                "[BBOX] 橙色接近段开始，锁定巡检横截面 "
                "c=[%.2f, %.2f] h=[%.2f, %.2f]；仅允许展向继续增长",
                bounds[0], bounds[1], bounds[2], bounds[3])

    def _yellow_observation_length_locked(self):
        """返回黄色观察点沿当前展向轴的稳健覆盖长度。"""
        if len(self.yellow_observation_points) < 2:
            return 0.0
        points = np.asarray([
            self.yellow_observation_points[index]
            for index in sorted(self.yellow_observation_points)],
            dtype=np.float64)
        projected = np.dot(points - self.bbox_hub, self.u_span)
        return float(
            np.percentile(projected, 98.0) -
            np.percentile(projected, 2.0))

    def _active_point_callback(self, message):
        """记录黄色观察点，并按覆盖里程分段渐进更新观察盒。"""
        if str(message.face_id).strip().lower() != "yellow":
            return
        point = np.asarray((
            message.observation_point.x,
            message.observation_point.y,
            message.observation_point.z), dtype=np.float64)
        if not np.all(np.isfinite(point)):
            return
        with self.lock:
            if not self.planner_enabled or not self.initialized:
                return
            corrected, detail = self.tracker.update_active_observation(
                message.point_index, point, face_id=message.face_id,
                final=False)
            if corrected:
                self._sync_tracker_state_locked()
                rospy.logwarn("[BBOX] YELLOW DIRECTION CORRECTED: %s", detail)
                return
            self.yellow_observation_points[int(message.point_index)] = point
            if (self.config.yellow_direction_early_correction_enabled and
                    not self.yellow_direction_early_corrected):
                corrected, detail = (
                    self._correct_from_yellow_observations_locked(
                        final=False))
                if corrected:
                    rospy.logwarn(
                        "[BBOX] EARLY YELLOW ALIGNMENT: %s", detail)
                    self.yellow_progressive_update_count = 1
                    self.yellow_progressive_last_point_count = len(
                        self.yellow_observation_points)
                    self.yellow_progressive_last_length = (
                        self._yellow_observation_length_locked())
                    # 不等待下一帧点云，立即把对齐后的盒发送给路径生成器
                    # 和RViz。已执行的黄色前缀由生成器锁定，不会被移动。
                    header = Header()
                    header.stamp = (
                        message.header.stamp
                        if message.header.stamp != rospy.Time(0)
                        else rospy.Time.now())
                    header.frame_id = self.bbox_frame
                    self._publish_all_locked(header)
                return

            if (not self.config.yellow_direction_progressive_enabled or
                    not self.yellow_direction_early_corrected or
                    self.yellow_direction_finalized):
                return
            point_count = len(self.yellow_observation_points)
            coverage = self._yellow_observation_length_locked()
            enough_new_points = (
                point_count - self.yellow_progressive_last_point_count >=
                self.config.yellow_direction_progressive_point_interval)
            enough_new_length = (
                coverage - self.yellow_progressive_last_length >=
                self.config.yellow_direction_progressive_length_interval)
            if not (enough_new_points and enough_new_length):
                return

            corrected, detail = (
                self._correct_from_yellow_observations_locked(
                    final=False, progressive=True))
            # 无论本段变化是否达到最小角度，都将触发基准推进到当前里程；
            # 下一次只会在又新增一段有效黄色轨迹后发生，避免10Hz反复尝试。
            self.yellow_progressive_last_point_count = point_count
            self.yellow_progressive_last_length = coverage
            if not corrected:
                rospy.loginfo(
                    "[BBOX] PROGRESSIVE YELLOW保持当前观察盒: %s",
                    detail)
                return
            self.yellow_progressive_update_count += 1
            rospy.logwarn(
                "[BBOX] PROGRESSIVE YELLOW ALIGNMENT #%d: %s",
                self.yellow_progressive_update_count, detail)
            header = Header()
            header.stamp = (
                message.header.stamp
                if message.header.stamp != rospy.Time(0)
                else rospy.Time.now())
            header.frame_id = self.bbox_frame
            self._publish_all_locked(header)

    def _correct_from_yellow_observations_locked(
            self, final=True, progressive=False):
        """令观察盒长轴与黄色观察点的三维PCA方向严格平行。

        黄色观察点是已经实际执行过的叶片表面目标序列。过去先把它的
        主方向投影到旧转子平面，因此当旧转子平面略有倾斜时，最终盒
        长轴仍会与黄色点列存在可见夹角。现在直接采用三维主方向作为
        u_span，再以旧u_normal为参考重建最接近原姿态的正交右手坐标系。
        """
        config = self.config
        if not config.yellow_direction_correction_enabled:
            return False, "黄色观察点方向校正已关闭"
        if final and self.yellow_direction_finalized:
            return False, "黄色观察点最终方向已经校正"
        if (not final and not progressive and
                self.yellow_direction_early_corrected):
            return False, "黄色观察点早期方向已经校正"
        min_points = (
            config.yellow_direction_min_points if final
            else config.yellow_direction_early_min_points)
        min_length = (
            config.yellow_direction_min_length if final
            else config.yellow_direction_early_min_length)
        if len(self.yellow_observation_points) < min_points:
            return False, "黄色观察点不足%d/%d" % (
                len(self.yellow_observation_points),
                min_points)

        points = np.asarray([
            self.yellow_observation_points[index]
            for index in sorted(self.yellow_observation_points)],
            dtype=np.float64)
        center = np.mean(points, axis=0)
        centered = points - center
        covariance = np.dot(centered.T, centered) / max(1, len(points))
        eigenvalues, eigenvectors = np.linalg.eigh(covariance)
        order = np.argsort(eigenvalues)
        largest = float(eigenvalues[order[-1]])
        second = max(float(eigenvalues[order[-2]]), VECTOR_EPSILON)
        linearity = largest / second
        candidate = normalize(eigenvectors[:, order[-1]])
        if (candidate is None or
                linearity < config.yellow_direction_min_linearity):
            return False, "黄色观察点直线性不足: %.2f<%.2f" % (
                linearity, config.yellow_direction_min_linearity)

        if np.dot(candidate, self.u_span) < 0.0:
            candidate = -candidate

        # 分段更新只允许小角度渐进旋转。若当前累计黄色点给出的方向
        # 变化较大，不拒绝整次更新，而是沿球面插值只前进一步。
        raw_cosine = float(np.clip(
            np.dot(candidate, self.u_span), -1.0, 1.0))
        raw_step_rad = math.acos(raw_cosine)
        raw_step_deg = math.degrees(raw_step_rad)
        if (progressive and raw_step_deg >
                config.yellow_direction_progressive_max_step_deg and
                raw_step_rad > VECTOR_EPSILON):
            ratio = (
                config.yellow_direction_progressive_max_step_deg /
                raw_step_deg)
            sine = math.sin(raw_step_rad)
            if abs(sine) > VECTOR_EPSILON:
                candidate = normalize(
                    math.sin((1.0 - ratio) * raw_step_rad) / sine *
                    self.u_span +
                    math.sin(ratio * raw_step_rad) / sine * candidate)
            else:
                candidate = normalize(
                    (1.0 - ratio) * self.u_span + ratio * candidate)
            if candidate is None:
                return False, "黄色分段方向插值失败"

        # 长轴必须直接等于黄色观察点主方向，不能再投影回旧平面。
        # 绕长轴的剩余自由度使用原转子法向约束，从而只做必要的最小
        # 姿态调整，同时保持(span,chord,normal)严格正交且为右手系。
        new_chord = normalize(np.cross(self.u_normal, candidate))
        if new_chord is None:
            return False, "黄色观察方向与原法向近平行，无法建立观察盒"
        new_normal = normalize(np.cross(candidate, new_chord))
        if new_normal is None:
            return False, "黄色观察方向无法建立正交法向"
        if np.dot(new_normal, self.u_normal) < 0.0:
            new_chord = -new_chord
            new_normal = -new_normal

        projected = np.dot(points - self.bbox_hub, candidate)
        observed_length = float(
            np.percentile(projected, 98.0) -
            np.percentile(projected, 2.0))
        if observed_length < min_length:
            return False, "黄色观察点覆盖长度不足: %.2fm<%.2fm" % (
                observed_length, min_length)

        cosine = float(np.clip(
            np.dot(candidate, self.u_span), -1.0, 1.0))
        step_correction_deg = math.degrees(math.acos(cosine))
        min_step_deg = (
            config.yellow_direction_progressive_min_step_deg
            if progressive else config.yellow_direction_min_angle_deg)
        max_step_deg = (
            config.yellow_direction_progressive_max_step_deg
            if progressive else config.yellow_direction_max_angle_deg)
        if step_correction_deg < min_step_deg:
            return False, "黄色观察方向变化很小: %.2fdeg" % (
                step_correction_deg)
        if step_correction_deg > max_step_deg + 1.0e-6:
            return False, "黄色观察方向变化过大: %.2fdeg>%.2fdeg" % (
                step_correction_deg,
                max_step_deg)
        if self.yellow_direction_reference_span is None:
            self.yellow_direction_reference_span = self.u_span.copy()
        total_cosine = float(np.clip(np.dot(
            candidate, self.yellow_direction_reference_span), -1.0, 1.0))
        total_correction_deg = math.degrees(math.acos(total_cosine))

        # 黄色观察点只负责修正展向，不能同时重新定义叶片宽度/厚度。
        # 若把旧累计长条点云直接投影到旋转后的坐标系，几十米展向的
        # 少量夹角会变成数米横向宽度，再被巡检倍率放大10倍，造成
        # 绿色观察盒瞬间变得巨大。校正前先保存真实横截面和已经锁定
        # 的飞行横截面，并将二者的中心旋转到新坐标系，尺寸保持不变。
        old_chord = self.u_chord.copy()
        old_normal = self.u_normal.copy()
        physical_c_size = float(self.c_max - self.c_min)
        physical_h_size = float(self.h_max - self.h_min)
        physical_center_offset = (
            0.5 * float(self.c_min + self.c_max) * old_chord +
            0.5 * float(self.h_min + self.h_max) * old_normal)
        old_flight_bounds = self._inspection_cross_bounds_locked()
        flight_c_size = float(
            old_flight_bounds[1] - old_flight_bounds[0])
        flight_h_size = float(
            old_flight_bounds[3] - old_flight_bounds[2])
        flight_center_offset = (
            0.5 * float(old_flight_bounds[0] + old_flight_bounds[1]) *
            old_chord +
            0.5 * float(old_flight_bounds[2] + old_flight_bounds[3]) *
            old_normal)
        physical_c_center = float(np.dot(
            physical_center_offset, new_chord))
        physical_h_center = float(np.dot(
            physical_center_offset, new_normal))
        flight_c_center = float(np.dot(
            flight_center_offset, new_chord))
        flight_h_center = float(np.dot(
            flight_center_offset, new_normal))
        preserved_c_bounds = (
            physical_c_center - 0.5 * physical_c_size,
            physical_c_center + 0.5 * physical_c_size)
        preserved_h_bounds = (
            physical_h_center - 0.5 * physical_h_size,
            physical_h_center + 0.5 * physical_h_size)
        preserved_flight_bounds = (
            flight_c_center - 0.5 * flight_c_size,
            flight_c_center + 0.5 * flight_c_size,
            flight_h_center - 0.5 * flight_h_size,
            flight_h_center + 0.5 * flight_h_size)

        local = self._project_points(
            self.accumulated_points, self.bbox_hub,
            candidate, new_chord, new_normal)
        observation_local = self._project_points(
            points, self.bbox_hub, candidate, new_chord, new_normal)

        root_floor = self.config.root_s_min
        if self.hub_circle_radius is not None:
            root_floor = max(
                root_floor,
                self.hub_circle_radius *
                self.config.hub_circle_root_scale +
                self.config.hub_circle_root_margin)
        if final:
            new_s_min = max(
                root_floor,
                float(np.percentile(observation_local[:, 0], 2.0)))
            new_s_max = min(
                self.config.max_blade_span,
                float(np.percentile(observation_local[:, 0], 98.0)))
        else:
            # 早期对齐只旋转观察盒，不把长度裁到“当前已经飞过”的
            # 部分；否则剩余黄色路线会暂时消失。之后仍允许s_max随着
            # 新点云继续正常向叶尖扩展。
            new_s_min = float(self.s_min)
            new_s_max = float(self.s_max)
        if new_s_max <= new_s_min + self.config.min_extension:
            return False, "黄色观察点重投影后的展向范围无效"

        span_mask = (
            (local[:, 0] >= new_s_min -
             self.config.finished_accumulation_span_margin) &
            (local[:, 0] <= new_s_max +
             self.config.finished_accumulation_span_margin))
        corrected_world = self.accumulated_points[span_mask]
        corrected_local = local[span_mask]
        if len(corrected_local) < self.config.initial_min_points:
            return False, "校正方向附近的累计叶片点不足"

        # 用更稳健的5/95分位重建物理横截面，并清理已经累计的远离叶片点。
        observed_c_low, observed_h_low = np.percentile(
            corrected_local[:, 1:3], 5.0, axis=0)
        observed_c_high, observed_h_high = np.percentile(
            corrected_local[:, 1:3], 95.0, axis=0)
        observed_c_low -= self.config.bbox_chord_padding
        observed_c_high += self.config.bbox_chord_padding
        observed_h_low -= self.config.bbox_normal_padding
        observed_h_high += self.config.bbox_normal_padding
        if progressive:
            # 分段校正只改变坐标表达，不能每隔几米再按5/95分位裁剪一次；
            # 否则多次更新会逐步吃掉真实叶片边缘点。输入累计云已经经过
            # 弯曲中心线门控，此处全部保留。
            keep = np.ones(len(corrected_local), dtype=bool)
        else:
            keep = (
                (corrected_local[:, 1] >=
                 observed_c_low - self.config.chord_continuity_margin) &
                (corrected_local[:, 1] <=
                 observed_c_high + self.config.chord_continuity_margin) &
                (corrected_local[:, 2] >=
                 observed_h_low - self.config.normal_continuity_margin) &
                (corrected_local[:, 2] <=
                 observed_h_high + self.config.normal_continuity_margin))
        if np.count_nonzero(keep) < self.config.initial_min_points:
            return False, "黄色方向校正后的叶片点门控为空"

        self.u_span = candidate
        self.u_chord = new_chord
        self.u_normal = new_normal
        self.s_min = float(new_s_min)
        self.s_max = float(new_s_max)
        self.c_min = float(preserved_c_bounds[0])
        self.c_max = float(preserved_c_bounds[1])
        self.h_min = float(preserved_h_bounds[0])
        self.h_max = float(preserved_h_bounds[1])
        self._ensure_min_cross_size_locked()
        self.accumulated_points = self._voxel_downsample(
            corrected_world[keep])
        # 飞行盒数值在新局部坐标下重新表达，但宽度和厚度严格保持。
        # RViz绿色盒与路径生成器收到的是同一组校正后边界。
        self.locked_inspection_cross_bounds = tuple(
            float(value) for value in preserved_flight_bounds)
        self.s_max_history.clear()
        self.s_max_history.append(self.s_max)
        self.yellow_direction_corrected = True
        self.yellow_direction_early_corrected = (
            self.yellow_direction_early_corrected or not final)
        self.yellow_direction_finalized = bool(final)
        self.yellow_direction_correction_deg = total_correction_deg
        parallel_cosine = float(np.clip(
            abs(np.dot(self.u_span, candidate)), -1.0, 1.0))
        self.yellow_direction_parallel_error_deg = math.degrees(
            math.acos(parallel_cosine))
        return True, (
            "Blade%d黄色%s对齐: step=%.2fdeg total=%.2fdeg, "
            "parallel_error=%.4fdeg, "
            "length=%.2fm, cross=%.2fx%.2fm, linearity=%.1f, points=%d" %
            (self.front_blade_id,
             ("最终" if final else
              ("分段#%d" % (
                  self.yellow_progressive_update_count + 1)
               if progressive else "早期")),
             step_correction_deg, total_correction_deg,
             self.yellow_direction_parallel_error_deg,
             self.s_max - self.s_min,
             self.locked_inspection_cross_bounds[1] -
             self.locked_inspection_cross_bounds[0],
             self.locked_inspection_cross_bounds[3] -
             self.locked_inspection_cross_bounds[2],
             linearity,
             len(self.accumulated_points)))

    def _freeze_service_callback(self, request):
        """黄色路线完成后由任务节点显式冻结或解冻最终包围盒。"""
        with self.lock:
            if request.data:
                if not self.initialized:
                    return SetBoolResponse(
                        success=False, message="包围盒尚未初始化")
                corrected, correction_detail = (
                    self._correct_from_yellow_observations_locked())
                if corrected:
                    rospy.logwarn(
                        "[BBOX] YELLOW DIRECTION CORRECTED: %s",
                        correction_detail)
                else:
                    rospy.loginfo(
                        "[BBOX] 黄色方向保持原值: %s",
                        correction_detail)
                self.bbox_frozen = True
                self.status = self.STATUS_FINISHED
                self.stable_candidate_since = None
                # 服务返回前立即发布校正后的结构化盒，确保红面转移段不会
                # 抢先缓存旧姿态路径。
                header = Header()
                header.stamp = rospy.Time.now()
                header.frame_id = self.bbox_frame
                self._publish_all_locked(header)
                rospy.loginfo("[BBOX] 包围盒已由任务节点冻结")
                return SetBoolResponse(
                    success=True,
                    message=("包围盒已冻结；" + correction_detail))
            self.bbox_frozen = False
            self.status = self.STATUS_BUILDING
            self.finished_announced = False
            self.stable_candidate_since = None
            self.last_extension_stamp = rospy.Time.now()
            rospy.logwarn("[BBOX] 包围盒已解冻，允许继续扩展")
            return SetBoolResponse(success=True, message="包围盒已解冻")

    # =========================== 局部坐标与状态管理 ==========================
    def _reset_inspection_locked(self):
        """切换Blade ID时清除本轮累计结果，保留最新上游输入。"""
        self.bbox_hub = None
        self.bri_root_s = None
        self.u_span = None
        self.u_chord = None
        self.u_normal = None
        self.initialized = False
        self.status = self.STATUS_BUILDING
        self.finished_announced = False
        self.bbox_frozen = False
        self.stable_candidate_since = None
        self.last_valid_cloud_stamp = rospy.Time(0)
        self.last_extension_stamp = rospy.Time(0)
        self.last_stability_length = None
        self.inspection_started = False
        self.initial_uav_s = None
        self.max_uav_s = None
        self.no_new_count = 0
        self.s_max_history.clear()
        self.s_min = self.s_max = None
        self.c_min = self.c_max = None
        self.h_min = self.h_max = None
        self.locked_inspection_cross_bounds = None
        self.accumulated_points = np.empty((0, 3), dtype=np.float64)
        self.initial_cloud_buffer.clear()
        self.initial_accumulation_start_time = None
        self.last_path_point_count = 0
        self.yellow_observation_points.clear()
        self.yellow_direction_corrected = False
        self.yellow_direction_early_corrected = False
        self.yellow_direction_finalized = False
        self.yellow_direction_reference_span = None
        self.yellow_direction_correction_deg = 0.0
        self.yellow_direction_parallel_error_deg = None
        self.yellow_progressive_update_count = 0
        self.yellow_progressive_last_point_count = 0
        self.yellow_progressive_last_length = 0.0
        self.tracker.reset(self.front_blade_id)

    def _sync_tracker_state_locked(self):
        """Mirror the core snapshot for unchanged visualization publishers."""
        geometry = self.tracker.geometry()
        self.initialized = geometry.valid
        self.status = geometry.status
        self.bbox_frozen = geometry.frozen
        if not geometry.valid:
            return
        self.bbox_hub = np.asarray(geometry.origin, dtype=np.float64)
        self.u_span = np.asarray(geometry.u_span, dtype=np.float64)
        self.u_chord = np.asarray(geometry.u_chord, dtype=np.float64)
        self.u_normal = np.asarray(geometry.u_normal, dtype=np.float64)
        self.bbox_frame = geometry.frame_id
        self.s_min, self.s_max = geometry.s_min, geometry.s_max
        self.c_min, self.c_max = geometry.blade_width_min, geometry.blade_width_max
        self.h_min, self.h_max = geometry.blade_thickness_min, geometry.blade_thickness_max
        self.accumulated_points = self.tracker.accumulated_cloud()
        self.locked_inspection_cross_bounds = (
            geometry.flight_width_min, geometry.flight_width_max,
            geometry.flight_thickness_min, geometry.flight_thickness_max)

    @staticmethod
    def _ordered_directions(raw_directions, normal, rest_angles, zero_axis):
        """按停机角把PoseArray映射为Blade1~3并重建严格120度展向。

        原始/blade_direction由叶片点云估计。当某片点云只覆盖一侧或
        外形不规则时，该方向会偏向点数多的一边；若直接作为u_span，
        整个观察盒就会随之倾斜。/rest_angle已由三叶片公共相位约束，
        因此在其可用时直接由角度和转子平面基重建展向。原始方向只用于
        编号匹配和输入有效性检查，不再决定观察盒的几何姿态。
        """
        axis0 = normalize(zero_axis - np.dot(zero_axis, normal) * normal)
        if axis0 is None:
            return None
        axis90 = normalize(np.cross(normal, axis0))
        if axis90 is None:
            return None

        directions = []
        angles = []
        for raw in raw_directions:
            planar = normalize(raw - np.dot(raw, normal) * normal)
            if planar is None:
                return None
            angle = math.degrees(math.atan2(np.dot(planar, axis90),
                                            np.dot(planar, axis0))) % 360.0
            directions.append(planar)
            angles.append(angle)

        if rest_angles is None:
            # /rest_angle未到达时沿用停机角节点的升序编号规则。
            order = np.argsort(angles)
            return [directions[int(index)] for index in order]
        else:
            best_cost = float("inf")
            order = None
            for permutation in itertools.permutations(range(BLADE_COUNT)):
                cost = sum(circular_error_deg(
                    angles[permutation[index]], rest_angles[index])
                           for index in range(BLADE_COUNT))
                if cost < best_cost:
                    best_cost = cost
                    order = permutation

            # 保留匹配过程以确认三个原始向量确实能对应当前Blade编号；
            # 观察盒展向则使用停机角节点发布的共同相位120度约束结果。
            if order is None:
                return None
            constrained = []
            for angle in rest_angles:
                radians = math.radians(float(angle))
                direction = normalize(
                    math.cos(radians) * axis0 +
                    math.sin(radians) * axis90)
                if direction is None:
                    return None
                constrained.append(direction)
            return constrained

    def _current_geometry_locked(self):
        """读取已有几何并构造(span,chord,normal)，不从点云重新估计。"""
        if self.initialized:
            return (self.bbox_hub.copy(), self.u_span.copy(),
                    self.u_chord.copy(), self.u_normal.copy(),
                    self.bbox_frame)
        if self.hub_center is None or self.rotor_normal is None:
            return None

        normal = self.rotor_normal.copy()
        if self.raw_blade_directions is not None:
            if (self.tower_reference is None or
                    self.tower_reference_frame !=
                    str(self.geometry_frame or "").lstrip("/")):
                rospy.logwarn_throttle(
                    2.0, "[BBOX] 等待与几何同坐标系的塔筒投影零度轴")
                return None
            zero_axis = self.tower_reference - self.hub_center
            ordered = self._ordered_directions(
                self.raw_blade_directions, normal, self.rest_angles,
                zero_axis)
            if ordered is None:
                return None
            selection_ready = self._select_front_blade_from_uav_locked(
                ordered, self.hub_center, normal)
            # 自动选择需要连续多帧确认。确认前不能用旧Blade ID初始化，
            # 否则包围盒坐标会在首帧锁定，后续将失去切换机会。
            if not selection_ready:
                return None
            span = ordered[self.front_blade_id - 1]
        elif self.static_blade_direction is not None:
            span = self.static_blade_direction.copy()
        else:
            return None

        span = normalize(span - np.dot(span, normal) * normal)
        if span is None:
            return None
        # 只有“按UAV朝向自动选叶”时，UAV径向才一定属于当前叶片，可用于
        # 消除展向正负。顺序巡检切换目标后，UAV仍位于上一片附近；此时
        # 若继续按UAV径向翻转，会把下一片的Hub->叶尖方向反过来，造成
        # 接近段先往回走。固定Blade ID模式信任停机角排序的有向向量，
        # 后续仍由实体叶根窗口作点云几何复核。
        if self.config.auto_select_front_blade:
            radial = self._uav_radial_direction_locked(
                self.hub_center, normal)
            if radial is not None:
                sign = 1 if np.dot(span, radial) >= 0.0 else -1
                if sign < 0:
                    span = -span
                if self.last_uav_span_sign != (self.front_blade_id, sign):
                    rospy.loginfo(
                        "[BBOX] Blade%d展向符号由UAV朝向确定: sign=%+d",
                        self.front_blade_id, sign)
                    self.last_uav_span_sign = (self.front_blade_id, sign)
        chord = normalize(np.cross(normal, span))
        if chord is None:
            return None
        self._select_bri_root_seed_locked(self.hub_center, span, normal)
        return (self.hub_center.copy(), span, chord, normal,
                self.geometry_frame or self.config.static_frame_id)

    def _select_bri_root_seed_locked(self, hub, span, normal):
        """Match the current Blade ID to its BRI point and use it as root seed."""
        self.bri_root_s = None
        if self.bri_points is None:
            return
        best = None
        for point in self.bri_points:
            radial = point - hub
            planar = normalize(radial - np.dot(radial, normal) * normal)
            if planar is None:
                continue
            angle = math.acos(float(np.clip(np.dot(planar, span), -1.0, 1.0)))
            if best is None or angle < best[0]:
                best = (angle, point)
        if best is None or math.degrees(best[0]) > 45.0:
            rospy.logwarn_throttle(
                2.0, "[BBOX] BRI点无法匹配Blade%d", self.front_blade_id)
            return
        seed_s = float(np.dot(best[1] - hub, span))
        if seed_s > self.config.root_s_min:
            self.bri_root_s = seed_s

    def _uav_radial_direction_locked(self, hub, normal):
        """返回Hub指向UAV在转子平面内的单位径向。"""
        if self.uav_position is None:
            return None
        hub_to_uav = self.uav_position - hub
        radial = hub_to_uav - np.dot(hub_to_uav, normal) * normal
        if (float(np.linalg.norm(radial)) <
                self.config.auto_select_min_radial_distance):
            rospy.logwarn_throttle(
                2.0, "[BBOX] UAV距Hub的平面径向距离过小，"
                "暂不按朝向选择叶片")
            return None
        return normalize(radial)

    def _select_front_blade_from_uav_locked(self, ordered, hub, normal):
        """按UAV径向选择Blade ID；稳定确认后返回True。"""
        if not self.config.auto_select_front_blade:
            return True
        radial = self._uav_radial_direction_locked(hub, normal)
        if radial is None:
            return False

        angles = []
        for direction in ordered:
            # fermat_hub_optimizer发布的是Hub指向各叶片BRI中心的有向向量。
            # 因此必须使用有向夹角；使用abs会把叶片背向误判为同一叶片。
            cosine = float(np.dot(direction, radial))
            angle = math.degrees(math.acos(float(np.clip(
                cosine, -1.0, 1.0))))
            angles.append(angle)
        best_index = int(np.argmin(angles))
        best_id = best_index + 1
        best_angle = float(angles[best_index])
        if best_angle > self.config.auto_select_max_angle_deg:
            rospy.logwarn_throttle(
                2.0, "[BBOX] UAV朝向无法可靠匹配叶片: "
                "Blade1=%.1f°, Blade2=%.1f°, Blade3=%.1f°",
                angles[0], angles[1], angles[2])
            self.auto_candidate_id = None
            self.auto_candidate_count = 0
            return False

        if self.auto_candidate_id == best_id:
            self.auto_candidate_count += 1
        else:
            self.auto_candidate_id = best_id
            self.auto_candidate_count = 1

        self.selection_angle_deg = best_angle
        if self.auto_candidate_count < self.config.auto_select_stable_frames:
            rospy.loginfo_throttle(
                1.0, "[BBOX] UAV朝向候选Blade%d: %.1f° (%d/%d)",
                best_id, best_angle, self.auto_candidate_count,
                self.config.auto_select_stable_frames)
            return False

        if best_id == self.front_blade_id:
            if self.selection_source != "uav_orientation":
                rospy.loginfo(
                    "[BBOX] 根据UAV与叶片朝向确认当前为Blade%d，"
                    "匹配角=%.1f°", best_id, best_angle)
            self.selection_source = "uav_orientation"
            self.auto_candidate_count = self.config.auto_select_stable_frames
            self.selected_blade_pub.publish(Int32(data=self.front_blade_id))
            return True

        previous_id = self.front_blade_id
        self.front_blade_id = best_id
        self.selection_source = "uav_orientation"
        self.last_uav_span_sign = None
        self._reset_inspection_locked()
        self.selected_blade_pub.publish(Int32(data=self.front_blade_id))
        rospy.logwarn(
            "[BBOX] 根据UAV与叶片朝向切换Blade%d -> Blade%d，匹配角=%.1f°",
            previous_id, self.front_blade_id, best_angle)
        return True

    @staticmethod
    def _project_points(points, hub, span, chord, normal):
        """世界坐标点投影为叶片局部(s,c,h)。"""
        relative = points - hub
        return np.column_stack((np.dot(relative, span),
                                np.dot(relative, chord),
                                np.dot(relative, normal)))

    @staticmethod
    def _local_to_world(local_points, hub, span, chord, normal):
        """叶片局部(s,c,h)批量转换回世界坐标。"""
        local_points = np.asarray(local_points, dtype=np.float64)
        return (hub[None, :] + local_points[:, 0:1] * span[None, :] +
                local_points[:, 1:2] * chord[None, :] +
                local_points[:, 2:3] * normal[None, :])

    # ============================== 包围盒算法 ==============================
    def _adaptive_root_start_locked(self, local_points, transverse,
                                    reference_mask, anchor_start):
        """从UAV锚点向Hub扫描截面，返回最后一个叶片截面的起点。

        reference_mask来自UAV前方的确定叶片点。扫描过程中允许叶根自然
        变宽，但截面宽度/厚度或中心偏移超过比例阈值时认为已经进入Hub。
        空点区只允许小于点云连续性阈值的间断。
        """
        config = self.config
        reference = local_points[reference_mask]
        if (not config.root_adaptive_backtrack or
                len(reference) < config.initial_min_points):
            return float(np.min(reference[:, 0])), None

        low = config.bound_low_percentile
        high = config.bound_high_percentile
        c_low, h_low = np.percentile(reference[:, 1:3], low, axis=0)
        c_high, h_high = np.percentile(reference[:, 1:3], high, axis=0)
        c_center = float(np.median(reference[:, 1]))
        h_center = float(np.median(reference[:, 2]))
        blade_width = max(
            float(c_high - c_low), config.min_bbox_cross_size)
        blade_height = max(
            float(h_high - h_low), config.min_bbox_cross_size)

        bin_width = float(np.clip(
            blade_width * config.root_profile_bin_width_ratio,
            config.root_profile_min_bin,
            config.root_profile_max_bin))
        width_limit = max(
            blade_width * config.root_profile_max_cross_growth,
            blade_width + 2.0 * config.chord_continuity_margin)
        height_limit = max(
            blade_height * config.root_profile_max_cross_growth,
            blade_height + 2.0 * config.normal_continuity_margin)
        c_shift_limit = max(
            blade_width * config.root_profile_max_center_shift_ratio,
            config.chord_continuity_margin)
        h_shift_limit = max(
            blade_height * config.root_profile_max_center_shift_ratio,
            config.normal_continuity_margin)

        root_start = float(np.min(reference[:, 0]))
        current_high = float(anchor_start)
        empty_gap = 0.0
        stop_reason = "reached_s_min"
        while current_high > config.root_s_min + VECTOR_EPSILON:
            current_low = max(config.root_s_min,
                              current_high - bin_width)
            bin_mask = (transverse &
                        (local_points[:, 0] >= current_low) &
                        (local_points[:, 0] < current_high))
            section = local_points[bin_mask]
            if len(section) < config.root_profile_min_points:
                empty_gap += current_high - current_low
                if empty_gap > config.max_continuity_gap:
                    stop_reason = "point_gap"
                    break
                current_high = current_low
                continue

            # 小截面使用极值，点数充足时使用稳健分位，抑制单个飞点。
            if len(section) <= 10:
                section_c_low = float(np.min(section[:, 1]))
                section_c_high = float(np.max(section[:, 1]))
                section_h_low = float(np.min(section[:, 2]))
                section_h_high = float(np.max(section[:, 2]))
            else:
                section_c_low, section_h_low = np.percentile(
                    section[:, 1:3], low, axis=0)
                section_c_high, section_h_high = np.percentile(
                    section[:, 1:3], high, axis=0)
            section_width = float(section_c_high - section_c_low)
            section_height = float(section_h_high - section_h_low)
            section_c_center = float(np.median(section[:, 1]))
            section_h_center = float(np.median(section[:, 2]))

            hub_like = (
                section_width > width_limit or
                section_height > height_limit or
                abs(section_c_center - c_center) > c_shift_limit or
                abs(section_h_center - h_center) > h_shift_limit)
            if hub_like:
                stop_reason = "cross_section_expanded"
                break

            root_start = min(root_start, float(np.min(section[:, 0])))
            empty_gap = 0.0
            current_high = current_low

        diagnostics = {
            "blade_width": blade_width,
            "blade_height": blade_height,
            "bin_width": bin_width,
            "stop_reason": stop_reason,
        }
        return root_start, diagnostics

    def _find_root_window_locked(self, local_points, announce=True,
                                 uav_s=None):
        """返回首个有效1m叶根窗口及其局部点掩码。"""
        config = self.config
        transverse = (
            (np.abs(local_points[:, 1]) <=
             config.initial_chord_half_width) &
            (np.abs(local_points[:, 2]) <=
             config.initial_normal_half_thickness))
        window_length = config.root_s_max - config.root_s_min

        # 节点在无人机位于叶根时启动。用UAV展向位置替代Hub附近0m作为
        # 首个搜索窗口起点。若已有轮毂圆半径，则圆周外缘优先级最高。
        anchor_start = config.root_s_min
        anchor_source = "configured"
        if self.bri_root_s is not None and np.isfinite(self.bri_root_s):
            # BRI is a per-blade seed near the physical root.  Start there,
            # then let the cross-section profile walk back toward the hub.
            anchor_start = max(config.root_s_min, float(self.bri_root_s))
            anchor_source = "bri"
        elif (config.use_hub_circle_root and
                self.hub_circle_radius is not None):
            anchor_start = max(
                config.root_s_min,
                self.hub_circle_radius * config.hub_circle_root_scale +
                config.hub_circle_root_margin)
            anchor_source = "hub_circle"
        elif (config.root_use_uav_anchor and uav_s is not None and
                np.isfinite(uav_s)):
            anchor_start = max(
                config.root_s_min, abs(float(uav_s)))
            anchor_source = "uav"
        anchor_start = min(anchor_start, config.max_blade_span)
        self.root_anchor_source = anchor_source

        # UAV位置同时扩展搜索上限，只向前增加有限余量，不扫描整片叶尖。
        effective_search_max = config.root_search_max
        if uav_s is not None and np.isfinite(uav_s):
            effective_search_max = max(
                effective_search_max,
                abs(float(uav_s)) + config.root_search_uav_margin)
        effective_search_max = min(
            config.max_blade_span, effective_search_max)
        effective_search_max = max(
            effective_search_max,
            min(config.max_blade_span, anchor_start + window_length))

        def valid_window(start):
            """检查并细化一个窗口，返回(mask,start,end)或None。"""
            end = start + window_length
            mask = (transverse &
                    (local_points[:, 0] >= start) &
                    (local_points[:, 0] <= end))
            count = int(np.count_nonzero(mask))
            if count < config.initial_min_points:
                return None

            window_s = local_points[mask, 0]
            # 稀疏叶根只有少量点时，分位数会排除第一个点并使数量不足；
            # 此时直接使用最小观测值。点数充足时继续使用稳健低分位。
            if count <= max(10, 2 * config.initial_min_points):
                refined_start = float(np.min(window_s))
            else:
                refined_start = float(np.percentile(
                    window_s, config.bound_low_percentile))
            refined_end = refined_start + window_length
            refined_mask = (
                transverse &
                (local_points[:, 0] >= refined_start) &
                (local_points[:, 0] <= refined_end))
            if (np.count_nonzero(refined_mask) >=
                    config.initial_min_points):
                return refined_mask, refined_start, refined_end
            return mask, float(start), float(end)

        def apply_adaptive_backtrack(found):
            """用叶片截面轮廓向内扩展找到的叶根窗口。"""
            if anchor_source not in ("uav", "bri"):
                return found
            root_start, diagnostics = self._adaptive_root_start_locked(
                local_points, transverse, found[0], anchor_start)
            if root_start >= found[1] - VECTOR_EPSILON:
                return found
            root_end = root_start + window_length
            expanded_mask = (
                transverse &
                (local_points[:, 0] >= root_start) &
                (local_points[:, 0] <= root_end))
            if (np.count_nonzero(expanded_mask) <
                    config.initial_min_points):
                return found
            if announce and diagnostics is not None:
                rospy.loginfo(
                    "[BBOX] 截面轮廓自适应叶根: [%.2f, %.2f]m, "
                    "blade_width=%.2fm, bin=%.2fm, stop=%s",
                    root_start, root_end,
                    diagnostics["blade_width"],
                    diagnostics["bin_width"],
                    diagnostics["stop_reason"])
            return expanded_mask, root_start, root_end

        def apply_physical_root_boundary(found):
            """轮毂圆已知时强制盒子从圆周外缘开始。"""
            if anchor_source != "hub_circle":
                return apply_adaptive_backtrack(found)
            root_end = min(config.max_blade_span,
                           anchor_start + window_length)
            root_mask = (
                transverse &
                (local_points[:, 0] >= anchor_start) &
                (local_points[:, 0] <= root_end))
            # 圆周边缘局部点少时仍使用已找到的叶片点估计横截面，但s边界
            # 保持真实圆半径，不再向UAV位置或首个稠密点漂移。
            if np.count_nonzero(root_mask) < config.initial_min_points:
                root_mask = found[0]
            if announce:
                rospy.loginfo(
                    "[BBOX] 使用轮毂圆确定叶根: radius=%.3fm, "
                    "scale=%.3f, margin=%.3fm, window=[%.3f, %.3f]m",
                    self.hub_circle_radius,
                    config.hub_circle_root_scale,
                    config.hub_circle_root_margin,
                    anchor_start, root_end)
            return root_mask, anchor_start, root_end

        anchored = valid_window(anchor_start)
        anchor_count = int(np.count_nonzero(
            transverse & (local_points[:, 0] >= anchor_start) &
            (local_points[:, 0] <= anchor_start + window_length)))
        if anchored is not None:
            if announce:
                rospy.loginfo(
                    "[BBOX] 叶根锚定成功: source=%s, uav_s=%s, "
                    "window=[%.2f, %.2f]m",
                    anchor_source,
                    ("--" if uav_s is None else "%.2fm" % float(uav_s)),
                    anchored[1], anchored[2])
            return apply_physical_root_boundary(anchored)

        if config.auto_root_search:
            start = anchor_start + config.root_search_step
            latest_start = effective_search_max - window_length
            while start <= latest_start + 1.0e-9:
                found = valid_window(start)
                if found is not None:
                    if announce:
                        rospy.loginfo(
                            "[BBOX] 从%s锚点向前找到叶根窗口="
                            "[%.2f, %.2f]m", anchor_source,
                            found[1], found[2])
                    return apply_physical_root_boundary(found)
                start += config.root_search_step

        # A BRI seed can be temporarily occluded when switching to a blade on
        # the far side of the hub.  The current accumulated cloud may still
        # contain a valid collinear root section between the configured root
        # boundary and that seed.  Search that bounded interval before giving
        # up; all original transverse and point-count gates remain active.
        if anchor_source == "bri" and config.auto_root_search:
            start = config.root_s_min
            latest_start = min(anchor_start, effective_search_max) - window_length
            while start <= latest_start + 1.0e-9:
                found = valid_window(start)
                if found is not None:
                    if announce:
                        rospy.logwarn(
                            "[BBOX] BRI窗口不可见，使用同轴内侧叶根窗口="
                            "[%.2f, %.2f]m (bri=%.2fm)",
                            found[1], found[2], anchor_start)
                    return apply_adaptive_backtrack(found)
                start += config.root_search_step

        positive = (transverse &
                    (local_points[:, 0] >= anchor_start) &
                    (local_points[:, 0] <= effective_search_max))
        negative = (transverse &
                    (local_points[:, 0] <= -anchor_start) &
                    (local_points[:, 0] >= -effective_search_max))
        transverse_s = local_points[transverse, 0]
        if len(transverse_s) > 0:
            observed_range = "[%.2f, %.2f]m" % (
                float(np.min(transverse_s)), float(np.max(transverse_s)))
        else:
            observed_range = "none"
        if announce:
            rospy.logwarn_throttle(
                2.0,
                "[BBOX] 叶根窗口无足够点: anchor=%s@%.2fm, "
                "anchor_points=%d/%d, "
                "positive_search=%d, negative_search=%d, observed_s=%s, "
                "uav_s=%s, search_limit=%.2fm",
                anchor_source, anchor_start,
                anchor_count, config.initial_min_points,
                int(np.count_nonzero(positive)),
                int(np.count_nonzero(negative)), observed_range,
                ("--" if uav_s is None else "%.2fm" % float(uav_s)),
                effective_search_max)
        return None, None, None

    def _orient_initial_span_locked(self, local_points, span, chord,
                                    uav_s=None):
        """用叶根点只消除展向符号二义性，返回一致的局部坐标和轴。"""
        if not self.config.auto_orient_span_from_cloud:
            return local_points, span, chord

        positive_window, _, _ = self._find_root_window_locked(
            local_points, announce=False, uav_s=uav_s)
        if positive_window is not None:
            return local_points, span, chord

        # span翻转后，由normal×span定义的chord也必须同时翻转；h不变。
        flipped_local = local_points.copy()
        flipped_local[:, 0] *= -1.0
        flipped_local[:, 1] *= -1.0
        negative_window, root_start, root_end = self._find_root_window_locked(
            flipped_local, announce=False, uav_s=uav_s)
        if negative_window is None:
            return local_points, span, chord

        rospy.logwarn(
            "[BBOX] 检测到blade_direction为叶尖->叶根，已翻转局部展向；"
            "实体叶根窗口=[%.2f, %.2f]m", root_start, root_end)
        return flipped_local, -span, -chord

    def _initialize_bbox_locked(self, points, local_points, uav_s, frame_id):
        """使用首个有效1m实体叶根窗口初始化包围盒和锁定坐标系。"""
        config = self.config
        root_mask, root_start, root_end = self._find_root_window_locked(
            local_points, uav_s=uav_s)
        if root_mask is None:
            return False
        root_local = local_points[root_mask]
        root_world = points[root_mask]
        if len(root_local) < config.initial_min_points:
            rospy.logwarn_throttle(
                2.0, "[BBOX] 叶根点云不足: %d/%d，保持等待",
                len(root_local), config.initial_min_points)
            return False

        low = config.bound_low_percentile
        high = config.bound_high_percentile
        c_low, h_low = np.percentile(root_local[:, 1:3], low, axis=0)
        c_high, h_high = np.percentile(root_local[:, 1:3], high, axis=0)
        s_high = float(np.percentile(root_local[:, 0], high))

        self.s_min = root_start
        # 正常从叶根启动时，观测点就在物理叶根窗口内。若节点在巡检中途
        # 重启，轮毂圆仍给出真实s_min，但搜索到的首个可见截面可能已经在
        # 叶片中段；此时允许s_max恢复到该真实观测截面，避免初始化后累计
        # 点数为0。中间未观测区域不会生成虚假点云。
        recovered_mid_span = (
            float(np.min(root_local[:, 0])) > root_end + VECTOR_EPSILON)
        s_upper = config.max_blade_span if recovered_mid_span else root_end
        self.s_max = float(np.clip(
            s_high, self.s_min + 0.05, s_upper))
        if recovered_mid_span:
            rospy.logwarn(
                "[BBOX] 节点在叶片中段恢复: 物理叶根=%.2fm, "
                "首个可见截面=[%.2f, %.2f]m, 当前s_max=%.2fm",
                self.s_min, float(np.min(root_local[:, 0])),
                float(np.max(root_local[:, 0])), self.s_max)
        self.c_min = float(c_low - config.bbox_chord_padding)
        self.c_max = float(c_high + config.bbox_chord_padding)
        self.h_min = float(h_low - config.bbox_normal_padding)
        self.h_max = float(h_high + config.bbox_normal_padding)
        self._ensure_min_cross_size_locked()

        self.bbox_frame = frame_id or self.config.static_frame_id
        self.initialized = True
        self.status = self.STATUS_BUILDING
        now = rospy.Time.now()
        self.last_valid_cloud_stamp = now
        self.last_extension_stamp = now
        self.last_stability_length = self.s_max - self.s_min
        self.stable_candidate_since = None
        self.initial_uav_s = float(uav_s)
        self.max_uav_s = float(uav_s)
        self.s_max_history.clear()
        self.s_max_history.append(self.s_max)

        # 初始只累计稳健横截面范围内的叶根点，排除Hub和背景飞点。
        accepted = (
            (root_local[:, 0] <= self.s_max) &
            (root_local[:, 1] >= self.c_min) &
            (root_local[:, 1] <= self.c_max) &
            (root_local[:, 2] >= self.h_min) &
            (root_local[:, 2] <= self.h_max))
        self.accumulated_points = root_world[accepted]
        rospy.loginfo(
            "[BBOX] Blade%d叶根包围盒初始化: points=%d "
            "root_offset=%.2fm s=[%.2f, %.2f]m",
            self.front_blade_id, len(self.accumulated_points),
            root_start, self.s_min, self.s_max)
        return True

    def _ensure_min_cross_size_locked(self):
        """避免极薄包围盒在RViz中退化为重合线。"""
        minimum = self.config.min_bbox_cross_size
        if self.c_max - self.c_min < minimum:
            center = 0.5 * (self.c_min + self.c_max)
            self.c_min = center - 0.5 * minimum
            self.c_max = center + 0.5 * minimum
        if self.h_max - self.h_min < minimum:
            center = 0.5 * (self.h_min + self.h_max)
            self.h_min = center - 0.5 * minimum
            self.h_max = center + 0.5 * minimum

    def _continuous_frontier(self, s_values):
        """从当前s_max向前寻找没有大间断的最远点。"""
        forward = np.sort(np.asarray(
            s_values[s_values > self.s_max + self.config.min_extension],
            dtype=np.float64))
        if len(forward) < self.config.min_new_points:
            return None

        previous = self.s_max
        connected = []
        for value in forward:
            if value - previous <= self.config.max_continuity_gap:
                connected.append(value)
                previous = max(previous, value)
            else:
                break
        if len(connected) < self.config.min_new_points:
            return None

        # 95%位置避免单个恰好落在连续阈值内的最远飞点推动盒子。
        return float(np.percentile(connected, 95.0))

    def _update_s_max_locked(self, target_s_max):
        """对目标前沿做滑动平均、单调约束和单帧最大增长限制。"""
        if target_s_max is None:
            return False
        target = float(np.clip(target_s_max, self.s_max,
                               self.config.max_blade_span))
        self.s_max_history.append(target)
        smoothed = max(self.s_max, float(np.mean(self.s_max_history)))
        proposed = min(smoothed, self.s_max + self.config.max_span_growth)
        if proposed <= self.s_max + self.config.min_extension:
            return False
        self.s_max = proposed
        return True

    def _limit_lower_growth(self, current, observed):
        """下边界只能向外增长，且每帧增长不超过横向突变阈值。"""
        if observed >= current:
            return current
        return max(observed, current - self.config.max_lateral_growth)

    def _limit_upper_growth(self, current, observed):
        """上边界只能向外增长，且每帧增长不超过横向突变阈值。"""
        if observed <= current:
            return current
        return min(observed, current + self.config.max_lateral_growth)

    def _update_cross_bounds_locked(self, world_points):
        """利用累计叶片点稳健扩展宽度和厚度，不允许包围盒突然收缩。"""
        if self.locked_inspection_cross_bounds is not None:
            # 橙色接近段开始后，真实叶片横截面和10倍飞行横截面必须
            # 作为一个整体锁定。若只锁飞行边界却继续扩展c/h物理边界，
            # 四个面的“外边界-内边界”距离会逐渐变得不相等。
            # 展向s_max仍由独立逻辑继续滚动增长，不受这里影响。
            return
        if len(world_points) < 3:
            return
        local = self._project_points(
            world_points, self.bbox_hub, self.u_span,
            self.u_chord, self.u_normal)
        active = ((local[:, 0] >= self.s_min) &
                  (local[:, 0] <= self.s_max))
        local = local[active]
        if len(local) < 3:
            return

        low = self.config.bound_low_percentile
        high = self.config.bound_high_percentile
        c_low, h_low = np.percentile(local[:, 1:3], low, axis=0)
        c_high, h_high = np.percentile(local[:, 1:3], high, axis=0)
        c_low -= self.config.bbox_chord_padding
        c_high += self.config.bbox_chord_padding
        h_low -= self.config.bbox_normal_padding
        h_high += self.config.bbox_normal_padding

        self.c_min = self._limit_lower_growth(self.c_min, float(c_low))
        self.c_max = self._limit_upper_growth(self.c_max, float(c_high))
        self.h_min = self._limit_lower_growth(self.h_min, float(h_low))
        self.h_max = self._limit_upper_growth(self.h_max, float(h_high))
        self._ensure_min_cross_size_locked()

    def _voxel_downsample(self, points):
        """确定性体素去重，控制累计点云内存并保留空间覆盖。"""
        if len(points) <= 1:
            return points
        voxel = self.config.accumulated_voxel_size
        if voxel > 0.0:
            keys = np.floor(points / voxel).astype(np.int64)
            _, indices = np.unique(keys, axis=0, return_index=True)
            points = points[np.sort(indices)]
        if len(points) > self.config.max_accumulated_points:
            indices = np.linspace(
                0, len(points) - 1,
                self.config.max_accumulated_points, dtype=np.int64)
            points = points[indices]
        return points

    def _accumulate_initial_cloud_locked(self, points, stamp_seconds):
        """累计最近约2秒已配准点云，返回(累计点, 是否达到时长)。"""
        duration = self.config.initial_accumulation_duration
        if duration <= 0.0:
            return self._voxel_downsample(points), True

        stamp_seconds = float(stamp_seconds)
        if not np.isfinite(stamp_seconds):
            stamp_seconds = float(rospy.get_time())

        # rosbag循环或仿真复位会使时间倒退，此时旧坐标数据不可继续混用。
        if (self.initial_accumulation_start_time is None or
                stamp_seconds < self.initial_accumulation_start_time):
            self.initial_cloud_buffer.clear()
            self.initial_accumulation_start_time = stamp_seconds

        frame_points = self._voxel_downsample(points.copy())
        self.initial_cloud_buffer.append((stamp_seconds, frame_points))

        # 达到等待时长后保留最近窗口。至少留两帧，避免低频点云因清理
        # 后退化成“等待2秒但实际只使用一帧”。
        oldest_allowed = stamp_seconds - duration
        while (len(self.initial_cloud_buffer) > 2 and
               self.initial_cloud_buffer[0][0] < oldest_allowed):
            self.initial_cloud_buffer.popleft()

        combined = np.vstack(
            [entry[1] for entry in self.initial_cloud_buffer])
        combined = self._voxel_downsample(combined)
        elapsed = max(
            0.0, stamp_seconds - self.initial_accumulation_start_time)
        ready = elapsed >= duration and len(self.initial_cloud_buffer) >= 2
        if not ready:
            rospy.loginfo_throttle(
                0.5, "[BBOX] 正在累计初始化点云: %.1f/%.1fs, "
                "frames=%d, points=%d",
                elapsed, duration, len(self.initial_cloud_buffer),
                len(combined))
        return combined, ready

    def _append_accumulated_locked(self, points):
        if len(points) == 0:
            return
        combined = (points.copy() if len(self.accumulated_points) == 0
                    else np.vstack((self.accumulated_points, points)))
        self.accumulated_points = self._voxel_downsample(combined)

    def _multiview_accumulation_bounds_locked(self):
        """返回多视角累计专用的(c/h)接收范围。

        初始化时的c/h范围通常只代表当前相机看到的一侧表面。换到另一
        个方向后，如果继续使用这个薄范围，新表面会全部被过滤。这里以
        已识别的叶片弦向宽度为尺度扩展横截面，但仍保留s展向门控；因此
        轮毂和塔筒等不在当前叶片展向走廊内的点不会进入累计云。
        """
        blade_width = max(float(self.c_max - self.c_min),
                          self.config.min_bbox_cross_size)
        blade_height = max(float(self.h_max - self.h_min),
                           self.config.min_bbox_cross_size)
        # 单一视角可能只看到弦向或法向的一部分，取两个已检测尺寸中的
        # 较大者作为统一尺度，换到相反面时不会因当前投影过窄而漏点。
        cross_scale = max(blade_width, blade_height)
        c_center = 0.5 * (self.c_min + self.c_max)
        h_center = 0.5 * (self.h_min + self.h_max)
        c_half = max(
            0.5 * float(self.c_max - self.c_min) +
            self.config.chord_continuity_margin,
            self.config.multiview_chord_width_multiplier * cross_scale)
        h_half = max(
            0.5 * float(self.h_max - self.h_min) +
            self.config.normal_continuity_margin,
            self.config.multiview_normal_width_multiplier * cross_scale)
        return (c_center - c_half, c_center + c_half,
                h_center - h_half, h_center + h_half)

    def _cross_center_predictions_locked(
            self, query_s, default_c, default_h):
        """根据累计叶片点预测各展向位置的横截面中心。

        固定(span, chord, normal)坐标只能描述直叶片。实际叶片存在弯曲、
        后掠和识别轴的小角度误差，几十米后会在c/h方向累积数米偏差。
        这里将已经确认的累计点按s分箱，以每箱c/h中位数构成中心线；
        已覆盖区间使用线性插值，叶尖前方只使用受斜率限制的短距离外推。
        """
        query_s = np.asarray(query_s, dtype=np.float64)
        default_c_values = np.full(query_s.shape, float(default_c))
        default_h_values = np.full(query_s.shape, float(default_h))
        if (len(self.accumulated_points) <
                2 * self.config.centerline_min_bin_points or
                self.bbox_hub is None or self.u_span is None):
            return default_c_values, default_h_values

        accumulated_local = self._project_points(
            self.accumulated_points, self.bbox_hub, self.u_span,
            self.u_chord, self.u_normal)
        finite = np.all(np.isfinite(accumulated_local), axis=1)
        accumulated_local = accumulated_local[finite]
        if len(accumulated_local) < self.config.centerline_min_bin_points:
            return default_c_values, default_h_values

        width = self.config.centerline_bin_width
        bin_ids = np.floor(
            (accumulated_local[:, 0] - float(self.s_min)) /
            width).astype(np.int64)
        centers = []
        for bin_id in np.unique(bin_ids):
            section = accumulated_local[bin_ids == bin_id]
            if len(section) < self.config.centerline_min_bin_points:
                continue
            # 使用中位数而不是质心，抑制单侧高密度和少量残余背景。
            center = np.median(section, axis=0)
            centers.append(center)
        if len(centers) < 2:
            return default_c_values, default_h_values

        centers = np.asarray(centers, dtype=np.float64)
        order = np.argsort(centers[:, 0])
        centers = centers[order]
        center_s = centers[:, 0]
        center_c = centers[:, 1]
        center_h = centers[:, 2]
        predicted_c = np.interp(
            query_s, center_s, center_c,
            left=center_c[0], right=center_c[-1])
        predicted_h = np.interp(
            query_s, center_s, center_h,
            left=center_h[0], right=center_h[-1])

        # 对最后若干个有效箱做稳健线性外推。斜率逐轴限幅，避免某个
        # 错误箱让中心线突然指向塔筒或相邻叶片。
        fit_count = min(
            len(centers), self.config.centerline_extrapolation_bins)
        fit_s = center_s[-fit_count:]
        if float(np.ptp(fit_s)) > 1.0e-6:
            slope_c, _ = np.polyfit(
                fit_s - center_s[-1], center_c[-fit_count:], 1)
            slope_h, _ = np.polyfit(
                fit_s - center_s[-1], center_h[-fit_count:], 1)
            max_slope = self.config.centerline_max_cross_slope
            slope_c = float(np.clip(slope_c, -max_slope, max_slope))
            slope_h = float(np.clip(slope_h, -max_slope, max_slope))
            forward = query_s > center_s[-1]
            delta_s = query_s[forward] - center_s[-1]
            predicted_c[forward] = center_c[-1] + slope_c * delta_s
            predicted_h[forward] = center_h[-1] + slope_h * delta_s
        return predicted_c, predicted_h

    def _adaptive_cross_gate(self, local_points, cross_bounds):
        """返回随展向缓慢放宽的横截面椭圆门控结果。

        叶片翼型截面更接近椭圆/水滴形，而塔筒残点常落在放大接收矩形
        的角部。叶根处保持紧凑基础门限；沿展向只按固定斜率逐渐增加
        半径，并设置最大附加值。这样弯曲叶尖可以连续进入，但远处结构
        不能在一帧内被一个全局宽门限直接串入。
        """
        c_min, c_max, h_min, h_max = cross_bounds
        default_c = 0.5 * float(c_min + c_max)
        default_h = 0.5 * float(h_min + h_max)
        c_center, h_center = self._cross_center_predictions_locked(
            local_points[:, 0], default_c, default_h)
        base_c_half = max(0.5 * float(c_max - c_min), 1.0e-6)
        base_h_half = max(0.5 * float(h_max - h_min), 1.0e-6)
        span_distance = np.maximum(
            0.0, local_points[:, 0] - float(self.s_min))
        extra = np.minimum(
            self.config.max_cross_gate_span_expansion,
            self.config.cross_gate_span_expansion_ratio * span_distance)
        dc = (local_points[:, 1] - c_center) / (
            base_c_half + extra)
        dh = (local_points[:, 2] - h_center) / (
            base_h_half + extra)
        return dc * dc + dh * dh <= 1.0

    def _accumulate_visible_blade_locked(self, points, local_points,
                                         span_margin=0.0):
        """合并当前已建立包围盒范围内、来自不同观察面的叶片点云。

        只接收已锁定展向范围和真实叶片横截面附近的点。是否扩大横截面
        边界由调用方决定；本函数本身不会改变任何包围盒尺寸。
        """
        config = self.config
        span_margin = max(0.0, float(span_margin))
        cross_bounds = self._multiview_accumulation_bounds_locked()
        c_gate_min, c_gate_max, h_gate_min, h_gate_max = cross_bounds
        cross_gate = self._adaptive_cross_gate(
            local_points, cross_bounds)
        accepted = (
            (local_points[:, 0] >= self.s_min - span_margin) &
            (local_points[:, 0] <= self.s_max + span_margin) &
            cross_gate)
        accepted_world = points[accepted]
        before_count = len(self.accumulated_points)
        self._append_accumulated_locked(accepted_world)
        self.last_accumulation_accepted = len(accepted_world)
        self.last_accumulation_added = len(self.accumulated_points) - before_count
        self.last_accumulation_bounds = (
            c_gate_min, c_gate_max, h_gate_min, h_gate_max)
        return len(accepted_world), len(self.accumulated_points) - before_count

    def _update_finish_state_locked(self, extended, usable_point_count, uav_s):
        """按时间、长度和UAV位置联合判断叶尖与最终包围盒稳定。

        只有同时满足“正展向无新增超时、长度变化足够小、UAV到达当前
        黄色末端”，并连续保持stable_duration后才宣告稳定。
        """
        now = rospy.Time.now()
        self.max_uav_s = max(self.max_uav_s, float(uav_s))
        if (not self.inspection_started and
                self.max_uav_s - self.initial_uav_s >=
                self.config.uav_start_distance):
            self.inspection_started = True

        if extended:
            self.no_new_count = 0
            self.last_extension_stamp = now
            self.last_stability_length = self.s_max - self.s_min
            self.stable_candidate_since = None
            return
        eligible = (
            self.inspection_started and
            usable_point_count >= self.config.min_frame_blade_points and
            uav_s >= self.s_max - self.config.finish_uav_lag)
        if eligible:
            self.no_new_count += 1
        else:
            self.no_new_count = 0

        current_length = self.s_max - self.s_min
        reference_length = (
            current_length if self.last_stability_length is None
            else self.last_stability_length)
        length_stable = (
            abs(current_length - reference_length) <=
            self.config.bbox_length_epsilon)
        no_extension_age = (
            float("inf") if self.last_extension_stamp == rospy.Time(0)
            else (now - self.last_extension_stamp).to_sec())
        at_current_end = uav_s >= self.s_max - self.config.finish_uav_lag
        # 叶尖处截面会自然变窄、变稀，甚至暂时没有足够走廊点。如果这里
        # 继续强制要求usable_point_count达到普通叶身阈值，黄色面完成后
        # 包围盒将永远无法进入FINISHED，后续换面也就不会触发。
        #
        # 本函数只会在收到有效非空点云后调用；结合“巡检已经开始、持续
        # 无展向扩展、长度稳定、UAV已到当前末端”即可可靠判断叶尖结束。
        stable_candidate = (
            self.inspection_started and
            no_extension_age >= self.config.no_new_cloud_timeout and
            length_stable and at_current_end)

        if not stable_candidate:
            self.stable_candidate_since = None
            self.last_stability_length = current_length
            return
        if self.stable_candidate_since is None:
            self.stable_candidate_since = now
            return
        held = (now - self.stable_candidate_since).to_sec()
        if held >= self.config.stable_duration:
            self.status = self.STATUS_FINISHED
            if not self.finished_announced:
                rospy.loginfo(
                    "[BBOX] final stable: length=%.3fm no_extension=%.2fs "
                    "held=%.2fs", current_length, no_extension_age, held)
                self.finished_announced = True

    def _update_bbox_locked(self, points, local_points, uav_s):
        """根据无人机门控范围内的连续点云扩展包围盒。"""
        config = self.config
        observation_limit = min(
            config.max_blade_span,
            max(self.s_min + (config.root_s_max - config.root_s_min),
                uav_s + config.uav_forward_lookahead))
        # 展向增长必须与多视角累计使用同一个宽椭圆叶片走廊。旧实现
        # 仍使用初始化时的窄c/h矩形，叶片发生扭转、弯曲或另一侧表面
        # 逐渐显露后，真实叶尖会横向离开旧矩形并被误判为“无新增点”，
        # 从而在尚未到叶尖时提前FINISHED并切换观察面。
        cross_bounds = self._multiview_accumulation_bounds_locked()
        cross_gate = self._adaptive_cross_gate(
            local_points, cross_bounds)
        corridor = (
            (local_points[:, 0] >=
             self.s_max - config.continuity_backtrack) &
            (local_points[:, 0] <= observation_limit) &
            cross_gate)
        corridor_local = local_points[corridor]

        target = self._continuous_frontier(corridor_local[:, 0])
        extended = self._update_s_max_locked(target)

        # 包围盒增长只看叶尖前沿走廊；点云累计覆盖当前已经建立的整个
        # 展向范围，使飞机从其他面观察到的旧区段新点也能补入/blade_points。
        self._accumulate_visible_blade_locked(points, local_points)
        # 多视角累计云只负责补全显示，不能反过来让横截面逐帧吸收背景点。
        # c/h尺寸仍只根据本帧叶尖前沿的连续走廊做有限更新。
        accepted_corridor = corridor.copy()
        accepted_corridor[corridor] &= corridor_local[:, 0] <= self.s_max
        self._update_cross_bounds_locked(points[accepted_corridor])
        self._update_finish_state_locked(
            extended, len(corridor_local), uav_s)
        return extended

    # ============================== 点云主回调 ==============================
    def _cloud_callback(self, message):
        with self.lock:
            if not self.planner_enabled:
                rospy.loginfo_throttle(
                    2.0, "[BBOX] WAIT_FOR_MISSION：任务尚未使能规划器")
                return
        values = list(point_cloud2.read_points(
            message, field_names=("x", "y", "z"), skip_nans=True))
        if not values:
            rospy.logwarn_throttle(2.0, "[BBOX] 输入点云为空，保持上一帧")
            return
        points = np.asarray(values, dtype=np.float64)

        with self.lock:
            geometry = self._current_geometry_locked()
            if geometry is None or self.uav_position is None:
                return
            hub, span, chord, normal, frame_id = geometry
            cloud_frame = message.header.frame_id or frame_id
            observation_time = float(message.header.stamp.to_sec())
            if observation_time <= 0.0:
                observation_time = float(rospy.get_time())
            stamp_tuple = (int(message.header.stamp.secs),
                           int(message.header.stamp.nsecs))
            self.tracker.update_cloud(
                points, blade_id=self.front_blade_id,
                uav_position=self.uav_position, origin=hub, u_span=span,
                u_chord=chord, u_normal=normal, frame_id=cloud_frame,
                stamp=stamp_tuple, stamp_seconds=observation_time)
            self._sync_tracker_state_locked()
            self._publish_all_locked(message.header)
            self._log_status_locked()
            return

            # Historical implementation retained below for characterization.
            geometry = self._current_geometry_locked()
            if geometry is None:
                rospy.logwarn_throttle(
                    2.0, "[BBOX] 等待hub_center、rotor_normal和blade_direction")
                return
            if self.uav_position is None:
                rospy.logwarn_throttle(
                    2.0, "[BBOX] 等待无人机位姿: %s",
                    self.config.uav_pose_topic)
                return
            if (not self.initialized and
                    self.config.use_hub_circle_root and
                    self.config.require_hub_circle_radius and
                    self.hub_circle_radius is None):
                rospy.logwarn_throttle(
                    2.0, "[BBOX] 等待轮毂圆拟合半径: %s",
                    self.config.hub_circle_radius_topic)
                return

            hub, span, chord, normal, frame_id = geometry
            cloud_frame = message.header.frame_id or frame_id
            if (self.config.strict_frame_match and frame_id and cloud_frame and
                    frame_id != cloud_frame):
                rospy.logwarn_throttle(
                    2.0, "[BBOX] 点云frame=%s与几何frame=%s不同，保持上一帧",
                    cloud_frame, frame_id)
                return
            if (self.config.strict_frame_match and self.uav_frame and
                    cloud_frame and self.uav_frame != cloud_frame):
                rospy.logwarn_throttle(
                    2.0, "[BBOX] UAV frame=%s与点云frame=%s不同，保持上一帧",
                    self.uav_frame, cloud_frame)
                return

            observation_time = float(message.header.stamp.to_sec())
            if observation_time <= 0.0:
                observation_time = float(rospy.get_time())
            self.last_valid_cloud_stamp = rospy.Time.from_sec(observation_time)
            if not self.initialized:
                points, accumulation_ready = (
                    self._accumulate_initial_cloud_locked(
                        points, observation_time))
                if not accumulation_ready:
                    return

            local_points = self._project_points(
                points, hub, span, chord, normal)
            if not self.initialized:
                preliminary_uav_s = float(np.dot(
                    self.uav_position - hub, span))
                local_points, span, chord = self._orient_initial_span_locked(
                    local_points, span, chord, uav_s=preliminary_uav_s)
            uav_s = float(np.dot(self.uav_position - hub, span))

            if not self.initialized:
                # 锁定坐标系必须与用于初始化点云投影的坐标完全一致。
                self.bbox_hub = hub.copy()
                self.u_span = span.copy()
                self.u_chord = chord.copy()
                self.u_normal = normal.copy()
                initialized = self._initialize_bbox_locked(
                    points, local_points, uav_s, cloud_frame)
                if not initialized:
                    self.bbox_hub = self.u_span = None
                    self.u_chord = self.u_normal = None
                    return
                self.initial_cloud_buffer.clear()
                self.initial_accumulation_start_time = None
            elif self.status != self.STATUS_FINISHED:
                # initialized后geometry已经返回锁定坐标，local_points可直接使用。
                self._update_bbox_locked(points, local_points, uav_s)
            elif self.config.accumulate_after_finished:
                # FINISHED只停止盒子长度增长；换到红/蓝/黄/紫其他观察面时，
                # 新获得的同一叶片点仍持续并入/blade_points累计点云。
                accepted_count, added_count = (
                    self._accumulate_visible_blade_locked(
                        points, local_points,
                        self.config.finished_accumulation_span_margin))
                rospy.loginfo_throttle(
                    1.0, "[BBOX] 完成后继续累计叶片点云: "
                    "accepted=%d, voxel_added=%d, total=%d",
                    accepted_count, added_count,
                    len(self.accumulated_points))

            self._publish_all_locked(message.header)
            self._log_status_locked()

    # ============================= 轨迹与RViz =============================
    def _inspection_cross_bounds_locked(self):
        """返回放大巡检盒的(c_min,c_max,h_min,h_max)横截面边界。

        内部c/h边界始终保留真实叶片尺寸，用于点云连续性判断。显示盒和
        路径以叶片弦向宽度和倍率确定目标宽度。旧实现把横截面强制设成
        正方形；叶片弦向宽度与法向厚度不同时，黄/紫面和红/蓝面到叶片
        表面的净距离必然不同。现在先计算弦向两侧的净空，再将同一净空
        分别加到c/h四个真实边界，保证四个面的观察距离一致。
        """
        if self.locked_inspection_cross_bounds is not None:
            return tuple(self.locked_inspection_cross_bounds)

        blade_width = max(
            self.c_max - self.c_min, self.config.min_bbox_cross_size)
        blade_height = max(
            self.h_max - self.h_min, self.config.min_bbox_cross_size)
        inspection_width = max(
            blade_width * self.config.inspection_bbox_width_multiplier,
            blade_width, blade_height)
        face_clearance = max(
            0.0, 0.5 * (inspection_width - blade_width))
        return (self.c_min - face_clearance,
                self.c_max + face_clearance,
                self.h_min - face_clearance,
                self.h_max + face_clearance)

    def _bbox_corners_locked(self):
        """返回放大巡检盒8个角点，顺序用于构造12条边。"""
        c_min, c_max, h_min, h_max = (
            self._inspection_cross_bounds_locked())
        return np.asarray([
            (self.s_min, c_min, h_min),
            (self.s_max, c_min, h_min),
            (self.s_max, c_max, h_min),
            (self.s_min, c_max, h_min),
            (self.s_min, c_min, h_max),
            (self.s_max, c_min, h_max),
            (self.s_max, c_max, h_max),
            (self.s_min, c_max, h_max),
        ], dtype=np.float64)

    def _generate_paths_locked(self):
        """在+c、-c、+h、-h四个长面中心生成沿s方向的轨迹。"""
        length = max(0.0, self.s_max - self.s_min)
        count = max(2, int(math.ceil(
            length / self.config.path_point_spacing)) + 1)
        s_values = np.linspace(self.s_min, self.s_max, count)
        c_min, c_max, h_min, h_max = (
            self._inspection_cross_bounds_locked())
        c_center = 0.5 * (c_min + c_max)
        h_center = 0.5 * (h_min + h_max)
        offset = self.config.path_standoff

        local_paths = [
            np.column_stack((s_values,
                             np.full(count, c_max + offset),
                             np.full(count, h_center))),
            np.column_stack((s_values,
                             np.full(count, c_min - offset),
                             np.full(count, h_center))),
            np.column_stack((s_values,
                             np.full(count, c_center),
                             np.full(count, h_max + offset))),
            np.column_stack((s_values,
                             np.full(count, c_center),
                             np.full(count, h_min - offset))),
        ]
        return [self._local_to_world(
            path, self.bbox_hub, self.u_span,
            self.u_chord, self.u_normal) for path in local_paths]

    @staticmethod
    def _base_marker(header, namespace, marker_id, marker_type):
        marker = Marker()
        marker.header.stamp = header.stamp
        marker.header.frame_id = header.frame_id
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def _publish_bbox_locked(self, header):
        marker = self._base_marker(
            header, "blade_dynamic_bbox", 0, Marker.LINE_LIST)
        marker.scale.x = self.config.bbox_line_width
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = self.config.marker_alpha
        local_corners = self._bbox_corners_locked()
        corners = self._local_to_world(
            local_corners, self.bbox_hub, self.u_span,
            self.u_chord, self.u_normal)
        edges = (
            (0, 1), (1, 2), (2, 3), (3, 0),
            (4, 5), (5, 6), (6, 7), (7, 4),
            (0, 4), (1, 5), (2, 6), (3, 7),
        )
        for first, second in edges:
            marker.points.append(ros_point(corners[first]))
            marker.points.append(ros_point(corners[second]))
        self.bbox_pub.publish(marker)

    def _publish_blade_points_locked(self, header):
        data = [(float(point[0]), float(point[1]), float(point[2]), GREEN_RGB)
                for point in self.accumulated_points]
        cloud = point_cloud2.create_cloud(header, XYZRGB_FIELDS, data)
        self.blade_points_pub.publish(cloud)

    def _publish_bbox_state_locked(self, header):
        """发布任务节点可可靠消费的结构化包围盒与锁定局部坐标。"""
        flight_c_min, flight_c_max, flight_h_min, flight_h_max = (
            self._inspection_cross_bounds_locked())
        message = BladeBBox()
        message.header = header
        message.blade_id = int(self.front_blade_id)
        message.origin = ros_point(self.bbox_hub)
        message.e_long = Vector3(
            x=float(self.u_span[0]), y=float(self.u_span[1]),
            z=float(self.u_span[2]))
        message.e_width = Vector3(
            x=float(self.u_chord[0]), y=float(self.u_chord[1]),
            z=float(self.u_chord[2]))
        message.e_thickness = Vector3(
            x=float(self.u_normal[0]), y=float(self.u_normal[1]),
            z=float(self.u_normal[2]))
        message.s_min = float(self.s_min)
        message.s_max = float(self.s_max)
        message.blade_width_min = float(self.c_min)
        message.blade_width_max = float(self.c_max)
        message.blade_thickness_min = float(self.h_min)
        message.blade_thickness_max = float(self.h_max)
        message.flight_width_min = float(flight_c_min)
        message.flight_width_max = float(flight_c_max)
        message.flight_thickness_min = float(flight_h_min)
        message.flight_thickness_max = float(flight_h_max)
        message.valid = bool(self.initialized)
        message.stable = self.status == self.STATUS_FINISHED
        message.frozen = bool(self.bbox_frozen)
        message.last_cloud_stamp = self.last_valid_cloud_stamp
        message.last_extension_stamp = self.last_extension_stamp
        if self.yellow_direction_finalized:
            alignment_stage = "YELLOW_ALIGNED_FINAL"
        elif self.yellow_direction_early_corrected:
            alignment_stage = "YELLOW_ALIGNED_PROGRESSIVE_%03d" % (
                self.yellow_progressive_update_count)
        else:
            alignment_stage = "YELLOW_UNALIGNED"
        # status仍保留原BUILDING/FINISHED前缀，同时携带对齐阶段供任务
        # 控制器识别“有意几何更新”，避免误判为长度异常缩短。
        message.status = self.status + "|" + alignment_stage
        self.bbox_state_pub.publish(message)

    def _publish_paths_locked(self, header, paths):
        colors = (
            (1.0, 0.0, 0.0),   # +c：红色
            (0.0, 0.3, 1.0),   # -c：蓝色
            (1.0, 0.9, 0.0),   # +h：黄色
            (0.7, 0.1, 1.0),   # -h：紫色
        )
        names = ("plus_chord", "minus_chord",
                 "plus_normal", "minus_normal")
        markers = MarkerArray()
        for index, (path, color, name) in enumerate(
                zip(paths, colors, names)):
            marker = self._base_marker(
                header, "inspection_paths_" + name,
                index, Marker.LINE_STRIP)
            marker.scale.x = self.config.path_line_width
            marker.color.r, marker.color.g, marker.color.b = color
            marker.color.a = self.config.marker_alpha
            marker.points = [ros_point(point) for point in path]
            markers.markers.append(marker)
        self.paths_pub.publish(markers)

    def _publish_status_locked(self, header):
        marker = self._base_marker(
            header, "blade_bbox_status", 0, Marker.TEXT_VIEW_FACING)
        s_center = 0.5 * (self.s_min + self.s_max)
        c_min, c_max, h_min, h_max = (
            self._inspection_cross_bounds_locked())
        blade_width = self.c_max - self.c_min
        inspection_width = c_max - c_min
        inspection_height = h_max - h_min
        marker.pose.position = ros_point(
            self.bbox_hub + s_center * self.u_span +
            (c_max + max(0.5, blade_width)) * self.u_chord +
            h_max * self.u_normal)
        marker.scale.z = self.config.text_height
        marker.color.r = 0.2 if self.status == self.STATUS_FINISHED else 1.0
        marker.color.g = 1.0
        marker.color.b = 0.2
        marker.color.a = 1.0
        marker.text = (
            "Blade ID: %d\n"
            "root source: %s\n"
            "hub circle radius: %s\n"
            "yellow alignment: %s\n"
            "bbox length: %.2f m\n"
            "span: %.2f ~ %.2f m\n"
            "blade width: %.2f m\n"
            "inspection box: %.1fx / %.2f x %.2f m\n"
            "accumulated cloud: %d\n"
            "last accepted/added: %d / %d\n"
            "no-new frames: %d / %d\n"
            "status: %s" %
            (self.front_blade_id, self.root_anchor_source,
             ("--" if self.hub_circle_radius is None else
             "%.3f m" % self.hub_circle_radius),
             (("%s aligned %.2f deg / parallel error %.3f deg" %
               (("final" if self.yellow_direction_finalized else
                 "progressive#%d" %
                 self.yellow_progressive_update_count),
                self.yellow_direction_correction_deg,
                self.yellow_direction_parallel_error_deg
                if self.yellow_direction_parallel_error_deg is not None
                else float("nan")))
              if self.yellow_direction_corrected else "original"),
             self.s_max - self.s_min, self.s_min, self.s_max, blade_width,
             self.config.inspection_bbox_width_multiplier,
             inspection_width, inspection_height,
             len(self.accumulated_points),
             self.last_accumulation_accepted,
             self.last_accumulation_added,
             self.no_new_count,
             self.config.no_new_point_frames, self.status.lower()))
        self.status_pub.publish(marker)

    def _publish_all_locked(self, source_header):
        # 所有输出统一使用锁定包围盒的坐标系；时间戳沿用当前点云。
        header = Header()
        header.stamp = source_header.stamp
        header.frame_id = self.bbox_frame
        paths = self._generate_paths_locked()
        self.last_path_point_count = len(paths[0]) if paths else 0
        self._publish_bbox_locked(header)
        self._publish_bbox_state_locked(header)
        self._publish_blade_points_locked(header)
        self._publish_paths_locked(header, paths)
        self._publish_status_locked(header)
        # 锁存发布之外每个有效输出帧再发布一次，便于在线诊断和录包。
        self.selected_blade_pub.publish(Int32(data=self.front_blade_id))

    def _log_status_locked(self):
        length = self.s_max - self.s_min
        width = self.c_max - self.c_min
        height = self.h_max - self.h_min
        inspection_bounds = self._inspection_cross_bounds_locked()
        inspection_width = inspection_bounds[1] - inspection_bounds[0]
        inspection_height = inspection_bounds[3] - inspection_bounds[2]
        accumulation_bounds = self._multiview_accumulation_bounds_locked()
        rospy.loginfo_throttle(
            self.config.log_period,
            "\n======================\n"
            "Blade BBox Planner\n\n"
            "Blade ID:\n%d\n\n"
            "Selection:\n%s\n\n"
            "Match angle:\n%s\n\n"
            "UAV pose source:\n%s\n\n"
            "Root source:\n%s\n\n"
            "Hub circle radius:\n%s\n\n"
            "Yellow alignment:\n%s\n\n"
            "BBox:\n\n"
            "Length:\n%.3f m\n\n"
            "Span range:\n%.3f ~ %.3f m\n\n"
            "Width:\n%.3f m\n\n"
            "Height:\n%.3f m\n\n"
            "Multi-view gate c/h:\n[%.3f, %.3f] / [%.3f, %.3f] m\n\n"
            "Inspection multiplier:\n%.1fx\n\n"
            "Inspection cross size:\n%.3f x %.3f m\n\n"
            "Accumulated cloud:\n%d\n\n"
            "Trajectory points:\n%d\n\n"
            "Internal control/flight points:\nDISABLED\n\n"
            "Status:\n%s\n"
            "No-new frames:\n%d/%d\n"
            "======================",
            self.front_blade_id, self.selection_source,
            ("--" if self.selection_angle_deg is None else
             "%.1f deg" % self.selection_angle_deg),
            self.uav_position_source,
            self.root_anchor_source,
            ("--" if self.hub_circle_radius is None else
             "%.3f m" % self.hub_circle_radius),
            (("%s aligned %.2f deg / parallel error %.3f deg" %
              (("final" if self.yellow_direction_finalized else
                "progressive#%d" %
                self.yellow_progressive_update_count),
               self.yellow_direction_correction_deg,
               self.yellow_direction_parallel_error_deg
               if self.yellow_direction_parallel_error_deg is not None
               else float("nan")))
             if self.yellow_direction_corrected else "original"),
            length, self.s_min, self.s_max, width, height,
            accumulation_bounds[0], accumulation_bounds[1],
            accumulation_bounds[2], accumulation_bounds[3],
            self.config.inspection_bbox_width_multiplier,
            inspection_width, inspection_height,
            len(self.accumulated_points), self.last_path_point_count,
            self.status,
            self.no_new_count, self.config.no_new_point_frames)


def main():
    rospy.init_node("blade_bbox_inspection_planner")
    BladeBBoxInspectionPlanner()
    rospy.spin()


if __name__ == "__main__":
    main()
