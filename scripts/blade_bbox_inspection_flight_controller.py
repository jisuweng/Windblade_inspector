#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""叶片四面观察盒蛇形巡检任务执行与无人机控制协调节点。

本节点只负责“何时执行哪个点对”，不重复计算叶片和包围盒。实际飞行
指令继续交给 blade_flight_point_px4_controller.py。任意时刻只发布一个
活动 flight/control 点对，确保无人机依次到达且始终朝向检查点。
"""

import copy
import math
import os
import sys
import threading

# WINDBLADE直接执行脚本时不会source工作区。自动加入本工作区已编译的
# Python消息目录，避免把GUI启动方式强制绑定到外部shell环境。
_WORKSPACE_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
_GENERATED_PYTHON = os.path.join(
    _WORKSPACE_ROOT, "devel", "lib", "python3", "dist-packages")
if os.path.isdir(_GENERATED_PYTHON) and _GENERATED_PYTHON not in sys.path:
    sys.path.insert(0, _GENERATED_PYTHON)

import numpy as np
import rospy
from geometry_msgs.msg import Point, PointStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import (Bool, Float32, Float32MultiArray, Float64, Header,
                          Int32, String)
from std_srvs.srv import SetBool, Trigger, TriggerResponse
from visualization_msgs.msg import Marker, MarkerArray
from wtb_msgs.msg import ActivePointPair

try:
    from wtb_perception.msg import BladeBBox
    from wtb_planning.msg import InspectionPathArray
    from wtb_msgs.msg import InspectionPoint
except ModuleNotFoundError as exc:
    raise RuntimeError(
        "未找到已编译的叶片巡检消息，请先在工作区执行: "
        "catkin build wtb_msgs wtb_perception wtb_planning") from exc


# 状态名保持为稳定接口，RViz、日志和上层程序均可直接使用。
# 变量名保留以兼容旧代码分支，公开状态改为通用任务启动等待。
WAIT_FOR_BLADE2 = "BLADE_WAIT_READY"
WAIT_FOR_BBOX = "BLADE_BBOX_BUILD"
WAIT_FOR_PATH = "WAIT_FOR_PATH"
APPROACH_BLADE = "BLADE_APPROACH"
YELLOW_UP = "BLADE_YELLOW"
WAIT_YELLOW_EXTENSION = "WAIT_YELLOW_EXTENSION"
TRANSITION_YELLOW_TO_RED = "BLADE_YELLOW_TO_RED"
RED_DOWN = "BLADE_RED"
TRANSITION_RED_TO_PURPLE = "BLADE_RED_TO_PURPLE"
PURPLE_UP = "BLADE_PURPLE"
TRANSITION_PURPLE_TO_BLUE = "BLADE_PURPLE_TO_BLUE"
BLUE_DOWN = "BLADE_BLUE"
RETURN_TO_HUB_FRONT = "BLADE_RETURN"
MISSION_FINISHED = "INSPECTION_FINISHED"
PAUSED = "PAUSED"
ERROR = "ERROR"

PATH_TO_STATE = {
    "approach_blade": APPROACH_BLADE,
    "yellow": YELLOW_UP,
    "transition_yellow_to_red": TRANSITION_YELLOW_TO_RED,
    "red": RED_DOWN,
    "transition_red_to_purple": TRANSITION_RED_TO_PURPLE,
    "purple": PURPLE_UP,
    "transition_purple_to_blue": TRANSITION_PURPLE_TO_BLUE,
    "blue": BLUE_DOWN,
    "return_to_hub_front": RETURN_TO_HUB_FRONT,
}
STATE_TO_PATH = {state: path_id for path_id, state in PATH_TO_STATE.items()}
NEXT_STATE = {
    APPROACH_BLADE: YELLOW_UP,
    YELLOW_UP: WAIT_YELLOW_EXTENSION,
    TRANSITION_YELLOW_TO_RED: RED_DOWN,
    RED_DOWN: TRANSITION_RED_TO_PURPLE,
    TRANSITION_RED_TO_PURPLE: PURPLE_UP,
    PURPLE_UP: TRANSITION_PURPLE_TO_BLUE,
    TRANSITION_PURPLE_TO_BLUE: BLUE_DOWN,
    BLUE_DOWN: RETURN_TO_HUB_FRONT,
}
TRANSITION_STATES = {
    APPROACH_BLADE,
    TRANSITION_YELLOW_TO_RED,
    TRANSITION_RED_TO_PURPLE,
    TRANSITION_PURPLE_TO_BLUE,
    RETURN_TO_HUB_FRONT,
}

# 接近段和黄色前缘仍在滚动扩展观察盒，必须持续收到新鲜点云。黄色
# 完成后观察盒被冻结，后续路径只依赖这份固定几何，此时点云时间戳
# 变旧是预期行为，改为检查冻结状态而不是误报点云丢失。
LIVE_CLOUD_STATES = {
    APPROACH_BLADE,
    YELLOW_UP,
}
FROZEN_BBOX_STATES = {
    TRANSITION_YELLOW_TO_RED,
    RED_DOWN,
    TRANSITION_RED_TO_PURPLE,
    PURPLE_UP,
    TRANSITION_PURPLE_TO_BLUE,
    BLUE_DOWN,
    RETURN_TO_HUB_FRONT,
}

VECTOR_EPSILON = 1.0e-8


def point_vector(point):
    return np.asarray((point.x, point.y, point.z), dtype=np.float64)


def yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z +
               quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y +
                     quaternion.z * quaternion.z))


def wrap_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


class BladeBBoxInspectionFlightController:
    """严格执行黄上、红下、紫上、蓝下以及三个外侧转移段。"""

    def __init__(self):
        self.lock = threading.RLock()

        # 输入接口。
        self.paths_topic = rospy.get_param(
            "~paths_topic", "/blade_inspection/paths")
        self.bbox_topic = rospy.get_param(
            "~bbox_topic", "/blade_bbox/state")
        self.arrived_topic = rospy.get_param(
            "~blade2_arrived_topic", "/blade2_arrived")
        self.approach_topic = rospy.get_param(
            "~approach_point_topic", "/blade2_approach_point")
        self.path_request_topic = rospy.get_param(
            "~requested_path_topic", "/blade_inspection/requested_path")
        self.front_blade_id_topic = rospy.get_param(
            "~front_blade_id_topic", "/front_blade_id")
        self.transition_start_topic = rospy.get_param(
            "~transition_start_topic",
            "/blade_inspection/transition_start")
        self.pose_topic = rospy.get_param(
            "~uav_pose_topic", "/wtb/odom")

        # 到点与安全参数。
        self.arrival_tolerance = max(0.05, float(rospy.get_param(
            "~arrival_tolerance", 0.30)))
        self.position_tolerance = max(0.05, float(rospy.get_param(
            "~position_tolerance", self.arrival_tolerance)))
        self.velocity_tolerance = max(0.01, float(rospy.get_param(
            "~velocity_tolerance", 0.25)))
        yaw_tolerance_deg = rospy.get_param(
            "~yaw_tolerance",
            rospy.get_param("~yaw_tolerance_deg", 10.0))
        self.yaw_tolerance = math.radians(max(
            1.0, float(yaw_tolerance_deg)))
        self.point_hold_time = max(0.0, float(rospy.get_param(
            "~point_hold_time", 1.0)))
        # 普通路径点采用连续穿越，不要求无人机在每个0.5m采样点减速到
        # 接近静止；路径阶段的最后一个点仍沿用速度和保持时间判定。
        self.continuous_pass_through = bool(rospy.get_param(
            "~continuous_pass_through", True))
        self.pass_through_radius = max(0.05, float(rospy.get_param(
            "~pass_through_radius", 0.20)))
        self.check_velocity = bool(rospy.get_param(
            "~check_velocity", True))
        self.check_yaw = bool(rospy.get_param("~check_yaw", True))
        self.inspection_speed = max(0.05, float(rospy.get_param(
            "~inspection_speed", 1.0)))
        self.transition_speed = max(0.05, float(rospy.get_param(
            "~transition_speed", 1.0)))
        self.mission_speed_limit = max(0.05, float(rospy.get_param(
            "~mission_speed_limit", 1.0)))
        self.inspection_speed = min(self.inspection_speed,
                                    self.mission_speed_limit)
        self.transition_speed = min(self.transition_speed,
                                    self.mission_speed_limit)
        # 任务仍以0.5m密集观察点逐点验收，但给PX4的位置目标沿当前
        # 已发布路径适当前移，使位置环拥有足够的跟踪误差来建立速度。
        # 圆弧转场使用较短前视，避免切弯；主巡检直线使用较长前视。
        self.inspection_command_lookahead = max(
            0.0, float(rospy.get_param(
                "~inspection_command_lookahead", 1.0)))
        self.transition_command_lookahead = max(
            0.0, float(rospy.get_param(
                "~transition_command_lookahead", 0.6)))
        self.pose_timeout = max(0.5, float(rospy.get_param(
            "~pose_timeout", rospy.get_param("~data_timeout", 3.0))))
        self.control_point_timeout = max(0.5, float(rospy.get_param(
            "~observation_point_timeout",
            rospy.get_param("~control_point_timeout", 3.0))))
        self.path_timeout = max(0.5, float(rospy.get_param(
            "~path_timeout", self.control_point_timeout)))
        self.cloud_timeout = max(0.5, float(rospy.get_param(
            "~cloud_timeout", 5.0)))
        self.stage_input_grace_period = max(0.0, float(rospy.get_param(
            "~stage_input_grace_period",
            max(self.cloud_timeout, self.path_timeout))))
        self.max_path_point_shift = max(0.01, float(rospy.get_param(
            "~max_path_point_shift", 0.75)))
        self.bbox_stable_duration = max(0.0, float(rospy.get_param(
            "~bbox_stable_duration", 2.0)))
        # 只等待观察盒横截面稳定，不等待展向s_max停止增长。这样橙色
        # 接近段不会追逐仍在前后移动的巡检面，黄色阶段仍可滚动发现叶尖。
        self.entry_cross_stable_duration = max(0.0, float(rospy.get_param(
            "~entry_cross_stable_duration", 1.5)))
        self.entry_cross_stable_epsilon = max(0.01, float(rospy.get_param(
            "~entry_cross_stable_epsilon", 0.20)))
        self.auto_start_on_arrival = bool(rospy.get_param(
            "~auto_start_after_blade2_arrival",
            rospy.get_param("~auto_start_on_arrival", True)))
        self.freeze_after_yellow = bool(rospy.get_param(
            "~freeze_bbox_after_yellow",
            rospy.get_param("~freeze_after_yellow", True)))
        self.auto_resume = bool(rospy.get_param("~auto_resume", False))
        self.frame_id = str(rospy.get_param("~frame_id", "map"))
        # yaw限速由实际发送setpoint的PX4控制节点执行；这里保留同名参数
        # 并在launch中传给控制器，状态输出可核对两端配置。
        self.max_yaw_rate = math.radians(max(1.0, float(rospy.get_param(
            "~max_yaw_rate", 30.0))))
        self.max_target_jump = max(0.1, float(rospy.get_param(
            "~max_target_jump", 2.0)))
        # 动态观察盒可能在“接近段完成 -> 当前面开始”的短时间内继续更新，
        # 使新面前两个点与上一段末点相差数米。合理范围内自动补中间点，
        # 仍对更远的异常目标保持拒绝。
        self.max_entry_reconnect_distance = max(
            self.max_target_jump, float(rospy.get_param(
                "~max_entry_reconnect_distance", 6.0)))
        self.max_yellow_reconnect_distance = max(
            self.max_entry_reconnect_distance, float(rospy.get_param(
                "~max_yellow_reconnect_distance", 12.0)))
        self.entry_bridge_step = max(
            0.1, min(self.max_target_jump * 0.8, float(rospy.get_param(
                "~entry_bridge_step", 1.0))))
        self.bbox_length_epsilon = max(0.001, float(rospy.get_param(
            "~bbox_length_epsilon", 0.05)))
        # 单叶片模式默认关闭，不影响原来的Blade1→Blade2→Blade3任务。
        # 开启后，启动服务只执行选择节点发布的一个Blade ID。
        self.single_blade_mode = bool(rospy.get_param(
            "~single_blade_mode", False))
        self.single_blade_selected_topic = str(rospy.get_param(
            "~single_blade_selected_topic",
            "/single_blade_inspection/selected_blade_id"))
        self.selected_single_blade_id = None
        raw_sequence = rospy.get_param("~blade_sequence", [1, 2, 3])
        try:
            self.blade_sequence = [int(value) for value in raw_sequence]
        except (TypeError, ValueError):
            self.blade_sequence = [1, 2, 3]
        self.blade_sequence = [
            value for value in self.blade_sequence if 1 <= value <= 3]
        if not self.blade_sequence:
            self.blade_sequence = [1, 2, 3]
        self.publish_rate = max(5.0, float(rospy.get_param(
            "~publish_rate", 20.0)))
        self.fsm_state_topic = str(rospy.get_param(
            "~fsm_state_topic", "/wtb/climb/fsm_state"))
        self.current_blade_topic = str(rospy.get_param(
            "~current_blade_topic",
            "/wtb/blade_inspection/current_blade_id"))
        self.stage_complete_topic = str(rospy.get_param(
            "~stage_complete_topic",
            "/wtb/blade_inspection/stage_complete"))
        self.fault_topic = str(rospy.get_param(
            "~fault_topic", "/wtb/blade_inspection/fault"))

        self.freeze_service_name = rospy.get_param(
            "~bbox_freeze_service", "/blade_bbox/freeze")
        self.hub_front_release_service = rospy.get_param(
            "~hub_front_release_service", "/fly_to_hub_front/release")
        self.start_service_name = rospy.get_param(
            "~start_service", "/blade_bbox_inspection/start")
        self.pause_service_name = rospy.get_param(
            "~pause_service", "/blade_bbox_inspection/pause")
        self.resume_service_name = rospy.get_param(
            "~resume_service", "/blade_bbox_inspection/resume")
        self.stop_service_name = rospy.get_param(
            "~stop_service", "/blade_bbox_inspection/stop")

        # 运行状态。
        self.state = ""
        self.master_state = ""
        self.state_entered = rospy.Time(0)
        self.state_before_pause = WAIT_FOR_BLADE2
        self.detail = "等待Blade1→Blade2→Blade3顺序巡检启动"
        self.paths = {}
        self.paths_stable = False
        self.bbox = None
        self.approach_point = None
        self.blade2_arrived = False
        self.uav_position = None
        self.uav_velocity = None
        self.uav_yaw = 0.0
        self.pose_source = "--"
        self.paths_receive_time = rospy.Time(0)
        self.path_version = 0
        self.bbox_stable_since = None
        self.pose_receive_time = rospy.Time(0)
        self.active_point = None
        self.active_point_is_bridge = False
        self.active_path_id = ""
        self.completed_progress = {}
        # 动态路径的三维累计长度会随未执行截面的小幅横向调整而变化，
        # 因此“是否已经执行”必须以稳定point_index为准。
        self.completed_indices = {}
        self.arrival_since = None
        self.bbox_freeze_attempted = False
        self.requested_path_id = ""
        self.blade_sequence_index = 0
        self.current_blade_id = self.blade_sequence[0]
        self.last_completed_flight = None
        self.last_completed_observation = None
        self.max_bbox_length = 0.0
        self.last_bbox_axes = None
        self.entry_cross_anchor = None
        self.entry_cross_stable_since = None
        self.last_logged_state = None
        self.completed_stage_key = None

        # 任务输出。
        self.path_request_pub = rospy.Publisher(
            self.path_request_topic, String, queue_size=1, latch=True)
        self.front_blade_id_pub = rospy.Publisher(
            self.front_blade_id_topic, Int32, queue_size=1, latch=True)
        self.transition_start_pub = rospy.Publisher(
            self.transition_start_topic, PointStamped,
            queue_size=1, latch=True)
        self.active_point_pub = rospy.Publisher(
            "/blade_inspection/active_point", InspectionPoint,
            queue_size=1, latch=True)
        self.flight_pub = rospy.Publisher(
            "/blade_inspection/active_flight_point", PointStamped,
            queue_size=1, latch=True)
        self.control_pub = rospy.Publisher(
            "/blade_inspection/active_control_point", PointStamped,
            queue_size=1, latch=True)
        self.observation_pub = rospy.Publisher(
            "/blade_inspection/active_observation_point", PointStamped,
            queue_size=1, latch=True)
        self.yaw_pub = rospy.Publisher(
            "/blade_inspection/desired_yaw", Float64,
            queue_size=1, latch=True)
        self.speed_pub = rospy.Publisher(
            "/blade_inspection/active_speed", Float32,
            queue_size=1, latch=True)
        self.state_pub = rospy.Publisher(
            "/blade_inspection/state", String, queue_size=1, latch=True)
        self.progress_pub = rospy.Publisher(
            "/blade_inspection/progress", Float32MultiArray,
            queue_size=1, latch=True)
        self.pair_marker_pub = rospy.Publisher(
            "/blade_inspection/active_point_pair", MarkerArray,
            queue_size=1, latch=True)
        self.typed_pair_pub = rospy.Publisher(
            "/wtb/blade_inspection/active_point_pair", ActivePointPair,
            queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher(
            "/blade_inspection/mission_markers", MarkerArray,
            queue_size=1, latch=True)
        self.stage_complete_pub = rospy.Publisher(
            self.stage_complete_topic, Header, queue_size=10)
        self.fault_pub = rospy.Publisher(
            self.fault_topic, String, queue_size=10)

        rospy.Subscriber(self.paths_topic, InspectionPathArray,
                         self._paths_callback, queue_size=1)
        rospy.Subscriber(self.bbox_topic, BladeBBox,
                         self._bbox_callback, queue_size=1)
        rospy.Subscriber(self.arrived_topic, Bool,
                         self._arrived_callback, queue_size=1)
        rospy.Subscriber(self.approach_topic, PointStamped,
                         self._approach_callback, queue_size=1)
        rospy.Subscriber(self.pose_topic, Odometry,
                         self._pose_callback, queue_size=1)
        rospy.Subscriber(self.fsm_state_topic, String,
                         self._fsm_state_callback, queue_size=1)
        rospy.Subscriber(self.current_blade_topic, Int32,
                         self._current_blade_callback, queue_size=1)
        if self.single_blade_mode:
            rospy.Subscriber(
                self.single_blade_selected_topic, Int32,
                self._single_blade_callback, queue_size=1)

        self.freeze_client = rospy.ServiceProxy(
            self.freeze_service_name, SetBool)
        self.hub_front_release_client = rospy.ServiceProxy(
            self.hub_front_release_service, Trigger)
        # No start/pause/resume/stop services are advertised: the tower FSM is
        # the only task-state authority.  Legacy handler methods remain local
        # helpers only and cannot drive the mission externally.

        self.path_request_pub.publish(String(data=""))
        self.front_blade_id_pub.publish(
            Int32(data=self.current_blade_id))
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.publish_rate), self._timer_callback)
        rospy.on_shutdown(self._shutdown)
        rospy.loginfo(
            "[INSPECTION] ready master_fsm=%s state=%s authority=master_fsm",
            self.fsm_state_topic, self.state)

    # ============================== 输入回调 ==============================
    def _single_blade_callback(self, message):
        """空闲时缓存选择节点给出的Blade ID；任务中禁止动态换片。"""
        blade_id = int(message.data)
        if not 1 <= blade_id <= 3:
            rospy.logwarn_throttle(
                2.0, "[INSPECTION] 忽略无效单叶片ID=%d", blade_id)
            return
        with self.lock:
            if self.state not in (WAIT_FOR_BLADE2, MISSION_FINISHED):
                if self.selected_single_blade_id != blade_id:
                    rospy.logwarn_throttle(
                        2.0, "[INSPECTION] 任务进行中，保持Blade%d，"
                        "忽略新选择Blade%d",
                        self.current_blade_id, blade_id)
                return
            self.selected_single_blade_id = blade_id
            rospy.loginfo(
                "[INSPECTION] 单叶片模式收到选择结果 Blade%d", blade_id)

    def _paths_callback(self, message):
        with self.lock:
            new_paths = {
                path.path_id: copy.deepcopy(path) for path in message.paths}
            # 路径请求切换与ROS消息投递是异步的：完成一个面并请求下一
            # 转移段后，队列中可能还有一条上一段路径晚到。上一段已经
            # 完成，此消息与当前任务无关，不能再拿它和completed_progress
            # 比较，否则会误报“路径缩短”并进入ERROR。
            expected_path = str(self.requested_path_id).strip()
            if not expected_path:
                return
            if expected_path and expected_path not in new_paths:
                received = ",".join(sorted(new_paths)) or "EMPTY"
                rospy.loginfo_throttle(
                    1.0,
                    "[INSPECTION] 忽略换段迟到路径: received=%s expected=%s",
                    received, expected_path)
                return
            if expected_path:
                new_paths = {
                    expected_path: new_paths[expected_path]}
            error = self._validate_path_update_locked(new_paths)
            if error:
                if self.state not in (
                        WAIT_FOR_BLADE2, WAIT_FOR_BBOX, WAIT_FOR_PATH):
                    self._set_error_locked(error)
                else:
                    rospy.logwarn_throttle(
                        1.0, "[INSPECTION] 路径暂不可用: %s", error)
                return
            self.paths = new_paths
            self.paths_stable = bool(message.bbox_stable)
            self.path_version = int(message.path_version)
            self.paths_receive_time = rospy.Time.now()

    def _validate_path_update_locked(self, new_paths):
        """检查点对、frame、索引缩短及已执行区段的大幅移动。"""
        expected_faces = {
            "approach_blade": "transition",
            "yellow": "yellow",
            "red": "red",
            "purple": "purple",
            "blue": "blue",
            "transition_yellow_to_red": "transition",
            "transition_red_to_purple": "transition",
            "transition_purple_to_blue": "transition",
            "return_to_hub_front": "transition",
        }
        for path_id, path in new_paths.items():
            if path_id not in expected_faces:
                return "收到未知路径编号: %s" % path_id
            if path.face_id != expected_faces[path_id]:
                return "路径面名称交换: %s -> %s" % (
                    path_id, path.face_id)
            if (path.header.frame_id and self.frame_id and
                    path.header.frame_id != self.frame_id):
                return "%s frame_id=%s，期望%s" % (
                    path_id, path.header.frame_id, self.frame_id)
            for point in path.points:
                flight = point_vector(point.flight_point)
                observe = point_vector(point.observation_point)
                if (not np.all(np.isfinite(flight)) or
                        not np.all(np.isfinite(observe))):
                    return "%s包含NaN/Inf点" % path_id
                if (point.path_id != path_id or
                        point.face_id != path.face_id):
                    return "%s点对元数据不一致" % path_id
                if (point.header.frame_id and path.header.frame_id and
                        point.header.frame_id != path.header.frame_id):
                    return "%s点对frame_id不一致" % path_id
            completed_index = self.completed_indices.get(path_id, -1)
            if path.points:
                last_index = max(int(point.point_index)
                                 for point in path.points)
                if last_index < completed_index:
                    # Yellow performs one final span correction after its
                    # rolling prefix has completed.  The rebuilt finalized
                    # path may use a shorter index space; completed_progress
                    # will filter it out and advance the stage normally.
                    if not (path_id == "yellow" and path.finalized):
                        return "%s缩短到已完成索引之前" % path_id
            previous = self.paths.get(path_id)
            if previous is None:
                continue
            compare_count = min(len(previous.points), len(path.points))
            for index in range(compare_count):
                old = previous.points[index]
                new = path.points[index]
                if int(old.point_index) > completed_index:
                    break
                shift = float(np.linalg.norm(
                    point_vector(old.flight_point) -
                    point_vector(new.flight_point)))
                if shift > self.max_path_point_shift:
                    return ("%s已执行点%d移动%.2fm，超过%.2fm" %
                            (path_id, index, shift,
                             self.max_path_point_shift))
        return ""

    def _bbox_callback(self, message):
        with self.lock:
            # 切换叶片后，上一片锁存的BladeBBox可能还会晚到。只有当前
            # 顺序任务指定的Blade ID才能进入状态机。
            if int(message.blade_id) != int(self.current_blade_id):
                return
            axes = np.asarray((
                point_vector(message.e_long),
                point_vector(message.e_width),
                point_vector(message.e_thickness)))
            norms = np.linalg.norm(axes, axis=1)
            if np.any(norms < VECTOR_EPSILON):
                if self.state not in (
                        WAIT_FOR_BLADE2, WAIT_FOR_BBOX, WAIT_FOR_PATH):
                    self._set_error_locked("观察盒局部坐标轴退化")
                return
            axes = axes / norms[:, None]
            if self.last_bbox_axes is not None:
                dots = np.sum(axes * self.last_bbox_axes, axis=1)
                if np.any(dots < 0.0):
                    if self.state not in (
                            WAIT_FOR_BLADE2, WAIT_FOR_BBOX, WAIT_FOR_PATH):
                        self._set_error_locked(
                            "观察盒局部坐标轴发生符号翻转")
                    return
            if float(np.dot(np.cross(axes[0], axes[1]), axes[2])) < 0.0:
                if self.state not in (
                        WAIT_FOR_BLADE2, WAIT_FOR_BBOX, WAIT_FOR_PATH):
                    self._set_error_locked("观察盒局部坐标不是右手系")
                return
            self.last_bbox_axes = axes
            length = float(message.s_max - message.s_min)
            current_alignment_stage = (
                str(message.status).split("|", 1)[1]
                if "|" in str(message.status) else "")
            previous_status = (
                "" if self.bbox is None else str(self.bbox.status))
            previous_alignment_stage = (
                previous_status.split("|", 1)[1]
                if "|" in previous_status else "")
            alignment_stage_changed = (
                current_alignment_stage.startswith("YELLOW_ALIGNED_") and
                current_alignment_stage != previous_alignment_stage)
            # 黄色面完成时，规划器会根据实际黄色观察点校正展向，然后在
            # 同一条冻结消息中发布最终观察盒。校正后的s范围允许合理缩短；
            # 它是新冻结几何的基准，不能再与冻结前累计到的最大长度比较，
            # 否则正常的方向校正会被误判成致命错误并让飞机原地停住。
            previous_frozen = (
                self.bbox is not None and bool(self.bbox.frozen))
            entering_frozen = bool(message.frozen) and not previous_frozen
            if entering_frozen or alignment_stage_changed:
                if (self.max_bbox_length > 0.0 and
                        abs(length - self.max_bbox_length) >
                        self.bbox_length_epsilon):
                    rospy.loginfo(
                        "[INSPECTION] 接受黄色%s后的长度基准: "
                        "%.3f -> %.3fm",
                        current_alignment_stage or "冻结校正",
                        self.max_bbox_length, length)
                self.max_bbox_length = length
            else:
                if (self.state not in (WAIT_FOR_BLADE2, WAIT_FOR_BBOX,
                                       WAIT_FOR_PATH,
                                       PAUSED, ERROR, MISSION_FINISHED) and
                        self.max_bbox_length > 0.0 and
                        length < self.max_bbox_length -
                        self.bbox_length_epsilon):
                    self._set_error_locked(
                        "冻结基准内包围盒长度异常缩短: %.3f -> %.3fm" %
                        (self.max_bbox_length, length))
                self.max_bbox_length = max(self.max_bbox_length, length)
            if message.valid:
                cross_bounds = np.asarray((
                    float(message.flight_width_min),
                    float(message.flight_width_max),
                    float(message.flight_thickness_min),
                    float(message.flight_thickness_max)),
                    dtype=np.float64)
                if (self.entry_cross_anchor is None or
                        float(np.max(np.abs(
                            cross_bounds -
                            self.entry_cross_anchor))) >
                        self.entry_cross_stable_epsilon):
                    # 以本次显著变化后的值作为新锚点。与锚点比较而非只
                    # 比较相邻帧，防止每帧小幅漂移累计成数米移动。
                    self.entry_cross_anchor = cross_bounds
                    self.entry_cross_stable_since = rospy.Time.now()
            self.bbox = copy.deepcopy(message)

    def _arrived_callback(self, message):
        with self.lock:
            self.blade2_arrived = bool(message.data)

    def _approach_callback(self, message):
        with self.lock:
            self.approach_point = point_vector(message.point)

    def _fsm_state_callback(self, message):
        state = str(message.data or "").strip()
        valid_states = set(STATE_TO_PATH) | {
            WAIT_FOR_BLADE2, WAIT_FOR_BBOX,
            MISSION_FINISHED, "INSPECTION_ERROR"}
        if state not in valid_states:
            return
        with self.lock:
            if state == self.master_state:
                return
            previous = self.master_state
            previous_local_state = self.state
            previous_detail = self.detail
            self.master_state = state
            self.state = state
            self.state_entered = rospy.Time.now()
            self.active_point = None
            self.active_point_is_bridge = False
            self.active_path_id = ""
            self.arrival_since = None
            self.completed_stage_key = None
            self.paths = {}
            self.paths_stable = False
            self.paths_receive_time = rospy.Time(0)
            requested = STATE_TO_PATH.get(state, "")
            self._request_path_locked(requested)
            if state == APPROACH_BLADE:
                self._publish_transition_start_locked()
            if state == "INSPECTION_ERROR" and previous_local_state == ERROR:
                self.detail = "总FSM确认故障: %s" % previous_detail
            else:
                self.detail = "总FSM: %s -> %s" % (previous or "--", state)

    def _current_blade_callback(self, message):
        blade_id = int(message.data)
        if not 1 <= blade_id <= 3:
            return
        with self.lock:
            if blade_id == self.current_blade_id:
                return
            self.current_blade_id = blade_id
            self._reset_blade_runtime_locked()
            self.front_blade_id_pub.publish(Int32(data=blade_id))
            self.completed_stage_key = None
            self.detail = "总FSM选择Blade%d" % blade_id

    def _pose_callback(self, message):
        with self.lock:
            pose = message.pose.pose
            self.uav_position = point_vector(pose.position)
            self.uav_yaw = yaw_from_quaternion(pose.orientation)
            linear = message.twist.twist.linear
            self.uav_velocity = np.asarray(
                (linear.x, linear.y, linear.z), dtype=np.float64)
            self.pose_source = "wtb_odom"
            self.pose_receive_time = rospy.Time.now()

    # ============================== 服务控制 ==============================
    def _publish_transition_start_locked(self):
        """把无人机真实当前位置交给路径生成器，防止新一轮退回旧首点。"""
        if self.uav_position is None:
            return
        message = PointStamped()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = self.frame_id
        message.point = Point(
            x=float(self.uav_position[0]),
            y=float(self.uav_position[1]),
            z=float(self.uav_position[2]))
        self.transition_start_pub.publish(message)

    def _reset_blade_runtime_locked(self):
        """切换叶片时只清空当前叶片执行量，保留整项任务与飞控接管。"""
        self.active_point = None
        self.active_point_is_bridge = False
        self.active_path_id = ""
        self.paths = {}
        self.paths_stable = False
        self.paths_receive_time = rospy.Time(0)
        self.completed_progress = {}
        self.completed_indices = {}
        self.arrival_since = None
        self.bbox_freeze_attempted = False
        self.bbox_stable_since = None
        self.last_bbox_axes = None
        self.entry_cross_anchor = None
        self.entry_cross_stable_since = None
        self.last_completed_flight = (
            None if self.uav_position is None else self.uav_position.copy())
        self.last_completed_observation = None
        self.max_bbox_length = 0.0
        self.bbox = None
        self._request_path_locked("")

    def _select_blade_locked(self, sequence_index):
        """按固定任务顺序发布目标Blade ID，并触发规划器重建观察盒。"""
        self.blade_sequence_index = int(sequence_index)
        self.current_blade_id = int(
            self.blade_sequence[self.blade_sequence_index])
        self._reset_blade_runtime_locked()
        self.front_blade_id_pub.publish(
            Int32(data=self.current_blade_id))
        self._publish_transition_start_locked()
        # 上一片完成黄色面后观察盒已冻结；切换前显式解冻。随后
        # /front_blade_id回调会让规划器清空上一片累计数据。
        try:
            response = self.freeze_client(False)
            if not response.success:
                rospy.logwarn("[INSPECTION] 切换Blade%d时解冻观察盒失败: %s",
                              self.current_blade_id, response.message)
        except rospy.ServiceException as error:
            rospy.logwarn("[INSPECTION] 切换Blade%d时解冻服务不可用: %s",
                          self.current_blade_id, error)
        self.state = WAIT_FOR_BBOX
        self.detail = "切换到Blade%d，等待对应观察盒" % (
            self.current_blade_id)
        rospy.loginfo("[INSPECTION] 开始顺序巡检 Blade%d (%d/%d)",
                      self.current_blade_id,
                      self.blade_sequence_index + 1,
                      len(self.blade_sequence))

    def _begin_locked(self, source):
        if self.single_blade_mode:
            self.blade_sequence = [
                int(self.selected_single_blade_id)]
        self._release_hub_front_locked()
        self.blade_sequence_index = 0
        self.current_blade_id = int(self.blade_sequence[0])
        self._select_blade_locked(0)
        self.detail = "由%s启动，等待Blade%d有效包围盒" % (
            source, self.current_blade_id)

    def _release_hub_front_locked(self):
        """释放一键飞到轮毂前方节点留下的XTDrone控制发布器。

        服务不存在表示该节点没有运行，属于正常情况；不因此阻止规划。
        真正的控制源冲突仍由PX4控制器在enable时做最终安全检查。
        """
        try:
            rospy.wait_for_service(
                self.hub_front_release_service, timeout=0.25)
            response = self.hub_front_release_client()
            if response.success:
                rospy.loginfo("[INSPECTION] %s", response.message)
            else:
                rospy.logwarn("[INSPECTION] 轮毂前方控制权释放失败: %s",
                              response.message)
        except (rospy.ROSException, rospy.ServiceException):
            rospy.loginfo(
                "[INSPECTION] /fly_to_hub_front未运行，无需释放控制权")

    def _start_callback(self, _request):
        with self.lock:
            if self.state not in (WAIT_FOR_BLADE2, MISSION_FINISHED, ERROR):
                return TriggerResponse(
                    success=False, message="任务已处于%s" % self.state)
            if (self.single_blade_mode and
                    self.selected_single_blade_id is None):
                return TriggerResponse(
                    success=False,
                    message="单叶片模式尚未收到稳定Blade ID")
            self._begin_locked("Trigger服务")
            if self.single_blade_mode:
                return TriggerResponse(
                    success=True,
                    message="Blade%d单叶片四面巡检已启动" %
                    self.current_blade_id)
            return TriggerResponse(success=True, message="蛇形巡检已启动")

    def _pause_callback(self, _request):
        with self.lock:
            if self.state in (PAUSED, WAIT_FOR_BLADE2, MISSION_FINISHED):
                return TriggerResponse(
                    success=False, message="当前状态不可暂停: " + self.state)
            self.state_before_pause = self.state
            self.state = PAUSED
            self.detail = "用户暂停，保持当前点"
            self.arrival_since = None
            return TriggerResponse(success=True, message="任务已暂停")

    def _resume_callback(self, _request):
        with self.lock:
            if self.state not in (PAUSED, ERROR):
                return TriggerResponse(
                    success=False, message="当前任务未暂停")
            resume_state = self.state_before_pause
            # 旧逻辑可能在ERROR期间再次收到异常，把恢复状态也覆盖为
            # ERROR。防御性地根据当前path_id还原到对应执行阶段。
            if resume_state == ERROR:
                resume_state = PATH_TO_STATE.get(
                    self.active_path_id, WAIT_FOR_PATH)
            self.state = resume_state
            self.detail = "继续执行%s" % self.state
            self.arrival_since = None
            return TriggerResponse(success=True, message="任务已恢复")

    def _stop_callback(self, _request):
        with self.lock:
            self._stop_locked("用户停止")
            return TriggerResponse(success=True, message="任务已停止并复位")

    def _stop_locked(self, reason):
        self.state = WAIT_FOR_BLADE2
        self.detail = reason
        self.active_point = None
        self.active_point_is_bridge = False
        self.active_path_id = ""
        self.paths = {}
        self.completed_progress = {}
        self.completed_indices = {}
        self.arrival_since = None
        self.blade_sequence_index = 0
        self.current_blade_id = int(self.blade_sequence[0])
        self.front_blade_id_pub.publish(
            Int32(data=self.current_blade_id))
        self._request_path_locked("")

    def _request_path_locked(self, path_id):
        """通知生成器只规划当前路径段；后续面在到达入口前保持不存在。"""
        path_id = str(path_id)
        if path_id == self.requested_path_id:
            return
        self.requested_path_id = path_id
        self.path_request_pub.publish(String(data=path_id))
        rospy.loginfo("[INSPECTION] 请求按需路径: %s",
                      path_id or "NONE")

    # ============================== 路径推进 ==============================
    def _path_ready_locked(self, path_id):
        path = self.paths.get(path_id)
        return path is not None and len(path.points) > 0

    def _next_point_locked(self, path_id):
        path = self.paths.get(path_id)
        if path is None:
            return None
        completed_index = self.completed_indices.get(path_id, -1)
        for point in path.points:
            if int(point.point_index) > completed_index:
                return copy.deepcopy(point)
        return None

    def _command_point_pair_locked(self, active_point):
        """沿当前路径计算供PX4追踪的前视点对，不改变任务验收点。

        旧实现直接把相距约0.5m的当前观察点作为位置设定值，PX4位置环
        尚未加速就已接近目标，造成指令为3m/s但实际速度明显偏低。
        这里沿同一条已发布路径前视若干米，并以完全相同的插值比例同步
        前移flight/observation。这样无人机不会追前方飞行点却仍朝向后方
        旧观察点；状态机仍按active_point逐点判断到达。
        """
        current_flight = point_vector(active_point.flight_point)
        current_observation = point_vector(active_point.observation_point)

        def point_pair(flight, observation):
            return (
                Point(x=float(flight[0]), y=float(flight[1]),
                      z=float(flight[2])),
                Point(x=float(observation[0]), y=float(observation[1]),
                      z=float(observation[2])))

        if self.active_point_is_bridge:
            # 自动重接补点属于安全恢复段，禁止向前跨过补点。
            return point_pair(current_flight, current_observation)
        lookahead = (
            self.transition_command_lookahead
            if self.state in TRANSITION_STATES
            else self.inspection_command_lookahead)
        if lookahead <= VECTOR_EPSILON:
            return point_pair(current_flight, current_observation)
        path = self.paths.get(str(active_point.path_id))
        if path is None or not path.points:
            return point_pair(current_flight, current_observation)

        remaining = float(lookahead)
        previous_flight = current_flight
        previous_observation = current_observation
        active_index = int(active_point.point_index)
        for candidate in path.points:
            if int(candidate.point_index) <= active_index:
                continue
            target_flight = point_vector(candidate.flight_point)
            target_observation = point_vector(candidate.observation_point)
            flight_segment = target_flight - previous_flight
            length = float(np.linalg.norm(flight_segment))
            if length <= VECTOR_EPSILON:
                previous_flight = target_flight
                previous_observation = target_observation
                continue
            if remaining <= length:
                ratio = remaining / length
                flight = previous_flight + flight_segment * ratio
                observation = (
                    previous_observation +
                    (target_observation - previous_observation) * ratio)
                return point_pair(flight, observation)
            remaining -= length
            previous_flight = target_flight
            previous_observation = target_observation
        return point_pair(previous_flight, previous_observation)

    def _activate_next_locked(self):
        path_id = STATE_TO_PATH.get(self.state)
        if path_id is None:
            return False
        point = self._next_point_locked(path_id)
        if point is None:
            return False
        if self.last_completed_flight is not None:
            jump = float(np.linalg.norm(
                point_vector(point.flight_point) -
                self.last_completed_flight))
            if jump > self.max_target_jump:
                entry_point = int(point.point_index) <= 1
                # 黄色面允许在巡检过程中根据已经走过的观察点提前修正
                # 观察盒方向。修正时，已完成的前缀保持不动，尚未执行的
                # 后缀会转到新方向，因此二者接缝不一定出现在路径入口。
                # 这类受控接缝不能当作异常跳变，而应与换面入口一样，
                # 逐段插入短过渡点接回新的黄色后缀。
                bbox_status = (
                    "" if self.bbox is None else str(self.bbox.status))
                yellow_alignment_reconnect = (
                    path_id == "yellow" and
                    "YELLOW_ALIGNED_" in bbox_status)
                reconnectable = (
                    (entry_point and
                     jump <= self.max_entry_reconnect_distance) or
                    (yellow_alignment_reconnect and
                     jump <= self.max_yellow_reconnect_distance))
                if reconnectable:
                    # 不直接放宽跳变阈值。沿上一已完成点到新入口自动插入
                    # 一个短目标，完成后再次读取同一个原始路径点，直到
                    # 剩余距离回到max_target_jump以内。
                    ratio = min(1.0, self.entry_bridge_step / jump)
                    target_flight = point_vector(point.flight_point)
                    bridge_flight = (
                        self.last_completed_flight +
                        ratio * (target_flight -
                                 self.last_completed_flight))
                    target_observation = point_vector(
                        point.observation_point)
                    observation_start = (
                        target_observation
                        if self.last_completed_observation is None else
                        self.last_completed_observation)
                    bridge_observation = (
                        observation_start +
                        ratio * (target_observation -
                                 observation_start))
                    bridge = copy.deepcopy(point)
                    bridge.flight_point = Point(
                        x=float(bridge_flight[0]),
                        y=float(bridge_flight[1]),
                        z=float(bridge_flight[2]))
                    bridge.observation_point = Point(
                        x=float(bridge_observation[0]),
                        y=float(bridge_observation[1]),
                        z=float(bridge_observation[2]))
                    bridge.control_point = copy.deepcopy(
                        bridge.observation_point)
                    self.active_path_id = path_id
                    self.active_point = bridge
                    self.active_point_is_bridge = True
                    self.arrival_since = None
                    reconnect_reason = (
                        "方向校正接缝" if yellow_alignment_reconnect
                        else "入口")
                    self.detail = (
                        "%s%s自动补点: 剩余%.2fm，步长%.2fm" %
                        (path_id, reconnect_reason, jump,
                         float(np.linalg.norm(
                             bridge_flight -
                             self.last_completed_flight))))
                    rospy.loginfo("[INSPECTION] %s", self.detail)
                    return True
                self._set_error_locked(
                    "下一目标不合理跳变: %.2fm > %.2fm" %
                    (jump, self.max_target_jump))
                # 已经进入ERROR，告诉调用方本次状态已处理，禁止继续把
                # 当前路径误判为完成并推进到下一阶段。
                return True
        self.active_path_id = path_id
        self.active_point = point
        self.active_point_is_bridge = False
        self.arrival_since = None
        self.detail = "%s 点%d，进度%.2fm" % (
            path_id, point.point_index, point.progress_s)
        return True

    def _finish_active_locked(self):
        if self.active_point is None:
            return
        path_id = self.active_path_id
        was_bridge = bool(self.active_point_is_bridge)
        if not was_bridge:
            self.completed_progress[path_id] = max(
                self.completed_progress.get(path_id, -1.0),
                float(self.active_point.progress_s))
            self.completed_indices[path_id] = max(
                self.completed_indices.get(path_id, -1),
                int(self.active_point.point_index))
        self.last_completed_flight = point_vector(
            self.active_point.flight_point)
        self.last_completed_observation = point_vector(
            self.active_point.observation_point)
        self.active_point = None
        self.active_point_is_bridge = False
        self.arrival_since = None
        # 补点不消耗原路径索引；继续读取同一个原始入口点，必要时生成
        # 下一个短补点，最终无缝接回正常路径。
        if self._activate_next_locked():
            return
        current_path = self.paths.get(path_id)
        if current_path is not None and not current_path.finalized:
            # 当前发布的有限前视前缀已经执行完，但整段尚未完成。保持
            # 当前状态，等待生成器依据新点云和最新索引继续追加。
            self.active_path_id = path_id
            self.detail = "已到达滚动前缀末端，等待%s追加新点" % path_id
            return
        self._advance_completed_path_locked(path_id)

    def _advance_completed_path_locked(self, path_id):
        """Report completion only; the tower FSM owns every transition."""
        if self.state == YELLOW_UP:
            self._freeze_bbox_locked()
        self._publish_stage_complete_locked(self.state)
        self.detail = "完成%s，等待总FSM推进" % path_id
        self.active_path_id = ""

    def _publish_stage_complete_locked(self, completed_state):
        key = (self.current_blade_id, str(completed_state))
        if self.completed_stage_key == key:
            return
        message = Header()
        message.seq = int(self.current_blade_id)
        message.stamp = rospy.Time.now()
        message.frame_id = str(completed_state)
        self.stage_complete_pub.publish(message)
        self.completed_stage_key = key

    def _freeze_bbox_locked(self):
        if not self.freeze_after_yellow or self.bbox_freeze_attempted:
            return
        self.bbox_freeze_attempted = True
        try:
            response = self.freeze_client(True)
            if not response.success:
                rospy.logwarn("[INSPECTION] 冻结观察盒失败: %s",
                              response.message)
        except rospy.ServiceException as error:
            rospy.logwarn("[INSPECTION] 冻结观察盒服务不可用: %s", error)

    def _desired_yaw_locked(self):
        if self.active_point is None or self.uav_position is None:
            return self.uav_yaw
        _, command_observation = self._command_point_pair_locked(
            self.active_point)
        control = point_vector(command_observation)
        direction = control - self.uav_position
        if np.linalg.norm(direction[:2]) < VECTOR_EPSILON:
            return self.uav_yaw
        return math.atan2(float(direction[1]), float(direction[0]))

    def _has_released_successor_locked(self):
        """当前已发布路径中是否还有后续点。

        有后续点时可使用连续穿越判定；有限前视前缀的末点和完整阶段
        末点仍需停车确认，避免飞机在路径尚未补充时越过安全边界。
        """
        if self.active_point is None:
            return False
        path = self.paths.get(self.active_path_id)
        if path is None:
            return False
        current_progress = float(self.active_point.progress_s)
        return any(
            float(point.progress_s) > current_progress + 1.0e-5
            for point in path.points)

    def _passed_active_point_locked(self):
        """判断无人机是否已沿路径方向越过当前逻辑点。

        前视控制会让PX4追踪当前逻辑点前方的位置。如果仍只用球形
        到达区域判断，飞机可能已经越过当前点并停在前视目标处，而
        状态机一直等待它返回。这里使用“下一点方向上的通过平面”补充
        连续点判定，并限制横向误差，防止从路径侧面误判为已通过。
        """
        if self.active_point is None or self.uav_position is None:
            return False
        path = self.paths.get(self.active_path_id)
        if path is None:
            return False
        active_index = int(self.active_point.point_index)
        target = point_vector(self.active_point.flight_point)
        for candidate in path.points:
            if int(candidate.point_index) <= active_index:
                continue
            segment = point_vector(candidate.flight_point) - target
            length = float(np.linalg.norm(segment))
            if length <= VECTOR_EPSILON:
                continue
            tangent = segment / length
            offset = self.uav_position - target
            along = float(np.dot(offset, tangent))
            cross_track = float(np.linalg.norm(
                offset - along * tangent))
            # 点间距已经缩短到0.3m，横向通过门限也必须同步收紧；
            # 否则飞机在相邻平面或弧线内侧仍可能连续越过多个逻辑点。
            cross_limit = max(0.35, 2.0 * self.pass_through_radius)
            return along >= 0.0 and cross_track <= cross_limit
        return False

    def _arrived_locked(self, now):
        if self.active_point is None or self.uav_position is None:
            self.arrival_since = None
            return False
        target = point_vector(self.active_point.flight_point)
        distance = float(np.linalg.norm(target - self.uav_position))
        yaw_error = abs(wrap_angle(
            self._desired_yaw_locked() - self.uav_yaw))

        # 中间点只检查位置和观察朝向，在进入切换半径后立即追踪下一点。
        # 这样PX4的位置设定值连续向前移动，不会每0.5m强制刹停一次。
        if (self.continuous_pass_through and
                self._has_released_successor_locked()):
            self.arrival_since = None
            inside = (
                distance <= self.pass_through_radius or
                self._passed_active_point_locked())
            if self.check_yaw:
                inside = inside and yaw_error <= self.yaw_tolerance
            return inside

        speed = (float("inf") if self.uav_velocity is None else
                 float(np.linalg.norm(self.uav_velocity)))
        inside = distance <= self.position_tolerance
        if self.check_velocity:
            inside = inside and speed <= self.velocity_tolerance
        if self.check_yaw:
            inside = inside and yaw_error <= self.yaw_tolerance
        if not inside:
            self.arrival_since = None
            return False
        if self.arrival_since is None:
            self.arrival_since = now
        return ((now - self.arrival_since).to_sec() >=
                self.point_hold_time)

    def _input_error_locked(self, now):
        within_grace = (
            self.state_entered != rospy.Time(0) and
            0.0 <= (now - self.state_entered).to_sec() <=
            self.stage_input_grace_period)
        if self.uav_position is None:
            return "" if within_grace else "尚未收到无人机位姿"
        if (now - self.pose_receive_time).to_sec() > self.pose_timeout:
            return "" if within_grace else "无人机位姿超时"
        if self.state in LIVE_CLOUD_STATES:
            if (self.bbox is None or
                    self.bbox.last_cloud_stamp == rospy.Time(0)):
                return "" if within_grace else "没有有效点云时间戳"
            if ((now - self.bbox.last_cloud_stamp).to_sec() >
                    self.cloud_timeout):
                return "" if within_grace else "叶片点云长时间丢失"
        elif self.state in FROZEN_BBOX_STATES:
            if self.bbox is None or not self.bbox.valid:
                return "" if within_grace else "没有有效的冻结观察盒"
            if not self.bbox.frozen:
                return "" if within_grace else "观察盒尚未冻结"

        if self.state in STATE_TO_PATH:
            age = (now - self.paths_receive_time).to_sec()
            if age > self.path_timeout:
                return "" if within_grace else "飞行路径数据超时"
            if age > self.control_point_timeout:
                return "" if within_grace else "观察点数据超时"
        return ""

    def _set_error_locked(self, message):
        # ERROR期间输入回调仍可能重复报告同一异常，不能把真正的前一
        # 执行状态覆盖成ERROR，否则/resume只能“继续执行ERROR”。
        if self.state != ERROR:
            self.state_before_pause = self.state
        self.state = ERROR
        self.detail = message
        self.arrival_since = None
        self.fault_pub.publish(String(data=str(message)))
        rospy.logerr_throttle(1.0, "[INSPECTION] %s", message)

    # ============================== 主状态机 ==============================
    def _step_locked(self, now):
        # This node is a stage executor.  It never chooses the next state or
        # blade; it only consumes the tower-owned state and reports completion.
        if self.state != self.master_state:
            return
        if self.state in ("", WAIT_FOR_BLADE2, MISSION_FINISHED,
                          "INSPECTION_ERROR", ERROR):
            return
        if self.completed_stage_key == (self.current_blade_id, self.state):
            return

        if self.state == WAIT_FOR_BBOX:
            if self.uav_position is None or (
                    now - self.pose_receive_time).to_sec() > self.pose_timeout:
                return
            valid_bbox = self.bbox is not None and self.bbox.valid
            stable_elapsed = (
                0.0 if self.entry_cross_stable_since is None else
                max(0.0, (now - self.entry_cross_stable_since).to_sec()))
            cross_stable = (
                valid_bbox and self.entry_cross_anchor is not None and
                stable_elapsed >= self.entry_cross_stable_duration)
            if cross_stable:
                self._publish_transition_start_locked()
                self._publish_stage_complete_locked(WAIT_FOR_BBOX)
                self.detail = "观察盒横截面稳定，等待总FSM进入接近段"
            elif valid_bbox:
                self.detail = "等待观察盒横截面稳定 %.1f/%.1fs" % (
                    stable_elapsed, self.entry_cross_stable_duration)
            return

        if self.state not in STATE_TO_PATH:
            return
        error = self._input_error_locked(now)
        if error:
            self._set_error_locked(error)
            return
        path_id = STATE_TO_PATH[self.state]
        self._request_path_locked(path_id)
        if self.active_point is None:
            if not self._path_ready_locked(path_id):
                self.detail = "等待当前FSM阶段路径: %s" % path_id
                return
            if self._activate_next_locked():
                return
            current_path = self.paths.get(path_id)
            if current_path is not None and current_path.finalized:
                self._advance_completed_path_locked(path_id)
            else:
                self.detail = "有限前视已用完，等待%s继续追加" % path_id
            return
        if self._arrived_locked(now):
            self._finish_active_locked()

    # ============================== ROS输出 ===============================
    @staticmethod
    def _marker(header, namespace, marker_id, marker_type):
        marker = Marker()
        marker.header = header
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def _publish_active_locked(self, now):
        if self.active_point is None:
            return
        point = copy.deepcopy(self.active_point)
        point.header.stamp = now
        self.active_point_pub.publish(point)

        flight = PointStamped()
        flight.header = point.header
        flight.point = point.flight_point
        control = PointStamped()
        control.header = point.header
        control.point = point.observation_point
        self.flight_pub.publish(flight)
        self.control_pub.publish(control)
        self.observation_pub.publish(control)
        desired_yaw = self._desired_yaw_locked()
        self.yaw_pub.publish(Float64(data=desired_yaw))
        speed = (self.transition_speed if self.state in TRANSITION_STATES
                 else self.inspection_speed)
        self.speed_pub.publish(Float32(data=speed))
        command_flight_point, command_observation_point = \
            self._command_point_pair_locked(point)

        pair = ActivePointPair()
        pair.header = point.header
        pair.flight_point = command_flight_point
        pair.observation_point = command_observation_point
        self.typed_pair_pub.publish(pair)

        # 兼容现有PX4控制器：MarkerArray中只含一个活动点对。
        pair_array = MarkerArray()
        control_marker = self._marker(
            point.header, "standalone_control_points", 0,
            Marker.SPHERE_LIST)
        control_marker.scale.x = control_marker.scale.y = \
            control_marker.scale.z = 0.25
        control_marker.color.r = 1.0
        control_marker.color.g = 0.9
        control_marker.color.a = 1.0
        control_marker.points = [command_observation_point]
        flight_marker = self._marker(
            point.header, "standalone_flight_points", 1,
            Marker.SPHERE_LIST)
        flight_marker.scale.x = flight_marker.scale.y = \
            flight_marker.scale.z = 0.32
        flight_marker.color.g = 1.0
        flight_marker.color.a = 1.0
        flight_marker.points = [command_flight_point]
        pair_array.markers = [control_marker, flight_marker]
        self.pair_marker_pub.publish(pair_array)

    def _publish_status_locked(self, now):
        path_id = (self.active_point.path_id
                   if self.active_point is not None else "--")
        index = (self.active_point.point_index
                 if self.active_point is not None else 0)
        progress = (self.active_point.progress_s
                    if self.active_point is not None else 0.0)
        active_path = self.paths.get(path_id)
        direction = ("--" if active_path is None
                     else active_path.direction)
        face_id = ("--" if self.active_point is None
                   else self.active_point.face_id)
        target_flight = ("--" if self.active_point is None else
                         "(%.2f, %.2f, %.2f)" % tuple(
                             point_vector(self.active_point.flight_point)))
        target_control = ("--" if self.active_point is None else
                          "(%.2f, %.2f, %.2f)" % tuple(point_vector(
                              self.active_point.observation_point)))
        distance = None
        yaw_error = None
        actual_speed = (
            None if self.uav_velocity is None else
            float(np.linalg.norm(self.uav_velocity)))
        command_speed = (
            self.transition_speed if self.state in TRANSITION_STATES
            else self.inspection_speed)
        desired_yaw = self._desired_yaw_locked()
        if self.active_point is not None and self.uav_position is not None:
            distance = float(np.linalg.norm(
                point_vector(self.active_point.flight_point) -
                self.uav_position))
            yaw_error = abs(wrap_angle(desired_yaw - self.uav_yaw))
        bbox_length = (0.0 if self.bbox is None else
                       float(self.bbox.s_max - self.bbox.s_min))
        cloud_age = None
        if (self.bbox is not None and
                self.bbox.last_cloud_stamp != rospy.Time(0)):
            cloud_age = max(
                0.0, (now - self.bbox.last_cloud_stamp).to_sec())
        status = (
            "Blade%d BBox Snake Inspection (%d/%d)\n"
            "state: %s\n"
            "face/direction: %s / %s\n"
            "active path/index: %s / %s/%s\n"
            "path progress: %.2f m\n"
            "path version: %d\n"
            "flight: %s\n"
            "control: %s\n"
            "speed actual/command: %s / %.2fm/s\n"
            "distance/yaw target/error: %s / %.1fdeg / %s\n"
            "bbox length/cloud age: %.2fm / %s\n"
            "bbox valid/stable/frozen: %s / %s / %s\n"
            "pose source: %s\n"
            "motion authority: master_fsm\n"
            "detail: %s" %
            (self.current_blade_id, self.blade_sequence_index + 1,
             len(self.blade_sequence),
             self.state, face_id, direction, path_id, index,
             0 if active_path is None else len(active_path.points), progress,
             self.path_version,
             target_flight, target_control,
             "--" if actual_speed is None else "%.2fm/s" % actual_speed,
             command_speed,
             "--" if distance is None else "%.2fm" % distance,
             math.degrees(desired_yaw),
             "--" if yaw_error is None else
             "%.1fdeg" % math.degrees(yaw_error),
             bbox_length,
             "--" if cloud_age is None else "%.2fs" % cloud_age,
             False if self.bbox is None else self.bbox.valid,
             False if self.bbox is None else self.bbox.stable,
             False if self.bbox is None else self.bbox.frozen,
             self.pose_source, self.detail))
        self.state_pub.publish(String(data=status))
        self.progress_pub.publish(Float32MultiArray(data=[
            float(index), float(progress),
            float(len(self.paths.get(path_id, []).points)
                  if path_id in self.paths else 0)]))

        markers = MarkerArray()
        delete = Marker()
        delete.action = Marker.DELETEALL
        markers.markers.append(delete)
        header = (self.active_point.header if self.active_point is not None
                  else (self.bbox.header if self.bbox is not None else None))
        if header is None:
            return
        header.stamp = now
        if self.active_point is not None:
            line = self._marker(
                header, "active_view_line", 10, Marker.LINE_LIST)
            line.scale.x = 0.07
            line.color.r = line.color.g = 1.0
            line.color.a = 1.0
            if self.uav_position is None:
                uav_point = self.active_point.flight_point
            else:
                uav_point = Point(
                    x=float(self.uav_position[0]),
                    y=float(self.uav_position[1]),
                    z=float(self.uav_position[2]))
            _, command_observation_point = \
                self._command_point_pair_locked(self.active_point)
            line.points = [uav_point, command_observation_point]
            markers.markers.append(line)
        text = self._marker(header, "mission_status", 20,
                            Marker.TEXT_VIEW_FACING)
        anchor = (point_vector(self.bbox.origin) if self.bbox is not None
                  else np.zeros(3))
        text.pose.position.x = float(anchor[0])
        text.pose.position.y = float(anchor[1])
        text.pose.position.z = float(anchor[2] + 2.0)
        text.scale.z = 0.65
        text.color.g = 1.0
        text.color.a = 1.0
        text.text = "%s\nspeed: %s / %.2f m/s\n%s\n%s #%s" % (
            "Blade%d %s" % (self.current_blade_id, self.state),
            "--" if actual_speed is None else "%.2f" % actual_speed,
            command_speed, self.detail, path_id, index)
        markers.markers.append(text)
        self.marker_pub.publish(markers)
        rospy.loginfo_throttle(1.0, "[INSPECTION]\n%s", status)

    def _timer_callback(self, _event):
        with self.lock:
            now = rospy.Time.now()
            self._step_locked(now)
            if self.state != self.last_logged_state:
                rospy.loginfo(
                    "[INSPECTION] %s -> %s\nreason: %s",
                    "--" if self.last_logged_state is None
                    else self.last_logged_state,
                    self.state, self.detail)
                self.last_logged_state = self.state
            self._publish_active_locked(now)
            self._publish_status_locked(now)

    def _shutdown(self):
        with self.lock:
            self._request_path_locked("")


def main():
    rospy.init_node("blade_bbox_inspection_flight_controller")
    BladeBBoxInspectionFlightController()
    rospy.spin()


if __name__ == "__main__":
    main()
