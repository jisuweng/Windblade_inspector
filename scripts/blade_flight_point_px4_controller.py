#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""使用PX4/MAVROS飞向叶片巡检飞行点。

输入MarkerArray中的standalone_control_points和standalone_flight_points
按索引配对。默认从任务执行器的
``/blade_inspection/active_point_pair``读取活动点对；旧legacy生成器如需
继续使用，可通过``~points_topic``显式覆盖为旧话题。默认通过项目已有的
XTDrone /cmd_pose_enu接口发送ENU位置和yaw，XTDrone通信节点再将其转换为
PX4 PositionTarget。

节点只在总FSM进入叶片活动阶段后接管，离开活动阶段立即释放；默认不自动
解锁。多旋翼位置控制安全指定位置和yaw，roll/pitch由PX4位置控制器自动
计算。
"""

import math
import threading
from collections import deque

import numpy as np
import rosgraph
import rospy
from geometry_msgs.msg import Pose, PoseStamped, TwistStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, String
from visualization_msgs.msg import Marker, MarkerArray


REVISION = "20260728-px4-flight-point-controller-v2-speed-tracking"
CONTROL_NAMESPACE = "standalone_control_points"
FLIGHT_NAMESPACE = "standalone_flight_points"
DEFAULT_POINTS_TOPIC = "/blade_inspection/active_point_pair"
DEFAULT_POINTS_TIMEOUT_S = 1.0
COORDINATE_WTB_MAP = "wtb_map"
COORDINATE_MAVROS_LOCAL = "mavros_local"

PHASE_DISABLED = "DISABLED"
PHASE_PRESTREAM = "PRESTREAM"
PHASE_WAITING_OFFBOARD = "WAITING_OFFBOARD"
PHASE_WAITING_ARM = "WAITING_ARM"
PHASE_ACTIVE = "ACTIVE"
PHASE_ARRIVED = "ARRIVED"
PHASE_ERROR = "ERROR"
VECTOR_EPSILON = 1.0e-8
ACTIVE_FSM_STATES = frozenset((
    "BLADE_APPROACH", "BLADE_YELLOW", "BLADE_YELLOW_TO_RED",
    "BLADE_RED", "BLADE_RED_TO_PURPLE", "BLADE_PURPLE",
    "BLADE_PURPLE_TO_BLUE", "BLADE_BLUE", "BLADE_RETURN"))


def vector_from_point(point):
    return np.asarray((point.x, point.y, point.z), dtype=np.float64)


def finite_vector(value):
    return (value is not None and value.shape == (3,) and
            np.all(np.isfinite(value)))


def wrap_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quaternion(quaternion):
    x, y, z, w = (float(quaternion.x), float(quaternion.y),
                  float(quaternion.z), float(quaternion.w))
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


def assign_yaw_quaternion(quaternion, yaw):
    half = 0.5 * float(yaw)
    quaternion.x = 0.0
    quaternion.y = 0.0
    quaternion.z = math.sin(half)
    quaternion.w = math.cos(half)


class ControllerConfig:
    """集中读取全部ROS参数。"""

    def __init__(self):
        namespace = "/" + str(rospy.get_param(
            "~vehicle_namespace", "/iris_0")).strip("/")
        xtdrone_namespace = "/" + str(rospy.get_param(
            "~xtdrone_namespace", "/xtdrone/iris_0")).strip("/")

        self.points_topic = str(rospy.get_param(
            "~points_topic", DEFAULT_POINTS_TOPIC))
        self.local_pose_topic = str(rospy.get_param(
            "~local_pose_topic", namespace + "/mavros/local_position/pose"))
        self.local_velocity_topic = str(rospy.get_param(
            "~local_velocity_topic",
            namespace + "/mavros/local_position/velocity_local"))
        self.state_topic = str(rospy.get_param(
            "~state_topic", namespace + "/mavros/state"))
        self.xtdrone_pose_topic = str(rospy.get_param(
            "~xtdrone_pose_topic", xtdrone_namespace + "/cmd_pose_enu"))
        self.set_mode_service = str(rospy.get_param(
            "~set_mode_service", namespace + "/mavros/set_mode"))
        self.arm_service = str(rospy.get_param(
            "~arm_service", namespace + "/mavros/cmd/arming"))
        self.status_topic = str(rospy.get_param(
            "~status_topic", "/blade_px4_controller/status"))
        self.target_local_topic = str(rospy.get_param(
            "~target_local_topic", "/blade_px4_controller/target_local"))
        self.active_speed_topic = str(rospy.get_param(
            "~active_speed_topic", "/blade_inspection/active_speed"))
        self.wtb_odom_topic = str(rospy.get_param(
            "~wtb_odom_topic", "/wtb/odom"))
        self.fsm_state_topic = str(rospy.get_param(
            "~fsm_state_topic", "/wtb/climb/fsm_state"))
        self.fault_topic = str(rospy.get_param(
            "~fault_topic", "/wtb/blade_inspection/fault"))
        self.ready_topic = str(rospy.get_param(
            "~ready_topic", "/wtb/blade_inspection/px4_ready"))

        requested_backend = str(rospy.get_param(
            "~command_backend", "xtdrone_pose")).strip().lower()
        if requested_backend != "xtdrone_pose":
            raise ValueError(
                "当前控制器只支持xtdrone_pose；请移除mavros_pose兼容配置")
        requested_target_mode = str(rospy.get_param(
            "~target_mode", "latest")).strip().lower()
        if requested_target_mode != "latest":
            raise ValueError(
                "当前执行器每次只提供一个活动点对；请使用target_mode=latest")
        self.coordinate_mode = str(rospy.get_param(
            "~target_coordinate_mode", COORDINATE_WTB_MAP)).strip().lower()
        if self.coordinate_mode not in (
                COORDINATE_WTB_MAP, COORDINATE_MAVROS_LOCAL):
            raise ValueError(
                "~target_coordinate_mode只允许wtb_map或mavros_local")
        self.publish_rate = max(10.0, float(rospy.get_param(
            "~publish_rate", 20.0)))
        self.prestream_duration = max(0.5, float(rospy.get_param(
            "~prestream_duration", 2.0)))
        self.service_retry_period = max(0.5, float(rospy.get_param(
            "~service_retry_period", 1.0)))
        self.max_setpoint_speed = max(0.05, float(rospy.get_param(
            "~max_setpoint_speed", 1.0)))
        # XTDrone pose接口没有速度前馈。若位置设定点也只以任务速度移动，
        # PX4只能追赶一个与自身同速的目标，实际速度会长期偏低。根据实测
        # 速度误差临时提高“位置设定点移动速度”，但任务期望速度仍不变。
        self.tracking_speed_gain = max(0.0, float(rospy.get_param(
            "~tracking_speed_gain", 0.8)))
        self.velocity_filter_alpha = float(np.clip(rospy.get_param(
            "~velocity_filter_alpha", 0.25), 0.01, 1.0))
        self.max_yaw_rate = math.radians(max(1.0, float(rospy.get_param(
            "~max_yaw_rate_deg_s", 30.0))))
        self.yaw_offset = math.radians(float(rospy.get_param(
            "~yaw_offset_deg", 0.0)))
        self.arrival_radius = max(0.05, float(rospy.get_param(
            "~arrival_radius", 0.30)))
        self.arrival_yaw_tolerance = math.radians(max(
            1.0, float(rospy.get_param("~arrival_yaw_tolerance_deg", 10.0))))
        self.arrival_hold_time = max(0.0, float(rospy.get_param(
            "~arrival_hold_time", 1.0)))
        self.max_target_distance = max(1.0, float(rospy.get_param(
            "~max_target_distance", 25.0)))
        self.offset_pair_tolerance = max(0.01, float(rospy.get_param(
            "~offset_pair_tolerance", 0.10)))
        self.offset_min_samples = max(1, int(rospy.get_param(
            "~offset_min_samples", 20)))
        self.offset_window_size = max(self.offset_min_samples, int(
            rospy.get_param("~offset_window_size", 60)))
        self.offset_error_limit = max(0.01, float(rospy.get_param(
            "~offset_error_limit", 0.30)))
        self.offset_error_confirmations = max(1, int(rospy.get_param(
            "~offset_error_confirmations", 5)))
        self.offset_error_duration = max(0.0, float(rospy.get_param(
            "~offset_error_duration", 0.5)))
        self.pose_timeout = max(0.1, float(rospy.get_param(
            "~pose_timeout", 1.0)))
        self.points_timeout = max(0.1, float(rospy.get_param(
            "~points_timeout", DEFAULT_POINTS_TIMEOUT_S)))

        self.auto_offboard = bool(rospy.get_param("~auto_offboard", True))
        self.auto_arm = bool(rospy.get_param("~auto_arm", False))
        self.require_offboard = bool(rospy.get_param(
            "~require_offboard", True))
        self.require_armed = bool(rospy.get_param("~require_armed", True))
        self.allow_setpoint_conflict = bool(rospy.get_param(
            "~allow_setpoint_conflict", False))
        # XTDrone通信节点会持续发送最后一个位置目标。无RC仿真中切换
        # POSCTL会触发RC-loss并进入AUTO.RTL，因此默认保留该位置目标。
        self.switch_mode_on_disable = bool(rospy.get_param(
            "~switch_mode_on_disable",
            False))
        self.disable_mode = str(rospy.get_param("~disable_mode", "POSCTL"))

        self.xtdrone_motion_topics = [
            xtdrone_namespace + "/cmd_pose_enu",
            xtdrone_namespace + "/cmd_pose_flu",
            xtdrone_namespace + "/cmd_vel_enu",
            xtdrone_namespace + "/cmd_vel_flu",
            xtdrone_namespace + "/cmd_accel_enu",
            xtdrone_namespace + "/cmd_accel_flu",
        ]


class BladeFlightPointPX4Controller:
    """将巡检飞行点转换为PX4位置和yaw目标。"""

    def __init__(self):
        self.config = ControllerConfig()
        self.lock = threading.RLock()
        self.mavros_state = None
        self.local_position = None
        self.local_velocity = None
        self.filtered_actual_speed = None
        self.effective_setpoint_speed = 0.0
        self.local_yaw = 0.0
        self.local_frame = "map"
        self.local_pose_stamp = rospy.Time(0)
        self.local_pose_receive_time = rospy.Time(0)
        self.local_pose_history = deque(maxlen=120)
        self.wtb_position = None
        self.wtb_frame = ""
        self.wtb_pose_stamp = rospy.Time(0)
        self.wtb_pose_receive_time = rospy.Time(0)
        self.wtb_pose_history = deque(maxlen=120)
        self.offset_samples = deque(maxlen=self.config.offset_window_size)
        self.offset_bad_count = 0
        self.offset_bad_since = rospy.Time(0)
        self.last_offset_pair = None
        self.world_to_local_offset = None
        self.control_points = np.empty((0, 3), dtype=np.float64)
        self.flight_points = np.empty((0, 3), dtype=np.float64)
        self.points_frame = ""
        self.points_stamp = rospy.Time(0)
        self.points_receive_time = rospy.Time(0)

        self.enabled = False
        self.phase = PHASE_DISABLED
        self.error_text = ""
        self.enable_time = rospy.Time(0)
        self.last_loop_time = None
        self.last_service_request = rospy.Time(0)
        self.last_conflict_check = rospy.Time(0)
        self.cached_conflicts = []
        self.command_position = None
        self.command_yaw = 0.0
        self.arrival_start = None
        self.active_speed = None
        self.master_state = ""
        self.master_state_entered = rospy.Time(0)
        self.fault_reported = False
        self.fault_latched = False
        self.coordinate_fault = False

        # Create the motion publisher only after the tower has released
        # /cmd_vel_enu and the master FSM enters an active blade stage.
        self.command_pub = None
        self.target_debug_pub = rospy.Publisher(
            self.config.target_local_topic, PoseStamped,
            queue_size=1, latch=True)
        self.status_pub = rospy.Publisher(
            self.config.status_topic, String, queue_size=1, latch=True)
        self.fault_pub = rospy.Publisher(
            self.config.fault_topic, String, queue_size=10)
        self.ready_pub = rospy.Publisher(
            self.config.ready_topic, Bool, queue_size=1, latch=True)
        self.ready_pub.publish(Bool(data=False))

        rospy.Subscriber(self.config.points_topic, MarkerArray,
                         self._points_callback, queue_size=1)
        rospy.Subscriber(self.config.local_pose_topic, PoseStamped,
                         self._local_pose_callback, queue_size=1)
        rospy.Subscriber(self.config.local_velocity_topic, TwistStamped,
                         self._local_velocity_callback, queue_size=1)
        rospy.Subscriber(self.config.state_topic, State,
                         self._state_callback, queue_size=1)
        rospy.Subscriber(self.config.active_speed_topic, Float32,
                         self._active_speed_callback, queue_size=1)
        rospy.Subscriber(self.config.wtb_odom_topic, Odometry,
                         self._wtb_odom_callback, queue_size=20)
        rospy.Subscriber(self.config.fsm_state_topic, String,
                         self._fsm_state_callback, queue_size=1)

        self.mode_client = rospy.ServiceProxy(
            self.config.set_mode_service, SetMode)
        self.arm_client = rospy.ServiceProxy(
            self.config.arm_service, CommandBool)
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.config.publish_rate),
            self._timer_callback)
        rospy.on_shutdown(self._shutdown)
        self._publish_status_locked("等待输入并保持禁用")
        rospy.loginfo(
            "[PX4_BLADE] ready revision=%s points=%s coordinate=%s "
            "authority=master_fsm",
            REVISION, self.config.points_topic, self.config.coordinate_mode)

    # ================================ 输入 =================================
    def _clear_points_locked(self):
        """清除当前点对及其新鲜度，防止跨FSM阶段复用锁存目标。"""
        self.control_points = np.empty((0, 3), dtype=np.float64)
        self.flight_points = np.empty((0, 3), dtype=np.float64)
        self.points_frame = ""
        self.points_stamp = rospy.Time(0)
        self.points_receive_time = rospy.Time(0)

    def _points_callback(self, message):
        control_marker = None
        flight_marker = None
        for marker in message.markers:
            if marker.action in (Marker.DELETE, Marker.DELETEALL):
                continue
            if marker.ns == CONTROL_NAMESPACE:
                control_marker = marker
            elif marker.ns == FLIGHT_NAMESPACE:
                flight_marker = marker
        if control_marker is None or flight_marker is None:
            return
        with self.lock:
            control_frame = str(
                control_marker.header.frame_id or "").lstrip("/")
            flight_frame = str(
                flight_marker.header.frame_id or "").lstrip("/")
            if (control_frame and flight_frame and
                    control_frame != flight_frame):
                rospy.logwarn_throttle(
                    2.0,
                    "[PX4_BLADE] 忽略control/flight frame不一致的目标: %s / %s",
                    control_frame, flight_frame)
                return
            control_stamp = control_marker.header.stamp
            flight_stamp = flight_marker.header.stamp
            if (control_stamp == rospy.Time(0) or
                    flight_stamp == rospy.Time(0)):
                rospy.logwarn_throttle(
                    2.0, "[PX4_BLADE] 忽略缺少时间戳的目标点对")
                return
            if abs((control_stamp - flight_stamp).to_sec()) > 0.05:
                rospy.logwarn_throttle(
                    2.0,
                    "[PX4_BLADE] 忽略control/flight时间戳不一致的目标: %.3fs",
                    abs((control_stamp - flight_stamp).to_sec()))
                return
            count = min(len(control_marker.points), len(flight_marker.points))
            if count <= 0:
                self._clear_points_locked()
                return
            controls = np.asarray(
                [vector_from_point(point)
                 for point in control_marker.points[:count]], dtype=np.float64)
            flights = np.asarray(
                [vector_from_point(point)
                 for point in flight_marker.points[:count]], dtype=np.float64)
            valid = (np.all(np.isfinite(controls), axis=1) &
                     np.all(np.isfinite(flights), axis=1))
            if not np.any(valid):
                self._clear_points_locked()
                return
            self.control_points = controls[valid]
            self.flight_points = flights[valid]
            self.points_frame = flight_frame or control_frame
            self.points_stamp = min(flight_stamp, control_stamp)
            self.points_receive_time = rospy.Time.now()

    def _state_callback(self, message):
        with self.lock:
            self.mavros_state = message

    def _active_speed_callback(self, message):
        """任务状态机可为巡检段和外侧转移段设置不同速度上限。"""
        value = float(message.data)
        if not math.isfinite(value) or value <= 0.0:
            rospy.logwarn_throttle(
                2.0, "[PX4_BLADE] 忽略无效活动速度: %s", value)
            return
        with self.lock:
            self.active_speed = max(0.05, value)

    def _local_pose_callback(self, message):
        position = vector_from_point(message.pose.position)
        if not finite_vector(position):
            return
        with self.lock:
            self.local_position = position
            self.local_yaw = yaw_from_quaternion(message.pose.orientation)
            self.local_pose_stamp = (
                message.header.stamp if message.header.stamp != rospy.Time(0)
                else rospy.Time.now())
            self.local_pose_receive_time = rospy.Time.now()
            if message.header.frame_id:
                self.local_frame = message.header.frame_id
            self.local_pose_history.append(
                (self.local_pose_stamp, self.local_position.copy()))
            self._update_offset_locked()

    def _wtb_odom_callback(self, message):
        position = vector_from_point(message.pose.pose.position)
        if not finite_vector(position):
            return
        with self.lock:
            self.wtb_position = position
            self.wtb_frame = str(message.header.frame_id or "").lstrip("/")
            self.wtb_pose_stamp = (
                message.header.stamp if message.header.stamp != rospy.Time(0)
                else rospy.Time.now())
            self.wtb_pose_receive_time = rospy.Time.now()
            self.wtb_pose_history.append(
                (self.wtb_pose_stamp, self.wtb_position.copy()))
            self._update_offset_locked()

    def _fsm_state_callback(self, message):
        state = str(message.data or "").strip()
        with self.lock:
            if state == self.master_state:
                return
            was_active = self.master_state in ACTIVE_FSM_STATES
            is_active = state in ACTIVE_FSM_STATES
            self.master_state = state
            self.master_state_entered = rospy.Time.now()
            self._clear_points_locked()
            # 冲突只对当前叶片活动阶段有效；不能把上一阶段的发现带入
            # 下一阶段，否则新的目标会在接管后立即被旧故障重新锁存。
            self.cached_conflicts = []
            self.last_conflict_check = rospy.Time(0)
            if not is_active:
                if self.enabled or self.command_pub is not None:
                    self._disable_locked(
                        "总FSM离开叶片控制阶段: %s" % (state or "<empty>"),
                        request_mode=True)
                else:
                    self.enabled = False
                    self.phase = PHASE_DISABLED
                    self.arrival_start = None
                self._release_command_publisher_locked()
                self.fault_latched = False
                self.fault_reported = False
                self.coordinate_fault = False
                self.offset_bad_count = 0
                self.offset_bad_since = rospy.Time(0)
            else:
                if not was_active:
                    self.fault_latched = bool(self.coordinate_fault)
                    self.fault_reported = bool(self.coordinate_fault)
                elif (self.command_pub is not None and
                      self.local_position is not None):
                    self.command_position = self.local_position.copy()
                    self.command_yaw = self.local_yaw
                    self._publish_command_locked()
                self.enabled = False
                self.phase = PHASE_DISABLED
                self.arrival_start = None

    def _local_velocity_callback(self, message):
        """保存三维实时速度，并用一阶低通抑制单帧速度噪声。"""
        velocity = np.asarray((
            message.twist.linear.x,
            message.twist.linear.y,
            message.twist.linear.z), dtype=np.float64)
        if not finite_vector(velocity):
            return
        speed = float(np.linalg.norm(velocity))
        with self.lock:
            self.local_velocity = velocity
            if self.filtered_actual_speed is None:
                self.filtered_actual_speed = speed
            else:
                alpha = self.config.velocity_filter_alpha
                self.filtered_actual_speed = (
                    (1.0 - alpha) * self.filtered_actual_speed +
                    alpha * speed)

    def _update_offset_locked(self):
        if not self.local_pose_history or not self.wtb_pose_history:
            return
        # 两个里程计通常由不同线程/频率发布。不能把“当前回调里的最新
        # local”和“另一个回调里的最新 WTB”直接相减，否则无人机运动时
        # 回调顺序会制造一个假的坐标偏移。这里从短历史中选择时间戳最近
        # 的样本对，再进行平移估计。
        best = None
        for local_stamp, local_position in self.local_pose_history:
            for wtb_stamp, wtb_position in self.wtb_pose_history:
                delta_t = abs((local_stamp - wtb_stamp).to_sec())
                if delta_t > self.config.offset_pair_tolerance:
                    continue
                recency = max(local_stamp.to_nsec(), wtb_stamp.to_nsec())
                candidate = (recency, -delta_t, local_stamp,
                             local_position, wtb_stamp, wtb_position)
                if best is None or candidate[:2] > best[:2]:
                    best = candidate
        if best is None:
            return
        _, _, local_stamp, local_position, wtb_stamp, wtb_position = best
        pair = (local_stamp.to_nsec(), wtb_stamp.to_nsec())
        if pair == self.last_offset_pair:
            return
        self.last_offset_pair = pair
        sample = local_position - wtb_position
        if not finite_vector(sample):
            return
        if self.world_to_local_offset is not None:
            error = float(np.linalg.norm(sample - self.world_to_local_offset))
            if error > self.config.offset_error_limit:
                if self.master_state in ACTIVE_FSM_STATES:
                    self.offset_bad_count += 1
                    if self.offset_bad_since == rospy.Time(0):
                        self.offset_bad_since = rospy.Time.now()
                    bad_duration = max(
                        0.0, (rospy.Time.now() -
                               self.offset_bad_since).to_sec())
                    rospy.logwarn_throttle(
                        1.0,
                        "[PX4_BLADE] 暂不采用异常坐标偏移样本: "
                        "residual=%.3fm count=%d duration=%.2fs",
                        error, self.offset_bad_count, bad_duration)
                    if (self.offset_bad_count >=
                            self.config.offset_error_confirmations and
                            bad_duration >= self.config.offset_error_duration):
                        self._report_fault_locked(
                            "WTB map到MAVROS local偏移连续%d次漂移超过%.2fm" %
                            (self.offset_bad_count,
                             self.config.offset_error_limit))
                    # 不把异常样本写入中值窗口，避免坐标跳变污染后续目标。
                    return
                self.offset_bad_count = 0
                self.offset_bad_since = rospy.Time(0)
            else:
                self.offset_bad_count = 0
                self.offset_bad_since = rospy.Time(0)
        self.offset_samples.append(sample)
        if len(self.offset_samples) >= self.config.offset_min_samples:
            self.world_to_local_offset = np.median(
                np.asarray(self.offset_samples), axis=0)

    # ============================= 目标与坐标 ===============================
    def _to_local_locked(self, point):
        point = np.asarray(point, dtype=np.float64)
        if self.config.coordinate_mode == COORDINATE_MAVROS_LOCAL:
            return point.copy()
        if self.world_to_local_offset is None:
            return None
        return point + self.world_to_local_offset

    def _ensure_command_publisher_locked(self):
        if self.command_pub is not None:
            return
        self.command_pub = rospy.Publisher(
            self.config.xtdrone_pose_topic, Pose, queue_size=1)

    def _release_command_publisher_locked(self):
        if self.command_pub is not None:
            self.command_pub.unregister()
            self.command_pub = None

    def _report_fault_locked(self, text):
        self.phase = PHASE_ERROR
        self.error_text = str(text)
        # 只有已经持有控制publisher时才发送保持点。检测到外部发布器冲突
        # 时绝不能为了“报错”再创建第二个publisher。
        if self.command_pub is not None and self.local_position is not None:
            self.command_position = self.local_position.copy()
            self.command_yaw = self.local_yaw
            self._publish_command_locked()
        self.enabled = False
        self.fault_latched = True
        if "偏移" in self.error_text:
            self.coordinate_fault = True
        if not self.fault_reported:
            self.fault_pub.publish(String(data=self.error_text))
            self.fault_reported = True
        self._publish_status_locked(self.error_text)

    def _select_target_index_locked(self):
        count = len(self.flight_points)
        return None if count == 0 else count - 1

    def _selected_pair_locked(self):
        index = self._select_target_index_locked()
        if index is None or index >= len(self.control_points):
            return None
        control = self._to_local_locked(self.control_points[index])
        flight = self._to_local_locked(self.flight_points[index])
        if not finite_vector(control) or not finite_vector(flight):
            return None
        return index, control, flight

    # ================================ 安全 =================================
    def _points_fresh_locked(self, now):
        if self.points_receive_time == rospy.Time(0):
            return False, "等待当前FSM阶段控制点和飞行点"
        receive_age = (now - self.points_receive_time).to_sec()
        if receive_age < -0.1 or receive_age > self.config.points_timeout:
            return False, "目标点对接收超时: %.2fs" % receive_age

        if self.points_stamp != rospy.Time(0):
            stamp_age = (now - self.points_stamp).to_sec()
            if stamp_age < -0.1 or stamp_age > self.config.points_timeout:
                return False, "目标点对时间戳超时: %.2fs" % stamp_age
            if (self.master_state_entered != rospy.Time(0) and
                    self.points_stamp <= self.master_state_entered):
                return False, "等待当前FSM阶段的新目标点"
        return True, "READY"

    def _conflict_topics(self):
        return self.config.xtdrone_motion_topics

    def _find_conflicts(self):
        if self.config.allow_setpoint_conflict:
            return []
        try:
            publishers, _, _ = rosgraph.Master(
                rospy.get_name()).getSystemState()
        except Exception as error:
            rospy.logwarn_throttle(
                2.0, "[PX4_BLADE] 无法检查ROS发布器冲突: %s", error)
            return ["ROS_MASTER_CHECK_FAILED"]
        publisher_map = dict(publishers)
        own_name = rospy.get_name()
        conflicts = []
        for topic in self._conflict_topics():
            for node_name in publisher_map.get(topic, []):
                if node_name != own_name:
                    conflicts.append("%s <- %s" % (topic, node_name))
        return conflicts

    def _vehicle_inputs_ready_locked(self):
        """检查PX4位姿、WTB里程计和坐标变换等共同前置条件。

        ready状态发布和实际控制都依赖这些条件；点对的新鲜度和目标
        有效性只属于实际控制，因此不再在两个调用方各维护一份。
        """
        if self.coordinate_fault:
            return False, self.error_text or "坐标偏移已进入故障状态"
        if self.mavros_state is None or not self.mavros_state.connected:
            return False, "等待PX4/MAVROS连接"
        if self.local_position is None:
            return False, "等待MAVROS本地位姿"
        now = rospy.Time.now()
        if ((now - self.local_pose_receive_time).to_sec() >
                self.config.pose_timeout):
            return False, "MAVROS本地位姿超时"
        if (self.config.coordinate_mode == COORDINATE_WTB_MAP and
                (self.wtb_position is None or
                 (now - self.wtb_pose_receive_time).to_sec() >
                 self.config.pose_timeout)):
            return False, "WTB里程计超时"
        if (self.config.coordinate_mode == COORDINATE_WTB_MAP and
                (not self.wtb_frame or
                 self.world_to_local_offset is None or
                 len(self.offset_samples) < self.config.offset_min_samples)):
            return False, "等待WTB map到MAVROS local配对偏移(%d/%d)" % (
                len(self.offset_samples), self.config.offset_min_samples)
        return True, "READY"

    def _inputs_ready_locked(self):
        ready, reason = self._vehicle_inputs_ready_locked()
        if not ready:
            return False, reason
        if len(self.flight_points) == 0:
            return False, "等待控制点和飞行点"
        points_frame = str(self.points_frame or "").lstrip("/")
        if (self.config.coordinate_mode == COORDINATE_WTB_MAP and
                (not self.wtb_frame or not points_frame or
                 self.wtb_frame != points_frame)):
            return False, "飞行点与WTB里程计坐标系不一致: %s / %s" % (
                points_frame or "<empty>", self.wtb_frame or "<empty>")
        now = rospy.Time.now()
        points_fresh, points_reason = self._points_fresh_locked(now)
        if not points_fresh:
            return False, points_reason
        if self._selected_pair_locked() is None:
            return False, "无法读取有效目标点对"
        return True, "READY"

    def _coordination_ready_locked(self):
        ready, _ = self._vehicle_inputs_ready_locked()
        return ready

    def _disable_locked(self, reason, request_mode):
        if self.local_position is not None:
            self.command_position = self.local_position.copy()
            self.command_yaw = self.local_yaw
            self._publish_command_locked()
        self.enabled = False
        self.phase = PHASE_DISABLED
        self.error_text = reason
        self.arrival_start = None
        if (request_mode and self.config.switch_mode_on_disable and
                self.mavros_state is not None and
                self.mavros_state.mode == "OFFBOARD"):
            self._request_mode_locked(self.config.disable_mode, force=True)
        self._publish_status_locked(reason)

    # =============================== PX4服务 ================================
    def _service_request_due_locked(self, force=False):
        now = rospy.Time.now()
        if force or self.last_service_request == rospy.Time(0):
            self.last_service_request = now
            return True
        if ((now - self.last_service_request).to_sec() >=
                self.config.service_retry_period):
            self.last_service_request = now
            return True
        return False

    def _request_mode_locked(self, mode, force=False):
        if not self._service_request_due_locked(force=force):
            return False
        try:
            response = self.mode_client(base_mode=0, custom_mode=mode)
            if not response.mode_sent:
                rospy.logwarn("[PX4_BLADE] PX4拒绝模式: %s", mode)
            return bool(response.mode_sent)
        except rospy.ServiceException as error:
            rospy.logwarn("[PX4_BLADE] 设置PX4模式失败: %s", error)
            return False

    def _request_arm_locked(self):
        if not self._service_request_due_locked():
            return False
        try:
            response = self.arm_client(value=True)
            if not response.success:
                rospy.logwarn("[PX4_BLADE] PX4拒绝解锁")
            return bool(response.success)
        except rospy.ServiceException as error:
            rospy.logwarn("[PX4_BLADE] PX4解锁服务失败: %s", error)
            return False

    # ============================== 指令生成 ================================
    def _smooth_command_locked(self, target_position, desired_yaw, dt):
        if self.command_position is None:
            self.command_position = self.local_position.copy()
        delta = target_position - self.command_position
        distance = float(np.linalg.norm(delta))
        desired_speed = (
            self.config.max_setpoint_speed if self.active_speed is None
            else min(self.config.max_setpoint_speed, self.active_speed))
        # 位置接口的设定点需要比期望机体速度稍快，才能建立足够的跟踪
        # 误差。只补偿“实际速度不足”的部分；实际达到任务速度后补偿自动
        # 消失，避免把任务层2m/s永久改成3m/s。
        speed_deficit = (
            0.0 if self.filtered_actual_speed is None else
            max(0.0, desired_speed - self.filtered_actual_speed))
        speed = min(
            self.config.max_setpoint_speed,
            desired_speed +
            self.config.tracking_speed_gain * speed_deficit)
        self.effective_setpoint_speed = speed
        max_step = speed * max(0.0, dt)
        if distance > max(max_step, VECTOR_EPSILON):
            self.command_position += delta * (max_step / distance)
        else:
            self.command_position = target_position.copy()
        yaw_error = wrap_angle(desired_yaw - self.command_yaw)
        max_yaw_step = self.config.max_yaw_rate * max(0.0, dt)
        self.command_yaw = wrap_angle(
            self.command_yaw + float(np.clip(
                yaw_error, -max_yaw_step, max_yaw_step)))

    def _publish_command_locked(self):
        if self.command_position is None or self.command_pub is None:
            return
        message = Pose()
        message.position.x = float(self.command_position[0])
        message.position.y = float(self.command_position[1])
        message.position.z = float(self.command_position[2])
        assign_yaw_quaternion(message.orientation, self.command_yaw)
        self.command_pub.publish(message)

    def _publish_target_debug_locked(self, target_position, desired_yaw):
        message = PoseStamped()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = self.local_frame
        message.pose.position.x = float(target_position[0])
        message.pose.position.y = float(target_position[1])
        message.pose.position.z = float(target_position[2])
        assign_yaw_quaternion(message.pose.orientation, desired_yaw)
        self.target_debug_pub.publish(message)

    def _desired_yaw_locked(self, control_position):
        direction = control_position - self.local_position
        if float(np.linalg.norm(direction[:2])) < VECTOR_EPSILON:
            return self.command_yaw
        return wrap_angle(math.atan2(float(direction[1]), float(direction[0]))
                          + self.config.yaw_offset)

    def _handle_arrival_locked(self, index, target, desired_yaw):
        distance = float(np.linalg.norm(target - self.local_position))
        yaw_error = abs(wrap_angle(desired_yaw - self.local_yaw))
        inside = (distance <= self.config.arrival_radius and
                  yaw_error <= self.config.arrival_yaw_tolerance)
        now = rospy.Time.now()
        if not inside:
            self.arrival_start = None
            return False, distance, yaw_error
        if self.arrival_start is None:
            self.arrival_start = now
        if (now - self.arrival_start).to_sec() < self.config.arrival_hold_time:
            return False, distance, yaw_error
        return True, distance, yaw_error

    # =============================== 主循环 =================================
    def _timer_callback(self, _event):
        with self.lock:
            self.ready_pub.publish(Bool(data=self._coordination_ready_locked()))
            if self.master_state not in ACTIVE_FSM_STATES:
                return
            if self.fault_latched:
                if self.command_pub is not None:
                    self._publish_command_locked()
                self._publish_status_locked(
                    self.error_text or "故障已锁存，等待总FSM退出叶片阶段")
                return
            if not self.enabled:
                ready, reason = self._inputs_ready_locked()
                if not ready:
                    if self.command_pub is not None:
                        self._publish_command_locked()
                    self._publish_status_locked(reason)
                    return
                conflicts = self._find_conflicts()
                if conflicts:
                    self._report_fault_locked(
                        "检测到其他控制发布器: " + "; ".join(conflicts))
                    return
                self._ensure_command_publisher_locked()
                self.enabled = True
                self.phase = PHASE_PRESTREAM
                self.error_text = ""
                self.enable_time = rospy.Time.now()
                self.last_loop_time = self.enable_time
                self.command_position = self.local_position.copy()
                self.command_yaw = self.local_yaw
                self.arrival_start = None
            now = rospy.Time.now()
            dt = (1.0 / self.config.publish_rate if self.last_loop_time is None
                  else max(0.0, min(0.5, (now - self.last_loop_time).to_sec())))
            self.last_loop_time = now
            ready, reason = self._inputs_ready_locked()
            if not ready:
                self._report_fault_locked(reason)
                return

            if (self.last_conflict_check == rospy.Time(0) or
                    (now - self.last_conflict_check).to_sec() >= 1.0):
                self.cached_conflicts = self._find_conflicts()
                self.last_conflict_check = now
            if self.cached_conflicts:
                self._report_fault_locked(
                    "运行中检测到控制冲突: " +
                    "; ".join(self.cached_conflicts))
                return

            pair = self._selected_pair_locked()
            if pair is None:
                self._report_fault_locked("没有有效目标点对")
                return
            index, control, target = pair
            target_distance = float(np.linalg.norm(target - self.local_position))
            if target_distance > self.config.max_target_distance:
                self._report_fault_locked(
                    "拒绝过远目标: %.2fm > %.2fm" %
                    (target_distance, self.config.max_target_distance))
                return
            desired_yaw = self._desired_yaw_locked(control)
            self._publish_target_debug_locked(target, desired_yaw)

            elapsed = (now - self.enable_time).to_sec()
            if elapsed < self.config.prestream_duration:
                self.phase = PHASE_PRESTREAM
                self._publish_command_locked()
                self._publish_status_locked(
                    "预发送 %.1f/%.1fs" %
                    (elapsed, self.config.prestream_duration),
                    index=index, target_distance=target_distance)
                return

            if (self.config.require_offboard and
                    self.mavros_state.mode != "OFFBOARD"):
                self.phase = PHASE_WAITING_OFFBOARD
                self._publish_command_locked()
                if self.config.auto_offboard:
                    self._request_mode_locked("OFFBOARD")
                self._publish_status_locked(
                    "等待PX4进入OFFBOARD", index=index,
                    target_distance=target_distance)
                return
            if self.config.require_armed and not self.mavros_state.armed:
                self.phase = PHASE_WAITING_ARM
                self._publish_command_locked()
                if self.config.auto_arm:
                    self._request_arm_locked()
                self._publish_status_locked(
                    "等待无人机解锁", index=index,
                    target_distance=target_distance)
                return

            self._smooth_command_locked(target, desired_yaw, dt)
            self._publish_command_locked()
            arrived, distance, yaw_error = self._handle_arrival_locked(
                index, target, desired_yaw)
            self.phase = PHASE_ARRIVED if arrived else PHASE_ACTIVE
            self._publish_status_locked(
                "已到达并保持" if arrived else "飞向目标",
                index=index, target_distance=distance, yaw_error=yaw_error)

    # ================================ 状态 =================================
    def _publish_status_locked(self, detail, index=None,
                               target_distance=None, yaw_error=None):
        state = self.mavros_state
        offset = self.world_to_local_offset
        text = (
            "Blade PX4 Controller\n"
            "revision: %s\n"
            "enabled: %s\n"
            "phase: %s\n"
            "coordinate: %s\n"
            "target index: %s\n"
            "point pairs: %d\n"
            "PX4 connected/armed/mode: %s / %s / %s\n"
            "world->local offset: %s\n"
            "target distance: %s\n"
            "yaw error: %s\n"
            "speed actual/mission/setpoint: %s / %s / %.2fm/s\n"
            "detail: %s" %
            (REVISION, self.enabled, self.phase,
             self.config.coordinate_mode,
             "--" if index is None else str(index),
             len(self.flight_points),
             False if state is None else state.connected,
             False if state is None else state.armed,
             "--" if state is None else state.mode,
             ("--" if offset is None else
              "[%.3f, %.3f, %.3f]m" % tuple(offset)),
             ("--" if target_distance is None else
              "%.3fm" % target_distance),
             ("--" if yaw_error is None else
              "%.1fdeg" % math.degrees(yaw_error)),
             ("--" if self.filtered_actual_speed is None else
              "%.2fm/s" % self.filtered_actual_speed),
             ("--" if self.active_speed is None else
              "%.2fm/s" % self.active_speed),
             self.effective_setpoint_speed,
             detail))
        self.status_pub.publish(String(data=text))
        rospy.loginfo_throttle(1.0, "[PX4_BLADE] %s", text)

    def _shutdown(self):
        with self.lock:
            if self.enabled or self.command_pub is not None:
                self._disable_locked("节点退出", request_mode=True)
                self._release_command_publisher_locked()


def main():
    rospy.init_node("blade_flight_point_px4_controller")
    BladeFlightPointPX4Controller()
    rospy.spin()


if __name__ == "__main__":
    main()
