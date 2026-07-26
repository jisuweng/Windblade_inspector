#!/usr/bin/env python3
"""完整展开、可直接阅读和编辑的三阶段叶片检测流水线。

本文件内嵌三个可独立运行的处理阶段，不导入项目中的源模块：

1. blade_hub_front_detector.py
2. fermat_hub_optimizer.py
3. blade_rest_angle_estimator.py

每段源码都保留独立命名空间，避免同名常量、函数和全局变量互相覆盖。
Fermat 与停机角阶段只保留论文算法的运行实现，不再包含历史兼容路径。
"""

import rospy


# =============================================================================
# 展开源码 1/3：blade_hub_front_detector.py
# =============================================================================
_BLADE_HUB_FRONT_DETECTOR_SOURCE = r'''
#!/usr/bin/env python3
"""三叶片轮毂正对位置检测（ROS1 / Noetic，单文件实现）。

运行：
  chmod +x blade_hub_front_detector.py
  rosrun fans_move blade_hub_front_detector.py

输入：~input_cloud_topic (sensor_msgs/PointCloud2，默认 /wtb/cloud_without_tower)
      ~odometry_topic  (nav_msgs/Odometry，默认 /wtb/odom)
      ~climb_stop_topic (std_msgs/Bool，默认 /wtb/climb/stop；收到 true 后开始叶片估计)
输出：/blade_cluster_cloud      彩色聚类点云（RViz: PointCloud2）
      /blade_detection_markers  中心、叶片轴、法向和平面（RViz: MarkerArray）
      /blade_detection_status   单独的状态文字（RViz: Marker，可独立开关）
      /blade_pose_aligned       是否稳定正对（std_msgs/Bool）
      /blade_pose_confidence    置信度 0..1（std_msgs/Float32）
      /blade_pose_status        可读诊断（std_msgs/String）
      /rotor_plane_point       转子平面参考点（PointStamped，不代表轮毂）
      /wtb/blade_inspection/coarse_geometry_ready  粗几何是否就绪（Bool）

坐标说明：若点云在 map 等世界坐标系，节点使用里程计位置计算视线；若点云
在相机坐标系且无法取得同坐标系里程计，则认为相机位于原点。可用
~sensor_at_origin:=true 强制使用原点。轮毂中心、风机平面和叶片方向默认
默认完全从实时点云估计轮毂，不读取任何 /tower/* 数据，也不接受人工
轮毂坐标或固定轮毂半径先验。
"""

import math
import struct
import time
import copy

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from geometry_msgs.msg import Point, PointStamped, Vector3, Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Float32, String
from visualization_msgs.msg import Marker, MarkerArray

try:
    from scipy.spatial import cKDTree
except ImportError:
    cKDTree = None


TAU = 2.0 * math.pi
BLADE_COLORS = ((0.95, 0.12, 0.12), (0.12, 0.90, 0.20), (0.12, 0.35, 1.0))
GREY = (0.32, 0.32, 0.32)
HUB_COLOR = (1.0, 0.75, 0.05)

# 拟合结果收敛/重新激活阈值。连续稳定后锁定输出，
# 任意一项相对锁定结果超限时立即解锁并更新。
FIT_NORMAL_THRESHOLD_DEG = 3.0
FIT_PLANE_THRESHOLD_M = 0.10
FIT_HUB_THRESHOLD_M = 0.10
FIT_STABLE_FRAME_NUM = 5

# 三叶片等权平面二次估计参数。
PLANE_REFINE_TRIM_PERCENTILE = 80.0
PLANE_REFINE_ITERATIONS = 2
PLANE_REFINE_MAX_NORMAL_CHANGE_DEG = 8.0
PLANE_RANSAC_ITERATIONS = 180
PLANE_RANSAC_DISTANCE_M = 0.35
PLANE_RANSAC_MIN_INLIER_RATIO = 0.20
PLANE_RANSAC_MAX_VIEW_ANGLE_DEG = 20.0
PLANE_RANSAC_MAX_HUB_DISTANCE_M = 0.60
ROTOR_PLANE_HALF_THICKNESS_M = 1.2
# 最终叶片标签必须贴近转子平面。该阈值独立于前面的宽松点云裁剪，
# 超限点无条件标记为背景，防止塔筒因叶片点数保护逻辑被保留下来。
BLADE_FINAL_PLANE_DISTANCE_M = 0.45
BLADE_CORRIDOR_MAD_SCALE = 3.5
BLADE_CORRIDOR_MIN_WIDTH_M = 0.35
BLADE_CORRIDOR_MAX_WIDTH_M = 2.50

# Hub先由三片叶片都可见的公共根部区间估计，再由通过圆周覆盖验证的
# 轮毂外缘圆修正。旧值0.15m小于实际轴线表面偏差，会把正确圆心拒绝。
COMMON_ROOT_PERCENTILE = 65.0
HUB_CIRCLE_MAX_CORRECTION_M = 4.0
HUB_CIRCLE_FAMILY_DISTANCE_M = 0.75
HUB_CIRCLE_MIN_OBSERVATIONS = 12
HUB_CIRCLE_MIN_FAMILY_HITS = 8
HUB_CIRCLE_MAX_FAMILY_STD_M = 0.25
HUB_CIRCLE_DOMINANCE_RATIO = 1.50
HUB_CIRCLE_HISTORY_SIZE = 30

def clamp(x, lo=0.0, hi=1.0):
    return max(lo, min(hi, float(x)))


def unit(v):
    n = float(np.linalg.norm(v))
    return v / n if n > 1.0e-9 else np.zeros_like(v)


def point(v):
    return Point(float(v[0]), float(v[1]), float(v[2]))


def angular_distance(a, b):
    return abs((a - b + math.pi) % TAU - math.pi)


class BladeHubFrontDetector:
    def __init__(self):
        # I/O
        self.cloud_topic = rospy.get_param("~input_cloud_topic", "/wtb/cloud_without_tower")
        self.odom_topic = rospy.get_param("~odometry_topic", "/wtb/odom")
        self.require_climb_stop = bool(rospy.get_param("~require_climb_stop", True))
        self.climb_stop_topic = rospy.get_param("~climb_stop_topic", "/wtb/climb/stop")
        self.target_min_confidence = clamp(rospy.get_param("~target_min_confidence", 0.55))
        self.sensor_at_origin = bool(rospy.get_param("~sensor_at_origin", False))

        # 点云预处理。
        self.min_range = float(rospy.get_param("~min_range", 0.3))
        self.max_range = float(rospy.get_param("~max_range", 150.0))
        # 自体回波过滤。点云已经位于 map 系，必须先减去无人机位置，并用
        # 里程计姿态转回 base_link 后再套机体包围盒。
        self.self_filter_radius = float(rospy.get_param("~self_filter_radius", 1.5))
        self.body_half_x = float(rospy.get_param("~body_half_x", 1.2))
        self.body_half_y = float(rospy.get_param("~body_half_y", 1.2))
        self.body_half_z = float(rospy.get_param("~body_half_z", 0.7))
        self.voxel_size = float(rospy.get_param("~voxel_size", 0.25))
        self.max_points = int(rospy.get_param("~max_points", 18000))
        self.outlier_radius = float(rospy.get_param("~outlier_radius", 0.9))
        self.outlier_min_neighbors = int(rospy.get_param("~outlier_min_neighbors", 2))

        # 三叶片分割与几何阈值。
        self.hub_ratio = float(rospy.get_param("~hub_radius_ratio", 0.10))
        self.min_blade_points = int(rospy.get_param("~min_blade_points", 8))
        # 塔筒通常位于某个叶片方向之间；过宽的扇区会把塔筒边缘吸入叶片。
        self.max_angular_residual = float(rospy.get_param("~cluster_angle_width_deg", 28.0))
        self.angle_tol = float(rospy.get_param("~angle_tolerance_deg", 18.0))
        self.axis_tol = float(rospy.get_param("~axis_convergence_tolerance", 2.5))
        # 风机叶片本身较宽，且激光只能扫到若干横向条带，不能用传统细长线段
        # 的阈值（2~3）硬过滤。细长比主要参与评分，默认只排除近似圆团。
        self.min_elongation = float(rospy.get_param("~min_blade_elongation", 1.03))
        self.max_normal_angle = float(rospy.get_param("~max_normal_view_angle_deg", 15.0))
        self.max_lateral_angle = float(rospy.get_param("~max_lateral_angle_deg", 12.0))
        # 轮毂自估计采用三叶片等权拟合，避免某片点数过多时拉偏中心。
        self.center_refine_iterations = max(1, int(rospy.get_param("~center_refine_iterations", 3)))
        self.radial_balance_bins = max(3, int(rospy.get_param("~radial_balance_bins", 12)))
        self.points_per_radial_bin = max(3, int(rospy.get_param("~points_per_radial_bin", 24)))
        self.max_center_step = max(0.1, float(rospy.get_param("~max_center_step", 3.0)))
        # Hub稳定由后续连续帧几何收敛机制负责。默认不再做指数
        # 平滑，避免几何中心已经修正后显示Hub仍滞后数帧。
        self.center_smoothing = clamp(rospy.get_param("~center_smoothing", 1.0))
        self.hub_circle_iterations = max(50, int(rospy.get_param("~hub_circle_iterations", 900)))
        self.hub_circle_tolerance = max(0.03, float(rospy.get_param("~hub_circle_tolerance", 0.15)))
        # 搜索范围过大会使三点RANSAC几乎只抽到叶片/塔筒点。轮毂外缘位于
        # 转子半径的内侧，默认只搜索外径尺度的22%。
        self.hub_circle_search_ratio = float(rospy.get_param("~hub_circle_search_ratio", 0.22))
        self.hub_circle_min_inliers = max(12, int(rospy.get_param("~hub_circle_min_inliers", 40)))
        self.enter_frames = max(1, int(rospy.get_param("~stable_enter_frames", 4)))
        self.exit_frames = max(1, int(rospy.get_param("~stable_exit_frames", 3)))
        self.require_same_odom_frame = bool(rospy.get_param(
            "~require_same_odom_frame", True))

        # 几何阈值 — 全部可通过 ROS param 覆盖，换模型时无需改代码。
        self.plane_ransac_distance_m = float(rospy.get_param(
            "~plane_ransac_distance_m", PLANE_RANSAC_DISTANCE_M))
        self.plane_ransac_max_hub_distance_m = float(rospy.get_param(
            "~plane_ransac_max_hub_distance_m", PLANE_RANSAC_MAX_HUB_DISTANCE_M))
        self.plane_ransac_min_inlier_ratio = float(rospy.get_param(
            "~plane_ransac_min_inlier_ratio", PLANE_RANSAC_MIN_INLIER_RATIO))
        self.rotor_plane_half_thickness_m = float(rospy.get_param(
            "~rotor_plane_half_thickness_m", ROTOR_PLANE_HALF_THICKNESS_M))
        self.blade_final_plane_distance_m = float(rospy.get_param(
            "~blade_final_plane_distance_m", BLADE_FINAL_PLANE_DISTANCE_M))
        self.blade_corridor_mad_scale = float(rospy.get_param(
            "~blade_corridor_mad_scale", BLADE_CORRIDOR_MAD_SCALE))
        self.blade_corridor_min_width_m = float(rospy.get_param(
            "~blade_corridor_min_width_m", BLADE_CORRIDOR_MIN_WIDTH_M))
        self.blade_corridor_max_width_m = float(rospy.get_param(
            "~blade_corridor_max_width_m", BLADE_CORRIDOR_MAX_WIDTH_M))
        self.hub_circle_max_correction_m = float(rospy.get_param(
            "~hub_circle_max_correction_m", HUB_CIRCLE_MAX_CORRECTION_M))
        # 自适应几何尺度：启用后基于点云局部间距自动缩放平面/叶片阈值。
        self.auto_geometry_scale = bool(rospy.get_param("~auto_geometry_scale", True))
        self._estimated_point_spacing = None

        self.frame_id = "map"
        self.drone_position = None
        self.drone_rotation = None       # base_link -> cloud/world frame
        self.drone_frame = ""
        self.good_frames = 0
        self.bad_frames = 0
        self.aligned = False
        self.inspection_enabled = not self.require_climb_stop
        self.rng = np.random.RandomState(7)
        self.last_estimated_hub = None
        # 世界坐标系中的最后有效轮毂圆心。单帧RANSAC失败时继续使用它，
        # 不能退回容易偏移的三叶片轴线交点。
        self.last_valid_circle_hub = None
        # 初始阶段保存多个候选圆族，避免最先出现的错误圆直接锁定。
        self.circle_families = []

        # 时间连续性状态：只用于粗拟合阶段的多帧确认。首个合格结果会被
        # 永久冻结，Fermat 会话内不能由新的前端候选替换法向或平面。
        self.previous_fit = None
        self.locked_fit = None
        self.fit_stable_count = 0
        self.fit_locked = False
        self.fit_errors = (float("inf"), float("inf"), float("inf"))
        # 一旦首次完整拟合锁定，冻结第一阶段的全部输出。后续点云只触发
        # 重发该快照，既保证RViz绝对稳定，也让下游Fermat继续收到数据。
        self.final_locked_result = None

        self.cloud_pub = rospy.Publisher("/blade_cluster_cloud", PointCloud2, queue_size=1)
        self.marker_pub = rospy.Publisher("/blade_detection_markers", MarkerArray, queue_size=1)
        self.status_marker_pub = rospy.Publisher("/blade_detection_status", Marker, queue_size=1)
        self.bool_pub = rospy.Publisher("/blade_pose_aligned", Bool, queue_size=1)
        self.conf_pub = rospy.Publisher("/blade_pose_confidence", Float32, queue_size=1)
        self.status_pub = rospy.Publisher("/blade_pose_status", String, queue_size=1)
        self.normal_pub = rospy.Publisher("/rotor_normal", Vector3Stamped, queue_size=1)
        self.plane_point_pub = rospy.Publisher(
            "/rotor_plane_point", PointStamped, queue_size=1)
        # 第一阶段只发布粗几何就绪信号。面向控制器的目标由 Fermat
        # 外层迭代统一生成，避免两个阶段争用同一控制目标。
        self.coarse_geometry_ready_pub = rospy.Publisher(
            "/wtb/blade_inspection/coarse_geometry_ready", Bool,
            queue_size=1, latch=True)
        rospy.Subscriber(self.odom_topic, Odometry, self._odom_cb, queue_size=1)
        rospy.Subscriber(self.climb_stop_topic, Bool, self._climb_stop_cb, queue_size=1)
        rospy.Subscriber(self.cloud_topic, PointCloud2, self._cloud_cb, queue_size=1,
                         buff_size=8 * 1024 * 1024)
        rospy.loginfo("blade_hub_front_detector: cloud=%s odom=%s stop=%s", self.cloud_topic,
                      self.odom_topic, self.climb_stop_topic)

    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        position = np.array((p.x, p.y, p.z), dtype=np.float64)
        q = msg.pose.pose.orientation
        qn = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        frame = str(msg.header.frame_id or "").lstrip("/")
        if (not frame or not np.all(np.isfinite(position)) or
                not math.isfinite(qn) or qn <= 1.0e-9):
            rospy.logerr_throttle(1.0, "ignoring invalid blade-detector odometry")
            return
        self.drone_position = position
        x, y, z, w = q.x/qn, q.y/qn, q.z/qn, q.w/qn
        self.drone_rotation = np.array((
            (1.0-2.0*(y*y+z*z), 2.0*(x*y-z*w),     2.0*(x*z+y*w)),
            (2.0*(x*y+z*w),     1.0-2.0*(x*x+z*z), 2.0*(y*z-x*w)),
            (2.0*(x*z-y*w),     2.0*(y*z+x*w),     1.0-2.0*(x*x+y*y)),
        ), dtype=np.float64)
        self.drone_frame = frame

    def _climb_stop_cb(self, msg):
        if self.require_climb_stop and msg.data and not self.inspection_enabled:
            self.inspection_enabled = True
            rospy.loginfo("climb stop received; enabling coarse blade geometry estimation")

    def _cloud_cb(self, msg):
        started = time.time()
        if self.final_locked_result is None:
            self.frame_id = msg.header.frame_id or self.frame_id
        if not self.inspection_enabled:
            self.coarse_geometry_ready_pub.publish(Bool(data=False))
            rospy.loginfo_throttle(2.0, "waiting for climb stop on %s before blade inspection",
                                   self.climb_stop_topic)
            return
        if self.final_locked_result is not None:
            self._publish(self.final_locked_result, msg.header)
            rospy.loginfo_throttle(
                2.0, "blade detector HARD LOCKED: re-publishing frozen result")
            return
        try:
            pts = np.asarray(list(pc2.read_points(msg, field_names=("x", "y", "z"),
                                                  skip_nans=True)), dtype=np.float64)
            if pts.size == 0:
                self._failure("点云为空", msg.header)
                return
            pts = pts.reshape((-1, 3))
            finite = np.all(np.isfinite(pts), axis=1)
            pts = pts[finite]
            pts = self._filter_sensor_range_and_body(pts)
            if len(pts) < self.min_blade_points * 3:
                self._failure("有效点太少", msg.header)
                return
            pts = self._voxel(pts)
            pts = self._limit_points(pts)
            pts = self._remove_outliers(pts)
            result = self._detect(pts)
            result = self._apply_fit_convergence(result)
            if result.get("fit_locked", False):
                self.final_locked_result = copy.deepcopy(result)
                rospy.loginfo("blade detector HARD LOCK engaged; future cloud fits disabled")
            self._publish(result, msg.header)
            rospy.loginfo_throttle(
                2.0, "blade detector: n=%d blades=%d aligned=%s conf=%.2f dt=%dms",
                len(pts), result["blade_count"], self.aligned, result["confidence"],
                int(1000.0 * (time.time() - started)))
        except Exception as exc:  # ROS 节点不能因一帧坏数据退出
            rospy.logwarn_throttle(2.0, "blade detector frame failed: %s", str(exc))
            self._failure("处理异常: %s" % str(exc)[:80], msg.header)

    def _estimate_point_spacing(self, pts, sample_size=800):
        """从输入点云估计局部点间距（米），用于自适应缩放几何阈值。"""
        if len(pts) < sample_size:
            return None
        subset = pts[self.rng.choice(len(pts), min(sample_size, len(pts)),
                                     replace=False)]
        tree = cKDTree(subset)
        distances, _ = tree.query(subset, k=min(11, len(subset)),
                                  workers=-1)
        # 最近邻是自己（距离0），取 k=1 的下一近邻。
        nn_dist = distances[:, 1] if distances.shape[1] > 1 else distances[:, 0]
        valid = nn_dist[np.isfinite(nn_dist) & (nn_dist > 0.0)]
        if len(valid) < 20:
            return None
        return float(np.median(valid))

    def _auto_scale_thresholds(self, pts):
        """基于当前点云自适应调整几何阈值，同时保留手动覆盖的优先级。"""
        spacing = self._estimate_point_spacing(pts)
        self._estimated_point_spacing = spacing
        if spacing is None or spacing <= 0.0:
            return False
        # 参考间距假设为 0.08m（典型 Livox Mid-360 在 15m 处的间距）。
        ref_spacing = 0.08
        scale = clamp(spacing / ref_spacing, 0.5, 4.0)

        # 不覆盖用户显式通过 ROS param 设置的值。param 与默认值一致
        # 意味着用户没有手动指定，此时允许自适应缩放。
        param_defaults = {
            "plane_ransac_distance_m": PLANE_RANSAC_DISTANCE_M,
            "rotor_plane_half_thickness_m": ROTOR_PLANE_HALF_THICKNESS_M,
            "blade_final_plane_distance_m": BLADE_FINAL_PLANE_DISTANCE_M,
            "blade_corridor_min_width_m": BLADE_CORRIDOR_MIN_WIDTH_M,
            "blade_corridor_max_width_m": BLADE_CORRIDOR_MAX_WIDTH_M,
        }
        for attr, default in param_defaults.items():
            current = getattr(self, attr)
            if abs(current - default) < 1.0e-9:
                setattr(self, attr, default * scale)

        rospy.loginfo_throttle(
            5.0, "auto geometry scale: spacing=%.4fm scale=%.2f "
            "plane_ransac=%.3fm half_thickness=%.3fm corridor_width=[%.3f, %.3f]m",
            spacing, scale,
            self.plane_ransac_distance_m, self.rotor_plane_half_thickness_m,
            self.blade_corridor_min_width_m, self.blade_corridor_max_width_m)
        return True

    def _voxel(self, pts):
        if self.voxel_size <= 0.0 or len(pts) < 100:
            return pts
        keys = np.floor(pts / self.voxel_size).astype(np.int64)
        _, indices = np.unique(keys, axis=0, return_index=True)
        return pts[np.sort(indices)]

    def _filter_sensor_range_and_body(self, pts):
        """按传感器距离过滤，并在 base_link 坐标系删除无人机自体点。"""
        sensor, sensor_known = self._sensor_position()
        if not sensor_known:
            # 没有同坐标系位姿时，不能把 map 原点误当成雷达位置。
            return pts

        relative = pts - sensor
        ranges = np.linalg.norm(relative, axis=1)
        keep = (ranges >= self.min_range) & (ranges <= self.max_range)
        if self.self_filter_radius > 0.0:
            keep &= ranges > self.self_filter_radius

        # 里程计位置按 base_link 原点处理。旋转矩阵不可用（例如传感器坐标系
        # 原点模式）时，relative 本身就是可用的局部坐标。
        local = relative.dot(self.drone_rotation) if self.drone_rotation is not None else relative
        if self.body_half_x > 0.0 and self.body_half_y > 0.0 and self.body_half_z > 0.0:
            inside_body = ((np.abs(local[:, 0]) <= self.body_half_x) &
                           (np.abs(local[:, 1]) <= self.body_half_y) &
                           (np.abs(local[:, 2]) <= self.body_half_z))
            keep &= ~inside_body
        return pts[keep]

    def _limit_points(self, pts):
        if len(pts) <= self.max_points:
            return pts
        return pts[self.rng.choice(len(pts), self.max_points, replace=False)]

    def _remove_outliers(self, pts):
        if cKDTree is None or self.outlier_radius <= 0.0 or len(pts) < 50:
            return pts
        tree = cKDTree(pts)
        counts = tree.query_ball_point(pts, self.outlier_radius, return_length=True)
        keep = np.asarray(counts) >= self.outlier_min_neighbors
        return pts[keep] if np.count_nonzero(keep) >= self.min_blade_points * 3 else pts

    def _initial_plane(self, pts, hub):
        """RANSAC估计初始转子平面，失败时回退到原PCA方法。"""
        fallback_center = hub if hub is not None else np.median(pts, axis=0)
        selected = pts
        best_inliers = None
        sensor, sensor_known = self._sensor_position()
        expected_view = unit(sensor - fallback_center) if sensor_known else None
        min_view_cos = math.cos(math.radians(PLANE_RANSAC_MAX_VIEW_ANGLE_DEG))
        if len(pts) >= 3:
            for _ in range(PLANE_RANSAC_ITERATIONS):
                ids = self.rng.choice(len(pts), 3, replace=False)
                a, b, c = pts[ids]
                candidate_normal = unit(np.cross(b - a, c - a))
                if np.linalg.norm(candidate_normal) < 0.5:
                    continue
                # 转子平面法向应大致朝向雷达，拒绝塔筒侧面等错误平面。
                if (expected_view is not None and
                        abs(float(np.dot(candidate_normal, expected_view))) <
                        min_view_cos):
                    continue
                # 已有稳定Hub时，转子平面必须经过Hub附近。塔筒侧面即使
                # 内点很多，只要平面偏离Hub就不能成为转子平面。
                if (hub is not None and
                        abs(float(np.dot(hub - a, candidate_normal))) >
                        self.plane_ransac_max_hub_distance_m):
                    continue
                inliers = np.abs((pts - a).dot(candidate_normal)) <= \
                    self.plane_ransac_distance_m
                if best_inliers is None or np.count_nonzero(inliers) > \
                        np.count_nonzero(best_inliers):
                    best_inliers = inliers
        if (best_inliers is not None and
                np.count_nonzero(best_inliers) >=
                max(self.min_blade_points * 3,
                    int(self.plane_ransac_min_inlier_ratio * len(pts)))):
            selected = pts[best_inliers]

        center = hub if hub is not None else np.median(selected, axis=0)
        q = selected - center
        cov = np.dot(q.T, q) / max(1, len(q) - 1)
        values, vectors = np.linalg.eigh(cov)
        order = np.argsort(values)
        normal = unit(vectors[:, order[0]])
        u = unit(vectors[:, order[2]])
        v = unit(np.cross(normal, u))
        rospy.loginfo_throttle(
            2.0, "initial plane RANSAC: inliers=%d/%d",
            len(selected), len(pts))
        return center, u, v, normal

    def _estimate_center_2d(self, xy):
        # 中位数和包围盒中心的折中，比单纯均值更不受某一叶片缺点影响。
        med = np.median(xy, axis=0)
        lo, hi = np.percentile(xy, (2, 98), axis=0)
        return 0.55 * med + 0.45 * (lo + hi) * 0.5

    def _phase_cluster(self, xy, center):
        delta = xy - center
        radius = np.linalg.norm(delta, axis=1)
        outer_scale = max(float(np.percentile(radius, 95)), 1.0e-6)
        hub_r = self.hub_ratio * outer_scale
        outer = radius > hub_r
        theta = np.arctan2(delta[:, 1], delta[:, 0])
        # 扫描 0..120° 模板相位。三组分别计算平均残差再等权相加，避免
        # 点数最多的叶片主导模板方向。
        best_phase, best_cost = 0.0, float("inf")
        scan = np.linspace(0.0, TAU / 3.0, 181, endpoint=False)
        weights = np.clip(radius / outer_scale, 0.15, 1.0)
        for phase in scan:
            residual = ((theta - phase + math.pi / 3.0) % (TAU / 3.0)) - math.pi / 3.0
            candidate = np.mod(np.rint((theta - phase) / (TAU / 3.0)).astype(np.int64), 3)
            group_costs = []
            clipped = np.minimum(residual ** 2, math.radians(45.0) ** 2)
            for k in range(3):
                group = outer & (candidate == k)
                if np.any(group):
                    group_costs.append(float(np.average(clipped[group], weights=weights[group])))
            cost = float(np.mean(group_costs)) if len(group_costs) == 3 else float("inf")
            if cost < best_cost:
                best_phase, best_cost = phase, cost
        dirs = np.array([best_phase + k * TAU / 3.0 for k in range(3)])
        residuals = np.column_stack([[angular_distance(t, d) for t in theta] for d in dirs])
        labels = np.argmin(residuals, axis=1)
        nearest = residuals[np.arange(len(xy)), labels]
        labels[(~outer) | (nearest > math.radians(self.max_angular_residual))] = -1
        return labels, hub_r

    def _fit_blade(self, xy, indices, center):
        q = xy[indices]
        rel = q - center
        # 远端点决定径向角，PCA 决定细长程度；两者都参与可信度。
        radii = np.linalg.norm(rel, axis=1)
        far = rel[radii >= np.percentile(radii, 55)]
        direction = unit(np.mean(far, axis=0))
        cov = np.cov(q.T)
        values, vectors = np.linalg.eigh(cov)
        principal = unit(vectors[:, np.argmax(values)])
        if np.dot(principal, direction) < 0.0:
            principal = -principal
        # 径向方向比弯曲叶片的全局 PCA 更稳定，但用 PCA 检查形状。
        direction = unit(0.7 * direction + 0.3 * principal)
        elongation = math.sqrt(max(values[-1], 1.0e-9) / max(values[0], 1.0e-9))
        axis_dist = np.abs((q[:, 0] - center[0]) * direction[1] -
                           (q[:, 1] - center[1]) * direction[0])
        return direction, float(elongation), float(np.median(axis_dist)), float(np.median(radii))

    def _line_intersection_center(self, centers, directions, fallback):
        # min sum ||(I-dd') (x-p)||^2
        a = np.zeros((2, 2)); b = np.zeros(2)
        for p, d in zip(centers, directions):
            n = np.array((-d[1], d[0]))
            a += np.outer(n, n)
            b += np.outer(n, n).dot(p)
        try:
            x = np.linalg.solve(a, b)
            return x if np.all(np.isfinite(x)) else fallback
        except np.linalg.LinAlgError:
            return fallback

    def _constrained_120_center(self, axes, fallback):
        """将三条单侧表面轴的方向约束为精确120°后等权求交。

        雷达只观测叶片单侧时，三条独立PCA轴容易各自偏转。这里保留
        每条轴经过的鲁棒代表点，但用三条方向的圆周平均相位构造
        精确120°方向，从而避免误差直接累积到Hub。
        """
        if len(axes) != 3:
            return fallback
        phase_vectors = []
        for k, (_, direction) in enumerate(axes):
            angle = math.atan2(direction[1], direction[0]) - k * TAU / 3.0
            phase_vectors.append(np.array((math.cos(angle), math.sin(angle))))
        phase_vector = np.sum(phase_vectors, axis=0)
        if np.linalg.norm(phase_vector) < 1.0e-6:
            return fallback
        phase = math.atan2(phase_vector[1], phase_vector[0])
        constrained = [np.array((math.cos(phase + k * TAU / 3.0),
                                 math.sin(phase + k * TAU / 3.0)))
                       for k in range(3)]
        centers = [axis[0] for axis in axes]
        return self._line_intersection_center(centers, constrained, fallback)

    def _balanced_blade_indices(self, xy, indices, center):
        """每个径向区间等量取点，使各叶片和各半径段拥有相近权重。"""
        if len(indices) <= self.radial_balance_bins * self.points_per_radial_bin:
            return indices
        radii = np.linalg.norm(xy[indices] - center, axis=1)
        lo, hi = float(np.min(radii)), float(np.max(radii))
        if hi - lo < 1.0e-6:
            return indices[:self.points_per_radial_bin]
        edges = np.linspace(lo, hi + 1.0e-9, self.radial_balance_bins + 1)
        selected = []
        for b in range(self.radial_balance_bins):
            local = indices[(radii >= edges[b]) & (radii < edges[b + 1])]
            if len(local) > self.points_per_radial_bin:
                # 均匀取序号而非随机取样，保证帧间结果可重复。
                take = np.linspace(0, len(local) - 1, self.points_per_radial_bin).astype(np.int64)
                local = local[take]
            selected.extend(local.tolist())
        return np.asarray(selected, dtype=np.int64)

    def _robust_blade_axis(self, xy, indices, center):
        """由叶片各长度段的横向中点拟合中心轴。

        不能直接对全部回波做PCA：雷达只看到叶片一侧时，点密度较大的
        边缘会把PCA轴和轴上一点一起拉偏。先按纵向位置分段，每段用横向
        10/90分位边界的中点代表叶片中心，各段等权后再拟合直线。
        """
        ids = self._balanced_blade_indices(xy, indices, center)
        q = xy[ids]
        if len(q) < self.min_blade_points:
            return None, None

        # 初始方向只用于建立纵横坐标，最终轴由分段中心点重新估计。
        centroid0 = np.median(q, axis=0)
        values0, vectors0 = np.linalg.eigh(np.cov(q.T))
        direction0 = unit(vectors0[:, np.argmax(values0)])
        outward0 = np.mean(q - center, axis=0)
        if np.dot(direction0, outward0) < 0.0:
            direction0 = -direction0
        transverse0 = np.array((-direction0[1], direction0[0]))
        longitudinal = (q - centroid0).dot(direction0)
        transverse = (q - centroid0).dot(transverse0)

        # 用分位数边界而不是极值，避免离群点改变横向中点。
        bin_count = min(10, max(4, len(q) // max(self.min_blade_points, 8)))
        lo_s, hi_s = np.percentile(longitudinal, (3.0, 97.0))
        centerline_points = []
        if hi_s - lo_s > 1.0e-6:
            edges = np.linspace(lo_s, hi_s + 1.0e-9, bin_count + 1)
            for b in range(bin_count):
                mask = ((longitudinal >= edges[b]) &
                        (longitudinal < edges[b + 1]))
                if np.count_nonzero(mask) < 4:
                    continue
                s_mid = float(np.median(longitudinal[mask]))
                t_lo, t_hi = np.percentile(transverse[mask], (10.0, 90.0))
                t_mid = 0.5 * float(t_lo + t_hi)
                centerline_points.append(
                    centroid0 + s_mid * direction0 + t_mid * transverse0)

        if len(centerline_points) >= 4:
            line_q = np.asarray(centerline_points, dtype=np.float64)
        else:
            # 点太少时保留原鲁棒PCA路径，避免丢失叶片。
            line_q = q

        q = line_q
        for _ in range(2):
            centroid = np.median(q, axis=0)
            cov = np.cov(q.T)
            values, vectors = np.linalg.eigh(cov)
            direction = unit(vectors[:, np.argmax(values)])
            outward = np.mean(q - center, axis=0)
            if np.dot(direction, outward) < 0.0:
                direction = -direction
            normal = np.array((-direction[1], direction[0]))
            residual = np.abs((q - centroid).dot(normal))
            limit = max(float(np.percentile(residual, 80)), 0.08)
            trimmed = q[residual <= limit]
            if len(trimmed) < self.min_blade_points or len(trimmed) == len(q):
                break
            q = trimmed
        return np.median(q, axis=0), direction

    def _common_root_blade_axes(self, xy, labels, center, hub_radius):
        """使用三片叶片的公共根部半径范围、相同点数拟合三条轴。"""
        raw_groups = []
        outer_limits = []
        radii_all = np.linalg.norm(xy - center, axis=1)
        for k in range(3):
            ids = np.flatnonzero(labels == k)
            if len(ids) < self.min_blade_points:
                return None
            radii = radii_all[ids]
            outer = float(np.percentile(radii, COMMON_ROOT_PERCENTILE))
            if outer <= hub_radius:
                return None
            raw_groups.append(ids)
            outer_limits.append(outer)

        # 最短叶片决定三片共同参与拟合的最大半径。
        common_outer = min(outer_limits)
        groups = []
        for ids in raw_groups:
            root_ids = ids[(radii_all[ids] > hub_radius) &
                           (radii_all[ids] <= common_outer)]
            if len(root_ids) < self.min_blade_points:
                return None
            root_ids = self._balanced_blade_indices(xy, root_ids, center)
            if len(root_ids) < self.min_blade_points:
                return None
            groups.append(root_ids)

        # 三片叶片使用完全相同的点数，进一步消除密度差异。
        equal_count = min(len(ids) for ids in groups)
        axes = []
        for ids in groups:
            if len(ids) > equal_count:
                take = np.linspace(0, len(ids) - 1, equal_count).astype(np.int64)
                ids = ids[take]
            axis_point, direction = self._robust_blade_axis(xy, ids, center)
            if axis_point is None:
                return None
            axes.append((axis_point, direction))
        return axes

    def _refine_plane_from_blades(self, pts, xy, labels, center2,
                                  reference_normal, reference_u):
        """仅使用三片叶片的径向均衡点二次估计转子平面。

        每片叶片取相同数量的点，避免高密度叶片或被某个角度簇
        吸收的塔筒点主导协方差。每轮再按平面残差修剪异常点。
        """
        groups = []
        for k in range(3):
            ids = np.flatnonzero(labels == k)
            if len(ids) < self.min_blade_points:
                return None
            ids = self._balanced_blade_indices(xy, ids, center2)
            if len(ids) < self.min_blade_points:
                return None
            groups.append(ids)

        for _ in range(PLANE_REFINE_ITERATIONS):
            equal_count = min(len(ids) for ids in groups)
            if equal_count < self.min_blade_points:
                return None
            equal_groups = []
            for ids in groups:
                if len(ids) > equal_count:
                    take = np.linspace(0, len(ids) - 1, equal_count).astype(np.int64)
                    ids = ids[take]
                equal_groups.append(ids)

            selected_ids = np.concatenate(equal_groups)
            selected = pts[selected_ids]
            plane_center = np.median(selected, axis=0)
            q = selected - plane_center
            covariance = np.dot(q.T, q) / max(1, len(q) - 1)
            values, vectors = np.linalg.eigh(covariance)
            normal = unit(vectors[:, np.argmin(values)])

            # 各叶片分别修剪，修剪后下一轮仍保持三片等权。
            trimmed_groups = []
            for ids in equal_groups:
                residual = np.abs((pts[ids] - plane_center).dot(normal))
                limit = max(float(np.percentile(
                    residual, PLANE_REFINE_TRIM_PERCENTILE)), 0.08)
                kept = ids[residual <= limit]
                if len(kept) < self.min_blade_points:
                    return None
                trimmed_groups.append(kept)
            groups = trimmed_groups

        if np.dot(normal, reference_normal) < 0.0:
            normal = -normal
        normal_change = math.degrees(math.acos(clamp(
            abs(float(np.dot(normal, reference_normal))), -1.0, 1.0)))
        if normal_change > PLANE_REFINE_MAX_NORMAL_CHANGE_DEG:
            rospy.logwarn_throttle(
                2.0, "reject refined plane: normal change %.2fdeg > %.2fdeg",
                normal_change, PLANE_REFINE_MAX_NORMAL_CHANGE_DEG)
            return None
        # 将旧平面的u轴投影到新平面，避免帧间基向量突然旋转。
        u = reference_u - np.dot(reference_u, normal) * normal
        if np.linalg.norm(u) < 1.0e-6:
            u = vectors[:, np.argmax(values)]
        u = unit(u)
        v = unit(np.cross(normal, u))
        return plane_center, u, v, normal

    def _filter_blade_corridors(self, xy, labels, center2):
        """按每片叶片的鲁棒轴线过滤横向离群点。

        塔筒投影可能与某个叶片扇区重合，但通常会偏离该叶片的
        主轴。被拒绝的点标记为-1，在输出点云中显示为灰色。
        """
        filtered = labels.copy()
        for k in range(3):
            ids = np.flatnonzero(labels == k)
            if len(ids) < self.min_blade_points:
                continue
            axis_point, direction = self._robust_blade_axis(xy, ids, center2)
            if axis_point is None:
                continue
            axis_normal = np.array((-direction[1], direction[0]))
            residual = np.abs((xy[ids] - axis_point).dot(axis_normal))
            median = float(np.median(residual))
            mad = float(np.median(np.abs(residual - median)))
            robust_sigma = 1.4826 * mad
            width = median + self.blade_corridor_mad_scale * robust_sigma
            width = min(self.blade_corridor_max_width_m,
                        max(self.blade_corridor_min_width_m, width))
            rejected = ids[residual > width]
            # 防止极端稀疏帧中误删整片叶片。
            if len(ids) - len(rejected) >= self.min_blade_points:
                filtered[rejected] = -1
        return filtered

    def _stabilize_estimated_hub(self, hub):
        if self.last_estimated_hub is None:
            self.last_estimated_hub = hub.copy()
            return hub
        delta = hub - self.last_estimated_hub
        distance = float(np.linalg.norm(delta))
        if distance > self.max_center_step:
            hub = self.last_estimated_hub + delta * (self.max_center_step / distance)
        hub = ((1.0 - self.center_smoothing) * self.last_estimated_hub +
               self.center_smoothing * hub)
        self.last_estimated_hub = hub.copy()
        return hub

    def _refine_hub_circle(self, xy, seed, outer_scale):
        """在转子平面投影中用RANSAC圆拟合轮毂外缘。

        三叶片轴交点只提供局部搜索种子；最终中心来自轮毂自身的圆形点云，
        因而不依赖塔筒，也不受某片叶片点数和弯曲中心线的直接影响。
        """
        search_r = max(2.0, self.hub_circle_search_ratio * outer_scale)
        local = xy[np.linalg.norm(xy - seed, axis=1) <= search_r]
        if len(local) < self.hub_circle_min_inliers:
            return None, 0
        # 雷达累计点云中叶片点远多于轮毂点。按到粗中心的距离做温和加权，
        # 提高三点同时来自轮毂区域的概率，但不给中心附近单点无限权重。
        local_distance = np.linalg.norm(local - seed, axis=1)
        sample_weights = 1.0 / np.maximum(0.5, local_distance)
        sample_weights /= np.sum(sample_weights)
        # 轮毂比例半径会随叶片可见长度明显变化，不能用它硬限制圆半径。
        # 保留宽范围搜索，再通过内点数和圆周覆盖排除叶片局部弧线。
        min_radius = max(0.4, 0.035 * outer_scale)
        max_radius = max(min_radius + 0.2, 0.18 * outer_scale)
        best_center, best_score = None, -1
        for _ in range(self.hub_circle_iterations):
            ids = self.rng.choice(len(local), 3, replace=False, p=sample_weights)
            a, b, c = local[ids]
            mat = 2.0 * np.array((b - a, c - a))
            if abs(float(np.linalg.det(mat))) < 1.0e-7:
                continue
            rhs = np.array((np.dot(b, b) - np.dot(a, a),
                            np.dot(c, c) - np.dot(a, a)))
            center = np.linalg.solve(mat, rhs)
            radius = float(np.linalg.norm(a - center))
            if radius < min_radius or radius > max_radius:
                continue
            if np.linalg.norm(center - seed) > search_r * 0.8:
                continue
            radial_error = np.abs(np.linalg.norm(local - center, axis=1) - radius)
            inliers = radial_error <= self.hub_circle_tolerance
            count = int(np.count_nonzero(inliers))
            if count < self.hub_circle_min_inliers:
                continue
            # 真正轮毂边缘应覆盖圆周多个方向；叶片边缘形成的局部圆弧会被拒绝。
            angles = np.arctan2(local[inliers, 1] - center[1],
                                local[inliers, 0] - center[0])
            occupied = len(np.unique(np.floor((angles + math.pi) / TAU * 12).astype(np.int64)))
            if occupied < 8:
                continue
            score = count + 3 * occupied
            if score > best_score:
                best_center, best_score = center, score
        if best_center is None:
            rospy.logwarn_throttle(
                2.0, "hub circle not found: local=%d search=%.2fm radius=[%.2f, %.2f]m",
                len(local), search_r, min_radius, max_radius)
            return None, 0
        return best_center, best_score

    def _accumulate_circle_family(self, center3, score):
        """累计轮毂圆候选族，返回达到优势条件的世界坐标圆心。"""
        center3 = np.asarray(center3, dtype=np.float64)
        family_index = None
        family_distance = float("inf")
        for i, family in enumerate(self.circle_families):
            median_center = np.median(np.asarray(family["centers"]), axis=0)
            distance = float(np.linalg.norm(center3 - median_center))
            if distance < family_distance:
                family_index, family_distance = i, distance

        if (family_index is None or
                family_distance > HUB_CIRCLE_FAMILY_DISTANCE_M):
            self.circle_families.append({"centers": [center3.copy()],
                                         "scores": [float(score)]})
        else:
            family = self.circle_families[family_index]
            family["centers"].append(center3.copy())
            family["scores"].append(float(score))
            family["centers"] = family["centers"][-HUB_CIRCLE_HISTORY_SIZE:]
            family["scores"] = family["scores"][-HUB_CIRCLE_HISTORY_SIZE:]

        ranked = []
        for family in self.circle_families:
            centers = np.asarray(family["centers"], dtype=np.float64)
            median_center = np.median(centers, axis=0)
            spread = float(np.sqrt(np.mean(np.sum(
                (centers - median_center) ** 2, axis=1))))
            hits = len(centers)
            accumulated_score = float(np.sum(family["scores"]))
            ranked.append((accumulated_score, hits, spread, median_center))
        ranked.sort(key=lambda item: item[0], reverse=True)

        best_score, best_hits, best_spread, best_center = ranked[0]
        total_observations = sum(item[1] for item in ranked)
        second_score = ranked[1][0] if len(ranked) > 1 else 0.0
        dominance = (float("inf") if second_score <= 1.0e-9 else
                     best_score / second_score)
        rospy.loginfo_throttle(
            1.0, "hub circle families=%d obs=%d best_hits=%d spread=%.3fm dominance=%.2f",
            len(ranked), total_observations, best_hits, best_spread, dominance)
        if (total_observations >= HUB_CIRCLE_MIN_OBSERVATIONS and
                best_hits >= HUB_CIRCLE_MIN_FAMILY_HITS and
                best_spread <= HUB_CIRCLE_MAX_FAMILY_STD_M and
                dominance >= HUB_CIRCLE_DOMINANCE_RATIO):
            return best_center.copy()
        return None

    def _detect(self, pts):
        slab_kept = len(pts)
        # 基于当前点云自适应缩放几何阈值，仅在用户未手动覆盖时生效。
        if self.auto_geometry_scale:
            self._auto_scale_thresholds(pts)
        # 只允许使用前面帧中由轮毂圆族竞争得到的实时估计约束平面；首帧
        # 没有任何轮毂位置先验，完全由当前点云初始化。
        estimated_hub = self.last_valid_circle_hub
        center3, u, v, normal = self._initial_plane(pts, estimated_hub)
        rel = pts - center3
        xy = np.column_stack((rel.dot(u), rel.dot(v)))
        center2 = (np.zeros(2) if estimated_hub is not None else
                   self._estimate_center_2d(xy))

        # 首轮角聚类，然后对三片叶片分别做径向等量采样和鲁棒直线拟合。
        # 三条轴线在求交点时各占相同权重，与每片实际点数无关。
        labels, hub_r = self._phase_cluster(xy, center2)
        # 轮毂位置只由三条独立、径向均衡后的鲁棒叶片轴等权求交得到。
        # 真实叶片宽且弯曲，雷达只看到单侧表面，不能强迫三条点云中心线
        # 精确相差120度；120度约束仅在后面作为识别质量验证。
        for _ in range(self.center_refine_iterations):
            common_axes = self._common_root_blade_axes(
                xy, labels, center2, hub_r)
            if common_axes is None:
                break
            axes = common_axes
            # 同时计算自由三轴交点和120°约束交点。完全强制120°
            # 会在单侧点云下过度修正到另一侧，因此只做有限融合。
            cs = [axis[0] for axis in axes]
            ds = [axis[1] for axis in axes]
            free_center = self._line_intersection_center(cs, ds, center2)
            constrained_center = self._constrained_120_center(axes, free_center)
            axis_angles = sorted(
                math.atan2(direction[1], direction[0]) % TAU
                for direction in ds)
            gaps = [(axis_angles[(i + 1) % 3] - axis_angles[i]) % TAU
                    for i in range(3)]
            mean_spacing_error = float(np.mean(
                [abs(math.degrees(gap) - 120.0) for gap in gaps]))
            constraint_weight = min(0.5, mean_spacing_error / 30.0)
            refined = ((1.0 - constraint_weight) * free_center +
                       constraint_weight * constrained_center)
            rospy.loginfo_throttle(
                2.0, "hub center blend: spacing_error=%.2fdeg constraint_weight=%.2f",
                mean_spacing_error, constraint_weight)
            delta = refined - center2
            distance = float(np.linalg.norm(delta))
            if distance > self.max_center_step:
                refined = center2 + delta * (self.max_center_step / distance)
            moved = float(np.linalg.norm(refined - center2))
            center2 = refined
            labels, hub_r = self._phase_cluster(xy, center2)
            if moved < 0.02:
                break

        # 圆拟合从三条公共根部轴的交点开始，不再使用早期全点云中心。
        circle_seed = center2.copy()
        outer_scale = max(float(np.percentile(np.linalg.norm(xy - circle_seed, axis=1), 95)), 1.0)
        circle_center, circle_score = self._refine_hub_circle(
            xy, circle_seed, outer_scale)
        if (circle_center is not None and
                np.linalg.norm(circle_center - circle_seed) <=
                self.hub_circle_max_correction_m):
            circle_correction = float(np.linalg.norm(circle_center - circle_seed))
            circle_hub3 = center3 + circle_center[0] * u + circle_center[1] * v
            if self.fit_locked and self.last_valid_circle_hub is not None:
                temporal_error = float(np.linalg.norm(
                    circle_hub3 - self.last_valid_circle_hub))
                rospy.loginfo_throttle(
                    2.0, "hub circle frozen after fit lock; candidate delta=%.3fm",
                    temporal_error)
            else:
                selected_hub = self._accumulate_circle_family(
                    circle_hub3, circle_score)
                if selected_hub is not None:
                    self.last_valid_circle_hub = selected_hub
                    rospy.loginfo_throttle(
                        1.0, "select dominant hub circle family: correction=%.3fm",
                        circle_correction)
        elif circle_center is not None:
            rospy.logwarn_throttle(
                2.0, "reject hub circle correction %.3fm > %.3fm",
                np.linalg.norm(circle_center - circle_seed),
                self.hub_circle_max_correction_m)

        # 本帧没有可靠圆时，将上次有效的世界坐标圆心投影到当前平面。
        # 这样平面基向量可以小幅变化，但Hub不会退回有系统偏差的轴交点。
        if self.last_valid_circle_hub is not None:
            last_offset = self.last_valid_circle_hub - center3
            center2 = np.array((np.dot(last_offset, u), np.dot(last_offset, v)))
            labels, hub_r = self._phase_cluster(xy, center2)

        # 在map系做跨帧限速和平滑，再用稳定后的中心完成最终聚类。
        hub_candidate = center3 + center2[0] * u + center2[1] * v
        stable_hub = self._stabilize_estimated_hub(hub_candidate)
        offset3 = stable_hub - center3
        center2 = np.array([np.dot(offset3, u), np.dot(offset3, v)])
        labels, hub_r = self._phase_cluster(xy, center2)

        # 首轮分组已经给出三片叶片候选。用三组等权点重新估计
        # 平面，避免原始全点云中的塔筒、背景和轮毂侧面拉斜法向。
        preliminary_hub = center3 + center2[0] * u + center2[1] * v
        # 必须在平面重拟合前先执行轴线走廊过滤。塔筒在2D角度上可能与
        # 某片叶片重合，若先拟合平面，它会在被过滤前就把法向拉斜。
        plane_fit_labels = self._filter_blade_corridors(
            xy, labels, center2)
        refined_plane = self._refine_plane_from_blades(
            pts, xy, plane_fit_labels, center2, normal, u)
        if refined_plane is not None:
            refined_center, refined_u, refined_v, refined_normal = refined_plane
            # Hub必须落在新转子平面上。
            preliminary_hub = preliminary_hub - np.dot(
                preliminary_hub - refined_center, refined_normal) * refined_normal
            # 跨帧Hub状态也使用投影后的三维位置，避免下一帧
            # 又被旧的倾斜平面位置拉回。
            self.last_estimated_hub = preliminary_hub.copy()
            center3, u, v, normal = (refined_center, refined_u,
                                     refined_v, refined_normal)

            # 仅保留二次转子平面附近的薄层。塔筒虽然在2D投影中
            # 可能落入叶片扇区，但其大部分点与真实转子平面有深度差。
            plane_distance = np.abs((pts - center3).dot(normal))
            plane_mask = plane_distance <= self.rotor_plane_half_thickness_m
            enough_per_blade = all(
                np.count_nonzero(plane_mask & (plane_fit_labels == k)) >=
                self.min_blade_points
                for k in range(3))
            if enough_per_blade:
                pts = pts[plane_mask]
                slab_kept = len(pts)

            rel = pts - center3
            xy = np.column_stack((rel.dot(u), rel.dot(v)))
            hub_offset = preliminary_hub - center3
            center2 = np.array((np.dot(hub_offset, u), np.dot(hub_offset, v)))
            labels, hub_r = self._phase_cluster(xy, center2)

        hub = center3 + center2[0] * u + center2[1] * v
        # 平面薄层内再做叶片轴走廊过滤，剔除与某叶片同角度但
        # 明显偏离叶片主体的塔筒残留点。
        labels = self._filter_blade_corridors(xy, labels, center2)
        # 使用最终转子平面做硬距离判断。前面的1.2m薄层用于保证拟合过程
        # 不丢失稀疏叶片；这里的0.45m只决定最终叶片标签，不足点也不回退。
        final_plane_distance = np.abs((pts - hub).dot(normal))
        labels[final_plane_distance > self.blade_final_plane_distance_m] = -1
        blade_dirs, blade_stats, valid_ids = [], [], []
        group_counts, group_elongations = [], []
        for k in range(3):
            ids = np.flatnonzero(labels == k)
            group_counts.append(int(len(ids)))
            if len(ids) < self.min_blade_points:
                group_elongations.append(0.0)
                continue
            d2, elong, axis_error, median_r = self._fit_blade(xy, ids, center2)
            group_elongations.append(elong)
            if elong < self.min_elongation:
                continue
            valid_ids.append(k)
            blade_dirs.append(unit(d2[0] * u + d2[1] * v))
            blade_stats.append((len(ids), elong, axis_error, median_r))

        blade_count = len(valid_ids)
        angles = []
        if blade_count == 3:
            polar = sorted(math.atan2(np.dot(d, v), np.dot(d, u)) % TAU for d in blade_dirs)
            angles = [math.degrees((polar[(i + 1) % 3] - polar[i]) % TAU) for i in range(3)]
        angle_error = float(np.mean([abs(x - 120.0) for x in angles])) if angles else 180.0
        axis_error = float(np.mean([s[2] for s in blade_stats])) if blade_stats else 999.0
        radial_cv = (float(np.std([s[3] for s in blade_stats])) /
                     max(float(np.mean([s[3] for s in blade_stats])), 1.0e-6)) if blade_stats else 9.0

        # PCA 法向符号朝向传感器/飞行器。
        sensor, sensor_known = self._sensor_position()
        view = sensor - hub
        if np.dot(normal, view) < 0.0:
            normal = -normal
        view_u = unit(view)
        normal_angle = math.degrees(math.acos(clamp(abs(np.dot(normal, view_u)), -1.0, 1.0))) \
            if np.linalg.norm(view) > 1.0e-6 else 180.0

        # 横向偏差定义为视线与轮毂法向的夹角。在相机坐标系原点模式下，它也
        # 等价于轮毂偏离相机正视轴的几何误差（无需假设光学轴具体为 x/y/z）。
        lateral_angle = normal_angle
        reasons = []
        if blade_count != 3: reasons.append("叶片数=%d" % blade_count)
        if angle_error > self.angle_tol: reasons.append("120度误差过大")
        if axis_error > self.axis_tol: reasons.append("叶片轴未汇聚")
        if radial_cv > 0.40: reasons.append("叶片径向尺度不一致")
        if not sensor_known: reasons.append("无同坐标系位置信息")
        if normal_angle > self.max_normal_angle: reasons.append("观察方向倾斜")
        if lateral_angle > self.max_lateral_angle: reasons.append("轮毂偏离正前方")

        angle_score = clamp(1.0 - angle_error / max(self.angle_tol * 1.5, 1.0))
        axis_score = clamp(1.0 - axis_error / max(self.axis_tol * 1.5, 0.1))
        normal_score = clamp(1.0 - normal_angle / max(self.max_normal_angle * 1.5, 1.0))
        radial_score = clamp(1.0 - radial_cv / 0.6)
        count_score = blade_count / 3.0
        confidence = (0.30 * angle_score + 0.20 * axis_score + 0.25 * normal_score +
                      0.10 * radial_score + 0.15 * count_score)
        raw_good = not reasons
        self._update_hysteresis(raw_good)
        if raw_good and not self.aligned:
            reasons = ["等待稳定 %d/%d 帧" % (self.good_frames, self.enter_frames)]

        return {"points": pts, "labels": labels, "hub": hub, "normal": normal,
                "plane_point": center3.copy(),
                "u": u, "v": v, "blade_dirs": blade_dirs, "valid_ids": valid_ids,
                "blade_stats": blade_stats, "blade_count": blade_count, "angles": angles,
                "angle_error": angle_error, "axis_error": axis_error,
                "normal_angle": normal_angle, "lateral_angle": lateral_angle,
                "confidence": confidence, "reasons": reasons, "hub_radius": hub_r,
                "group_counts": group_counts,
                "group_elongations": group_elongations, "slab_points": slab_kept,
                "hub_circle_ready": self.last_valid_circle_hub is not None}

    def _sensor_position(self):
        cloud_frame = self.frame_id.lstrip("/")
        if self.sensor_at_origin or "camera" in cloud_frame or "sensor" in cloud_frame:
            return np.zeros(3), True
        if self.drone_position is not None:
            same = bool(self.drone_frame and cloud_frame and
                        self.drone_frame == cloud_frame)
            # 仅在显式关闭严格模式时，才允许把Gazebo中共用同一数值世界坐标
            # 的map/world/odom视为别名；任意未知frame绝不直接混算。
            world_alias = {self.drone_frame, cloud_frame}.issubset({"map", "world", "odom"})
            if same or (not self.require_same_odom_frame and world_alias):
                return self.drone_position.copy(), True
        return np.zeros(3), False

    @staticmethod
    def _fit_change(current, reference):
        """计算两次拟合的法向、平面位置和Hub几何误差。"""
        normal_current = unit(np.asarray(current["normal"], dtype=np.float64))
        normal_reference = unit(np.asarray(reference["normal"], dtype=np.float64))
        # 平面法向存在正负二义性，夹角按同一平面处理。
        cosine = clamp(abs(float(np.dot(normal_current, normal_reference))), -1.0, 1.0)
        normal_error = math.degrees(math.acos(cosine))
        plane_delta = (np.asarray(current["plane_point"], dtype=np.float64) -
                       np.asarray(reference["plane_point"], dtype=np.float64))
        plane_error = abs(float(np.dot(plane_delta, normal_current)))
        hub_error = float(np.linalg.norm(
            np.asarray(current["hub"], dtype=np.float64) -
            np.asarray(reference["hub"], dtype=np.float64)))
        return normal_error, plane_error, hub_error

    @staticmethod
    def _fit_within_threshold(errors):
        """判断粗转子平面/法向是否连续稳定。

        前端内部中心只服务于三叶片分组，受叶片可见范围和单侧回波影响会
        明显抖动。这里保留其位移用于诊断，但它既不参与锁定门槛，也不会
        传给 Fermat；精确 Hub 完全由占用地图上的 BRI/Fermat 求得。
        """
        normal_error, plane_error, hub_error = errors
        return (normal_error <= FIT_NORMAL_THRESHOLD_DEG and
                plane_error <= FIT_PLANE_THRESHOLD_M)

    def _fit_quality_ok(self, candidate):
        """三叶片几何和观察位置通过后即可锁定粗平面/法向。

        实际雷达视角下经常看不到完整轮毂外缘，因而不能把前端内部圆拟合
        作为进入 Fermat 的前置条件。精确 Hub 只由固定法向后的
        BRI/Fermat 外层迭代求得。
        """
        view_limit = min(self.max_normal_angle, self.max_lateral_angle)
        return (candidate.get("blade_count", 0) == 3 and
                candidate.get("angle_error", float("inf")) <= self.angle_tol and
                candidate.get("axis_error", float("inf")) <= self.axis_tol and
                candidate.get("normal_angle", float("inf")) <= view_limit and
                candidate.get("confidence", 0.0) >= self.target_min_confidence)

    def _apply_fit_convergence(self, candidate):
        """用连续合格帧确认一次粗几何，随后交由 Fermat 精修 Hub。"""
        quality_ok = self._fit_quality_ok(candidate)
        if self.locked_fit is None:
            # 首帧仅作为显示基准。后续候选在后台达到连续帧要求前，
            # Hub、平面和法向都保持此值，避免 ESTIMATING 阶段逐帧跳动。
            self.locked_fit = copy.deepcopy(candidate)
            self.previous_fit = copy.deepcopy(candidate)
            self.fit_stable_count = 0
            self.fit_locked = False
        elif not self.fit_locked:
            self.fit_errors = self._fit_change(candidate, self.previous_fit)
            if not quality_ok:
                # 叶片/观察几何未通过时禁止整体锁定，避免稳定的塔筒
                # 污染平面抢先成为最终结果。轮毂圆本身只是可选初值，
                # 不应阻塞后续 Fermat 精修。
                self.fit_stable_count = 0
            elif self._fit_within_threshold(self.fit_errors):
                self.fit_stable_count += 1
            else:
                self.fit_stable_count = 0
            rospy.loginfo_throttle(
                1.0,
                "coarse fit convergence: quality=%s stable=%d/%d "
                "normal_delta=%.2fdeg plane_delta=%.3fm hub_delta=%.3fm "
                "(hub diagnostic only)",
                quality_ok, self.fit_stable_count, FIT_STABLE_FRAME_NUM,
                self.fit_errors[0], self.fit_errors[1], self.fit_errors[2])
            self.previous_fit = copy.deepcopy(candidate)

            # 初始收敛阶段不能永远显示质量未知的第一帧，否则第一帧Hub偏移
            # 会被误当成稳定结果。允许显示基准以每帧不超过Hub阈值的步长
            # 追踪候选；点云突变仍不能造成大幅瞬跳。
            display_fit = copy.deepcopy(candidate)
            old_hub = np.asarray(self.locked_fit["hub"], dtype=np.float64)
            new_hub = np.asarray(candidate["hub"], dtype=np.float64)
            hub_delta = new_hub - old_hub
            hub_distance = float(np.linalg.norm(hub_delta))
            if hub_distance > FIT_HUB_THRESHOLD_M:
                display_fit["hub"] = (old_hub + hub_delta *
                                      (FIT_HUB_THRESHOLD_M / hub_distance))
            self.locked_fit = display_fit

            if self.fit_stable_count >= FIT_STABLE_FRAME_NUM:
                self.locked_fit = copy.deepcopy(candidate)
                self.fit_locked = True
                rospy.loginfo("blade fit CONVERGED and LOCKED after %d stable frames",
                              self.fit_stable_count)

        # 锁定前只以当前候选承载点云标签，粗 Hub/法向取连续确认的结果。
        # 一旦返回 fit_locked，调用方立即保存全量快照并停止后续前端拟合。
        output = candidate.copy()
        for key in ("hub", "normal", "plane_point", "u", "v"):
            output[key] = self.locked_fit[key]
        output["fit_locked"] = self.fit_locked
        output["fit_stable_count"] = self.fit_stable_count
        output["fit_errors"] = self.fit_errors
        return output

    def _update_hysteresis(self, good):
        if good:
            self.good_frames += 1; self.bad_frames = 0
            if self.good_frames >= self.enter_frames:
                self.aligned = True
        else:
            self.bad_frames += 1; self.good_frames = 0
            if self.bad_frames >= self.exit_frames:
                self.aligned = False

    def _publish(self, result, header):
        self._publish_cloud(result["points"], result["labels"], result["hub"],
                            result["hub_radius"], header)
        self._publish_markers(result, header)
        self._publish_coarse_geometry(result, header)
        self.bool_pub.publish(Bool(data=self.aligned))
        self.conf_pub.publish(Float32(data=float(result["confidence"])))
        self._publish_coarse_geometry_ready(result)
        angles = ",".join("%.1f" % a for a in result["angles"]) or "--"
        reason = "位置符合要求" if self.aligned else "; ".join(result["reasons"] or ["未稳定"])
        shapes = ",".join("%.2f" % x for x in result["group_elongations"])
        fit_state = "LOCKED" if result.get("fit_locked", False) else "ESTIMATING"
        text = ("%s | fit=%s(%d/%d) slab=%d blades=%d groups=%s elong=[%s] angles=[%s] angle_err=%.1fdeg "
                "axis_err=%.2fm normal=%.1fdeg confidence=%.2f | %s" %
                ("ALIGNED" if self.aligned else "NOT ALIGNED",
                 fit_state,
                 result.get("fit_stable_count", 0), FIT_STABLE_FRAME_NUM,
                 result["slab_points"], result["blade_count"],
                 str(result["group_counts"]), shapes, angles, result["angle_error"], result["axis_error"],
                 result["normal_angle"], result["confidence"], reason))
        self.status_pub.publish(String(data=text))

    def _publish_coarse_geometry_ready(self, result):
        """通知 Fermat 协调器转子法向和平面已经稳定可用。"""
        # 与允许HARD LOCK的质量条件保持完全一致，避免出现“已永久冻结
        # 但ready永远为false”的不可恢复状态。
        ready = (result.get("fit_locked", False) and
                 self._fit_quality_ok(result))
        self.coarse_geometry_ready_pub.publish(Bool(data=ready))

    def _publish_cloud(self, pts, labels, hub, hub_radius, header):
        rows = []
        for p, label in zip(pts, labels):
            if label >= 0:
                color = BLADE_COLORS[int(label) % 3]
            elif np.linalg.norm(p - hub) <= hub_radius:
                color = HUB_COLOR       # 仅轮毂附近的未分配点使用黄色
            else:
                color = GREY            # 塔筒、背景和其他被拒绝点使用灰色
            rgb = (int(255 * color[0]) << 16) | (int(255 * color[1]) << 8) | int(255 * color[2])
            rows.append((float(p[0]), float(p[1]), float(p[2]),
                         struct.unpack("f", struct.pack("I", rgb))[0]))
        out_header = header
        out_header.frame_id = self.frame_id
        fields = [PointField("x", 0, PointField.FLOAT32, 1),
                  PointField("y", 4, PointField.FLOAT32, 1),
                  PointField("z", 8, PointField.FLOAT32, 1),
                  PointField("rgb", 12, PointField.FLOAT32, 1)]
        self.cloud_pub.publish(pc2.create_cloud(out_header, fields, rows))

    def _base_marker(self, header, marker_id, marker_type):
        m = Marker()
        m.header.frame_id = self.frame_id
        m.header.stamp = header.stamp if header.stamp != rospy.Time() else rospy.Time.now()
        m.ns = "blade_front_detector"; m.id = marker_id
        m.type = marker_type; m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.lifetime = rospy.Duration(1.5)
        return m

    def _publish_markers(self, r, header):
        # 锁定后调用方重发的是全量快照，Marker 不再需要额外混入任何
        # 新帧候选几何。
        visual = r

        ma = MarkerArray()
        # 锁定前用DELETEALL清理数量不稳定的候选箭头；锁定后Marker ID固定，
        # 直接覆盖原Marker，避免RViz每帧删除再创建产生闪烁。
        if not r.get("fit_locked", False):
            delete = Marker(); delete.action = Marker.DELETEALL; ma.markers.append(delete)
        ok_color = (0.05, 1.0, 0.15) if self.aligned else (1.0, 0.12, 0.05)

        hub = self._base_marker(header, 1, Marker.SPHERE)
        hub.pose.position = point(visual["hub"])
        hub.scale.x = hub.scale.y = hub.scale.z = max(0.6, 0.8 * visual["hub_radius"])
        hub.color.r, hub.color.g, hub.color.b = ok_color; hub.color.a = 0.9
        ma.markers.append(hub)

        lengths = [max(3.0, 1.35 * s[3]) for s in visual["blade_stats"]]
        for i, (direction, length) in enumerate(zip(visual["blade_dirs"], lengths)):
            arrow = self._base_marker(header, 10 + i, Marker.ARROW)
            arrow.points = [point(visual["hub"]), point(visual["hub"] + length * direction)]
            arrow.scale.x = 0.22; arrow.scale.y = 0.55; arrow.scale.z = 0.75
            arrow.color.r, arrow.color.g, arrow.color.b = BLADE_COLORS[i]; arrow.color.a = 1.0
            ma.markers.append(arrow)

        normal = self._base_marker(header, 20, Marker.ARROW)
        normal.points = [point(visual["hub"]),
                         point(visual["hub"] + 5.0 * visual["normal"])]
        normal.scale.x = 0.18; normal.scale.y = 0.5; normal.scale.z = 0.7
        normal.color.r = 1.0; normal.color.g = 0.1; normal.color.b = 0.9; normal.color.a = 1.0
        ma.markers.append(normal)

        ring = self._base_marker(header, 21, Marker.LINE_STRIP)
        radius = max([s[3] for s in visual["blade_stats"]] or [3.0])
        ring.scale.x = 0.12; ring.color.r = 0.1; ring.color.g = 0.9; ring.color.b = 1.0; ring.color.a = 0.65
        ring.points = [point(visual["hub"] + radius *
                             (math.cos(a) * visual["u"] + math.sin(a) * visual["v"]))
                       for a in np.linspace(0.0, TAU, 73)]
        ma.markers.append(ring)

        status = self._base_marker(header, 30, Marker.TEXT_VIEW_FACING)
        status.pose.position = point(visual["hub"] + (radius + 2.0) * visual["v"])
        status.scale.z = max(0.65, radius * 0.065)
        angles = ", ".join("%.1f" % a for a in visual["angles"]) or "N/A"
        blade_ok = visual["blade_count"] == 3
        angle_ok = bool(visual["angles"]) and visual["angle_error"] <= self.angle_tol
        axis_ok = visual["axis_error"] <= self.axis_tol
        view_limit = min(self.max_normal_angle, self.max_lateral_angle)
        view_ok = visual["normal_angle"] <= view_limit
        failures = []
        if not blade_ok: failures.append("BLADE COUNT")
        if not angle_ok: failures.append("BLADE SPACING")
        if not axis_ok: failures.append("AXIS CONVERGENCE")
        if not view_ok: failures.append("VIEW POSITION")
        if not failures and not self.aligned: failures.append("WAITING FOR STABLE FRAMES")
        detail = "NONE" if self.aligned else " | ".join(failures or ["GEOMETRY CHECK"])
        fit_errors = r.get("fit_errors", (float("inf"),) * 3)
        fit_state = "LOCKED" if r.get("fit_locked", False) else "ESTIMATING"
        status.text = (
            "STATUS: %s\n"
            "Fit output: %s (%d/%d)\n"
            "  Change: normal %.3f deg, plane %.4f m, hub %.4f m\n"
            "Blades detected: %d / 3  [%s]\n"
            "Blade spacing: %s deg  [%s]\n"
            "  Target: 120 deg (+/- %.0f deg), mean error: %.1f deg\n"
            "Axis convergence: %.2f m  [%s]  (limit %.2f m)\n"
            "View-to-normal angle: %.1f deg  [%s]  (limit %.1f deg)\n"
            "Confidence: %.2f / 1.00\n"
            "Failed checks: %s" %
            ("ALIGNED" if self.aligned else "NOT ALIGNED",
             fit_state,
             r.get("fit_stable_count", 0), FIT_STABLE_FRAME_NUM,
             fit_errors[0], fit_errors[1], fit_errors[2],
             visual["blade_count"], "PASS" if blade_ok else "FAIL",
             angles, "PASS" if angle_ok else "FAIL", self.angle_tol, visual["angle_error"],
             visual["axis_error"], "PASS" if axis_ok else "FAIL", self.axis_tol,
             visual["normal_angle"], "PASS" if view_ok else "FAIL", view_limit,
             visual["confidence"], detail))
        status.color.r, status.color.g, status.color.b = ok_color; status.color.a = 1.0
        self.status_marker_pub.publish(status)
        self.marker_pub.publish(ma)

    def _publish_coarse_geometry(self, r, header):
        """发布锁定候选的转子法向和任意平面参考点。

        平面参考点只用于确定地图圆环沿法向的大致搜索深度，不被解释为
        轮毂，也不参与飞行目标生成。
        """
        now = header.stamp if header.stamp != rospy.Time() else rospy.Time.now()

        ns = Vector3Stamped()
        ns.header.frame_id = self.frame_id
        ns.header.stamp = now
        n = r["normal"]
        ns.vector = Vector3(float(n[0]), float(n[1]), float(n[2]))
        self.normal_pub.publish(ns)

        ps = PointStamped()
        ps.header.frame_id = self.frame_id
        ps.header.stamp = now
        plane_point = r["plane_point"]
        ps.point = Point(float(plane_point[0]), float(plane_point[1]),
                         float(plane_point[2]))
        self.plane_point_pub.publish(ps)

    def _failure(self, reason, header):
        self.coarse_geometry_ready_pub.publish(Bool(data=False))
        self._update_hysteresis(False)
        self.bool_pub.publish(Bool(data=self.aligned))
        self.conf_pub.publish(Float32(data=0.0))
        self.status_pub.publish(String(data="NOT ALIGNED | " + reason))
        ma = MarkerArray(); delete = Marker(); delete.action = Marker.DELETEALL
        ma.markers.append(delete)
        text = self._base_marker(header, 30, Marker.TEXT_VIEW_FACING)
        text.pose.position = Point(0.0, 0.0, 0.0); text.scale.z = 1.0
        text.color.r = 1.0; text.color.g = 0.15; text.color.a = 1.0
        failure_names = {
            "点云为空": "EMPTY POINT CLOUD",
            "有效点太少": "TOO FEW VALID POINTS",
        }
        text.text = "STATUS: NOT ALIGNED\n" + failure_names.get(reason, str(reason))
        self.status_marker_pub.publish(text)
        self.marker_pub.publish(ma)


if __name__ == "__main__":
    rospy.init_node("blade_hub_front_detector")
    try:
        BladeHubFrontDetector()
        rospy.spin()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        pass
'''


# =============================================================================
# 展开源码 2/3：fermat_hub_optimizer.py
# =============================================================================
_FERMAT_HUB_OPTIMIZER_SOURCE = r'''
#!/usr/bin/env python3
"""
fermat_hub_optimizer.py — WTBInspector Hub Center Position & Rotor Rest Angle Estimation
=============================================================================
基于论文 WTBInspector 实现"环形区域搜索 + Fermat点优化"，
从锁定的转子法向和平面出发，直接在占用地图中精确估计风机轮毂中心。

实际运行的论文主路径输入:
  /wtb/occupied_cloud        — 概率栅格中达到 occupied 阈值的完整体素快照
  /blade_cluster_cloud       — 仅用于在线估计圆环尺度，不参与 BRI 几何
  /rotor_normal              — 转子法向量 u_H (geometry_msgs/Vector3Stamped)
  /rotor_plane_point         — 转子平面参考点（只提供深度，不是Hub）
  /wtb/odom                  — 无人机真实定向位置
  /wtb/blade_inspection/target_reached_id — 完整target_identity的物理到位确认

输出:
  /fermat_hub                — 精确 Hub Center (geometry_msgs/PointStamped)
  /fermat_hub_visualization  — RViz 可视化     (visualization_msgs/MarkerArray)
  /wtb/blade_inspection/target_pose — 粗/精定向目标的唯一控制出口
  /wtb/blade_inspection/target_identity — 与target_pose.stamp绑定的业务目标ID
  /wtb/blade_inspection/geometry_converged_identity — 最终几何bundle标识

运行:
  chmod +x fermat_hub_optimizer.py
  rosrun fans_move fermat_hub_optimizer.py
"""

import math
import copy
import itertools
import struct
import threading
import time

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from geometry_msgs.msg import (Point, PointStamped, Pose, PoseArray, PoseStamped,
                               Vector3Stamped)
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Header, String
from visualization_msgs.msg import Marker, MarkerArray

from sklearn.cluster import DBSCAN

# ============================================================================
# 辅助函数
# ============================================================================

def clamp(x, lo=0.0, hi=1.0):
    return max(lo, min(hi, float(x)))


def unit(v):
    """返回单位向量"""
    n = float(np.linalg.norm(v))
    return v / n if n > 1.0e-12 else np.zeros_like(v)


def make_point(x, y, z):
    return Point(float(x), float(y), float(z))


# ============================================================================
# 论文 Algorithm 1：占用栅格 BRI 搜索与 Fermat 外层迭代
# ============================================================================

class FermatHubOptimizer:
    """基于概率占用体素和物理到位握手的 Fermat 外层迭代。

    BRI 几何只来自 /wtb/occupied_cloud，彩色叶片点云只用于在线估计
    通用圆环尺度。所有搜索尺度都由体素分辨率和当前模型数据推导。
    """

    WAIT_STOP = "WAIT_CLIMB_STOP"
    WAIT_COARSE = "WAIT_COARSE_GEOMETRY"
    WAIT_TARGET = "WAIT_TARGET_REACHED"
    WAIT_MAP = "WAIT_NEW_OCCUPANCY_MAP"
    SEARCHING = "SEARCHING_BRI"
    WAIT_FINAL = "WAIT_FINAL_TARGET_REACHED"
    CONVERGED = "GEOMETRY_CONVERGED"
    FAILED = "FAILED_HOLD"

    @staticmethod
    def _blade_color_label(rgb_value):
        """解码 blade_cluster_cloud 的 packed RGB 叶片标签。"""
        if isinstance(rgb_value, (float, np.floating)):
            packed = struct.unpack("I", struct.pack("f", float(rgb_value)))[0]
        else:
            packed = int(rgb_value)
        red = (packed >> 16) & 0xFF
        green = (packed >> 8) & 0xFF
        blue = packed & 0xFF
        if red >= 180 and green <= 100 and blue <= 100:
            return 0
        if green >= 160 and red <= 100 and blue <= 130:
            return 1
        if blue >= 160 and red <= 100 and green <= 150:
            return 2
        return -1

    @staticmethod
    def build_plane_basis(normal):
        """构造与转子法向正交的右手二维基。"""
        normal = unit(np.asarray(normal, dtype=np.float64))
        arbitrary = (np.array((1.0, 0.0, 0.0), dtype=np.float64)
                     if abs(normal[0]) < 0.9 else
                     np.array((0.0, 1.0, 0.0), dtype=np.float64))
        first = unit(np.cross(normal, arbitrary))
        second = unit(np.cross(normal, first))
        return first, second

    def __init__(self):
        self._load_paper_params()
        self._target_lock = threading.RLock()

        # 几何输入。
        self._latest_blade_pts = None
        self._latest_blade_labels = None
        self._rotor_normal = None
        self._rotor_plane_point = None
        # 当前会话将法向一次锁定；不存在粗 Hub 输入。首个 Hub 直接由
        # 当前停机位置、转子平面参考点和占用地图上的 BRI/Fermat 求得。
        self._locked_rotor_normal = None
        self._hub_reference = None
        self._coarse_ready = False

        # 地图快照。回调先完整构造，再原子替换，保证一次搜索只读一版地图。
        self._occupancy_snapshot = (
            frozenset(), rospy.Time(0), "", 0)  # keys, stamp, frame, revision

        # 飞行器实际定向位置。
        self._odom_position = None
        self._odom_frame = ""
        self._odom_received = rospy.Time(0)

        # 外层迭代状态。
        self._stop_latched = not self.require_climb_stop
        self._phase = self.WAIT_COARSE if self._stop_latched else self.WAIT_STOP
        self._phase_started = rospy.Time.now()
        self._session_started = rospy.Time.now()
        self._active_target = None
        self._active_target_id = None
        self._active_target_identity = None
        self._target_seq = 0
        self._last_target_stamp = rospy.Time(0)
        self._pending_reached_identity = None
        self._reach_map_revision = -1
        self._reach_time = rospy.Time(0)
        self._search_origin = None
        self._outer_iteration = 0
        self._last_geometry_stamp = rospy.Time(0)
        self._previous_result = None
        self._awaiting_final_ack = False
        self._search_failures = 0
        # 半径是同一台风机、同一次对准会话的几何尺度，而不是每张占用图
        # 都应重新拟合的瞬时量。首次估计只建立候选库；取得有效 BRI 后锁定
        # 半径，避免地图覆盖范围变化把搜索环来回拉动。
        self._locked_ring_radius = None
        self._radius_candidates = None
        self._locked_radius_failures = 0

        # 对外几何与调试输出。
        self._hub_pub = rospy.Publisher(
            "/fermat_hub", PointStamped, queue_size=1, latch=True)
        self._hub_center_pub = rospy.Publisher(
            "/hub_center", PointStamped, queue_size=1, latch=True)
        self._blade_direction_pub = rospy.Publisher(
            "/blade_direction", PoseArray, queue_size=1, latch=True)
        self._bri_points_pub = rospy.Publisher(
            "/bri_points", PoseArray, queue_size=1, latch=True)
        self._vis_pub = rospy.Publisher(
            "/fermat_hub_visualization", MarkerArray, queue_size=1, latch=True)

        # Fermat 协调器是精确对准目标的唯一发布者。
        self._target_pub = rospy.Publisher(
            "/wtb/blade_inspection/target_pose", PoseStamped, queue_size=1)
        self._target_identity_pub = rospy.Publisher(
            self.target_identity_topic, Header, queue_size=1, latch=True)
        self._target_ready_pub = rospy.Publisher(
            "/wtb/blade_inspection/target_ready", Bool, queue_size=1, latch=True)
        self._phase_pub = rospy.Publisher(
            "/wtb/blade_inspection/phase", String, queue_size=1, latch=True)
        self._converged_pub = rospy.Publisher(
            "/wtb/blade_inspection/geometry_converged", Bool,
            queue_size=1, latch=True)
        self._converged_identity_pub = rospy.Publisher(
            "/wtb/blade_inspection/geometry_converged_identity", Header,
            queue_size=1, latch=True)
        self._alignment_complete_pub = rospy.Publisher(
            "/wtb/blade_inspection/alignment_complete", Bool,
            queue_size=1, latch=True)
        self._oriented_normal_pub = rospy.Publisher(
            "/wtb/blade_inspection/oriented_rotor_normal", Vector3Stamped,
            queue_size=1, latch=True)

        if self.use_blade_cloud_hints:
            rospy.Subscriber(self.blade_cloud_topic, PointCloud2,
                             self._blade_cloud_cb, queue_size=1,
                             buff_size=16 * 1024 * 1024)
        rospy.Subscriber(self.occupancy_topic, PointCloud2,
                         self._occupancy_cb, queue_size=1,
                         buff_size=16 * 1024 * 1024)
        rospy.Subscriber("/rotor_normal", Vector3Stamped,
                         self._paper_normal_cb, queue_size=1)
        rospy.Subscriber(self.rotor_plane_topic, PointStamped,
                         self._paper_plane_cb, queue_size=1)
        rospy.Subscriber(self.odom_topic, Odometry,
                         self._paper_odom_cb, queue_size=1)
        rospy.Subscriber(self.stop_topic, Bool,
                         self._paper_stop_cb, queue_size=1)
        rospy.Subscriber(self.coarse_ready_topic, Bool,
                         self._coarse_ready_cb, queue_size=1)
        rospy.Subscriber(self.target_reached_topic, Header,
                         self._target_reached_cb, queue_size=1)

        self._target_ready_pub.publish(Bool(data=False))
        self._target_identity_pub.publish(Header())
        self._converged_pub.publish(Bool(data=False))
        self._converged_identity_pub.publish(Header())
        self._alignment_complete_pub.publish(Bool(data=False))
        self._phase_pub.publish(String(data=self._phase))
        self._timer = rospy.Timer(
            rospy.Duration(1.0 / self.coordinator_rate_hz), self._paper_timer_cb)
        # 环搜索在真实地图上可能超过控制器 stale_timeout；目标心跳必须由
        # 独立线程持续发布，不能被 DBSCAN/逐层搜索阻塞。
        self._heartbeat_timer = rospy.Timer(
            rospy.Duration(1.0 / self.target_heartbeat_hz),
            self._target_heartbeat_cb)

        rospy.loginfo(
            "paper Fermat optimizer ready: occupancy=%s resolution=%.3fm "
            "depth_step=%.3fm target_distance=%.2fm blade_cloud_hints=%s",
            self.occupancy_topic, self.resolution, self.depth_step,
            self.target_distance, self.use_blade_cloud_hints)

    def _load_paper_params(self):
        prefix = "~fermat/"
        get = lambda name, default: rospy.get_param(prefix + name, default)
        self.frame_id = str(get("frame_id", "map")).lstrip("/")
        self.blade_cloud_topic = str(get(
            "blade_cloud_topic", "/blade_cluster_cloud"))
        self.occupancy_topic = str(get(
            "occupancy_topic", "/wtb/occupied_cloud"))
        self.odom_topic = str(get("odometry_topic", "/wtb/odom"))
        self.stop_topic = str(get("climb_stop_topic", "/wtb/climb/stop"))
        self.coarse_ready_topic = str(get(
            "coarse_ready_topic", "/wtb/blade_inspection/coarse_geometry_ready"))
        self.rotor_plane_topic = str(get(
            "rotor_plane_topic", "/rotor_plane_point"))
        self.target_reached_topic = str(get(
            "target_reached_topic", "/wtb/blade_inspection/target_reached_id"))
        self.target_identity_topic = str(get(
            "target_identity_topic", "/wtb/blade_inspection/target_identity"))

        fallback_resolution = max(0.01, float(get("occupancy_resolution", 0.20)))
        self.resolution = max(0.01, float(rospy.get_param(
            "/occupancy_grid/resolution", fallback_resolution)))
        self.inv_resolution = 1.0 / self.resolution
        self.grid_center_tolerance_cells = max(
            1.0e-4, float(get("grid_center_tolerance_cells", 0.05)))
        self.depth_step = max(
            0.5 * self.resolution,
            float(get("depth_step_voxels", 1.0)) * self.resolution)
        self.arc_step = max(
            0.25 * self.resolution,
            float(get("ring_arc_step_voxels", 0.75)) * self.resolution)
        self.ring_normal_base_tolerance = max(
            0.0, float(get("ring_normal_base_voxels", 1.0)) * self.resolution)
        self.ring_normal_uncertainty_rad = math.radians(max(
            0.0, float(get("ring_normal_uncertainty_deg", 2.0))))
        self.axial_consistency_voxels = max(
            0.5, float(get("axial_consistency_voxels", 2.0)))
        self.search_margin = max(
            self.resolution,
            float(get("search_margin_voxels", 3.0)) * self.resolution)
        # 绝大多数搜索命中都靠近粗转子平面。先搜索该局部带宽，只有失败时
        # 才按论文方向从 p_H,F 完整逐层回退，避免在十余米自由空间反复 DBSCAN。
        self.coarse_plane_local_search = bool(get(
            "coarse_plane_local_search", True))
        self.coarse_plane_local_band = max(
            self.search_margin,
            float(get("coarse_plane_local_band_voxels", 6.0)) * self.resolution)
        self.max_search_depth = max(0.0, float(get("max_search_depth_m", 0.0)))
        self.ring_candidate_count = max(1, int(get("ring_candidate_count", 5)))
        self.locked_radius_neighbor_count = max(
            0, int(get("locked_radius_neighbor_count", 2)))
        self.locked_radius_neighbor_step = max(
            0.5 * self.resolution,
            float(get("locked_radius_neighbor_step_voxels", 1.0)) * self.resolution)
        self.locked_radius_fallback_failures = max(
            1, int(get("locked_radius_fallback_failures", 3)))
        # 首轮合法 BRI 决定本次会话的物理切片半径。默认严格锁定后，
        # 后续外层迭代不得尝试相邻体素半径或重新估计尺度，否则不同半径
        # 会改变三片叶片的 BRI 方向，制造虚假的角度不收敛。
        self.strict_ring_radius_lock = bool(get(
            "strict_ring_radius_lock", True))
        self.ring_quantile_low = clamp(get("ring_quantile_low", 25.0), 0.0, 95.0)
        self.ring_quantile_high = clamp(get("ring_quantile_high", 75.0),
                                        self.ring_quantile_low + 1.0, 100.0)
        self.min_ring_radius = max(
            2.0 * self.resolution,
            float(get("min_ring_radius_voxels", 5.0)) * self.resolution)
        self.min_scale_points = max(3, int(get("min_scale_points_per_blade", 6)))
        self.map_scale_plane_half_depth = max(
            self.resolution,
            float(get("map_scale_plane_voxels", 3.0)) * self.resolution)

        eps_values = get("dbscan_eps_voxels", [1.75, 2.5, 3.5])
        if not isinstance(eps_values, (list, tuple)):
            eps_values = [eps_values]
        self.dbscan_eps = sorted(set(
            max(0.5 * self.resolution, float(value) * self.resolution)
            for value in eps_values))
        self.dbscan_min_samples = max(1, int(get("dbscan_min_samples", 2)))
        self.min_cluster_points = max(
            self.dbscan_min_samples, int(get("min_cluster_points", 2)))
        self.min_triangle_area_ratio = max(
            1.0e-4, float(get("min_triangle_area_ratio", 0.02)))
        self.max_triangle_angle_deg = min(
            119.9, max(90.0, float(get("max_triangle_angle_deg", 119.5))))
        self.fermat_ray_tolerance_deg = max(
            1.0e-4, float(get("fermat_ray_tolerance_deg", 0.10)))
        self.validate_front_directions = bool(get(
            "validate_front_directions", False))
        self.require_front_direction_reference = bool(get(
            "require_front_direction_reference", False))
        self.use_blade_cloud_hints = bool(get(
            "use_blade_cloud_hints", False))
        self.front_direction_tolerance_deg = max(
            1.0, float(get("front_direction_tolerance_deg", 25.0)))

        shared_target_distance = rospy.get_param("~target_distance", 15.0)
        self.target_distance = max(
            self.resolution, float(get("target_distance", shared_target_distance)))
        self.convergence_angle_deg = max(
            0.05, float(get("direction_convergence_deg", 1.0)))
        self.hub_convergence_voxels = max(
            0.5, float(get("hub_convergence_voxels", 2.0)))
        self.hub_convergence_ring_ratio = max(
            0.0, float(get("hub_convergence_ring_ratio", 0.03)))
        self.normal_convergence_deg = max(
            0.01, float(get("normal_convergence_deg", 0.25)))
        self.max_outer_iterations = max(2, int(get("max_outer_iterations", 8)))
        self.max_target_step_ratio = max(
            0.1, float(get("max_target_step_ring_ratio", 1.0)))
        self.target_reach_timeout = max(
            5.0, float(get("target_reach_timeout_s", 180.0)))
        self.session_timeout = max(
            self.target_reach_timeout, float(get("session_timeout_s", 600.0)))
        self.map_wait_warning = max(1.0, float(get("map_wait_warning_s", 5.0)))
        self.odom_timeout = max(0.1, float(get("odometry_timeout_s", 1.0)))
        self.max_search_failures = max(1, int(get("max_search_failures", 30)))
        self.coordinator_rate_hz = max(2.0, float(get("coordinator_rate_hz", 5.0)))
        self.target_heartbeat_hz = max(
            2.0, float(get("target_heartbeat_hz", 5.0)))
        self.require_climb_stop = bool(get("require_climb_stop", True))
        self.max_blade_scale_points = max(
            1000, int(get("max_blade_scale_points", 50000)))

    @staticmethod
    def _message_frame(header):
        return str(header.frame_id or "").lstrip("/")

    @staticmethod
    def _business_identity(header):
        """返回不受rospy嵌套Header.seq自动覆盖影响的业务身份。"""
        return (int(header.seq), int(header.stamp.to_nsec()),
                str(header.frame_id or "").lstrip("/"))

    def _frame_matches(self, frame):
        # 配置了目标坐标系时，空frame同样是不安全输入，不能默认为匹配。
        return not self.frame_id or frame == self.frame_id

    def _set_phase(self, phase):
        if phase == self._phase:
            return
        old = self._phase
        self._phase = phase
        self._phase_started = rospy.Time.now()
        self._phase_pub.publish(String(data=phase))
        rospy.loginfo("paper Fermat phase: %s -> %s", old, phase)

    def _reset_session(self):
        with self._target_lock:
            self._active_target = None
            self._active_target_id = None
            self._active_target_identity = None
            self._pending_reached_identity = None
            self._awaiting_final_ack = False
            self._target_ready_pub.publish(Bool(data=False))
            self._target_identity_pub.publish(Header())
        self._reach_map_revision = -1
        self._reach_time = rospy.Time(0)
        self._search_origin = None
        self._outer_iteration = 0
        self._previous_result = None
        self._search_failures = 0
        self._locked_rotor_normal = None
        self._rotor_plane_point = None
        self._hub_reference = None
        self._locked_ring_radius = None
        self._radius_candidates = None
        self._locked_radius_failures = 0
        self._session_started = rospy.Time.now()
        self._converged_pub.publish(Bool(data=False))
        self._converged_identity_pub.publish(Header())
        self._alignment_complete_pub.publish(Bool(data=False))
        self._set_phase(self.WAIT_COARSE)

    def _paper_stop_cb(self, msg):
        if bool(msg.data) and not self._stop_latched:
            self._stop_latched = True
            self._reset_session()
            rospy.loginfo("paper Fermat: climb-stop received; starting coarse geometry stage")

    def _paper_odom_cb(self, msg):
        position = msg.pose.pose.position
        candidate = np.array(
            (position.x, position.y, position.z), dtype=np.float64)
        if not np.all(np.isfinite(candidate)):
            rospy.logerr_throttle(1.0, "ignoring non-finite inspection odometry")
            return
        with self._target_lock:
            self._odom_position = candidate
            self._odom_frame = self._message_frame(msg.header)
            self._odom_received = rospy.Time.now()

    def _paper_normal_cb(self, msg):
        frame = self._message_frame(msg.header)
        if not self._frame_matches(frame):
            rospy.logerr_throttle(
                2.0, "rotor_normal frame mismatch: expected=%s received=%s",
                self.frame_id, frame)
            return
        normal = unit(np.array(
            (msg.vector.x, msg.vector.y, msg.vector.z), dtype=np.float64))
        if np.all(np.isfinite(normal)) and np.linalg.norm(normal) > 0.5:
            if self._phase != self.WAIT_COARSE:
                # 法向只属于首轮粗几何。进入目标/地图阶段后，后端只允许
                # Fermat 更新 Hub；即使前端重新发布，也不能污染会话法向。
                return
            self._rotor_normal = normal

    def _paper_plane_cb(self, msg):
        frame = self._message_frame(msg.header)
        if not self._frame_matches(frame):
            rospy.logerr_throttle(
                2.0, "rotor_plane_point frame mismatch: expected=%s received=%s",
                self.frame_id, frame)
            return
        plane_point = np.array(
            (msg.point.x, msg.point.y, msg.point.z), dtype=np.float64)
        if np.all(np.isfinite(plane_point)):
            if self._phase != self.WAIT_COARSE:
                # 平面参考点只属于首轮地图搜索；首个 Fermat Hub 得到后，
                # 后续搜索深度改由最新精确 Hub 提供。
                return
            self._rotor_plane_point = plane_point
        else:
            rospy.logerr_throttle(1.0, "ignoring non-finite rotor_plane_point")

    def _search_plane_reference(self):
        """首轮返回平面参考点，随后返回最新 Fermat Hub。"""
        reference = getattr(self, "_hub_reference", None)
        if reference is not None and np.all(np.isfinite(reference)):
            return np.asarray(reference, dtype=np.float64)
        reference = getattr(self, "_rotor_plane_point", None)
        if reference is not None and np.all(np.isfinite(reference)):
            return np.asarray(reference, dtype=np.float64)
        return None

    def _coarse_ready_cb(self, msg):
        self._coarse_ready = bool(msg.data)

    def _blade_cloud_cb(self, msg):
        frame = self._message_frame(msg.header)
        if not self._frame_matches(frame):
            rospy.logerr_throttle(
                2.0, "blade cloud frame mismatch: expected=%s received=%s",
                self.frame_id, frame)
            return
        try:
            has_rgb = any(field.name == "rgb" for field in msg.fields)
            fields = ("x", "y", "z", "rgb") if has_rgb else ("x", "y", "z")
            points = []
            labels = []
            for raw in pc2.read_points(msg, field_names=fields, skip_nans=True):
                if len(points) >= self.max_blade_scale_points:
                    break
                label = self._blade_color_label(raw[3]) if has_rgb else -1
                if has_rgb and label < 0:
                    continue
                points.append(raw[:3])
                labels.append(label)
            if points:
                array = np.asarray(points, dtype=np.float64).reshape((-1, 3))
                finite = np.all(np.isfinite(array), axis=1)
                self._latest_blade_pts = array[finite]
                self._latest_blade_labels = np.asarray(
                    labels, dtype=np.int8)[finite]
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "blade scale cloud parse failed: %s", exc)

    def _occupancy_cb(self, msg):
        frame = self._message_frame(msg.header)
        if not self._frame_matches(frame):
            rospy.logerr_throttle(
                2.0, "occupied cloud frame mismatch: expected=%s received=%s",
                self.frame_id, frame)
            return
        try:
            keys = set()
            max_center_residual = 0.0
            for raw in pc2.read_points(
                    msg, field_names=("x", "y", "z"), skip_nans=True):
                point_xyz = np.asarray(raw[:3], dtype=np.float64)
                scaled = point_xyz * self.inv_resolution
                key = np.floor(scaled).astype(np.int64)
                keys.add((int(key[0]), int(key[1]), int(key[2])))
                center_index = scaled - 0.5
                max_center_residual = max(
                    max_center_residual,
                    float(np.max(np.abs(center_index - np.rint(center_index)))))
            if keys and max_center_residual > self.grid_center_tolerance_cells:
                raise RuntimeError(
                    "occupied voxel centers do not match configured resolution: "
                    "residual=%.4f cells resolution=%.6fm" %
                    (max_center_residual, self.resolution))
            # 完整快照必须整体替换，不能跨消息累加。
            stamp = (msg.header.stamp if msg.header.stamp != rospy.Time(0)
                     else rospy.Time.now())
            revision = self._occupancy_snapshot[3] + 1
            self._occupancy_snapshot = (
                frozenset(keys), stamp, frame or self.frame_id, revision)
            rospy.loginfo_throttle(
                2.0, "occupancy snapshot rev=%d occupied=%d resolution=%.3fm",
                revision, len(keys), self.resolution)
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "occupied cloud parse failed: %s", exc)

    def _target_reached_cb(self, msg):
        reached_identity = self._business_identity(msg)
        with self._target_lock:
            active_identity = (None if self._active_target_identity is None else
                               self._business_identity(
                                   self._active_target_identity))
            phase_accepts_ack = self._phase in (self.WAIT_TARGET, self.WAIT_FINAL)
            identity_valid = (
                reached_identity[0] > 0 and reached_identity[1] > 0 and
                bool(reached_identity[2]))
            if (not phase_accepts_ack or active_identity is None or
                    not identity_valid or reached_identity != active_identity):
                accepted = False
            else:
                self._pending_reached_identity = reached_identity
                accepted = True
        if not accepted:
            rospy.logwarn_throttle(
                2.0, "ignoring stale target ACK identity=%s active=%s phase=%s",
                str(reached_identity), str(active_identity), self._phase)

    def _consume_target_ack(self):
        with self._target_lock:
            if (self._pending_reached_identity is None or
                    self._active_target is None or
                    self._active_target_identity is None):
                return
            if self._phase not in (self.WAIT_TARGET, self.WAIT_FINAL):
                self._pending_reached_identity = None
                return
            reached_identity = self._pending_reached_identity
            active_identity = self._business_identity(
                self._active_target_identity)
            if reached_identity != active_identity:
                self._pending_reached_identity = None
                return
            reached_id = reached_identity[0]
            final_ack = bool(self._awaiting_final_ack)
            odom_position = (None if self._odom_position is None else
                             self._odom_position.copy())
            odom_frame = self._odom_frame
            odom_received = self._odom_received
            self._pending_reached_identity = None

        now = rospy.Time.now()
        if odom_position is None or not np.all(np.isfinite(odom_position)):
            self._fail("odometry is unavailable/non-finite at target arrival")
            return
        if self.frame_id and odom_frame != self.frame_id:
            self._fail(
                "odometry frame mismatch at target arrival: expected=%s received=%s" %
                (self.frame_id, odom_frame or "<empty>"))
            return
        odom_age = (now - odom_received).to_sec()
        if odom_received == rospy.Time(0) or odom_age < 0.0 or odom_age > self.odom_timeout:
            self._fail("odometry is stale at target arrival (age=%.3fs)" % odom_age)
            return
        if final_ack:
            with self._target_lock:
                self._awaiting_final_ack = False
            self._set_phase(self.CONVERGED)
            self._alignment_complete_pub.publish(Bool(data=True))
            rospy.loginfo("final precise hub-alignment target %d reached", reached_id)
            return
        # 论文中的 p_H,F 必须取无人机实际到位位置，不能取计划目标或粗 Hub。
        self._search_origin = odom_position
        self._reach_map_revision = self._occupancy_snapshot[3]
        self._reach_time = now
        self._set_phase(self.WAIT_MAP)
        rospy.loginfo(
            "target %d reached at p_H,F=(%.3f, %.3f, %.3f); waiting for map rev>%d",
            reached_id, self._search_origin[0], self._search_origin[1],
            self._search_origin[2], self._reach_map_revision)

    def _activate_target(self, target, phase, reason, final_target=False):
        with self._target_lock:
            self._target_seq = (self._target_seq + 1) % (2 ** 32)
            if self._target_seq == 0:
                self._target_seq = 1
            target = copy.deepcopy(target)
            target.header.frame_id = self.frame_id
            target_stamp = rospy.Time.now()
            if target_stamp == rospy.Time(0):
                target_stamp = rospy.Time(1, 0)
            if target_stamp <= self._last_target_stamp:
                target_stamp = rospy.Time(
                    self._last_target_stamp.secs,
                    self._last_target_stamp.nsecs + 1)
            self._last_target_stamp = target_stamp
            target.header.stamp = target_stamp
            identity = Header()
            identity.seq = self._target_seq
            identity.stamp = target_stamp
            identity.frame_id = self.frame_id
            self._active_target = target
            self._active_target_id = self._target_seq
            self._active_target_identity = identity
            self._pending_reached_identity = None
            self._awaiting_final_ack = bool(final_target)
        self._alignment_complete_pub.publish(Bool(data=False))
        self._set_phase(phase)
        self._publish_target_heartbeat()
        p = target.pose.position
        rospy.loginfo(
            "inspection target id=%d (%s): (%.3f, %.3f, %.3f)",
            self._target_seq, reason, p.x, p.y, p.z)

    def _make_target(self, hub, normal):
        target_position = np.asarray(hub, dtype=np.float64) + \
            self.target_distance * np.asarray(normal, dtype=np.float64)
        message = PoseStamped()
        message.header.frame_id = self.frame_id
        message.pose.position = make_point(*target_position)
        look = np.asarray(hub, dtype=np.float64) - target_position
        if math.hypot(float(look[0]), float(look[1])) > 1.0e-9:
            yaw = math.atan2(float(look[1]), float(look[0]))
            message.pose.orientation.z = math.sin(0.5 * yaw)
            message.pose.orientation.w = math.cos(0.5 * yaw)
        else:
            message.pose.orientation.w = 1.0
        return message

    def _publish_target_heartbeat(self):
        with self._target_lock:
            if self._active_target is None or self._active_target_identity is None:
                return
            heartbeat = copy.deepcopy(self._active_target)
            identity = copy.deepcopy(self._active_target_identity)
            self._target_ready_pub.publish(Bool(data=True))
            self._target_identity_pub.publish(identity)
            self._target_pub.publish(heartbeat)

    def _target_heartbeat_cb(self, _event):
        self._publish_target_heartbeat()

    def _fail(self, reason):
        rospy.logerr("paper Fermat failed safely: %s", reason)
        with self._target_lock:
            self._active_target = None
            self._active_target_id = None
            self._active_target_identity = None
            self._pending_reached_identity = None
            self._awaiting_final_ack = False
            self._target_ready_pub.publish(Bool(data=False))
            self._target_identity_pub.publish(Header())
        self._converged_pub.publish(Bool(data=False))
        self._converged_identity_pub.publish(Header())
        self._alignment_complete_pub.publish(Bool(data=False))
        self._set_phase(self.FAILED)

    def _coarse_inputs_ready(self):
        with self._target_lock:
            odom_position = (None if self._odom_position is None else
                             self._odom_position.copy())
            odom_frame = self._odom_frame
            odom_received = self._odom_received
        now = rospy.Time.now()
        odom_age = (now - odom_received).to_sec()
        odom_valid = (
            odom_position is not None and np.all(np.isfinite(odom_position)) and
            (not self.frame_id or odom_frame == self.frame_id) and
            odom_received != rospy.Time(0) and 0.0 <= odom_age <= self.odom_timeout)
        return (
            self._stop_latched and self._coarse_ready and odom_valid and
            self._rotor_plane_point is not None and
            np.all(np.isfinite(self._rotor_plane_point)) and
            self._rotor_normal is not None and
            np.all(np.isfinite(self._rotor_normal)) and
            np.linalg.norm(self._rotor_normal) > 0.5)

    def _paper_timer_cb(self, _event):
        now = rospy.Time.now()
        if not self._stop_latched or self._phase in (self.CONVERGED, self.FAILED):
            return
        if (now - self._session_started).to_sec() > self.session_timeout:
            self._fail("session timeout")
            return

        if self._phase == self.WAIT_COARSE:
            if self._coarse_inputs_ready():
                # 叶片粗拟合只锁定法向和平面。当前位置直接作为首轮
                # p_H,F，在新占用地图中求第一个 Fermat Hub；不生成也不
                # 飞向任何粗 Hub 目标。
                with self._target_lock:
                    search_origin = self._odom_position.copy()
                self._locked_rotor_normal = self._rotor_normal.copy()
                self._hub_reference = None
                self._search_origin = search_origin
                self._reach_map_revision = self._occupancy_snapshot[3]
                self._reach_time = now
                self._set_phase(self.WAIT_MAP)
                rospy.loginfo(
                    "coarse rotor normal/plane locked; searching map directly "
                    "from p_H,F=(%.3f, %.3f, %.3f), no coarse Hub target",
                    search_origin[0], search_origin[1], search_origin[2])
            else:
                rospy.logwarn_throttle(
                    3.0, "waiting for coarse normal/plane/odometry before Fermat search")
            return

        self._consume_target_ack()
        if self._phase in (self.WAIT_TARGET, self.WAIT_FINAL):
            if (now - self._phase_started).to_sec() > self.target_reach_timeout:
                self._fail("target reach timeout in %s" % self._phase)
            return

        if self._phase != self.WAIT_MAP:
            return
        occupancy_snapshot = self._occupancy_snapshot
        snapshot, map_stamp, _map_frame, revision = occupancy_snapshot
        if revision <= self._reach_map_revision:
            if (now - self._phase_started).to_sec() > self.map_wait_warning:
                rospy.logwarn_throttle(
                    2.0, "waiting for an occupancy snapshot acquired after target arrival")
            return
        if map_stamp <= self._reach_time:
            rospy.logwarn_throttle(
                2.0, "discarding occupancy snapshot stamped before target arrival")
            self._reach_map_revision = revision
            return

        if not snapshot:
            rospy.logwarn_throttle(2.0, "new occupancy snapshot is empty")
            self._reach_map_revision = revision
            return
        self._set_phase(self.SEARCHING)
        started = time.time()
        try:
            result = self._process_paper_snapshot(
                snapshot, revision, self._search_origin.copy())
        except Exception as exc:
            self._search_failures += 1
            rospy.logwarn(
                "BRI search rev=%d failed (%d/%d): %s", revision,
                self._search_failures, self.max_search_failures, str(exc))
            if self._search_failures >= self.max_search_failures:
                self._fail("BRI search repeatedly failed: %s" % exc)
            else:
                self._reach_map_revision = revision
                self._set_phase(self.WAIT_MAP)
            return
        self._search_failures = 0
        rospy.loginfo(
            "BRI search rev=%d succeeded: depth=%.2fm radius=%.2fm eps=%.2fm "
            "mode=%s layers=%d (%dms)",
            revision, result["search_depth"], result["ring_radius"],
            result["eps_used"], result.get("depth_search_mode", "unknown"),
            result.get("depth_layers_examined", 0),
            int(1000.0 * (time.time() - started)))
        self._handle_outer_result(result)

    def _oriented_normal(self, origin):
        locked_normal = getattr(self, "_locked_rotor_normal", None)
        source_normal = (locked_normal if locked_normal is not None else
                         self._rotor_normal)
        normal = unit(np.asarray(source_normal, dtype=np.float64))
        # u_H 按论文定义指向无人机侧，搜索方向才是 -u_H。
        plane_reference = self._search_plane_reference()
        if plane_reference is None:
            raise RuntimeError("rotor plane reference is unavailable")
        if np.dot(normal, np.asarray(origin) - plane_reference) < 0.0:
            normal = -normal
        return normal

    def _estimate_ring_radii(self, occupied_keys, normal, origin):
        # 圆环半径完全从占用体素推导，不依赖粗 Hub 或彩色叶片点云。
        # 圆心轴取“当前无人机位置沿锁定法向的直线”；平面参考点只用来
        # 选择转子平面附近的体素，不提供平面内中心坐标。
        plane_reference = self._search_plane_reference()
        if plane_reference is None:
            raise RuntimeError("cannot infer ring radius without rotor plane reference")
        origin = np.asarray(origin, dtype=np.float64)
        axis_plane_point = origin - float(np.dot(
            origin - plane_reference, normal)) * normal
        keys_array = np.asarray(tuple(occupied_keys), dtype=np.float64)
        centers = (keys_array + 0.5) * self.resolution
        plane_rel = centers - plane_reference
        slab = np.abs(plane_rel @ normal) <= self.map_scale_plane_half_depth
        axis_rel = centers[slab] - axis_plane_point
        planar = axis_rel - np.outer(axis_rel @ normal, normal)
        values = np.linalg.norm(planar, axis=1)
        values = values[np.isfinite(values) & (values >= self.min_ring_radius)]
        if len(values) < 3 * self.min_scale_points:
            raise RuntimeError("cannot infer a model-independent ring radius")
        low = float(np.percentile(values, 25.0))
        high = float(np.percentile(values, 60.0))

        low = max(self.min_ring_radius, low)
        high = max(low, high)
        if high - low < self.resolution:
            radii = np.array([(low + high) * 0.5], dtype=np.float64)
        else:
            radii = np.linspace(low, high, self.ring_candidate_count)
        # 优先试公共区间中部，但每个半径仍独立聚类，绝不混合。
        midpoint = 0.5 * (low + high)
        ordered = sorted((float(value) for value in radii),
                         key=lambda value: abs(value - midpoint))
        return ordered

    def _locked_radius_schedule(self):
        """返回已验证半径；严格模式下会话内只允许这一物理尺度。"""
        if self._locked_ring_radius is None:
            return None
        if getattr(self, "strict_ring_radius_lock", True):
            return [float(self._locked_ring_radius)]
        step = self.locked_radius_neighbor_step
        radii = [float(self._locked_ring_radius)]
        for index in range(1, self.locked_radius_neighbor_count + 1):
            offset = index * step
            radii.extend((self._locked_ring_radius + offset,
                          self._locked_ring_radius - offset))
        # 去重也避免在最小允许半径处产生无意义的负半径采样。
        unique = []
        for radius in radii:
            radius = max(self.min_ring_radius, float(radius))
            if not any(abs(radius - known) < 0.25 * self.resolution
                       for known in unique):
                unique.append(radius)
        return unique

    def _ring_radii_for_snapshot(self, occupied_keys, normal, origin):
        """优先复用会话尺度，只有没有可用尺度时才扫描整张占用图。"""
        locked = self._locked_radius_schedule()
        if locked is not None:
            return locked, True
        if self._radius_candidates is None:
            self._radius_candidates = self._estimate_ring_radii(
                occupied_keys, normal, origin)
        return list(self._radius_candidates), False

    def _remember_successful_radius(self, radius):
        radius = float(radius)
        if (getattr(self, "strict_ring_radius_lock", True) and
                self._locked_ring_radius is not None):
            # 严格锁定后绝不让相邻候选或地图覆盖变化改写物理切片半径。
            return
        self._locked_ring_radius = radius
        self._locked_radius_failures = 0
        rospy.loginfo("Fermat ring radius locked for session: %.3fm", radius)

    def _depth_indices_near_coarse_plane(self, distance_to_plane,
                                         search_depth, depth_count):
        """按“粗平面、略过平面、略在前方”的顺序给出局部深度层。"""
        if not self.coarse_plane_local_search or depth_count <= 1:
            return list(range(depth_count))
        anchor_depth = clamp(distance_to_plane, 0.0, search_depth)
        anchor_index = int(round(anchor_depth / self.depth_step))
        anchor_index = max(0, min(depth_count - 1, anchor_index))
        max_offset = max(1, int(math.ceil(
            self.coarse_plane_local_band / self.depth_step)))
        indices = []
        seen = set()
        # 优先正偏移：粗平面通常位于叶片可见表面的略前方，真实 BRI 可能
        # 比它再远一两个体素；再检查前方偏移。
        for offset in range(max_offset + 1):
            candidates = ((anchor_index,) if offset == 0 else
                          (anchor_index + offset, anchor_index - offset))
            for index in candidates:
                if 0 <= index < depth_count and index not in seen:
                    seen.add(index)
                    indices.append(index)
        return indices

    def _sample_occupied_ring(self, center, radius, v1, v2, normal,
                              occupied_keys):
        circumference = 2.0 * math.pi * radius
        sample_count = max(24, int(math.ceil(circumference / self.arc_step)))
        # 法向误差在叶尖处按 r*sin(error) 放大。查询窄管而非单一体素层，
        # 使三片叶片在略有倾斜的估计平面中仍能落入同一搜索层。
        normal_tolerance = (self.ring_normal_base_tolerance +
                            radius * math.sin(self.ring_normal_uncertainty_rad))
        normal_step = max(0.5 * self.resolution, self.arc_step)
        normal_count = max(0, int(math.ceil(normal_tolerance / normal_step)))
        normal_offsets = [index * normal_step
                          for index in range(-normal_count, normal_count + 1)]
        hit_keys = set()
        visual_ring = []
        visual_stride = max(1, sample_count // 240)
        for index in range(sample_count):
            theta = 2.0 * math.pi * float(index) / float(sample_count)
            sample = (center + radius * math.cos(theta) * v1 +
                      radius * math.sin(theta) * v2)
            if index % visual_stride == 0:
                visual_ring.append(sample)
            for normal_offset in normal_offsets:
                query = sample + normal_offset * normal
                key_array = np.floor(query * self.inv_resolution).astype(np.int64)
                key = (int(key_array[0]), int(key_array[1]), int(key_array[2]))
                if key in occupied_keys:
                    hit_keys.add(key)
        if not hit_keys:
            return np.empty((0, 3), dtype=np.float64), visual_ring
        # 用真实占用体素中心作为 BRI 点；同一 key 只计一次。
        hits = (np.asarray(sorted(hit_keys), dtype=np.float64) + 0.5) * self.resolution
        return hits, visual_ring

    @staticmethod
    def _triangle_angles(points):
        angles = []
        for index in range(3):
            vertex = points[index]
            left = points[(index + 1) % 3] - vertex
            right = points[(index + 2) % 3] - vertex
            denom = float(np.linalg.norm(left) * np.linalg.norm(right))
            if denom <= 1.0e-12:
                return None
            cosine = clamp(np.dot(left, right) / denom, -1.0, 1.0)
            angles.append(math.degrees(math.acos(cosine)))
        return angles

    @staticmethod
    def _strict_fermat_2d(points):
        """三内角均小于120度时，用第一费马点的重心坐标闭式解。"""
        points = np.asarray(points, dtype=np.float64).reshape((3, 2))
        angles_deg = FermatHubOptimizer._triangle_angles(points)
        if angles_deg is None or max(angles_deg) >= 120.0:
            raise RuntimeError("strict Fermat point requires all angles below 120deg")
        opposite_lengths = np.asarray([
            np.linalg.norm(points[(index + 1) % 3] -
                           points[(index + 2) % 3])
            for index in range(3)], dtype=np.float64)
        denominators = np.sin(np.radians(angles_deg) + math.pi / 3.0)
        if (not np.all(np.isfinite(denominators)) or
                np.min(np.abs(denominators)) <= 1.0e-12):
            raise RuntimeError("strict Fermat point is numerically singular")
        # 第一费马点的三线坐标为 csc(A+60):csc(B+60):csc(C+60)，
        # 转为重心坐标时分别乘对应对边长度。
        weights = opposite_lengths / denominators
        weight_sum = float(np.sum(weights))
        fermat = np.sum(points * weights[:, None], axis=0) / weight_sum
        if not np.all(np.isfinite(fermat)):
            raise RuntimeError("strict Fermat point is non-finite")
        return fermat

    def _front_reference_directions(self, normal):
        if (not self.validate_front_directions or self._latest_blade_pts is None or
                self._latest_blade_labels is None):
            return None
        plane_reference = self._search_plane_reference()
        if plane_reference is None:
            return None
        relative = self._latest_blade_pts - plane_reference
        planar = relative - np.outer(relative @ normal, normal)
        radii = np.linalg.norm(planar, axis=1)
        references = []
        for label in range(3):
            mask = ((self._latest_blade_labels == label) & np.isfinite(radii) &
                    (radii >= self.min_ring_radius))
            if np.count_nonzero(mask) < self.min_scale_points:
                return None
            label_radii = radii[mask]
            outer = label_radii >= np.percentile(label_radii, 50.0)
            vectors = planar[mask][outer]
            vector_norms = np.linalg.norm(vectors, axis=1)
            vectors = vectors[vector_norms > 1.0e-9]
            vector_norms = vector_norms[vector_norms > 1.0e-9]
            if len(vectors) < self.min_scale_points:
                return None
            reference = unit(np.sum(vectors / vector_norms[:, None], axis=0))
            if np.linalg.norm(reference) < 0.5:
                return None
            references.append(reference)
        return references

    @staticmethod
    def _match_direction_sets(candidate_directions, reference_directions):
        best = None
        for permutation in itertools.permutations(range(3)):
            errors = []
            for reference_index, candidate_index in enumerate(permutation):
                cosine = clamp(np.dot(reference_directions[reference_index],
                                      candidate_directions[candidate_index]), -1.0, 1.0)
                errors.append(math.degrees(math.acos(cosine)))
            score = (max(errors), sum(errors))
            if best is None or score < best[0]:
                best = (score, errors)
        return best[1]

    def _cluster_one_layer(self, hits, center, v1, v2, normal, radius,
                           reference_directions=None):
        if len(hits) < 3 * self.min_cluster_points:
            return None
        relative = hits - center
        points_2d = np.column_stack((relative @ v1, relative @ v2))
        for eps in self.dbscan_eps:
            labels = DBSCAN(
                eps=eps, min_samples=self.dbscan_min_samples).fit_predict(points_2d)
            cluster_labels = sorted(set(int(label) for label in labels if label >= 0))
            # 论文要求当前这一层恰好是三个 BRI cluster；不能从 N 个中挑三个。
            if len(cluster_labels) != 3:
                continue
            centers_2d = []
            axial_centers = []
            axial_spreads = []
            cluster_sizes = []
            for label in cluster_labels:
                cluster_mask = labels == label
                cluster = points_2d[cluster_mask]
                cluster_axial = relative[cluster_mask] @ normal
                if len(cluster) < self.min_cluster_points:
                    break
                median = np.median(cluster, axis=0)
                distances = np.linalg.norm(cluster - median, axis=1)
                if len(cluster) >= 5:
                    keep = distances <= np.percentile(distances, 80.0)
                    cluster = cluster[keep]
                    cluster_axial = cluster_axial[keep]
                centers_2d.append(np.mean(cluster, axis=0))
                axial_centers.append(float(np.median(cluster_axial)))
                axial_spreads.append(float(np.ptp(cluster_axial))
                                     if len(cluster_axial) > 1 else 0.0)
                cluster_sizes.append(int(np.count_nonzero(labels == label)))
            if len(centers_2d) != 3:
                continue
            centers_2d = np.asarray(centers_2d, dtype=np.float64)
            # 排序只用于确定消息顺序，不参与“选哪三个簇”的判断。
            order = np.argsort(np.arctan2(centers_2d[:, 1], centers_2d[:, 0]))
            centers_2d = centers_2d[order]
            axial_centers = [axial_centers[int(index)] for index in order]
            axial_spreads = [axial_spreads[int(index)] for index in order]
            cluster_sizes = [cluster_sizes[int(index)] for index in order]

            # 三个 BRI 必须能由同一个薄转子平面解释。法向允许量同时考虑
            # 体素离散误差与粗法向在当前半径处产生的 r*sin(delta) 偏差。
            axial_limit = (self.axial_consistency_voxels * self.resolution +
                           radius * math.sin(self.ring_normal_uncertainty_rad))
            axial_center_spread = float(np.ptp(axial_centers))
            if (axial_center_spread > axial_limit or
                    max(axial_spreads) > axial_limit):
                continue

            twice_area = abs(float(np.cross(
                centers_2d[1] - centers_2d[0],
                centers_2d[2] - centers_2d[0])))
            if 0.5 * twice_area < self.min_triangle_area_ratio * radius * radius:
                continue
            triangle_angles = self._triangle_angles(centers_2d)
            if triangle_angles is None or max(triangle_angles) >= self.max_triangle_angle_deg:
                continue
            try:
                fermat_2d = self._strict_fermat_2d(centers_2d)
            except RuntimeError:
                continue
            axial_correction = float(np.median(axial_centers))
            effective_center = center + axial_correction * normal
            centers_3d = [effective_center + point_2d[0] * v1 + point_2d[1] * v2
                          for point_2d in centers_2d]
            fermat_3d = (effective_center + fermat_2d[0] * v1 +
                         fermat_2d[1] * v2)
            directions = [unit(point_3d - fermat_3d) for point_3d in centers_3d]
            if any(np.linalg.norm(direction) < 0.5 for direction in directions):
                continue
            ray_errors = []
            for first in range(3):
                for second in range(first + 1, 3):
                    cosine = clamp(np.dot(directions[first], directions[second]),
                                   -1.0, 1.0)
                    ray_errors.append(abs(
                        math.degrees(math.acos(cosine)) - 120.0))
            if max(ray_errors) > self.fermat_ray_tolerance_deg:
                continue
            front_errors = None
            if reference_directions is not None:
                front_errors = self._match_direction_sets(
                    directions, reference_directions)
                if max(front_errors) > self.front_direction_tolerance_deg:
                    continue
            return {
                "fermat_hub": fermat_3d,
                "bri_centers_3d": centers_3d,
                "directions": directions,
                "cluster_sizes": cluster_sizes,
                "triangle_angles": triangle_angles,
                "front_direction_errors": front_errors,
                "layer_axial_correction": axial_correction,
                "layer_axial_center_spread": axial_center_spread,
                "layer_axial_cluster_spreads": axial_spreads,
                "fermat_ray_errors": ray_errors,
                "eps_used": eps,
                "quality": (
                    min(cluster_sizes), sum(cluster_sizes),
                    -max(front_errors) if front_errors is not None else -180.0,
                    -eps),
            }
        return None

    def _process_paper_snapshot(self, occupied_keys, revision, origin):
        normal = self._oriented_normal(origin)
        v1, v2 = self.build_plane_basis(normal)
        plane_reference = self._search_plane_reference()
        if plane_reference is None:
            raise RuntimeError("rotor plane reference is unavailable")
        reference_directions = self._front_reference_directions(normal)
        if (self.validate_front_directions and
                self.require_front_direction_reference and
                reference_directions is None):
            raise RuntimeError(
                "three colored front-stage blade directions are unavailable; "
                "refusing unsafe map-only three-cluster fallback")
        distance_to_coarse_plane = float(np.dot(
            origin - plane_reference, normal))
        if distance_to_coarse_plane < -self.search_margin:
            raise RuntimeError("UAV lies behind the estimated rotor plane")
        search_depth = max(0.0, distance_to_coarse_plane) + self.search_margin
        if self.max_search_depth > 0.0:
            search_depth = min(search_depth, self.max_search_depth)
        depth_count = max(1, int(math.ceil(search_depth / self.depth_step)) + 1)
        local_depth_indices = self._depth_indices_near_coarse_plane(
            distance_to_coarse_plane, search_depth, depth_count)
        full_depth_indices = list(range(depth_count))

        def search(radii, depth_indices, search_mode):
            # 一个候选圆必须保持尺寸不变并沿法向扫完所有深度层；只有该
            # 尺寸在整段深度都无法切出三片叶片时，首轮才允许换下一个
            # 候选。取得首个合法 BRI 后，该半径由会话严格锁定。
            for radius in radii:
                for depth_index in depth_indices:
                    depth = min(search_depth, depth_index * self.depth_step)
                    center = origin - depth * normal
                    hits, ring_points = self._sample_occupied_ring(
                        center, radius, v1, v2, normal, occupied_keys)
                    solved = self._cluster_one_layer(
                        hits, center, v1, v2, normal, radius,
                        reference_directions=reference_directions)
                    if solved is None:
                        continue
                    solved.update({
                        "search_plane_reference": plane_reference.copy(),
                        "search_origin": origin.copy(),
                        "search_center": center.copy(),
                        "search_depth": depth,
                        "ring_radius": radius,
                        "ring_points": ring_points,
                        "bri_hits": hits,
                        "normal": normal.copy(),
                        "v1": v1.copy(),
                        "v2": v2.copy(),
                        "map_revision": revision,
                        "depth_search_mode": search_mode,
                        "depth_layers_examined": len(depth_indices),
                    })
                    # 论文的逐层搜索一旦得到合法的三簇 BRI 即结束。此前
                    # 继续比较全部半径会把同一地图的耗时放大数倍。
                    return solved
            return None

        def search_near_plane_then_fallback(radii):
            result = search(radii, local_depth_indices, "coarse_plane_local")
            if result is not None or len(local_depth_indices) == depth_count:
                return result
            # 粗平面可能因遮挡/初始拟合偏差落在搜索带外。此时保留从
            # p_H,F 向前逐层扫描的安全回退，不会把快速路径变成硬假设。
            return search(radii, full_depth_indices, "full_depth_fallback")

        radii, used_locked_radius = self._ring_radii_for_snapshot(
            occupied_keys, normal, origin)
        result = search_near_plane_then_fallback(radii)
        if result is None and used_locked_radius:
            self._locked_radius_failures += 1
            if getattr(self, "strict_ring_radius_lock", True):
                raise RuntimeError(
                    "strictly locked ring radius %.3fm had no valid BRI solution; "
                    "keeping the same radius for the next map" %
                    self._locked_ring_radius)
            if self._locked_radius_failures >= self.locked_radius_fallback_failures:
                # 只有连续若干张图都无法在锁定尺度附近恢复三簇时，才允许
                # 再次遍历所有占用体素并更新候选库；这既能适应真实尺度改变，
                # 又不会因地图增量覆盖导致半径抖动。
                self._radius_candidates = self._estimate_ring_radii(
                    occupied_keys, normal, origin)
                result = search_near_plane_then_fallback(self._radius_candidates)
            else:
                raise RuntimeError(
                    "locked ring radius %.3fm had no valid BRI solution (%d/%d)" %
                    (self._locked_ring_radius, self._locked_radius_failures,
                     self.locked_radius_fallback_failures))
        if result is not None:
            self._remember_successful_radius(result["ring_radius"])
            return result
        raise RuntimeError(
            "no single depth/radius produced exactly three valid BRI clusters")

    @staticmethod
    def _match_result_directions(current, previous):
        current_directions = current["directions"]
        previous_directions = previous["directions"]
        best = None
        for permutation in itertools.permutations(range(3)):
            errors = []
            for previous_index, current_index in enumerate(permutation):
                cosine = clamp(np.dot(previous_directions[previous_index],
                                      current_directions[current_index]), -1.0, 1.0)
                errors.append(math.degrees(math.acos(cosine)))
            score = (max(errors), sum(errors))
            if best is None or score < best[0]:
                best = (score, permutation, errors)
        permutation = best[1]
        matched = copy.deepcopy(current)
        matched["directions"] = [current["directions"][index]
                                 for index in permutation]
        matched["bri_centers_3d"] = [current["bri_centers_3d"][index]
                                     for index in permutation]
        matched["cluster_sizes"] = [current["cluster_sizes"][index]
                                    for index in permutation]
        return matched, best[2]

    def _geometry_convergence_metrics(self, result, previous, direction_errors):
        """返回外层物理迭代的联合收敛判据和可诊断量。"""
        hub_change = float(np.linalg.norm(
            result["fermat_hub"] - previous["fermat_hub"]))
        reference_radius = min(
            float(result["ring_radius"]), float(previous["ring_radius"]))
        hub_threshold = max(
            self.hub_convergence_voxels * self.resolution,
            self.hub_convergence_ring_ratio * reference_radius)
        normal_cosine = clamp(
            np.dot(result["normal"], previous["normal"]), -1.0, 1.0)
        normal_error = math.degrees(math.acos(normal_cosine))
        converged = (
            max(direction_errors) <= self.convergence_angle_deg and
            hub_change <= hub_threshold and
            normal_error <= self.normal_convergence_deg)
        return converged, hub_change, hub_threshold, normal_error

    def _handle_outer_result(self, result):
        direction_errors = None
        hub_change = float("inf")
        hub_threshold = float("nan")
        normal_error = float("inf")
        if self._previous_result is not None:
            result, direction_errors = self._match_result_directions(
                result, self._previous_result)
            converged, hub_change, hub_threshold, normal_error = \
                self._geometry_convergence_metrics(
                    result, self._previous_result, direction_errors)
        else:
            converged = False
        self._outer_iteration += 1
        result["outer_iteration"] = self._outer_iteration
        if direction_errors is not None:
            rospy.loginfo(
                "outer iteration %d: direction errors=[%.3f, %.3f, %.3f]deg "
                "hub_change=%.3f/%.3fm normal_change=%.3f/%.3fdeg",
                self._outer_iteration, direction_errors[0], direction_errors[1],
                direction_errors[2], hub_change, hub_threshold,
                normal_error, self.normal_convergence_deg)

        normal = result["normal"]
        next_target = self._make_target(result["fermat_hub"], normal)
        next_position = np.array((next_target.pose.position.x,
                                  next_target.pose.position.y,
                                  next_target.pose.position.z))
        correction = float(np.linalg.norm(next_position - self._search_origin))
        max_correction = max(
            6.0 * self.resolution,
            self.max_target_step_ratio * result["ring_radius"])
        if correction > max_correction:
            self._fail(
                "refined target correction %.2fm exceeds adaptive limit %.2fm" %
                (correction, max_correction))
            return

        # 从第二轮起，搜索深度与法向符号均以最近一次有效 Fermat Hub
        # 为参考；切片半径保持会话锁定。整个流程不存在粗 Hub 输入。
        self._hub_reference = np.asarray(result["fermat_hub"], dtype=np.float64).copy()

        if converged:
            geometry_identity = self._publish_paper_geometry(result)
            self._converged_identity_pub.publish(geometry_identity)
            self._converged_pub.publish(Bool(data=True))
            # 最后再对齐一次当前收敛 Hub；该 ACK 不再触发新的地图搜索。
            self._activate_target(
                next_target, self.WAIT_FINAL, "final converged Fermat hub",
                final_target=True)
            rospy.loginfo(
                "FERMAT_GEOMETRY_CONVERGED after %d physical iterations",
                self._outer_iteration)
            return

        if self._outer_iteration >= self.max_outer_iterations:
            self._fail(
                "maximum outer iterations reached without geometry convergence")
            return
        self._publish_paper_geometry(result)
        self._converged_identity_pub.publish(Header())
        self._converged_pub.publish(Bool(data=False))
        self._previous_result = copy.deepcopy(result)
        self._activate_target(
            next_target, self.WAIT_TARGET,
            "Fermat refinement iteration %d" % self._outer_iteration)

    def _publish_paper_geometry(self, result):
        now = rospy.Time.now()
        if now == rospy.Time(0):
            now = rospy.Time(1, 0)
        if now <= self._last_geometry_stamp:
            now = rospy.Time(
                self._last_geometry_stamp.secs,
                self._last_geometry_stamp.nsecs + 1)
        self._last_geometry_stamp = now
        hub = np.asarray(result["fermat_hub"], dtype=np.float64)
        hub_message = PointStamped()
        hub_message.header.frame_id = self.frame_id
        hub_message.header.stamp = now
        hub_message.point = make_point(*hub)
        self._hub_pub.publish(hub_message)
        self._hub_center_pub.publish(hub_message)

        directions = PoseArray()
        directions.header = copy.deepcopy(hub_message.header)
        bri_points = PoseArray()
        bri_points.header = copy.deepcopy(hub_message.header)
        for direction, center in zip(result["directions"],
                                     result["bri_centers_3d"]):
            direction_pose = Pose()
            direction_pose.position = make_point(*direction)
            direction_pose.orientation.w = 1.0
            directions.poses.append(direction_pose)
            bri_pose = Pose()
            bri_pose.position = make_point(*center)
            bri_pose.orientation.w = 1.0
            bri_points.poses.append(bri_pose)
        self._blade_direction_pub.publish(directions)
        self._bri_points_pub.publish(bri_points)
        normal_message = Vector3Stamped()
        normal_message.header = copy.deepcopy(hub_message.header)
        normal_message.vector.x = float(result["normal"][0])
        normal_message.vector.y = float(result["normal"][1])
        normal_message.vector.z = float(result["normal"][2])
        self._oriented_normal_pub.publish(normal_message)
        self._vis_pub.publish(self._paper_markers(result, now))
        identity = copy.deepcopy(hub_message.header)
        identity.seq = int(result["outer_iteration"])
        return identity

    def _paper_markers(self, result, stamp):
        markers = MarkerArray()
        delete = Marker()
        delete.action = Marker.DELETEALL
        markers.markers.append(delete)

        def marker(marker_id, marker_type):
            item = Marker()
            item.header.frame_id = self.frame_id
            item.header.stamp = stamp
            item.ns = "paper_fermat"
            item.id = marker_id
            item.type = marker_type
            item.action = Marker.ADD
            item.pose.orientation.w = 1.0
            return item

        ring = marker(1, Marker.LINE_STRIP)
        ring.scale.x = max(0.03, 0.25 * self.resolution)
        ring.color.r = 0.15; ring.color.g = 0.75; ring.color.b = 1.0; ring.color.a = 0.7
        ring.points = [make_point(*point_xyz) for point_xyz in result["ring_points"]]
        if ring.points:
            ring.points.append(copy.deepcopy(ring.points[0]))
        markers.markers.append(ring)

        hits = marker(2, Marker.SPHERE_LIST)
        hits.scale.x = hits.scale.y = hits.scale.z = max(0.08, self.resolution)
        hits.color.r = 0.75; hits.color.b = 1.0; hits.color.a = 0.75
        hits.points = [make_point(*point_xyz) for point_xyz in result["bri_hits"]]
        markers.markers.append(hits)

        centers = marker(3, Marker.SPHERE_LIST)
        centers.scale.x = centers.scale.y = centers.scale.z = max(0.25, 1.5 * self.resolution)
        centers.color.r = 1.0; centers.color.g = 0.75; centers.color.a = 1.0
        centers.points = [make_point(*point_xyz)
                          for point_xyz in result["bri_centers_3d"]]
        markers.markers.append(centers)

        triangle = marker(4, Marker.LINE_STRIP)
        triangle.scale.x = max(0.04, 0.3 * self.resolution)
        triangle.color.r = 1.0; triangle.color.g = 0.8; triangle.color.a = 0.9
        triangle.points = [make_point(*point_xyz)
                           for point_xyz in result["bri_centers_3d"]]
        triangle.points.append(copy.deepcopy(triangle.points[0]))
        markers.markers.append(triangle)

        hub = marker(5, Marker.SPHERE)
        hub.pose.position = make_point(*result["fermat_hub"])
        hub.scale.x = hub.scale.y = hub.scale.z = max(0.35, 2.0 * self.resolution)
        hub.color.r = 1.0; hub.color.a = 1.0
        markers.markers.append(hub)

        origin = marker(7, Marker.SPHERE)
        origin.pose.position = make_point(*result["search_origin"])
        origin.scale.x = origin.scale.y = origin.scale.z = max(0.2, self.resolution)
        origin.color.g = 1.0; origin.color.a = 0.9
        markers.markers.append(origin)

        rays = marker(8, Marker.LINE_LIST)
        rays.scale.x = max(0.04, 0.3 * self.resolution)
        rays.color.g = 1.0; rays.color.a = 0.85
        for center in result["bri_centers_3d"]:
            rays.points.append(make_point(*result["fermat_hub"]))
            rays.points.append(make_point(*center))
        markers.markers.append(rays)

        status = marker(9, Marker.TEXT_VIEW_FACING)
        status.pose.position = make_point(*(
            result["fermat_hub"] + np.array((0.0, 0.0,
                                               max(0.8, 0.15 * result["ring_radius"])))))
        status.scale.z = max(0.35, 2.0 * self.resolution)
        status.color.g = 1.0; status.color.a = 1.0
        status.text = (
            "Paper Fermat iter=%d map=%d\n"
            "depth=%.2fm radius=%.2fm clusters=3" %
            (result.get("outer_iteration", self._outer_iteration),
             result["map_revision"], result["search_depth"], result["ring_radius"]))
        markers.markers.append(status)
        return markers

# ============================================================================
# 入口
# ============================================================================

if __name__ == "__main__":
    rospy.init_node("fermat_hub_optimizer")
    try:
        FermatHubOptimizer()
        rospy.spin()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        pass
'''


# =============================================================================
# 展开源码 3/3：blade_rest_angle_estimator.py
# =============================================================================
_BLADE_REST_ANGLE_ESTIMATOR_SOURCE = r'''
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在 Fermat 外层物理迭代收敛后估计论文定义的转子停机角。"""

import math
import threading

import numpy as np
import rospy
from geometry_msgs.msg import PointStamped, PoseArray, Vector3Stamped
from std_msgs.msg import Bool, Float32, Float32MultiArray, Header, String
from visualization_msgs.msg import Marker, MarkerArray


# ============================= 可调参数 =============================
BLADE_SPACING_TARGET_DEG = 120.0
BLADE_SPACING_TOLERANCE_DEG = 15.0
ARROW_LENGTH_M = 8.0
ZERO_AXIS_LENGTH_M = 3.0
PROCESS_RATE_HZ = 5.0


def unit(vector):
    norm = float(np.linalg.norm(vector))
    return vector / norm if norm > 1.0e-9 else None


class BladeRestAngleEstimator:
    """只在独立 Fermat 外层迭代收敛后发布最终停机角。"""

    def __init__(self):
        self._geometry_lock = threading.RLock()
        self.hub = None
        self.hub_identity = None
        self.normal = None
        self.normal_identity = None
        self.directions = None
        self.direction_identity = None
        self.tower_reference = None
        self.tower_reference_frame = ""
        self.tower_reference_point_identity = None
        self.tower_reference_identity = None
        self.tower_reference_ready = False
        self.frame_id = "map"
        self.geometry_converged = False
        self.converged_iteration = 0
        self.converged_identity = None
        self._published_signature = None
        self.allow_gravity_fallback = bool(rospy.get_param(
            "~rest_angle/allow_gravity_fallback", False))

        rospy.Subscriber("/hub_center", PointStamped, self._hub_cb,
                         queue_size=1)
        rospy.Subscriber("/blade_direction", PoseArray, self._direction_cb,
                         queue_size=1)
        rospy.Subscriber("/wtb/blade_inspection/oriented_rotor_normal",
                         Vector3Stamped, self._normal_cb, queue_size=1)
        self.tower_reference_topic = rospy.get_param(
            "~rest_angle/tower_reference_topic",
            "/wtb/tower_profile/axis_reference")
        self.tower_reference_ready_topic = rospy.get_param(
            "~rest_angle/tower_reference_ready_topic",
            "/wtb/tower_profile/ready")
        self.tower_reference_identity_topic = rospy.get_param(
            "~rest_angle/tower_reference_identity_topic",
            "/wtb/tower_profile/axis_reference_identity")
        self.require_tower_reference_ready = bool(rospy.get_param(
            "~rest_angle/require_tower_reference_ready", True))
        rospy.Subscriber(self.tower_reference_topic, PointStamped,
                         self._tower_reference_cb, queue_size=1)
        rospy.Subscriber(self.tower_reference_identity_topic, Header,
                         self._tower_reference_identity_cb, queue_size=1)
        if self.tower_reference_ready_topic:
            rospy.Subscriber(self.tower_reference_ready_topic, Bool,
                             self._tower_reference_ready_cb, queue_size=1)
        rospy.Subscriber("/wtb/blade_inspection/geometry_converged", Bool,
                         self._geometry_converged_cb, queue_size=1)
        rospy.Subscriber(
            "/wtb/blade_inspection/geometry_converged_identity", Header,
            self._converged_identity_cb, queue_size=1)

        # blade_id为可读编号/状态，rest_angle依次保存Blade1~3角度。
        self.blade_id_pub = rospy.Publisher("/blade_id", String,
                                            queue_size=1, latch=True)
        self.rest_angle_pub = rospy.Publisher(
            "/rest_angle", Float32MultiArray, queue_size=1, latch=True)
        self.rotor_rest_angle_pub = rospy.Publisher(
            "/wtb/blade_inspection/rotor_rest_angle", Float32,
            queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher(
            "/blade_rest_angle_markers", MarkerArray,
            queue_size=1, latch=True)
        self.timer = rospy.Timer(rospy.Duration(1.0 / PROCESS_RATE_HZ),
                                 self._timer_cb)
        rospy.loginfo(
            "paper blade rest-angle estimator ready; waiting for geometry_converged")

    @staticmethod
    def _header_identity(header):
        # 嵌套Header.seq会被rospy Publisher覆盖，不能作为业务迭代ID。
        return (int(header.stamp.to_nsec()),
                str(header.frame_id or "").lstrip("/"))

    def _hub_cb(self, msg):
        hub = np.array((msg.point.x, msg.point.y, msg.point.z), dtype=np.float64)
        if not np.all(np.isfinite(hub)):
            with self._geometry_lock:
                self.hub = None
                self.hub_identity = None
            rospy.logwarn_throttle(2.0, "停机角FAIL: hub_center非有限值")
            return
        with self._geometry_lock:
            self.hub = hub
            self.hub_identity = self._header_identity(msg.header)

    def _normal_cb(self, msg):
        normal = unit(np.array((msg.vector.x, msg.vector.y, msg.vector.z),
                               dtype=np.float64))
        if normal is None or not np.all(np.isfinite(normal)):
            with self._geometry_lock:
                self.normal = None
                self.normal_identity = None
            rospy.logwarn_throttle(2.0, "停机角FAIL: 转子法向无效")
            return
        with self._geometry_lock:
            self.normal = normal
            self.normal_identity = self._header_identity(msg.header)

    def _direction_cb(self, msg):
        if len(msg.poses) != 3:
            with self._geometry_lock:
                self.directions = None
                self.direction_identity = None
            rospy.logwarn_throttle(
                2.0, "停机角FAIL: blade_direction数量=%d，不等于3",
                len(msg.poses))
            return
        directions = []
        for pose in msg.poses:
            direction = unit(np.array((pose.position.x, pose.position.y,
                                       pose.position.z), dtype=np.float64))
            if direction is None:
                with self._geometry_lock:
                    self.directions = None
                    self.direction_identity = None
                rospy.logwarn_throttle(2.0, "停机角FAIL: 存在零长度叶片方向")
                return
            directions.append(direction)
        with self._geometry_lock:
            self.directions = directions
            self.direction_identity = self._header_identity(msg.header)

    def _tower_reference_cb(self, msg):
        reference = np.array(
            (msg.point.x, msg.point.y, msg.point.z), dtype=np.float64)
        if not np.all(np.isfinite(reference)):
            with self._geometry_lock:
                self.tower_reference = None
                self.tower_reference_frame = ""
                self.tower_reference_point_identity = None
            rospy.logwarn_throttle(2.0, "停机角FAIL: 塔筒参考点非有限值")
            return
        with self._geometry_lock:
            self.tower_reference = reference
            self.tower_reference_frame = str(
                msg.header.frame_id or "").lstrip("/")
            self.tower_reference_point_identity = self._header_identity(
                msg.header)

    def _tower_reference_identity_cb(self, msg):
        identity = (int(msg.seq), int(msg.stamp.to_nsec()),
                    str(msg.frame_id or "").lstrip("/"))
        if identity[0] <= 0 or identity[1] <= 0 or not identity[2]:
            identity = None
        with self._geometry_lock:
            self.tower_reference_identity = identity

    def _tower_reference_ready_cb(self, msg):
        with self._geometry_lock:
            self.tower_reference_ready = bool(msg.data)
            if not self.tower_reference_ready:
                self.tower_reference = None
                self.tower_reference_frame = ""
                self.tower_reference_point_identity = None
                self.tower_reference_identity = None
                self._published_signature = None

    def _calculate(self):
        if self.hub is None or self.normal is None or self.directions is None:
            return None, "等待hub_center、blade_direction和oriented_rotor_normal"
        if self.converged_identity is None:
            return None, "等待有效的Fermat收敛几何标识"
        identities = (
            self.hub_identity, self.direction_identity, self.normal_identity)
        if any(identity is None for identity in identities):
            return None, "等待带迭代标识的完整Fermat几何"
        expected_stamp = self.converged_identity[1]
        expected_frame = self.converged_identity[2]
        expected_bundle = (expected_stamp, expected_frame)
        if any(identity != expected_bundle for identity in identities):
            return None, "Fermat几何与收敛标识不一致: expected=%s got=%s" % (
                expected_bundle, identities)
        if expected_stamp <= 0 or not expected_frame:
            return None, "Fermat收敛标识时间戳/坐标系无效"
        self.frame_id = expected_frame

        # 论文定义的0度轴是“塔筒方向在转子平面内的投影”。优先使用
        # 已估计的塔顶控制点。默认禁止静默退回重力方向。
        axis_source = None
        axis_vector = None
        hub_frame = str(self.frame_id or "").lstrip("/")
        tower_error = None
        if self.require_tower_reference_ready and not self.tower_reference_ready:
            tower_error = "塔筒轴参考尚未就绪"
        elif self.tower_reference is None:
            tower_error = "塔筒参考点不可用"
        elif (self.tower_reference_point_identity is None or
              self.tower_reference_identity is None):
            tower_error = "等待塔筒参考点与身份同步"
        elif self.tower_reference_identity[1:] != self.tower_reference_point_identity:
            tower_error = "等待同一代塔筒参考点与身份: point=%s identity=%s" % (
                self.tower_reference_point_identity,
                self.tower_reference_identity)
        elif not self.tower_reference_frame or self.tower_reference_frame != hub_frame:
            tower_error = "塔筒参考坐标系不匹配: hub=%s tower=%s" % (
                hub_frame or "<empty>", self.tower_reference_frame or "<empty>")
        else:
            tower_vector = self.tower_reference - self.hub
            tower_planar = unit(
                tower_vector - np.dot(tower_vector, self.normal) * self.normal)
            if tower_planar is not None:
                axis_vector = tower_planar
                axis_source = "tower_projection"
            else:
                tower_error = "塔筒方向在转子平面内的投影退化"
        if axis_vector is None:
            if not self.allow_gravity_fallback:
                return None, tower_error
            axis_vector = np.array((0.0, 0.0, -1.0), dtype=np.float64)
            axis_source = "gravity_fallback_degraded"
        axis0 = unit(axis_vector - np.dot(axis_vector, self.normal) * self.normal)
        if axis0 is None:
            return None, "塔筒/重力方向与转子法向平行，无法建立0度轴"
        axis90 = unit(np.cross(self.normal, axis0))
        if axis90 is None:
            return None, "无法建立90度轴"

        candidates = []
        for direction in self.directions:
            # 再投影一次，消除上游方向的微小法向分量。
            planar = unit(direction - np.dot(direction, self.normal) *
                          self.normal)
            if planar is None:
                return None, "叶片方向垂直于转子平面"
            angle = math.degrees(math.atan2(np.dot(planar, axis90),
                                            np.dot(planar, axis0))) % 360.0
            candidates.append((angle, planar))
        candidates.sort(key=lambda item: item[0])
        angles = [item[0] for item in candidates]
        directions = [item[1] for item in candidates]

        gaps = [(angles[(i + 1) % 3] - angles[i]) % 360.0
                for i in range(3)]
        if any(abs(gap - BLADE_SPACING_TARGET_DEG) >
               BLADE_SPACING_TOLERANCE_DEG for gap in gaps):
            return None, "三叶片角度不满足120°±15°: %s" % (
                ", ".join("%.1f" % gap for gap in gaps))
        return (angles, directions, axis0, axis_source), None

    def _geometry_converged_cb(self, msg):
        value = bool(msg.data)
        with self._geometry_lock:
            if value == self.geometry_converged:
                return
            self.geometry_converged = value
            self._published_signature = None
            if not value:
                self.converged_iteration = 0
                self.converged_identity = None
                self.rest_angle_pub.publish(Float32MultiArray(data=[]))
                self.rotor_rest_angle_pub.publish(Float32(data=float("nan")))
                self.blade_id_pub.publish(
                    String(data="WAITING_FOR_FERMAT_CONVERGENCE"))
            else:
                rospy.loginfo(
                    "geometry_converged received; calculating rotor rest angle")

    def _converged_identity_cb(self, msg):
        identity = (int(msg.seq), int(msg.stamp.to_nsec()),
                    str(msg.frame_id or "").lstrip("/"))
        with self._geometry_lock:
            if identity[0] <= 0 or identity[1] <= 0 or not identity[2]:
                identity = None
            if identity != self.converged_identity:
                self.converged_identity = identity
                self.converged_iteration = 0 if identity is None else identity[0]
                self._published_signature = None

    def _timer_cb(self, _event):
        with self._geometry_lock:
            if not self.geometry_converged:
                rospy.loginfo_throttle(
                    3.0, "rest angle waiting for independent Fermat outer iterations")
                return
            calculated, error = self._calculate()
            if calculated is None:
                if error.startswith(("等待", "Fermat几何", "Fermat收敛标识")):
                    # 多个latched topic连接建立/换bundle时会短暂乱序；身份校验
                    # 已阻止混算，等待下一回调即可，不发布瞬态“最终失败”。
                    rospy.logwarn_throttle(2.0, "停机角等待同步: %s", error)
                    return
                rospy.logwarn_throttle(2.0, "停机角FAIL: %s", error)
                self._publish_failure(error)
                return
            angles, directions, axis0, axis_source = calculated
            signature_values = list(np.round(self.hub, 5))
            signature_values.append(float(self.converged_iteration))
            signature_values.append(float(
                0 if self.tower_reference_identity is None else
                self.tower_reference_identity[0]))
            signature_values.extend(np.round(axis0, 5))
            for direction in directions:
                signature_values.extend(np.round(direction, 5))
            signature = tuple(float(value) for value in signature_values)
            if signature == self._published_signature:
                return

            self._published_signature = signature
            self._publish(angles, directions, axis0, axis_source)
            rospy.loginfo(
                "ROTOR_REST_ANGLE_FINAL: a_H=%.3fdeg blades=[%.3f, %.3f, %.3f]",
                min(angles), angles[0], angles[1], angles[2])

    def _base_marker(self, marker_id, marker_type, stamp):
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = stamp
        marker.ns = "blade_rest_angle"
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    @staticmethod
    def _point(vector):
        from geometry_msgs.msg import Point
        return Point(float(vector[0]), float(vector[1]), float(vector[2]))

    def _publish(self, angles, directions, axis0, axis_source):
        status = ("REST_ANGLE_CONVERGED_DEGRADED" if
                  axis_source == "gravity_fallback_degraded" else
                  "REST_ANGLE_CONVERGED")
        self.rest_angle_pub.publish(Float32MultiArray(data=angles))
        self.rotor_rest_angle_pub.publish(Float32(data=float(min(angles))))
        self.blade_id_pub.publish(String(data=(
            "%s | Blade1=%.2f deg, Blade2=%.2f deg, Blade3=%.2f deg" %
            (status, angles[0], angles[1], angles[2]))))

        now = rospy.Time.now()
        markers = MarkerArray()
        delete = Marker()
        delete.action = Marker.DELETEALL
        markers.markers.append(delete)

        hub_marker = self._base_marker(0, Marker.SPHERE, now)
        hub_marker.pose.position = self._point(self.hub)
        hub_marker.scale.x = hub_marker.scale.y = hub_marker.scale.z = 0.7
        hub_marker.color.r = 1.0; hub_marker.color.a = 1.0
        markers.markers.append(hub_marker)

        zero = self._base_marker(1, Marker.ARROW, now)
        zero.points = [self._point(self.hub),
                       self._point(self.hub + ZERO_AXIS_LENGTH_M * axis0)]
        zero.scale.x = 0.14; zero.scale.y = 0.35; zero.scale.z = 0.45
        zero.color.g = 1.0; zero.color.a = 1.0
        markers.markers.append(zero)
        zero_text = self._base_marker(2, Marker.TEXT_VIEW_FACING, now)
        zero_text.pose.position = self._point(
            self.hub + (ZERO_AXIS_LENGTH_M + 0.6) * axis0)
        zero_text.scale.z = 0.55
        zero_text.color.g = 1.0; zero_text.color.a = 1.0
        zero_text.text = "0 deg (%s)" % axis_source
        markers.markers.append(zero_text)

        for index, (angle, direction) in enumerate(zip(angles, directions)):
            arrow = self._base_marker(10 + index, Marker.ARROW, now)
            endpoint = self.hub + ARROW_LENGTH_M * direction
            arrow.points = [self._point(self.hub), self._point(endpoint)]
            arrow.scale.x = 0.16; arrow.scale.y = 0.38; arrow.scale.z = 0.48
            arrow.color.b = 1.0; arrow.color.a = 1.0
            markers.markers.append(arrow)
            label = self._base_marker(20 + index,
                                      Marker.TEXT_VIEW_FACING, now)
            label.pose.position = self._point(endpoint + np.array((0, 0, 0.6)))
            label.scale.z = 0.55
            label.color.r = 0.3; label.color.g = 0.8
            label.color.b = 1.0; label.color.a = 1.0
            label.text = "Blade %d\n%.1f deg" % (index + 1, angle)
            markers.markers.append(label)

        status_marker = self._base_marker(30, Marker.TEXT_VIEW_FACING, now)
        status_marker.pose.position = self._point(
            self.hub + np.array((0.0, 0.0, 4.0)))
        status_marker.scale.z = 0.55
        status_marker.color.g = 1.0
        status_marker.color.a = 1.0
        status_marker.text = (
            "Rotor Rest Angle: %s\nzero=%s\n"
            "Blade1=%.1f deg\nBlade2=%.1f deg\nBlade3=%.1f deg" %
            (status, axis_source, angles[0], angles[1], angles[2]))
        markers.markers.append(status_marker)
        self.marker_pub.publish(markers)

    def _publish_failure(self, reason):
        self.blade_id_pub.publish(String(data="FAIL: " + reason))
        self.rest_angle_pub.publish(Float32MultiArray(data=[]))
        self.rotor_rest_angle_pub.publish(Float32(data=float("nan")))
        now = rospy.Time.now()
        marker = self._base_marker(30, Marker.TEXT_VIEW_FACING, now)
        if self.hub is not None:
            marker.pose.position = self._point(
                self.hub + np.array((0.0, 0.0, 4.0)))
        marker.scale.z = 0.55
        marker.color.r = 1.0; marker.color.a = 1.0
        marker.text = "Rotor Rest Angle: FAIL\n" + reason
        markers = MarkerArray()
        delete = Marker(); delete.action = Marker.DELETEALL
        markers.markers.extend((delete, marker))
        self.marker_pub.publish(markers)




if __name__ == "__main__":
    rospy.init_node("blade_rest_angle_estimator")
    BladeRestAngleEstimator()
    rospy.spin()
'''


def _load_expanded_program(filename, source):
    """在独立模块式命名空间中执行一段展开源码。"""
    namespace = {
        "__name__": "_expanded_" + filename[:-3],
        "__file__": filename,
        "__package__": None,
    }
    exec(compile(source, filename, "exec"), namespace)
    return namespace


# 三个原文件末尾的 if __name__ == "__main__" 不会在这里触发，因为每段
# 展开源码都有独立且不等于 "__main__" 的 __name__。
_FRONT_DETECTOR_NAMESPACE = _load_expanded_program(
    "blade_hub_front_detector.py",
    _BLADE_HUB_FRONT_DETECTOR_SOURCE,
)
_FERMAT_OPTIMIZER_NAMESPACE = _load_expanded_program(
    "fermat_hub_optimizer.py",
    _FERMAT_HUB_OPTIMIZER_SOURCE,
)
_REST_ANGLE_NAMESPACE = _load_expanded_program(
    "blade_rest_angle_estimator.py",
    _BLADE_REST_ANGLE_ESTIMATOR_SOURCE,
)

BladeHubFrontDetector = _FRONT_DETECTOR_NAMESPACE["BladeHubFrontDetector"]
FermatHubOptimizer = _FERMAT_OPTIMIZER_NAMESPACE["FermatHubOptimizer"]
BladeRestAngleEstimator = _REST_ANGLE_NAMESPACE["BladeRestAngleEstimator"]


class BladeInspectionPipelineNotImport:
    """持有三个完整展开的处理阶段，保证对象在节点生命周期内有效。"""

    def __init__(self):
        self.front_detector = BladeHubFrontDetector()
        self.hub_optimizer = FermatHubOptimizer()
        self.rest_angle_estimator = BladeRestAngleEstimator()

        rospy.loginfo(
            "blade_inspection_pipeline_not_import ready: "
            "front detector -> Fermat hub optimizer -> rest angle estimator"
        )


def main():
    rospy.init_node("blade_inspection_pipeline_not_import")
    try:
        BladeInspectionPipelineNotImport()
        rospy.spin()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        pass


if __name__ == "__main__":
    main()
