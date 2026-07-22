#!/usr/bin/env python3
"""完整展开、可直接阅读和编辑的三阶段叶片检测流水线。

本文件完整内嵌以下三个程序的当前源码，不导入项目中的源模块：

1. blade_hub_front_detector.py
2. fermat_hub_optimizer.py
3. blade_rest_angle_estimator.py

每段源码都保留独立的模块命名空间，避免同名常量、函数和全局变量互相
覆盖。需要修改某一阶段时，直接编辑下方对应的“展开源码”区域即可。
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
      /wtb/blade_inspection/target_pose  轮毂法向定距目标位姿（PoseStamped）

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
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Vector3, Vector3Stamped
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
        self.target_distance = max(0.1, float(rospy.get_param("~target_distance", 15.0)))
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
        self.require_same_odom_frame = bool(rospy.get_param("~require_same_odom_frame", False))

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

        # 时间连续性状态：始终保留本帧候选值，锁定后仍用它监测大变化。
        self.previous_fit = None
        self.locked_fit = None
        self.fit_stable_count = 0
        self.fit_locked = False
        # 锁定后若出现大变化，不立即切换输出；新候选必须先连续稳定。
        self.fit_update_pending = False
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
        self.hub_pub = rospy.Publisher("/initial_hub", PointStamped, queue_size=1)
        self.target_pose_pub = rospy.Publisher(
            "/wtb/blade_inspection/target_pose", PoseStamped, queue_size=1)
        self.target_ready_pub = rospy.Publisher(
            "/wtb/blade_inspection/target_ready", Bool, queue_size=1, latch=True)
        rospy.Subscriber(self.odom_topic, Odometry, self._odom_cb, queue_size=1)
        rospy.Subscriber(self.climb_stop_topic, Bool, self._climb_stop_cb, queue_size=1)
        rospy.Subscriber(self.cloud_topic, PointCloud2, self._cloud_cb, queue_size=1,
                         buff_size=8 * 1024 * 1024)
        rospy.loginfo("blade_hub_front_detector: cloud=%s odom=%s stop=%s", self.cloud_topic,
                      self.odom_topic, self.climb_stop_topic)

    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        self.drone_position = np.array((p.x, p.y, p.z), dtype=np.float64)
        q = msg.pose.pose.orientation
        qn = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if qn > 1.0e-9:
            x, y, z, w = q.x/qn, q.y/qn, q.z/qn, q.w/qn
            self.drone_rotation = np.array((
                (1.0-2.0*(y*y+z*z), 2.0*(x*y-z*w),     2.0*(x*z+y*w)),
                (2.0*(x*y+z*w),     1.0-2.0*(x*x+z*z), 2.0*(y*z-x*w)),
                (2.0*(x*z-y*w),     2.0*(y*z+x*w),     1.0-2.0*(x*x+y*y)),
            ), dtype=np.float64)
        self.drone_frame = msg.header.frame_id.lstrip("/")

    def _climb_stop_cb(self, msg):
        if self.require_climb_stop and msg.data and not self.inspection_enabled:
            self.inspection_enabled = True
            rospy.loginfo("climb stop received; enabling blade inspection and distance targeting")

    def _cloud_cb(self, msg):
        started = time.time()
        if self.final_locked_result is None:
            self.frame_id = msg.header.frame_id or self.frame_id
        if not self.inspection_enabled:
            self.target_ready_pub.publish(Bool(data=False))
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
                # hard lock之后不再允许后台候选触发替换流程。
                self.fit_update_pending = False
                self.final_locked_result["fit_update_pending"] = False
                rospy.loginfo("blade detector HARD LOCK engaged; future cloud fits disabled")
            self._publish(result, msg.header)
            rospy.loginfo_throttle(
                2.0, "blade detector: n=%d blades=%d aligned=%s conf=%.2f dt=%dms",
                len(pts), result["blade_count"], self.aligned, result["confidence"],
                int(1000.0 * (time.time() - started)))
        except Exception as exc:  # ROS 节点不能因一帧坏数据退出
            rospy.logwarn_throttle(2.0, "blade detector frame failed: %s", str(exc))
            self._failure("处理异常: %s" % str(exc)[:80], msg.header)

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
                        PLANE_RANSAC_MAX_HUB_DISTANCE_M):
                    continue
                inliers = np.abs((pts - a).dot(candidate_normal)) <= \
                    PLANE_RANSAC_DISTANCE_M
                if best_inliers is None or np.count_nonzero(inliers) > \
                        np.count_nonzero(best_inliers):
                    best_inliers = inliers
        if (best_inliers is not None and
                np.count_nonzero(best_inliers) >=
                max(self.min_blade_points * 3,
                    int(PLANE_RANSAC_MIN_INLIER_RATIO * len(pts)))):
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
        return labels, dirs, radius, hub_r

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
        return axes, common_outer, equal_count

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
            width = median + BLADE_CORRIDOR_MAD_SCALE * robust_sigma
            width = min(BLADE_CORRIDOR_MAX_WIDTH_M,
                        max(BLADE_CORRIDOR_MIN_WIDTH_M, width))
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
        labels, _, radius, hub_r = self._phase_cluster(xy, center2)
        # 轮毂位置只由三条独立、径向均衡后的鲁棒叶片轴等权求交得到。
        # 真实叶片宽且弯曲，雷达只看到单侧表面，不能强迫三条点云中心线
        # 精确相差120度；120度约束仅在后面作为识别质量验证。
        for _ in range(self.center_refine_iterations):
            common_axes = self._common_root_blade_axes(
                xy, labels, center2, hub_r)
            if common_axes is None:
                break
            axes, common_outer, common_count = common_axes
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
            labels, _, radius, hub_r = self._phase_cluster(xy, center2)
            if moved < 0.02:
                break

        # 圆拟合从三条公共根部轴的交点开始，不再使用早期全点云中心。
        circle_seed = center2.copy()
        outer_scale = max(float(np.percentile(np.linalg.norm(xy - circle_seed, axis=1), 95)), 1.0)
        circle_center, circle_score = self._refine_hub_circle(
            xy, circle_seed, outer_scale)
        if (circle_center is not None and
                np.linalg.norm(circle_center - circle_seed) <=
                HUB_CIRCLE_MAX_CORRECTION_M):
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
                HUB_CIRCLE_MAX_CORRECTION_M)

        # 本帧没有可靠圆时，将上次有效的世界坐标圆心投影到当前平面。
        # 这样平面基向量可以小幅变化，但Hub不会退回有系统偏差的轴交点。
        if self.last_valid_circle_hub is not None:
            last_offset = self.last_valid_circle_hub - center3
            center2 = np.array((np.dot(last_offset, u), np.dot(last_offset, v)))
            labels, _, radius, hub_r = self._phase_cluster(xy, center2)

        # 在map系做跨帧限速和平滑，再用稳定后的中心完成最终聚类。
        hub_candidate = center3 + center2[0] * u + center2[1] * v
        stable_hub = self._stabilize_estimated_hub(hub_candidate)
        offset3 = stable_hub - center3
        center2 = np.array([np.dot(offset3, u), np.dot(offset3, v)])
        labels, _, radius, hub_r = self._phase_cluster(xy, center2)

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
            plane_mask = plane_distance <= ROTOR_PLANE_HALF_THICKNESS_M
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
            labels, _, radius, hub_r = self._phase_cluster(xy, center2)

        hub = center3 + center2[0] * u + center2[1] * v
        # 平面薄层内再做叶片轴走廊过滤，剔除与某叶片同角度但
        # 明显偏离叶片主体的塔筒残留点。
        labels = self._filter_blade_corridors(xy, labels, center2)
        # 使用最终转子平面做硬距离判断。前面的1.2m薄层用于保证拟合过程
        # 不丢失稀疏叶片；这里的0.45m只决定最终叶片标签，不足点也不回退。
        final_plane_distance = np.abs((pts - hub).dot(normal))
        labels[final_plane_distance > BLADE_FINAL_PLANE_DISTANCE_M] = -1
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
            same = not self.drone_frame or self.drone_frame == cloud_frame
            # Gazebo 工程常把同一个世界坐标分别命名为 world、map、odom；该工程
            # 的 /Odometry 和 /cloud_recent 正是这种情况。默认允许直接使用，
            # 严格 TF 工程可设置 ~require_same_odom_frame:=true。
            world_alias = {self.drone_frame, cloud_frame}.issubset({"map", "world", "odom"})
            if same or world_alias or not self.require_same_odom_frame:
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
        normal_error, plane_error, hub_error = errors
        return (normal_error <= FIT_NORMAL_THRESHOLD_DEG and
                plane_error <= FIT_PLANE_THRESHOLD_M and
                hub_error <= FIT_HUB_THRESHOLD_M)

    def _fit_quality_ok(self, candidate):
        """只有完整叶片几何和观察位置均通过时才允许锁定平面。"""
        view_limit = min(self.max_normal_angle, self.max_lateral_angle)
        return (candidate.get("blade_count", 0) == 3 and
                candidate.get("angle_error", float("inf")) <= self.angle_tol and
                candidate.get("axis_error", float("inf")) <= self.axis_tol and
                candidate.get("normal_angle", float("inf")) <= view_limit and
                candidate.get("hub_circle_ready", True))

    def _apply_fit_convergence(self, candidate):
        """只锁定静态转子几何，叶片旋转相关结果保持逐帧更新。

        Hub、平面与法向需要抗点云跳变；points、labels、blade_dirs、angles
        描述的是正在旋转的叶片，不能随静态几何一起冻结。
        """
        quality_ok = self._fit_quality_ok(candidate)
        if self.fit_locked and self.locked_fit is not None and not quality_ok:
            # 塔筒污染等异常帧即使连续出现，也不能进入替代验证并覆盖
            # 已锁定的正确平面。
            self.fit_errors = self._fit_change(candidate, self.locked_fit)
            self.fit_update_pending = False
            self.fit_stable_count = FIT_STABLE_FRAME_NUM
            output = candidate.copy()
            for key in ("hub", "normal", "plane_point", "u", "v"):
                output[key] = self.locked_fit[key]
            output["fit_locked"] = True
            output["fit_update_pending"] = False
            output["fit_stable_count"] = self.fit_stable_count
            output["fit_errors"] = self.fit_errors
            rospy.logwarn_throttle(
                2.0, "reject fit update: geometry quality check failed")
            return output

        if self.locked_fit is None:
            # 首帧仅作为显示基准。后续候选在后台达到连续帧要求前，
            # Hub、平面和法向都保持此值，避免 ESTIMATING 阶段逐帧跳动。
            self.locked_fit = copy.deepcopy(candidate)
            self.previous_fit = copy.deepcopy(candidate)
            self.fit_stable_count = 0
            self.fit_locked = False
            self.fit_update_pending = False
        elif not self.fit_locked:
            self.fit_errors = self._fit_change(candidate, self.previous_fit)
            if not quality_ok:
                # 圆族未决或叶片/观察几何未通过时禁止整体锁定，避免
                # 稳定的塔筒污染平面抢先成为最终结果。
                self.fit_stable_count = 0
            elif self._fit_within_threshold(self.fit_errors):
                self.fit_stable_count += 1
            else:
                self.fit_stable_count = 0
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
                self.fit_update_pending = False
                rospy.loginfo("blade fit CONVERGED and LOCKED after %d stable frames",
                              self.fit_stable_count)
        else:
            # 锁定结果只用于判断是否需要更新，绝不因一个异常帧立即解锁。
            self.fit_errors = self._fit_change(candidate, self.locked_fit)
            if self._fit_within_threshold(self.fit_errors):
                self.fit_update_pending = False
                self.fit_stable_count = FIT_STABLE_FRAME_NUM
                self.previous_fit = copy.deepcopy(candidate)
                rospy.loginfo_throttle(
                    1.0, "blade fit LOCKED: normal=%.3fdeg plane=%.4fm hub=%.4fm",
                    *self.fit_errors)
            else:
                if not self.fit_update_pending:
                    self.fit_update_pending = True
                    self.fit_stable_count = 0
                    self.previous_fit = copy.deepcopy(candidate)
                    rospy.logwarn(
                        "blade fit change detected; verifying: normal=%.3fdeg plane=%.4fm hub=%.4fm",
                        *self.fit_errors)
                else:
                    adjacent_errors = self._fit_change(candidate, self.previous_fit)
                    if self._fit_within_threshold(adjacent_errors):
                        self.fit_stable_count += 1
                    else:
                        self.fit_stable_count = 0
                    self.previous_fit = copy.deepcopy(candidate)

                    if self.fit_stable_count >= FIT_STABLE_FRAME_NUM:
                        self.locked_fit = copy.deepcopy(candidate)
                        self.fit_update_pending = False
                        self.fit_stable_count = FIT_STABLE_FRAME_NUM
                        rospy.loginfo("blade fit replaced after %d stable candidate frames",
                                      FIT_STABLE_FRAME_NUM)

        # 以当前候选为输出主体，使叶片点云、标签、方向和夹角实时更新；
        # 仅用已验证结果覆盖不应随叶片旋转变化的转子静态几何。
        output = candidate.copy()
        for key in ("hub", "normal", "plane_point", "u", "v"):
            output[key] = self.locked_fit[key]
        output["fit_locked"] = self.fit_locked
        output["fit_update_pending"] = self.fit_update_pending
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
        self._publish_normal_and_hub(result, header)
        self.bool_pub.publish(Bool(data=self.aligned))
        self.conf_pub.publish(Float32(data=float(result["confidence"])))
        self._publish_distance_target(result, header)
        angles = ",".join("%.1f" % a for a in result["angles"]) or "--"
        reason = "位置符合要求" if self.aligned else "; ".join(result["reasons"] or ["未稳定"])
        shapes = ",".join("%.2f" % x for x in result["group_elongations"])
        fit_state = ("VERIFYING" if result.get("fit_update_pending", False) else
                     ("LOCKED" if result.get("fit_locked", False) else "ESTIMATING"))
        text = ("%s | fit=%s(%d/%d) slab=%d blades=%d groups=%s elong=[%s] angles=[%s] angle_err=%.1fdeg "
                "axis_err=%.2fm normal=%.1fdeg confidence=%.2f | %s" %
                ("ALIGNED" if self.aligned else "NOT ALIGNED",
                 fit_state,
                 result.get("fit_stable_count", 0), FIT_STABLE_FRAME_NUM,
                 result["slab_points"], result["blade_count"],
                 str(result["group_counts"]), shapes, angles, result["angle_error"], result["axis_error"],
                 result["normal_angle"], result["confidence"], reason))
        self.status_pub.publish(String(data=text))

    def _publish_distance_target(self, result, header):
        """发布位于转子正前方固定距离处的目标，不直接抢占飞控速度话题。"""
        ready = (result.get("fit_locked", False) and
                 result.get("blade_count", 0) == 3 and
                 result.get("confidence", 0.0) >= self.target_min_confidence)
        self.target_ready_pub.publish(Bool(data=ready))
        if not ready:
            return
        hub = np.asarray(result["hub"], dtype=np.float64)
        normal = unit(np.asarray(result["normal"], dtype=np.float64))
        sensor, sensor_known = self._sensor_position()
        if sensor_known and np.dot(normal, sensor - hub) < 0.0:
            normal = -normal
        target = hub + self.target_distance * normal
        message = PoseStamped()
        message.header = header
        message.pose.position = point(target)
        look = hub - target
        if math.hypot(look[0], look[1]) > 1.0e-6:
            yaw = math.atan2(look[1], look[0])
            message.pose.orientation.z = math.sin(0.5 * yaw)
            message.pose.orientation.w = math.cos(0.5 * yaw)
        else:
            message.pose.orientation.w = 1.0
        self.target_pose_pub.publish(message)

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
        # 检测锁定后，Marker必须使用同一次锁定快照。主处理结果中的
        # blade_dirs、blade_stats和hub_radius仍会逐帧更新；若直接用于RViz，
        # 即使Hub/法向已锁定，叶片箭头长度、方向和圆环半径仍会跳变。
        visual = r
        if r.get("fit_locked", False) and self.locked_fit is not None:
            visual = r.copy()
            for key in ("hub", "normal", "u", "v", "blade_dirs", "blade_stats",
                        "hub_radius", "angles", "blade_count", "angle_error",
                        "axis_error", "normal_angle", "confidence"):
                if key in self.locked_fit:
                    visual[key] = self.locked_fit[key]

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
        fit_state = ("VERIFYING" if r.get("fit_update_pending", False) else
                     ("LOCKED" if r.get("fit_locked", False) else "ESTIMATING"))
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

    def _publish_normal_and_hub(self, r, header):
        """发布转子法向量和粗略轮毂位置，供 fermat_hub_optimizer 使用"""
        now = header.stamp if header.stamp != rospy.Time() else rospy.Time.now()

        ns = Vector3Stamped()
        ns.header.frame_id = self.frame_id
        ns.header.stamp = now
        n = r["normal"]
        ns.vector = Vector3(float(n[0]), float(n[1]), float(n[2]))
        self.normal_pub.publish(ns)

        hs = PointStamped()
        hs.header.frame_id = self.frame_id
        hs.header.stamp = now
        h = r["hub"]
        hs.point = Point(float(h[0]), float(h[1]), float(h[2]))
        self.hub_pub.publish(hs)

    def _failure(self, reason, header):
        self.target_ready_pub.publish(Bool(data=False))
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
从 blade_hub_front_detector.py 的粗略结果出发，精确估计风机轮毂中心。

输入:
  /blade_cluster_cloud       — 叶片节点过滤后的累计点云 (PointCloud2, map 系)
  /rotor_normal              — 转子法向量 u_H (geometry_msgs/Vector3Stamped)
  /initial_hub               — 粗略轮毂位置   (geometry_msgs/PointStamped)

输出:
  /fermat_hub                — 精确 Hub Center (geometry_msgs/PointStamped)
  /fermat_hub_visualization  — RViz 可视化     (visualization_msgs/MarkerArray)

运行:
  chmod +x fermat_hub_optimizer.py
  rosrun fans_move fermat_hub_optimizer.py
"""

import math
import copy
import struct
import time
import sys

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from geometry_msgs.msg import (Point, PointStamped, Pose, PoseArray,
                               Vector3, Vector3Stamped)
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

from sklearn.cluster import DBSCAN

try:
    from scipy.spatial import cKDTree
except ImportError:
    cKDTree = None


# ============================================================================
# 参数 (所有可调参数集中在此)
# ============================================================================

# --- 环形区域搜索 ---
DELTA_D      = 0.3      # 沿 -u_H 方向搜索步长 (m)
N_STEPS      = 10       # 搜索步数 (n = 0 .. N_STEPS)
RING_RADIUS  = 8.0      # 搜索圆环半径 (m)，应大于轮毂半径且在叶片区域内
# 颜色标签已排除Hub和背景，因此可从3m向外搜索到9m，
# 适应某片叶片因遮挡只有较短可见点云的情况。
RING_RADIUS_OFFSETS = [-5.0, -4.0, -3.0, -2.0, -1.0, 0.0, 1.0]
THETA_STEP_DEG = 3.0    # 角度采样步长 (度)，加密圆环采样以减少稀疏叶片漏检
BRI_DIST_THRESH = 0.6   # BRI 检测距离阈值 (m)，扩大圆环附近点云捕获范围

# --- DBSCAN 聚类 ---
DBSCAN_EPS        = 1.2   # 邻域半径 (m)，在转子平面 2D 投影中使用
DBSCAN_MIN_SAMPLES = 3    # 最小样本数，允许稀疏 BRI 形成聚类

# --- 点云预处理 ---
VOXEL_SIZE       = 0.15   # 体素降采样大小 (m)，0 则不降采样
MAX_CLOUD_POINTS = 80000  # 最大处理点数 (降采样后)
PLANE_HALF_DEPTH = 2.5    # 转子平面半深度 (m)，只保留平面附近点云

# --- 坐标系 ---
FRAME_ID = "map"
INPUT_CLOUD_TOPIC = "/blade_cluster_cloud"

# --- 处理频率 ---
PROCESS_RATE = 1.0   # Hz

# --- 可视化 ---
MARKER_LIFETIME = 2.5  # Marker 生命周期 (s)

# --- 叶片角度 ---
BLADE_ANGLE_TOLERANCE = 15.0  # 叶片间距允许偏差 (度)，超出则标记精度下降

# --- 120° 几何约束筛选 ---
MAX_ANGLE_ERROR      = 35.0   # 三元组最大120°间距误差 (度)
HUB_RADIUS_THRESHOLD = 1.5    # cluster中心距hub最小距离 (m)，过滤轮毂自身回波
MIN_CLUSTER_POINTS   = 3      # cluster最小点数，保留稀疏的第三片叶片 BRI
DBSCAN_EPS_RETRY     = [0.7, 1.0, 1.3, 1.6]  # 先尝试小eps，避免不同 BRI 过早合并

# --- 分颜色BRI中心和时间连续性 ---
BRI_CENTER_RADIUS = 5.0          # 三个BRI统一放在距Hub 5m的叶片中心线上
BRI_DIRECTION_THRESHOLD_DEG = 2.0
BRI_DIRECTION_UPDATE_FRAMES = 3

# --- 最终费马结果的连续性验证 ---
FERMAT_HUB_CHANGE_THRESHOLD_M = 0.15
FERMAT_BRI_CHANGE_THRESHOLD_M = 0.35
FERMAT_DIRECTION_THRESHOLD_DEG = 3.0
FERMAT_UPDATE_STABLE_FRAMES = 5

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


def make_vector3(x, y, z):
    return Vector3(float(x), float(y), float(z))


# ============================================================================
# 主类
# ============================================================================

class FermatHubOptimizer:
    def __init__(self):
        # --- 读取 ROS 参数 ---
        self._load_params()

        # --- 状态 ---
        self._latest_cloud_pts = None   # numpy (N,3)
        self._latest_cloud_labels = None  # 与点一一对应的上游红/绿/蓝标签
        self._rotor_normal = None       # numpy (3,) 单位向量 u_H
        self._initial_hub  = None       # numpy (3,)
        self._normal_from_topic = False
        self._hub_from_topic    = False
        self._failed_frames  = 0
        self._success_frames = 0
        self._locked_color_directions = [None, None, None]
        self._pending_color_directions = [None, None, None]
        self._pending_color_counts = [0, 0, 0]
        self._published_result = None
        self._pending_result = None
        self._pending_result_count = 0

        # --- 订阅 ---
        rospy.Subscriber(INPUT_CLOUD_TOPIC, PointCloud2,
                         self._cloud_cb, queue_size=1,
                         buff_size=16 * 1024 * 1024)
        rospy.Subscriber("/rotor_normal", Vector3Stamped,
                         self._normal_cb, queue_size=1)
        rospy.Subscriber("/initial_hub", PointStamped,
                         self._hub_cb, queue_size=1)

        # 兼容不带 Header 的原生类型
        rospy.Subscriber("/rotor_normal", Vector3,
                         self._normal_cb_native, queue_size=1)
        rospy.Subscriber("/initial_hub", Point,
                         self._hub_cb_native, queue_size=1)

        # --- 发布 ---
        self._hub_pub = rospy.Publisher(
            "/fermat_hub", PointStamped, queue_size=1)
        # 停机角估计节点所需的标准化输出；保留原有/fermat_hub接口。
        self._hub_center_pub = rospy.Publisher(
            "/hub_center", PointStamped, queue_size=1)
        self._blade_direction_pub = rospy.Publisher(
            "/blade_direction", PoseArray, queue_size=1)
        self._bri_points_pub = rospy.Publisher(
            "/bri_points", PoseArray, queue_size=1)
        self._vis_pub = rospy.Publisher(
            "/fermat_hub_visualization", MarkerArray, queue_size=1)

        # --- 定时器 ---
        self._timer = rospy.Timer(
            rospy.Duration(1.0 / PROCESS_RATE), self._timer_cb)

        rospy.loginfo("fermat_hub_optimizer: 就绪 | frame=%s | "
                      "ring_r=%.1fm theta_step=%.0fdeg delta_d=%.2fm n_steps=%d",
                      FRAME_ID, RING_RADIUS, THETA_STEP_DEG, DELTA_D, N_STEPS)
        rospy.loginfo("  输入: %s, /rotor_normal, /initial_hub", INPUT_CLOUD_TOPIC)
        rospy.loginfo("  输出: /fermat_hub, /fermat_hub_visualization")

    # ------------------------------------------------------------------
    def _load_params(self):
        global DELTA_D, N_STEPS, RING_RADIUS, THETA_STEP_DEG
        global BRI_DIST_THRESH, DBSCAN_EPS, DBSCAN_MIN_SAMPLES
        global VOXEL_SIZE, MAX_CLOUD_POINTS, PLANE_HALF_DEPTH
        global FRAME_ID, INPUT_CLOUD_TOPIC, PROCESS_RATE, MARKER_LIFETIME

        DELTA_D          = rospy.get_param("~delta_d", DELTA_D)
        N_STEPS          = rospy.get_param("~n_steps", N_STEPS)
        RING_RADIUS      = rospy.get_param("~ring_radius", RING_RADIUS)
        THETA_STEP_DEG   = rospy.get_param("~theta_step_deg", THETA_STEP_DEG)
        BRI_DIST_THRESH  = rospy.get_param("~bri_dist_thresh", BRI_DIST_THRESH)
        DBSCAN_EPS       = rospy.get_param("~dbscan_eps", DBSCAN_EPS)
        DBSCAN_MIN_SAMPLES = rospy.get_param("~dbscan_min_samples", DBSCAN_MIN_SAMPLES)
        VOXEL_SIZE       = rospy.get_param("~voxel_size", VOXEL_SIZE)
        MAX_CLOUD_POINTS = rospy.get_param("~max_cloud_points", MAX_CLOUD_POINTS)
        PLANE_HALF_DEPTH = rospy.get_param("~plane_half_depth", PLANE_HALF_DEPTH)
        FRAME_ID         = rospy.get_param("~frame_id", FRAME_ID)
        INPUT_CLOUD_TOPIC = rospy.get_param("~input_cloud_topic", INPUT_CLOUD_TOPIC)
        PROCESS_RATE     = rospy.get_param("~process_rate", PROCESS_RATE)
        MARKER_LIFETIME  = rospy.get_param("~marker_lifetime", MARKER_LIFETIME)

    # ------------------------------------------------------------------
    # 回调: 点云
    # ------------------------------------------------------------------
    @staticmethod
    def _blade_color_label(rgb_value):
        """解码 blade_cluster_cloud 的 packed RGB，只接受红/绿/蓝叶片点。"""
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

    def _cloud_cb(self, msg):
        try:
            # blade_cluster_cloud 带有上游聚类颜色。仅保留红/绿/蓝
            # 三片叶片，不让灰色背景和黄色Hub进入BRI搜索。
            has_rgb = any(field.name == "rgb" for field in msg.fields)
            field_names = ("x", "y", "z", "rgb") if has_rgb else ("x", "y", "z")
            gen = pc2.read_points(
                msg, field_names=field_names, skip_nans=True)
            buf = []
            label_buf = []
            blade_counts = [0, 0, 0]
            max_read = MAX_CLOUD_POINTS * 3  # 读入上限，超出则均匀采样
            count = 0
            for raw in gen:
                if has_rgb:
                    label = self._blade_color_label(raw[3])
                    if label < 0:
                        continue
                    blade_counts[label] += 1
                pt = raw[:3]
                if count < max_read:
                    buf.append(pt)
                    label_buf.append(label if has_rgb else -1)
                else:
                    # 蓄水池采样
                    j = count + 1
                    idx = int(np.random.random() * j)
                    if idx < max_read:
                        buf[idx] = pt
                        label_buf[idx] = label if has_rgb else -1
                count += 1
            if len(buf) == 0:
                return
            pts = np.array(buf, dtype=np.float64)
            pts = pts.reshape((-1, 3))
            finite = np.all(np.isfinite(pts), axis=1)
            self._latest_cloud_pts = pts[finite]
            labels_array = np.asarray(label_buf, dtype=np.int8)
            self._latest_cloud_labels = labels_array[finite] if has_rgb else None
            if has_rgb:
                rospy.loginfo_throttle(
                    2.0, "Fermat input blade points: red=%d green=%d blue=%d total=%d",
                    blade_counts[0], blade_counts[1], blade_counts[2],
                    len(self._latest_cloud_pts))
        except Exception as exc:
            rospy.logwarn_throttle(10.0, "点云回调失败: %s", str(exc))

    # ------------------------------------------------------------------
    # 回调: 法向量 (Vector3Stamped)
    # ------------------------------------------------------------------
    def _normal_cb(self, msg):
        v = np.array([msg.vector.x, msg.vector.y, msg.vector.z], dtype=np.float64)
        n = np.linalg.norm(v)
        if n > 1.0e-12:
            self._rotor_normal = v / n
            self._normal_from_topic = True

    # ------------------------------------------------------------------
    # 回调: 法向量 (Vector3 裸类型)
    # ------------------------------------------------------------------
    def _normal_cb_native(self, msg):
        if self._normal_from_topic:
            return
        v = np.array([msg.x, msg.y, msg.z], dtype=np.float64)
        n = np.linalg.norm(v)
        if n > 1.0e-12:
            self._rotor_normal = v / n
            self._normal_from_topic = True

    # ------------------------------------------------------------------
    # 回调: 初始 hub (PointStamped)
    # ------------------------------------------------------------------
    def _hub_cb(self, msg):
        self._initial_hub = np.array(
            [msg.point.x, msg.point.y, msg.point.z], dtype=np.float64)
        self._hub_from_topic = True

    # ------------------------------------------------------------------
    # 回调: 初始 hub (Point 裸类型)
    # ------------------------------------------------------------------
    def _hub_cb_native(self, msg):
        if self._hub_from_topic:
            return
        self._initial_hub = np.array(
            [msg.x, msg.y, msg.z], dtype=np.float64)
        self._hub_from_topic = True

    @staticmethod
    def _result_change(current, reference):
        """比较费马点、三个分颜色BRI点和叶片方向的几何变化。"""
        hub_error = float(np.linalg.norm(
            np.asarray(current["fermat_hub"]) -
            np.asarray(reference["fermat_hub"])))

        def centers_by_color(result):
            centers = {}
            for info in result.get("selected_combo", []):
                color = info.get("color_label", info.get("label"))
                if color is not None and info.get("center_3d") is not None:
                    centers[int(color)] = np.asarray(info["center_3d"],
                                                      dtype=np.float64)
            return centers

        current_centers = centers_by_color(current)
        reference_centers = centers_by_color(reference)
        common = sorted(set(current_centers) & set(reference_centers))
        if len(common) != 3:
            return hub_error, float("inf"), float("inf")
        bri_error = float(np.mean([
            np.linalg.norm(current_centers[k] - reference_centers[k])
            for k in common]))
        current_hub = np.asarray(current["fermat_hub"], dtype=np.float64)
        reference_hub = np.asarray(reference["fermat_hub"], dtype=np.float64)
        direction_errors = []
        for k in common:
            d_current = unit(current_centers[k] - current_hub)
            d_reference = unit(reference_centers[k] - reference_hub)
            direction_errors.append(math.degrees(math.acos(
                clamp(np.dot(d_current, d_reference), -1.0, 1.0))))
        return hub_error, bri_error, max(direction_errors)

    @staticmethod
    def _result_within_threshold(errors):
        return (errors[0] <= FERMAT_HUB_CHANGE_THRESHOLD_M and
                errors[1] <= FERMAT_BRI_CHANGE_THRESHOLD_M and
                errors[2] <= FERMAT_DIRECTION_THRESHOLD_DEG)

    def _select_stable_result(self, candidate):
        """保持已发布结果；不同候选连续稳定5帧后才整体替换。"""
        if self._published_result is None:
            self._published_result = copy.deepcopy(candidate)
            return self._published_result

        published_errors = self._result_change(candidate,
                                                self._published_result)
        if self._result_within_threshold(published_errors):
            self._pending_result = None
            self._pending_result_count = 0
            return self._published_result

        if self._pending_result is None:
            self._pending_result = copy.deepcopy(candidate)
            self._pending_result_count = 1
        else:
            pending_errors = self._result_change(candidate,
                                                  self._pending_result)
            if self._result_within_threshold(pending_errors):
                self._pending_result_count += 1
            else:
                self._pending_result_count = 1
            self._pending_result = copy.deepcopy(candidate)

        rospy.logwarn_throttle(
            1.0, "Fermat candidate verifying %d/%d: hub=%.3fm bri=%.3fm dir=%.2fdeg",
            self._pending_result_count, FERMAT_UPDATE_STABLE_FRAMES,
            published_errors[0], published_errors[1], published_errors[2])
        if self._pending_result_count >= FERMAT_UPDATE_STABLE_FRAMES:
            self._published_result = copy.deepcopy(candidate)
            self._pending_result = None
            self._pending_result_count = 0
            rospy.loginfo("Fermat result replaced after %d stable frames",
                          FERMAT_UPDATE_STABLE_FRAMES)
        return self._published_result

    # ------------------------------------------------------------------
    # 定时器: 主处理循环
    # ------------------------------------------------------------------
    def _timer_cb(self, event):
        if self._latest_cloud_pts is None:
            rospy.logwarn_throttle(5.0, "等待点云 %s ...", INPUT_CLOUD_TOPIC)
            return

        # 只接受上游实时估计，不使用固定法向回退。
        if self._rotor_normal is None:
            rospy.logwarn_throttle(5.0, "等待实时转子法向量 /rotor_normal ...")
            return

        # 只接受上游实时点云估计，不使用固定轮毂坐标回退。
        if self._initial_hub is None:
            rospy.logwarn_throttle(5.0, "等待实时粗轮毂位置 /initial_hub ...")
            return

        started = time.time()
        try:
            candidate = self._process()
            result = self._select_stable_result(candidate)
            self._publish(result)
            self._print_result(result, started)
            self._failed_frames = 0
            self._success_frames += 1
        except Exception as exc:
            self._failed_frames += 1
            self._success_frames = 0
            rospy.logwarn_throttle(2.0, "处理失败: %s", str(exc))
            if self._published_result is not None:
                # 短时DBSCAN/120度筛选失败不清空RViz，也不清空下游Hub。
                self._publish(self._published_result)
                rospy.logwarn_throttle(2.0, "保持最后有效Fermat结果")
            else:
                self._publish_failure()

    # ==================================================================
    # 核心算法
    # ==================================================================

    @staticmethod
    def _robust_blade_direction_2d(points_2d, hub_2d):
        """按径向分箱等权估计整片叶片的中心方向。"""
        delta = points_2d - hub_2d
        radii = np.linalg.norm(delta, axis=1)
        valid = radii > max(HUB_RADIUS_THRESHOLD, 1.0e-6)
        if np.count_nonzero(valid) < DBSCAN_MIN_SAMPLES:
            return None
        delta = delta[valid]
        radii = radii[valid]
        directions = delta / radii[:, None]
        lo, hi = float(np.min(radii)), float(np.max(radii))
        bin_directions = []
        if hi - lo < 1.0e-6:
            return unit(np.sum(directions, axis=0))
        edges = np.linspace(lo, hi + 1.0e-9, 9)
        for i in range(8):
            mask = (radii >= edges[i]) & (radii < edges[i + 1])
            if np.any(mask):
                direction = unit(np.sum(directions[mask], axis=0))
                if np.linalg.norm(direction) > 0.5:
                    bin_directions.append(direction)
        return unit(np.sum(bin_directions, axis=0)) if bin_directions else None

    def _stable_color_direction(self, color, candidate):
        """方向显著变化需连续出现多帧才更新，防止BRI在簇间跳变。"""
        locked = self._locked_color_directions[color]
        if locked is None:
            self._locked_color_directions[color] = candidate.copy()
            return candidate
        error = math.degrees(math.acos(clamp(np.dot(locked, candidate), -1.0, 1.0)))
        if error <= BRI_DIRECTION_THRESHOLD_DEG:
            self._pending_color_directions[color] = None
            self._pending_color_counts[color] = 0
            return locked

        pending = self._pending_color_directions[color]
        pending_error = float("inf") if pending is None else math.degrees(math.acos(
            clamp(np.dot(pending, candidate), -1.0, 1.0)))
        if pending is None or pending_error > BRI_DIRECTION_THRESHOLD_DEG:
            self._pending_color_directions[color] = candidate.copy()
            self._pending_color_counts[color] = 1
        else:
            self._pending_color_counts[color] += 1
        if self._pending_color_counts[color] >= BRI_DIRECTION_UPDATE_FRAMES:
            self._locked_color_directions[color] = candidate.copy()
            self._pending_color_directions[color] = None
            self._pending_color_counts[color] = 0
            rospy.loginfo("BRI color %d direction updated after %d frames",
                          color, BRI_DIRECTION_UPDATE_FRAMES)
        return self._locked_color_directions[color]

    def _process_color_separated(self, hub_0, u_H, v1, v2):
        """红/绿/蓝三片叶片分开搜索和聚类，每种颜色只取主簇。"""
        labels_in = self._latest_cloud_labels
        if labels_in is None or len(labels_in) != len(self._latest_cloud_pts):
            return None
        if any(np.count_nonzero(labels_in == color) < DBSCAN_MIN_SAMPLES
               for color in range(3)):
            return None

        hub_2d = np.array([np.dot(hub_0, v1), np.dot(hub_0, v2)],
                          dtype=np.float64)
        eps_values = [DBSCAN_EPS] + list(DBSCAN_EPS_RETRY)
        selected = []
        all_candidates = []
        all_cloud = []
        all_rings = []
        candidate_labels = []
        eps_used = DBSCAN_EPS

        for color in range(3):
            color_cloud = self._preprocess_cloud(
                self._latest_cloud_pts[labels_in == color], hub_0, u_H)
            if len(color_cloud) < DBSCAN_MIN_SAMPLES:
                raise RuntimeError("颜色%d叶片有效点不足: %d" %
                                   (color, len(color_cloud)))
            candidates, rings = self.search_bri_region(
                color_cloud, hub_0, u_H, v1, v2)
            if color == 0:
                all_rings = rings
            candidate_2d = np.column_stack((candidates.dot(v1),
                                            candidates.dot(v2)))

            main_cluster = None
            local_eps = DBSCAN_EPS
            for eps_val in eps_values:
                try:
                    _, infos = self.cluster_bri(candidate_2d, hub_2d,
                                                eps=eps_val)
                except RuntimeError:
                    continue
                valid_infos = [info for info in infos
                               if info["size"] >= MIN_CLUSTER_POINTS and
                               np.linalg.norm(info["center_2d"] - hub_2d) >=
                               HUB_RADIUS_THRESHOLD]
                if valid_infos:
                    main_cluster = max(valid_infos, key=lambda info: info["size"])
                    local_eps = eps_val
                    break
            if main_cluster is None:
                raise RuntimeError("颜色%d叶片未形成有效BRI主簇" % color)

            # DBSCAN只负责确认该颜色存在有效BRI。最终点不使用可能
            # 分裂/切换的“最大簇中心”，而是用整片颜色叶片的径向等权中心方向。
            color_2d = np.column_stack((color_cloud.dot(v1), color_cloud.dot(v2)))
            direction = self._robust_blade_direction_2d(color_2d, hub_2d)
            if direction is None or np.linalg.norm(direction) < 0.5:
                raise RuntimeError("颜色%d叶片中心方向估计失败" % color)
            direction = self._stable_color_direction(color, direction)
            main_cluster["center_2d"] = hub_2d + BRI_CENTER_RADIUS * direction
            main_cluster["label"] = color
            main_cluster["color_label"] = color
            main_cluster["angle"] = self.calculate_cluster_angle(
                main_cluster["center_2d"], hub_2d)
            main_cluster["dist_to_hub"] = float(np.linalg.norm(
                main_cluster["center_2d"] - hub_2d))
            main_cluster["center_3d"] = ((np.dot(hub_0, u_H)) * u_H +
                                         main_cluster["center_2d"][0] * v1 +
                                         main_cluster["center_2d"][1] * v2)
            selected.append(main_cluster)
            all_candidates.append(candidates)
            all_cloud.append(color_cloud)
            candidate_labels.append(np.full(len(candidates), color, dtype=np.int32))
            eps_used = max(eps_used, local_eps)

        selected = sorted(selected, key=lambda info: info["angle"])
        thetas = [info["angle"] for info in selected]
        angle_error, gaps = self.compute_angle_error(thetas)
        if angle_error > MAX_ANGLE_ERROR:
            raise RuntimeError("三颜色BRI不满120°约束: gaps=%s error=%.1f°" %
                               ([round(g, 1) for g in gaps], angle_error))

        centers_2d = [info["center_2d"] for info in selected]
        centers_3d = [info["center_3d"] for info in selected]
        fermat_2d, is_vertex = self.calculate_fermat_point(*centers_2d)
        fermat_3d = ((np.dot(hub_0, u_H)) * u_H + fermat_2d[0] * v1 +
                     fermat_2d[1] * v2)
        bri_points = np.vstack(all_candidates)
        cloud = np.vstack(all_cloud)
        return {
            "initial_hub": hub_0, "rotor_normal": u_H, "v1": v1, "v2": v2,
            "bri_centers_3d": centers_3d, "bri_centers_2d": centers_2d,
            "fermat_hub": fermat_3d, "is_vertex": is_vertex,
            "blade_angles": self._compute_blade_angles(centers_2d, fermat_2d),
            "rings": all_rings, "bri_candidates": bri_points,
            "labels": np.concatenate(candidate_labels), "cloud": cloud,
            "all_cluster_info": selected, "selected_combo": selected,
            "select_info": {"error": angle_error, "gaps": gaps},
            "eps_used": eps_used,
        }

    def _process(self):
        """主处理流水线: 环形搜索 → DBSCAN → 120°约束筛选 → Fermat"""
        u_H   = self._rotor_normal
        hub_0 = self._initial_hub

        # 1. 点云预处理: 降采样 + 转子平面滤波
        cloud = self._preprocess_cloud(self._latest_cloud_pts, hub_0, u_H)
        if len(cloud) < 100:
            raise RuntimeError("有效点云点数不足: %d" % len(cloud))

        # 2. 建立转子平面坐标系
        v1, v2 = self.build_plane_basis(u_H)

        # blade_cluster_cloud 带颜色时，三片叶片完全分开处理。
        color_result = self._process_color_separated(hub_0, u_H, v1, v2)
        if color_result is not None:
            return color_result

        # 3. 环形区域搜索 → BRI 候选点
        bri_points, all_rings = self.search_bri_region(
            cloud, hub_0, u_H, v1, v2)

        if len(bri_points) < DBSCAN_MIN_SAMPLES * 2:
            raise RuntimeError("BRI 候选点不足: %d" % len(bri_points))

        # 4. 投影到转子平面 2D
        bri_2d = np.column_stack([
            np.dot(bri_points, v1),
            np.dot(bri_points, v2),
        ])
        hub_2d = np.array(
            [np.dot(hub_0, v1), np.dot(hub_0, v2)], dtype=np.float64)

        # 5. DBSCAN + eps 重试 + 120° 几何约束筛选
        eps_values = [DBSCAN_EPS] + list(DBSCAN_EPS_RETRY)
        best_combo = None
        all_cluster_info = None
        labels = None
        eps_used = DBSCAN_EPS
        select_info = None

        for eps_val in eps_values:
            try:
                labels, cluster_info = self.cluster_bri(
                    bri_2d, hub_2d, eps=eps_val)
            except RuntimeError:
                continue

            # 为每个簇计算角度和 3D 坐标
            for ci in cluster_info:
                ci["angle"] = self.calculate_cluster_angle(
                    ci["center_2d"], hub_2d)
                ci["dist_to_hub"] = float(
                    np.linalg.norm(ci["center_2d"] - hub_2d))
                # 极坐标鲁棒中心代表叶片中心线，反投影到转子平面。
                ci["center_3d"] = (np.dot(hub_0, u_H)) * u_H + \
                    ci["center_2d"][0] * v1 + ci["center_2d"][1] * v2

            # 120° 约束筛选
            best_combo, select_info = self.select_three_blade_clusters(
                cluster_info, hub_2d)
            all_cluster_info = cluster_info
            eps_used = eps_val

            if best_combo is not None:
                rospy.loginfo("DBSCAN eps=%.2f clusters=%d → 120°误差=%.1f°",
                              eps_val, len(cluster_info), select_info["error"])
                break
            else:
                angle_list = [ci.get("angle", 0) for ci in cluster_info]
                rospy.logwarn("DBSCAN eps=%.2f clusters=%d 角度=%s → 无满足120°约束的三元组",
                              eps_val, len(cluster_info),
                              ", ".join("%.0f°" % a for a in angle_list))

        # 所有 eps 尝试完毕仍未找到
        if best_combo is None:
            if all_cluster_info:
                all_angles = [ci.get("angle", 0) for ci in all_cluster_info]
                rospy.logerr("所有尝试均失败。最终 cluster 角度: [%s]",
                             ", ".join("%.0f°" % a for a in all_angles))
            raise RuntimeError(
                "无法找到满足120°约束的三个BRI，已尝试 eps=%s" %
                str(eps_values))

        # 6. 提取选中的三个 BRI 中心
        centers_2d = [c["center_2d"] for c in best_combo]
        bri_centers_3d = [c["center_3d"] for c in best_combo]

        # 7. 计算 Fermat 点
        fermat_2d, is_vertex = self.calculate_fermat_point(
            centers_2d[0], centers_2d[1], centers_2d[2])

        # 8. Fermat 点转回 3D
        fermat_3d = (np.dot(hub_0, u_H)) * u_H + \
            fermat_2d[0] * v1 + fermat_2d[1] * v2

        # 9. 叶片角度
        blade_angles = self._compute_blade_angles(centers_2d, fermat_2d)

        return {
            "initial_hub": hub_0,
            "rotor_normal": u_H,
            "v1": v1,
            "v2": v2,
            "bri_centers_3d": bri_centers_3d,
            "bri_centers_2d": centers_2d,
            "fermat_hub": fermat_3d,
            "is_vertex": is_vertex,
            "blade_angles": blade_angles,
            "rings": all_rings,
            "bri_candidates": bri_points,
            "labels": labels,
            "cloud": cloud,
            "all_cluster_info": all_cluster_info,
            "selected_combo": best_combo,
            "select_info": select_info,
            "eps_used": eps_used,
        }

    # ------------------------------------------------------------------
    def _preprocess_cloud(self, pts, hub, normal):
        """点云预处理: 体素降采样 + 转子平面附近滤波 + 限点数"""
        if pts is None or len(pts) == 0:
            return np.zeros((0, 3))

        # 转子平面滤波: 只保留平面附近 PLANE_HALF_DEPTH 以内的点
        dist_to_plane = np.abs(np.dot(pts - hub, normal))
        mask = dist_to_plane <= PLANE_HALF_DEPTH
        pts = pts[mask]
        if len(pts) < 50:
            return pts

        # 体素降采样
        if VOXEL_SIZE > 0.0 and len(pts) > 500:
            keys = np.floor(pts / VOXEL_SIZE).astype(np.int64)
            _, indices = np.unique(keys, axis=0, return_index=True)
            pts = pts[np.sort(indices)]

        # 限点数
        if len(pts) > MAX_CLOUD_POINTS:
            idx = np.random.choice(len(pts), MAX_CLOUD_POINTS, replace=False)
            pts = pts[idx]

        return pts

    # ------------------------------------------------------------------
    @staticmethod
    def build_plane_basis(u_H):
        """
        建立转子平面坐标系。
        给定转子法向量 u_H，寻找两个正交单位向量 v1, v2，
        满足 v1 ⊥ u_H, v2 ⊥ u_H, v1 ⊥ v2。

        Args:
            u_H: numpy (3,) 单位向量，转子法向

        Returns:
            v1, v2: numpy (3,) 转子平面内的正交基
        """
        u_H = unit(u_H)
        # 选择一个不平行于 u_H 的向量
        if abs(u_H[0]) < 0.9:
            arbitrary = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        else:
            arbitrary = np.array([0.0, 1.0, 0.0], dtype=np.float64)

        v1 = unit(np.cross(u_H, arbitrary))
        v2 = unit(np.cross(u_H, v1))
        return v1, v2

    # ------------------------------------------------------------------
    @staticmethod
    def create_ring(center, radius, v1, v2):
        """
        在转子平面上创建圆环采样点。

        p(theta) = center + r*cos(theta)*v1 + r*sin(theta)*v2

        Args:
            center: numpy (3,) 圆心
            radius: float 半径
            v1, v2: numpy (3,) 转子平面正交基

        Returns:
            ring_pts: list of numpy (3,) 采样点
        """
        ring_pts = []
        n_steps = int(360.0 / THETA_STEP_DEG)
        for i in range(n_steps):
            theta = math.radians(i * THETA_STEP_DEG)
            pt = center + radius * math.cos(theta) * v1 + \
                  radius * math.sin(theta) * v2
            ring_pts.append(pt)
        return ring_pts

    # ------------------------------------------------------------------
    def search_bri_region(self, cloud_pts, initial_hub, u_H, v1, v2):
        """
        环形区域搜索: 沿 -u_H 方向移动搜索中心，寻找叶片-圆环交叉区域。

        对每个搜索中心 center_n = initial_hub - n*delta_d*u_H:
          - 创建半径为 RING_RADIUS 的采样圆环
          - 检查每个采样点附近是否有点云
          - 收集所有候选 BRI 点

        Args:
            cloud_pts:  numpy (M,3)  预处理后的点云
            initial_hub: numpy (3,)   初始轮毂位置
            u_H:         numpy (3,)   转子法向量 (单位)
            v1, v2:      numpy (3,)   转子平面基向量

        Returns:
            bri_points: numpy (K,3)  所有 BRI 候选点
            all_rings:  list of (center, ring_points)  所有环的采样点
        """
        if cKDTree is None:
            raise ImportError("需要 scipy.spatial.cKDTree")

        # 构建点云 kd-tree
        tree = cKDTree(cloud_pts)

        bri_candidates = []     # [(pt_3d, dist_to_ring_center)]
        all_rings = []

        # 多半径搜索：单一半径可能恰好落在某片叶片的稀疏/缺失区域。
        ring_radii = sorted(set(
            max(0.5, float(RING_RADIUS) + float(offset))
            for offset in RING_RADIUS_OFFSETS))

        # 沿 -u_H 方向搜索
        for n in range(N_STEPS + 1):
            center_n = initial_hub - float(n) * DELTA_D * u_H

            for radius in ring_radii:
                # 在同一深度层上创建多个同心圆环。
                ring_pts = self.create_ring(center_n, radius, v1, v2)
                # RViz 仍只显示基准8m圆环，其他半径只参与后台搜索。
                if n == 0 and abs(radius - RING_RADIUS) < 1.0e-6:
                    all_rings.append((center_n, ring_pts))
                ring_arr = np.asarray(ring_pts, dtype=np.float64)

                # 批量查询: 每个采样点找 BRI_DIST_THRESH 内的点云
                indices_list = tree.query_ball_point(ring_arr, BRI_DIST_THRESH)
                for idx_list in indices_list:
                    if idx_list:
                        # 加入真实点云而不是圆环采样点。
                        for idx in idx_list:
                            bri_candidates.append(cloud_pts[idx])

        if len(bri_candidates) == 0:
            raise RuntimeError("未找到任何 BRI 候选点，请增大 BRI_DIST_THRESH 或调整环参数")

        bri_points = np.array(bri_candidates, dtype=np.float64)

        # 去重 (体素化可能不完美)
        if len(bri_points) > 1:
            keys = np.floor(bri_points / (BRI_DIST_THRESH * 0.5)).astype(np.int64)
            _, uniq = np.unique(keys, axis=0, return_index=True)
            bri_points = bri_points[np.sort(uniq)]

        return bri_points, all_rings

    # ------------------------------------------------------------------
    @staticmethod
    def cluster_bri(bri_2d, hub_2d, eps=None):
        """
        对 BRI 候选点的 2D 投影进行 DBSCAN 聚类。
        不再强制截断为 3 个簇 —— 保留所有簇，交给 120° 几何约束筛选。

        Args:
            bri_2d: numpy (K,2)  BRI 点在转子平面上的 2D 投影
            hub_2d: numpy (2,)    Hub 在转子平面上的 2D 坐标
            eps:    float        DBSCAN 邻域半径，None 则使用默认 DBSCAN_EPS

        Returns:
            labels:       numpy (K,)             聚类标签 (-1 表示噪声)
            cluster_info: list of dict            每个簇的信息:
                           {"label": int, "center_2d": (2,), "size": int}
        """
        if eps is None:
            eps = DBSCAN_EPS
        if len(bri_2d) < DBSCAN_MIN_SAMPLES:
            raise RuntimeError("BRI 2D 点数不足: %d" % len(bri_2d))

        clustering = DBSCAN(
            eps=eps,
            min_samples=DBSCAN_MIN_SAMPLES,
            metric="euclidean",
        ).fit(bri_2d)

        labels = clustering.labels_
        unique_labels = sorted(set(labels) - {-1})

        if len(unique_labels) == 0:
            raise RuntimeError("DBSCAN 未找到任何簇")

        # 收集所有簇的中心和大小，不做截断。多半径搜索会得到
        # 沿叶片长度分布的点；雷达又常只看到叶片单侧表面。因此不选
        # 某个真实表面点，而是用“中值半径 + 圆周平均方向”定义中心线点。
        cluster_info = []
        for lab in unique_labels:
            mask = labels == lab
            cluster_pts = bri_2d[mask]
            delta = cluster_pts - hub_2d
            radii = np.linalg.norm(delta, axis=1)
            valid = radii > 1.0e-6
            if not np.any(valid):
                continue
            directions = delta[valid] / radii[valid, None]
            mean_direction = unit(np.sum(directions, axis=0))
            if np.linalg.norm(mean_direction) < 0.5:
                # 极端情况下回退到坐标中位数方向。
                mean_direction = unit(np.median(delta[valid], axis=0))
            median_radius = float(np.median(radii[valid]))
            center_2d = hub_2d + median_radius * mean_direction
            cluster_info.append({
                "label": int(lab),
                "center_2d": center_2d,
                "size": int(np.sum(mask)),
            })

        return labels, cluster_info

    # ------------------------------------------------------------------
    @staticmethod
    def calculate_cluster_angle(center_2d, hub_2d):
        """
        计算簇中心在转子平面内相对于hub的角度。

        Args:
            center_2d: numpy (2,)  簇中心 2D 坐标
            hub_2d:    numpy (2,)  hub 在转子平面的 2D 投影

        Returns:
            angle: float  0~360° 的角度
        """
        d = center_2d - hub_2d
        angle = math.degrees(math.atan2(float(d[1]), float(d[0])))
        return angle % 360.0

    # ------------------------------------------------------------------
    @staticmethod
    def compute_angle_error(thetas_sorted):
        """
        计算三个角度与理想 120° 间隔的偏差。

        Args:
            thetas_sorted: list of float  已排序的三个角度 (0~360°)

        Returns:
            error: float  总偏差 = sum(|gap_i - 120°|)
            gaps:  list   三个角间隔
        """
        gaps = []
        for i in range(3):
            gap = (thetas_sorted[(i + 1) % 3] - thetas_sorted[i]) % 360.0
            gaps.append(gap)
        error = sum(abs(g - 120.0) for g in gaps)
        return error, gaps

    # ------------------------------------------------------------------
    @staticmethod
    def select_three_blade_clusters(cluster_info, hub_2d,
                                     max_angle_error=None,
                                     hub_radius_threshold=None,
                                     min_cluster_points=None):
        """
        从多个 DBSCAN 簇中，根据三叶片 120° 几何约束选择最佳三元组。

        遍历所有 C(N,3) 组合，计算与理想 120° 间隔的偏差，
        选择偏差最小的组合。

        约束:
          1. cluster 点数 >= min_cluster_points (过滤微簇)
          2. cluster 距 hub 距离 >= hub_radius_threshold (过滤轮毂回波)
          3. 三元组 120° 误差 < max_angle_error

        Args:
            cluster_info:        list of dict  所有簇信息
            hub_2d:              numpy (2,)    hub 在转子平面的 2D 投影
            max_angle_error:     float         最大允许 120° 偏差 (度)
            hub_radius_threshold: float        最小 hub 距离 (m)
            min_cluster_points:  int           最小簇点数

        Returns:
            best_combo:  list of dict 或 None  最佳三个簇 (按角度排序)
            select_info: dict 或 None          {"error": float, "gaps": list}
        """
        if max_angle_error is None:
            max_angle_error = MAX_ANGLE_ERROR
        if hub_radius_threshold is None:
            hub_radius_threshold = HUB_RADIUS_THRESHOLD
        if min_cluster_points is None:
            min_cluster_points = MIN_CLUSTER_POINTS

        # 1. 过滤: 大小 + 距离约束
        candidates = []
        for ci in cluster_info:
            if ci["size"] < min_cluster_points:
                continue
            dist = float(np.linalg.norm(ci["center_2d"] - hub_2d))
            if dist < hub_radius_threshold:
                continue
            angle = FermatHubOptimizer.calculate_cluster_angle(
                ci["center_2d"], hub_2d)
            candidates.append({
                **ci,
                "angle": angle,
                "dist_to_hub": dist,
            })

        if len(candidates) < 3:
            return None, None

        # 2. 遍历所有三元组，找最佳 120° 匹配
        import itertools
        best_combo = None
        best_error = float("inf")
        best_gaps = None

        for combo in itertools.combinations(candidates, 3):
            combo_sorted = sorted(combo, key=lambda c: c["angle"])
            thetas = [c["angle"] for c in combo_sorted]
            error, gaps = FermatHubOptimizer.compute_angle_error(thetas)
            if error < best_error:
                best_error = error
                best_combo = combo_sorted
                best_gaps = gaps

        if best_error > max_angle_error:
            return None, None

        return best_combo, {"error": best_error, "gaps": best_gaps}

    # ------------------------------------------------------------------
    @staticmethod
    def calculate_fermat_point(a, b, c):
        """
        计算三角形三个顶点的 Fermat (Torricelli) 点 (2D)。

        规则:
          - 若任意内角 >= 120°，返回该顶点
          - 否则在每条边外侧构造等边三角形，连线交点即为 Fermat 点
            (该点到三顶点连线互成 120°)

        Args:
            a, b, c: numpy (2,)  三角形三顶点

        Returns:
            fermat:    numpy (2,)  Fermat 点
            is_vertex: bool       True 表示返回的是某个顶点 (角度 >= 120°)
        """
        a = np.asarray(a, dtype=np.float64)
        b = np.asarray(b, dtype=np.float64)
        c = np.asarray(c, dtype=np.float64)

        # 边长
        ab = np.linalg.norm(b - a)
        bc = np.linalg.norm(c - b)
        ca = np.linalg.norm(a - c)

        # 退化三角形
        if ab < 1.0e-9 or bc < 1.0e-9 or ca < 1.0e-9:
            return (a + b + c) / 3.0, False

        # 角度 (余弦定理)
        cos_a = clamp((ab**2 + ca**2 - bc**2) / (2.0 * ab * ca), -1.0, 1.0)
        cos_b = clamp((ab**2 + bc**2 - ca**2) / (2.0 * ab * bc), -1.0, 1.0)
        cos_c = clamp((bc**2 + ca**2 - ab**2) / (2.0 * bc * ca), -1.0, 1.0)

        angle_a = math.acos(cos_a)
        angle_b = math.acos(cos_b)
        angle_c = math.acos(cos_c)

        threshold = 2.0 * math.pi / 3.0  # 120°

        if angle_a >= threshold:
            return a.copy(), True
        if angle_b >= threshold:
            return b.copy(), True
        if angle_c >= threshold:
            return c.copy(), True

        # --- 内部 Fermat 点: Torricelli 构造 ---
        # 在 AB 边外侧构造等边三角形，得到 C'
        v_ab = b - a
        n_ab = np.array([-v_ab[1], v_ab[0]])  # AB 的法向量
        side_c = np.sign(np.dot(c - a, n_ab))
        # 外侧方向: 与 C 所在侧相反
        rot_angle = -math.pi / 3.0 if side_c >= 0 else math.pi / 3.0
        cos_r, sin_r = math.cos(rot_angle), math.sin(rot_angle)
        rot_mat = np.array([[cos_r, -sin_r], [sin_r, cos_r]])
        c_prime = a + rot_mat @ v_ab

        # 在 BC 边外侧构造等边三角形，得到 A'
        v_bc = c - b
        n_bc = np.array([-v_bc[1], v_bc[0]])
        side_a = np.sign(np.dot(a - b, n_bc))
        rot_angle2 = -math.pi / 3.0 if side_a >= 0 else math.pi / 3.0
        cos_r2, sin_r2 = math.cos(rot_angle2), math.sin(rot_angle2)
        rot_mat2 = np.array([[cos_r2, -sin_r2], [sin_r2, cos_r2]])
        a_prime = b + rot_mat2 @ v_bc

        # 两条 Torricelli 线 CC' 与 AA' 的交点
        # C  + t1*(C' - C)  =  A  + t2*(A' - A)
        d1 = c_prime - c
        d2 = a_prime - a
        M = np.column_stack([d1, -d2])
        rhs = a - c

        det = float(M[0, 0] * M[1, 1] - M[0, 1] * M[1, 0])
        if abs(det) < 1.0e-10:
            # 数值退化，退回重心
            return (a + b + c) / 3.0, False

        t = np.linalg.solve(M, rhs)
        fermat = c + t[0] * d1
        return fermat, False

    # ------------------------------------------------------------------
    @staticmethod
    def _compute_blade_angles(centers_2d, fermat_2d):
        """
        计算三片叶片相对于 Fermat 点的角度 (在转子平面内)。

        Args:
            centers_2d: list of numpy (2,)  三个 BRI 中心
            fermat_2d:  numpy (2,)          Fermat 点

        Returns:
            angles: list of float  三片叶片的全局角度 (度)
        """
        angles = []
        for c in centers_2d:
            d = c - fermat_2d
            ang = math.degrees(math.atan2(float(d[1]), float(d[0])))
            ang = ang % 360.0
            angles.append(ang)
        return sorted(angles)

    # ==================================================================
    # 发布
    # ==================================================================

    def _publish(self, result):
        """发布 hub 位置 + 可视化"""
        now = rospy.Time.now()

        # Hub position
        hub_msg = PointStamped()
        hub_msg.header.frame_id = FRAME_ID
        hub_msg.header.stamp = now
        fh = result["fermat_hub"]
        hub_msg.point = make_point(fh[0], fh[1], fh[2])
        self._hub_pub.publish(hub_msg)
        self._hub_center_pub.publish(hub_msg)

        # Pose.position按需求保存向量/坐标，orientation保持合法单位四元数。
        direction_array = PoseArray()
        direction_array.header.frame_id = FRAME_ID
        direction_array.header.stamp = now
        bri_array = PoseArray()
        bri_array.header = direction_array.header
        for center in result["bri_centers_3d"]:
            center = np.asarray(center, dtype=np.float64)
            direction = unit(center - np.asarray(fh, dtype=np.float64))
            direction_pose = Pose()
            direction_pose.position = make_point(
                direction[0], direction[1], direction[2])
            direction_pose.orientation.w = 1.0
            direction_array.poses.append(direction_pose)

            bri_pose = Pose()
            bri_pose.position = make_point(center[0], center[1], center[2])
            bri_pose.orientation.w = 1.0
            bri_array.poses.append(bri_pose)
        self._blade_direction_pub.publish(direction_array)
        self._bri_points_pub.publish(bri_array)

        # Markers
        ma = self._build_markers(result, now)
        self._vis_pub.publish(ma)

    # ------------------------------------------------------------------
    def _build_markers(self, r, stamp):
        """构建全部 RViz Marker: BRI球体、三角形、Hub、连线、搜索环、所有cluster + 角度标签"""
        ma = MarkerArray()

        delete = Marker()
        delete.action = Marker.DELETEALL
        ma.markers.append(delete)

        lifetime = rospy.Duration(MARKER_LIFETIME)

        def _mk(mid, mtype):
            m = Marker()
            m.header.frame_id = FRAME_ID
            m.header.stamp = stamp
            m.ns = "fermat_hub_opt"
            m.id = mid
            m.type = mtype
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.lifetime = lifetime
            return m

        # 获取被选中 label 集合
        selected_labels = set()
        if r.get("selected_combo"):
            selected_labels = {c["label"] for c in r["selected_combo"]}

        # --- (0) 所有 DBSCAN cluster 中心: 未选中=灰色, 选中=蓝色 ---
        all_info = r.get("all_cluster_info", [])
        if all_info:
            # 未选中的灰色球
            gray_marker = _mk(0, Marker.SPHERE_LIST)
            gray_marker.scale.x = gray_marker.scale.y = gray_marker.scale.z = 0.35
            gray_marker.color.r = 0.45
            gray_marker.color.g = 0.45
            gray_marker.color.b = 0.45
            gray_marker.color.a = 0.55
            for ci in all_info:
                if ci["label"] not in selected_labels:
                    c3 = ci.get("center_3d")
                    if c3 is not None:
                        gray_marker.points.append(
                            make_point(c3[0], c3[1], c3[2]))
            ma.markers.append(gray_marker)

        # --- (1) 三个 BRI 中心: 蓝色球体 (SPHERE_LIST) ---
        bri_marker = _mk(1, Marker.SPHERE_LIST)
        bri_marker.scale.x = bri_marker.scale.y = bri_marker.scale.z = 0.4
        bri_marker.color.r = 0.1
        bri_marker.color.g = 0.4
        bri_marker.color.b = 1.0
        bri_marker.color.a = 0.9
        for c3 in r["bri_centers_3d"]:
            bri_marker.points.append(make_point(c3[0], c3[1], c3[2]))
        ma.markers.append(bri_marker)

        # --- (1b) 所有 cluster 角度标签 (TEXT_VIEW_FACING) ---
        if all_info:
            for i, ci in enumerate(all_info):
                is_sel = ci["label"] in selected_labels
                text_marker = _mk(50 + i, Marker.TEXT_VIEW_FACING)
                c3 = ci.get("center_3d")
                if c3 is None:
                    continue
                text_marker.pose.position = make_point(
                    c3[0], c3[1], c3[2] + 0.6)
                text_marker.scale.z = 0.35
                prefix = ">> " if is_sel else ""
                text_marker.text = "%sC%d: %.0fdeg (%dpts)" % (
                    prefix, ci["label"],
                    ci.get("angle", 0), ci.get("size", 0))
                if is_sel:
                    text_marker.color.r = 0.3
                    text_marker.color.g = 0.9
                    text_marker.color.b = 1.0
                    text_marker.color.a = 1.0
                else:
                    text_marker.color.r = 0.6
                    text_marker.color.g = 0.6
                    text_marker.color.b = 0.6
                    text_marker.color.a = 0.7
                ma.markers.append(text_marker)

        # --- (2) BRI 三角形: 黄色 LINE_STRIP ---
        tri_marker = _mk(2, Marker.LINE_STRIP)
        tri_marker.scale.x = 0.08
        tri_marker.color.r = 1.0
        tri_marker.color.g = 1.0
        tri_marker.color.b = 0.0
        tri_marker.color.a = 0.85
        for c3 in r["bri_centers_3d"]:
            tri_marker.points.append(make_point(c3[0], c3[1], c3[2]))
        c0 = r["bri_centers_3d"][0]
        tri_marker.points.append(make_point(c0[0], c0[1], c0[2]))
        ma.markers.append(tri_marker)

        # --- (3) 最终 Hub Center: 红色球体 ---
        hub_marker = _mk(3, Marker.SPHERE)
        fh = r["fermat_hub"]
        hub_marker.pose.position = make_point(fh[0], fh[1], fh[2])
        hub_marker.scale.x = hub_marker.scale.y = hub_marker.scale.z = 0.55
        hub_marker.color.r = 1.0
        hub_marker.color.g = 0.05
        hub_marker.color.b = 0.05
        hub_marker.color.a = 1.0
        ma.markers.append(hub_marker)

        # --- (4) Hub 到三个 BRI 点: 绿色 LINE_LIST ---
        line_marker = _mk(4, Marker.LINE_LIST)
        line_marker.scale.x = 0.05
        line_marker.color.r = 0.0
        line_marker.color.g = 0.8
        line_marker.color.b = 0.2
        line_marker.color.a = 0.75
        for c3 in r["bri_centers_3d"]:
            line_marker.points.append(make_point(fh[0], fh[1], fh[2]))
            line_marker.points.append(make_point(c3[0], c3[1], c3[2]))
        ma.markers.append(line_marker)

        # --- (5) 初始 Hub: 白色球体 ---
        init_marker = _mk(5, Marker.SPHERE)
        ih = r["initial_hub"]
        init_marker.pose.position = make_point(ih[0], ih[1], ih[2])
        init_marker.scale.x = init_marker.scale.y = init_marker.scale.z = 0.5
        init_marker.color.r = 1.0
        init_marker.color.g = 1.0
        init_marker.color.b = 1.0
        init_marker.color.a = 0.7
        ma.markers.append(init_marker)

        # --- (6) 搜索圆环: LINE_STRIP (每个环独立 marker id: 100+) ---
        ring_color_cycle = [
            (0.3, 0.7, 1.0),
            (0.7, 0.3, 1.0),
            (0.3, 1.0, 0.7),
        ]
        for ri, (center, ring_pts) in enumerate(r["rings"]):
            ring_marker = _mk(100 + ri, Marker.LINE_STRIP)
            ring_marker.scale.x = 0.03
            cr, cg, cb = ring_color_cycle[ri % len(ring_color_cycle)]
            ring_marker.color.r = cr
            ring_marker.color.g = cg
            ring_marker.color.b = cb
            ring_marker.color.a = 0.4
            for pt in ring_pts:
                ring_marker.points.append(make_point(pt[0], pt[1], pt[2]))
            ring_marker.points.append(make_point(
                ring_pts[0][0], ring_pts[0][1], ring_pts[0][2]))
            ma.markers.append(ring_marker)

        return ma

    # ------------------------------------------------------------------
    def _publish_failure(self):
        """发布空可视化 (清除旧内容)"""
        ma = MarkerArray()
        delete = Marker()
        delete.action = Marker.DELETEALL
        ma.markers.append(delete)
        self._vis_pub.publish(ma)

    # ------------------------------------------------------------------
    def _print_result(self, r, started):
        """终端输出: 所有 cluster + 选中 BRI + 角度间隔 + Fermat Hub"""
        ih = r["initial_hub"]
        all_info = r.get("all_cluster_info", [])
        P1, P2, P3 = r["bri_centers_3d"]
        fh = r["fermat_hub"]
        angles = r["blade_angles"]
        select_info = r.get("select_info", {})
        gaps = select_info.get("gaps", []) if select_info else []

        # 叶片间夹角
        spacing = []
        for i in range(3):
            sp = (angles[(i + 1) % 3] - angles[i]) % 360.0
            spacing.append(sp)

        status = "SUCCESS"
        if r["is_vertex"]:
            status = "SUCCESS (vertex, angle>=120deg)"
        for sp in spacing:
            if abs(sp - 120.0) > BLADE_ANGLE_TOLERANCE:
                status = "SUCCESS (blade spacing off)"
                break

        dt_ms = int(1000.0 * (time.time() - started))

        # 构建输出
        lines = []
        lines.append("=" * 56)
        lines.append("  Fermat Hub Optimizer Result  (eps=%.2f)" % r.get("eps_used", 0))
        lines.append("=" * 56)

        # 所有 DBSCAN cluster
        lines.append("  DBSCAN clusters (%d total):" % len(all_info))
        if all_info:
            selected_labels = {c["label"] for c in r.get("selected_combo", [])}
            for ci in all_info:
                marker = " [SELECTED]" if ci["label"] in selected_labels else ""
                c3 = ci.get("center_3d")
                lines.append("    cluster %d: size=%-4d  angle=%-7.1f deg  dist=%.2f m%s" %
                             (ci["label"], ci.get("size", 0),
                              ci.get("angle", 0), ci.get("dist_to_hub", 0), marker))
                if c3 is not None:
                    lines.append("             center=(%.2f, %.2f, %.2f)" %
                                 (c3[0], c3[1], c3[2]))
        lines.append("  " + "-" * 52)

        # 选中的 BRI
        lines.append("  Selected BRI (120deg constraint):")
        selected = r.get("selected_combo", [])
        for i, c in enumerate(selected):
            lines.append("    P%d: angle=%.1f deg  dist=%.2f m  size=%d" %
                         (i + 1, c["angle"], c["dist_to_hub"], c["size"]))

        lines.append("  " + "-" * 52)
        lines.append("  Angle gaps:  %.1f deg  %.1f deg  %.1f deg" %
                     (gaps[0], gaps[1], gaps[2]) if len(gaps) == 3 else "  Angle gaps:  N/A")
        err_120 = select_info.get("error", 0) if select_info else 0
        lines.append("  120 degree error:  %.1f deg" % err_120)
        lines.append("  " + "-" * 52)
        lines.append("  Initial Hub:   (%.3f, %.3f, %.3f)" % (ih[0], ih[1], ih[2]))
        lines.append("  Fermat Hub:    (%.3f, %.3f, %.3f)" % (fh[0], fh[1], fh[2]))
        lines.append("  Blade angles:  %.1f deg  %.1f deg  %.1f deg" %
                     (angles[0], angles[1], angles[2]))
        lines.append("  Blade spacing: %.1f deg  %.1f deg  %.1f deg" %
                     (spacing[0], spacing[1], spacing[2]))
        lines.append("  Status:        %s" % status)
        lines.append("  Processing:    %d ms" % dt_ms)
        lines.append("=" * 56)

        rospy.loginfo("\n" + "\n".join(lines))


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
"""根据Fermat Hub、三叶片方向和转子法向估计风机停机角。"""

import math

import numpy as np
import rospy
from geometry_msgs.msg import PointStamped, PoseArray, Vector3Stamped
from std_msgs.msg import Float32MultiArray, String
from visualization_msgs.msg import Marker, MarkerArray


# ============================= 可调阈值 =============================
ANGLE_THRESHOLD_DEG = 1.0       # 相邻候选角的最大稳定变化
STABLE_FRAME_NUM = 5            # 连续稳定帧数
BLADE_SPACING_TARGET_DEG = 120.0
BLADE_SPACING_TOLERANCE_DEG = 15.0
ARROW_LENGTH_M = 8.0
ZERO_AXIS_LENGTH_M = 3.0
PROCESS_RATE_HZ = 5.0


def unit(vector):
    norm = float(np.linalg.norm(vector))
    return vector / norm if norm > 1.0e-9 else None


def circular_error_deg(a, b):
    """计算两个0~360度角的最小圆周差。"""
    return abs((float(a) - float(b) + 180.0) % 360.0 - 180.0)


class BladeRestAngleEstimator:
    def __init__(self):
        self.hub = None
        self.normal = None
        self.directions = None
        self.frame_id = "map"
        self.previous_angles = None
        self.locked_angles = None
        self.locked_directions = None
        self.stable_count = 0
        self.converged = False

        rospy.Subscriber("/hub_center", PointStamped, self._hub_cb,
                         queue_size=1)
        rospy.Subscriber("/blade_direction", PoseArray, self._direction_cb,
                         queue_size=1)
        rospy.Subscriber("/rotor_normal", Vector3Stamped, self._normal_cb,
                         queue_size=1)

        # blade_id为可读编号/状态，rest_angle依次保存Blade1~3角度。
        self.blade_id_pub = rospy.Publisher("/blade_id", String,
                                            queue_size=1, latch=True)
        self.rest_angle_pub = rospy.Publisher(
            "/rest_angle", Float32MultiArray, queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher(
            "/blade_rest_angle_markers", MarkerArray,
            queue_size=1, latch=True)
        self.timer = rospy.Timer(rospy.Duration(1.0 / PROCESS_RATE_HZ),
                                 self._timer_cb)
        rospy.loginfo("blade_rest_angle_estimator ready")

    def _hub_cb(self, msg):
        self.hub = np.array((msg.point.x, msg.point.y, msg.point.z),
                            dtype=np.float64)
        if msg.header.frame_id:
            self.frame_id = msg.header.frame_id

    def _normal_cb(self, msg):
        normal = unit(np.array((msg.vector.x, msg.vector.y, msg.vector.z),
                               dtype=np.float64))
        if normal is not None:
            self.normal = normal
        if msg.header.frame_id:
            self.frame_id = msg.header.frame_id

    def _direction_cb(self, msg):
        if len(msg.poses) != 3:
            self.directions = None
            rospy.logwarn_throttle(
                2.0, "停机角FAIL: blade_direction数量=%d，不等于3",
                len(msg.poses))
            return
        directions = []
        for pose in msg.poses:
            direction = unit(np.array((pose.position.x, pose.position.y,
                                       pose.position.z), dtype=np.float64))
            if direction is None:
                self.directions = None
                rospy.logwarn_throttle(2.0, "停机角FAIL: 存在零长度叶片方向")
                return
            directions.append(direction)
        self.directions = directions
        if msg.header.frame_id:
            self.frame_id = msg.header.frame_id

    def _calculate(self):
        if self.hub is None or self.normal is None or self.directions is None:
            return None, "等待hub_center、blade_direction和rotor_normal"

        # 世界重力向下方向投影到转子平面，定义为0度方向。
        gravity = np.array((0.0, 0.0, -1.0), dtype=np.float64)
        axis0 = unit(gravity - np.dot(gravity, self.normal) * self.normal)
        if axis0 is None:
            return None, "转子法向与重力方向平行，无法建立0度轴"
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
        return (angles, directions, axis0), None

    def _timer_cb(self, _event):
        calculated, error = self._calculate()
        if calculated is None:
            rospy.logwarn_throttle(2.0, "停机角FAIL: %s", error)
            self._publish_failure(error)
            return
        angles, directions, axis0 = calculated

        if not self.converged:
            if self.previous_angles is None:
                self.stable_count = 0
            else:
                errors = [circular_error_deg(a, b)
                          for a, b in zip(angles, self.previous_angles)]
                self.stable_count = (self.stable_count + 1
                                     if max(errors) < ANGLE_THRESHOLD_DEG else 0)
            self.previous_angles = list(angles)
            if self.stable_count >= STABLE_FRAME_NUM:
                self.converged = True
                self.locked_angles = list(angles)
                self.locked_directions = [direction.copy()
                                          for direction in directions]
                rospy.loginfo("REST_ANGLE_CONVERGED: %.2f, %.2f, %.2f deg",
                              *self.locked_angles)

        output_angles = self.locked_angles if self.converged else angles
        output_directions = (self.locked_directions if self.converged
                             else directions)
        self._publish(output_angles, output_directions, axis0)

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

    def _publish(self, angles, directions, axis0):
        status = "REST_ANGLE_CONVERGED" if self.converged else "ESTIMATING"
        self.rest_angle_pub.publish(Float32MultiArray(data=angles))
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
        zero_text.text = "0 deg"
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
        status_marker.color.g = 1.0 if self.converged else 0.8
        status_marker.color.r = 0.0 if self.converged else 1.0
        status_marker.color.a = 1.0
        status_marker.text = (
            "Rotor Rest Angle: %s (%d/%d)\n"
            "Blade1=%.1f deg\nBlade2=%.1f deg\nBlade3=%.1f deg" %
            (status, self.stable_count, STABLE_FRAME_NUM,
             angles[0], angles[1], angles[2]))
        markers.markers.append(status_marker)
        self.marker_pub.publish(markers)

    def _publish_failure(self, reason):
        self.blade_id_pub.publish(String(data="FAIL: " + reason))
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
