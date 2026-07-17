#!/usr/bin/env python3
"""三叶片轮毂正对位置检测（ROS1 / Noetic，单文件实现）。

运行：
  chmod +x blade_hub_front_detector.py
  rosrun fans_move blade_hub_front_detector.py

输入：~input_cloud_topic (sensor_msgs/PointCloud2，默认 /cloud_recent，最近1秒滑动点云)
      ~odometry_topic  (nav_msgs/Odometry，默认 /Odometry)
输出：/blade_cluster_cloud      彩色聚类点云（RViz: PointCloud2）
      /blade_detection_markers  中心、叶片轴、法向、平面和状态（RViz: MarkerArray）
      /blade_pose_aligned       是否稳定正对（std_msgs/Bool）
      /blade_pose_confidence    置信度 0..1（std_msgs/Float32）
      /blade_pose_status        可读诊断（std_msgs/String）

坐标说明：若点云在 map 等世界坐标系，节点使用里程计位置计算视线；若点云
在相机坐标系且无法取得同坐标系里程计，则认为相机位于原点。可用
~sensor_at_origin:=true 强制使用原点。轮毂中心、风机平面和叶片方向默认
全部由每一帧实时点云估计。只有显式设置 ~use_hub_prior:=true 时，才会
使用 ~hub_center 或 /tower/* 作为调试先验。
"""

import math
import struct
import time

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from geometry_msgs.msg import Point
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
        self.cloud_topic = rospy.get_param("~input_cloud_topic", "/cloud_recent")
        self.odom_topic = rospy.get_param("~odometry_topic", "/Odometry")
        self.sensor_at_origin = bool(rospy.get_param("~sensor_at_origin", False))
        self.use_hub_prior = bool(rospy.get_param("~use_hub_prior", False))

        # 点云与 ROI；模型尺度较大，所以默认值与已有工程保持一致。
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
        self.roi_radius = float(rospy.get_param("~roi_radius", 45.0))
        # 沿“飞行器到轮毂”视线保留的半厚度。球形 ROI 会混入塔架和背景，
        # 因此需要先切出一个轮毂薄层再拟合转子平面。
        self.roi_depth = float(rospy.get_param("~roi_depth", 4.0))
        self.outlier_radius = float(rospy.get_param("~outlier_radius", 0.9))
        self.outlier_min_neighbors = int(rospy.get_param("~outlier_min_neighbors", 2))

        # 三叶片分割与几何阈值。
        self.hub_radius = float(rospy.get_param("~hub_radius", -1.0))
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
        self.rng = np.random.RandomState(7)

        self.cloud_pub = rospy.Publisher("/blade_cluster_cloud", PointCloud2, queue_size=1)
        self.marker_pub = rospy.Publisher("/blade_detection_markers", MarkerArray, queue_size=1)
        self.bool_pub = rospy.Publisher("/blade_pose_aligned", Bool, queue_size=1)
        self.conf_pub = rospy.Publisher("/blade_pose_confidence", Float32, queue_size=1)
        self.status_pub = rospy.Publisher("/blade_pose_status", String, queue_size=1)
        rospy.Subscriber(self.odom_topic, Odometry, self._odom_cb, queue_size=1)
        rospy.Subscriber(self.cloud_topic, PointCloud2, self._cloud_cb, queue_size=1,
                         buff_size=8 * 1024 * 1024)
        rospy.loginfo("blade_hub_front_detector: cloud=%s odom=%s", self.cloud_topic,
                      self.odom_topic)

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

    def _known_hub(self):
        if not self.use_hub_prior:
            return None, "realtime_cloud"
        value = rospy.get_param("~hub_center", [])
        if isinstance(value, (list, tuple)) and len(value) == 3:
            return np.asarray(value, dtype=np.float64), "parameter"
        try:
            return np.array((rospy.get_param("/tower/circle_cx"),
                             rospy.get_param("/tower/circle_cy"),
                             rospy.get_param("/tower/z_max")), dtype=np.float64), "tower"
        except KeyError:
            return None, "estimated"

    def _cloud_cb(self, msg):
        started = time.time()
        self.frame_id = msg.header.frame_id or self.frame_id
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
            # 工程中 tower_detector 会给出轮毂先验；先做球形 ROI，防止塔筒、
            # 地面和相邻物体主导后面的 PCA。未知中心时保留全体点供自估计。
            hub_prior, _ = self._known_hub()
            if hub_prior is not None and self.roi_radius > 0.0:
                local = np.linalg.norm(pts - hub_prior, axis=1) <= self.roi_radius
                if np.count_nonzero(local) >= self.min_blade_points * 3:
                    pts = pts[local]
            pts = self._voxel(pts)
            pts = self._limit_points(pts)
            pts = self._remove_outliers(pts)
            result = self._detect(pts)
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
        center = hub if hub is not None else np.median(pts, axis=0)
        q = pts - center
        cov = np.dot(q.T, q) / max(1, len(q) - 1)
        values, vectors = np.linalg.eigh(cov)
        order = np.argsort(values)
        normal = unit(vectors[:, order[0]])
        u = unit(vectors[:, order[2]])
        v = unit(np.cross(normal, u))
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
        hub_r = self.hub_radius if self.hub_radius > 0.0 else self.hub_ratio * outer_scale
        outer = radius > hub_r
        theta = np.arctan2(delta[:, 1], delta[:, 0])
        # 扫描 0..120° 模板相位，最小化所有外部点到最近径向轴的鲁棒残差。
        best_phase, best_cost = 0.0, float("inf")
        scan = np.linspace(0.0, TAU / 3.0, 181, endpoint=False)
        weights = np.clip(radius / outer_scale, 0.15, 1.0)
        for phase in scan:
            residual = ((theta - phase + math.pi / 3.0) % (TAU / 3.0)) - math.pi / 3.0
            cost = float(np.sum(weights[outer] * np.minimum(residual[outer] ** 2,
                                                            math.radians(45.0) ** 2)))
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

    def _detect(self, pts):
        known_hub, center_source = self._known_hub()
        # 已知轮毂且有飞行器位置时，先沿当前视线切取薄层。即便尚未正对，
        # 该薄层也会保留轮毂附近的叶片，却能有效排除塔筒和远处背景。
        # 正对与否仍由薄层内点云重新估计出的法向判断，而不是直接假定视线
        # 就是风机法向。
        slab_kept = len(pts)
        sensor0, sensor0_known = self._sensor_position()
        if self.use_hub_prior and known_hub is not None and sensor0_known and self.roi_depth > 0.0:
            sight = unit(sensor0 - known_hub)
            if np.linalg.norm(sight) > 0.5:
                depth = np.abs((pts - known_hub).dot(sight))
                slab = depth <= self.roi_depth
                if np.count_nonzero(slab) >= self.min_blade_points * 3:
                    pts = pts[slab]
                    slab_kept = len(pts)
        center3, u, v, normal = self._initial_plane(pts, known_hub)
        rel = pts - center3
        xy = np.column_stack((rel.dot(u), rel.dot(v)))
        center2 = np.zeros(2) if known_hub is not None else self._estimate_center_2d(xy)

        # 首轮角聚类，然后用三条叶片轴的交点细化未知中心，再聚类一次。
        labels, _, radius, hub_r = self._phase_cluster(xy, center2)
        if known_hub is None:
            cs, ds = [], []
            for k in range(3):
                ids = np.flatnonzero(labels == k)
                if len(ids) >= self.min_blade_points:
                    d, _, _, _ = self._fit_blade(xy, ids, center2)
                    cs.append(np.mean(xy[ids], axis=0)); ds.append(d)
            if len(cs) == 3:
                refined = self._line_intersection_center(cs, ds, center2)
                if np.linalg.norm(refined - center2) < max(0.35 * np.percentile(radius, 95), 2.0):
                    center2 = refined
                    labels, _, radius, hub_r = self._phase_cluster(xy, center2)

        hub = center3 + center2[0] * u + center2[1] * v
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
                "u": u, "v": v, "blade_dirs": blade_dirs, "valid_ids": valid_ids,
                "blade_stats": blade_stats, "blade_count": blade_count, "angles": angles,
                "angle_error": angle_error, "axis_error": axis_error,
                "normal_angle": normal_angle, "lateral_angle": lateral_angle,
                "confidence": confidence, "reasons": reasons, "hub_radius": hub_r,
                "center_source": center_source, "group_counts": group_counts,
                "group_elongations": group_elongations, "slab_points": slab_kept}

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
        self.bool_pub.publish(Bool(data=self.aligned))
        self.conf_pub.publish(Float32(data=float(result["confidence"])))
        angles = ",".join("%.1f" % a for a in result["angles"]) or "--"
        reason = "位置符合要求" if self.aligned else "; ".join(result["reasons"] or ["未稳定"])
        shapes = ",".join("%.2f" % x for x in result["group_elongations"])
        text = ("%s | slab=%d blades=%d groups=%s elong=[%s] angles=[%s] angle_err=%.1fdeg "
                "axis_err=%.2fm normal=%.1fdeg confidence=%.2f hub=%s | %s" %
                ("ALIGNED" if self.aligned else "NOT ALIGNED", result["slab_points"], result["blade_count"],
                 str(result["group_counts"]), shapes, angles, result["angle_error"], result["axis_error"],
                 result["normal_angle"], result["confidence"],
                 result["center_source"], reason))
        self.status_pub.publish(String(data=text))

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
        ma = MarkerArray()
        delete = Marker(); delete.action = Marker.DELETEALL; ma.markers.append(delete)
        ok_color = (0.05, 1.0, 0.15) if self.aligned else (1.0, 0.12, 0.05)

        hub = self._base_marker(header, 1, Marker.SPHERE)
        hub.pose.position = point(r["hub"])
        hub.scale.x = hub.scale.y = hub.scale.z = max(0.6, 0.8 * r["hub_radius"])
        hub.color.r, hub.color.g, hub.color.b = ok_color; hub.color.a = 0.9
        ma.markers.append(hub)

        lengths = [max(3.0, 1.35 * s[3]) for s in r["blade_stats"]]
        for i, (direction, length) in enumerate(zip(r["blade_dirs"], lengths)):
            arrow = self._base_marker(header, 10 + i, Marker.ARROW)
            arrow.points = [point(r["hub"]), point(r["hub"] + length * direction)]
            arrow.scale.x = 0.22; arrow.scale.y = 0.55; arrow.scale.z = 0.75
            arrow.color.r, arrow.color.g, arrow.color.b = BLADE_COLORS[i]; arrow.color.a = 1.0
            ma.markers.append(arrow)

        normal = self._base_marker(header, 20, Marker.ARROW)
        normal.points = [point(r["hub"]), point(r["hub"] + 5.0 * r["normal"])]
        normal.scale.x = 0.18; normal.scale.y = 0.5; normal.scale.z = 0.7
        normal.color.r = 1.0; normal.color.g = 0.3; normal.color.b = 1.0; normal.color.a = 1.0
        ma.markers.append(normal)

        ring = self._base_marker(header, 21, Marker.LINE_STRIP)
        radius = max([s[3] for s in r["blade_stats"]] or [3.0])
        ring.scale.x = 0.12; ring.color.r = 0.1; ring.color.g = 0.9; ring.color.b = 1.0; ring.color.a = 0.65
        ring.points = [point(r["hub"] + radius * (math.cos(a) * r["u"] + math.sin(a) * r["v"]))
                       for a in np.linspace(0.0, TAU, 73)]
        ma.markers.append(ring)

        status = self._base_marker(header, 30, Marker.TEXT_VIEW_FACING)
        status.pose.position = point(r["hub"] + (radius + 2.0) * r["v"])
        status.scale.z = max(0.65, radius * 0.065)
        angles = ", ".join("%.1f" % a for a in r["angles"]) or "N/A"
        blade_ok = r["blade_count"] == 3
        angle_ok = bool(r["angles"]) and r["angle_error"] <= self.angle_tol
        axis_ok = r["axis_error"] <= self.axis_tol
        view_limit = min(self.max_normal_angle, self.max_lateral_angle)
        view_ok = r["normal_angle"] <= view_limit
        failures = []
        if not blade_ok: failures.append("BLADE COUNT")
        if not angle_ok: failures.append("BLADE SPACING")
        if not axis_ok: failures.append("AXIS CONVERGENCE")
        if not view_ok: failures.append("VIEW POSITION")
        if not failures and not self.aligned: failures.append("WAITING FOR STABLE FRAMES")
        detail = "NONE" if self.aligned else " | ".join(failures or ["GEOMETRY CHECK"])
        status.text = (
            "STATUS: %s\n"
            "Blades detected: %d / 3  [%s]\n"
            "Blade spacing: %s deg  [%s]\n"
            "  Target: 120 deg (+/- %.0f deg), mean error: %.1f deg\n"
            "Axis convergence: %.2f m  [%s]  (limit %.2f m)\n"
            "View-to-normal angle: %.1f deg  [%s]  (limit %.1f deg)\n"
            "Confidence: %.2f / 1.00\n"
            "Failed checks: %s" %
            ("ALIGNED" if self.aligned else "NOT ALIGNED",
             r["blade_count"], "PASS" if blade_ok else "FAIL",
             angles, "PASS" if angle_ok else "FAIL", self.angle_tol, r["angle_error"],
             r["axis_error"], "PASS" if axis_ok else "FAIL", self.axis_tol,
             r["normal_angle"], "PASS" if view_ok else "FAIL", view_limit,
             r["confidence"], detail))
        status.color.r, status.color.g, status.color.b = ok_color; status.color.a = 1.0
        ma.markers.append(status)
        self.marker_pub.publish(ma)

    def _failure(self, reason, header):
        self._update_hysteresis(False)
        self.bool_pub.publish(Bool(data=self.aligned))
        self.conf_pub.publish(Float32(data=0.0))
        self.status_pub.publish(String(data="NOT ALIGNED | " + reason))
        ma = MarkerArray(); delete = Marker(); delete.action = Marker.DELETEALL
        ma.markers.append(delete)
        text = self._base_marker(header, 30, Marker.TEXT_VIEW_FACING)
        text.pose.position = Point(0.0, 0.0, 0.0); text.scale.z = 1.0
        text.color.r = 1.0; text.color.g = 0.15; text.color.a = 1.0
        text.text = "NOT ALIGNED\n" + reason
        ma.markers.append(text); self.marker_pub.publish(ma)


if __name__ == "__main__":
    rospy.init_node("blade_hub_front_detector")
    try:
        BladeHubFrontDetector()
        rospy.spin()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        pass
