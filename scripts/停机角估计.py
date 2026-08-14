#!/usr/bin/env python3
import rospy
_FERMAT_HUB_OPTIMIZER_SOURCE = r'''import math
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
def clamp(x, lo=0.0, hi=1.0):
    return max(lo, min(hi, float(x)))
def unit(v):
    n = float(np.linalg.norm(v))
    return v / n if n > 1.0e-12 else np.zeros_like(v)
def make_point(x, y, z):
    return Point(float(x), float(y), float(z))
class FermatHubOptimizer:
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
        self._latest_blade_pts = None
        self._latest_blade_labels = None
        self._rotor_normal = None
        self._rotor_plane_point = None
        self._locked_rotor_normal = None
        self._hub_reference = None
        self._coarse_ready = False
        self._occupancy_snapshot = (
            frozenset(), rospy.Time(0), "", 0)
        self._odom_position = None
        self._odom_frame = ""
        self._odom_received = rospy.Time(0)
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
        self._locked_ring_radius = None
        self._radius_candidates = None
        self._locked_radius_failures = 0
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
        # 同一轮巡检优先复用已验证的半径；但占据栅格会随观察位置和
        # 射线更新而变化。连续失败时必须允许扩展半径候选，否则一次早期
        # 的偏差会把后续 BRI 搜索永久锁死在错误半径上。
        self.strict_ring_radius_lock = bool(get(
            "strict_ring_radius_lock", False))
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
        return (int(header.seq), int(header.stamp.to_nsec()),
                str(header.frame_id or "").lstrip("/"))
    def _frame_matches(self, frame):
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
            if self._phase not in (self.WAIT_STOP, self.WAIT_COARSE):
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
            if self._phase not in (self.WAIT_STOP, self.WAIT_COARSE):
                return
            self._rotor_plane_point = plane_point
        else:
            rospy.logerr_throttle(1.0, "ignoring non-finite rotor_plane_point")
    def _search_plane_reference(self):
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
            # 距离保持阶段会幂等重发同一 ACK；几何已收敛或已失败时不再
            # 等待 ACK，这类重复消息是预期行为，不应被显示成告警。
            log = (rospy.logdebug_throttle
                   if self._phase in (self.CONVERGED, self.FAILED)
                   else rospy.logwarn_throttle)
            log(2.0, "ignoring stale target ACK identity=%s active=%s phase=%s",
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
        plane_reference = self._search_plane_reference()
        if plane_reference is None:
            raise RuntimeError("rotor plane reference is unavailable")
        if np.dot(normal, np.asarray(origin) - plane_reference) < 0.0:
            normal = -normal
        return normal
    def _estimate_ring_radii(self, occupied_keys, normal, origin):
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
        midpoint = 0.5 * (low + high)
        ordered = sorted((float(value) for value in radii),
                         key=lambda value: abs(value - midpoint))
        return ordered
    def _locked_radius_schedule(self):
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
        unique = []
        for radius in radii:
            radius = max(self.min_ring_radius, float(radius))
            if not any(abs(radius - known) < 0.25 * self.resolution
                       for known in unique):
                unique.append(radius)
        return unique
    def _ring_radii_for_snapshot(self, occupied_keys, normal, origin):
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
            return
        self._locked_ring_radius = radius
        self._locked_radius_failures = 0
        rospy.loginfo("Fermat ring radius locked for session: %.3fm", radius)
    def _depth_indices_near_coarse_plane(self, distance_to_plane,
                                         search_depth, depth_count):
        if not self.coarse_plane_local_search or depth_count <= 1:
            return list(range(depth_count))
        anchor_depth = clamp(distance_to_plane, 0.0, search_depth)
        anchor_index = int(round(anchor_depth / self.depth_step))
        anchor_index = max(0, min(depth_count - 1, anchor_index))
        max_offset = max(1, int(math.ceil(
            self.coarse_plane_local_band / self.depth_step)))
        indices = []
        seen = set()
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
            order = np.argsort(np.arctan2(centers_2d[:, 1], centers_2d[:, 0]))
            centers_2d = centers_2d[order]
            axial_centers = [axial_centers[int(index)] for index in order]
            axial_spreads = [axial_spreads[int(index)] for index in order]
            cluster_sizes = [cluster_sizes[int(index)] for index in order]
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
                    return solved
            return None
        def search_near_plane_then_fallback(radii):
            result = search(radii, local_depth_indices, "coarse_plane_local")
            if result is not None or len(local_depth_indices) == depth_count:
                return result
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
        self._hub_reference = np.asarray(result["fermat_hub"], dtype=np.float64).copy()
        if converged:
            geometry_identity = self._publish_paper_geometry(result)
            self._converged_identity_pub.publish(geometry_identity)
            self._converged_pub.publish(Bool(data=True))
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
'''
_BLADE_REST_ANGLE_ESTIMATOR_SOURCE = r'''import math
import threading
import numpy as np
import rospy
from geometry_msgs.msg import PointStamped, PoseArray, Vector3Stamped
from std_msgs.msg import Bool, Float32, Float32MultiArray, Header, String
from visualization_msgs.msg import Marker, MarkerArray
BLADE_SPACING_TARGET_DEG = 120.0
BLADE_SPACING_TOLERANCE_DEG = 15.0
ARROW_LENGTH_M = 8.0
ZERO_AXIS_LENGTH_M = 3.0
PROCESS_RATE_HZ = 5.0
def unit(vector):
    norm = float(np.linalg.norm(vector))
    return vector / norm if norm > 1.0e-9 else None
class BladeRestAngleEstimator:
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
'''
def _load_expanded_program(filename, source):
    namespace = {
        "__name__": "_expanded_" + filename[:-3],
        "__file__": filename,
        "__package__": None,
    }
    exec(compile(source, filename, "exec"), namespace)
    return namespace
_FERMAT_OPTIMIZER_NAMESPACE = _load_expanded_program(
    "fermat_hub_optimizer.py",
    _FERMAT_HUB_OPTIMIZER_SOURCE,
)
_REST_ANGLE_NAMESPACE = _load_expanded_program(
    "blade_rest_angle_estimator.py",
    _BLADE_REST_ANGLE_ESTIMATOR_SOURCE,
)
FermatHubOptimizer = _FERMAT_OPTIMIZER_NAMESPACE["FermatHubOptimizer"]
BladeRestAngleEstimator = _REST_ANGLE_NAMESPACE["BladeRestAngleEstimator"]
class BladeInspectionPipelineNotImport:
    def __init__(self):
        self.hub_optimizer = FermatHubOptimizer()
        self.rest_angle_estimator = BladeRestAngleEstimator()
        rospy.loginfo(
            "blade_inspection_pipeline_not_import ready: "
            "waiting for climb-stop coarse geometry -> Fermat hub optimizer "
            "-> rest angle estimator"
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
