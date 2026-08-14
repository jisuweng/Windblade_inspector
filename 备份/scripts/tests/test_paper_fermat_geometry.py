#!/usr/bin/env python3
"""Offline synthetic checks for the paper-style occupancy/Fermat path."""

import importlib.util
import math
import os
import threading

import numpy as np
import rospy
from std_msgs.msg import Header


PIPELINE_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "blade_inspection_pipeline_not_import.py")
SPEC = importlib.util.spec_from_file_location("blade_pipeline_for_test", PIPELINE_PATH)
PIPELINE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(PIPELINE)
OPTIMIZER = PIPELINE.FermatHubOptimizer
REST_ESTIMATOR = PIPELINE.BladeRestAngleEstimator
FRONT_DETECTOR = PIPELINE.BladeHubFrontDetector


def voxel_key(point, resolution):
    key = np.floor(
        np.asarray(point, dtype=np.float64) * (1.0 / resolution)).astype(np.int64)
    return int(key[0]), int(key[1]), int(key[2])


def make_optimizer(resolution, rotor_radius):
    optimizer = object.__new__(OPTIMIZER)
    optimizer.resolution = resolution
    optimizer.inv_resolution = 1.0 / resolution
    optimizer.depth_step = resolution
    optimizer.arc_step = 0.70 * resolution
    optimizer.ring_normal_base_tolerance = resolution
    optimizer.ring_normal_uncertainty_rad = math.radians(2.0)
    optimizer.axial_consistency_voxels = 2.0
    optimizer.search_margin = 2.0 * resolution
    optimizer.max_search_depth = 0.0
    optimizer.coarse_plane_local_search = True
    optimizer.coarse_plane_local_band = 6.0 * resolution
    optimizer.ring_candidate_count = 5
    optimizer.ring_quantile_low = 25.0
    optimizer.ring_quantile_high = 75.0
    optimizer.locked_radius_neighbor_count = 2
    optimizer.locked_radius_neighbor_step = resolution
    optimizer.locked_radius_fallback_failures = 3
    optimizer.strict_ring_radius_lock = True
    optimizer.min_ring_radius = 5.0 * resolution
    optimizer.min_scale_points = 6
    optimizer.map_scale_plane_half_depth = 3.0 * resolution
    optimizer.dbscan_eps = [2.5 * resolution, 3.5 * resolution]
    optimizer.dbscan_min_samples = 2
    optimizer.min_cluster_points = 2
    optimizer.min_triangle_area_ratio = 0.02
    optimizer.max_triangle_angle_deg = 119.5
    optimizer.fermat_ray_tolerance_deg = 0.10
    optimizer.validate_front_directions = True
    optimizer.require_front_direction_reference = True
    optimizer.front_direction_tolerance_deg = 25.0

    true_hub = np.asarray((1.3, -2.1, 0.0), dtype=np.float64)
    # 平面参考点故意在平面内偏离真实Hub；它只能提供法向深度，首轮
    # 圆环中心轴来自无人机当前位置，不能把该点偷偷当成粗Hub。
    plane_offset = np.asarray((0.045 * rotor_radius,
                               -0.030 * rotor_radius, 0.0))
    optimizer._rotor_plane_point = true_hub + plane_offset
    optimizer._rotor_normal = np.asarray((0.0, 0.0, 1.0), dtype=np.float64)
    optimizer._locked_rotor_normal = None
    optimizer._hub_reference = None
    optimizer._locked_ring_radius = None
    optimizer._radius_candidates = None
    optimizer._locked_radius_failures = 0

    map_keys = set()
    blade_points = []
    blade_labels = []
    blade_half_width = max(2.5 * resolution, 0.025 * rotor_radius)
    plane_tilt = math.tan(math.radians(1.5))
    for label, angle in enumerate((0.0, 2.0 * math.pi / 3.0,
                                   4.0 * math.pi / 3.0)):
        direction = np.asarray((math.cos(angle), math.sin(angle), 0.0))
        lateral = np.asarray((-math.sin(angle), math.cos(angle), 0.0))
        for radial in np.arange(0.12 * rotor_radius, 0.96 * rotor_radius,
                                0.20 * resolution):
            center = true_hub + radial * direction
            # 故意令真实叶轮面相对估计法向倾斜；三片 BRI 会落在不同法向
            # 体素层，验证窄管查询不会退化成“只查一个 z 层”。
            center[2] += plane_tilt * radial * direction[1]
            blade_points.append(center)
            blade_labels.append(label)
            for width in np.arange(-blade_half_width, blade_half_width + 1.0e-9,
                                   0.35 * resolution):
                map_keys.add(voxel_key(center + width * lateral, resolution))
    optimizer._latest_blade_pts = np.asarray(blade_points, dtype=np.float64)
    optimizer._latest_blade_labels = np.asarray(blade_labels, dtype=np.int8)
    return optimizer, true_hub, frozenset(map_keys)


def angular_error_deg(left, right):
    cosine = np.clip(np.dot(left, right), -1.0, 1.0)
    return math.degrees(math.acos(float(cosine)))


def check_scale(resolution, rotor_radius):
    optimizer, true_hub, occupied = make_optimizer(resolution, rotor_radius)
    # 搜索轴来自无人机当前位置，且故意与平面参考点、真实Hub都不共线。
    # 这样可直接防止实现把 rotor_plane_point 偷偷当作平面内粗Hub。
    search_origin = true_hub + np.asarray(
        (-0.035 * rotor_radius, 0.025 * rotor_radius, 2.0))
    result = optimizer._process_paper_snapshot(occupied, 7, search_origin)
    hub_error = float(np.linalg.norm(result["fermat_hub"] - true_hub))
    if hub_error > 1.75 * resolution:
        raise RuntimeError(
            "Fermat hub error %.3fm exceeds scale-aware tolerance %.3fm" %
            (hub_error, 1.75 * resolution))
    if len(result["bri_centers_3d"]) != 3:
        raise RuntimeError("paper path did not return exactly three BRI centers")
    pair_errors = []
    for index in range(3):
        for other in range(index + 1, 3):
            pair_errors.append(abs(
                angular_error_deg(result["directions"][index],
                                  result["directions"][other]) - 120.0))
    if max(pair_errors) > 1.0:
        raise RuntimeError("Fermat rays are not 120 degrees apart: %s" % pair_errors)
    if result["search_depth"] < 0.5:
        raise RuntimeError("ring search accepted occupancy far in front of the rotor plane")
    return result


def run():
    rospy.rostime.set_rostime_initialized(True)
    # HARD LOCK 与 coarse_ready 必须使用同一质量门槛，低置信度不能永久冻结。
    # 轮毂小圆是粗 Hub 的可选辅助；缺失时仍要锁定可靠的三叶片平面/法向，
    # 由后续 Fermat 求精确 Hub。
    front = object.__new__(FRONT_DETECTOR)
    front.max_normal_angle = 25.0
    front.max_lateral_angle = 25.0
    front.angle_tol = 15.0
    front.axis_tol = 1.0
    front.target_min_confidence = 0.55
    coarse_candidate = {
        "blade_count": 3, "angle_error": 1.0, "axis_error": 0.1,
        "normal_angle": 2.0, "hub_circle_ready": False, "confidence": 0.54}
    if front._fit_quality_ok(coarse_candidate):
        raise RuntimeError("low-confidence coarse geometry could enter HARD LOCK")
    coarse_candidate["confidence"] = 0.55
    if not front._fit_quality_ok(coarse_candidate):
        raise RuntimeError(
            "valid three-blade geometry without a hub circle was rejected by HARD LOCK gate")

    # 粗阶段锁定的是转子平面/法向。即使粗 Hub 因单侧回波每帧移动，
    # 稳定平面仍必须在连续五帧后锁定并交给 Fermat 精修 Hub。
    convergence_front = object.__new__(FRONT_DETECTOR)
    convergence_front.max_normal_angle = 25.0
    convergence_front.max_lateral_angle = 25.0
    convergence_front.angle_tol = 15.0
    convergence_front.axis_tol = 1.0
    convergence_front.target_min_confidence = 0.55
    convergence_front.locked_fit = None
    convergence_front.previous_fit = None
    convergence_front.fit_stable_count = 0
    convergence_front.fit_locked = False
    convergence_front.fit_errors = (float("inf"),) * 3
    stable_plane_candidate = {
        "blade_count": 3, "angle_error": 1.0, "axis_error": 0.1,
        "normal_angle": 2.0, "hub_circle_ready": False, "confidence": 0.80,
        "normal": np.asarray((0.0, 0.0, 1.0)),
        "plane_point": np.asarray((0.0, 0.0, 0.0)),
        "hub": np.asarray((0.0, 0.0, 0.0)),
        "u": np.asarray((1.0, 0.0, 0.0)),
        "v": np.asarray((0.0, 1.0, 0.0)),
    }
    convergence_front._apply_fit_convergence(stable_plane_candidate)
    convergence_result = None
    for frame_index in range(1, 6):
        changing_hub_candidate = dict(stable_plane_candidate)
        changing_hub_candidate["hub"] = np.asarray(
            (0.50 * frame_index, 0.0, 0.0))
        convergence_result = convergence_front._apply_fit_convergence(
            changing_hub_candidate)
    if (convergence_result is None or
            not convergence_result.get("fit_locked", False)):
        raise RuntimeError(
            "stable rotor normal/plane was blocked by coarse-Hub motion")

    # 无粗Hub状态机：粗法向/平面和新鲜里程计齐备后，必须从当前位置
    # 直接进入地图搜索，不发布飞行目标。第一个目标只能由 Fermat 解产生。
    class RecordingPublisher:
        def __init__(self):
            self.messages = []

        def publish(self, message):
            self.messages.append(message)

    state_probe = object.__new__(OPTIMIZER)
    state_probe._target_lock = threading.RLock()
    state_probe._stop_latched = True
    state_probe._coarse_ready = True
    state_probe._phase = OPTIMIZER.WAIT_COARSE
    state_probe._session_started = rospy.Time.now()
    state_probe._phase_started = state_probe._session_started
    state_probe.session_timeout = 600.0
    state_probe.odom_timeout = 5.0
    state_probe.frame_id = "map"
    state_probe._odom_position = np.asarray((4.0, -3.0, 12.0))
    state_probe._odom_frame = "map"
    state_probe._odom_received = rospy.Time.now()
    state_probe._rotor_normal = np.asarray((0.0, 0.0, 1.0))
    state_probe._rotor_plane_point = np.asarray((7.0, 2.0, 0.0))
    state_probe._locked_rotor_normal = None
    state_probe._hub_reference = None
    state_probe._occupancy_snapshot = (frozenset(), rospy.Time(0), "map", 9)
    state_probe._search_origin = None
    state_probe._reach_map_revision = -1
    state_probe._reach_time = rospy.Time(0)
    state_probe._target_seq = 0
    state_probe._active_target = None
    state_probe._active_target_id = None
    state_probe._active_target_identity = None
    state_probe._pending_reached_identity = None
    state_probe._awaiting_final_ack = False
    state_probe._last_target_stamp = rospy.Time(0)
    state_probe._phase_pub = RecordingPublisher()
    state_probe._alignment_complete_pub = RecordingPublisher()
    state_probe._target_ready_pub = RecordingPublisher()
    state_probe._target_identity_pub = RecordingPublisher()
    state_probe._target_pub = RecordingPublisher()
    if hasattr(state_probe, "_initial_hub"):
        raise RuntimeError("no-Hub state probe unexpectedly contains an initial Hub")
    if not state_probe._coarse_inputs_ready():
        raise RuntimeError("coarse normal/plane/odometry were not sufficient without Hub")
    state_probe._paper_timer_cb(None)
    if state_probe._phase != OPTIMIZER.WAIT_MAP:
        raise RuntimeError("no-Hub coarse stage did not enter map search directly")
    if not np.allclose(state_probe._search_origin, state_probe._odom_position):
        raise RuntimeError("first Fermat search origin was not current odometry")
    if state_probe._target_seq != 0 or state_probe._active_target is not None:
        raise RuntimeError("coarse stage published a forbidden pre-Fermat target")

    state_probe.resolution = 0.20
    state_probe.target_distance = 2.0
    state_probe.max_target_step_ratio = 1.0
    state_probe.max_outer_iterations = 4
    state_probe._outer_iteration = 0
    state_probe._previous_result = None
    state_probe._converged_identity_pub = RecordingPublisher()
    state_probe._converged_pub = RecordingPublisher()
    state_probe._publish_paper_geometry = lambda _result: Header()
    first_fermat = {
        "fermat_hub": np.asarray((4.1, -3.0, 10.0)),
        "normal": np.asarray((0.0, 0.0, 1.0)),
        "ring_radius": 10.0,
    }
    state_probe._handle_outer_result(first_fermat)
    if (state_probe._target_seq != 1 or
            state_probe._phase != OPTIMIZER.WAIT_TARGET):
        raise RuntimeError("first precise Fermat result did not create target id=1")
    if not np.allclose(state_probe._hub_reference, first_fermat["fermat_hub"]):
        raise RuntimeError("first Fermat Hub did not become the refinement reference")

    # 两种完全不同的体素和转子尺度使用同一组无量纲参数，防止回归到固定5/8m。
    small = check_scale(0.20, 10.0)
    large = check_scale(0.35, 18.0)

    # 法向在会话内固定，而最新的 Fermat Hub 必须覆盖持续重发的粗 Hub，
    # 供下一轮圆环尺度/深度参考使用。
    reference_probe, _hub, _occupied = make_optimizer(0.20, 10.0)
    reference_probe._locked_rotor_normal = np.asarray((0.0, 0.0, 1.0))
    reference_probe._rotor_normal = np.asarray((1.0, 0.0, 0.0))
    reference_probe._hub_reference = np.asarray((7.0, 8.0, 9.0))
    reference_probe._rotor_plane_point = np.asarray((-3.0, -2.0, -1.0))
    if not np.allclose(reference_probe._search_plane_reference(), (7.0, 8.0, 9.0)):
        raise RuntimeError("new Fermat hub was overwritten by a plane-point replay")
    oriented = reference_probe._oriented_normal(np.asarray((7.0, 8.0, 12.0)))
    if not np.allclose(oriented, (0.0, 0.0, 1.0)):
        raise RuntimeError("outer iteration changed a session-locked rotor normal")

    # 停机位置距粗平面十余米时，不应先穷举全部空层。局部顺序从粗平面
    # 开始，并保留有限带宽；若局部失败，运行代码仍会走完整深度回退。
    depth_probe, _hub, _occupied = make_optimizer(0.20, 10.0)
    near_plane_indices = depth_probe._depth_indices_near_coarse_plane(
        14.0, 14.6, 74)
    if near_plane_indices[0] != 70 or len(near_plane_indices) >= 74:
        raise RuntimeError("coarse-plane depth fast path did not bound empty-layer search")

    # 同一物理叶轮的占用图覆盖范围可以不断变化，但首次成功的在线半径
    # 必须在会话内锁定；快速路径不得再次遍历全部体素做分位数估计。
    stable, _true_hub, stable_map = make_optimizer(0.20, 10.0)
    stable_origin = _true_hub + np.asarray((-0.35, 0.25, 2.0))
    stable_first = stable._process_paper_snapshot(stable_map, 20, stable_origin)
    locked_radius = stable_first["ring_radius"]
    if stable._locked_ring_radius != locked_radius:
        raise RuntimeError("successful BRI radius was not locked")
    if stable._locked_radius_schedule() != [locked_radius]:
        raise RuntimeError(
            "strict radius lock still scheduled neighboring slice radii")
    stable._remember_successful_radius(locked_radius + stable.resolution)
    if abs(stable._locked_ring_radius - locked_radius) > 1.0e-9:
        raise RuntimeError(
            "a later successful slice overwrote the session-locked radius")
    estimate_calls = [0]
    original_estimate = stable._estimate_ring_radii
    def counted_estimate(*args, **kwargs):
        estimate_calls[0] += 1
        return original_estimate(*args, **kwargs)
    stable._estimate_ring_radii = counted_estimate
    # 加入远处体素，模拟新视角带来的地图扩展；它们不能改变本轮半径。
    changing_map = set(stable_map)
    changing_map.update((120 + index, -80, 0) for index in range(80))
    stable_second = stable._process_paper_snapshot(
        frozenset(changing_map), 21, stable_origin)
    if estimate_calls[0] != 0:
        raise RuntimeError("locked-radius fast path recomputed global radius")
    if abs(stable_second["ring_radius"] - locked_radius) > 1.0e-9:
        raise RuntimeError("occupancy-map expansion changed a locked ring radius")

    # 首轮尚未锁定尺度时，同一个候选圆也必须先沿法向扫完所有深度，
    # 不能在相邻深度层之间交替改变半径。
    order_probe = object.__new__(OPTIMIZER)
    order_probe.search_margin = 0.0
    order_probe.max_search_depth = 0.0
    order_probe.depth_step = 0.20
    order_probe.coarse_plane_local_search = False
    order_probe.validate_front_directions = False
    order_probe.require_front_direction_reference = False
    order_probe._rotor_plane_point = np.zeros(3)
    order_probe._locked_ring_radius = None
    order_probe._locked_radius_failures = 0
    order_probe.strict_ring_radius_lock = True
    order_probe._oriented_normal = lambda _origin: np.asarray((0.0, 0.0, 1.0))
    order_probe._search_plane_reference = lambda: np.zeros(3)
    order_probe._front_reference_directions = lambda _normal: None
    order_probe._ring_radii_for_snapshot = \
        lambda _keys, _normal, _origin: ([4.0, 5.0], False)
    sampled = []

    def record_ring(center, radius, _v1, _v2, _normal, _keys):
        sampled.append((float(radius), round(float(center[2]), 3)))
        return [], []

    def solve_second_radius(_hits, center, _v1, _v2, _normal, radius,
                            reference_directions=None):
        del reference_directions
        if abs(float(radius) - 5.0) < 1.0e-9 and center[2] < 0.3:
            return {"directions": [], "fermat_hub": np.zeros(3)}
        return None

    order_probe._sample_occupied_ring = record_ring
    order_probe._cluster_one_layer = solve_second_radius
    ordered_result = order_probe._process_paper_snapshot(
        frozenset({(0, 0, 0)}), 22, np.asarray((0.0, 0.0, 0.4)))
    if ordered_result["ring_radius"] != 5.0:
        raise RuntimeError("radius-order probe did not reach its expected solution")
    expected_prefix = [(4.0, 0.4), (4.0, 0.2), (4.0, 0.0),
                       (5.0, 0.4), (5.0, 0.2)]
    if sampled[:5] != expected_prefix:
        raise RuntimeError(
            "slice radius changed between depth layers: %s" % (sampled,))

    # DBSCAN 标签在不同外层迭代中可任意排列，方向匹配必须仍为零误差。
    permuted = dict(large)
    permutation = (2, 0, 1)
    permuted["directions"] = [large["directions"][index] for index in permutation]
    permuted["bri_centers_3d"] = [large["bri_centers_3d"][index]
                                   for index in permutation]
    permuted["cluster_sizes"] = [large["cluster_sizes"][index]
                                  for index in permutation]
    _, errors = OPTIMIZER._match_result_directions(permuted, large)
    if max(errors) > 1.0e-5:
        raise RuntimeError("cross-iteration 3! blade matching failed")

    # 方向完全相同但Hub整体平移时不得误判为外层收敛。
    convergence = object.__new__(OPTIMIZER)
    convergence.resolution = 0.20
    convergence.hub_convergence_voxels = 2.0
    convergence.hub_convergence_ring_ratio = 0.03
    convergence.convergence_angle_deg = 1.0
    convergence.normal_convergence_deg = 0.25
    previous_geometry = {
        "fermat_hub": np.zeros(3), "ring_radius": 10.0,
        "normal": np.asarray((0.0, 0.0, 1.0))}
    translated_geometry = {
        "fermat_hub": np.asarray((1.0, 0.0, 0.0)), "ring_radius": 10.0,
        "normal": np.asarray((0.0, 0.0, 1.0))}
    converged, _hub_delta, _hub_limit, _normal_delta = \
        convergence._geometry_convergence_metrics(
            translated_geometry, previous_geometry, (0.0, 0.0, 0.0))
    if converged:
        raise RuntimeError("direction-only convergence accepted a translated hub")

    rotation = math.radians(45.0)
    rotation_matrix = np.asarray(((math.cos(rotation), -math.sin(rotation), 0.0),
                                  (math.sin(rotation), math.cos(rotation), 0.0),
                                  (0.0, 0.0, 1.0)))
    unrelated = [rotation_matrix @ direction for direction in large["directions"]]
    validation_errors = OPTIMIZER._match_direction_sets(
        unrelated, large["directions"])
    if max(validation_errors) <= large.get("front_direction_tolerance_deg", 25.0):
        raise RuntimeError("unrelated three-cluster direction set was not rejected")

    # 负坐标必须使用 floor，与 C++ OccupancyGrid3D 的 worldToKey 一致。
    if voxel_key((-0.01, -0.21, 0.19), 0.20) != (-1, -2, 0):
        raise RuntimeError("negative-coordinate voxel quantization regressed")

    # 接近120度边界时，旧版固定100次Weiszfeld会留下约0.43度误差。
    # 闭式严格费马点仍应让三条射线在数值精度内保持120度。
    boundary = np.asarray((
        (0.0, 0.0), (1.0, 0.0),
        (math.cos(math.radians(119.49)),
         math.sin(math.radians(119.49)))))
    boundary_fermat = OPTIMIZER._strict_fermat_2d(boundary)
    boundary_rays = [
        (point - boundary_fermat) / np.linalg.norm(point - boundary_fermat)
        for point in boundary]
    boundary_errors = [
        abs(angular_error_deg(boundary_rays[first], boundary_rays[second]) - 120.0)
        for first in range(3) for second in range(first + 1, 3)]
    if max(boundary_errors) > 1.0e-6:
        raise RuntimeError("near-120 strict Fermat point is inaccurate: %s" %
                           boundary_errors)

    # 三个二维簇若实际落在相隔很远的法向层，不能被强制投到中值平面。
    layered, _true_hub, _unused = make_optimizer(0.20, 10.0)
    layered_hits = []
    for angle, z_value in zip((0.0, 2.0 * math.pi / 3.0,
                               4.0 * math.pi / 3.0), (-1.0, 0.0, 1.0)):
        direction = np.asarray((math.cos(angle), math.sin(angle), 0.0))
        tangent = np.asarray((-math.sin(angle), math.cos(angle), 0.0))
        for offset in (-0.10, 0.0, 0.10):
            layered_hits.append(5.0 * direction + offset * tangent +
                                np.asarray((0.0, 0.0, z_value)))
    layered_result = layered._cluster_one_layer(
        np.asarray(layered_hits), np.zeros(3),
        np.asarray((1.0, 0.0, 0.0)), np.asarray((0.0, 1.0, 0.0)),
        np.asarray((0.0, 0.0, 1.0)), 5.0)
    if layered_result is not None:
        raise RuntimeError("axially inconsistent BRI clusters were accepted")

    unsafe, _true_hub, unsafe_map = make_optimizer(0.20, 10.0)
    unsafe._latest_blade_pts = None
    unsafe._latest_blade_labels = None
    try:
        unsafe._process_paper_snapshot(
            unsafe_map, 8,
            unsafe._rotor_plane_point + np.asarray((0.0, 0.0, 2.0)))
    except RuntimeError as exc:
        if "unsafe map-only" not in str(exc):
            raise
    else:
        raise RuntimeError("missing front-stage identity silently enabled map-only fallback")

    # 论文停机角的0度轴来自塔筒方向在转子平面内的投影。
    rest = object.__new__(REST_ESTIMATOR)
    rest.hub = np.asarray((0.0, 0.0, 10.0))
    rest.normal = np.asarray((0.0, -1.0, 0.0))
    rest.frame_id = "map"
    rest.tower_reference = np.asarray((0.0, 2.0, 0.0))
    rest.tower_reference_frame = "map"
    rest.tower_reference_point_identity = (654321, "map")
    rest.tower_reference_identity = (77, 654321, "map")
    rest.tower_reference_ready = True
    rest.require_tower_reference_ready = True
    rest.converged_iteration = 3
    rest.converged_identity = (3, 123456, "map")
    rest.hub_identity = (123456, "map")
    rest.direction_identity = (123456, "map")
    rest.normal_identity = (123456, "map")
    rest.allow_gravity_fallback = False
    axis0 = np.asarray((0.0, 0.0, -1.0))
    axis90 = np.asarray((1.0, 0.0, 0.0))
    rest.directions = [
        math.cos(math.radians(angle)) * axis0 +
        math.sin(math.radians(angle)) * axis90
        for angle in (0.0, 120.0, 240.0)]
    calculated, error = rest._calculate()
    if calculated is None or error is not None:
        raise RuntimeError("tower-projected rest-angle calculation failed: %s" % error)
    angles, _directions, calculated_axis0, source = calculated
    if source != "tower_projection" or np.linalg.norm(calculated_axis0 - axis0) > 1.0e-9:
        raise RuntimeError("rest-angle zero axis did not use the tower projection")
    if max(abs(actual - expected) for actual, expected in zip(
            angles, (0.0, 120.0, 240.0))) > 1.0e-6:
        raise RuntimeError("tower-referenced blade rest angles are incorrect")

    rest.tower_reference = None
    if rest._calculate()[0] is not None:
        raise RuntimeError("missing tower reference did not fail closed")
    rest.allow_gravity_fallback = True
    degraded, degraded_error = rest._calculate()
    if (degraded is None or degraded_error is not None or
            degraded[3] != "gravity_fallback_degraded"):
        raise RuntimeError("explicit gravity fallback did not report degraded mode")
    rest.allow_gravity_fallback = False
    rest.tower_reference = np.asarray((0.0, 2.0, 0.0))
    rest.tower_reference_frame = "odom"
    rest.tower_reference_point_identity = (654322, "odom")
    rest.tower_reference_identity = (77, 654322, "odom")
    if rest._calculate()[0] is not None:
        raise RuntimeError("tower-reference frame mismatch did not fail closed")
    rest.tower_reference_frame = "map"
    rest.tower_reference_point_identity = (654323, "map")
    rest.tower_reference_identity = (77, 654324, "map")
    if rest._calculate()[0] is not None:
        raise RuntimeError("mixed-generation tower reference was accepted")
    rest.tower_reference_identity = (77, 654323, "map")
    rest.direction_identity = (123457, "map")
    if rest._calculate()[0] is not None:
        raise RuntimeError("mixed-iteration Fermat geometry was accepted")

    print(
        "paper Fermat geometry test passed: small_r=%.2fm large_r=%.2fm" %
        (small["ring_radius"], large["ring_radius"]))


if __name__ == "__main__":
    run()
