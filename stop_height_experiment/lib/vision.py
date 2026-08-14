"""Causal RGB/Y-shape and pseudo-depth processing for the stop benchmark.

This module deliberately has no access to Gazebo model state, turbine TFs, or
the evaluator's Hub truth.  A Hub candidate is inferred from an RGB circle,
three-fold radial image support, and a plane fitted to aligned pseudo-depth.
"""

from dataclasses import dataclass
import math
import time
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .models import CameraModel, Observation, OdomSeries, VisionObservation


@dataclass(frozen=True)
class YDepthConfig:
    sync_limit_s: float = 0.08
    camera_xyz_body: Tuple[float, float, float] = (0.11, 0.0, 0.0)
    hsv_saturation_max: int = 115
    hsv_value_min: int = 60
    close_kernel_px: int = 7
    min_component_px: int = 250
    hough_dp: float = 1.2
    hough_min_distance_px: float = 70.0
    hough_edge_threshold: float = 80.0
    hough_center_threshold: float = 28.0
    hough_min_radius_px: int = 18
    hough_max_radius_px: int = 90
    angular_bin_deg: float = 2.0
    angular_smooth_half_bins: int = 4
    minimum_arm_reach_fraction: float = 0.07
    full_arm_reach_fraction: float = 0.18
    arm_corridor_deg: float = 18.0
    candidate_confidence: float = 0.45
    minimum_depth_support: int = 30
    maximum_plane_points: int = 5000
    maximum_plane_mad_m: float = 1.25
    minimum_plane_view_alignment: float = 0.35


DEFAULT_Y_DEPTH_CONFIG = YDepthConfig()


@dataclass
class YDepthDetection:
    center: Tuple[float, float]
    radius_px: float
    phase_deg: float
    arm_reaches_px: Tuple[float, float, float]
    valid_arm_count: int
    confidence: float
    component_mask: np.ndarray
    depth_support_count: int


def _rotation_from_quaternion(quaternion_xyzw: Sequence[float]) -> np.ndarray:
    x, y, z, w = np.asarray(quaternion_xyzw, dtype=np.float64)
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if norm <= 1.0e-12:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return np.asarray((
        (1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
        (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
        (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)),
    ), dtype=np.float64)


def _angular_delta_deg(values: np.ndarray, targets: np.ndarray) -> np.ndarray:
    return np.abs((values[..., None] - targets + 180.0) % 360.0 - 180.0)


class YDepthDetector:
    """Detect a three-arm rotor and estimate its Hub in the map frame."""

    def __init__(self, config: YDepthConfig = DEFAULT_Y_DEPTH_CONFIG):
        self.config = config

    def _foreground_mask(self, image_bgr: np.ndarray, depth: np.ndarray) -> np.ndarray:
        hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
        rgb_foreground = ((hsv[:, :, 1] < self.config.hsv_saturation_max) &
                          (hsv[:, :, 2] > self.config.hsv_value_min))
        valid_depth = np.isfinite(depth) & (depth > 0.0)
        mask = (rgb_foreground & valid_depth).astype(np.uint8) * 255
        size = max(3, int(self.config.close_kernel_px) | 1)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
        mask = cv2.morphologyEx(
            mask, cv2.MORPH_OPEN,
            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)), iterations=1)
        return mask

    def _circles(self, image_bgr: np.ndarray) -> np.ndarray:
        gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (9, 9), 2.0)
        circles = cv2.HoughCircles(
            gray, cv2.HOUGH_GRADIENT, dp=self.config.hough_dp,
            minDist=self.config.hough_min_distance_px,
            param1=self.config.hough_edge_threshold,
            param2=self.config.hough_center_threshold,
            minRadius=self.config.hough_min_radius_px,
            maxRadius=self.config.hough_max_radius_px)
        if circles is None:
            return np.empty((0, 3), dtype=np.float64)
        return np.asarray(circles[0], dtype=np.float64)

    def _three_fold_support(
            self, component: np.ndarray, center: Tuple[float, float], radius: float,
            diagonal: float):
        yy, xx = np.nonzero(component)
        if len(xx) < self.config.min_component_px:
            return None
        dx = xx.astype(np.float64) - center[0]
        dy = yy.astype(np.float64) - center[1]
        radial = np.hypot(dx, dy)
        outside = radial > max(20.0, 1.05 * radius)
        if np.count_nonzero(outside) < 30:
            return None
        radial = radial[outside]
        angles = np.degrees(np.arctan2(dy[outside], dx[outside])) % 360.0

        bin_deg = self.config.angular_bin_deg
        bin_count = int(round(360.0 / bin_deg))
        ids = np.floor(angles / bin_deg).astype(np.int32) % bin_count
        reach = np.zeros(bin_count, dtype=np.float64)
        for index in np.unique(ids):
            values = radial[ids == index]
            if len(values) >= 3:
                reach[index] = float(np.percentile(values, 90))

        half = self.config.angular_smooth_half_bins
        smooth = np.empty_like(reach)
        for index in range(bin_count):
            neighbors = [(index + offset) % bin_count
                         for offset in range(-half, half + 1)]
            smooth[index] = float(np.percentile(reach[neighbors], 75))

        phase_bins = int(round(120.0 / bin_deg))
        arm_step = phase_bins
        best = None
        for phase_index in range(phase_bins):
            indices = [phase_index, phase_index + arm_step,
                       phase_index + 2 * arm_step]
            values = smooth[np.asarray(indices) % bin_count]
            minimum = float(np.min(values))
            maximum = float(np.max(values))
            balance = minimum / maximum if maximum > 1.0e-9 else 0.0
            reach_quality = float(np.clip(
                minimum / max(1.0, self.config.full_arm_reach_fraction * diagonal),
                0.0, 1.0))
            confidence = 0.70 * reach_quality + 0.30 * balance
            candidate = (confidence, phase_index * bin_deg, values)
            if best is None or candidate[0] > best[0]:
                best = candidate
        return best

    def detect(self, image_bgr: np.ndarray, depth: np.ndarray) -> Optional[YDepthDetection]:
        if image_bgr.ndim != 3 or image_bgr.shape[:2] != depth.shape:
            return None
        mask = self._foreground_mask(image_bgr, depth)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
        if count <= 1:
            return None
        circles = self._circles(image_bgr)
        if not len(circles):
            return None
        height, width = depth.shape
        diagonal = math.hypot(width, height)
        best = None
        for x, y, radius in circles:
            ix, iy = int(round(x)), int(round(y))
            if not (0 <= ix < width and 0 <= iy < height):
                continue
            label = int(labels[iy, ix])
            if label <= 0 or stats[label, cv2.CC_STAT_AREA] < self.config.min_component_px:
                continue
            component = labels == label
            support = self._three_fold_support(component, (x, y), radius, diagonal)
            if support is None:
                continue
            confidence, phase_deg, reaches = support
            minimum_reach = self.config.minimum_arm_reach_fraction * diagonal
            valid_arms = int(np.count_nonzero(reaches >= minimum_reach))
            depth_count = int(np.count_nonzero(component & np.isfinite(depth) & (depth > 0.0)))
            item = YDepthDetection(
                center=(float(x), float(y)), radius_px=float(radius),
                phase_deg=float(phase_deg),
                arm_reaches_px=tuple(float(value) for value in reaches),
                valid_arm_count=valid_arms, confidence=float(confidence),
                component_mask=component, depth_support_count=depth_count)
            if best is None or item.confidence > best.confidence:
                best = item
        return best

    def _selected_depth_points(
            self, detection: YDepthDetection, depth: np.ndarray,
            camera: CameraModel) -> Tuple[np.ndarray, np.ndarray]:
        yy, xx = np.nonzero(detection.component_mask & np.isfinite(depth) & (depth > 0.0))
        if not len(xx):
            return np.empty((0, 3)), np.empty((0, 2), dtype=np.int32)
        dx = xx.astype(np.float64) - detection.center[0]
        dy = yy.astype(np.float64) - detection.center[1]
        radial = np.hypot(dx, dy)
        angles = np.degrees(np.arctan2(dy, dx)) % 360.0
        targets = (detection.phase_deg + np.arange(3) * 120.0) % 360.0
        arm_delta = np.min(_angular_delta_deg(angles, targets), axis=1)
        selected = ((radial <= 1.15 * detection.radius_px) |
                    (arm_delta <= self.config.arm_corridor_deg))
        xx, yy = xx[selected], yy[selected]
        if not len(xx):
            return np.empty((0, 3)), np.empty((0, 2), dtype=np.int32)
        if len(xx) > self.config.maximum_plane_points:
            # Evenly spaced deterministic sampling keeps RGBYDepth seed invariant.
            indices = np.linspace(0, len(xx)-1, self.config.maximum_plane_points,
                                  dtype=np.int64)
            xx, yy = xx[indices], yy[indices]
        values = depth[yy, xx].astype(np.float64)
        optical_x = (xx.astype(np.float64) - camera.cx) / camera.fx * values
        optical_y = (yy.astype(np.float64) - camera.cy) / camera.fy * values
        optical = np.column_stack((optical_x, optical_y, values))
        return optical, np.column_stack((xx, yy))

    def estimate_hub(
            self, detection: YDepthDetection, depth: np.ndarray,
            camera: CameraModel, odom_position: Sequence[float],
            odom_quaternion_xyzw: Sequence[float]):
        optical, _ = self._selected_depth_points(detection, depth, camera)
        if len(optical) < self.config.minimum_depth_support:
            return None
        rotation = _rotation_from_quaternion(odom_quaternion_xyzw)
        position = np.asarray(odom_position, dtype=np.float64)
        camera_offset = np.asarray(self.config.camera_xyz_body, dtype=np.float64)
        camera_origin = position + rotation.dot(camera_offset)

        # ROS optical (+X right,+Y down,+Z forward) -> body (+X forward,+Y left,+Z up).
        body = np.column_stack((optical[:, 2], -optical[:, 0], -optical[:, 1]))
        points_map = position + (body + camera_offset).dot(rotation.T)

        kept = points_map
        for _ in range(3):
            if len(kept) < self.config.minimum_depth_support:
                return None
            center = np.median(kept, axis=0)
            _, _, vectors = np.linalg.svd(kept - center, full_matrices=False)
            normal = vectors[-1]
            distance = np.abs((kept - center).dot(normal))
            cutoff = max(0.08, float(np.percentile(distance, 75)))
            next_kept = kept[distance <= cutoff]
            if len(next_kept) == len(kept):
                break
            kept = next_kept
        center = np.median(kept, axis=0)
        _, _, vectors = np.linalg.svd(kept - center, full_matrices=False)
        normal = vectors[-1]
        normal /= max(np.linalg.norm(normal), 1.0e-12)

        pixel_x = (detection.center[0] - camera.cx) / camera.fx
        pixel_y = (detection.center[1] - camera.cy) / camera.fy
        ray_body = np.asarray((1.0, -pixel_x, -pixel_y), dtype=np.float64)
        ray_map = rotation.dot(ray_body)
        ray_map /= max(np.linalg.norm(ray_map), 1.0e-12)
        view_alignment = abs(float(np.dot(normal, ray_map)))
        if view_alignment < self.config.minimum_plane_view_alignment:
            # A near-degenerate PCA plane is replaced by the observed viewing
            # plane; its depth is still inferred only from pseudo-depth points.
            normal = -ray_map
            projections = (kept - camera_origin).dot(ray_map)
            center = camera_origin + float(np.median(projections)) * ray_map
            view_alignment = 1.0
        if float(np.dot(normal, camera_origin - center)) < 0.0:
            normal = -normal
        denominator = float(np.dot(ray_map, normal))
        if abs(denominator) < 1.0e-6:
            return None
        distance_along_ray = float(np.dot(center - camera_origin, normal) / denominator)
        if not (0.05 <= distance_along_ray <= 100.0):
            return None
        hub = camera_origin + distance_along_ray * ray_map
        residual = np.abs((kept - center).dot(normal))
        plane_mad = float(np.median(residual)) if len(residual) else math.inf
        return hub, normal, plane_mad, len(kept), view_alignment

    def process(
            self, stamp_s: float, image_bgr: np.ndarray, depth: np.ndarray,
            camera: CameraModel, odom_position: Sequence[float],
            odom_quaternion_xyzw: Sequence[float]) -> VisionObservation:
        started = time.perf_counter()
        detection = self.detect(image_bgr, depth)
        if detection is None:
            return VisionObservation(
                stamp_s=stamp_s, candidate=False, confidence=0.0,
                processing_ms=(time.perf_counter()-started)*1000.0,
                reason="no RGB Hub circle with three-fold depth support")
        estimate = self.estimate_hub(
            detection, depth, camera, odom_position, odom_quaternion_xyzw)
        if estimate is None:
            return VisionObservation(
                stamp_s=stamp_s, candidate=False,
                confidence=detection.confidence,
                hub_pixel=detection.center,
                valid_arm_count=detection.valid_arm_count,
                depth_support_count=detection.depth_support_count,
                processing_ms=(time.perf_counter()-started)*1000.0,
                reason="Y shape found but rotor-plane depth fit failed")
        hub, normal, plane_mad, support_count, alignment = estimate
        plane_quality = float(np.clip(
            1.0 - plane_mad / self.config.maximum_plane_mad_m, 0.0, 1.0))
        confidence = float(np.clip(
            0.75*detection.confidence + 0.20*plane_quality + 0.05*alignment,
            0.0, 1.0))
        candidate = bool(
            detection.valid_arm_count == 3 and
            support_count >= self.config.minimum_depth_support and
            confidence >= self.config.candidate_confidence and
            np.all(np.isfinite(hub)))
        return VisionObservation(
            stamp_s=stamp_s, candidate=candidate, confidence=confidence,
            hub_pixel=detection.center,
            hub=tuple(float(value) for value in hub),
            normal=tuple(float(value) for value in normal),
            valid_arm_count=detection.valid_arm_count,
            depth_support_count=int(support_count),
            processing_ms=(time.perf_counter()-started)*1000.0,
            reason=("RGB circle + three-fold Y + pseudo-depth plane" if candidate else
                    "RGB/depth geometry below candidate threshold"))


def _decode_rgb(message) -> Optional[np.ndarray]:
    if message.encoding not in ("rgb8", "bgr8"):
        return None
    values = np.frombuffer(message.data, dtype=np.uint8)
    required = int(message.step) * int(message.height)
    if values.size < required:
        return None
    rows = values[:required].reshape(message.height, message.step)
    image = rows[:, :message.width*3].reshape(message.height, message.width, 3)
    if message.encoding == "rgb8":
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    return image.copy()


def _decode_depth(message) -> Optional[np.ndarray]:
    if message.encoding != "32FC1":
        return None
    dtype = np.dtype(">f4" if message.is_bigendian else "<f4")
    values = np.frombuffer(message.data, dtype=dtype)
    row_values = int(message.step // dtype.itemsize)
    required = row_values * int(message.height)
    if values.size < required:
        return None
    return values[:required].reshape(message.height, row_values)[:, :message.width].copy()


def _message_stamp(message) -> Optional[float]:
    """Return a strict sensor timestamp; never substitute rosbag receipt time."""

    if not hasattr(message, "header") or message.header.stamp.is_zero():
        return None
    stamp = float(message.header.stamp.to_sec())
    return stamp if np.isfinite(stamp) else None


def precompute_vision_observations(
        bag_path: str, camera: CameraModel, odom: OdomSeries,
        config: YDepthConfig = DEFAULT_Y_DEPTH_CONFIG,
        start_s: Optional[float] = None) -> List[VisionObservation]:
    """Stream RGB/depth pairs once and return causal detector observations."""
    import rosbag

    detector = YDepthDetector(config)
    images: List[Tuple[float, np.ndarray]] = []
    depths: List[Tuple[float, np.ndarray]] = []
    observations: List[VisionObservation] = []
    latest_stamp = -math.inf

    def process_ready(force=False):
        nonlocal images, depths
        retained_depths = []
        for depth_stamp, depth in depths:
            if not force and latest_stamp < depth_stamp + config.sync_limit_s:
                retained_depths.append((depth_stamp, depth))
                continue
            if not images:
                continue
            image_stamp, image = min(images, key=lambda item: abs(item[0]-depth_stamp))
            difference = abs(image_stamp-depth_stamp)
            if difference > config.sync_limit_s:
                continue
            stamp = max(image_stamp, depth_stamp)
            if start_s is not None and stamp < start_s:
                continue
            position = odom.position_at(stamp)
            quaternion = odom.quaternion_at(stamp)
            if position is None or quaternion is None:
                observations.append(VisionObservation(
                    stamp_s=stamp, candidate=False, confidence=0.0,
                    reason="odometry unavailable for RGB/depth pair"))
                continue
            observations.append(detector.process(
                stamp, image, depth, camera, position, quaternion))
        depths = retained_depths
        oldest_needed = latest_stamp - 2.0*config.sync_limit_s
        images = [item for item in images if force or item[0] >= oldest_needed]

    with rosbag.Bag(str(bag_path), "r") as bag:
        for topic, message, _receipt in bag.read_messages(topics=[
                "/iris_0/camera/image_raw",
                "/iris_0/camera/depth/accumulated"]):
            stamp = _message_stamp(message)
            if stamp is None:
                continue
            latest_stamp = max(latest_stamp, stamp)
            if topic.endswith("image_raw"):
                image = _decode_rgb(message)
                if image is not None:
                    images.append((stamp, image))
            else:
                depth = _decode_depth(message)
                if depth is not None:
                    depths.append((stamp, depth))
            process_ready(False)
    latest_stamp = math.inf
    process_ready(True)
    observations.sort(key=lambda item: item.stamp_s)
    return observations


class RGBYDepthMethod:
    """Replay the current causal RGB/depth observation through the common gate."""

    name = "RGBYDepth"

    def __init__(self, seed: int):
        self.seed = int(seed)

    def observe(self, update) -> Observation:
        vision = getattr(update, "vision", None)
        if vision is None:
            return Observation(
                stamp_s=float(update.stamp_s), candidate=False, confidence=0.0,
                reason="no synchronized RGB/depth observation", seed=self.seed)
        return Observation(
            stamp_s=float(update.stamp_s), candidate=bool(vision.candidate),
            confidence=float(vision.confidence), hub=tuple(vision.hub),
            normal=tuple(vision.normal), reason=str(vision.reason),
            runtime_ms=float(vision.processing_ms), seed=self.seed)


def _project_map_point(
        point_map: Sequence[float], camera: CameraModel,
        odom_position: Sequence[float], odom_quaternion_xyzw: Sequence[float],
        camera_xyz_body: Sequence[float]) -> Optional[np.ndarray]:
    rotation = _rotation_from_quaternion(odom_quaternion_xyzw)
    position = np.asarray(odom_position, dtype=np.float64)
    origin = position + rotation.dot(np.asarray(camera_xyz_body, dtype=np.float64))
    body = rotation.T.dot(np.asarray(point_map, dtype=np.float64) - origin)
    optical = np.asarray((-body[1], -body[2], body[0]), dtype=np.float64)
    if not np.all(np.isfinite(optical)) or optical[2] <= 0.05:
        return None
    return np.asarray((
        camera.fx * optical[0] / optical[2] + camera.cx,
        camera.fy * optical[1] / optical[2] + camera.cy,
    ), dtype=np.float64)


class LateFusionMethod:
    """Fuse FrontGeometry and RGBYDepth without access to evaluator truth."""

    name = "LateFusion"

    def __init__(self, view, config, seed: int):
        from .point_methods import build_point_method

        self.view = view
        self.config = config
        self.seed = int(seed)
        # A new FrontGeometry instance is created for every LateFusion trial.
        self.front = build_point_method("FrontGeometry", view, config, self.seed)

    @staticmethod
    def _fused_normal(first: np.ndarray, second: np.ndarray,
                      first_weight: float, second_weight: float) -> np.ndarray:
        finite_first = first.shape == (3,) and np.all(np.isfinite(first))
        finite_second = second.shape == (3,) and np.all(np.isfinite(second))
        if finite_first and finite_second:
            if float(np.dot(first, second)) < 0.0:
                second = -second
            value = first_weight*first + second_weight*second
        elif finite_first:
            value = first
        elif finite_second:
            value = second
        else:
            return np.full(3, np.nan)
        norm = float(np.linalg.norm(value))
        return value / norm if norm > 1.0e-12 else np.full(3, np.nan)

    def observe(self, stamp_s: float) -> Observation:
        started = time.perf_counter()
        front = self.front.observe(float(stamp_s))
        vision = self.view.vision_at(float(stamp_s), self.config.fusion_sync_s)
        runtime = float(front.runtime_ms)
        if vision is not None:
            runtime += float(vision.processing_ms)
        if vision is None:
            return Observation(
                stamp_s=float(stamp_s), candidate=False,
                confidence=0.0, hub=tuple(front.hub), normal=tuple(front.normal),
                reason="LateFusion: no recent RGBYDepth observation",
                runtime_ms=runtime+(time.perf_counter()-started)*1000.0,
                seed=self.seed)

        front_hub = np.asarray(front.hub, dtype=np.float64)
        vision_hub = np.asarray(vision.hub, dtype=np.float64)
        finite = (front_hub.shape == (3,) and vision_hub.shape == (3,) and
                  np.all(np.isfinite(front_hub)) and np.all(np.isfinite(vision_hub)))
        position = self.view.position_at(float(stamp_s))
        quaternion = self.view.quaternion_at(float(stamp_s))
        projected = None
        if finite and self.view.camera is not None and position is not None and quaternion is not None:
            projected = _project_map_point(
                front_hub, self.view.camera, position, quaternion,
                self.config.camera_xyz_body)
        vision_pixel = np.asarray(vision.hub_pixel, dtype=np.float64)
        pixel_error = (float(np.linalg.norm(projected-vision_pixel))
                       if projected is not None and vision_pixel.shape == (2,) and
                       np.all(np.isfinite(vision_pixel)) else math.inf)
        height_error = (abs(float(front_hub[2]-vision_hub[2])) if finite else math.inf)
        time_error = abs(float(stamp_s)-float(vision.stamp_s))
        consistent = bool(
            front.candidate and vision.candidate and finite and
            time_error <= self.config.fusion_sync_s and
            pixel_error <= self.config.fusion_pixel_limit and
            height_error <= self.config.fusion_height_limit_m)

        first_weight = max(1.0e-6, float(front.confidence))
        second_weight = max(1.0e-6, float(vision.confidence))
        fused_hub = ((first_weight*front_hub + second_weight*vision_hub) /
                     (first_weight+second_weight)) if finite else np.full(3, np.nan)
        normal = self._fused_normal(
            np.asarray(front.normal, dtype=np.float64),
            np.asarray(vision.normal, dtype=np.float64),
            first_weight, second_weight)
        confidence = (math.sqrt(max(0.0, float(front.confidence)) *
                                max(0.0, float(vision.confidence))) if consistent else 0.0)
        reason = ("LateFusion consistent: dt=%.3fs pixel=%.1fpx dz=%.2fm" %
                  (time_error, pixel_error, height_error) if consistent else
                  "LateFusion rejected: front=%d rgb=%d dt=%.3fs pixel=%s dz=%s" % (
                      int(bool(front.candidate)), int(bool(vision.candidate)), time_error,
                      "%.1f" % pixel_error if np.isfinite(pixel_error) else "inf",
                      "%.2f" % height_error if np.isfinite(height_error) else "inf"))
        return Observation(
            stamp_s=float(stamp_s), candidate=consistent,
            confidence=float(confidence),
            hub=tuple(float(value) for value in fused_hub),
            normal=tuple(float(value) for value in normal), reason=reason,
            runtime_ms=runtime+(time.perf_counter()-started)*1000.0,
            seed=self.seed)


def build_vision_method(name: str, view, config, seed: int):
    """Factory discovered by :mod:`runner` for vision-derived methods."""

    if name == "LateFusion":
        return LateFusionMethod(view, config, seed)
    raise KeyError(name)


__all__ = [
    "YDepthConfig", "DEFAULT_Y_DEPTH_CONFIG", "YDepthDetection",
    "YDepthDetector", "precompute_vision_observations", "RGBYDepthMethod",
    "LateFusionMethod", "build_vision_method",
]
