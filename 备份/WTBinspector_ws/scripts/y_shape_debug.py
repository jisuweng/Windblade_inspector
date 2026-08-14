#!/usr/bin/env python3
"""Real-time RGB/pseudo-depth wind-turbine Y-shape visual debugger."""

import math
import time
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import cv2
import message_filters
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image


@dataclass(frozen=True)
class DetectorConfig:
    canny_sigma: float = 0.33
    dense_depth_ratio: float = 0.08
    min_line_fraction: float = 0.05
    max_line_gap_fraction: float = 0.015
    max_raw_lines: int = 120
    max_filtered_lines: int = 60
    duplicate_angle_deg: float = 6.0
    duplicate_midpoint_fraction: float = 0.04
    duplicate_offset_fraction: float = 0.015
    parallel_angle_deg: float = 10.0
    center_margin_fraction: float = 0.20
    center_merge_fraction: float = 0.025
    max_candidates: int = 60
    center_exclusion_fraction: float = 0.035
    radial_angle_deg: float = 20.0
    arm_tolerance_deg: float = 30.0
    phase_step_deg: float = 2.0
    tile_width: int = 480


@dataclass
class LineFeature:
    p1: Tuple[int, int]
    p2: Tuple[int, int]
    midpoint: Tuple[float, float]
    length: float
    angle: float
    depth_support_ratio: float
    median_depth: float
    depth_mad: float


@dataclass
class YModel:
    center: Tuple[float, float]
    phase: float
    radial_indices: List[int]
    assignments: List[List[int]]
    arm_lengths: Tuple[float, float, float]
    valid_arm_count: int
    mean_angle_error: float
    score: float


@dataclass
class DetectionResult:
    canny: np.ndarray
    depth_mask: np.ndarray
    supported_edges: np.ndarray
    raw_segments: List[Tuple[int, int, int, int]]
    lines: List[LineFeature]
    centers: List[Tuple[float, float]]
    model: Optional[YModel]
    depth_ratio: float
    processing_ms: float


def angle_distance_pi(a: float, b: float) -> float:
    """Smallest difference for unoriented lines (period pi)."""
    delta = (a - b + math.pi / 2.0) % math.pi - math.pi / 2.0
    return abs(delta)


def angle_distance_2pi(a: float, b: float) -> float:
    """Smallest difference for directed rays (period 2*pi)."""
    delta = (a - b + math.pi) % (2.0 * math.pi) - math.pi
    return abs(delta)


class YShapeDetector:
    def __init__(self, config: DetectorConfig = DetectorConfig()):
        self.config = config

    def extract_edges(self, image_bgr: np.ndarray) -> np.ndarray:
        gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        median = float(np.median(blurred))
        lower = max(5, int((1.0 - self.config.canny_sigma) * median))
        upper = max(lower + 1, int(min(255.0, (1.0 + self.config.canny_sigma) * median)))
        return cv2.Canny(blurred, lower, upper)

    def build_depth_mask(self, pseudo_depth: np.ndarray) -> Tuple[np.ndarray, float]:
        valid = np.isfinite(pseudo_depth) & (pseudo_depth > 0.0)
        ratio = float(np.count_nonzero(valid)) / float(max(1, valid.size))
        mask = valid.astype(np.uint8) * 255
        kernel_size = 3 if ratio >= self.config.dense_depth_ratio else 5
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
        return cv2.dilate(mask, kernel, iterations=1), ratio

    @staticmethod
    def _sample_depth(segment: Sequence[int], depth: np.ndarray):
        x1, y1, x2, y2 = segment
        length = math.hypot(x2 - x1, y2 - y1)
        sample_count = int(np.clip(int(length / 8.0), 8, 32))
        xs = np.rint(np.linspace(x1, x2, sample_count)).astype(np.int32)
        ys = np.rint(np.linspace(y1, y2, sample_count)).astype(np.int32)
        inside = (xs >= 0) & (xs < depth.shape[1]) & (ys >= 0) & (ys < depth.shape[0])
        if not np.any(inside):
            return 0.0, np.nan, np.nan, 0
        values = depth[ys[inside], xs[inside]].astype(np.float32, copy=False)
        valid = np.isfinite(values) & (values > 0.0)
        count = int(np.count_nonzero(valid))
        if count == 0:
            return 0.0, np.nan, np.nan, 0
        values = values[valid]
        median = float(np.median(values))
        mad = float(np.median(np.abs(values - median)))
        return count / float(sample_count), median, mad, count

    def detect_lines(self, supported_edges: np.ndarray, pseudo_depth: np.ndarray):
        height, width = supported_edges.shape
        diagonal = math.hypot(width, height)
        min_length = max(8, int(round(self.config.min_line_fraction * diagonal)))
        max_gap = max(2, int(round(self.config.max_line_gap_fraction * diagonal)))
        edge_count = int(np.count_nonzero(supported_edges))
        hough_threshold = max(10, min(50, int(math.sqrt(max(1, edge_count)) * 0.45)))
        detected = cv2.HoughLinesP(
            supported_edges,
            rho=1,
            theta=np.pi / 180.0,
            threshold=hough_threshold,
            minLineLength=min_length,
            maxLineGap=max_gap,
        )
        if detected is None:
            return [], []

        raw_segments = [tuple(int(v) for v in line[0]) for line in detected]
        raw_segments.sort(
            key=lambda s: math.hypot(s[2] - s[0], s[3] - s[1]), reverse=True
        )
        raw_segments = raw_segments[: self.config.max_raw_lines]

        features = []
        for segment in raw_segments:
            x1, y1, x2, y2 = segment
            length = math.hypot(x2 - x1, y2 - y1)
            if not np.isfinite(length) or length < min_length:
                continue
            support, median, mad, valid_count = self._sample_depth(segment, pseudo_depth)
            if valid_count == 0 or not np.isfinite(median) or not np.isfinite(mad):
                continue
            # Only reject depth samples that are overwhelmingly discontinuous.
            if valid_count >= 3 and median > 0.0 and mad > 0.75 * median:
                continue
            features.append(
                LineFeature(
                    p1=(x1, y1),
                    p2=(x2, y2),
                    midpoint=((x1 + x2) * 0.5, (y1 + y2) * 0.5),
                    length=length,
                    angle=math.atan2(y2 - y1, x2 - x1) % math.pi,
                    depth_support_ratio=support,
                    median_depth=median,
                    depth_mad=mad,
                )
            )
        return raw_segments, features

    def suppress_duplicate_lines(self, lines: List[LineFeature], image_shape):
        height, width = image_shape[:2]
        diagonal = math.hypot(width, height)
        midpoint_limit = self.config.duplicate_midpoint_fraction * diagonal
        offset_limit = self.config.duplicate_offset_fraction * diagonal
        angle_limit = math.radians(self.config.duplicate_angle_deg)
        kept = []
        for line in sorted(lines, key=lambda item: item.length, reverse=True):
            duplicate = False
            for existing in kept:
                if angle_distance_pi(line.angle, existing.angle) > angle_limit:
                    continue
                midpoint_distance = math.hypot(
                    line.midpoint[0] - existing.midpoint[0],
                    line.midpoint[1] - existing.midpoint[1],
                )
                normal = (-math.sin(existing.angle), math.cos(existing.angle))
                offset = abs(
                    (line.midpoint[0] - existing.midpoint[0]) * normal[0]
                    + (line.midpoint[1] - existing.midpoint[1]) * normal[1]
                )
                if midpoint_distance <= midpoint_limit and offset <= offset_limit:
                    duplicate = True
                    break
            if not duplicate:
                kept.append(line)
                if len(kept) >= self.config.max_filtered_lines:
                    break
        return kept

    @staticmethod
    def _line_intersection(first: LineFeature, second: LineFeature):
        x1, y1 = first.p1
        x2, y2 = first.p2
        x3, y3 = second.p1
        x4, y4 = second.p2
        denominator = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
        if abs(denominator) < 1e-8:
            return None
        determinant1 = x1 * y2 - y1 * x2
        determinant2 = x3 * y4 - y3 * x4
        x = (determinant1 * (x3 - x4) - (x1 - x2) * determinant2) / denominator
        y = (determinant1 * (y3 - y4) - (y1 - y2) * determinant2) / denominator
        if not np.isfinite(x) or not np.isfinite(y):
            return None
        return float(x), float(y)

    def generate_candidate_centers(self, lines: List[LineFeature], image_shape):
        height, width = image_shape[:2]
        diagonal = math.hypot(width, height)
        margin_x = self.config.center_margin_fraction * width
        margin_y = self.config.center_margin_fraction * height
        parallel_limit = math.radians(self.config.parallel_angle_deg)
        candidates = []
        candidate_lines = lines[: min(len(lines), 80)]
        for index, first in enumerate(candidate_lines):
            for second in candidate_lines[index + 1 :]:
                if angle_distance_pi(first.angle, second.angle) < parallel_limit:
                    continue
                center = self._line_intersection(first, second)
                if center is None:
                    continue
                if not (-margin_x <= center[0] <= width + margin_x):
                    continue
                if not (-margin_y <= center[1] <= height + margin_y):
                    continue
                candidates.append((first.length + second.length, center))
        candidates.sort(key=lambda item: item[0], reverse=True)

        merge_radius = self.config.center_merge_fraction * diagonal
        merged = []
        weights = []
        for weight, center in candidates:
            match = None
            for index, existing in enumerate(merged):
                if math.hypot(center[0] - existing[0], center[1] - existing[1]) <= merge_radius:
                    match = index
                    break
            if match is None:
                if len(merged) >= self.config.max_candidates:
                    continue
                merged.append(center)
                weights.append(weight)
            else:
                total = weights[match] + weight
                merged[match] = (
                    (merged[match][0] * weights[match] + center[0] * weight) / total,
                    (merged[match][1] * weights[match] + center[1] * weight) / total,
                )
                weights[match] = total
        return merged

    def _radial_lines(self, lines, center, diagonal):
        exclusion = self.config.center_exclusion_fraction * diagonal
        tolerance = math.radians(self.config.radial_angle_deg)
        indices = []
        ray_angles = []
        for index, line in enumerate(lines):
            dx = line.midpoint[0] - center[0]
            dy = line.midpoint[1] - center[1]
            if math.hypot(dx, dy) <= exclusion:
                continue
            ray_angle = math.atan2(dy, dx) % (2.0 * math.pi)
            if angle_distance_pi(line.angle, ray_angle) <= tolerance:
                indices.append(index)
                ray_angles.append(ray_angle)
        return indices, ray_angles

    def fit_best_y_model(self, lines, centers, image_shape):
        height, width = image_shape[:2]
        diagonal = math.hypot(width, height)
        arm_tolerance = math.radians(self.config.arm_tolerance_deg)
        best = None
        phases = np.deg2rad(
            np.arange(0.0, 120.0, self.config.phase_step_deg, dtype=np.float64)
        )
        arm_offsets = np.arange(3, dtype=np.float64) * (2.0 * math.pi / 3.0)
        for center in centers:
            radial_indices, ray_angles = self._radial_lines(lines, center, diagonal)
            if not radial_indices:
                continue
            ray_array = np.asarray(ray_angles, dtype=np.float64)
            line_lengths = np.asarray(
                [lines[index].length for index in radial_indices], dtype=np.float64
            )
            targets = phases[:, None] + arm_offsets[None, :]
            delta = np.abs(
                (ray_array[None, :, None] - targets[:, None, :] + math.pi)
                % (2.0 * math.pi)
                - math.pi
            )
            nearest_arm = np.argmin(delta, axis=2)
            nearest_error = np.take_along_axis(
                delta, nearest_arm[:, :, None], axis=2
            )[:, :, 0]
            accepted = nearest_error <= arm_tolerance

            arm_lengths_matrix = np.zeros((len(phases), 3), dtype=np.float64)
            for arm in range(3):
                arm_lengths_matrix[:, arm] = np.sum(
                    np.where(
                        accepted & (nearest_arm == arm),
                        line_lengths[None, :],
                        0.0,
                    ),
                    axis=1,
                )
            valid_arm_counts = np.count_nonzero(arm_lengths_matrix > 0.0, axis=1)
            accepted_counts = np.count_nonzero(accepted, axis=1)
            error_sums = np.sum(np.where(accepted, nearest_error, 0.0), axis=1)
            mean_errors = np.divide(
                error_sums,
                accepted_counts,
                out=np.full_like(error_sums, arm_tolerance),
                where=accepted_counts > 0,
            )
            maximums = np.max(arm_lengths_matrix, axis=1)
            balances = np.divide(
                np.sum(arm_lengths_matrix, axis=1),
                3.0 * maximums,
                out=np.zeros_like(maximums),
                where=maximums > 0.0,
            )
            scores = (
                (valid_arm_counts.astype(np.float64) / 3.0)
                * np.maximum(0.0, 1.0 - mean_errors / arm_tolerance)
                * balances
            )
            phase_index = int(np.argmax(scores))
            if valid_arm_counts[phase_index] == 0:
                continue
            score = float(scores[phase_index])
            if best is not None and score <= best.score:
                continue

            assignments = [[], [], []]
            for local_index, line_index in enumerate(radial_indices):
                if accepted[phase_index, local_index]:
                    assignments[int(nearest_arm[phase_index, local_index])].append(line_index)
            lengths = tuple(float(value) for value in arm_lengths_matrix[phase_index])
            best = YModel(
                center=center,
                phase=float(phases[phase_index]),
                radial_indices=radial_indices,
                assignments=assignments,
                arm_lengths=lengths,
                valid_arm_count=int(valid_arm_counts[phase_index]),
                mean_angle_error=float(mean_errors[phase_index]),
                score=score,
            )
        return best

    def process(self, image_bgr: np.ndarray, pseudo_depth: np.ndarray):
        start = time.perf_counter()
        canny = self.extract_edges(image_bgr)
        depth_mask, depth_ratio = self.build_depth_mask(pseudo_depth)
        supported = cv2.bitwise_and(canny, depth_mask)
        raw_segments, features = self.detect_lines(supported, pseudo_depth)
        lines = self.suppress_duplicate_lines(features, image_bgr.shape)
        centers = self.generate_candidate_centers(lines, image_bgr.shape)
        model = self.fit_best_y_model(lines, centers, image_bgr.shape)
        return DetectionResult(
            canny=canny,
            depth_mask=depth_mask,
            supported_edges=supported,
            raw_segments=raw_segments,
            lines=lines,
            centers=centers,
            model=model,
            depth_ratio=depth_ratio,
            processing_ms=(time.perf_counter() - start) * 1000.0,
        )

    @staticmethod
    def _draw_segments(canvas, segments, color, thickness=1):
        for segment in segments:
            if isinstance(segment, LineFeature):
                p1, p2 = segment.p1, segment.p2
            else:
                p1, p2 = (segment[0], segment[1]), (segment[2], segment[3])
            cv2.line(canvas, p1, p2, color, thickness, cv2.LINE_AA)

    def draw_debug_result(self, image_bgr, result: DetectionResult):
        hough = image_bgr.copy()
        self._draw_segments(hough, result.raw_segments, (128, 128, 128), 1)
        self._draw_segments(hough, result.lines, (0, 255, 255), 2)

        final = image_bgr.copy()
        self._draw_segments(final, result.raw_segments, (100, 100, 100), 1)
        self._draw_segments(final, result.lines, (0, 255, 255), 1)
        model = result.model
        radial_count = 0
        if model is not None:
            radial = [result.lines[index] for index in model.radial_indices]
            radial_count = len(radial)
            self._draw_segments(final, radial, (255, 255, 0), 2)
            branch_colors = ((255, 0, 255), (0, 165, 255), (0, 255, 0))
            for arm, indices in enumerate(model.assignments):
                self._draw_segments(
                    final, [result.lines[index] for index in indices], branch_colors[arm], 3
                )
            center = (int(round(model.center[0])), int(round(model.center[1])))
            diagonal = math.hypot(image_bgr.shape[1], image_bgr.shape[0])
            exclusion = int(round(self.config.center_exclusion_fraction * diagonal))
            cv2.circle(final, center, 5, (0, 0, 255), -1, cv2.LINE_AA)
            cv2.circle(final, center, exclusion, (0, 0, 255), 1, cv2.LINE_AA)
            ray_length = 0.45 * diagonal
            for arm, color in enumerate(branch_colors):
                angle = model.phase + arm * 2.0 * math.pi / 3.0
                endpoint = (
                    int(round(model.center[0] + ray_length * math.cos(angle))),
                    int(round(model.center[1] + ray_length * math.sin(angle))),
                )
                cv2.line(final, center, endpoint, color, 2, cv2.LINE_AA)
        elif not result.lines:
            cv2.putText(final, "No supported lines", (15, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.75, (0, 0, 255), 2, cv2.LINE_AA)
        else:
            cv2.putText(final, "No radial candidate", (15, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.75, (0, 0, 255), 2, cv2.LINE_AA)

        arm_lengths = model.arm_lengths if model else (0.0, 0.0, 0.0)
        stats = [
            "raw lines: %d" % len(result.raw_segments),
            "filtered lines: %d" % len(result.lines),
            "radial lines: %d" % radial_count,
            "centers: %d" % len(result.centers),
            "valid arms: %d" % (model.valid_arm_count if model else 0),
            "arm support: %.0f / %.0f / %.0f" % arm_lengths,
            "Y score: %.3f" % (model.score if model else 0.0),
            "processing: %.1f ms" % result.processing_ms,
            "valid depth: %.2f%%" % (100.0 * result.depth_ratio),
        ]
        overlay = final.copy()
        box_width = min(final.shape[1] - 10, 290)
        box_height = 20 + 19 * len(stats)
        cv2.rectangle(overlay, (5, 5), (5 + box_width, 5 + box_height), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.55, final, 0.45, 0.0, final)
        for row, text in enumerate(stats):
            cv2.putText(final, text, (12, 24 + row * 19), cv2.FONT_HERSHEY_SIMPLEX,
                        0.48, (255, 255, 255), 1, cv2.LINE_AA)
        return hough, final

    def make_dashboard(self, image_bgr, result):
        hough, final = self.draw_debug_result(image_bgr, result)
        gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
        legend = np.zeros_like(image_bgr)
        legend_lines = (
            ("Gray: raw Hough lines", (128, 128, 128)),
            ("Yellow: filtered lines", (0, 255, 255)),
            ("Cyan: radial lines", (255, 255, 0)),
            ("Red: candidate center", (0, 0, 255)),
        )
        for row, (text, color) in enumerate(legend_lines):
            y = 70 + row * 42
            cv2.line(legend, (24, y), (72, y), color, 3, cv2.LINE_AA)
            cv2.putText(legend, text, (88, y + 6), cv2.FONT_HERSHEY_SIMPLEX,
                        0.58, (230, 230, 230), 1, cv2.LINE_AA)
        panels = [
            ("RGB", image_bgr),
            ("Grayscale", cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)),
            ("Adaptive Canny", cv2.cvtColor(result.canny, cv2.COLOR_GRAY2BGR)),
            ("Valid depth mask", cv2.cvtColor(result.depth_mask, cv2.COLOR_GRAY2BGR)),
            ("Depth-supported edges", cv2.cvtColor(result.supported_edges, cv2.COLOR_GRAY2BGR)),
            ("Hough lines", hough),
            ("Best Y model", final),
            ("Legend", legend),
        ]
        tiles = []
        for title, panel in panels:
            scale = min(1.0, self.config.tile_width / float(panel.shape[1]))
            resized = cv2.resize(panel, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            cv2.rectangle(resized, (0, 0), (resized.shape[1], 28), (0, 0, 0), -1)
            cv2.putText(resized, title, (8, 20), cv2.FONT_HERSHEY_SIMPLEX,
                        0.58, (255, 255, 255), 1, cv2.LINE_AA)
            tiles.append(resized)
        return np.vstack((np.hstack(tiles[:4]), np.hstack(tiles[4:])))


class YShapeDebugNode:
    def __init__(self):
        self.bridge = CvBridge()
        self.detector = YShapeDetector()
        self.window_name = rospy.get_param("~window_name", "Wind Turbine Y-shape Debug")
        self.show_window = bool(rospy.get_param("~show_window", True))
        image_topic = rospy.get_param("~image_topic", "/iris_0/camera/image_raw")
        depth_topic = rospy.get_param("~depth_topic", "/iris_0/camera/depth/accumulated")
        queue_size = max(2, int(rospy.get_param("~sync_queue_size", 5)))
        sync_slop = max(0.0, float(rospy.get_param("~sync_slop", 0.08)))

        image_sub = message_filters.Subscriber(image_topic, Image, queue_size=1)
        depth_sub = message_filters.Subscriber(depth_topic, Image, queue_size=1)
        self.image_count = 0
        self.depth_count = 0
        self.pair_count = 0
        self.last_image = None
        self.last_depth = None
        image_sub.registerCallback(self._image_seen)
        depth_sub.registerCallback(self._depth_seen)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [image_sub, depth_sub], queue_size, sync_slop, allow_headerless=False
        )
        self.sync.registerCallback(self._callback)
        self.result_pub = rospy.Publisher("~debug_result", Image, queue_size=1)
        self.edges_pub = rospy.Publisher("~debug_edges", Image, queue_size=1)
        self.diagnostic_timer = rospy.Timer(rospy.Duration(3.0), self._diagnose_inputs)
        self.window_ready = False
        rospy.on_shutdown(self._shutdown)
        rospy.loginfo(
            "Y-shape debugger: image=%s (bgr8), depth=%s (32FC1 metres)",
            image_topic,
            depth_topic,
        )

    def _image_seen(self, message):
        self.image_count += 1
        self.last_image = message

    def _depth_seen(self, message):
        self.depth_count += 1
        self.last_depth = message

    def _diagnose_inputs(self, _event):
        if self.pair_count > 0:
            return
        if self.image_count == 0 and self.depth_count == 0:
            rospy.logwarn("Y-shape debugger is waiting for both RGB and depth messages")
            return
        if self.image_count == 0:
            rospy.logwarn("Y-shape debugger has depth but is still waiting for the RGB topic")
            return
        if self.depth_count == 0:
            rospy.logwarn("Y-shape debugger has RGB but is still waiting for the depth topic")
            return
        stamp_delta = abs(
            (self.last_image.header.stamp - self.last_depth.header.stamp).to_sec()
        )
        rospy.logwarn(
            "RGB and depth are arriving but not synchronized: image=%s depth=%s "
            "latest_stamp_delta=%.4fs (sync_slop may be too small)",
            self.last_image.encoding,
            self.last_depth.encoding,
            stamp_delta,
        )

    def _callback(self, image_message, depth_message):
        self.pair_count += 1
        try:
            image_bgr = self.bridge.imgmsg_to_cv2(image_message, desired_encoding="bgr8")
            pseudo_depth = self.bridge.imgmsg_to_cv2(depth_message, desired_encoding="32FC1")
        except CvBridgeError as error:
            rospy.logerr_throttle(5.0, "cv_bridge conversion failed: %s", error)
            return
        except Exception as error:  # malformed image buffers must not kill the node
            rospy.logerr_throttle(5.0, "Invalid input image: %s", error)
            return

        if image_bgr is None or pseudo_depth is None or image_bgr.size == 0 or pseudo_depth.size == 0:
            rospy.logwarn_throttle(5.0, "Received an empty RGB or depth image")
            return
        if image_bgr.ndim != 3 or image_bgr.shape[2] != 3 or pseudo_depth.ndim != 2:
            rospy.logwarn_throttle(5.0, "Unexpected RGB/depth array shapes: %s / %s",
                                   image_bgr.shape, pseudo_depth.shape)
            return
        if image_bgr.shape[:2] != pseudo_depth.shape:
            rospy.logwarn_throttle(5.0, "RGB/depth size mismatch: %s / %s",
                                   image_bgr.shape[:2], pseudo_depth.shape)
            return

        try:
            result = self.detector.process(image_bgr, pseudo_depth.astype(np.float32, copy=False))
            dashboard = self.detector.make_dashboard(image_bgr, result)
        except Exception as error:
            rospy.logerr_throttle(5.0, "Y-shape processing failed: %s", error)
            return

        header = image_message.header
        try:
            result_message = self.bridge.cv2_to_imgmsg(dashboard, encoding="bgr8")
            result_message.header = header
            self.result_pub.publish(result_message)
            edges_message = self.bridge.cv2_to_imgmsg(result.supported_edges, encoding="mono8")
            edges_message.header = header
            self.edges_pub.publish(edges_message)
        except CvBridgeError as error:
            rospy.logerr_throttle(5.0, "Debug image publication failed: %s", error)

        if self.show_window:
            try:
                cv2.imshow(self.window_name, dashboard)
                self.window_ready = True
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    rospy.signal_shutdown("User closed Y-shape debug window")
                elif cv2.getWindowProperty(self.window_name, cv2.WND_PROP_VISIBLE) < 1:
                    rospy.signal_shutdown("Y-shape debug window closed")
            except cv2.error as error:
                rospy.logerr("OpenCV window unavailable; continuing with ROS debug topics: %s", error)
                self.show_window = False

        rospy.loginfo_throttle(
            5.0,
            "Y debug: raw=%d filtered=%d centers=%d score=%.3f time=%.1fms",
            len(result.raw_segments),
            len(result.lines),
            len(result.centers),
            result.model.score if result.model else 0.0,
            result.processing_ms,
        )

    def _shutdown(self):
        if self.window_ready:
            try:
                cv2.destroyWindow(self.window_name)
                cv2.waitKey(1)
            except cv2.error:
                pass


if __name__ == "__main__":
    rospy.init_node("y_shape_debug")
    YShapeDebugNode()
    rospy.spin()
