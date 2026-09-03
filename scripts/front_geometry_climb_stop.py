#!/usr/bin/env python3
"""REFERENCE_ONLY: Online FrontGeometry stop trigger for manual tower-climb operation.

This node is deliberately a *detector*, not a flight controller.  It starts
with the rest of the simulation nodes, waits for the climb state and live
upstream data, then publishes the one-way ``std_msgs/Bool`` stop request used
by ``tower_profile_velocity_climb``.  It never subscribes to Gazebo
truth/model topics and never publishes Twist.

The detector uses the frozen FrontGeometry implementation from the offline
five-bag experiment (default seed 7).  A current valid observation plus four
of five 10 Hz votes and stable finite hub estimates first lock a hub estimate.
For a fixed short period it then waits for the UAV to approach that locked
height before issuing the stop.  The final proximity rule is an online
control safeguard; it was not part of the detection-only benchmark trigger.
"""

from __future__ import annotations

import argparse
import json
import math
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from types import SimpleNamespace
from typing import Deque, Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as point_cloud2
from scipy.spatial import cKDTree
from geometry_msgs.msg import Point, PointStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray


# This node intentionally carries its FrontGeometry dependencies instead of
# importing the offline ``stop_height_experiment`` benchmark package.  Keep
# these values synchronized with its frozen v1 FrontGeometry configuration.
_EPS = 1.0e-9
_NAN_VECTOR3 = (float("nan"), float("nan"), float("nan"))


@dataclass(frozen=True)
class _FrontGeometryConfig:
    """Thresholds required by the online FrontGeometry detector only."""

    window_s: float = 1.0
    vote_window: int = 5
    vote_required: int = 4
    hub_mad_limit_m: float = 0.50
    front_confidence: float = 0.55
    voxel_size_m: float = 0.20
    max_points: int = 12000
    cluster_radius_m: float = 1.20
    min_cluster_points: int = 12
    min_blade_length_m: float = 3.0
    blade_angle_tolerance_deg: float = 35.0


DEFAULT_CONFIG = _FrontGeometryConfig()


@dataclass
class Observation:
    """One online FrontGeometry observation at a cloud timestamp."""

    stamp_s: float
    candidate: bool
    confidence: float
    hub: Tuple[float, float, float] = _NAN_VECTOR3
    normal: Tuple[float, float, float] = _NAN_VECTOR3
    reason: str = ""
    runtime_ms: float = 0.0
    seed: int = 0


@dataclass
class _Plane:
    center: np.ndarray
    basis: np.ndarray
    normal: np.ndarray
    points: np.ndarray
    uv: np.ndarray


@dataclass
class _Geometry:
    candidate: bool = False
    confidence: float = 0.0
    hub: np.ndarray = field(default_factory=lambda: np.full(3, np.nan))
    normal: np.ndarray = field(default_factory=lambda: np.full(3, np.nan))
    reason: str = "no geometry"


def _unit(vector: np.ndarray) -> np.ndarray:
    vector = np.asarray(vector, dtype=np.float64)
    norm = float(np.linalg.norm(vector))
    return vector / norm if norm > _EPS else np.zeros_like(vector)


def _clamp(value: float, lower: float = 0.0, upper: float = 1.0) -> float:
    return float(min(upper, max(lower, value)))


def _as_vector3(values: np.ndarray) -> Tuple[float, float, float]:
    array = np.asarray(values, dtype=np.float64).reshape(3)
    return tuple(float(value) for value in array)


def _canonical_sign(vector: np.ndarray) -> np.ndarray:
    result = _unit(vector)
    if not np.any(result):
        return result
    pivot = int(np.argmax(np.abs(result)))
    return -result if result[pivot] < 0.0 else result


def _voxel_downsample(points: np.ndarray, size: float) -> np.ndarray:
    """Return deterministic voxel centroids in lexicographic voxel order."""
    points = np.asarray(points, dtype=np.float64)
    if not len(points) or size <= 0.0:
        return points.copy()
    origin = np.min(points, axis=0)
    keys = np.floor((points - origin) / float(size)).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    count = int(inverse.max()) + 1
    sums = np.zeros((count, points.shape[1]), dtype=np.float64)
    np.add.at(sums, inverse, points)
    counts = np.bincount(inverse, minlength=count)
    return sums / counts[:, None]


def _geometric_median(points: np.ndarray) -> np.ndarray:
    current = np.median(points, axis=0)
    for _ in range(32):
        distances = np.linalg.norm(points - current, axis=1)
        coincident = distances <= 1.0e-8
        if np.any(coincident):
            proposal = points[np.flatnonzero(coincident)[0]].copy()
        else:
            weights = 1.0 / np.maximum(distances, 1.0e-8)
            proposal = np.sum(points * weights[:, None], axis=0) / np.sum(weights)
        if float(np.linalg.norm(proposal - current)) <= 1.0e-5:
            return proposal
        current = proposal
    return current


def _orient_normal(normal: np.ndarray, hub: np.ndarray,
                   sensor: Optional[np.ndarray]) -> np.ndarray:
    result = _canonical_sign(normal)
    if sensor is not None and np.all(np.isfinite(hub)):
        if float(np.dot(result, sensor - hub)) < 0.0:
            result = -result
    return result


def _fit_plane(points: np.ndarray, rng: np.random.Generator,
               voxel: float) -> Optional[_Plane]:
    """Fit a planar rotor return with seeded RANSAC followed by PCA."""
    points = np.asarray(points, dtype=np.float64)
    if len(points) < 18:
        return None
    tolerance = max(0.18, 1.5 * float(voxel))
    best_mask = np.ones(len(points), dtype=bool)
    best_key = (-1, -float("inf"))
    iterations = 56 if len(points) >= 60 else 24
    for _ in range(iterations):
        ids = rng.choice(len(points), 3, replace=False)
        first, second, third = points[ids]
        normal = np.cross(second - first, third - first)
        norm = float(np.linalg.norm(normal))
        if norm <= 1.0e-7:
            continue
        normal /= norm
        residual = np.abs((points - first).dot(normal))
        mask = residual <= tolerance
        count = int(np.count_nonzero(mask))
        if count < 3:
            continue
        key = (count, -float(np.median(residual[mask])))
        if key > best_key:
            best_key, best_mask = key, mask

    minimum = max(18, int(math.ceil(0.22 * len(points))))
    if int(np.count_nonzero(best_mask)) < minimum:
        return None
    selected = points[best_mask]
    for _ in range(2):
        center = np.median(selected, axis=0)
        covariance = np.cov((selected - center).T)
        if covariance.shape != (3, 3) or not np.all(np.isfinite(covariance)):
            return None
        values, vectors = np.linalg.eigh(covariance)
        normal = _unit(vectors[:, int(np.argmin(values))])
        residual = np.abs((points - center).dot(normal))
        refined = points[residual <= tolerance]
        if len(refined) < minimum:
            break
        selected = refined

    center = np.median(selected, axis=0)
    covariance = np.cov((selected - center).T)
    values, vectors = np.linalg.eigh(covariance)
    order = np.argsort(values)[::-1]
    first = _canonical_sign(vectors[:, order[0]])
    normal = _canonical_sign(vectors[:, order[-1]])
    second = _unit(np.cross(normal, first))
    if not np.any(second):
        return None
    normal = _unit(np.cross(first, second))
    basis = np.vstack((first, second))
    uv = (selected - center).dot(basis.T)
    return _Plane(center=center, basis=basis, normal=normal,
                  points=selected, uv=uv)


def _connected_indices(points: np.ndarray, radius: float,
                       min_points: int = 1) -> List[np.ndarray]:
    """Deterministic Euclidean connected components."""
    if not len(points):
        return []
    tree = cKDTree(points)
    visited = np.zeros(len(points), dtype=bool)
    result = []
    for start in range(len(points)):
        if visited[start]:
            continue
        visited[start] = True
        pending = [start]
        component = []
        while pending:
            index = pending.pop()
            component.append(index)
            for other in tree.query_ball_point(points[index], radius):
                other = int(other)
                if not visited[other]:
                    visited[other] = True
                    pending.append(other)
        if len(component) >= min_points:
            result.append(np.asarray(component, dtype=np.int64))
    result.sort(key=lambda ids: (-len(ids), int(ids.min())))
    return result


def _circular_kmeans(units: np.ndarray, rng: np.random.Generator,
                     iterations: int = 24) -> Optional[Tuple[np.ndarray, np.ndarray]]:
    if len(units) < 3:
        return None
    chosen = [int(rng.integers(0, len(units)))]
    while len(chosen) < 3:
        similarities = np.max(units.dot(units[chosen].T), axis=1)
        similarities[np.asarray(chosen, dtype=np.int64)] = float("inf")
        chosen.append(int(np.argmin(similarities)))
    centers = units[np.asarray(chosen, dtype=np.int64)].copy()
    labels = np.full(len(units), -1, dtype=np.int64)
    for _ in range(iterations):
        new_labels = np.argmax(units.dot(centers.T), axis=1)
        if np.array_equal(new_labels, labels):
            break
        labels = new_labels
        next_centers = []
        for cluster in range(3):
            selected = units[labels == cluster]
            if not len(selected):
                return None
            next_centers.append(_unit(np.sum(selected, axis=0)))
        centers = np.asarray(next_centers)
    return labels, centers


def _three_ray_fit(uv: np.ndarray, rng: np.random.Generator,
                   config: _FrontGeometryConfig) -> Optional[Dict[str, object]]:
    """Fit three independent blade axes and their common map-derived root."""
    if len(uv) < max(3 * config.min_cluster_points, 24):
        return None
    initial = _geometric_median(uv)
    best = None
    for _ in range(8):
        center = initial.copy()
        labels = directions = line_centers = None
        for _iteration in range(4):
            offsets = uv - center
            radii = np.linalg.norm(offsets, axis=1)
            lower = max(0.45, float(np.percentile(radii, 12)))
            upper = float(np.percentile(radii, 99.5))
            selected_ids = np.flatnonzero((radii >= lower) & (radii <= upper))
            if len(selected_ids) < max(3 * config.min_cluster_points, 18):
                break
            units = offsets[selected_ids] / radii[selected_ids, None]
            clustered = _circular_kmeans(units, rng)
            if clustered is None:
                break
            local_labels, _ = clustered
            labels = np.full(len(uv), -1, dtype=np.int64)
            labels[selected_ids] = local_labels
            axes, candidate_line_centers = [], []
            valid = True
            for cluster in range(3):
                points = uv[labels == cluster]
                if len(points) < config.min_cluster_points:
                    valid = False
                    break
                line_center = np.median(points, axis=0)
                covariance = np.cov((points - line_center).T)
                values, vectors = np.linalg.eigh(covariance)
                direction = _unit(vectors[:, int(np.argmax(values))])
                if float(np.dot(direction, np.mean(points, axis=0) - center)) < 0.0:
                    direction = -direction
                axes.append(direction)
                candidate_line_centers.append(line_center)
            if not valid:
                directions = line_centers = None
                break
            directions = np.asarray(axes)
            line_centers = np.asarray(candidate_line_centers)
            matrix = np.zeros((2, 2), dtype=np.float64)
            rhs = np.zeros(2, dtype=np.float64)
            identity = np.eye(2)
            for line_center, direction in zip(line_centers, directions):
                projector = identity - np.outer(direction, direction)
                matrix += projector
                rhs += projector.dot(line_center)
            if np.linalg.cond(matrix) > 1.0e5:
                break
            proposal = np.linalg.solve(matrix, rhs)
            span = max(float(np.ptp(uv[:, 0])), float(np.ptp(uv[:, 1])), 1.0)
            if float(np.linalg.norm(proposal - initial)) > 0.45 * span:
                break
            center = proposal
        if labels is None or directions is None or line_centers is None:
            continue

        offsets = uv - center
        radii = np.linalg.norm(offsets, axis=1)
        valid = radii > max(0.35, float(np.percentile(radii, 8)))
        units = offsets[valid] / radii[valid, None]
        assignment = np.argmax(units.dot(directions.T), axis=1)
        counts, lengths, concentrations = [], [], []
        for cluster in range(3):
            cluster_units = units[assignment == cluster]
            cluster_radii = radii[valid][assignment == cluster]
            counts.append(len(cluster_units))
            if not len(cluster_units):
                lengths.append(0.0)
                concentrations.append(0.0)
                continue
            lengths.append(float(np.percentile(cluster_radii, 90)))
            concentrations.append(float(np.mean(cluster_units.dot(directions[cluster]))))
        polar = sorted(math.atan2(direction[1], direction[0]) % (2.0 * math.pi)
                       for direction in directions)
        gaps = [math.degrees((polar[(index + 1) % 3] - polar[index]) %
                             (2.0 * math.pi)) for index in range(3)]
        angle_error = float(np.mean([abs(gap - 120.0) for gap in gaps]))
        axis_errors = [abs(float(np.cross(direction, center - line_center)))
                       for direction, line_center in zip(directions, line_centers)]
        axis_error = float(np.mean(axis_errors))
        min_count, min_length = min(counts), min(lengths)
        min_concentration = min(concentrations)
        angle_score = _clamp(1.0 - angle_error /
                             max(1.0, 1.5 * config.blade_angle_tolerance_deg))
        length_score = _clamp(min_length / max(config.min_blade_length_m, _EPS))
        concentration_score = _clamp((min_concentration - 0.65) / 0.30)
        support_score = _clamp(min_count / max(2.0 * config.min_cluster_points, 1.0))
        axis_score = _clamp(1.0 - axis_error / max(config.cluster_radius_m, 0.25))
        confidence = (0.35 * angle_score + 0.20 * length_score +
                      0.20 * concentration_score + 0.15 * support_score +
                      0.10 * axis_score)
        key = (confidence, -angle_error, min_length, min_count)
        result = {
            "center": center.copy(), "directions": directions.copy(),
            "counts": tuple(counts), "lengths": np.asarray(lengths),
            "concentrations": tuple(concentrations), "angle_error": angle_error,
            "confidence": confidence,
        }
        if best is None or key > best[0]:
            best = (key, result)
    return None if best is None else best[1]


class _FrontGeometryMethod:
    """Standalone implementation of the frozen FrontGeometry detector."""

    _RANDOM_SALT = 211

    def __init__(self, config: _FrontGeometryConfig = DEFAULT_CONFIG, seed: int = 7):
        self.config = config
        self.seed = int(seed)

    def _rng(self, stamp_s: float, salt: int = 0) -> np.random.Generator:
        micros = int(round(float(stamp_s) * 1.0e6)) & ((1 << 64) - 1)
        sequence = np.random.SeedSequence([
            self.seed & 0xFFFFFFFF,
            micros & 0xFFFFFFFF,
            (micros >> 32) & 0xFFFFFFFF,
            (self._RANDOM_SALT + int(salt)) & 0xFFFFFFFF,
        ])
        return np.random.default_rng(sequence)

    def _window(self, update: object) -> Tuple[np.ndarray, np.random.Generator]:
        stamp_s = float(getattr(update, "stamp_s"))
        if not np.isfinite(stamp_s):
            raise ValueError("front geometry update has a non-finite stamp")
        points = np.asarray(getattr(update, "points", np.empty((0, 3))),
                            dtype=np.float64)
        rng = self._rng(stamp_s)
        if points.ndim != 2 or points.shape[1] < 3:
            return np.empty((0, 3), dtype=np.float64), rng
        points = points[:, :3]
        points = points[np.all(np.isfinite(points), axis=1)]
        if self.config.max_points > 0 and len(points) > self.config.max_points:
            ids = rng.choice(len(points), self.config.max_points, replace=False)
            points = points[np.sort(ids)]
        return _voxel_downsample(points, self.config.voxel_size_m), rng

    @staticmethod
    def _sensor(update: object) -> Optional[np.ndarray]:
        position = getattr(update, "position", None)
        if position is None:
            return None
        position = np.asarray(position, dtype=np.float64)
        return position if position.shape == (3,) and np.all(np.isfinite(position)) else None

    def observe(self, update: object) -> Observation:
        stamp_s = float(getattr(update, "stamp_s"))
        started = time.perf_counter()
        try:
            points, _ = self._window(update)
            if len(points) < max(3 * self.config.min_cluster_points, 24):
                result = _Geometry(reason="insufficient_points:%d" % len(points))
            else:
                groups = _connected_indices(points, self.config.cluster_radius_m,
                                            self.config.min_cluster_points)
                selections = [points]
                selections.extend(points[ids] for ids in groups[:3] if len(ids) < len(points))
                best = None
                for selection_index, selected in enumerate(selections):
                    rng = self._rng(stamp_s, 100 + selection_index)
                    plane = _fit_plane(selected, rng, self.config.voxel_size_m)
                    if plane is None:
                        continue
                    rays = _three_ray_fit(plane.uv, rng, self.config)
                    if rays is None:
                        continue
                    key = (float(rays["confidence"]), -float(rays["angle_error"]),
                           len(plane.points), -selection_index)
                    if best is None or key > best[0]:
                        best = (key, plane, rays)
                if best is None:
                    result = _Geometry(reason="plane_or_three_ray_fit_failed")
                else:
                    _, plane, rays = best
                    hub_uv = np.asarray(rays["center"], dtype=np.float64)
                    hub = plane.center + hub_uv.dot(plane.basis)
                    normal = _orient_normal(plane.normal, hub, self._sensor(update))
                    checks = {
                        "angle": rays["angle_error"] <= self.config.blade_angle_tolerance_deg,
                        "length": float(np.min(rays["lengths"])) >= self.config.min_blade_length_m,
                        "support": min(rays["counts"]) >= self.config.min_cluster_points,
                        "concentration": min(rays["concentrations"]) >= 0.90,
                    }
                    confidence = float(rays["confidence"])
                    candidate = bool(all(checks.values()) and
                                     confidence >= self.config.front_confidence)
                    failed = ",".join(key for key, value in checks.items() if not value)
                    result = _Geometry(
                        candidate=candidate, confidence=confidence, hub=hub, normal=normal,
                        reason=("three_blade_front_geometry" if candidate else
                                "front_rejected:%s(angle=%.1f,conf=%.2f)" %
                                (failed or "confidence", rays["angle_error"], confidence)))
        except Exception as error:
            result = _Geometry(reason="error:%s:%s" % (type(error).__name__, error))
        elapsed_ms = (time.perf_counter() - started) * 1000.0
        hub = _as_vector3(result.hub) if np.asarray(result.hub).shape == (3,) else _NAN_VECTOR3
        normal = (_as_vector3(result.normal)
                  if np.asarray(result.normal).shape == (3,) else _NAN_VECTOR3)
        return Observation(stamp_s=stamp_s, candidate=bool(result.candidate),
                           confidence=_clamp(float(result.confidence)), hub=hub,
                           normal=normal, reason=str(result.reason),
                           runtime_ms=float(elapsed_ms), seed=self.seed)


CLOUD_TOPIC = "/wtb/cloud_without_tower"
ODOM_TOPIC = "/wtb/odom"
FSM_STATUS_TOPIC = "/wtb/climb/fsm_state"
STATUS_TOPIC = "/wtb/front_geometry_stop"
MAP_FRAME = "map"
ROTOR_NORMAL_TOPIC = "/rotor_normal"
ROTOR_PLANE_TOPIC = "/rotor_plane_point"
COARSE_READY_TOPIC = "/wtb/blade_inspection/coarse_geometry_ready"


def _stamp_s(stamp: rospy.Time) -> float:
    value = float(stamp.to_sec())
    return value if math.isfinite(value) and value > 0.0 else float("nan")


def _frame_id(frame: str) -> str:
    return str(frame or "").lstrip("/")


def _finite_vector(values: Iterable[float], size: int) -> Optional[np.ndarray]:
    array = np.asarray(tuple(values), dtype=np.float64)
    return array if array.shape == (size,) and np.all(np.isfinite(array)) else None


@dataclass(frozen=True)
class _CloudFrame:
    stamp_s: float
    points: np.ndarray


@dataclass(frozen=True)
class _OdomFrame:
    stamp_s: float
    position: np.ndarray


class FrontGeometryConfirmation:
    """State-only confirmation gate, kept independent for deterministic tests."""

    def __init__(self, vote_window: int = 5, vote_required: int = 4,
                 hub_mad_limit_m: float = 0.5, stop_lead_m: float = 1.0,
                 use_proximity_gate: bool = True,
                 confirmation_hold_s: float = 10.0):
        self.vote_window = max(1, int(vote_window))
        self.vote_required = max(1, int(vote_required))
        self.hub_mad_limit_m = abs(float(hub_mad_limit_m))
        self.stop_lead_m = max(0.0, float(stop_lead_m))
        self.use_proximity_gate = bool(use_proximity_gate)
        self.confirmation_hold_s = max(0.0, float(confirmation_hold_s))
        self.history: Deque[Observation] = deque(maxlen=self.vote_window)
        self.latched = False
        self.geometry_confirmed = False
        self.confirmed_stamp_s = float("nan")
        self.representative_hub = np.full(3, np.nan, dtype=np.float64)
        self.representative_normal = np.full(3, np.nan, dtype=np.float64)
        self.last_reason = "awaiting observations"

    def reset(self, reason: str = "reset") -> None:
        if not self.latched:
            self.history.clear()
            self.geometry_confirmed = False
            self.confirmed_stamp_s = float("nan")
            self.last_reason = reason

    @staticmethod
    def _finite_hub(item: Observation) -> Optional[np.ndarray]:
        return _finite_vector(item.hub, 3)

    @staticmethod
    def _finite_normal(item: Observation) -> Optional[np.ndarray]:
        return _finite_vector(item.normal, 3)

    def update(self, observation: Observation, vehicle_z: float) -> bool:
        """Add one distinct 10 Hz update and return whether it newly latches."""
        if self.latched:
            return True
        if self.geometry_confirmed:
            age_s = float(observation.stamp_s - self.confirmed_stamp_s)
            if age_s > self.confirmation_hold_s:
                # Geometry is intentionally not held indefinitely: a fresh
                # 4-of-5 confirmation is required after the short approach.
                self.reset("geometry_confirmation_expired")
            else:
                if not math.isfinite(float(vehicle_z)):
                    self.last_reason = "nonfinite_vehicle_z"
                    return False
                if (not self.use_proximity_gate or
                        vehicle_z >= self.representative_hub[2] - self.stop_lead_m):
                    self.latched = True
                    self.last_reason = "confirmed_front_geometry_and_proximity"
                    return True
                self.last_reason = "approaching_locked_hub_by=%.3f_m" % (
                    self.representative_hub[2] - vehicle_z)
                return False
        if self.history and abs(self.history[-1].stamp_s - observation.stamp_s) < 1.0e-6:
            self.last_reason = "duplicate_cloud_stamp"
            return False
        self.history.append(observation)
        if not observation.candidate:
            self.last_reason = "current_front_geometry_rejected"
            return False
        if len(self.history) < self.vote_window:
            self.last_reason = "warming_confirmation_window"
            return False
        positives = [item for item in self.history if item.candidate]
        if len(positives) < self.vote_required:
            self.last_reason = "confirmation_votes=%d/%d" % (len(positives), self.vote_required)
            return False
        hub_rows = [self._finite_hub(item) for item in positives]
        hubs = np.asarray([item for item in hub_rows if item is not None], dtype=np.float64)
        if len(hubs) < self.vote_required:
            self.last_reason = "finite_hubs=%d/%d" % (len(hubs), self.vote_required)
            return False
        representative_hub = np.median(hubs, axis=0)
        median_z = float(representative_hub[2])
        mad_z = float(np.median(np.abs(hubs[:, 2] - median_z)))
        if not math.isfinite(mad_z) or mad_z > self.hub_mad_limit_m:
            self.last_reason = "hub_z_mad=%.3f>%.3f" % (mad_z, self.hub_mad_limit_m)
            return False
        if not math.isfinite(float(vehicle_z)):
            self.last_reason = "nonfinite_vehicle_z"
            return False
        normal_rows = [self._finite_normal(item) for item in positives]
        normals = np.asarray([item for item in normal_rows if item is not None], dtype=np.float64)
        if len(normals) < self.vote_required:
            self.last_reason = "finite_normals=%d/%d" % (len(normals), self.vote_required)
            return False
        representative_normal = np.median(normals, axis=0)
        normal_norm = float(np.linalg.norm(representative_normal))
        if not math.isfinite(normal_norm) or normal_norm <= 1.0e-9:
            self.last_reason = "invalid_representative_normal"
            return False
        representative_normal /= normal_norm
        self.representative_hub = representative_hub
        self.representative_normal = representative_normal
        self.geometry_confirmed = True
        self.confirmed_stamp_s = float(observation.stamp_s)
        if (not self.use_proximity_gate or
                vehicle_z >= median_z - self.stop_lead_m):
            self.latched = True
            self.last_reason = "confirmed_front_geometry_and_proximity"
            return True
        self.last_reason = "approaching_locked_hub_by=%.3f_m" % (median_z - vehicle_z)
        return False


class FrontGeometryClimbStopNode:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.expected_frame = _frame_id(args.frame)
        self._lock = threading.RLock()
        self._process_lock = threading.Lock()
        self._clouds: Deque[_CloudFrame] = deque()
        self._odometry: Deque[_OdomFrame] = deque()
        self._last_processed_stamp = float("-inf")
        self._fsm_state = ""
        self._fsm_received = False
        self._triggered = False
        self._method = _FrontGeometryMethod(config=DEFAULT_CONFIG, seed=args.seed)
        self._gate = FrontGeometryConfirmation(
            vote_window=DEFAULT_CONFIG.vote_window,
            vote_required=DEFAULT_CONFIG.vote_required,
            hub_mad_limit_m=DEFAULT_CONFIG.hub_mad_limit_m,
            stop_lead_m=args.stop_lead_m,
            use_proximity_gate=not args.no_proximity_gate,
            confirmation_hold_s=args.confirmation_hold_s)

        self.stop_pub = rospy.Publisher(args.stop_topic, Bool, queue_size=1, latch=True)
        self.stop_position_pub = rospy.Publisher(
            args.stop_position_topic, Bool, queue_size=1, latch=True)
        self.candidate_pub = rospy.Publisher(args.status_topic + "/candidate", Bool, queue_size=1)
        self.confirmed_pub = rospy.Publisher(args.status_topic + "/confirmed", Bool,
                                             queue_size=1, latch=True)
        self.hub_pub = rospy.Publisher(args.status_topic + "/hub", PointStamped, queue_size=1)
        self.normal_pub = rospy.Publisher(args.status_topic + "/normal", Vector3Stamped,
                                          queue_size=1)
        self.status_pub = rospy.Publisher(args.status_topic, String, queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher(args.status_topic + "/markers", MarkerArray,
                                          queue_size=1, latch=True)
        self.rotor_normal_pub = rospy.Publisher(
            ROTOR_NORMAL_TOPIC, Vector3Stamped, queue_size=1, latch=True)
        self.rotor_plane_pub = rospy.Publisher(
            ROTOR_PLANE_TOPIC, PointStamped, queue_size=1, latch=True)
        self.coarse_ready_pub = rospy.Publisher(
            COARSE_READY_TOPIC, Bool, queue_size=1, latch=True)

        self.cloud_sub = rospy.Subscriber(args.cloud_topic, PointCloud2, self._cloud_callback,
                                          queue_size=1, buff_size=2 ** 24)
        self.odom_sub = rospy.Subscriber(args.odom_topic, Odometry, self._odom_callback,
                                         queue_size=50)
        self.fsm_sub = rospy.Subscriber(args.fsm_status_topic, String, self._fsm_callback,
                                        queue_size=1)

        # This is intentionally published once: false cannot reset the climb
        # controller, but it makes the producer state inspectable before a true.
        self.stop_pub.publish(Bool(data=False))
        self.stop_position_pub.publish(Bool(data=False))
        self.confirmed_pub.publish(Bool(data=False))
        self.coarse_ready_pub.publish(Bool(data=False))
        clear = Marker()
        clear.action = Marker.DELETEALL
        self.marker_pub.publish(MarkerArray(markers=[clear]))
        self._publish_status("started")
        self.timer = rospy.Timer(rospy.Duration(1.0 / args.rate), self._timer_callback)

    def _publish_status(self, state: str, observation: Optional[Observation] = None,
                        extra: Optional[dict] = None) -> None:
        payload = {
            "state": state,
            "method": "FrontGeometry",
            "seed": int(self.args.seed),
            "triggered": bool(self._triggered),
            "geometry_confirmed": bool(self._gate.geometry_confirmed),
            "confirmation": self._gate.last_reason,
        }
        if observation is not None:
            payload.update({
                "stamp_s": round(float(observation.stamp_s), 6),
                "candidate": bool(observation.candidate),
                "confidence": round(float(observation.confidence), 4),
                "reason": str(observation.reason),
                "runtime_ms": round(float(observation.runtime_ms), 3),
            })
        if extra:
            payload.update(extra)
        self.status_pub.publish(String(data=json.dumps(payload, sort_keys=True)))

    def _cloud_callback(self, message: PointCloud2) -> None:
        if _frame_id(message.header.frame_id) != self.expected_frame:
            rospy.logwarn_throttle(2.0, "Ignoring cloud frame %r; expected %r",
                                   _frame_id(message.header.frame_id), self.expected_frame)
            return
        stamp_s = _stamp_s(message.header.stamp)
        if not math.isfinite(stamp_s):
            rospy.logwarn_throttle(2.0, "Ignoring cloud with invalid header timestamp")
            return
        try:
            values = list(point_cloud2.read_points(message, field_names=("x", "y", "z"),
                                                    skip_nans=True))
            points = np.asarray(values, dtype=np.float64).reshape((-1, 3))
        except Exception as error:
            rospy.logwarn_throttle(2.0, "Cannot decode cloud: %s", error)
            return
        points = points[np.all(np.isfinite(points), axis=1)] if len(points) else points
        with self._lock:
            self._clouds.append(_CloudFrame(stamp_s, points))
            cutoff = stamp_s - max(1.0, self.args.window_s) - 0.25
            while self._clouds and self._clouds[0].stamp_s < cutoff:
                self._clouds.popleft()

    def _odom_callback(self, message: Odometry) -> None:
        if _frame_id(message.header.frame_id) != self.expected_frame:
            rospy.logwarn_throttle(2.0, "Ignoring odometry frame %r; expected %r",
                                   _frame_id(message.header.frame_id), self.expected_frame)
            return
        stamp_s = _stamp_s(message.header.stamp)
        position = _finite_vector((message.pose.pose.position.x, message.pose.pose.position.y,
                                   message.pose.pose.position.z), 3)
        if not math.isfinite(stamp_s) or position is None:
            rospy.logwarn_throttle(2.0, "Ignoring invalid odometry")
            return
        with self._lock:
            self._odometry.append(_OdomFrame(stamp_s, position))
            cutoff = stamp_s - max(2.0, self.args.window_s + 1.0)
            while self._odometry and self._odometry[0].stamp_s < cutoff:
                self._odometry.popleft()

    def _fsm_callback(self, message: String) -> None:
        with self._lock:
            self._fsm_state = str(message.data or "").strip()
            self._fsm_received = True

    @staticmethod
    def _interpolate_position(frames: Sequence[_OdomFrame], stamp_s: float) -> Optional[np.ndarray]:
        if not frames:
            return None
        earlier = None
        for frame in frames:
            if frame.stamp_s >= stamp_s:
                if earlier is None:
                    return frame.position.copy() if abs(frame.stamp_s - stamp_s) <= 0.15 else None
                span = frame.stamp_s - earlier.stamp_s
                if span <= 1.0e-9:
                    return frame.position.copy()
                ratio = (stamp_s - earlier.stamp_s) / span
                if ratio < -1.0e-6 or ratio > 1.000001:
                    return None
                return earlier.position + ratio * (frame.position - earlier.position)
            earlier = frame
        return earlier.position.copy() if stamp_s - earlier.stamp_s <= 0.15 else None

    def _publish_geometry(self, observation: Observation) -> None:
        stamp = rospy.Time.from_sec(float(observation.stamp_s))
        hub = _finite_vector(observation.hub, 3)
        if hub is not None:
            message = PointStamped()
            message.header.stamp = stamp
            message.header.frame_id = self.expected_frame
            message.point.x, message.point.y, message.point.z = (float(hub[0]), float(hub[1]),
                                                                  float(hub[2]))
            self.hub_pub.publish(message)
        normal = _finite_vector(observation.normal, 3)
        if normal is not None:
            message = Vector3Stamped()
            message.header.stamp = stamp
            message.header.frame_id = self.expected_frame
            message.vector.x, message.vector.y, message.vector.z = (
                float(normal[0]), float(normal[1]), float(normal[2]))
            self.normal_pub.publish(message)

    def _publish_confirmed_coarse_geometry(self, stamp_s: float) -> None:
        hub = _finite_vector(self._gate.representative_hub, 3)
        normal = _finite_vector(self._gate.representative_normal, 3)
        if hub is None or normal is None:
            raise RuntimeError("confirmed coarse geometry is non-finite")
        normal_norm = float(np.linalg.norm(normal))
        if normal_norm <= 1.0e-9:
            raise RuntimeError("confirmed rotor normal is degenerate")
        normal = normal / normal_norm
        stamp = rospy.Time.from_sec(float(stamp_s))

        normal_message = Vector3Stamped()
        normal_message.header.stamp = stamp
        normal_message.header.frame_id = self.expected_frame
        normal_message.vector.x, normal_message.vector.y, normal_message.vector.z = (
            float(normal[0]), float(normal[1]), float(normal[2]))

        plane_message = PointStamped()
        plane_message.header.stamp = stamp
        plane_message.header.frame_id = self.expected_frame
        plane_message.point.x, plane_message.point.y, plane_message.point.z = (
            float(hub[0]), float(hub[1]), float(hub[2]))

        self.rotor_normal_pub.publish(normal_message)
        self.rotor_plane_pub.publish(plane_message)
        self.coarse_ready_pub.publish(Bool(data=True))

    def _marker(self, marker_id: int, marker_type: int, stamp: rospy.Time) -> Marker:
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self.expected_frame
        marker.ns = "front_geometry_stop"
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def _delete_marker(self, marker_id: int, stamp: rospy.Time) -> Marker:
        marker = self._marker(marker_id, Marker.SPHERE, stamp)
        marker.action = Marker.DELETE
        return marker

    def _publish_visualization(self, observation: Observation, vehicle_position: np.ndarray) -> None:
        """Publish a self-contained RViz view of candidate, lock, and stop state."""
        stamp = rospy.Time.from_sec(float(observation.stamp_s))
        if self._gate.geometry_confirmed:
            hub = self._gate.representative_hub
            normal = self._gate.representative_normal
        else:
            hub = _finite_vector(observation.hub, 3)
            normal = _finite_vector(observation.normal, 3)
        hub = _finite_vector(hub, 3) if hub is not None else None
        normal = _finite_vector(normal, 3) if normal is not None else None
        result = MarkerArray()
        if hub is None:
            result.markers.extend(self._delete_marker(marker_id, stamp)
                                  for marker_id in range(4))
            self.marker_pub.publish(result)
            return

        # Yellow: current candidate; green: locked, approaching; red: true
        # has been sent to the climb FSM.  Grey means an unconfirmed rejected
        # geometric estimate, retained to make failures inspectable in RViz.
        if self._triggered:
            color = (1.0, 0.12, 0.08, 1.0)
            label = "STOP TRIGGERED"
        elif self._gate.geometry_confirmed:
            color = (0.10, 1.0, 0.25, 1.0)
            label = "HUB LOCKED / APPROACH"
        elif observation.candidate:
            color = (1.0, 0.78, 0.05, 1.0)
            label = "FRONTGEOMETRY CANDIDATE"
        else:
            color = (0.55, 0.55, 0.55, 0.55)
            label = "GEOMETRY REJECTED"

        sphere = self._marker(0, Marker.SPHERE, stamp)
        sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z = hub
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.85
        sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = color
        result.markers.append(sphere)

        if normal is not None and float(np.linalg.norm(normal)) > 1.0e-9:
            arrow = self._marker(1, Marker.ARROW, stamp)
            arrow.points = [Point(x=float(hub[0]), y=float(hub[1]), z=float(hub[2])),
                            Point(x=float(hub[0] + 3.0 * normal[0]),
                                  y=float(hub[1] + 3.0 * normal[1]),
                                  z=float(hub[2] + 3.0 * normal[2]))]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.12, 0.28, 0.34
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = color
            result.markers.append(arrow)
        else:
            result.markers.append(self._delete_marker(1, stamp))

        stop_plane = self._marker(2, Marker.CYLINDER, stamp)
        stop_plane.pose.position.x = float(hub[0])
        stop_plane.pose.position.y = float(hub[1])
        stop_plane.pose.position.z = float(hub[2] - self.args.stop_lead_m)
        stop_plane.scale.x = stop_plane.scale.y = 2.8
        stop_plane.scale.z = 0.10
        stop_plane.color.r, stop_plane.color.g, stop_plane.color.b = color[:3]
        stop_plane.color.a = 0.38
        result.markers.append(stop_plane)

        text = self._marker(3, Marker.TEXT_VIEW_FACING, stamp)
        text.pose.position.x = float(hub[0])
        text.pose.position.y = float(hub[1])
        text.pose.position.z = float(hub[2] + 1.0)
        text.scale.z = 0.55
        text.color.r, text.color.g, text.color.b, text.color.a = color
        text.text = "%s\nhub z=%.2f, uav z=%.2f, stop z=%.2f\n%s" % (
            label, hub[2], float(vehicle_position[2]),
            hub[2] - self.args.stop_lead_m, self._gate.last_reason)
        result.markers.append(text)
        self.marker_pub.publish(result)

    def _timer_callback(self, _event: rospy.timer.TimerEvent) -> None:
        if self._triggered or not self._process_lock.acquire(blocking=False):
            return
        try:
            with self._lock:
                fsm_state = self._fsm_state
                fsm_received = self._fsm_received
                clouds = tuple(self._clouds)
                odometry = tuple(self._odometry)
            if not fsm_received:
                self._gate.reset("waiting_for_fsm_state")
                self._publish_status("WAIT_INPUTS", extra={"missing": "fsm_state"})
                return
            if fsm_state != "TOWER_CLIMB":
                self._gate.reset("waiting_for_TOWER_CLIMB")
                self._publish_status("WAIT_TOWER_CLIMB", extra={"fsm_state": fsm_state})
                return
            if not clouds:
                self._publish_status("WAIT_INPUTS", extra={"missing": "cloud"})
                return
            if not odometry:
                self._publish_status("WAIT_INPUTS", extra={"missing": "odometry"})
                return
            stamp_s = clouds[-1].stamp_s
            now_s = float(rospy.Time.now().to_sec())
            if (math.isfinite(now_s) and now_s > 0.0 and
                    now_s - stamp_s > self.args.input_timeout_s):
                self._publish_status(
                    "WAIT_INPUTS",
                    extra={"missing": "fresh_cloud",
                           "cloud_age_s": round(now_s - stamp_s, 3)})
                return
            if stamp_s <= self._last_processed_stamp + 1.0e-6:
                return
            position = self._interpolate_position(odometry, stamp_s)
            if position is None:
                self._publish_status("WAIT_INPUTS", extra={"missing": "synchronized_odometry"})
                return
            window = [frame.points for frame in clouds
                      if stamp_s - self.args.window_s < frame.stamp_s <= stamp_s and len(frame.points)]
            points = (np.concatenate(window, axis=0) if window
                      else np.empty((0, 3), dtype=np.float64))
            update = SimpleNamespace(stamp_s=stamp_s, points=points, position=position,
                                     status="")
            observation = self._method.observe(update)
            self._last_processed_stamp = stamp_s
            self.candidate_pub.publish(Bool(data=bool(observation.candidate)))
            self._publish_geometry(observation)
            triggered = self._gate.update(observation, float(position[2]))
            if triggered:
                self._publish_confirmed_coarse_geometry(observation.stamp_s)
                self.stop_pub.publish(Bool(data=True))
                self.stop_position_pub.publish(Bool(data=True))
                self.confirmed_pub.publish(Bool(data=True))
                self._triggered = True
            self._publish_visualization(observation, position)
            state = ("STOP_LATCHED" if triggered else
                     "APPROACHING" if self._gate.geometry_confirmed else "DETECTING")
            self._publish_status(state, observation,
                                 {"vehicle_z": round(float(position[2]), 4),
                                  "fsm_state": fsm_state})
            if triggered:
                hub = self._gate.representative_hub
                rospy.logwarn("FrontGeometry climb stop latched: z=%.3f, estimated hub_z=%.3f",
                              position[2], hub[2])
        except Exception as error:
            rospy.logerr_throttle(1.0, "FrontGeometry stop update failed closed: %s", error)
            self._publish_status("error", extra={"error": type(error).__name__})
        finally:
            self._process_lock.release()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stop-topic", default="/wtb/climb/stop")
    parser.add_argument("--stop-position-topic", default="/wtb/climb/stop_at_position",
                        help="Latched Bool consumed by the tower profile filter.")
    parser.add_argument("--stop-lead-m", type=float, default=1.0,
                        help="Stop only once UAV z reaches estimated hub z minus this margin.")
    args = parser.parse_args()
    if args.stop_lead_m < 0.0:
        parser.error("--stop-lead-m must be non-negative")
    args.cloud_topic = CLOUD_TOPIC
    args.odom_topic = ODOM_TOPIC
    args.fsm_status_topic = FSM_STATUS_TOPIC
    args.status_topic = STATUS_TOPIC
    args.frame = MAP_FRAME
    args.rate = 10.0
    args.window_s = DEFAULT_CONFIG.window_s
    args.seed = 7
    args.no_proximity_gate = False
    args.confirmation_hold_s = 10.0
    args.input_timeout_s = 1.0
    return args


def main() -> int:
    args = parse_args()
    rospy.init_node("front_geometry_climb_stop")
    FrontGeometryClimbStopNode(args)
    rospy.loginfo("FrontGeometry stop node ready: cloud=%s odom=%s stop=%s",
                  args.cloud_topic, args.odom_topic, args.stop_topic)
    rospy.spin()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
