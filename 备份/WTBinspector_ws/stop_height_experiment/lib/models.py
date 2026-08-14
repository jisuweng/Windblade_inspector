"""Small dependency-light data types shared by the offline benchmark."""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


NAN_VECTOR3 = (float("nan"), float("nan"), float("nan"))


@dataclass
class Observation:
    """One causal method observation at a 10 Hz experiment update."""

    stamp_s: float
    candidate: bool
    confidence: float
    hub: Tuple[float, float, float] = NAN_VECTOR3
    normal: Tuple[float, float, float] = NAN_VECTOR3
    reason: str = ""
    runtime_ms: float = 0.0
    seed: int = 0

    def finite_hub(self) -> bool:
        return bool(np.all(np.isfinite(np.asarray(self.hub, dtype=np.float64))))

    def finite_normal(self) -> bool:
        return bool(np.all(np.isfinite(np.asarray(self.normal, dtype=np.float64))))

    def as_row(self, bag_id: str, method: str) -> Dict[str, object]:
        return {
            "bag": bag_id,
            "method": method,
            "seed": int(self.seed),
            "stamp_s": float(self.stamp_s),
            "candidate": int(bool(self.candidate)),
            "confidence": float(self.confidence),
            "hub_x": float(self.hub[0]),
            "hub_y": float(self.hub[1]),
            "hub_z": float(self.hub[2]),
            "normal_x": float(self.normal[0]),
            "normal_y": float(self.normal[1]),
            "normal_z": float(self.normal[2]),
            "reason": str(self.reason),
            "runtime_ms": float(self.runtime_ms),
        }


@dataclass
class StopEvent:
    """Latched stop result for one bag, method and random seed."""

    bag_id: str
    method: str
    seed: int
    triggered: bool
    status: str
    trigger_stamp_s: float = float("nan")
    trigger_position: Tuple[float, float, float] = NAN_VECTOR3
    hub_truth: Tuple[float, float, float] = NAN_VECTOR3
    estimated_hub: Tuple[float, float, float] = NAN_VECTOR3
    signed_height_error_m: float = float("nan")
    absolute_height_error_m: float = float("nan")
    horizontal_distance_m: float = float("nan")
    distance_3d_m: float = float("nan")
    estimated_hub_height_error_m: float = float("nan")
    runtime_median_ms: float = float("nan")
    runtime_p95_ms: float = float("nan")
    updates: int = 0
    reason: str = ""

    def as_row(self) -> Dict[str, object]:
        return {
            "bag": self.bag_id,
            "method": self.method,
            "seed": int(self.seed),
            "triggered": int(bool(self.triggered)),
            "status": self.status,
            "trigger_stamp_s": self.trigger_stamp_s,
            "trigger_x": self.trigger_position[0],
            "trigger_y": self.trigger_position[1],
            "trigger_z": self.trigger_position[2],
            "hub_truth_x": self.hub_truth[0],
            "hub_truth_y": self.hub_truth[1],
            "hub_truth_z": self.hub_truth[2],
            "estimated_hub_x": self.estimated_hub[0],
            "estimated_hub_y": self.estimated_hub[1],
            "estimated_hub_z": self.estimated_hub[2],
            "signed_height_error_m": self.signed_height_error_m,
            "absolute_height_error_m": self.absolute_height_error_m,
            "horizontal_distance_m": self.horizontal_distance_m,
            "distance_3d_m": self.distance_3d_m,
            "estimated_hub_height_error_m": self.estimated_hub_height_error_m,
            "runtime_median_ms": self.runtime_median_ms,
            "runtime_p95_ms": self.runtime_p95_ms,
            "updates": int(self.updates),
            "reason": self.reason,
        }


@dataclass
class CloudFrame:
    stamp_s: float
    points: np.ndarray
    frame_id: str = "map"


@dataclass
class OdomSeries:
    stamps_s: np.ndarray
    positions: np.ndarray
    quaternions_xyzw: np.ndarray

    def position_at(self, stamp_s: float) -> Optional[np.ndarray]:
        if len(self.stamps_s) == 0 or stamp_s < self.stamps_s[0] or stamp_s > self.stamps_s[-1]:
            return None
        result = np.empty(3, dtype=np.float64)
        for axis in range(3):
            result[axis] = np.interp(stamp_s, self.stamps_s, self.positions[:, axis])
        return result

    def quaternion_at(self, stamp_s: float) -> Optional[np.ndarray]:
        if len(self.stamps_s) == 0 or stamp_s < self.stamps_s[0] or stamp_s > self.stamps_s[-1]:
            return None
        index = int(np.searchsorted(self.stamps_s, stamp_s, side="left"))
        if index <= 0:
            return self.quaternions_xyzw[0].copy()
        if index >= len(self.stamps_s):
            return self.quaternions_xyzw[-1].copy()
        before, after = index - 1, index
        span = self.stamps_s[after] - self.stamps_s[before]
        alpha = 0.0 if span <= 1.0e-12 else (stamp_s - self.stamps_s[before]) / span
        first = self.quaternions_xyzw[before]
        second = self.quaternions_xyzw[after].copy()
        if float(np.dot(first, second)) < 0.0:
            second = -second
        value = (1.0 - alpha) * first + alpha * second
        norm = float(np.linalg.norm(value))
        return value / norm if norm > 1.0e-12 else first.copy()


@dataclass
class CameraModel:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    frame_id: str = "camera_link"


@dataclass
class VisionObservation:
    stamp_s: float
    candidate: bool
    confidence: float
    hub_pixel: Tuple[float, float] = (float("nan"), float("nan"))
    hub: Tuple[float, float, float] = NAN_VECTOR3
    normal: Tuple[float, float, float] = NAN_VECTOR3
    valid_arm_count: int = 0
    depth_support_count: int = 0
    processing_ms: float = 0.0
    reason: str = ""


@dataclass
class BagDataset:
    path: str
    bag_id: str
    start_s: float
    end_s: float
    topic_types: Dict[str, str]
    clouds: List[CloudFrame]
    odom: OdomSeries
    tower_status: List[Tuple[float, str]]
    camera: Optional[CameraModel]
    vision: List[VisionObservation]
    hub_truth_map: Tuple[float, float, float]
    actual_angle_deg: float
    angle_velocity_deg_s: float
    expected_angle_deg: Optional[float]
    validation_errors: List[str] = field(default_factory=list)
    validation_warnings: List[str] = field(default_factory=list)

    @property
    def valid(self) -> bool:
        return not self.validation_errors

    def window_points(self, stamp_s: float, window_s: float = 1.0) -> np.ndarray:
        selected = [frame.points for frame in self.clouds
                    if stamp_s - window_s < frame.stamp_s <= stamp_s and len(frame.points)]
        return np.concatenate(selected, axis=0) if selected else np.empty((0, 3), dtype=np.float64)


def finite_vector(values: Sequence[float], length: int = 3) -> bool:
    array = np.asarray(values, dtype=np.float64)
    return bool(array.shape == (length,) and np.all(np.isfinite(array)))
