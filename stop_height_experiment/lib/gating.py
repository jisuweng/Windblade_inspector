"""Shared 4-of-5 confirmation and stop-event construction."""

from collections import deque
from typing import Deque, List, Optional, Tuple

import numpy as np

from .config import ExperimentConfig
from .models import BagDataset, Observation, StopEvent


def percentile(values, q):
    values = [float(value) for value in values if np.isfinite(value)]
    return float(np.percentile(values, q)) if values else float("nan")


class ConfirmationGate:
    """Latch the first causal observation satisfying the common stop rule."""

    def __init__(self, config: ExperimentConfig, requires_hub: bool):
        self.config = config
        self.requires_hub = bool(requires_hub)
        self.history: Deque[Observation] = deque(maxlen=config.vote_window)
        self.latched = False
        self.trigger_observation: Optional[Observation] = None
        self.representative_hub = np.full(3, np.nan, dtype=np.float64)
        self.representative_normal = np.full(3, np.nan, dtype=np.float64)

    @staticmethod
    def _median_vector(observations: List[Observation], attribute: str) -> np.ndarray:
        values = []
        for observation in observations:
            value = np.asarray(getattr(observation, attribute), dtype=np.float64)
            if value.shape == (3,) and np.all(np.isfinite(value)):
                values.append(value)
        return np.median(np.asarray(values), axis=0) if values else np.full(3, np.nan)

    def update(self, observation: Observation) -> bool:
        if self.latched:
            return True
        self.history.append(observation)
        if len(self.history) < self.config.vote_window:
            return False
        positives = [item for item in self.history if item.candidate]
        if len(positives) < self.config.vote_required:
            return False

        finite_hubs = [item for item in positives if item.finite_hub()]
        if self.requires_hub:
            if len(finite_hubs) < self.config.vote_required:
                return False
            heights = np.asarray([item.hub[2] for item in finite_hubs], dtype=np.float64)
            median = float(np.median(heights))
            mad = float(np.median(np.abs(heights - median)))
            if mad > self.config.hub_mad_limit_m:
                return False

        self.latched = True
        self.trigger_observation = observation
        self.representative_hub = self._median_vector(positives, "hub")
        normal = self._median_vector(positives, "normal")
        norm = float(np.linalg.norm(normal))
        self.representative_normal = normal / norm if norm > 1.0e-9 else normal
        return True


def classify_height_error(error_m: float, pass_band_m: float) -> str:
    if not np.isfinite(error_m):
        return "INVALID_INPUT"
    if abs(error_m) <= abs(pass_band_m):
        return "PASS_IN_BAND"
    return "EARLY_TRIGGER" if error_m < 0.0 else "LATE_TRIGGER"


def build_stop_event(
        dataset: BagDataset,
        method: str,
        seed: int,
        observations: List[Observation],
        gate: ConfirmationGate,
        config: ExperimentConfig,
        failure_status: Optional[str] = None,
        failure_reason: str = "") -> StopEvent:
    runtimes = [item.runtime_ms for item in observations]
    runtime_median = percentile(runtimes, 50)
    runtime_p95 = percentile(runtimes, 95)
    truth = np.asarray(dataset.hub_truth_map, dtype=np.float64)

    if failure_status is not None:
        return StopEvent(
            bag_id=dataset.bag_id, method=method, seed=seed,
            triggered=False, status=failure_status,
            hub_truth=tuple(truth), runtime_median_ms=runtime_median,
            runtime_p95_ms=runtime_p95, updates=len(observations),
            reason=failure_reason)

    if not gate.latched or gate.trigger_observation is None:
        return StopEvent(
            bag_id=dataset.bag_id, method=method, seed=seed,
            triggered=False, status="NO_TRIGGER", hub_truth=tuple(truth),
            runtime_median_ms=runtime_median, runtime_p95_ms=runtime_p95,
            updates=len(observations), reason="common confirmation gate never latched")

    stamp = float(gate.trigger_observation.stamp_s)
    position = dataset.odom.position_at(stamp)
    if position is None or not np.all(np.isfinite(truth)):
        return StopEvent(
            bag_id=dataset.bag_id, method=method, seed=seed,
            triggered=False, status="INVALID_INPUT", trigger_stamp_s=stamp,
            hub_truth=tuple(truth), runtime_median_ms=runtime_median,
            runtime_p95_ms=runtime_p95, updates=len(observations),
            reason="cannot interpolate odometry or Hub truth at trigger")

    error = float(position[2] - truth[2])
    delta = position - truth
    hub_estimate = np.asarray(gate.representative_hub, dtype=np.float64)
    estimated_error = (float(hub_estimate[2] - truth[2])
                       if np.all(np.isfinite(hub_estimate)) else float("nan"))
    return StopEvent(
        bag_id=dataset.bag_id,
        method=method,
        seed=seed,
        triggered=True,
        status=classify_height_error(error, config.pass_band_m),
        trigger_stamp_s=stamp,
        trigger_position=tuple(float(value) for value in position),
        hub_truth=tuple(float(value) for value in truth),
        estimated_hub=tuple(float(value) for value in hub_estimate),
        signed_height_error_m=error,
        absolute_height_error_m=abs(error),
        horizontal_distance_m=float(np.linalg.norm(delta[:2])),
        distance_3d_m=float(np.linalg.norm(delta)),
        estimated_hub_height_error_m=estimated_error,
        runtime_median_ms=runtime_median,
        runtime_p95_ms=runtime_p95,
        updates=len(observations),
        reason=gate.trigger_observation.reason)


METHODS_REQUIRING_HUB = {
    "Cluster4", "FrontGeometry", "M1Map", "M4BlindSeed", "M5Map",
    "RGBYDepth", "LateFusion",
}


def method_requires_hub(method: str) -> bool:
    return method in METHODS_REQUIRING_HUB
