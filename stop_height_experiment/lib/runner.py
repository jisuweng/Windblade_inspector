"""Causal 10 Hz replay runner for the five-bag stop-height benchmark."""

from __future__ import annotations

import bisect
import importlib
import random
import signal
import threading
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from .config import DEFAULT_CONFIG, METHOD_NAMES, SEEDS, ExperimentConfig
from .data import bag_manifest_row, load_core_dataset
from .gating import ConfirmationGate, build_stop_event, method_requires_hub
from .models import (BagDataset, CameraModel, CloudFrame, NAN_VECTOR3,
                     Observation, OdomSeries, StopEvent, VisionObservation)


@dataclass(frozen=True)
class DetectionDatasetView:
    """Truth-free, read-only-enough bag view supplied to detector factories.

    The type intentionally has no bag path, model/joint data, expected angle or
    Hub truth.  Detectors can use the convenience accessors to select only data
    at or before their current 10 Hz update stamp.
    """

    start_s: float
    end_s: float
    clouds: Tuple[CloudFrame, ...]
    odom: OdomSeries
    tower_status: Tuple[Tuple[float, str], ...]
    camera: Optional[CameraModel]
    vision: Tuple[VisionObservation, ...]
    window_s: float

    def window_points(self, stamp_s: float, window_s: Optional[float] = None) -> np.ndarray:
        duration = self.window_s if window_s is None else float(window_s)
        if duration < 0.0 or duration > self.window_s + 1.0e-12:
            raise ValueError("detector requested a cloud window outside the frozen causal limit")
        selected = [frame.points for frame in self.clouds
                    if stamp_s - duration < frame.stamp_s <= stamp_s and len(frame.points)]
        return (np.concatenate(selected, axis=0)
                if selected else np.empty((0, 3), dtype=np.float64))

    def position_at(self, stamp_s: float) -> Optional[np.ndarray]:
        return self.odom.position_at(float(stamp_s))

    def quaternion_at(self, stamp_s: float) -> Optional[np.ndarray]:
        return self.odom.quaternion_at(float(stamp_s))

    def status_at(self, stamp_s: float) -> str:
        stamps = [item[0] for item in self.tower_status]
        index = bisect.bisect_right(stamps, float(stamp_s)) - 1
        return self.tower_status[index][1] if index >= 0 else ""

    def vision_at(self, stamp_s: float, max_age_s: float = 0.20
                  ) -> Optional[VisionObservation]:
        stamps = [item.stamp_s for item in self.vision]
        index = bisect.bisect_right(stamps, float(stamp_s)) - 1
        if index < 0 or stamp_s - stamps[index] > max(0.0, float(max_age_s)):
            return None
        return self.vision[index]


FORBIDDEN_DETECTOR_ATTRIBUTES = (
    "hub_truth_map", "path", "bag_id", "topic_types", "actual_angle_deg",
    "expected_angle_deg", "validation_errors", "validation_warnings",
)


def detection_view(dataset: BagDataset, config: ExperimentConfig) -> DetectionDatasetView:
    view = DetectionDatasetView(
        start_s=float(dataset.start_s),
        end_s=float(dataset.end_s),
        clouds=tuple(dataset.clouds),
        odom=dataset.odom,
        tower_status=tuple(dataset.tower_status),
        camera=dataset.camera,
        vision=tuple(dataset.vision),
        window_s=float(config.window_s),
    )
    if any(hasattr(view, attribute) for attribute in FORBIDDEN_DETECTOR_ATTRIBUTES):
        raise RuntimeError("detector view unexpectedly exposes evaluator truth")
    return view


class TowerTransitionMethod:
    """Recorded tower-profile baseline; positive while TOWER_FROZEN is active."""

    def __init__(self, view: DetectionDatasetView, config: ExperimentConfig, seed: int):
        del config
        self.view = view
        self.seed = int(seed)

    def observe(self, stamp_s: float) -> Observation:
        beginning = time.perf_counter()
        status = self.view.status_at(stamp_s)
        frozen = status.startswith("TOWER_FROZEN")
        return Observation(
            stamp_s=float(stamp_s),
            candidate=frozen,
            confidence=1.0 if frozen else 0.0,
            reason=("tower profile is TOWER_FROZEN" if frozen
                    else (status.split(":", 1)[0] if status else "no tower status yet")),
            runtime_ms=(time.perf_counter() - beginning) * 1000.0,
            seed=self.seed,
        )


@dataclass(frozen=True)
class _VisionUpdate:
    stamp_s: float
    vision: Optional[VisionObservation]


class _RGBYDepthReplayMethod:
    """Adapter from precomputed causal vision observations to 10 Hz stamps."""

    def __init__(self, view: DetectionDatasetView, config: ExperimentConfig, seed: int):
        from .vision import RGBYDepthMethod

        self.view = view
        self.maximum_age = max(config.update_period_s + config.rgb_depth_sync_s,
                               config.fusion_sync_s)
        self.detector = RGBYDepthMethod(seed=int(seed))

    def observe(self, stamp_s: float) -> Observation:
        vision = self.view.vision_at(stamp_s, self.maximum_age)
        return self.detector.observe(_VisionUpdate(float(stamp_s), vision))


MethodFactory = Callable[[DetectionDatasetView, ExperimentConfig, int], object]
_REGISTERED_FACTORIES: Dict[str, MethodFactory] = {
    "TowerTransition": lambda view, config, seed: TowerTransitionMethod(view, config, seed),
    "RGBYDepth": lambda view, config, seed: _RGBYDepthReplayMethod(view, config, seed),
}


def register_method_factory(name: str, factory: MethodFactory) -> None:
    """Register an explicit method builder, primarily for tests/extensions."""

    if name not in METHOD_NAMES:
        raise KeyError("unknown frozen benchmark method %r" % name)
    _REGISTERED_FACTORIES[name] = factory


def _try_external_factory(name: str, view: DetectionDatasetView,
                          config: ExperimentConfig, seed: int) -> object:
    candidates = (
        ("stop_height_experiment.lib.point_methods", "build_point_method"),
        ("stop_height_experiment.lib.vision_methods", "build_vision_method"),
        ("stop_height_experiment.lib.vision", "build_vision_method"),
        ("stop_height_experiment.lib.methods", "build_method"),
    )
    failures = []
    for module_name, function_name in candidates:
        try:
            module = importlib.import_module(module_name)
        except ImportError as exc:
            failures.append("%s unavailable: %s" % (module_name, exc))
            continue
        builder = getattr(module, function_name, None)
        if builder is None:
            failures.append("%s lacks %s" % (module_name, function_name))
            continue
        try:
            return builder(name, view, config, int(seed))
        except (KeyError, ValueError, NotImplementedError) as exc:
            failures.append("%s rejected %s: %s" % (module_name, name, exc))
    raise KeyError("no detector factory accepted %s (%s)" % (name, "; ".join(failures)))


def build_method(name: str, view: DetectionDatasetView,
                 config: ExperimentConfig, seed: int) -> object:
    factory = _REGISTERED_FACTORIES.get(name)
    return factory(view, config, int(seed)) if factory else _try_external_factory(
        name, view, config, int(seed))


class _TrialTimeout(RuntimeError):
    pass


class _AlarmDeadline:
    """Interrupt a long detector call on Unix, with a safe thread fallback."""

    def __init__(self, seconds: float):
        self.seconds = max(0.0, float(seconds))
        self.enabled = (self.seconds > 0.0 and
                        threading.current_thread() is threading.main_thread() and
                        hasattr(signal, "setitimer"))
        self.previous_handler = None
        self.previous_timer = None

    @staticmethod
    def _raise_timeout(_signum, _frame):
        raise _TrialTimeout("trial wall-time deadline exceeded")

    def __enter__(self):
        if self.enabled:
            self.previous_handler = signal.getsignal(signal.SIGALRM)
            signal.signal(signal.SIGALRM, self._raise_timeout)
            self.previous_timer = signal.setitimer(signal.ITIMER_REAL, self.seconds)
        return self

    def __exit__(self, _kind, _value, _traceback):
        if self.enabled:
            signal.setitimer(signal.ITIMER_REAL, 0.0)
            signal.signal(signal.SIGALRM, self.previous_handler)
            if self.previous_timer and self.previous_timer[0] > 0.0:
                signal.setitimer(signal.ITIMER_REAL, *self.previous_timer)
        return False


def update_stamps(dataset: BagDataset, config: ExperimentConfig) -> np.ndarray:
    """Construct the single frozen 10 Hz grid after the five-second burn-in."""

    if len(dataset.odom.stamps_s) == 0:
        return np.empty(0, dtype=np.float64)
    beginning = max(float(dataset.start_s) + float(config.burn_in_s),
                    float(dataset.odom.stamps_s[0]))
    ending = min(float(dataset.end_s), float(dataset.odom.stamps_s[-1]))
    if ending < beginning or config.update_period_s <= 0.0:
        return np.empty(0, dtype=np.float64)
    count = int(math_floor_with_tolerance(
        (ending - beginning) / float(config.update_period_s))) + 1
    return beginning + np.arange(count, dtype=np.float64) * float(config.update_period_s)


def math_floor_with_tolerance(value: float) -> int:
    """Stable floor for values one floating-point ulp below an integer."""

    nearest = round(float(value))
    return int(nearest if abs(value - nearest) <= 1.0e-9 else np.floor(value))


def _normalise_observation(value: object, stamp_s: float, seed: int,
                           measured_runtime_ms: float) -> Observation:
    if not isinstance(value, Observation):
        raise TypeError("method.observe must return Observation")
    if not np.isfinite(value.stamp_s) or abs(float(value.stamp_s) - stamp_s) > 1.0e-6:
        raise ValueError("method returned an observation at a non-update timestamp")
    if not np.isfinite(value.confidence):
        raise ValueError("method returned a non-finite confidence")
    value.seed = int(seed)
    if not np.isfinite(value.runtime_ms) or value.runtime_ms <= 0.0:
        value.runtime_ms = float(measured_runtime_ms)
    return value


def run_trial(dataset: BagDataset, method_name: str, seed: int,
              config: ExperimentConfig = DEFAULT_CONFIG,
              factory: Optional[MethodFactory] = None,
              timeout_s: Optional[float] = None
              ) -> Tuple[StopEvent, List[Observation]]:
    """Run one freshly-instantiated causal method trial."""

    if method_name not in METHOD_NAMES:
        raise KeyError("unknown benchmark method %r" % method_name)
    timeout = config.trial_timeout_s if timeout_s is None else float(timeout_s)
    if not dataset.valid:
        event = StopEvent(
            bag_id=dataset.bag_id, method=method_name, seed=int(seed),
            triggered=False, status="INVALID_INPUT",
            hub_truth=dataset.hub_truth_map,
            reason=" | ".join(dataset.validation_errors) or "invalid bag dataset",
        )
        return event, []

    view = detection_view(dataset, config)
    random.seed(int(seed))
    np.random.seed(int(seed))
    beginning = time.perf_counter()
    try:
        # Construction occurs inside every trial; no method state can leak
        # across seeds, methods or bags.
        with _AlarmDeadline(timeout):
            detector = (factory(view, config, int(seed)) if factory is not None
                        else build_method(method_name, view, config, int(seed)))
    except _TrialTimeout as exc:
        event = StopEvent(
            bag_id=dataset.bag_id, method=method_name, seed=int(seed),
            triggered=False, status="PROCESS_TIMEOUT",
            hub_truth=dataset.hub_truth_map, reason=str(exc),
        )
        return event, []
    except Exception as exc:  # Preserve the required event row on setup failure.
        event = StopEvent(
            bag_id=dataset.bag_id, method=method_name, seed=int(seed),
            triggered=False, status="INVALID_INPUT",
            hub_truth=dataset.hub_truth_map,
            reason="method construction failed: %s: %s" % (type(exc).__name__, exc),
        )
        return event, []

    observe = getattr(detector, "observe", None)
    if not callable(observe):
        event = StopEvent(
            bag_id=dataset.bag_id, method=method_name, seed=int(seed),
            triggered=False, status="INVALID_INPUT",
            hub_truth=dataset.hub_truth_map,
            reason="method object has no callable observe(stamp_s)",
        )
        return event, []

    observations: List[Observation] = []
    gate = ConfirmationGate(config, method_requires_hub(method_name))
    failure_status = None
    failure_reason = ""
    try:
        remaining = max(0.0, timeout - (time.perf_counter() - beginning)) if timeout > 0.0 else 0.0
        if timeout > 0.0 and remaining <= 0.0:
            raise _TrialTimeout("trial wall-time deadline exceeded")
        with _AlarmDeadline(remaining):
            for stamp_s in update_stamps(dataset, config):
                if timeout > 0.0 and time.perf_counter() - beginning > timeout:
                    raise _TrialTimeout("trial wall-time deadline exceeded")
                call_start = time.perf_counter()
                value = observe(float(stamp_s))
                observation = _normalise_observation(
                    value, float(stamp_s), int(seed),
                    (time.perf_counter() - call_start) * 1000.0)
                observations.append(observation)
                if gate.update(observation):
                    # Causal latch: no post-trigger observation is ever invoked.
                    break
    except _TrialTimeout as exc:
        failure_status, failure_reason = "PROCESS_TIMEOUT", str(exc)
    except Exception as exc:
        failure_status = "INVALID_INPUT"
        failure_reason = "method execution failed: %s: %s" % (type(exc).__name__, exc)

    event = build_stop_event(
        dataset, method_name, int(seed), observations, gate, config,
        failure_status=failure_status, failure_reason=failure_reason)
    return event, observations


def _invalid_dataset(path: object, reason: str) -> BagDataset:
    empty_odom = OdomSeries(
        np.empty(0, dtype=np.float64), np.empty((0, 3), dtype=np.float64),
        np.empty((0, 4), dtype=np.float64))
    bag_path = Path(path).resolve()
    return BagDataset(
        path=str(bag_path), bag_id=bag_path.name,
        start_s=float("nan"), end_s=float("nan"), topic_types={}, clouds=[],
        odom=empty_odom, tower_status=[], camera=None, vision=[],
        hub_truth_map=NAN_VECTOR3, actual_angle_deg=float("nan"),
        angle_velocity_deg_s=float("nan"), expected_angle_deg=None,
        validation_errors=[reason])


def _maybe_prepare_vision(dataset: BagDataset, config: ExperimentConfig,
                          selected_methods: Sequence[str]) -> None:
    if not any(name in ("RGBYDepth", "LateFusion") for name in selected_methods):
        return
    modules_and_names = (
        ("stop_height_experiment.lib.vision_methods", "prepare_vision_observations"),
        ("stop_height_experiment.lib.vision", "precompute_vision_observations"),
    )
    for module_name, function_name in modules_and_names:
        try:
            module = importlib.import_module(module_name)
        except ImportError:
            continue
        prepare = getattr(module, function_name, None)
        if not callable(prepare):
            continue
        # This trusted preprocessing boundary may open RGB/depth topics.  The
        # resulting detector view still receives no path or truth fields.
        if function_name == "precompute_vision_observations":
            if dataset.camera is None:
                return
            dataset.vision = list(prepare(
                dataset.path, dataset.camera, dataset.odom,
                start_s=dataset.start_s + config.burn_in_s))
        else:
            dataset.vision = list(prepare(dataset.path, config, dataset.camera))
        dataset.vision.sort(key=lambda item: item.stamp_s)
        return


BagRunResult = Tuple[Dict[str, object], List[StopEvent], List[Dict[str, object]]]


def _failed_bag_result(path: object, reason: str,
                       method_names: Sequence[str], seeds: Sequence[int],
                       config: ExperimentConfig) -> BagRunResult:
    """Create a complete, ordered failure matrix for one unusable bag."""

    dataset = _invalid_dataset(path, reason)
    events = []
    for method_name in method_names:
        for seed in seeds:
            event, _observations = run_trial(
                dataset, method_name, int(seed), config)
            events.append(event)
    return bag_manifest_row(dataset, config), events, []


def _run_single_bag(path: object, method_names: Sequence[str],
                    seeds: Sequence[int], config: ExperimentConfig,
                    timeout_s: Optional[float],
                    factories: Mapping[str, MethodFactory]) -> BagRunResult:
    """Load and execute one complete bag while preserving method/seed order."""

    try:
        dataset = load_core_dataset(path, config, load_vision=False)
    except Exception as exc:
        dataset = _invalid_dataset(
            path, "bag loading failed: %s: %s" % (type(exc).__name__, exc))
    if dataset.valid:
        try:
            _maybe_prepare_vision(dataset, config, method_names)
        except Exception as exc:
            # Visual preprocessing is isolated from point/status methods;
            # its detectors will fail closed on the empty vision stream.
            dataset.validation_warnings.append(
                "vision preprocessing failed: %s: %s" %
                (type(exc).__name__, exc))

    events: List[StopEvent] = []
    timeline_rows: List[Dict[str, object]] = []
    for method_name in method_names:
        factory = factories.get(method_name)
        for seed in seeds:
            event, observations = run_trial(
                dataset, method_name, int(seed), config,
                factory=factory, timeout_s=timeout_s)
            events.append(event)
            timeline_rows.extend(
                observation.as_row(dataset.bag_id, method_name)
                for observation in observations)
    return bag_manifest_row(dataset, config), events, timeline_rows


def _run_single_bag_worker(task: Tuple[object, Tuple[str, ...], Tuple[int, ...],
                                       ExperimentConfig, Optional[float]]) -> BagRunResult:
    """Pickle-safe ProcessPool entry point; custom factories are forbidden."""

    path, method_names, seeds, config, timeout_s = task
    return _run_single_bag(
        path, method_names, seeds, config, timeout_s, factories={})


def run_benchmark(bag_paths: Sequence[object],
                  method_names: Sequence[str] = METHOD_NAMES,
                  seeds: Sequence[int] = SEEDS,
                  config: ExperimentConfig = DEFAULT_CONFIG,
                  timeout_s: Optional[float] = None,
                  factories: Optional[Mapping[str, MethodFactory]] = None,
                  workers: int = 1,
                  ) -> Tuple[List[Dict[str, object]], List[StopEvent],
                             List[Dict[str, object]]]:
    """Run the matrix sequentially or in independent per-bag processes.

    Results are flattened strictly in input-bag, method and seed order,
    regardless of worker completion order.  Custom factories remain a
    sequential-only testing extension because arbitrary callables need not be
    pickleable or importable in a spawned child process.
    """

    unknown = sorted(set(method_names) - set(METHOD_NAMES))
    if unknown:
        raise KeyError("unknown benchmark methods: %s" % ", ".join(unknown))
    workers = int(workers)
    if workers < 1:
        raise ValueError("workers must be at least 1")
    manifest_rows: List[Dict[str, object]] = []
    events: List[StopEvent] = []
    timeline_rows: List[Dict[str, object]] = []
    factories = factories or {}
    if workers > 1 and factories:
        raise ValueError("custom method factories require workers=1")

    paths = tuple(bag_paths)
    methods = tuple(str(name) for name in method_names)
    seed_values = tuple(int(seed) for seed in seeds)

    if workers == 1:
        bag_results = [
            _run_single_bag(path, methods, seed_values, config, timeout_s, factories)
            for path in paths
        ]
    else:
        tasks = [
            (path, methods, seed_values, config, timeout_s)
            for path in paths
        ]
        bag_results: List[Optional[BagRunResult]] = [None] * len(tasks)
        try:
            with ProcessPoolExecutor(max_workers=workers) as executor:
                futures = [executor.submit(_run_single_bag_worker, task)
                           for task in tasks]
                # Consume in submission order, not completion order.  This is
                # the stable ordering contract of events.csv/timelines.csv.
                for index, (path, future) in enumerate(zip(paths, futures)):
                    try:
                        bag_results[index] = future.result()
                    except Exception as exc:
                        bag_results[index] = _failed_bag_result(
                            path,
                            "bag worker failed: %s: %s" %
                            (type(exc).__name__, exc),
                            methods, seed_values, config)
        except Exception as exc:
            # Executor construction/submission/teardown failures must not
            # remove event rows for bags whose result was not collected.
            for index, path in enumerate(paths):
                if bag_results[index] is None:
                    bag_results[index] = _failed_bag_result(
                        path,
                        "process pool failed: %s: %s" %
                        (type(exc).__name__, exc),
                        methods, seed_values, config)

    for result in bag_results:
        if result is None:  # Defensive accounting guard; normally unreachable.
            raise RuntimeError("bag worker returned no result")
        manifest, bag_events, bag_timelines = result
        manifest_rows.append(manifest)
        events.extend(bag_events)
        timeline_rows.extend(bag_timelines)

    expected_count = len(paths) * len(methods) * len(seed_values)
    if len(events) != expected_count:
        raise RuntimeError("event accounting error: got %d, expected %d" %
                           (len(events), expected_count))
    return manifest_rows, events, timeline_rows


__all__ = [
    "DetectionDatasetView", "TowerTransitionMethod", "MethodFactory",
    "detection_view", "register_method_factory", "build_method",
    "update_stamps", "run_trial", "run_benchmark",
]
