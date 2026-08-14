"""Causal, map-frame point-cloud methods for the stop-height benchmark.

The implementations in this module deliberately do not import ROS and never
look up a turbine transform.  In particular, the origin of ``map`` is not a
hub prior.  Every hub returned by a geometry method is inferred from the
current one-second point-cloud window.

Public entry point::

    method = build_point_method(name, detection_view, config, seed)
    observation = method.observe(stamp_s)

``detection_view`` is the runner's truth-free view.  The adapter below copies
only clouds, odometry and tower status, then constructs a one-second causal
update for each timestamp.  A method therefore never retains a bag dataset,
path, joint state, model transform or evaluation truth.  Direct
``observe(causal_update)`` calls are also supported for unit tests.
"""

from __future__ import division

import itertools
import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import networkx as nx
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from .config import DEFAULT_CONFIG, ExperimentConfig
from .models import NAN_VECTOR3, Observation


_EPS = 1.0e-9


def _unit(vector: np.ndarray) -> np.ndarray:
    vector = np.asarray(vector, dtype=np.float64)
    norm = float(np.linalg.norm(vector))
    return vector / norm if norm > _EPS else np.zeros_like(vector)


def _clamp(value: float, lower: float = 0.0, upper: float = 1.0) -> float:
    return float(min(upper, max(lower, value)))


def _angle_deg(first: np.ndarray, second: np.ndarray) -> float:
    a, b = _unit(first), _unit(second)
    if not np.any(a) or not np.any(b):
        return 180.0
    return math.degrees(math.acos(float(np.clip(np.dot(a, b), -1.0, 1.0))))


def _as_vector3(values: np.ndarray) -> Tuple[float, float, float]:
    array = np.asarray(values, dtype=np.float64).reshape(3)
    return tuple(float(value) for value in array)


def _canonical_sign(vector: np.ndarray) -> np.ndarray:
    """Choose a reproducible sign for an eigenvector."""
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
    # Anchor the grid to the observed cloud bounds.  Besides improving numeric
    # conditioning for large map coordinates, this keeps voxelisation
    # translation-equivariant and avoids even an incidental map-origin prior.
    origin = np.min(points, axis=0)
    keys = np.floor((points - origin) / float(size)).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    count = int(inverse.max()) + 1
    sums = np.zeros((count, points.shape[1]), dtype=np.float64)
    np.add.at(sums, inverse, points)
    counts = np.bincount(inverse, minlength=count)
    return sums / counts[:, None]


def _geometric_median(points: np.ndarray) -> np.ndarray:
    """Small deterministic Weiszfeld solver used as a no-prior centre seed."""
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


@dataclass
class _PointUpdate:
    stamp_s: float
    points: np.ndarray
    position: Optional[np.ndarray]
    status: str


@dataclass
class _BoundInputs:
    """The only fields copied from a runner DetectionDatasetView."""

    clouds: Sequence[object]
    odom: Optional[object]
    tower_status: Sequence[Tuple[float, str]]

    @classmethod
    def from_view(cls, view: object) -> "_BoundInputs":
        return cls(clouds=tuple(getattr(view, "clouds", ()) or ()),
                   odom=getattr(view, "odom", None),
                   tower_status=tuple(getattr(view, "tower_status", ()) or ()))

    def update_at(self, stamp_s: float, window_s: float) -> _PointUpdate:
        arrays = [np.asarray(frame.points, dtype=np.float64)
                  for frame in self.clouds
                  if stamp_s - window_s < float(frame.stamp_s) <= stamp_s
                  and len(frame.points)]
        points = (np.concatenate(arrays, axis=0) if arrays
                  else np.empty((0, 3), dtype=np.float64))
        position = None
        if self.odom is not None and hasattr(self.odom, "position_at"):
            value = self.odom.position_at(float(stamp_s))
            if value is not None:
                array = np.asarray(value, dtype=np.float64)
                if array.shape == (3,) and np.all(np.isfinite(array)):
                    position = array
        past_status = [(float(stamp), str(status))
                       for stamp, status in self.tower_status
                       if float(stamp) <= stamp_s]
        status = max(past_status, key=lambda item: item[0])[1] if past_status else ""
        return _PointUpdate(float(stamp_s), points, position, status)


@dataclass
class _Plane:
    center: np.ndarray
    basis: np.ndarray
    normal: np.ndarray
    points: np.ndarray
    uv: np.ndarray
    inlier_fraction: float


@dataclass
class _Geometry:
    candidate: bool = False
    confidence: float = 0.0
    hub: np.ndarray = field(default_factory=lambda: np.full(3, np.nan))
    normal: np.ndarray = field(default_factory=lambda: np.full(3, np.nan))
    reason: str = "no geometry"
    plane: Optional[_Plane] = None
    hub_uv: np.ndarray = field(default_factory=lambda: np.full(2, np.nan))
    directions_uv: np.ndarray = field(default_factory=lambda: np.empty((0, 2)))
    branch_lengths: np.ndarray = field(default_factory=lambda: np.empty(0))


def _orient_normal(normal: np.ndarray, hub: np.ndarray,
                   sensor: Optional[np.ndarray]) -> np.ndarray:
    result = _canonical_sign(normal)
    if sensor is not None and np.all(np.isfinite(hub)):
        if float(np.dot(result, sensor - hub)) < 0.0:
            result = -result
    return result


def _fit_plane(points: np.ndarray, rng: np.random.Generator,
               voxel: float) -> Optional[_Plane]:
    """Fit a planar rotor return with seeded RANSAC followed by PCA.

    RANSAC only selects cloud points.  It has no axis, height, frame-origin or
    turbine-model prior.
    """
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
    # Two rounds reject points that passed a lucky coarse RANSAC plane.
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
    # Rebuild normal so basis[0], basis[1], normal are right handed.
    normal = _unit(np.cross(first, second))
    basis = np.vstack((first, second))
    uv = (selected - center).dot(basis.T)
    return _Plane(center=center, basis=basis, normal=normal,
                  points=selected, uv=uv,
                  inlier_fraction=float(len(selected)) / float(len(points)))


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


def _cluster_shape(points: np.ndarray) -> Tuple[np.ndarray, float, float]:
    center = np.median(points, axis=0)
    offsets = points - center
    if len(points) > 2:
        values = np.linalg.eigvalsh(np.cov(offsets.T))
    else:
        values = np.zeros(3)
    elongation = math.sqrt(max(float(values[-1]), _EPS) /
                             max(float(values[-2]), _EPS))
    size = float(np.percentile(np.linalg.norm(offsets, axis=1), 90))
    return center, elongation, size


def _zhang_suen(image: np.ndarray) -> np.ndarray:
    """Dependency-free 2-D thinning, adapted from the existing benchmark."""
    image = image.astype(np.uint8).copy()
    changed = True
    while changed:
        changed = False
        for phase in (0, 1):
            remove = []
            inner_y, inner_x = np.nonzero(image[1:-1, 1:-1])
            for y, x in zip(inner_y + 1, inner_x + 1):
                p = [image[y - 1, x], image[y - 1, x + 1], image[y, x + 1],
                     image[y + 1, x + 1], image[y + 1, x], image[y + 1, x - 1],
                     image[y, x - 1], image[y - 1, x - 1]]
                count = int(sum(p))
                transitions = sum(p[i] == 0 and p[(i + 1) % 8] == 1
                                  for i in range(8))
                if not (2 <= count <= 6 and transitions == 1):
                    continue
                if phase == 0:
                    condition = (p[0] * p[2] * p[4] == 0 and
                                 p[2] * p[4] * p[6] == 0)
                else:
                    condition = (p[0] * p[2] * p[6] == 0 and
                                 p[0] * p[4] * p[6] == 0)
                if condition:
                    remove.append((int(y), int(x)))
            if remove:
                coordinates = np.asarray(remove, dtype=np.int64)
                image[coordinates[:, 0], coordinates[:, 1]] = 0
                changed = True
    return image.astype(bool)


def _grid_graph(uv: np.ndarray, voxel: float) -> Tuple[np.ndarray, nx.Graph, float]:
    """Rasterise a planar cloud and return its thinned map-native graph."""
    if len(uv) < 18:
        return np.empty((0, 2)), nx.Graph(), float(voxel)
    # A single wild point must not allocate an unbounded raster.
    low = np.percentile(uv, 0.25, axis=0) - 2.0 * voxel
    high = np.percentile(uv, 99.75, axis=0) + 2.0 * voxel
    inside = np.all((uv >= low) & (uv <= high), axis=1)
    selected = uv[inside]
    if len(selected) < 18:
        return np.empty((0, 2)), nx.Graph(), float(voxel)
    extent = np.maximum(high - low, voxel)
    effective = max(float(voxel), float(np.max(extent)) / 448.0)
    indices = np.floor((selected - low) / effective).astype(np.int64)
    shape_array = indices.max(axis=0) + 3
    if np.any(shape_array <= 0):
        return np.empty((0, 2)), nx.Graph(), effective
    image = np.zeros(tuple(int(value) for value in shape_array), dtype=bool)
    image[indices[:, 0], indices[:, 1]] = True
    structure = ndimage.generate_binary_structure(2, 2)
    image = ndimage.binary_closing(image, structure=structure, iterations=2)
    image = ndimage.binary_dilation(image, structure=structure, iterations=1)
    thin = _zhang_suen(image)
    pixels = np.argwhere(thin)
    coordinates = low + (pixels.astype(np.float64) + 0.5) * effective
    lookup = {tuple(pixel): index for index, pixel in enumerate(pixels.tolist())}
    occupied = set(lookup)
    graph = nx.Graph()
    graph.add_nodes_from(range(len(pixels)))
    for index, pixel in enumerate(pixels):
        for delta in ((1, 0), (0, 1), (1, 1), (1, -1)):
            other_key = (int(pixel[0] + delta[0]), int(pixel[1] + delta[1]))
            other = lookup.get(other_key)
            if other is None:
                continue
            if delta[0] and delta[1]:
                side_a = (int(pixel[0] + delta[0]), int(pixel[1]))
                side_b = (int(pixel[0]), int(pixel[1] + delta[1]))
                if side_a in occupied or side_b in occupied:
                    continue
            weight = float(np.linalg.norm(coordinates[index] - coordinates[other]))
            graph.add_edge(index, other, weight=weight)
    return coordinates, graph, effective


def _branch_geometry(coordinates: np.ndarray, graph: nx.Graph,
                     config: ExperimentConfig) -> Optional[Dict[str, object]]:
    """Find a no-prior Y junction with three long approximately 120-degree arms."""
    if len(graph) < 4 or graph.number_of_edges() < 3:
        return None
    best = None
    for component_nodes in nx.connected_components(graph):
        if len(component_nodes) < 4:
            continue
        component = graph.subgraph(component_nodes).copy()
        roots = [node for node, degree in component.degree() if degree >= 3]
        # Thinning often creates a compact patch of branch pixels.  Evaluating
        # every one is deterministic; cap only pathological noisy rasters.
        if len(roots) > 96:
            roots = roots[:96]
        for root in roots:
            hub = coordinates[root]
            junction_radius = max(0.60, 3.0 * float(config.voxel_size_m))
            junction = {node for node in component.nodes
                        if float(np.linalg.norm(coordinates[node] - hub)) <= junction_radius}
            outside = component.copy()
            outside.remove_nodes_from(junction)
            arms = []
            for arm_nodes in nx.connected_components(outside):
                ids = np.asarray(sorted(arm_nodes), dtype=np.int64)
                offsets = coordinates[ids] - hub
                distances = np.linalg.norm(offsets, axis=1)
                endpoint = int(ids[int(np.argmax(distances))])
                radial_length = float(np.max(distances))
                if radial_length <= _EPS:
                    continue
                arms.append((radial_length, endpoint,
                             _unit(coordinates[endpoint] - hub)))
            if len(arms) < 3:
                continue
            arms.sort(key=lambda item: (-item[0], item[1]))
            arms = arms[:10]
            for selected in itertools.combinations(arms, 3):
                lengths = np.asarray([item[0] for item in selected], dtype=np.float64)
                directions = np.asarray([item[2] for item in selected], dtype=np.float64)
                angles = [_angle_deg(first, second)
                          for first, second in itertools.combinations(directions, 2)]
                angle_error = float(np.mean([abs(value - 120.0) for value in angles]))
                significant = sum(item[0] >= float(config.min_branch_length_m)
                                  for item in arms)
                extra = max(0, significant - 3)
                angle_score = _clamp(1.0 - angle_error /
                                     max(1.0, 1.5 * config.blade_angle_tolerance_deg))
                length_score = _clamp(float(np.min(lengths)) /
                                      max(config.min_branch_length_m, _EPS))
                topology_score = 1.0 if extra == 0 else 1.0 / (1.0 + extra)
                confidence = (0.50 * angle_score + 0.30 * length_score +
                              0.20 * topology_score)
                key = (confidence, -angle_error, float(np.min(lengths)),
                       -extra, -int(root))
                if best is None or key > best[0]:
                    best = (key, {
                        "root": int(root), "hub_uv": hub.copy(),
                        "directions": directions, "lengths": lengths,
                        "angle_error": angle_error, "extra_arms": extra,
                        "confidence": confidence,
                    })
    return None if best is None else best[1]


def _circular_kmeans(units: np.ndarray, rng: np.random.Generator,
                     iterations: int = 24) -> Optional[Tuple[np.ndarray, np.ndarray]]:
    if len(units) < 3:
        return None
    # Seeded angular farthest-point initialisation prevents all three random
    # centres landing on the best-observed blade.  The first choice still
    # varies with the experiment seed; the remaining choices maximise angular
    # coverage using point-cloud evidence only.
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
                   config: ExperimentConfig) -> Optional[Dict[str, object]]:
    """Fit three independent blade axes and their common map-derived root."""
    if len(uv) < max(3 * config.min_cluster_points, 24):
        return None
    initial = _geometric_median(uv)
    best = None
    for _ in range(8):
        center = initial.copy()
        labels = None
        directions = None
        line_centers = None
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
                # Do not combine directions retained from the previous
                # refinement with an empty/partial set of current lines.
                # That stale-state path produced an empty mean below and could
                # inject NaN into candidate ranking.
                directions = None
                line_centers = None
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

        # Reassign around the refined intersection, then measure each ray.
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
        min_count = min(counts)
        min_length = min(lengths)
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
            "axis_error": axis_error, "confidence": confidence,
        }
        if best is None or key > best[0]:
            best = (key, result)
    return None if best is None else best[1]


def _threefold_symmetry_center(uv: np.ndarray, rng: np.random.Generator,
                               config: ExperimentConfig
                               ) -> Optional[Tuple[np.ndarray, float, float]]:
    """Find the centre that best registers a cloud under +/-120 degree turns.

    This is the blind M4 seed.  It uses only the current projected point set:
    no skeleton root, frame origin, nominal blade phase or turbine dimensions.
    A hierarchical grid keeps the objective deterministic while seeded point
    cropping makes the configured random trials meaningful on very dense data.
    """
    uv = np.asarray(uv, dtype=np.float64)
    if len(uv) < max(3 * config.min_cluster_points, 24):
        return None
    samples = _voxel_downsample(uv, max(config.voxel_size_m, 0.15))
    if len(samples) > 1400:
        ids = rng.choice(len(samples), 1400, replace=False)
        samples = samples[np.sort(ids)]
    if len(samples) < 24:
        return None

    lower = np.percentile(samples, 2.0, axis=0)
    upper = np.percentile(samples, 98.0, axis=0)
    extent = upper - lower
    if not np.all(np.isfinite(extent)) or float(np.max(extent)) <= 1.0e-6:
        return None
    # A nearly one-dimensional partial return still needs a finite search
    # width.  The width derives from cloud scale rather than a map coordinate.
    minimum_extent = max(2.0 * config.voxel_size_m, 0.05 * float(np.max(extent)))
    middle = 0.5 * (lower + upper)
    extent = np.maximum(extent, minimum_extent)
    lower, upper = middle - 0.5 * extent, middle + 0.5 * extent

    tree = cKDTree(samples)
    angle = 2.0 * math.pi / 3.0
    rotation_plus = np.asarray(((math.cos(angle), -math.sin(angle)),
                                (math.sin(angle), math.cos(angle))))
    rotation_minus = rotation_plus.T
    match_scale = max(3.0 * config.voxel_size_m, 0.45)
    layer_width = max(2.0 * config.voxel_size_m, 0.40)

    def score(center: np.ndarray) -> float:
        offsets = samples - center
        radii = np.linalg.norm(offsets, axis=1)
        inner = max(0.45, float(np.percentile(radii, 8.0)))
        keep = radii >= inner
        if int(np.count_nonzero(keep)) < 18:
            return -float("inf")
        offsets = offsets[keep]
        radii = radii[keep]
        rotated_plus = center + offsets.dot(rotation_plus.T)
        rotated_minus = center + offsets.dot(rotation_minus.T)
        distance_plus = tree.query(rotated_plus, k=1)[0]
        distance_minus = tree.query(rotated_minus, k=1)[0]
        distances = np.minimum(distance_plus, distance_minus)
        # Capped Gaussian similarity tolerates a partly occluded blade without
        # allowing a few exact central matches to dominate the objective.
        normalized = np.minimum(distances / match_scale, 3.0)
        registration = float(np.mean(np.exp(-(normalized ** 2))))
        coverage = float(np.mean(distances <= 2.0 * match_scale))

        theta = np.arctan2(offsets[:, 1], offsets[:, 0])
        third = np.mean(np.exp(3.0j * theta))
        third_strength = float(abs(third))
        phase = float(np.angle(third)) / 3.0
        relative = (theta - phase + math.pi / 3.0) % angle - math.pi / 3.0
        labels = np.floor(((theta - phase) % (2.0 * math.pi)) / angle).astype(np.int64)
        counts = np.bincount(labels, minlength=3)[:3]
        balance = float(np.min(counts)) / max(float(np.max(counts)), 1.0)

        radial_bins = np.floor(radii / layer_width).astype(np.int64)
        supported_layers, usable_layers = 0, 0
        for radial_bin in np.unique(radial_bins):
            local = labels[radial_bins == radial_bin]
            if len(local) < 6:
                continue
            usable_layers += 1
            local_counts = np.bincount(local, minlength=3)[:3]
            if np.all(local_counts > 0):
                supported_layers += 1
        layer_support = (float(supported_layers) / usable_layers
                         if usable_layers else 0.0)
        angular_concentration = float(np.mean(np.cos(relative)))
        return (0.38 * registration + 0.14 * coverage +
                0.20 * third_strength + 0.10 * balance +
                0.10 * layer_support + 0.08 * angular_concentration)

    # Cover the observed bounds first; then refine only around the best cell.
    candidates = [np.mean(samples, axis=0), np.median(samples, axis=0),
                  _geometric_median(samples)]
    axes = [np.linspace(lower[axis], upper[axis], 9) for axis in range(2)]
    candidates.extend(np.asarray((first, second), dtype=np.float64)
                      for first in axes[0] for second in axes[1])
    best_center, best_score = None, -float("inf")
    for candidate in candidates:
        value = score(candidate)
        key = (value, -float(np.linalg.norm(candidate - middle)),
               -float(candidate[0]), -float(candidate[1]))
        best_key = ((best_score, -float(np.linalg.norm(best_center - middle)),
                     -float(best_center[0]), -float(best_center[1]))
                    if best_center is not None else None)
        if best_key is None or key > best_key:
            best_center, best_score = candidate.copy(), value

    step = extent / 8.0
    for _ in range(3):
        step *= 0.45
        offsets = np.linspace(-1.0, 1.0, 5)
        for first in offsets:
            for second in offsets:
                candidate = best_center + np.asarray((first * step[0],
                                                       second * step[1]))
                candidate = np.minimum(upper, np.maximum(lower, candidate))
                value = score(candidate)
                if value > best_score + 1.0e-12:
                    best_center, best_score = candidate.copy(), value
    if best_center is None or not np.all(np.isfinite(best_center)):
        return None
    final_offsets = samples - best_center
    final_radii = np.linalg.norm(final_offsets, axis=1)
    final_inner = max(0.45, float(np.percentile(final_radii, 8.0)))
    final_offsets = final_offsets[final_radii >= final_inner]
    final_theta = np.arctan2(final_offsets[:, 1], final_offsets[:, 0])
    third_strength = float(abs(np.mean(np.exp(3.0j * final_theta))))
    return best_center, float(best_score), third_strength


def _m1_geometry(points: np.ndarray, rng: np.random.Generator,
                 config: ExperimentConfig,
                 sensor: Optional[np.ndarray]) -> _Geometry:
    plane = _fit_plane(points, rng, config.voxel_size_m)
    if plane is None:
        return _Geometry(reason="plane_fit_failed")
    coordinates, graph, _ = _grid_graph(plane.uv, config.voxel_size_m)
    branch = _branch_geometry(coordinates, graph, config)
    if branch is None:
        # Sparse Livox views can leave a small gap around the hub, producing
        # three thinned arm fragments without a literal degree-three pixel.
        # Complete that topology by intersecting axes fitted *to the thinned
        # graph*, never to map zero or a model frame.
        completed = _three_ray_fit(coordinates, rng, config)
        if completed is None:
            return _Geometry(reason="no_three_arm_branchpoint", plane=plane)
        concentrations = completed["concentrations"]
        counts = completed["counts"]
        if (completed["angle_error"] > config.blade_angle_tolerance_deg or
                float(np.min(completed["lengths"])) < config.min_branch_length_m or
                min(concentrations) < 0.90 or
                min(counts) < config.min_cluster_points):
            return _Geometry(reason="disconnected_arms_failed_topology_completion",
                             plane=plane)
        branch = {
            "hub_uv": np.asarray(completed["center"]),
            "directions": np.asarray(completed["directions"]),
            "lengths": np.asarray(completed["lengths"]),
            "angle_error": float(completed["angle_error"]),
            "extra_arms": 0,
            "confidence": float(completed["confidence"]),
            "completed": True,
        }
    hub_uv = np.asarray(branch["hub_uv"], dtype=np.float64)
    hub = plane.center + hub_uv.dot(plane.basis)
    normal = _orient_normal(plane.normal, hub, sensor)
    angle_ok = float(branch["angle_error"]) <= config.blade_angle_tolerance_deg
    length_ok = float(np.min(branch["lengths"])) >= config.min_branch_length_m
    topology_ok = int(branch["extra_arms"]) == 0
    confidence = float(branch["confidence"])
    candidate = bool(angle_ok and length_ok and topology_ok and confidence >= 0.72)
    accepted_reason = ("three_arm_completed_topology" if branch.get("completed")
                       else "three_arm_topology")
    reason = (accepted_reason if candidate else
              "branch_rejected(angle=%.1f,extra=%d,minlen=%.2f)" %
              (branch["angle_error"], branch["extra_arms"],
               float(np.min(branch["lengths"]))))
    return _Geometry(candidate=candidate, confidence=confidence,
                     hub=hub, normal=normal, reason=reason, plane=plane,
                     hub_uv=hub_uv,
                     directions_uv=np.asarray(branch["directions"]),
                     branch_lengths=np.asarray(branch["lengths"]))


class PointMethod:
    """Base class shared by all offline point/status methods."""

    name = "PointMethod"
    random_salt = 0

    def __init__(self, config: ExperimentConfig = DEFAULT_CONFIG, seed: int = 0):
        self.config = config
        self.seed = int(seed)
        self._bound_inputs: Optional[_BoundInputs] = None

    def bind(self, detection_view: object) -> "PointMethod":
        self._bound_inputs = _BoundInputs.from_view(detection_view)
        return self

    def _rng(self, stamp_s: float, salt: int = 0) -> np.random.Generator:
        micros = int(round(float(stamp_s) * 1.0e6)) & ((1 << 64) - 1)
        sequence = np.random.SeedSequence([
            self.seed & 0xFFFFFFFF,
            micros & 0xFFFFFFFF,
            (micros >> 32) & 0xFFFFFFFF,
            (int(self.random_salt) + int(salt)) & 0xFFFFFFFF,
        ])
        return np.random.default_rng(sequence)

    @staticmethod
    def _stamp(update: object) -> float:
        stamp_s = float(getattr(update, "stamp_s"))
        if not np.isfinite(stamp_s):
            raise ValueError("causal update has a non-finite stamp")
        return stamp_s

    def _window(self, update: object, salt: int = 0
                ) -> Tuple[np.ndarray, np.random.Generator]:
        """Validate and preprocess the runner-selected causal point window."""
        stamp_s = self._stamp(update)
        points = np.asarray(getattr(update, "points", np.empty((0, 3))),
                            dtype=np.float64)
        if points.ndim != 2 or points.shape[1] < 3:
            return np.empty((0, 3), dtype=np.float64), self._rng(stamp_s, salt)
        points = np.asarray(points[:, :3], dtype=np.float64)
        points = points[np.all(np.isfinite(points), axis=1)]
        rng = self._rng(stamp_s, salt)
        if self.config.max_points > 0 and len(points) > self.config.max_points:
            ids = rng.choice(len(points), self.config.max_points, replace=False)
            points = points[np.sort(ids)]
        points = _voxel_downsample(points, self.config.voxel_size_m)
        return points, rng

    @staticmethod
    def _sensor(update: object) -> Optional[np.ndarray]:
        """Read a same-update map position without consulting a dataset."""
        for name in ("position", "odom_position", "sensor_position"):
            value = getattr(update, name, None)
            if value is not None:
                array = np.asarray(value, dtype=np.float64)
                if array.shape == (3,) and np.all(np.isfinite(array)):
                    return array
        odom = getattr(update, "odom", None)
        if odom is not None:
            if isinstance(odom, np.ndarray) or isinstance(odom, (tuple, list)):
                array = np.asarray(odom, dtype=np.float64)
                if array.shape == (3,) and np.all(np.isfinite(array)):
                    return array
            value = getattr(odom, "position", None)
            if value is not None:
                if all(hasattr(value, axis) for axis in ("x", "y", "z")):
                    array = np.asarray((value.x, value.y, value.z), dtype=np.float64)
                else:
                    array = np.asarray(value, dtype=np.float64)
                if array.shape == (3,) and np.all(np.isfinite(array)):
                    return array
        return None

    def _observe(self, update: object, stamp_s: float) -> _Geometry:
        raise NotImplementedError

    def observe(self, update: object) -> Observation:
        if isinstance(update, (int, float, np.integer, np.floating)):
            if self._bound_inputs is None:
                raise RuntimeError("numeric observe(stamp_s) requires a bound detection view")
            update = self._bound_inputs.update_at(float(update), self.config.window_s)
        stamp_s = self._stamp(update)
        start = time.perf_counter()
        try:
            result = self._observe(update, stamp_s)
        except Exception as error:  # A benchmark detector must fail closed.
            result = _Geometry(reason="error:%s:%s" %
                               (type(error).__name__, str(error)))
        elapsed_ms = (time.perf_counter() - start) * 1000.0
        hub = (_as_vector3(result.hub) if np.asarray(result.hub).shape == (3,)
               else NAN_VECTOR3)
        normal = (_as_vector3(result.normal) if np.asarray(result.normal).shape == (3,)
                  else NAN_VECTOR3)
        return Observation(
            stamp_s=float(stamp_s), candidate=bool(result.candidate),
            confidence=_clamp(float(result.confidence)), hub=hub, normal=normal,
            reason=str(result.reason), runtime_ms=float(elapsed_ms), seed=self.seed,
        )


class TowerTransitionMethod(PointMethod):
    """Deterministic causal check of the recorded tower-profile state."""

    name = "TowerTransition"

    def _observe(self, update: object, stamp_s: float) -> _Geometry:
        del stamp_s
        status = getattr(update, "status", None)
        if status is None:
            status = getattr(update, "tower_status", "")
        # A causal update carries the current status string, but accepting a
        # one-element tuple keeps the detector easy to unit-test.
        if isinstance(status, (tuple, list)) and status:
            last = status[-1]
            status = last[1] if isinstance(last, (tuple, list)) and len(last) >= 2 else last
        status = str(status or "")
        if not status:
            return _Geometry(reason="no_tower_status")
        state = status.split(":", 1)[0].strip().upper()
        candidate = state == "TOWER_FROZEN"
        return _Geometry(candidate=candidate,
                         confidence=1.0 if candidate else 0.0,
                         reason=("tower_frozen" if candidate else
                                 "tower_state=%s" % (state or "UNKNOWN")))


class Cluster4Method(PointMethod):
    """Original compact-hub plus three separate elongated clusters baseline."""

    name = "Cluster4"
    random_salt = 104

    def _observe(self, update: object, stamp_s: float) -> _Geometry:
        points, rng = self._window(update)
        if len(points) < 4 * self.config.min_cluster_points:
            return _Geometry(reason="insufficient_points:%d" % len(points))
        groups = _connected_indices(points, self.config.cluster_radius_m,
                                    self.config.min_cluster_points)[:10]
        if len(groups) < 4:
            return _Geometry(reason="clusters=%d<4" % len(groups))
        features = [_cluster_shape(points[ids]) for ids in groups]
        best = None
        for hub_index, (hub, hub_elongation, hub_size) in enumerate(features):
            others = [index for index in range(len(groups)) if index != hub_index]
            for blade_indices in itertools.combinations(others, 3):
                blades = [features[index] for index in blade_indices]
                vectors = [center - hub for center, _, _ in blades]
                lengths = [float(np.linalg.norm(vector)) for vector in vectors]
                if min(lengths) < self.config.min_blade_length_m:
                    continue
                elongations = [elongation for _, elongation, _ in blades]
                if min(elongations) < self.config.min_blade_elongation:
                    continue
                angles = [_angle_deg(first, second)
                          for first, second in itertools.combinations(vectors, 2)]
                angle_error = max(abs(value - 120.0) for value in angles)
                if angle_error > self.config.blade_angle_tolerance_deg:
                    continue
                if hub_size > 0.9 * min(lengths) or hub_elongation > 2.5:
                    continue
                angle_score = _clamp(1.0 - angle_error /
                                     max(self.config.blade_angle_tolerance_deg, 1.0))
                shape_score = _clamp((min(elongations) -
                                      self.config.min_blade_elongation) / 2.0 + 0.5)
                compact_score = _clamp(1.0 - hub_size / max(min(lengths), _EPS))
                confidence = 0.50 * angle_score + 0.25 * shape_score + 0.25 * compact_score
                key = (confidence, -angle_error, min(lengths), -hub_index)
                if best is None or key > best[0]:
                    best = (key, hub.copy(), blade_indices, confidence, angle_error)
        if best is None:
            return _Geometry(reason="no_compact_hub_three_blades")
        _, hub, blade_indices, confidence, angle_error = best
        selected_ids = np.concatenate([groups[index] for index in blade_indices])
        plane = _fit_plane(points[selected_ids], rng, self.config.voxel_size_m)
        if plane is None:
            return _Geometry(reason="cluster_plane_fit_failed")
        normal = _orient_normal(plane.normal, hub, self._sensor(update))
        return _Geometry(candidate=True, confidence=confidence, hub=hub,
                         normal=normal,
                         reason="hub_plus_three_clusters(angle_error=%.1f)" % angle_error,
                         plane=plane)


class FrontGeometryMethod(PointMethod):
    """Map-frame planar three-ray fit without the old climb-stop entry gate."""

    name = "FrontGeometry"
    random_salt = 211

    def _observe(self, update: object, stamp_s: float) -> _Geometry:
        points, _ = self._window(update)
        if len(points) < max(3 * self.config.min_cluster_points, 24):
            return _Geometry(reason="insufficient_points:%d" % len(points))
        groups = _connected_indices(points, self.config.cluster_radius_m,
                                    self.config.min_cluster_points)
        # Evaluate the whole tower-free window as well as its largest coherent
        # components.  A sparse hub can leave physical blades disconnected;
        # choosing only the largest one would silently discard valid arms.
        selections = [points]
        selections.extend(points[ids] for ids in groups[:3]
                          if len(ids) < len(points))
        best = None
        for selection_index, selected in enumerate(selections):
            local_rng = self._rng(stamp_s, 100 + selection_index)
            candidate_plane = _fit_plane(
                selected, local_rng, self.config.voxel_size_m)
            if candidate_plane is None:
                continue
            candidate_rays = _three_ray_fit(
                candidate_plane.uv, local_rng, self.config)
            if candidate_rays is None:
                continue
            key = (float(candidate_rays["confidence"]),
                   -float(candidate_rays["angle_error"]),
                   len(candidate_plane.points), -selection_index)
            if best is None or key > best[0]:
                best = (key, candidate_plane, candidate_rays)
        if best is None:
            return _Geometry(reason="plane_or_three_ray_fit_failed")
        _, plane, rays = best
        hub_uv = np.asarray(rays["center"], dtype=np.float64)
        hub = plane.center + hub_uv.dot(plane.basis)
        normal = _orient_normal(plane.normal, hub, self._sensor(update))
        checks = {
            "angle": rays["angle_error"] <= self.config.blade_angle_tolerance_deg,
            "length": float(np.min(rays["lengths"])) >= self.config.min_blade_length_m,
            "support": min(rays["counts"]) >= self.config.min_cluster_points,
            # A uniform disk also admits three 120-degree angular Voronoi
            # sectors, but their mean ray concentration is only about 0.83.
            # Real elongated blades are narrowly concentrated around 1.0.
            "concentration": min(rays["concentrations"]) >= 0.90,
        }
        confidence = float(rays["confidence"])
        candidate = bool(all(checks.values()) and
                         confidence >= self.config.front_confidence)
        failed = ",".join(key for key, value in checks.items() if not value)
        reason = ("three_blade_front_geometry" if candidate else
                  "front_rejected:%s(angle=%.1f,conf=%.2f)" %
                  (failed or "confidence", rays["angle_error"], confidence))
        return _Geometry(candidate=candidate, confidence=confidence, hub=hub,
                         normal=normal, reason=reason, plane=plane,
                         hub_uv=hub_uv,
                         directions_uv=np.asarray(rays["directions"]),
                         branch_lengths=np.asarray(rays["lengths"]))


class M1MapMethod(PointMethod):
    """PCA/RANSAC plane, 2-D occupancy thinning and topology branchpoint."""

    name = "M1Map"
    random_salt = 301

    def _observe(self, update: object, stamp_s: float) -> _Geometry:
        points, rng = self._window(update)
        if len(points) < 24:
            return _Geometry(reason="insufficient_points:%d" % len(points))
        return _m1_geometry(points, rng, self.config, self._sensor(update))


class M4BlindSeedMethod(PointMethod):
    """Radial-layer skeleton seeded by blind threefold symmetry search."""

    name = "M4BlindSeed"
    random_salt = 407

    def _observe(self, update: object, stamp_s: float) -> _Geometry:
        points, rng = self._window(update)
        if len(points) < 24:
            return _Geometry(reason="insufficient_points:%d" % len(points))
        plane = _fit_plane(points, rng, self.config.voxel_size_m)
        if plane is None:
            return _Geometry(reason="plane_fit_failed")
        symmetry = _threefold_symmetry_center(plane.uv, rng, self.config)
        if symmetry is None:
            return _Geometry(reason="threefold_symmetry_seed_unavailable", plane=plane)
        center, symmetry_score, third_strength = symmetry
        hub = plane.center + center.dot(plane.basis)
        normal = _orient_normal(plane.normal, hub, self._sensor(update))
        offsets = plane.uv - center
        radii = np.linalg.norm(offsets, axis=1)
        layer_width = max(2.0 * self.config.voxel_size_m, 0.40)
        bins = np.floor(radii / layer_width).astype(np.int64)
        nodes = []
        for layer in sorted(int(value) for value in np.unique(bins) if value >= 1):
            ids = np.flatnonzero(bins == layer)
            if len(ids) < 3:
                continue
            subset = plane.uv[ids]
            components = _connected_indices(
                subset, max(3.0 * self.config.voxel_size_m, 0.45), 3)
            for component in components:
                point = np.mean(subset[component], axis=0)
                vector = point - center
                radius = float(np.linalg.norm(vector))
                if radius > _EPS:
                    nodes.append((layer, radius, point, _unit(vector), len(component)))
        if len(nodes) < 6:
            return _Geometry(reason="radial_nodes=%d" % len(nodes), plane=plane,
                             hub=hub, normal=normal, hub_uv=center)
        units = np.asarray([node[3] for node in nodes])
        clustered = _circular_kmeans(units, rng)
        if clustered is None:
            return _Geometry(reason="radial_direction_fit_failed", plane=plane,
                             hub=hub, normal=normal, hub_uv=center)
        labels, directions = clustered
        lengths, counts, concentrations = [], [], []
        for cluster in range(3):
            selected = [node for node, label in zip(nodes, labels) if label == cluster]
            lengths.append(max((node[1] for node in selected), default=0.0))
            counts.append(len(selected))
            concentrations.append(float(np.mean(
                [np.dot(node[3], directions[cluster]) for node in selected]))
                if selected else 0.0)
        polar = sorted(math.atan2(direction[1], direction[0]) % (2.0 * math.pi)
                       for direction in directions)
        gaps = [math.degrees((polar[(index + 1) % 3] - polar[index]) %
                            (2.0 * math.pi)) for index in range(3)]
        angle_error = float(np.mean([abs(value - 120.0) for value in gaps]))
        angle_score = _clamp(1.0 - angle_error /
                             max(1.0, 1.5 * self.config.blade_angle_tolerance_deg))
        length_score = _clamp(min(lengths) / max(self.config.min_branch_length_m, _EPS))
        layer_score = _clamp(min(counts) / 4.0)
        concentration_score = _clamp((min(concentrations) - 0.70) / 0.25)
        radial_confidence = (0.40 * angle_score + 0.25 * length_score +
                             0.20 * layer_score + 0.15 * concentration_score)
        # Third-harmonic strength is one for any mixture of true 120-degree
        # rays and near zero for rotationally symmetric diffuse clutter.  Use
        # it as evidence, while retaining the existing 0.70 confidence gate.
        confidence = radial_confidence * third_strength
        candidate = bool(
            angle_error <= self.config.blade_angle_tolerance_deg and
            min(lengths) >= self.config.min_branch_length_m and
            min(counts) >= 2 and min(concentrations) >= 0.80 and
            confidence >= 0.70)
        reason = ("threefold_symmetry_three_radial_branches(score=%.2f,h3=%.2f)" %
                  (symmetry_score, third_strength) if candidate else
                  "radial_rejected(symmetry=%.2f,h3=%.2f,angle=%.1f,layers=%s,lengths=%s)" %
                  (symmetry_score, third_strength, angle_error, counts,
                   "/".join("%.1f" % value for value in lengths)))
        return _Geometry(candidate=candidate, confidence=confidence,
                         hub=hub, normal=normal, reason=reason,
                         plane=plane, hub_uv=center.copy(),
                         directions_uv=directions,
                         branch_lengths=np.asarray(lengths))


def _mst_graph(points: np.ndarray, neighbors: int = 8) -> nx.Graph:
    graph = nx.Graph()
    graph.add_nodes_from(range(len(points)))
    if len(points) < 2:
        return graph
    k = min(neighbors + 1, len(points))
    distances, indices = cKDTree(points).query(points, k=k)
    distances = np.atleast_2d(distances)
    indices = np.atleast_2d(indices)
    for index in range(len(points)):
        for distance, other in zip(distances[index, 1:], indices[index, 1:]):
            graph.add_edge(index, int(other), weight=float(distance))
    while nx.number_connected_components(graph) > 1:
        components = sorted((np.asarray(sorted(component), dtype=np.int64)
                             for component in nx.connected_components(graph)),
                            key=lambda values: (-len(values), int(values[0])))
        anchor = components[0]
        tree = cKDTree(points[anchor])
        best = None
        for other in components[1:]:
            distance, local_anchor = tree.query(points[other], k=1)
            local_other = int(np.argmin(distance))
            candidate = (float(distance[local_other]),
                         int(anchor[int(local_anchor[local_other])]),
                         int(other[local_other]))
            if best is None or candidate < best:
                best = candidate
        graph.add_edge(best[1], best[2], weight=best[0])
    return nx.minimum_spanning_tree(graph, weight="weight")


class M5MapMethod(PointMethod):
    """Map-frame Laplacian contraction followed by a no-prior MST junction."""

    name = "M5Map"
    random_salt = 509

    def _observe(self, update: object, stamp_s: float) -> _Geometry:
        points, rng = self._window(update)
        if len(points) < 24:
            return _Geometry(reason="insufficient_points:%d" % len(points))
        plane = _fit_plane(points, rng, self.config.voxel_size_m)
        if plane is None:
            return _Geometry(reason="plane_fit_failed")
        samples = _voxel_downsample(plane.uv, self.config.voxel_size_m)
        if len(samples) > 3500:
            ids = rng.choice(len(samples), 3500, replace=False)
            samples = samples[np.sort(ids)]
        if len(samples) < 12:
            return _Geometry(reason="contraction_samples=%d" % len(samples), plane=plane)
        original = samples.copy()
        contracted = samples.copy()
        k = min(12, len(contracted))
        for iteration in range(20):
            tree = cKDTree(contracted)
            _, neighbors = tree.query(contracted, k=k)
            neighbors = np.atleast_2d(neighbors)
            if neighbors.shape[1] <= 1:
                break
            means = contracted[neighbors[:, 1:]].mean(axis=1)
            attraction = min(0.52, 0.10 + 0.020 * iteration)
            contracted = ((1.0 - attraction) * contracted + attraction * means)
            contracted = 0.992 * contracted + 0.008 * original
        node_voxel = max(2.0 * self.config.voxel_size_m, 0.35)
        nodes = _voxel_downsample(contracted, node_voxel)
        if len(nodes) < 4:
            return _Geometry(reason="contracted_nodes=%d" % len(nodes), plane=plane)
        graph = _mst_graph(nodes, neighbors=8)
        branch = _branch_geometry(nodes, graph, self.config)
        if branch is None:
            return _Geometry(reason="no_contracted_three_arm_branchpoint", plane=plane)
        hub_uv = np.asarray(branch["hub_uv"], dtype=np.float64)
        hub = plane.center + hub_uv.dot(plane.basis)
        normal = _orient_normal(plane.normal, hub, self._sensor(update))
        confidence = float(branch["confidence"])
        candidate = bool(
            branch["angle_error"] <= self.config.blade_angle_tolerance_deg and
            float(np.min(branch["lengths"])) >= self.config.min_branch_length_m and
            int(branch["extra_arms"]) == 0 and confidence >= 0.72)
        reason = ("contracted_three_arm_topology" if candidate else
                  "contraction_rejected(angle=%.1f,extra=%d,minlen=%.2f)" %
                  (branch["angle_error"], branch["extra_arms"],
                   float(np.min(branch["lengths"]))))
        return _Geometry(candidate=candidate, confidence=confidence,
                         hub=hub, normal=normal, reason=reason, plane=plane,
                         hub_uv=hub_uv,
                         directions_uv=np.asarray(branch["directions"]),
                         branch_lengths=np.asarray(branch["lengths"]))


POINT_METHOD_CLASSES = {
    "TowerTransition": TowerTransitionMethod,
    "Cluster4": Cluster4Method,
    "FrontGeometry": FrontGeometryMethod,
    "M1Map": M1MapMethod,
    "M4BlindSeed": M4BlindSeedMethod,
    "M5Map": M5MapMethod,
}
POINT_METHOD_NAMES = tuple(POINT_METHOD_CLASSES)


def build_point_method(name: str, view: Optional[object] = None,
                       config: ExperimentConfig = DEFAULT_CONFIG,
                       seed: int = 0) -> PointMethod:
    """Build a detector for the runner's truth-free view.

    The normal runner call is ``(name, view, config, seed)``.  For focused
    unit tests, ``(name, config, seed)`` and keyword construction without a
    view are accepted; those instances consume update objects directly.
    """
    if isinstance(view, ExperimentConfig):
        # Positional direct-update form: build_point_method(name, config, seed)
        if not isinstance(config, ExperimentConfig):
            seed = int(config)
        config = view
        view = None
    try:
        method_class = POINT_METHOD_CLASSES[str(name)]
    except KeyError:
        raise ValueError("unknown point method %r; expected one of %s" %
                         (name, ", ".join(POINT_METHOD_NAMES)))
    method = method_class(config=config, seed=seed)
    return method.bind(view) if view is not None else method


# Short aliases are convenient in small offline tests and match the names used
# in CSV reports.  The ``*Method`` classes remain the descriptive public API.
TowerTransition = TowerTransitionMethod
Cluster4 = Cluster4Method
FrontGeometry = FrontGeometryMethod
M1Map = M1MapMethod
M4BlindSeed = M4BlindSeedMethod
M5Map = M5MapMethod


__all__ = [
    "PointMethod", "TowerTransitionMethod", "Cluster4Method",
    "FrontGeometryMethod", "M1MapMethod", "M4BlindSeedMethod",
    "M5MapMethod", "POINT_METHOD_CLASSES", "POINT_METHOD_NAMES",
    "build_point_method", "TowerTransition", "Cluster4", "FrontGeometry",
    "M1Map", "M4BlindSeed", "M5Map",
]
