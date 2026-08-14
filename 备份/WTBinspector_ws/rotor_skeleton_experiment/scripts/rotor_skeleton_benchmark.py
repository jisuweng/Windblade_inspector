#!/usr/bin/env python3
"""Offline benchmark for rotor skeleton extraction methods.

The tool reads PointCloud2 and rotor TF samples directly from a ROS1 bag.  It
phase-aligns the rotating cloud in rotor coordinates, creates temporal windows,
and runs five skeleton extractors with a common graph output representation.

Only packages already commonly available in ROS Noetic scientific Python
installations are used: numpy, scipy, scikit-learn, networkx and matplotlib.
"""

import argparse
import csv
import json
import math
import os
import struct
import time
from dataclasses import dataclass
from pathlib import Path

import networkx as nx
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
from sklearn.cluster import DBSCAN
from sklearn.neighbors import NearestNeighbors


@dataclass
class Skeleton:
    points: np.ndarray
    edges: np.ndarray

    def graph(self):
        graph = nx.Graph()
        graph.add_nodes_from(range(len(self.points)))
        graph.add_edges_from(map(tuple, self.edges.tolist()))
        return graph


@dataclass
class Config:
    voxel: float = 0.20
    window: float = 5.0
    stride: float = 5.0
    outlier_k: int = 20
    outlier_std: float = 2.0
    min_branch_length: float = 0.60
    max_points: int = 30000
    random_seed: int = 7


def transform_matrix(translation, quaternion):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    matrix[:3, 3] = translation
    return matrix


def read_tf_samples(bag_path, parent="wind_generator_base_link",
                    child="wind_generator_rotor_link"):
    import rosbag

    times, translations, quaternions = [], [], []
    base_matrix = np.eye(4)
    model_matrix = np.eye(4)
    map_to_world = np.eye(4)
    with rosbag.Bag(str(bag_path)) as bag:
        for topic, message, stamp in bag.read_messages(
                topics=["/tf", "/tf_static", "/gazebo/model_states"]):
            if topic == "/gazebo/model_states":
                if "wind_generator" in message.name:
                    pose = message.pose[message.name.index("wind_generator")]
                    model_matrix = transform_matrix(
                        [pose.position.x, pose.position.y, pose.position.z],
                        [pose.orientation.x, pose.orientation.y,
                         pose.orientation.z, pose.orientation.w])
                continue
            for tfm in message.transforms:
                key = (tfm.header.frame_id.lstrip("/"), tfm.child_frame_id.lstrip("/"))
                tr = tfm.transform.translation
                qr = tfm.transform.rotation
                matrix = transform_matrix([tr.x, tr.y, tr.z], [qr.x, qr.y, qr.z, qr.w])
                if key == ("wind_generator_world", parent):
                    base_matrix = matrix
                if key == ("world", "map"):
                    map_to_world = matrix
                if key == (parent, child):
                    t = tfm.header.stamp.to_sec() or stamp.to_sec()
                    times.append(t)
                    translations.append(matrix[:3, 3])
                    quaternions.append([qr.x, qr.y, qr.z, qr.w])
    if not times:
        raise RuntimeError("No rotor TF samples found in bag")
    order = np.argsort(times)
    times = np.asarray(times)[order]
    translations = np.asarray(translations)[order]
    quaternions = np.asarray(quaternions)[order]
    # Slerp requires strictly increasing sample times.
    keep = np.r_[True, np.diff(times) > 1e-9]
    return (times[keep], translations[keep], quaternions[keep],
            model_matrix @ base_matrix, map_to_world)


class RotorTransformInterpolator:
    def __init__(self, times, translations, quaternions, base_matrix, map_to_world):
        self.times = times
        self.translations = translations
        self.base = base_matrix
        self.map_to_world = map_to_world
        self.rotations = Rotation.from_quat(quaternions)
        self.slerp = Slerp(times, self.rotations)

    def world_to_rotor(self, points, stamp):
        t = float(np.clip(stamp, self.times[0], self.times[-1]))
        i = int(np.clip(np.searchsorted(self.times, t), 1, len(self.times) - 1))
        alpha = (t - self.times[i - 1]) / max(self.times[i] - self.times[i - 1], 1e-12)
        translation = (1.0 - alpha) * self.translations[i - 1] + alpha * self.translations[i]
        local = transform_matrix(translation, self.slerp([t]).as_quat()[0])
        rotor_to_world = self.base @ local
        points_world = points @ self.map_to_world[:3, :3].T + self.map_to_world[:3, 3]
        return (points_world - rotor_to_world[:3, 3]) @ rotor_to_world[:3, :3]


def pointcloud_xyz(message):
    offsets = {field.name: field.offset for field in message.fields}
    if not all(axis in offsets for axis in "xyz"):
        raise ValueError("PointCloud2 must contain x, y and z fields")
    endian = ">" if message.is_bigendian else "<"
    count = int(message.width * message.height)
    result = np.empty((count, 3), dtype=np.float64)
    view = memoryview(message.data)
    for row, base in enumerate(range(0, count * message.point_step, message.point_step)):
        result[row] = [struct.unpack_from(endian + "f", view, base + offsets[a])[0] for a in "xyz"]
    return result[np.isfinite(result).all(axis=1)]


def load_aligned_frames(bag_path, topic, start=None, duration=None):
    import rosbag

    tf_data = read_tf_samples(bag_path)
    interpolator = RotorTransformInterpolator(*tf_data)
    frames = []
    first = None
    with rosbag.Bag(str(bag_path)) as bag:
        for _, message, bag_stamp in bag.read_messages(topics=[topic]):
            stamp = message.header.stamp.to_sec() or bag_stamp.to_sec()
            if first is None:
                first = stamp
            relative = stamp - first
            if start is not None and relative < start:
                continue
            if duration is not None and relative >= (start or 0.0) + duration:
                break
            points = pointcloud_xyz(message)
            if len(points):
                points = interpolator.world_to_rotor(points, stamp)
            frames.append((relative, points))
    if not frames:
        raise RuntimeError("No point-cloud frames selected")
    return frames


def voxel_downsample(points, size):
    if not len(points):
        return points
    keys = np.floor(points / size).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    sums = np.zeros((inverse.max() + 1, 3), dtype=float)
    np.add.at(sums, inverse, points)
    counts = np.bincount(inverse)
    return sums / counts[:, None]


def preprocess(points, config, rng):
    if len(points) > config.max_points:
        points = points[rng.choice(len(points), config.max_points, replace=False)]
    points = voxel_downsample(points, config.voxel * 0.5)
    if len(points) > config.outlier_k + 1:
        tree = cKDTree(points)
        distances, _ = tree.query(points, k=config.outlier_k + 1)
        scores = distances[:, 1:].mean(axis=1)
        cutoff = scores.mean() + config.outlier_std * scores.std()
        points = points[scores <= cutoff]
    return points


def make_windows(frames, window, stride):
    beginning, ending = frames[0][0], frames[-1][0]
    cursor = beginning
    # A recording sampled at 10 Hz normally ends at 4.9 s for a nominal 5 s
    # selection. Permit half a frame interval at the right boundary.
    frame_times = np.asarray([t for t, _ in frames])
    dt = float(np.median(np.diff(frame_times))) if len(frame_times) > 1 else 0.0
    tolerance = max(1e-6, 0.51 * dt)
    while cursor + window <= ending + tolerance:
        selected = [p for t, p in frames if cursor <= t < cursor + window and len(p)]
        if len(selected) >= 2:
            yield cursor, np.concatenate(selected, axis=0)
        cursor += stride


def mst_skeleton(points, neighbors=8):
    if len(points) < 2:
        return Skeleton(points.copy(), np.empty((0, 2), dtype=int))
    k = min(neighbors + 1, len(points))
    dist, ind = cKDTree(points).query(points, k=k)
    graph = nx.Graph()
    for i in range(len(points)):
        for d, j in zip(np.atleast_1d(dist[i])[1:], np.atleast_1d(ind[i])[1:]):
            graph.add_edge(i, int(j), weight=float(d))
    # k-NN graphs of separately observed blades can be disconnected. Connect
    # components by their nearest pair so subsequent tree methods have an
    # explicit, reproducible bridge rather than failing or dropping a blade.
    while nx.number_connected_components(graph) > 1:
        components = sorted((set(component) for component in nx.connected_components(graph)),
                            key=len, reverse=True)
        anchor = np.asarray(sorted(components[0]), dtype=int)
        anchor_tree = cKDTree(points[anchor])
        best = None
        for component in components[1:]:
            other = np.asarray(sorted(component), dtype=int)
            distances, indices = anchor_tree.query(points[other], k=1)
            local = int(np.argmin(distances))
            candidate = (float(distances[local]), int(anchor[int(indices[local])]),
                         int(other[local]))
            if best is None or candidate < best:
                best = candidate
        graph.add_edge(best[1], best[2], weight=best[0])
    tree = nx.minimum_spanning_tree(graph)
    edges = np.asarray(list(tree.edges()), dtype=int)
    return Skeleton(points, edges.reshape((-1, 2)))


def prune_short_branches(skeleton, threshold):
    if len(skeleton.points) < 2:
        return skeleton
    graph = skeleton.graph()
    changed = True
    while changed and len(graph) > 1:
        changed = False
        for leaf in [n for n, degree in graph.degree() if degree == 1]:
            path, length, current, previous = [leaf], 0.0, leaf, None
            while graph.degree(current) <= 2:
                nxt = [n for n in graph.neighbors(current) if n != previous]
                if not nxt:
                    break
                nxt = nxt[0]
                length += np.linalg.norm(skeleton.points[current] - skeleton.points[nxt])
                path.append(nxt)
                previous, current = current, nxt
                if graph.degree(current) != 2:
                    break
            if length < threshold and len(path) > 1:
                graph.remove_nodes_from(path[:-1])
                changed = True
        if not changed:
            break
    nodes = sorted(graph.nodes())
    mapping = {old: new for new, old in enumerate(nodes)}
    edges = np.asarray([(mapping[a], mapping[b]) for a, b in graph.edges()], dtype=int)
    return Skeleton(skeleton.points[nodes], edges.reshape((-1, 2)))


def compress_degree_two_chains(skeleton):
    """Replace pixel/voxel chains by a graph containing only key vertices."""
    if len(skeleton.points) < 2:
        return skeleton
    graph = skeleton.graph()
    compressed_points, compressed_edges = [], []
    node_map = {}

    def add_node(old):
        if old not in node_map:
            node_map[old] = len(compressed_points)
            compressed_points.append(skeleton.points[old])
        return node_map[old]

    visited_edges = set()
    key_nodes = [node for node, degree in graph.degree() if degree != 2]
    # A pure loop has no degree != 2 vertex. Keep it unchanged so cycles remain
    # visible to the metric instead of silently breaking topology.
    if not key_nodes:
        return skeleton
    for start in key_nodes:
        start_new = add_node(start)
        for neighbor in graph.neighbors(start):
            edge_key = tuple(sorted((start, neighbor)))
            if edge_key in visited_edges:
                continue
            visited_edges.add(edge_key)
            previous, current = start, neighbor
            while graph.degree(current) == 2:
                candidates = [node for node in graph.neighbors(current) if node != previous]
                if not candidates:
                    break
                nxt = candidates[0]
                visited_edges.add(tuple(sorted((current, nxt))))
                previous, current = current, nxt
            end_new = add_node(current)
            if start_new != end_new:
                compressed_edges.append((start_new, end_new))
    return Skeleton(np.asarray(compressed_points, dtype=float),
                    np.asarray(compressed_edges, dtype=int).reshape((-1, 2)))


def connect_skeleton_components(skeleton):
    """Join graph components at their closest vertices and return one tree."""
    if len(skeleton.points) < 2:
        return skeleton
    graph = skeleton.graph()
    for a, b in graph.edges():
        graph[a][b]["weight"] = float(
            np.linalg.norm(skeleton.points[a] - skeleton.points[b]))
    while nx.number_connected_components(graph) > 1:
        components = sorted((np.asarray(sorted(c), dtype=int)
                             for c in nx.connected_components(graph)),
                            key=len, reverse=True)
        anchor = components[0]
        tree = cKDTree(skeleton.points[anchor])
        best = None
        for other in components[1:]:
            distances, indices = tree.query(skeleton.points[other], k=1)
            local = int(np.argmin(distances))
            candidate = (float(distances[local]), int(anchor[int(indices[local])]),
                         int(other[local]))
            if best is None or candidate < best:
                best = candidate
        graph.add_edge(best[1], best[2], weight=best[0])
    graph = nx.minimum_spanning_tree(graph, weight="weight")
    return Skeleton(skeleton.points,
                    np.asarray(list(graph.edges()), dtype=int).reshape((-1, 2)))


def merge_nodes_near_point(skeleton, point, radius):
    """Collapse a known hub region to one node while retaining outgoing arms."""
    if not len(skeleton.points):
        return skeleton
    point = np.asarray(point, dtype=float)
    inside = set(np.flatnonzero(np.linalg.norm(skeleton.points - point, axis=1) <= radius))
    if len(inside) < 2:
        return skeleton
    graph = skeleton.graph()
    outside = [node for node in graph.nodes() if node not in inside]
    mapping = {old: new for new, old in enumerate(outside)}
    hub_index = len(outside)
    points = np.vstack([skeleton.points[outside], point])
    edges = set()
    for a, b in graph.edges():
        aa = hub_index if a in inside else mapping[a]
        bb = hub_index if b in inside else mapping[b]
        if aa != bb:
            edges.add(tuple(sorted((aa, bb))))
    return Skeleton(points, np.asarray(sorted(edges), dtype=int).reshape((-1, 2)))


def keep_longest_root_branches(skeleton, count=3):
    """Keep up to ``count`` longest endpoint-to-hub paths."""
    if len(skeleton.points) < 2:
        return skeleton
    graph = skeleton.graph()
    root = int(np.argmin(np.linalg.norm(skeleton.points, axis=1)))
    for a, b in graph.edges():
        graph[a][b]["weight"] = float(
            np.linalg.norm(skeleton.points[a] - skeleton.points[b]))
    leaves = [node for node, degree in graph.degree() if degree == 1 and node != root]
    candidates = []
    for leaf in leaves:
        try:
            path = nx.shortest_path(graph, root, leaf, weight="weight")
            length = sum(graph[a][b]["weight"] for a, b in zip(path[:-1], path[1:]))
            candidates.append((length, leaf, path))
        except nx.NetworkXNoPath:
            continue
    selected = sorted(candidates, reverse=True)[:count]
    if not selected:
        return skeleton
    edges = set()
    used = {root}
    for _, _, path in selected:
        used.update(path)
        edges.update(tuple(sorted((a, b))) for a, b in zip(path[:-1], path[1:]))
    nodes = sorted(used)
    remap = {old: new for new, old in enumerate(nodes)}
    result_edges = [(remap[a], remap[b]) for a, b in edges]
    return Skeleton(skeleton.points[nodes],
                    np.asarray(result_edges, dtype=int).reshape((-1, 2)))


def zhang_suen(image):
    image = image.astype(np.uint8).copy()
    changed = True
    while changed:
        changed = False
        for phase in (0, 1):
            remove = []
            for y, x in zip(*np.nonzero(image[1:-1, 1:-1])):
                y += 1; x += 1
                p = [image[y-1,x], image[y-1,x+1], image[y,x+1], image[y+1,x+1],
                     image[y+1,x], image[y+1,x-1], image[y,x-1], image[y-1,x-1]]
                n = sum(p)
                transitions = sum((p[i] == 0 and p[(i+1) % 8] == 1) for i in range(8))
                if not (2 <= n <= 6 and transitions == 1):
                    continue
                if phase == 0:
                    condition = p[0]*p[2]*p[4] == 0 and p[2]*p[4]*p[6] == 0
                else:
                    condition = p[0]*p[2]*p[6] == 0 and p[0]*p[4]*p[6] == 0
                if condition:
                    remove.append((y, x))
            if remove:
                image[tuple(np.asarray(remove).T)] = 0
                changed = True
    return image.astype(bool)


def method_m1(points, voxel):
    # PCA determines the rotor plane.  The smallest-variance axis is discarded.
    center = points.mean(axis=0)
    _, _, vh = np.linalg.svd(points - center, full_matrices=False)
    basis = vh[:2]
    uv = (points - center) @ basis.T
    lower = uv.min(axis=0) - 2 * voxel
    ij = np.floor((uv - lower) / voxel).astype(int)
    shape = tuple(ij.max(axis=0) + 3)
    image = np.zeros(shape, dtype=bool)
    image[ij[:, 0], ij[:, 1]] = True
    image = ndimage.binary_closing(image, iterations=2)
    image = ndimage.binary_dilation(image, iterations=1)
    thin = zhang_suen(image)
    pixels = np.argwhere(thin)
    xyz = center + (pixels * voxel + lower) @ basis
    lookup = {tuple(pixel): i for i, pixel in enumerate(pixels)}
    edges = []
    occupied = set(map(tuple, pixels.tolist()))
    for i, pixel in enumerate(pixels):
        for delta in ((1,0),(0,1),(1,1),(1,-1)):
            other = tuple(pixel + delta)
            if other in lookup:
                # Add a diagonal only when it is the sole way to connect the
                # pixels. This avoids the tiny triangular cycles produced by
                # an unconditional 8-neighborhood graph.
                if delta[0] and delta[1]:
                    side_a = (int(pixel[0] + delta[0]), int(pixel[1]))
                    side_b = (int(pixel[0]), int(pixel[1] + delta[1]))
                    if side_a in occupied or side_b in occupied:
                        continue
                edges.append((i, lookup[other]))
    skeleton = Skeleton(xyz, np.asarray(edges, dtype=int).reshape((-1, 2)))
    skeleton = merge_nodes_near_point(skeleton, np.zeros(3), radius=max(3.0, 15.0 * voxel))
    return compress_degree_two_chains(skeleton)


def occupied_voxels(points, voxel):
    origin = points.min(axis=0) - voxel
    keys = np.unique(np.floor((points - origin) / voxel).astype(int), axis=0)
    return origin, keys


def thin_voxels_3d(grid):
    """Sequential simple-point thinning with six directional subiterations."""
    result = grid.copy()
    structure26 = ndimage.generate_binary_structure(3, 3)
    directions = ((1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1))
    for _ in range(256):
        removed_total = 0
        for direction in directions:
            shifted = np.roll(result, shift=direction, axis=(0, 1, 2))
            # np.roll wraps; clearing the relevant boundary prevents wraparound.
            if direction[0] == 1: shifted[0, :, :] = True
            if direction[0] == -1: shifted[-1, :, :] = True
            if direction[1] == 1: shifted[:, 0, :] = True
            if direction[1] == -1: shifted[:, -1, :] = True
            if direction[2] == 1: shifted[:, :, 0] = True
            if direction[2] == -1: shifted[:, :, -1] = True
            candidates = np.argwhere(result & ~shifted)
            removed = 0
            for key in candidates:
                x, y, z = map(int, key)
                x0, x1 = max(0, x-1), min(result.shape[0], x+2)
                y0, y1 = max(0, y-1), min(result.shape[1], y+2)
                z0, z1 = max(0, z-1), min(result.shape[2], z+2)
                local = result[x0:x1, y0:y1, z0:z1].copy()
                center = (x-x0, y-y0, z-z0)
                neighbors = int(local.sum()) - 1
                if neighbors <= 1:
                    continue
                local[center] = False
                # A simple foreground point may be removed without splitting
                # the local 26-connected object.
                if ndimage.label(local, structure=structure26)[1] == 1:
                    result[x, y, z] = False
                    removed += 1
            removed_total += removed
        if removed_total == 0:
            break
    return result


def voxel_grid_graph(keys, xyz):
    lookup = {tuple(key): i for i, key in enumerate(keys)}
    edges = []
    offsets = [(a,b,c) for a in (-1,0,1) for b in (-1,0,1) for c in (-1,0,1)
               if (a,b,c) != (0,0,0)]
    for i, key in enumerate(keys):
        for offset in offsets:
            other = tuple(key + offset)
            j = lookup.get(other)
            if j is not None and i < j:
                # As in M1, prefer axis connections and use diagonals only if
                # no shorter occupied bridge exists.
                edges.append((i, j))
    candidate = Skeleton(xyz, np.asarray(edges, dtype=int).reshape((-1, 2)))
    # A voxel skeleton can contain diagonal cliques. Its MST preserves all
    # vertices and connectivity while eliminating those artificial cycles.
    graph = candidate.graph()
    for a, b in graph.edges():
        graph[a][b]["weight"] = float(np.linalg.norm(xyz[a] - xyz[b]))
    forest = nx.minimum_spanning_tree(graph, weight="weight")
    result = Skeleton(xyz, np.asarray(list(forest.edges()), dtype=int).reshape((-1, 2)))
    return connect_skeleton_components(result)


def method_m2(points, voxel):
    # Genuine topology-preserving simple-point deletion on the 3-D occupancy.
    origin, keys = occupied_voxels(points, voxel)
    shape = keys.max(axis=0) + 3
    grid = np.zeros(shape, dtype=bool)
    grid[tuple(keys.T)] = True
    grid = ndimage.binary_closing(grid, structure=ndimage.generate_binary_structure(3, 2))
    thin = thin_voxels_3d(grid)
    thin_keys = np.argwhere(thin)
    xyz = origin + (thin_keys + 0.5) * voxel
    skeleton = voxel_grid_graph(thin_keys, xyz)
    skeleton = merge_nodes_near_point(skeleton, np.zeros(3), radius=max(4.0, 20.0 * voxel))
    return compress_degree_two_chains(skeleton)


def method_m3(points, voxel):
    # TEASAR-style farthest geodesic path extraction on occupied voxel centers.
    origin, keys = occupied_voxels(points, voxel)
    xyz = origin + (keys + 0.5) * voxel
    if len(xyz) < 2:
        return Skeleton(xyz, np.empty((0, 2), dtype=int))
    graph = mst_skeleton(xyz, 12).graph()
    # wind_generator_rotor_link is located at the hub, so its origin is a much
    # stronger and more stable root prior than the median of a partial scan.
    root = int(np.argmin(np.linalg.norm(xyz, axis=1)))
    lengths = nx.single_source_dijkstra_path_length(graph, root,
        weight=lambda a, b, _: float(np.linalg.norm(xyz[a] - xyz[b])))
    selected_edges = set()
    selected_directions = []
    endpoints = [node for node, degree in graph.degree() if degree == 1 and node != root]
    for endpoint in sorted(endpoints, key=lambda node: lengths.get(node, 0.0), reverse=True):
        direction = xyz[endpoint] - xyz[root]
        norm = np.linalg.norm(direction)
        if norm < 1e-9:
            continue
        direction /= norm
        # Adjacent surface leaves on one physical blade have almost the same
        # direction. Keep the longest representative of each angular sector.
        if any(float(np.dot(direction, previous)) > 0.82
               for previous in selected_directions):
            continue
        path = nx.shortest_path(graph, endpoint, root,
            weight=lambda a, b, _: float(np.linalg.norm(xyz[a] - xyz[b])))
        for a, b in zip(path[:-1], path[1:]):
            selected_edges.add(tuple(sorted((a, b))))
        selected_directions.append(direction)
        if len(selected_directions) == 3:
            break
    used = sorted({n for edge in selected_edges for n in edge} | {root})
    remap = {old: new for new, old in enumerate(used)}
    edges = np.asarray([(remap[a], remap[b]) for a, b in selected_edges], dtype=int)
    skeleton = Skeleton(xyz[used], edges.reshape((-1, 2)))
    skeleton = merge_nodes_near_point(skeleton, np.zeros(3), radius=max(4.0, 20.0 * voxel))
    return compress_degree_two_chains(keep_longest_root_branches(skeleton, 3))


def method_m4(points, voxel):
    center = np.zeros(3)
    radius = np.linalg.norm(points - center, axis=1)
    bins = np.floor(radius / max(2 * voxel, 1e-6)).astype(int)
    nodes, layer_ids = [center], [-1]
    for layer in sorted(np.unique(bins)):
        subset = points[bins == layer]
        if len(subset) < 3:
            continue
        labels = DBSCAN(eps=max(3 * voxel, 0.3), min_samples=3).fit_predict(subset)
        for label in sorted(set(labels) - {-1}):
            nodes.append(subset[labels == label].mean(axis=0))
            layer_ids.append(int(layer))
    nodes = np.asarray(nodes)
    edges = []
    for index in range(1, len(nodes)):
        candidates = [j for j in range(index) if layer_ids[j] < layer_ids[index]]
        if candidates:
            parent = min(candidates, key=lambda j: np.linalg.norm(nodes[index] - nodes[j]))
            edges.append((parent, index))
    skeleton = Skeleton(nodes, np.asarray(edges, dtype=int).reshape((-1, 2)))
    skeleton = merge_nodes_near_point(skeleton, center, radius=max(4.0, 20.0 * voxel))
    return compress_degree_two_chains(keep_longest_root_branches(skeleton, 3))


def method_m5(points, voxel):
    # Point-cloud Laplacian contraction.  The contracted samples are clustered
    # before graph construction to suppress duplicated centerline points.
    samples = voxel_downsample(points, voxel)
    if len(samples) < 3:
        return Skeleton(samples, np.empty((0, 2), dtype=int))
    original = samples.copy()
    contracted = samples.copy()
    k = min(12, len(samples))
    for iteration in range(32):
        # Pass the query samples explicitly. With X=None scikit-learn adds one
        # neighbor internally to remove the sample itself, which fails for very
        # small online windows when k equals the sample count.
        indices = NearestNeighbors(n_neighbors=k).fit(contracted).kneighbors(
            contracted, return_distance=False)
        means = contracted[indices[:, 1:]].mean(axis=1)
        attraction = min(0.65, 0.10 + 0.022 * iteration)
        contracted = (1.0 - attraction) * contracted + attraction * means
        contracted = 0.992 * contracted + 0.008 * original
    labels = DBSCAN(eps=2.25 * voxel, min_samples=1).fit_predict(contracted)
    nodes = np.asarray([contracted[labels == label].mean(axis=0) for label in np.unique(labels)])
    skeleton = mst_skeleton(nodes, 8)
    skeleton = merge_nodes_near_point(skeleton, np.zeros(3), radius=max(4.0, 20.0 * voxel))
    skeleton = prune_short_branches(skeleton, max(3.0, 15.0 * voxel))
    return compress_degree_two_chains(keep_longest_root_branches(skeleton, 3))


METHODS = {"M1": method_m1, "M2": method_m2, "M3": method_m3,
           "M4": method_m4, "M5": method_m5}


def graph_metrics(skeleton):
    graph = skeleton.graph()
    lengths = [np.linalg.norm(skeleton.points[a] - skeleton.points[b]) for a, b in graph.edges()]
    return {
        "nodes": len(graph), "edges": graph.number_of_edges(),
        "components": nx.number_connected_components(graph) if len(graph) else 0,
        "endpoints": sum(degree == 1 for _, degree in graph.degree()),
        "branchpoints": sum(degree >= 3 for _, degree in graph.degree()),
        "cycles": len(nx.cycle_basis(graph)), "length_m": float(sum(lengths)),
    }


def reference_metrics(skeleton, reference):
    if reference is None or not len(reference) or not len(skeleton.points):
        return {}
    # Metrics must be invariant to graph compression. Densely sample edges
    # instead of comparing only key vertices (e.g. the four nodes of an ideal Y).
    samples = [skeleton.points]
    for a, b in skeleton.edges:
        start, end = skeleton.points[a], skeleton.points[b]
        length = np.linalg.norm(end - start)
        count = max(2, int(math.ceil(length / 0.10)) + 1)
        alpha = np.linspace(0.0, 1.0, count)[:, None]
        samples.append((1.0 - alpha) * start + alpha * end)
    predicted = np.concatenate(samples, axis=0)
    d_pred = cKDTree(reference).query(predicted)[0]
    d_ref = cKDTree(predicted).query(reference)[0]
    return {
        "pred_to_gt_mean_m": float(d_pred.mean()),
        "gt_to_pred_mean_m": float(d_ref.mean()),
        "chamfer_m": float(0.5 * (d_pred.mean() + d_ref.mean())),
        "hausdorff95_m": float(max(np.percentile(d_pred, 95), np.percentile(d_ref, 95))),
        "precision_020": float(np.mean(d_pred <= 0.20)),
        "recall_020": float(np.mean(d_ref <= 0.20)),
    }


def load_reference(path):
    if path is None:
        return None
    delimiter = "," if str(path).endswith(".csv") else None
    try:
        array = np.loadtxt(path, delimiter=delimiter)
    except ValueError:
        array = np.loadtxt(path, delimiter=delimiter, skiprows=1)
    return np.atleast_2d(array)[:, :3]


def save_ply(path, skeleton):
    with open(path, "w", encoding="utf-8") as stream:
        stream.write("ply\nformat ascii 1.0\n")
        stream.write(f"element vertex {len(skeleton.points)}\n")
        stream.write("property float x\nproperty float y\nproperty float z\n")
        stream.write(f"element edge {len(skeleton.edges)}\n")
        stream.write("property int vertex1\nproperty int vertex2\nend_header\n")
        for point in skeleton.points:
            stream.write("%.7g %.7g %.7g\n" % tuple(point))
        for edge in skeleton.edges:
            stream.write("%d %d\n" % tuple(edge))


def save_preview(path, cloud, results, reference=None):
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/rotor_skeleton_mpl")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, len(results), figsize=(4 * len(results), 4), squeeze=False)
    center = cloud.mean(axis=0)
    _, _, vh = np.linalg.svd(cloud - center, full_matrices=False)
    basis = vh[:2]
    cloud2 = (cloud - center) @ basis.T
    for axis, (name, skeleton) in zip(axes[0], results.items()):
        axis.scatter(cloud2[:, 0], cloud2[:, 1], s=1, c="0.8", rasterized=True)
        projected = (skeleton.points - center) @ basis.T
        for a, b in skeleton.edges:
            axis.plot(projected[[a,b], 0], projected[[a,b], 1], "r-", lw=1)
        axis.scatter(projected[:, 0], projected[:, 1], s=4, c="red")
        if reference is not None:
            gt = (reference - center) @ basis.T
            axis.scatter(gt[:, 0], gt[:, 1], s=2, c="lime", label="GT")
        axis.set_title(name); axis.axis("equal"); axis.grid(alpha=0.2)
    fig.tight_layout(); fig.savefig(path, dpi=160); plt.close(fig)


def run(args):
    config = Config(voxel=args.voxel, window=args.window, stride=args.stride,
                    min_branch_length=args.min_branch_length,
                    max_points=args.max_points, random_seed=args.seed)
    rng = np.random.default_rng(config.random_seed)
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    reference = load_reference(args.reference)
    frames = load_aligned_frames(args.bag, args.topic, args.start, args.duration)
    method_names = list(METHODS) if args.methods == "all" else args.methods.split(",")
    unknown = set(method_names) - set(METHODS)
    if unknown:
        raise ValueError("Unknown methods: " + ", ".join(sorted(unknown)))
    rows = []
    for window_id, (window_start, raw) in enumerate(make_windows(frames, config.window, config.stride)):
        cloud = preprocess(raw, config, rng)
        if len(cloud) < 10:
            continue
        results = {}
        for method_name in method_names:
            begin = time.perf_counter()
            skeleton = METHODS[method_name](cloud, config.voxel)
            skeleton = prune_short_branches(skeleton, config.min_branch_length)
            elapsed = time.perf_counter() - begin
            results[method_name] = skeleton
            metrics = {"window_id": window_id, "start_s": window_start,
                       "method": method_name, "input_points": len(cloud),
                       "runtime_s": elapsed}
            metrics.update(graph_metrics(skeleton))
            metrics.update(reference_metrics(skeleton, reference))
            rows.append(metrics)
            save_ply(output / f"window_{window_id:03d}_{method_name}.ply", skeleton)
            print(f"window={window_id:03d} method={method_name} points={len(cloud)} "
                  f"nodes={len(skeleton.points)} time={elapsed:.3f}s")
        save_preview(output / f"window_{window_id:03d}.png", cloud, results, reference)
    if not rows:
        raise RuntimeError("No complete windows were produced; reduce --window or increase --duration")
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with open(output / "metrics.csv", "w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader(); writer.writerows(rows)
    with open(output / "run_config.json", "w", encoding="utf-8") as stream:
        json.dump({**vars(args), **vars(config)}, stream, indent=2, ensure_ascii=False, default=str)
    print(f"Results written to {output}")


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("bag", type=Path)
    result.add_argument("--topic", default="/wtb/cloud_without_tower")
    result.add_argument("--output", default="rotor_skeleton_experiment/results/latest")
    result.add_argument("--methods", default="all", help="all or comma-separated M1,M2,...")
    result.add_argument("--start", type=float, default=0.0, help="seconds relative to first cloud")
    result.add_argument("--duration", type=float)
    result.add_argument("--window", type=float, default=5.0)
    result.add_argument("--stride", type=float, default=5.0)
    result.add_argument("--voxel", type=float, default=0.20)
    result.add_argument("--min-branch-length", type=float, default=0.60)
    result.add_argument("--max-points", type=int, default=30000)
    result.add_argument("--reference", type=Path, help="optional Nx3 GT centerline CSV/TXT in rotor frame")
    result.add_argument("--seed", type=int, default=7)
    return result


if __name__ == "__main__":
    run(parser().parse_args())
