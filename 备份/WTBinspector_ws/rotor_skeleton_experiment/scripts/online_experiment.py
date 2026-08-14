#!/usr/bin/env python3
"""Run online-window and task-state experiments for M1, M4 and M5."""

import argparse
import csv
import itertools
import json
import math
import time
from collections import deque
from pathlib import Path

import networkx as nx
import numpy as np
from scipy.spatial import cKDTree

from rotor_skeleton_benchmark import Config, METHODS, graph_metrics
from rotor_skeleton_benchmark import load_aligned_frames, preprocess, prune_short_branches


WINDOWS = [(0.5, 0.1), (1.0, 0.1), (2.0, 0.2), (5.0, 0.5)]
METHOD_NAMES = ("M1", "M4", "M5")


def percentile(values, q):
    return float(np.percentile(values, q)) if values else math.nan


def load_labeled_reference(path):
    values = np.loadtxt(path, delimiter=",", skiprows=1)
    return {int(label): values[values[:, 3] == label, :3]
            for label in sorted(set(values[:, 3].astype(int)))}


class StageAnnotator:
    """Geometry-derived task stages, independent of the tested extractor."""

    def __init__(self, frames, reference, match_radius=2.0,
                 min_matches=8, visible_span=2.0):
        self.frames = frames
        self.trees = {blade: cKDTree(points) for blade, points in reference.items()}
        self.match_radius = match_radius
        self.min_matches = min_matches
        self.visible_span = visible_span
        self.cache = {}

    def instantaneous(self, stamp):
        key = round(stamp, 3)
        if key in self.cache:
            return self.cache[key]
        clouds = [points for t, points in self.frames
                  if stamp - 1.0 < t <= stamp and len(points)]
        if not clouds:
            result = ("TOWER_ONLY", 0)
        else:
            cloud = np.concatenate(clouds, axis=0)
            visible = 0
            radius = np.linalg.norm(cloud, axis=1)
            for tree in self.trees.values():
                distance = tree.query(cloud, k=1)[0]
                matched = radius[distance <= self.match_radius]
                if len(matched) >= self.min_matches and np.ptp(matched) >= self.visible_span:
                    visible += 1
            result = ("ROTOR_COMPLETE" if visible == 3 else
                      "ROTOR_PARTIAL" if visible else "TOWER_ONLY", visible)
        self.cache[key] = result
        return result

    def annotate_timeline(self, stamps):
        raw = [self.instantaneous(stamp) for stamp in stamps]
        active = [i for i, (stage, _) in enumerate(raw) if stage != "TOWER_ONLY"]
        if not active:
            return [("TOWER_ONLY", count) for _, count in raw]
        first, last = min(active), max(active)
        output = []
        for index, (stage, count) in enumerate(raw):
            if index < first:
                stage = "TOWER_ONLY"
            elif index > last:
                stage = "AFTER_ROTOR"
            elif stage == "TOWER_ONLY":
                # A brief loss between rotor observations is partial, not a
                # return to the tower-only task phase.
                stage = "ROTOR_PARTIAL"
            output.append((stage, count))
        return output


def branch_observation(skeleton):
    metrics = graph_metrics(skeleton)
    result = {
        **metrics, "rotor_candidate": False, "confidence": 0.0,
        "hub": np.full(3, np.nan), "directions": np.empty((0, 3)),
        "branch_lengths": np.empty(0),
    }
    if not len(skeleton.points):
        return result
    graph = skeleton.graph()
    hub = int(np.argmin(np.linalg.norm(skeleton.points, axis=1)))
    result["hub"] = skeleton.points[hub]
    leaves = [node for node, degree in graph.degree() if degree == 1 and node != hub]
    branches = []
    for leaf in leaves:
        try:
            path = nx.shortest_path(graph, hub, leaf)
        except nx.NetworkXNoPath:
            continue
        length = sum(np.linalg.norm(skeleton.points[a] - skeleton.points[b])
                     for a, b in zip(path[:-1], path[1:]))
        vector = skeleton.points[leaf] - skeleton.points[hub]
        norm = np.linalg.norm(vector)
        if norm > 1e-9:
            branches.append((length, vector / norm))
    branches.sort(key=lambda item: item[0], reverse=True)
    if len(branches) >= 3:
        result["branch_lengths"] = np.asarray([item[0] for item in branches[:3]])
        result["directions"] = np.asarray([item[1] for item in branches[:3]])
    topology_ok = (metrics["components"] == 1 and metrics["endpoints"] == 3
                   and metrics["branchpoints"] == 1 and metrics["cycles"] == 0)
    hub_ok = float(np.linalg.norm(result["hub"])) <= 1.0
    length_ok = False
    angles_ok = False
    if len(result["branch_lengths"]) == 3:
        lengths = result["branch_lengths"]
        length_ok = float(lengths.min()) >= 2.0 and float(lengths.max()/lengths.min()) <= 4.0
        angles = [math.degrees(math.acos(np.clip(np.dot(a, b), -1.0, 1.0)))
                  for a, b in itertools.combinations(result["directions"], 2)]
        angles_ok = all(95.0 <= angle <= 145.0 for angle in angles)
    checks = [topology_ok, hub_ok, length_ok, angles_ok]
    result["confidence"] = sum(checks) / len(checks)
    result["rotor_candidate"] = all(checks)
    return result


def matched_direction_change(previous, current):
    if len(previous) != 3 or len(current) != 3:
        return math.inf
    best = math.inf
    for order in itertools.permutations(range(3)):
        changes = [math.degrees(math.acos(np.clip(
            np.dot(previous[i], current[order[i]]), -1.0, 1.0))) for i in range(3)]
        best = min(best, max(changes))
    return best


class ConfirmationState:
    def __init__(self):
        self.votes = deque(maxlen=5)
        self.confirmed = False
        self.previous_hub = None
        self.previous_directions = None

    def update(self, observation):
        stable = bool(observation["rotor_candidate"])
        if stable and self.previous_hub is not None:
            stable &= np.linalg.norm(observation["hub"] - self.previous_hub) <= 0.5
            stable &= matched_direction_change(
                self.previous_directions, observation["directions"]) <= 10.0
        if observation["rotor_candidate"]:
            self.previous_hub = observation["hub"].copy()
            self.previous_directions = observation["directions"].copy()
        self.votes.append(bool(stable))
        previous = self.confirmed
        positives = sum(self.votes)
        if not self.confirmed and len(self.votes) == 5 and positives >= 4:
            self.confirmed = True
        elif self.confirmed and positives < 2:
            self.confirmed = False
        return self.confirmed, (not previous and self.confirmed), (previous and not self.confirmed), stable


def window_cloud(frames, stamp, window):
    selected = [points for t, points in frames if stamp - window < t <= stamp and len(points)]
    return np.concatenate(selected, axis=0) if selected else np.empty((0, 3))


def stable_confirmation_time(rows, hold_seconds=2.0):
    for row in rows:
        if not row["rotor_confirmed"]:
            continue
        end = row["stamp_s"] + hold_seconds
        future = [item for item in rows if row["stamp_s"] <= item["stamp_s"] <= end]
        if future and future[-1]["stamp_s"] >= end - 1e-6:
            if sum(item["rotor_confirmed"] for item in future) / len(future) >= 0.8:
                return row["stamp_s"]
    return math.nan


def summarize(rows, method, window, stride, bag_label):
    partial = [r["stamp_s"] for r in rows if r["stage"] in ("ROTOR_PARTIAL", "ROTOR_COMPLETE")]
    complete = [r["stamp_s"] for r in rows if r["stage"] == "ROTOR_COMPLETE"]
    candidates = [r["stamp_s"] for r in rows if r["rotor_candidate"]]
    t0 = min(partial) if partial else math.nan
    tfull = min(complete) if complete else math.nan
    tcandidate = min(candidates) if candidates else math.nan
    tconfirm = stable_confirmation_time(rows)
    complete_rows = [r for r in rows if r["stage"] == "ROTOR_COMPLETE"]
    tower_rows = [r for r in rows if r["stage"] == "TOWER_ONLY"]
    false_events = sum(r["confirm_rising"] for r in tower_rows)
    times = [r["processing_time_ms"] for r in rows]
    return {
        "bag": bag_label, "method": method, "window_s": window, "stride_s": stride,
        "updates": len(rows), "t0_s": t0, "tfull_s": tfull,
        "first_candidate_s": tcandidate,
        "candidate_delay_from_t0_s": tcandidate-t0 if math.isfinite(tcandidate) and math.isfinite(t0) else math.nan,
        "stable_confirm_s": tconfirm,
        "confirm_delay_from_t0_s": tconfirm-t0 if math.isfinite(tconfirm) and math.isfinite(t0) else math.nan,
        "confirm_delay_from_full_s": tconfirm-tfull if math.isfinite(tconfirm) and math.isfinite(tfull) else math.nan,
        "complete_confirm_rate": (sum(r["rotor_confirmed"] for r in complete_rows)/len(complete_rows)
                                  if complete_rows else math.nan),
        "tower_candidate_rate": (sum(r["rotor_candidate"] for r in tower_rows)/len(tower_rows)
                                 if tower_rows else math.nan),
        "false_confirm_events": false_events,
        "false_confirm_duration_s": sum(r["rotor_confirmed"] for r in tower_rows)*stride,
        "processing_median_ms": percentile(times, 50),
        "processing_p95_ms": percentile(times, 95),
        "processing_max_ms": max(times) if times else math.nan,
        "deadline_miss_rate": sum(value > stride*1000 for value in times)/len(times) if times else math.nan,
    }


def write_rows(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = list(rows[0]) if rows else []
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader(); writer.writerows(rows)


def run(args):
    frames = load_aligned_frames(args.bag, args.topic)
    reference = load_labeled_reference(args.reference)
    annotator = StageAnnotator(frames, reference)
    output = Path(args.output)
    methods = METHOD_NAMES if args.methods == "all" else tuple(args.methods.split(","))
    configs = WINDOWS if args.windows == "all" else [tuple(map(float, item.split(":")))
                                                       for item in args.windows.split(",")]
    all_summaries = []
    rng = np.random.default_rng(args.seed)
    for window, stride in configs:
        first, last = frames[0][0], frames[-1][0]
        stamps = np.arange(first + window, last + 1e-9, stride)
        stages = annotator.annotate_timeline(stamps)
        clouds = []
        for stamp in stamps:
            raw = window_cloud(frames, stamp, window)
            clouds.append(preprocess(raw, Config(voxel=args.voxel,
                min_branch_length=args.min_branch_length, max_points=args.max_points), rng)
                          if len(raw) else np.empty((0, 3)))
        for method in methods:
            state = ConfirmationState()
            rows = []
            print(f"RUN bag={args.label} method={method} window={window:.1f} stride={stride:.1f}")
            for stamp, cloud, (stage, visible) in zip(stamps, clouds, stages):
                started = time.perf_counter()
                if len(cloud) >= 10:
                    skeleton = METHODS[method](cloud, args.voxel)
                    skeleton = prune_short_branches(skeleton, args.min_branch_length)
                    observation = branch_observation(skeleton)
                else:
                    observation = branch_observation(
                        type("EmptySkeleton", (), {"points": np.empty((0,3)),
                             "edges": np.empty((0,2), dtype=int),
                             "graph": lambda self: nx.Graph()})())
                processing_ms = (time.perf_counter() - started) * 1000
                confirmed, rising, falling, stable = state.update(observation)
                directions = observation["directions"].reshape(-1).tolist()
                directions += [math.nan] * (9 - len(directions))
                hub = observation["hub"].tolist()
                rows.append({
                    "stamp_s": float(stamp), "stage": stage, "visible_branches": visible,
                    "input_points": len(cloud), "rotor_candidate": observation["rotor_candidate"],
                    "stable_candidate": stable, "rotor_confirmed": confirmed,
                    "confirm_rising": rising, "confirm_falling": falling,
                    "confidence": observation["confidence"], "processing_time_ms": processing_ms,
                    "components": observation["components"], "endpoints": observation["endpoints"],
                    "branchpoints": observation["branchpoints"], "cycles": observation["cycles"],
                    "hub_x": hub[0], "hub_y": hub[1], "hub_z": hub[2],
                    **{f"direction_{i//3}_{'xyz'[i%3]}": value for i, value in enumerate(directions)},
                })
            log_path = output / "logs" / f"{args.label}_{method}_w{window:g}_s{stride:g}.csv"
            write_rows(log_path, rows)
            summary = summarize(rows, method, window, stride, args.label)
            all_summaries.append(summary)
            print("  candidate_delay=%.2f confirm_delay=%.2f rate=%.3f false=%d p95=%.1fms" % (
                summary["candidate_delay_from_t0_s"], summary["confirm_delay_from_t0_s"],
                summary["complete_confirm_rate"], summary["false_confirm_events"],
                summary["processing_p95_ms"]))
    write_rows(output / f"summary_{args.label}.csv", all_summaries)
    with (output / f"config_{args.label}.json").open("w", encoding="utf-8") as stream:
        json.dump(vars(args), stream, indent=2, default=str)


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("bag", type=Path)
    result.add_argument("--reference", type=Path, required=True)
    result.add_argument("--label", required=True)
    result.add_argument("--output", default="rotor_skeleton_experiment/results/online_windows")
    result.add_argument("--topic", default="/wtb/cloud_without_tower")
    result.add_argument("--methods", default="all")
    result.add_argument("--windows", default="all", help="all or window:stride,...")
    result.add_argument("--voxel", type=float, default=0.20)
    result.add_argument("--min-branch-length", type=float, default=0.60)
    result.add_argument("--max-points", type=int, default=30000)
    result.add_argument("--seed", type=int, default=7)
    return result


if __name__ == "__main__":
    run(parser().parse_args())
