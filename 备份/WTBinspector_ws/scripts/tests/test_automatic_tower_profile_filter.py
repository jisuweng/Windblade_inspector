#!/usr/bin/env python3
"""Offline synthetic checks for automatic_tower_profile_filter."""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from automatic_tower_profile_filter import (  # noqa: E402
    AutomaticTowerProfileFilter, TowerProfileEstimator, build_parser)


def run():
    args = build_parser().parse_args([])
    rng = np.random.default_rng(123)
    center = np.asarray((2.0, -3.0))
    tower_parts = []
    for z in np.arange(1.0, 30.0, 0.5):
        radius = 1.0 + math.exp(-z / 17.0)
        angles = rng.uniform(-1.25, 1.25, 70)
        xy = center + radius * np.column_stack((np.cos(angles), np.sin(angles)))
        tower_parts.append(np.hstack((xy + rng.normal(0.0, 0.025, xy.shape),
                                      np.full((angles.size, 1), z) + rng.normal(0.0, 0.025, (angles.size, 1)))))
    tower = np.vstack(tower_parts)
    outliers = np.column_stack((rng.uniform(-8.0, 8.0, 1500),
                                rng.uniform(-9.0, 5.0, 1500),
                                rng.uniform(0.5, 30.0, 1500)))
    estimator = TowerProfileEstimator(args, rng)
    model = estimator.fit(np.vstack((tower, outliers)), 0.0)
    if model is None or np.linalg.norm(model.center_xy - center) > 0.20:
        raise RuntimeError("bootstrap model fit failed")

    upper_parts = []
    for z in np.arange(30.0, 70.0, 0.5):
        radius = max(1.0, 1.0 + math.exp(-z / 17.0))
        angles = rng.uniform(-1.1, 1.1, 50)
        xy = center + radius * np.column_stack((np.cos(angles), np.sin(angles)))
        upper_parts.append(np.hstack((xy + rng.normal(0.0, 0.025, xy.shape),
                                      np.full((angles.size, 1), z) + rng.normal(0.0, 0.02, (angles.size, 1)))))
    upper_tower = np.vstack(upper_parts)
    for z0 in np.arange(30.0, 70.0, 2.0):
        estimator.track(model, upper_tower[(upper_tower[:, 2] >= z0) & (upper_tower[:, 2] < z0 + 4.0)])

    node = object.__new__(AutomaticTowerProfileFilter)
    node.args, node.estimator, node.model = args, estimator, model
    node.tower_frozen = False
    node.occlusion_frames = node.occlusion_outer_points = node.occlusion_shell_points = 0
    node.occlusion_outer_fraction = 0.0
    node.occlusion_missing_bins = node.occlusion_jump_bins = node.occlusion_signals = 0
    node.state = "LEARNING_TOWER"
    axis_reference = node.tower_axis_reference_point()
    expected_top_z = (model.origin_z +
                      (max(model.confirmed) + 0.5) * model.bin_size)
    if (axis_reference is None or
            np.linalg.norm(axis_reference[:2] - model.center_xy) > 1.0e-12 or
            abs(axis_reference[2] - expected_top_z) > 1.0e-12):
        raise RuntimeError("tower-axis rest-angle reference is incorrect")

    class Recorder:
        def __init__(self):
            self.messages = []

        def publish(self, message):
            self.messages.append(message)

    node.axis_reference_generation = 37
    node.axis_reference_pub = Recorder()
    node.axis_reference_identity_pub = Recorder()
    reference_stamp = __import__("rospy").Time(123, 456)
    node.publish_axis_reference(reference_stamp, "/map")
    published_reference = node.axis_reference_pub.messages[-1]
    published_identity = node.axis_reference_identity_pub.messages[-1]
    if (published_identity.seq != 37 or
            published_identity.stamp != published_reference.header.stamp or
            published_identity.frame_id != published_reference.header.frame_id or
            published_identity.frame_id != "map"):
        raise RuntimeError("tower-axis reference identity was not committed atomically")
    node._publish_axis_reference_invalid(reference_stamp)
    if (node.axis_reference_identity_pub.messages[-1].seq != 0 or
            not math.isnan(node.axis_reference_pub.messages[-1].point.x)):
        raise RuntimeError("tower-axis reference invalidation did not clear latched state")
    test_bin = max(model.confirmed) - 2
    test_z = model.origin_z + (test_bin + 0.5) * model.bin_size
    normal_cloud = upper_tower[np.abs(upper_tower[:, 2] - test_z) <= 3.0]
    for _ in range(args.occlusion_consecutive_frames):
        node.update_tower_freeze_state(normal_cloud, np.asarray((model.center_xy[0], model.center_xy[1], test_z)))
    if node.tower_frozen:
        raise RuntimeError("continuous tower cloud incorrectly froze model")

    node.occlusion_frames = 0
    shell_angles, outer_angles = np.linspace(-1.0, 1.0, 40), np.linspace(-1.0, 1.0, 100)
    shell_parts, outer_parts = [], []
    for offset in (-1.25, -0.75, -0.25, 0.25):
        z = test_z + offset
        radius, _ = model.radius_for_bin(int(model.bin_indices(np.asarray((z,)))[0]), args)
        shell_parts.append(np.column_stack((model.center_xy[0] + radius * np.cos(shell_angles), model.center_xy[1] + radius * np.sin(shell_angles), np.full(shell_angles.size, z))))
        outer_parts.append(np.column_stack((model.center_xy[0] + (radius + 0.8) * np.cos(outer_angles), model.center_xy[1] + (radius + 0.8) * np.sin(outer_angles), np.full(outer_angles.size, z))))
    for _ in range(args.occlusion_consecutive_frames):
        node.update_tower_freeze_state(np.vstack((np.vstack(shell_parts), np.vstack(outer_parts))),
                                       np.asarray((model.center_xy[0], model.center_xy[1], test_z)))
    if not node.tower_frozen:
        raise RuntimeError("persistent layered cloud did not freeze model")

    # 默认薄壳过滤必须删除塔筒表面，同时保留与塔筒投影完全重合、
    # 位于圆柱内部的停机叶片回波；实体过滤会把该叶片一起删除。
    radius, _ = model.radius_for_bin(test_bin, args)
    overlap_points = np.asarray((
        (model.center_xy[0] + radius, model.center_xy[1], test_z),
        (model.center_xy[0] + 0.25 * radius, model.center_xy[1], test_z),
        (model.center_xy[0] + radius + 1.0, model.center_xy[1], test_z),
    ), dtype=np.float64)
    args.remove_solid_tower = False
    shell_mask = node.filter_mask(overlap_points)
    if shell_mask.tolist() != [True, False, False]:
        raise RuntimeError("shell-only filtering did not preserve overlapping blade interior")
    args.remove_solid_tower = True
    solid_mask = node.filter_mask(overlap_points)
    if solid_mask.tolist() != [True, True, False]:
        raise RuntimeError("solid tower filtering regression")
    args.remove_solid_tower = False
    print("automatic tower profile test passed")


if __name__ == "__main__":
    run()
