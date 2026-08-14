#!/usr/bin/env python3
"""Offline geometry checks for the lightweight climb-stop rotor fit.

The production node only sees tower-free cloud data near the turbine top.
These deterministic synthetic clouds exercise its largest-component, PCA-plane
and three-direction angular-KMeans path without starting a ROS node.
"""

import math
import os
import sys
from types import SimpleNamespace

import numpy as np


sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cluster_stop_climb import ClusterStopClimb  # noqa: E402


def make_detector(angle_tolerance=25.0):
    """Build only the attributes used by the offline geometry helpers."""
    detector = object.__new__(ClusterStopClimb)
    detector.args = SimpleNamespace(
        cluster_radius=0.65,
        min_cluster_points=12,
        min_direction_points=12,
        voxel_size=0.20,
        angular_kmeans_iterations=8,
        min_direction_concentration=0.90,
        blade_angle_tolerance_deg=angle_tolerance,
    )
    return detector


def plane_basis(normal):
    normal = np.asarray(normal, dtype=np.float64)
    normal /= np.linalg.norm(normal)
    helper = np.asarray((1.0, 0.0, 0.0))
    if abs(float(np.dot(helper, normal))) > 0.9:
        helper = np.asarray((0.0, 1.0, 0.0))
    first = np.cross(normal, helper)
    first /= np.linalg.norm(first)
    return first, np.cross(normal, first)


def rotor_cloud(angles_deg, normal=(0.35, -0.40, 0.85), seed=17):
    """Generate connected, wide three-branch returns in an oblique plane."""
    rng = np.random.default_rng(seed)
    hub = np.asarray((7.0, -4.0, 18.0))
    normal = np.asarray(normal, dtype=np.float64)
    normal /= np.linalg.norm(normal)
    first, second = plane_basis(normal)
    pieces = []
    # The hub points keep branches connected while the branch samples provide
    # enough angular support for a realistic voxelised blade return.
    for _ in range(90):
        radius = 0.30 * math.sqrt(float(rng.random()))
        theta = rng.uniform(0.0, 2.0 * math.pi)
        pieces.append(hub + radius * (math.cos(theta) * first + math.sin(theta) * second))
    for angle_deg in angles_deg:
        direction = (math.cos(math.radians(angle_deg)) * first +
                     math.sin(math.radians(angle_deg)) * second)
        sideways = np.cross(normal, direction)
        # 0.20m spacing means every blade joins the hub under the 0.65m
        # Euclidean-cluster radius.  Width/noise make the PCA test nontrivial.
        for radius in np.arange(0.20, 7.2, 0.20):
            for _ in range(3):
                pieces.append(hub + radius * direction +
                              rng.normal(0.0, 0.075) * sideways +
                              rng.normal(0.0, 0.025) * normal)
    return np.asarray(pieces, dtype=np.float64), hub, np.asarray(normal) / np.linalg.norm(normal)


def assert_close(value, expected, tolerance, label):
    if abs(float(value) - float(expected)) > tolerance:
        raise RuntimeError("%s: got %.3f, expected %.3f +/- %.3f" %
                           (label, value, expected, tolerance))


def run():
    detector = make_detector()

    # Connectivity is transitive: neighbouring links may be shorter than the
    # radius even when the two ends of a chain are farther apart.
    chain = np.column_stack((np.arange(20, dtype=np.float64) * 0.50,
                             np.zeros(20), np.zeros(20)))
    isolated = np.asarray((50.0, 50.0, 50.0))
    connected = detector.largest_cluster(np.vstack((chain, isolated)))
    if connected is None or len(connected) != len(chain):
        raise RuntimeError("largest_cluster broke a transitive radius chain")

    rotor, hub, expected_normal = rotor_cloud((8.0, 128.0, 248.0))
    # A closer-looking but smaller unrelated object must not influence the
    # maximum-cluster-only detector.
    clutter = np.asarray((30.0, 30.0, 3.0)) + np.random.default_rng(9).normal(
        0.0, 0.12, size=(60, 3))
    largest = detector.largest_cluster(np.vstack((clutter, rotor)))
    if largest is None or len(largest) != len(rotor):
        raise RuntimeError("largest_cluster did not select the connected rotor")

    result = detector.fit_rotor(largest)
    if result is None:
        raise RuntimeError("valid oblique three-blade rotor was rejected")
    if result["point_count"] != len(rotor):
        raise RuntimeError("rotor result lost its selected-cluster point count")
    if len(result["directions"]) != 3 or len(result["direction_centers"]) != 3:
        raise RuntimeError("rotor result does not expose exactly three directions")
    if min(result["direction_counts"]) < 100:
        raise RuntimeError("angular fit assigned too few points to one blade")
    if min(result["direction_concentrations"]) < 0.98:
        raise RuntimeError("valid blade directions were not angularly concentrated")
    if np.linalg.norm(np.asarray(result["hub"]) - hub) > 0.20:
        raise RuntimeError("cluster center is not a stable hub estimate")
    for gap in result["angles"]:
        assert_close(gap, 120.0, 7.0, "three-direction angular gap")
    normal_alignment = abs(float(np.dot(result["normal"], expected_normal)))
    if normal_alignment < 0.995:
        raise RuntimeError("PCA plane normal does not match the oblique rotor plane")

    # Three strong directions which are not approximately 120 degrees apart
    # must fail even though they form a single, large, planar component.
    invalid, _, _ = rotor_cloud((0.0, 48.0, 182.0), seed=23)
    if detector.fit_rotor(invalid) is not None:
        raise RuntimeError("non-120-degree three-direction component was accepted")

    two_blades, _, _ = rotor_cloud((0.0, 180.0), seed=31)
    if detector.fit_rotor(two_blades) is not None:
        raise RuntimeError("two-direction component was accepted as a rotor")

    # Angular KMeans always produces three labels, even for a diffuse planar
    # cloud.  Concentration must distinguish such clutter from three blades.
    rng = np.random.default_rng(41)
    clutter_angles = rng.uniform(0.0, 2.0 * math.pi, 300)
    clutter_radii = 7.0 * np.sqrt(rng.random(300))
    planar_clutter = np.column_stack((
        clutter_radii * np.cos(clutter_angles),
        clutter_radii * np.sin(clutter_angles),
        rng.normal(0.0, 0.02, 300),
    ))
    if detector.fit_rotor(planar_clutter) is not None:
        raise RuntimeError("diffuse planar clutter was accepted as three blades")

    # The old four-cluster detector required evidence from every blade.  The
    # simplified detector must not reinterpret one total 12-point cloud as
    # three sufficiently observed directions.
    sparse = []
    for angle_deg in (0.0, 120.0, 240.0):
        angle = math.radians(angle_deg)
        for radius in (1.0, 2.0, 3.0, 4.0):
            sparse.append((radius * math.cos(angle),
                           radius * math.sin(angle), 0.0))
    if detector.fit_rotor(np.asarray(sparse)) is not None:
        raise RuntimeError("under-supported 12-point cloud was accepted as a rotor")

    # Keep malformed input fail-closed; this also protects the callback from
    # non-finite PointCloud2 coordinates that survive an upstream bug.
    broken = rotor.copy()
    broken[0, 0] = float("nan")
    if detector.fit_rotor(broken) is not None:
        raise RuntimeError("non-finite rotor input was accepted")

    print("cluster stop rotor geometry test passed")


if __name__ == "__main__":
    run()
