#!/usr/bin/env python3
"""Generate sampled three-blade CAD centerlines from a binary/ascii STL."""

import argparse
import struct
from pathlib import Path

import numpy as np
from scipy import ndimage


def read_stl_vertices(path):
    data = Path(path).read_bytes()
    if data[:5].lower() == b"solid" and b"facet" in data[:512].lower():
        vertices = []
        for line in data.decode("utf-8", errors="ignore").splitlines():
            fields = line.strip().split()
            if len(fields) == 4 and fields[0].lower() == "vertex":
                vertices.append(list(map(float, fields[1:])))
        return np.asarray(vertices, dtype=float)
    triangles = struct.unpack_from("<I", data, 80)[0]
    expected = 84 + 50 * triangles
    if expected > len(data):
        raise ValueError("Invalid binary STL size")
    vertices = np.empty((triangles * 3, 3), dtype=float)
    for index in range(triangles):
        record = 84 + 50 * index
        vertices[index*3:(index+1)*3] = np.asarray(
            struct.unpack_from("<9f", data, record + 12)).reshape(3, 3)
    # Keep triangle-corner multiplicity. STL facets sample broad blade surfaces
    # much more densely than their sparse set of unique boundary vertices.
    return vertices


def angular_distance(a, b):
    return np.abs(np.arctan2(np.sin(a - b), np.cos(a - b)))


def find_blade_angles(uv, radius, hub_radius):
    angle = np.arctan2(uv[:, 1], uv[:, 0])
    outer = radius > max(np.percentile(radius, 55), hub_radius * 1.5)
    histogram, edges = np.histogram(angle[outer], bins=360, range=(-np.pi, np.pi))
    histogram = ndimage.gaussian_filter1d(histogram.astype(float), sigma=4, mode="wrap")
    centers = 0.5 * (edges[:-1] + edges[1:])
    selected = []
    for index in np.argsort(histogram)[::-1]:
        candidate = centers[index]
        if all(angular_distance(candidate, previous) > np.deg2rad(65)
               for previous in selected):
            selected.append(candidate)
            if len(selected) == 3:
                break
    if len(selected) != 3:
        raise RuntimeError("Could not identify three separated blade directions")
    return np.asarray(sorted(selected))


def generate_centerlines(vertices, spacing, hub_radius):
    # Rotor-link origin is the hub. PCA is used only to identify its plane.
    _, _, vh = np.linalg.svd(vertices, full_matrices=False)
    basis = vh[:2]
    normal = vh[2]
    uv = vertices @ basis.T
    radius = np.linalg.norm(uv, axis=1)
    angle = np.arctan2(uv[:, 1], uv[:, 0])
    peaks = find_blade_angles(uv, radius, hub_radius)
    assignment = np.argmin(np.stack([angular_distance(angle, peak) for peak in peaks], axis=1), axis=1)
    centerlines = []
    for blade, peak in enumerate(peaks):
        members = assignment == blade
        maximum = np.percentile(radius[members], 99.5)
        samples = [np.zeros(3)]
        previous = np.zeros(3)
        for lower in np.arange(hub_radius, maximum + spacing, spacing):
            selected = members & (radius >= lower) & (radius < lower + spacing)
            if selected.sum() < 3:
                continue
            # Mean of both CAD surfaces approximates the medial point of this
            # radial cross-section; retain the average out-of-plane coordinate.
            point = vertices[selected].mean(axis=0)
            radial_direction = np.array([np.cos(peak), np.sin(peak)])
            projected_radius = np.mean(uv[selected] @ radial_direction)
            plane_point = projected_radius * radial_direction @ basis
            point = plane_point + np.mean(vertices[selected] @ normal) * normal
            if np.linalg.norm(point - previous) >= 0.25 * spacing:
                samples.append(point)
                previous = point
        coarse = np.asarray(samples)
        if len(coarse) > 1:
            distance = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(coarse, axis=0), axis=1))]
            targets = np.arange(0.0, distance[-1] + 0.5 * spacing, spacing)
            dense = np.column_stack([np.interp(targets, distance, coarse[:, axis])
                                     for axis in range(3)])
            centerlines.append(dense)
        else:
            centerlines.append(coarse)
    return centerlines


def main(args):
    vertices = read_stl_vertices(args.stl)
    lines = generate_centerlines(vertices, args.spacing, args.hub_radius)
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", encoding="utf-8") as stream:
        stream.write("x,y,z,blade\n")
        for blade, line in enumerate(lines):
            for point in line:
                stream.write(f"{point[0]:.8g},{point[1]:.8g},{point[2]:.8g},{blade}\n")
    print(f"Wrote {sum(map(len, lines))} centerline samples to {output}")


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("stl", type=Path)
    result.add_argument("--output",
                        default="rotor_skeleton_experiment/data/rotor_ground_truth.csv")
    result.add_argument("--spacing", type=float, default=0.20)
    result.add_argument("--hub-radius", type=float, default=3.0)
    return result


if __name__ == "__main__":
    main(parser().parse_args())
