#!/usr/bin/env python3

"""Automatically learn and remove a wind-turbine tower from PointCloud2.

The node does not consume tower control points.  It bootstraps a common tower
centre from a low, blade-free height band and learns a non-increasing radius
profile.  It keeps learning while the tower remains continuous.  When the
cloud becomes layered, jumps away from the learned shape, and is persistently
contaminated by nearby structure, it freezes the last reliable tower model.

The node intentionally removes a thin shell around the learned surface rather
than the whole cylinder interior.  This preserves a stopped, downward blade
whose horizontal distance from the tower axis can be close to the tower base
radius.
"""

import argparse
import math
import secrets
import threading

import numpy as np
import rospy
from geometry_msgs.msg import Point, PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2
from std_msgs.msg import Bool, Header, String
from visualization_msgs.msg import Marker, MarkerArray


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-topic", default="/wtb/current_cloud_world")
    parser.add_argument("--odom-topic", default="/wtb/odom")
    parser.add_argument("--output-topic", default="/wtb/cloud_without_tower")
    parser.add_argument("--removed-topic", default="/wtb/removed_tower_cloud")
    parser.add_argument("--markers-topic", default="/wtb/tower_profile/markers")
    parser.add_argument("--status-topic", default="/wtb/tower_profile/status")
    parser.add_argument("--ready-topic", default="/wtb/tower_profile/ready")
    parser.add_argument("--reference-topic", default="/wtb/tower_profile/reference",
                        help=("PointStamped for tower-following controllers: point.x/y are "
                              "tower centre in the header frame; point.z is the fitted "
                              "tower radius at the current UAV height."))
    parser.add_argument(
        "--axis-reference-topic", default="/wtb/tower_profile/axis_reference",
        help=("PointStamped on the tower axis at the highest confirmed tower bin; "
              "used as the paper rest-angle zero-direction reference."))
    parser.add_argument(
        "--axis-reference-identity-topic",
        default="/wtb/tower_profile/axis_reference_identity",
        help=("Latched top-level Header carrying the tower-model generation and the "
              "exact stamp/frame of the current axis reference. A zero Header "
              "explicitly invalidates the reference."))
    parser.add_argument("--publish-rate", type=float, default=0.0,
                        help="Maximum cloud processing rate; <=0 processes every input cloud.")

    parser.add_argument("--bootstrap-z-min", type=float, default=0.5,
                        help="Minimum cloud Z relative to the first odometry Z.")
    parser.add_argument("--bootstrap-z-max", type=float, default=30.0,
                        help="Maximum cloud Z relative to the first odometry Z.")
    parser.add_argument("--bootstrap-range-min", type=float, default=3.0)
    parser.add_argument("--bootstrap-range-max", type=float, default=35.0)
    parser.add_argument("--bootstrap-min-frames", type=int, default=15)
    parser.add_argument("--bootstrap-max-points", type=int, default=100000)
    parser.add_argument("--bootstrap-voxel-size", type=float, default=0.12)
    parser.add_argument("--fit-max-points", type=int, default=25000)
    parser.add_argument("--fit-interval", type=float, default=1.0)
    parser.add_argument("--ransac-iterations", type=int, default=300)
    parser.add_argument("--stable-fit-count", type=int, default=3)
    parser.add_argument("--stable-center-distance", type=float, default=0.25)
    parser.add_argument("--stable-radius-rmse", type=float, default=0.18)

    parser.add_argument("--height-bin-size", type=float, default=0.5)
    parser.add_argument("--radius-min", type=float, default=0.6)
    parser.add_argument("--radius-max", type=float, default=3.5)
    parser.add_argument("--radial-histogram-bin", type=float, default=0.08)
    parser.add_argument("--fit-distance-threshold", type=float, default=0.20)
    parser.add_argument("--min-points-per-bin", type=int, default=12)
    parser.add_argument("--min-profile-bins", type=int, default=10)
    parser.add_argument("--min-height-span", type=float, default=6.0)
    parser.add_argument("--min-bootstrap-angle-deg", type=float, default=35.0)
    parser.add_argument("--max-profile-step", type=float, default=0.12,
                        help="Maximum allowed radius jump between adjacent height bins.")
    parser.add_argument("--max-center-condition", type=float, default=500.0)

    parser.add_argument("--tracking-search-width", type=float, default=0.40)
    parser.add_argument("--tracking-distance-threshold", type=float, default=0.18)
    parser.add_argument("--tracking-min-points", type=int, default=8)
    parser.add_argument("--tracking-min-angle-deg", type=float, default=12.0)
    parser.add_argument("--tracking-lookahead", type=float, default=3.0)
    parser.add_argument("--tracking-alpha", type=float, default=0.25)
    parser.add_argument("--max-taper-per-meter", type=float, default=0.04)
    parser.add_argument("--max-radius-increase", type=float, default=0.06)

    # Detect the transition from continuous tower to the rotor/hub area.  The
    # decision is made from a local height band, not a fixed flight height.
    parser.add_argument("--occlusion-monitor-z-window", type=float, default=3.0,
                        help="Half-height of the local band used to detect tower occlusion.")
    parser.add_argument("--occlusion-shell-width", type=float, default=0.25,
                        help="Radial tolerance counted as the fitted tower shell.")
    parser.add_argument("--occlusion-outer-margin", type=float, default=0.30,
                        help="Minimum distance outside the fitted shell counted as an occluder.")
    parser.add_argument("--occlusion-max-radial-offset", type=float, default=3.0,
                        help="Ignore outer points farther than this from the fitted shell.")
    parser.add_argument("--occlusion-min-outer-points", type=int, default=30)
    parser.add_argument("--occlusion-min-outer-fraction", type=float, default=0.55,
                        help="Required outer/(tower-shell + outer) point fraction.")
    parser.add_argument("--occlusion-min-supported-bins", type=int, default=4,
                        help="Minimum expected height bins before checking for layering.")
    parser.add_argument("--occlusion-min-missing-bins", type=int, default=2,
                        help="Missing tower height bins that count as a layer/gap.")
    parser.add_argument("--occlusion-radius-jump", type=float, default=0.35,
                        help="Radius change from the learned tower that counts as a jump.")
    parser.add_argument("--occlusion-min-jump-bins", type=int, default=2,
                        help="Height bins with a radius jump required as one warning sign.")
    parser.add_argument("--occlusion-required-signals", type=int, default=2,
                        help="How many of gap, jump and outer-points must occur together.")
    parser.add_argument("--occlusion-consecutive-frames", type=int, default=5)
    parser.add_argument("--occlusion-guidance-lookahead", type=float, default=4.0,
                        help="How far above UAV to extend the frozen tower model.")
    parser.add_argument("--stop-position-topic", default="/wtb/climb/stop_at_position",
                        help="Latched Bool indicating that the UAV reached the stop position.")
    parser.add_argument("--hub-position-topic", default="/wtb/front_geometry_stop/hub",
                        help="Estimated hub point used as the upper guidance-ring limit.")

    parser.add_argument("--confirmed-inner-margin", type=float, default=0.30)
    parser.add_argument("--confirmed-outer-margin", type=float, default=0.25)
    parser.add_argument("--predicted-inner-margin", type=float, default=0.18)
    parser.add_argument("--predicted-outer-margin", type=float, default=0.15)
    parser.add_argument("--remove-solid-tower", dest="remove_solid_tower", action="store_true",
                        default=False,
                        help=("Delete every point inside the fitted tower area. Disabled by "
                              "default because it also deletes a blade overlapping the tower."))
    parser.add_argument("--remove-shell-only", dest="remove_solid_tower", action="store_false",
                        help=("Remove only the fitted tower surface shell and preserve interior "
                              "returns such as a stopped blade (default)."))
    parser.add_argument("--max-predicted-bins", type=int, default=4)
    parser.add_argument("--publish-removed", dest="publish_removed", action="store_true",
                        default=True)
    parser.add_argument("--no-publish-removed", dest="publish_removed", action="store_false")
    parser.add_argument("--publish-markers", dest="publish_markers", action="store_true",
                        default=True)
    parser.add_argument("--no-publish-markers", dest="publish_markers", action="store_false")
    return parser


def circular_coverage(angles):
    """Return the smallest circular arc containing all angles, in radians."""
    if angles.size < 2:
        return 0.0
    wrapped = np.sort(np.mod(angles, 2.0 * math.pi))
    gaps = np.diff(np.concatenate((wrapped, wrapped[:1] + 2.0 * math.pi)))
    return max(0.0, 2.0 * math.pi - float(np.max(gaps)))


def circumcircle(p0, p1, p2):
    """Return (center, radius), or (None, None) for nearly collinear points."""
    ax, ay = p0
    bx, by = p1
    cx, cy = p2
    determinant = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(determinant) < 1e-7:
        return None, None
    a2 = ax * ax + ay * ay
    b2 = bx * bx + by * by
    c2 = cx * cx + cy * cy
    ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / determinant
    uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / determinant
    center = np.asarray((ux, uy), dtype=np.float64)
    return center, float(np.linalg.norm(center - p0))


def monotone_nonincreasing(values, weights):
    """Weighted PAVA projection onto a non-increasing sequence."""
    blocks = []
    for index, (value, weight) in enumerate(zip(values, weights)):
        blocks.append([index, index, float(value), max(float(weight), 1.0)])
        while len(blocks) >= 2 and blocks[-2][2] < blocks[-1][2]:
            right = blocks.pop()
            left = blocks.pop()
            total_weight = left[3] + right[3]
            mean = (left[2] * left[3] + right[2] * right[3]) / total_weight
            blocks.append([left[0], right[1], mean, total_weight])
    result = np.empty(len(values), dtype=np.float64)
    for start, end, value, _ in blocks:
        result[start:end + 1] = value
    return result


def voxel_downsample(points, leaf_size):
    if points.size == 0 or leaf_size <= 0.0:
        return points
    keys = np.floor(points / leaf_size).astype(np.int64)
    _, indices = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(indices)]


class TowerProfileModel:
    def __init__(self, origin_z, bin_size, center_xy, radii, supports,
                 fit_mad=math.inf, center_condition=math.inf):
        self.origin_z = float(origin_z)
        self.bin_size = float(bin_size)
        self.center_xy = np.asarray(center_xy, dtype=np.float64)
        self.radii = dict(radii)
        self.supports = dict(supports)
        self.confirmed = set(radii.keys())
        # Low-confidence bins created only while severe occlusion is active.
        # They are deliberately kept separate from direct measurements.
        self.guidance_radii = {}
        self.fit_mad = float(fit_mad)
        self.center_condition = float(center_condition)

    def bin_indices(self, z_values):
        return np.floor((z_values - self.origin_z) / self.bin_size).astype(np.int64)

    def local_slope(self):
        bins = sorted(self.confirmed)
        if len(bins) < 2:
            return 0.0
        tail = bins[-min(8, len(bins)):]
        heights = np.asarray(tail, dtype=np.float64) * self.bin_size
        radii = np.asarray([self.radii[b] for b in tail], dtype=np.float64)
        if np.ptp(heights) < 1e-6:
            return 0.0
        return float(np.polyfit(heights, radii, 1)[0])

    def radius_for_bin(self, bin_index, args):
        if bin_index in self.radii:
            return self.radii[bin_index], True
        if bin_index in self.guidance_radii:
            return self.guidance_radii[bin_index], False
        bins = sorted(self.confirmed)
        if not bins:
            return None, False
        lower = [b for b in bins if b < bin_index]
        upper = [b for b in bins if b > bin_index]
        if lower and upper:
            lo = lower[-1]
            hi = upper[0]
            if hi - lo <= args.max_predicted_bins + 1:
                fraction = float(bin_index - lo) / float(hi - lo)
                radius = (1.0 - fraction) * self.radii[lo] + fraction * self.radii[hi]
                return float(radius), False
        if lower:
            lo = lower[-1]
            delta_bins = bin_index - lo
            if (delta_bins <= args.max_predicted_bins and
                    delta_bins * self.bin_size <= args.tracking_lookahead):
                slope = min(0.0, max(-args.max_taper_per_meter, self.local_slope()))
                radius = self.radii[lo] + slope * delta_bins * self.bin_size
                return max(args.radius_min, float(radius)), False
        return None, False

    def extend_guidance(self, target_z, args):
        """Extrapolate the last reliable taper without marking it confirmed."""
        if not self.confirmed:
            return
        highest = max(self.confirmed)
        target_bin = int(math.floor((target_z - self.origin_z) / self.bin_size))
        if target_bin <= highest:
            return

        slope = min(0.0, max(-args.max_taper_per_meter, self.local_slope()))
        for bin_index in range(highest + 1, target_bin + 1):
            radius = self.radii[highest] + slope * (bin_index - highest) * self.bin_size
            self.guidance_radii[bin_index] = max(args.radius_min, float(radius))

    def overlapping_radius_rmse(self, other):
        common = sorted(set(self.radii).intersection(other.radii))
        if not common:
            return math.inf
        errors = [self.radii[b] - other.radii[b] for b in common]
        return float(np.sqrt(np.mean(np.square(errors))))


class TowerProfileEstimator:
    def __init__(self, args, rng=None):
        self.args = args
        self.rng = rng if rng is not None else np.random.default_rng(7)

    def height_bins(self, points, origin_z):
        return np.floor((points[:, 2] - origin_z) /
                        self.args.height_bin_size).astype(np.int64)

    def radial_peak(self, radii, angles, predicted=None, search_width=None,
                    min_points=None, min_angle_deg=None, distance_threshold=None):
        args = self.args
        min_points = args.min_points_per_bin if min_points is None else min_points
        min_angle_deg = (args.min_bootstrap_angle_deg if min_angle_deg is None
                         else min_angle_deg)
        threshold = (args.fit_distance_threshold if distance_threshold is None
                     else distance_threshold)
        mask = np.isfinite(radii)
        mask &= radii >= args.radius_min
        mask &= radii <= args.radius_max
        if predicted is not None and search_width is not None:
            mask &= np.abs(radii - predicted) <= search_width
        valid_radii = radii[mask]
        valid_angles = angles[mask]
        if valid_radii.size < min_points:
            return None

        width = max(0.02, args.radial_histogram_bin)
        lower = args.radius_min
        upper = args.radius_max + width
        counts, edges = np.histogram(valid_radii, bins=np.arange(lower, upper + width, width))
        order = np.argsort(counts)[::-1]
        best = None
        for histogram_index in order[:5]:
            if counts[histogram_index] < min_points:
                break
            peak = 0.5 * (edges[histogram_index] + edges[histogram_index + 1])
            peak_mask = np.abs(valid_radii - peak) <= threshold
            if np.count_nonzero(peak_mask) < min_points:
                continue
            refined_radius = float(np.median(valid_radii[peak_mask]))
            inlier_mask = np.abs(valid_radii - refined_radius) <= threshold
            support = int(np.count_nonzero(inlier_mask))
            coverage = circular_coverage(valid_angles[inlier_mask])
            coverage_deg = math.degrees(coverage)
            if coverage_deg < min_angle_deg:
                continue
            residuals = np.abs(valid_radii[inlier_mask] - refined_radius)
            mad = float(np.median(residuals)) if residuals.size else math.inf
            distance_penalty = 0.0 if predicted is None else abs(refined_radius - predicted)
            score = support - 10.0 * distance_penalty - 5.0 * mad
            candidate = (score, refined_radius, support, coverage_deg, mad)
            if best is None or candidate[0] > best[0]:
                best = candidate
        return best

    def profile_for_center(self, points, origin_z, center_xy):
        bins = self.height_bins(points, origin_z)
        delta = points[:, :2] - center_xy
        radii_all = np.linalg.norm(delta, axis=1)
        angles_all = np.arctan2(delta[:, 1], delta[:, 0])
        candidates = []
        for bin_index in np.unique(bins):
            mask = bins == bin_index
            peak = self.radial_peak(radii_all[mask], angles_all[mask])
            if peak is None:
                continue
            _, radius, support, coverage_deg, mad = peak
            candidates.append((int(bin_index), radius, support, coverage_deg, mad))
        if not candidates:
            return None

        candidates.sort(key=lambda item: item[0])
        segments = []
        current = []
        for item in candidates:
            if not current:
                current = [item]
                continue
            previous = current[-1]
            gap = item[0] - previous[0]
            radius_jump = item[1] - previous[1]
            if gap <= 2 and abs(radius_jump) <= self.args.max_profile_step * gap:
                current.append(item)
            else:
                segments.append(current)
                current = [item]
        if current:
            segments.append(current)

        def segment_score(segment):
            span = (segment[-1][0] - segment[0][0] + 1) * self.args.height_bin_size
            return sum(item[2] for item in segment) + 10.0 * span

        segment = max(segments, key=segment_score)
        span = (segment[-1][0] - segment[0][0] + 1) * self.args.height_bin_size
        if len(segment) < self.args.min_profile_bins or span < self.args.min_height_span:
            return None

        segment_bins = [item[0] for item in segment]
        raw_radii = np.asarray([item[1] for item in segment], dtype=np.float64)
        weights = np.asarray([item[2] for item in segment], dtype=np.float64)
        smooth_radii = monotone_nonincreasing(raw_radii, weights)
        radii = {b: float(r) for b, r in zip(segment_bins, smooth_radii)}
        supports = {item[0]: int(item[2]) for item in segment}

        residuals = []
        total_inliers = 0
        for bin_index, radius in radii.items():
            mask = bins == bin_index
            errors = np.abs(radii_all[mask] - radius)
            inliers = errors <= self.args.fit_distance_threshold
            total_inliers += int(np.count_nonzero(inliers))
            residuals.extend(errors[inliers].tolist())
        fit_mad = float(np.median(residuals)) if residuals else math.inf
        score = total_inliers + 20.0 * len(radii) - 100.0 * fit_mad
        return score, radii, supports, fit_mad

    def refine_center(self, points, origin_z, center, profile):
        center = center.copy()
        condition = math.inf
        for _ in range(6):
            result = self.profile_for_center(points, origin_z, center)
            if result is None:
                break
            _, radii, _, _ = result
            bins = self.height_bins(points, origin_z)
            selected = np.asarray([b in radii for b in bins], dtype=bool)
            if not np.any(selected):
                break
            xy = points[selected, :2]
            selected_bins = bins[selected]
            delta = xy - center
            rho = np.linalg.norm(delta, axis=1)
            target = np.asarray([radii[int(b)] for b in selected_bins])
            residual = rho - target
            inliers = np.abs(residual) <= 2.0 * self.args.fit_distance_threshold
            if np.count_nonzero(inliers) < 20:
                break
            delta = delta[inliers]
            rho = np.maximum(rho[inliers], 1e-6)
            residual = residual[inliers]
            jacobian = -delta / rho[:, None]
            huber = self.args.fit_distance_threshold
            weights = np.ones_like(residual)
            large = np.abs(residual) > huber
            weights[large] = huber / np.maximum(np.abs(residual[large]), 1e-9)
            hessian = jacobian.T @ (weights[:, None] * jacobian)
            gradient = jacobian.T @ (weights * residual)
            try:
                condition = float(np.linalg.cond(hessian))
                step = -np.linalg.solve(hessian + np.eye(2) * 1e-6, gradient)
            except np.linalg.LinAlgError:
                break
            step_norm = float(np.linalg.norm(step))
            if step_norm > 0.20:
                step *= 0.20 / step_norm
            center += step
            if step_norm < 1e-4:
                break
        return center, condition

    def fit(self, points, origin_z):
        if points.shape[0] < max(100, self.args.min_points_per_bin * 5):
            return None
        if points.shape[0] > self.args.fit_max_points:
            indices = self.rng.choice(points.shape[0], self.args.fit_max_points, replace=False)
            points = points[indices]
        bins = self.height_bins(points, origin_z)
        groups = {int(b): np.flatnonzero(bins == b) for b in np.unique(bins)}
        valid_groups = [indices for indices in groups.values() if indices.size >= 3]
        if not valid_groups:
            return None

        best = None
        for _ in range(max(1, self.args.ransac_iterations)):
            indices = valid_groups[int(self.rng.integers(0, len(valid_groups)))]
            sample = self.rng.choice(indices, 3, replace=False)
            center, radius = circumcircle(points[sample[0], :2],
                                          points[sample[1], :2],
                                          points[sample[2], :2])
            if center is None or radius < self.args.radius_min or radius > self.args.radius_max:
                continue
            result = self.profile_for_center(points, origin_z, center)
            if result is None:
                continue
            score, radii, supports, fit_mad = result
            if best is None or score > best[0]:
                best = (score, center, radii, supports, fit_mad)
        if best is None:
            return None

        _, center, _, _, _ = best
        center, condition = self.refine_center(points, origin_z, center, best)
        result = self.profile_for_center(points, origin_z, center)
        if result is None:
            return None
        _, radii, supports, fit_mad = result
        if not np.isfinite(condition) or condition > self.args.max_center_condition:
            return None
        return TowerProfileModel(origin_z, self.args.height_bin_size, center,
                                 radii, supports, fit_mad, condition)

    def track(self, model, points):
        if points.size == 0 or not model.confirmed:
            return
        bins = model.bin_indices(points[:, 2])
        delta = points[:, :2] - model.center_xy
        radii_all = np.linalg.norm(delta, axis=1)
        angles_all = np.arctan2(delta[:, 1], delta[:, 0])
        highest = max(model.confirmed)
        for bin_index in sorted(int(b) for b in np.unique(bins)):
            if bin_index < min(model.confirmed):
                continue
            if bin_index > highest + self.args.max_predicted_bins:
                continue
            predicted, confirmed = model.radius_for_bin(bin_index, self.args)
            if predicted is None:
                continue
            mask = bins == bin_index
            peak = self.radial_peak(
                radii_all[mask], angles_all[mask], predicted=predicted,
                search_width=self.args.tracking_search_width,
                min_points=self.args.tracking_min_points,
                min_angle_deg=self.args.tracking_min_angle_deg,
                distance_threshold=self.args.tracking_distance_threshold)
            if peak is None:
                continue
            _, measured, support, _, _ = peak
            lower_bins = [b for b in model.confirmed if b < bin_index]
            if lower_bins:
                lower_radius = model.radii[max(lower_bins)]
                measured = min(measured, lower_radius + self.args.max_radius_increase)
                min_allowed = lower_radius - self.args.max_taper_per_meter * (
                    bin_index - max(lower_bins)) * model.bin_size
                measured = max(measured, min_allowed)
            measured = float(np.clip(measured, self.args.radius_min, self.args.radius_max))
            if confirmed:
                alpha = float(np.clip(self.args.tracking_alpha, 0.0, 1.0))
                model.radii[bin_index] = (
                    (1.0 - alpha) * model.radii[bin_index] + alpha * measured)
            else:
                model.radii[bin_index] = measured
                model.confirmed.add(bin_index)
            model.supports[bin_index] = support
            highest = max(highest, bin_index)


class AutomaticTowerProfileFilter:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.rng = np.random.default_rng(17)
        self.estimator = TowerProfileEstimator(args, self.rng)
        self.latest_odom = None
        self.odom_frame = ""
        self.model_frame = ""
        self.initial_odom_z = None
        self.bootstrap_points = np.empty((0, 3), dtype=np.float64)
        self.bootstrap_frames = 0
        self.model = None
        self.candidate_model = None
        self.stable_count = 0
        self.last_fit_time = rospy.Time(0)
        self.last_publish_time = rospy.Time(0)
        self.last_stamp = rospy.Time(0)
        self.state = "WAITING_ODOM"
        self.tower_frozen = False
        self.stop_position_requested = False
        self.stop_position_z = None
        self.estimated_hub_z = None
        # Business generation for the learned tower model. This is carried in a
        # top-level Header because rospy overwrites seq on nested message headers.
        # A randomized nonzero start also distinguishes publisher restarts.
        self.axis_reference_generation = secrets.randbelow(2 ** 32 - 1) + 1
        self.occlusion_frames = 0
        self.occlusion_outer_points = 0
        self.occlusion_shell_points = 0
        self.occlusion_outer_fraction = 0.0
        self.occlusion_missing_bins = 0
        self.occlusion_jump_bins = 0
        self.occlusion_signals = 0

        self.output_pub = rospy.Publisher(args.output_topic, PointCloud2, queue_size=1)
        self.removed_pub = (rospy.Publisher(args.removed_topic, PointCloud2, queue_size=1)
                            if args.publish_removed else None)
        self.marker_pub = (rospy.Publisher(args.markers_topic, MarkerArray, queue_size=1)
                           if args.publish_markers else None)
        self.status_pub = rospy.Publisher(args.status_topic, String, queue_size=1, latch=True)
        self.ready_pub = rospy.Publisher(args.ready_topic, Bool, queue_size=1, latch=True)
        self.reference_pub = rospy.Publisher(args.reference_topic, PointStamped, queue_size=1)
        self.axis_reference_pub = rospy.Publisher(
            args.axis_reference_topic, PointStamped, queue_size=1, latch=True)
        self.axis_reference_identity_pub = rospy.Publisher(
            args.axis_reference_identity_topic, Header, queue_size=1, latch=True)
        self.odom_sub = rospy.Subscriber(args.odom_topic, Odometry, self.odom_cb, queue_size=5)
        self.cloud_sub = rospy.Subscriber(args.input_topic, PointCloud2, self.cloud_cb, queue_size=1)
        self.stop_position_sub = rospy.Subscriber(
            args.stop_position_topic, Bool, self.stop_position_cb, queue_size=1)
        self.hub_position_sub = rospy.Subscriber(
            args.hub_position_topic, PointStamped, self.hub_position_cb, queue_size=1)

        self._publish_axis_reference_invalid()
        self.publish_status("waiting for odometry")
        rospy.loginfo("Automatic tower profile filter input: %s", args.input_topic)
        rospy.loginfo("Tower-free cloud output: %s", args.output_topic)
        rospy.loginfo("Tower removal mode: %s",
                      "SOLID (overlapping blade may be removed)" if args.remove_solid_tower
                      else "SHELL_ONLY (preserve overlapping blade interior)")

    def odom_cb(self, msg):
        frame = str(msg.header.frame_id or "").lstrip("/")
        odom = np.asarray((msg.pose.pose.position.x,
                           msg.pose.pose.position.y,
                           msg.pose.pose.position.z), dtype=np.float64)
        if not frame or not np.all(np.isfinite(odom)):
            rospy.logerr_throttle(
                1.0, "Ignoring invalid tower-profile odometry: frame=%s",
                frame or "<empty>")
            return
        with self.lock:
            if self.model_frame and frame != self.model_frame:
                rospy.logerr_throttle(
                    1.0, "Tower-profile frame mismatch: model=%s odom=%s",
                    self.model_frame, frame)
                return
            self.latest_odom = odom
            self.odom_frame = frame
            if self.initial_odom_z is None:
                self.initial_odom_z = float(self.latest_odom[2])
                self.state = "COLLECTING_BOOTSTRAP"
            # Flight control must not depend on a new cloud arriving.  Once a
            # tower model exists, keep its current-height reference alive at
            # the odometry rate, including after the model is frozen.
            stamp = msg.header.stamp if not msg.header.stamp.is_zero() else rospy.Time.now()
            publish_frame = self.model_frame or self.odom_frame
            self.publish_reference(stamp, publish_frame, self.latest_odom)
            self.publish_axis_reference(stamp, publish_frame)

    def stop_position_cb(self, msg):
        """Freeze the learned model at the externally confirmed stop position."""
        if not msg.data:
            return
        with self.lock:
            self.stop_position_requested = True
            if self.latest_odom is not None and np.isfinite(self.latest_odom[2]):
                self.stop_position_z = float(self.latest_odom[2])
            if self.model is None:
                return
            self.tower_frozen = True
            self.state = "TOWER_FROZEN"
            self.extend_guidance_to_limit()
        rospy.loginfo("Tower model frozen by stop-position topic")

    def hub_position_cb(self, msg):
        hub_z = float(msg.point.z)
        if np.isfinite(hub_z):
            with self.lock:
                self.estimated_hub_z = hub_z

    def extend_guidance_to_limit(self):
        if self.model is None:
            return
        if self.stop_position_requested:
            limit_z = (self.estimated_hub_z if self.estimated_hub_z is not None
                       else self.stop_position_z)
        else:
            limit_z = (self.latest_odom[2] + self.args.occlusion_guidance_lookahead
                       if self.latest_odom is not None else None)
        if limit_z is not None and np.isfinite(limit_z):
            self.model.extend_guidance(float(limit_z), self.args)
            max_bin = int(math.floor(
                (float(limit_z) - self.model.origin_z) / self.model.bin_size))
            self.model.guidance_radii = {
                bin_index: radius
                for bin_index, radius in self.model.guidance_radii.items()
                if bin_index <= max_bin
            }

    def publish_status(self, detail):
        model_text = ""
        if self.model is not None:
            bins = sorted(self.model.confirmed)
            z_min = self.model.origin_z + min(bins) * self.model.bin_size
            z_max = self.model.origin_z + (max(bins) + 1) * self.model.bin_size
            model_text = (", center=(%.3f,%.3f), z=[%.2f,%.2f], bins=%d, "
                          "fit_mad=%.3f, condition=%.1f" %
                          (self.model.center_xy[0], self.model.center_xy[1],
                           z_min, z_max, len(bins), self.model.fit_mad,
                           self.model.center_condition))
        text = "%s: %s%s" % (self.state, detail, model_text)
        self.status_pub.publish(String(data=text))
        self.ready_pub.publish(Bool(data=self.model is not None))
        rospy.loginfo_throttle(1.0, "[TowerProfile] %s", text)

    def should_process(self, stamp):
        if not self.last_stamp.is_zero() and stamp < self.last_stamp:
            rospy.logwarn("Point-cloud time moved backwards; resetting tower model")
            self.reset()
        self.last_stamp = stamp
        if self.args.publish_rate <= 0.0:
            return True
        if self.last_publish_time.is_zero() or (
                stamp - self.last_publish_time).to_sec() >= 1.0 / self.args.publish_rate:
            self.last_publish_time = stamp
            return True
        return False

    def _next_axis_reference_generation(self):
        self.axis_reference_generation = (
            int(self.axis_reference_generation) + 1) % (2 ** 32)
        if self.axis_reference_generation == 0:
            self.axis_reference_generation = 1

    def _publish_axis_reference_invalid(self, stamp=None):
        """Clear latched validity before or while no tower model is available."""
        self.axis_reference_identity_pub.publish(Header())
        invalid = PointStamped()
        invalid.header.stamp = stamp if stamp is not None else rospy.Time.now()
        invalid.point.x = invalid.point.y = invalid.point.z = float("nan")
        self.axis_reference_pub.publish(invalid)

    def reset(self):
        self._next_axis_reference_generation()
        self.latest_odom = None
        self.odom_frame = ""
        self.model_frame = ""
        self.initial_odom_z = None
        self.bootstrap_points = np.empty((0, 3), dtype=np.float64)
        self.bootstrap_frames = 0
        self.model = None
        self.candidate_model = None
        self.stable_count = 0
        self.last_fit_time = rospy.Time(0)
        self.last_publish_time = rospy.Time(0)
        self.last_stamp = rospy.Time(0)
        self.tower_frozen = False
        self.occlusion_frames = 0
        self.occlusion_outer_points = 0
        self.occlusion_shell_points = 0
        self.occlusion_outer_fraction = 0.0
        self.occlusion_missing_bins = 0
        self.occlusion_jump_bins = 0
        self.occlusion_signals = 0
        self.state = "WAITING_ODOM"
        self.ready_pub.publish(Bool(data=False))
        self._publish_axis_reference_invalid()

    def accumulate_bootstrap(self, xyz, odom):
        relative_z = xyz[:, 2] - self.initial_odom_z
        horizontal_range = np.linalg.norm(xyz[:, :2] - odom[:2], axis=1)
        mask = relative_z >= self.args.bootstrap_z_min
        mask &= relative_z <= self.args.bootstrap_z_max
        mask &= horizontal_range >= self.args.bootstrap_range_min
        mask &= horizontal_range <= self.args.bootstrap_range_max
        selected = xyz[mask]
        if selected.size == 0:
            return
        selected = voxel_downsample(selected, self.args.bootstrap_voxel_size)
        self.bootstrap_points = np.vstack((self.bootstrap_points, selected))
        self.bootstrap_points = voxel_downsample(
            self.bootstrap_points, self.args.bootstrap_voxel_size)
        if self.bootstrap_points.shape[0] > self.args.bootstrap_max_points:
            indices = self.rng.choice(self.bootstrap_points.shape[0],
                                      self.args.bootstrap_max_points, replace=False)
            self.bootstrap_points = self.bootstrap_points[indices]
        self.bootstrap_frames += 1

    def maybe_fit_model(self, stamp):
        if self.bootstrap_frames < self.args.bootstrap_min_frames:
            return
        if (not self.last_fit_time.is_zero() and
                (stamp - self.last_fit_time).to_sec() < self.args.fit_interval):
            return
        self.last_fit_time = stamp
        self.state = "FITTING"
        candidate = self.estimator.fit(self.bootstrap_points, self.initial_odom_z)
        if candidate is None:
            self.stable_count = 0
            self.candidate_model = None
            self.state = "COLLECTING_BOOTSTRAP"
            return
        if self.candidate_model is None:
            self.stable_count = 1
        else:
            center_change = float(np.linalg.norm(
                candidate.center_xy - self.candidate_model.center_xy))
            radius_rmse = candidate.overlapping_radius_rmse(self.candidate_model)
            if (center_change <= self.args.stable_center_distance and
                    radius_rmse <= self.args.stable_radius_rmse):
                self.stable_count += 1
            else:
                self.stable_count = 1
        self.candidate_model = candidate
        self.state = "VERIFYING_MODEL"
        if self.stable_count >= self.args.stable_fit_count:
            self.model = candidate
            self.state = "LEARNING_TOWER"
            self.bootstrap_points = np.empty((0, 3), dtype=np.float64)
            rospy.loginfo("Initial tower model ready after %d stable fits", self.stable_count)

    def update_tower_freeze_state(self, xyz, odom):
        """Permanently freeze after persistent loss of continuous tower shape."""
        if self.model is None or xyz.size == 0 or self.tower_frozen:
            return self.tower_frozen
        bins = self.model.bin_indices(xyz[:, 2])
        radial = np.linalg.norm(xyz[:, :2] - self.model.center_xy, axis=1)
        local = np.abs(xyz[:, 2] - odom[2]) <= max(
            self.args.height_bin_size, self.args.occlusion_monitor_z_window)
        shell_points = 0
        outer_points = 0
        supported_bins = []
        jump_bins = 0
        for bin_index in np.unique(bins[local]):
            radius, _ = self.model.radius_for_bin(int(bin_index), self.args)
            if radius is None:
                continue
            in_bin = local & (bins == bin_index)
            delta = radial[in_bin] - radius
            shell_count = int(np.count_nonzero(
                np.abs(delta) <= self.args.occlusion_shell_width))
            shell_points += shell_count
            outer_points += int(np.count_nonzero(
                (delta >= self.args.occlusion_outer_margin) &
                (delta <= self.args.occlusion_max_radial_offset)))
            if shell_count >= self.args.tracking_min_points:
                supported_bins.append(int(bin_index))

            # A concentrated radial peak far from the learned radius is a
            # separate warning sign: a blade/nacelle is replacing the tower.
            peak = self.estimator.radial_peak(
                radial[in_bin], np.arctan2(
                    xyz[in_bin, 1] - self.model.center_xy[1],
                    xyz[in_bin, 0] - self.model.center_xy[0]),
                predicted=None, search_width=None,
                min_points=self.args.tracking_min_points,
                min_angle_deg=self.args.tracking_min_angle_deg,
                distance_threshold=self.args.tracking_distance_threshold)
            if peak is not None and abs(peak[1] - radius) >= self.args.occlusion_radius_jump:
                jump_bins += 1

        self.occlusion_shell_points = shell_points
        self.occlusion_outer_points = outer_points
        self.occlusion_outer_fraction = float(outer_points) / max(
            1, shell_points + outer_points)
        self.occlusion_jump_bins = jump_bins
        window = max(self.args.height_bin_size, self.args.occlusion_monitor_z_window)
        first_bin = int(math.floor((odom[2] - window - self.model.origin_z) /
                                   self.model.bin_size))
        last_bin = int(math.floor((odom[2] + window - self.model.origin_z) /
                                  self.model.bin_size))
        expected_bins = [bin_index for bin_index in range(first_bin, last_bin + 1)
                         if self.model.radius_for_bin(bin_index, self.args)[0] is not None]
        missing_bins = 0
        observed_bins = set(int(b) for b in np.unique(bins[local]))
        # A narrow LiDAR view may naturally contain only one or two heights;
        # that is not a tower layer.  Only judge gaps when this frame actually
        # sees enough different height slices in the local band.
        if (len(expected_bins) >= self.args.occlusion_min_supported_bins and
                len(observed_bins) >= self.args.occlusion_min_supported_bins):
            supported_set = set(supported_bins)
            missing_bins = sum(bin_index not in supported_set for bin_index in expected_bins)
        self.occlusion_missing_bins = missing_bins

        has_gap = missing_bins >= self.args.occlusion_min_missing_bins
        has_jump = jump_bins >= self.args.occlusion_min_jump_bins
        has_outer = (outer_points >= self.args.occlusion_min_outer_points and
                     self.occlusion_outer_fraction >= self.args.occlusion_min_outer_fraction)
        self.occlusion_signals = int(has_gap) + int(has_jump) + int(has_outer)
        severe = self.occlusion_signals >= max(1, self.args.occlusion_required_signals)
        if severe:
            self.occlusion_frames += 1
        else:
            self.occlusion_frames = 0

        if self.occlusion_frames >= max(1, self.args.occlusion_consecutive_frames):
            self.tower_frozen = True
            self.state = "TOWER_FROZEN"
            self.model.extend_guidance(
                odom[2] + self.args.occlusion_guidance_lookahead, self.args)
            rospy.logwarn("Tower model frozen: gaps=%d jumps=%d outer=%d shell=%d signals=%d",
                          missing_bins, jump_bins, outer_points, shell_points,
                          self.occlusion_signals)
        return self.tower_frozen

    def filter_mask(self, xyz):
        remove = np.zeros(xyz.shape[0], dtype=bool)
        if self.model is None or xyz.size == 0:
            return remove
        bins = self.model.bin_indices(xyz[:, 2])
        radial = np.linalg.norm(xyz[:, :2] - self.model.center_xy, axis=1)
        for bin_index in np.unique(bins):
            radius, confirmed = self.model.radius_for_bin(int(bin_index), self.args)
            if radius is None:
                continue
            if self.args.remove_solid_tower:
                outer = (self.args.confirmed_outer_margin if confirmed else
                         self.args.predicted_outer_margin)
                mask = bins == bin_index
                remove[mask] = radial[mask] <= radius + outer
            elif confirmed:
                inner = self.args.confirmed_inner_margin
                outer = self.args.confirmed_outer_margin
                mask = bins == bin_index
                error = radial[mask] - radius
                remove[mask] = (error >= -inner) & (error <= outer)
            else:
                inner = self.args.predicted_inner_margin
                outer = self.args.predicted_outer_margin
                mask = bins == bin_index
                error = radial[mask] - radius
                remove[mask] = (error >= -inner) & (error <= outer)
        return remove

    def publish_reference(self, stamp, frame_id, odom):
        """Publish the current tower centre and radius for a separate flight helper.

        `PointStamped` is used to avoid introducing a custom ROS message.  Its
        z field deliberately carries radius rather than a world Z coordinate;
        the subscriber already has its own odometry height.
        """
        if self.model is None:
            return
        bin_index = int(self.model.bin_indices(np.asarray((odom[2],)))[0])
        radius, _ = self.model.radius_for_bin(bin_index, self.args)
        if radius is None:
            return
        reference = PointStamped()
        reference.header.stamp = stamp
        reference.header.frame_id = frame_id
        reference.point.x = float(self.model.center_xy[0])
        reference.point.y = float(self.model.center_xy[1])
        reference.point.z = float(radius)
        self.reference_pub.publish(reference)

    def tower_axis_reference_point(self):
        """Return a supported point near the physical top of the learned tower.

        Guidance bins are extrapolated and therefore deliberately excluded.  The
        centre of the highest confirmed bin is stable across turbine scales and
        gives the rotor stage a real tower direction without a fixed-height prior.
        """
        if self.model is None or not self.model.confirmed:
            return None
        top_bin = max(self.model.confirmed)
        top_z = self.model.origin_z + (float(top_bin) + 0.5) * self.model.bin_size
        return np.asarray((self.model.center_xy[0], self.model.center_xy[1], top_z),
                          dtype=np.float64)

    def publish_axis_reference(self, stamp, frame_id):
        point = self.tower_axis_reference_point()
        frame = str(frame_id or "").lstrip("/")
        if point is None or not frame or not np.all(np.isfinite(point)):
            return
        reference = PointStamped()
        reference.header.stamp = stamp
        reference.header.frame_id = frame
        reference.point.x = float(point[0])
        reference.point.y = float(point[1])
        reference.point.z = float(point[2])

        identity = Header()
        identity.seq = int(self.axis_reference_generation)
        identity.stamp = stamp
        identity.frame_id = frame

        # Publish the payload first. The identity is the commit record: a
        # consumer may use the point only after both stamp and frame match.
        self.axis_reference_pub.publish(reference)
        self.axis_reference_identity_pub.publish(identity)

    @staticmethod
    def cloud_like(msg, points):
        return pc2.create_cloud(msg.header, msg.fields, points)

    def publish_markers(self, stamp, frame_id):
        if self.marker_pub is None or self.model is None:
            return
        markers = MarkerArray()
        bins = sorted(self.model.confirmed)
        guide_bins = sorted(self.model.guidance_radii)
        z_min = self.model.origin_z + min(bins) * self.model.bin_size
        top_bin = max(bins + guide_bins)
        z_max = self.model.origin_z + (top_bin + 1) * self.model.bin_size

        clear = Marker()
        clear.header.frame_id = frame_id
        clear.header.stamp = stamp
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        axis = Marker()
        axis.header.frame_id = frame_id
        axis.header.stamp = stamp
        axis.ns = "tower_profile_axis"
        axis.id = 0
        axis.type = Marker.LINE_STRIP
        axis.action = Marker.ADD
        axis.scale.x = 0.08
        axis.color.r = 0.1
        axis.color.g = 1.0
        axis.color.b = 0.2
        axis.color.a = 1.0
        axis.points = [Point(x=self.model.center_xy[0], y=self.model.center_xy[1], z=z_min),
                       Point(x=self.model.center_xy[0], y=self.model.center_xy[1], z=z_max)]
        markers.markers.append(axis)

        marker_id = 0
        stride = max(1, int(round(2.0 / self.model.bin_size)))
        for bin_index in bins[::stride]:
            ring = Marker()
            ring.header.frame_id = frame_id
            ring.header.stamp = stamp
            ring.ns = "tower_profile_rings"
            ring.id = marker_id
            marker_id += 1
            ring.type = Marker.LINE_STRIP
            ring.action = Marker.ADD
            ring.scale.x = 0.05
            ring.color.r = 0.1
            ring.color.g = 0.7
            ring.color.b = 1.0
            ring.color.a = 0.8
            radius = self.model.radii[bin_index]
            z = self.model.origin_z + (bin_index + 0.5) * self.model.bin_size
            for sample in range(37):
                angle = 2.0 * math.pi * sample / 36.0
                ring.points.append(Point(
                    x=self.model.center_xy[0] + radius * math.cos(angle),
                    y=self.model.center_xy[1] + radius * math.sin(angle), z=z))
            markers.markers.append(ring)
        for bin_index in guide_bins[::stride]:
            ring = Marker()
            ring.header.frame_id = frame_id
            ring.header.stamp = stamp
            ring.ns = "tower_profile_occlusion_guidance"
            ring.id = marker_id
            marker_id += 1
            ring.type = Marker.LINE_STRIP
            ring.action = Marker.ADD
            ring.scale.x = 0.05
            ring.color.r = 1.0
            ring.color.g = 0.55
            ring.color.b = 0.05
            ring.color.a = 0.9
            radius = self.model.guidance_radii[bin_index]
            z = self.model.origin_z + (bin_index + 0.5) * self.model.bin_size
            for sample in range(37):
                angle = 2.0 * math.pi * sample / 36.0
                ring.points.append(Point(
                    x=self.model.center_xy[0] + radius * math.cos(angle),
                    y=self.model.center_xy[1] + radius * math.sin(angle), z=z))
            markers.markers.append(ring)
        self.marker_pub.publish(markers)

    def cloud_cb(self, msg):
        stamp = msg.header.stamp if not msg.header.stamp.is_zero() else rospy.Time.now()
        frame = str(msg.header.frame_id or "").lstrip("/")
        with self.lock:
            if not frame:
                rospy.logerr_throttle(1.0, "Ignoring tower cloud with empty frame")
                return
            # should_process负责检测时间倒退并完整reset；必须先于model-frame
            # 校验，否则仿真重置同时换frame时会被旧模型永久拒绝。
            if not self.should_process(stamp):
                return
            if not self.odom_frame or frame != self.odom_frame:
                rospy.logerr_throttle(
                    1.0, "Tower cloud/odometry frame mismatch: cloud=%s odom=%s",
                    frame, self.odom_frame or "<empty>")
                return
            if self.model_frame and frame != self.model_frame:
                rospy.logerr_throttle(
                    1.0, "Tower cloud/model frame mismatch: cloud=%s model=%s",
                    frame, self.model_frame)
                return
            if not self.model_frame:
                self.model_frame = frame
            msg.header.frame_id = frame
            if self.latest_odom is None or self.initial_odom_z is None:
                self.publish_status("waiting for odometry")
                return
            odom = self.latest_odom.copy()

            field_names = [field.name for field in msg.fields]
            if not all(name in field_names for name in ("x", "y", "z")):
                rospy.logwarn_throttle(1.0, "Input cloud has no x/y/z fields")
                return
            x_index = field_names.index("x")
            y_index = field_names.index("y")
            z_index = field_names.index("z")
            points = list(pc2.read_points(msg, field_names=field_names, skip_nans=True))
            if not points:
                empty = self.cloud_like(msg, [])
                self.output_pub.publish(empty)
                if self.removed_pub is not None:
                    self.removed_pub.publish(empty)
                return
            xyz = np.asarray([(p[x_index], p[y_index], p[z_index]) for p in points],
                             dtype=np.float64)

            if self.model is None:
                self.accumulate_bootstrap(xyz, odom)
                self.maybe_fit_model(stamp)
                # These frames are used only to learn the tower.  Forwarding
                # them as "tower-free" would insert unverified tower points
                # into the downstream occupancy grid before a model exists.
                if self.model is None:
                    empty = self.cloud_like(msg, [])
                    self.output_pub.publish(empty)
                    if self.removed_pub is not None:
                        self.removed_pub.publish(empty)
                    self.publish_status(
                        "collecting model; tower-free output held until model is ready "
                        "(total=%d, bootstrap_frames=%d, stable=%d)" %
                        (len(points), self.bootstrap_frames, self.stable_count))
                    return
            else:
                if self.stop_position_requested:
                    self.tower_frozen = True
                    self.state = "TOWER_FROZEN"
                if self.tower_frozen:
                    self.extend_guidance_to_limit()
                elif self.update_tower_freeze_state(xyz, odom):
                    # The rotor/hub region has begun.  The learned tower must
                    # remain immutable for all subsequent frames.
                    self.model.extend_guidance(
                        odom[2] + self.args.occlusion_guidance_lookahead, self.args)
                else:
                    self.state = "LEARNING_TOWER"
                    self.estimator.track(self.model, xyz)

            remove_mask = self.filter_mask(xyz)
            kept = [point for point, remove in zip(points, remove_mask) if not remove]
            removed = [point for point, remove in zip(points, remove_mask) if remove]
            self.output_pub.publish(self.cloud_like(msg, kept))
            if self.removed_pub is not None:
                self.removed_pub.publish(self.cloud_like(msg, removed))
            self.publish_reference(stamp, self.model_frame, odom)
            self.publish_axis_reference(stamp, self.model_frame)
            self.publish_markers(stamp, self.model_frame)
            self.publish_status("total=%d, kept=%d, removed=%d, bootstrap_frames=%d, stable=%d, "
                                "frozen=%s, frames=%d, gaps=%d, jumps=%d, outer=%d, shell=%d, "
                                "signals=%d, guide_bins=%d" %
                                (len(points), len(kept), len(removed),
                                 self.bootstrap_frames, self.stable_count,
                                 self.tower_frozen, self.occlusion_frames,
                                 self.occlusion_missing_bins, self.occlusion_jump_bins,
                                 self.occlusion_outer_points, self.occlusion_shell_points,
                                 self.occlusion_signals,
                                 len(self.model.guidance_radii) if self.model else 0))


def main():
    parser = build_parser()
    args = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node("automatic_tower_profile_filter")
    AutomaticTowerProfileFilter(args)
    rospy.spin()


if __name__ == "__main__":
    main()
