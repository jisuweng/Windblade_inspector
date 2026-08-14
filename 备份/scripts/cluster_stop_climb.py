#!/usr/bin/env python3
"""Stop vertical tower climbing after persistent three-direction rotor detection.

This node publishes /wtb/climb/stop (std_msgs/Bool).  It does not publish a
velocity command itself: tower_profile_velocity_climb keeps ownership of the
velocity topic and, on this trigger, changes only linear.z to zero.
"""

import argparse
import math
import os

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray


# Marker output is intentionally opt-in.  The detector can run without
# constructing/publishing RViz geometry on the Jetson; use --debug when
# inspecting a run interactively.
DEBUG = False

try:
    from sklearn.cluster import DBSCAN
except ImportError:
    DBSCAN = None

try:
    from scipy.spatial import cKDTree
except ImportError:
    cKDTree = None


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-topic", default="/wtb/cloud_without_tower")
    parser.add_argument("--odom-topic", default="/wtb/odom")
    parser.add_argument("--odom-timeout", type=float, default=1.0,
                        help="Maximum odometry callback age accepted for post-detection climb.")
    parser.add_argument("--stop-topic", default="/wtb/climb/stop")
    parser.add_argument("--status-topic", default="/wtb/climb_stop/status")
    parser.add_argument("--markers-topic", default="/wtb/climb_stop/markers")
    parser.add_argument("--voxel-size", type=float, default=0.30)
    parser.add_argument("--max-points", type=int, default=9000)
    parser.add_argument("--cluster-radius", type=float, default=1.20)
    parser.add_argument(
        "--min-cluster-points", type=int, default=12,
        help="Minimum voxel points required in a Euclidean component.")
    parser.add_argument(
        "--min-direction-points", type=int, default=12,
        help=("Minimum voxel points required in each fitted rotor direction; "
              "the rotor therefore needs at least three times this value."))
    parser.add_argument("--angular-kmeans-iterations", type=int, default=5,
                        help="Fixed number of 3-direction angular KMeans iterations.")
    parser.add_argument(
        "--min-direction-concentration", type=float, default=0.90,
        help=("Minimum weighted angular concentration in every fitted direction "
              "(0..1); rejects diffuse clutter that KMeans can split artificially."))
    parser.add_argument(
        "--blade-angle-tolerance-deg", type=float, default=55.0,
        help=("Allowed angular error around the nominal 120-degree blade spacing. "
              "The check is evaluated in the PCA rotor plane."))
    parser.add_argument("--debug", action="store_true", default=DEBUG,
                        help="Publish RViz markers; disabled by default for lower CPU use.")
    parser.add_argument("--confirm-frames", type=int, default=2,
                        help="Coherent detections required before stopping climb.")
    parser.add_argument("--post-detection-climb-distance", type=float, default=2.0,
                        help=("Continue climbing this many metres after detection is confirmed, "
                              "then publish the stop trigger."))
    parser.add_argument("--allowed-missed-frames", type=int, default=8,
                        help=("Keep the last debug candidate through this many missed clouds; "
                              "confirmation hits are always reset by a miss."))
    return parser.parse_args()


class ClusterStopClimb:
    """ROS wrapper around a fixed three-direction rotor detector.

    The upstream node has already removed tower returns, so this detector
    deliberately treats the largest connected cloud component as the rotor.
    It does not try to solve general-scene object recognition.
    """

    def __init__(self, args):
        if DBSCAN is None and cKDTree is None:
            raise RuntimeError(
                "scikit-learn or scipy is required for point-cloud clustering")
        self.args = args
        self.odom = None
        self.odom_time = rospy.Time(0)
        self.odom_frame = ""
        self.last_cloud_frame = ""
        self.confirmed_frames = 0
        self.missed_frames = 0
        self.triggered = False
        self.pending_stop = False
        self.post_climb_start_z = None
        self.last_rotor = None
        self.last_header = None
        self.last_status = None
        self.stop_pub = rospy.Publisher(args.stop_topic, Bool, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher(args.status_topic, String, queue_size=1, latch=True)
        self.marker_pub = (rospy.Publisher(args.markers_topic, MarkerArray, queue_size=1)
                           if self.debug_enabled() else None)
        self.stop_pub.publish(Bool(data=False))
        self.publish_status("waiting for tower-free cloud", force=True)
        rospy.Subscriber(args.odom_topic, Odometry, self.odom_cb, queue_size=1)
        rospy.Subscriber(args.input_topic, PointCloud2, self.cloud_cb, queue_size=1,
                         buff_size=16 * 1024 * 1024)
        backend = "sklearn DBSCAN" if DBSCAN is not None else "scipy cKDTree fallback"
        rospy.loginfo(
            "Cluster climb stop: script=%s cloud=%s stop=%s backend=%s debug=%s",
            os.path.realpath(__file__), args.input_topic, args.stop_topic,
            backend, self.debug_enabled())
        direction_points = max(1, int(args.min_direction_points))
        rospy.loginfo(
            "Rotor evidence gate: total>=%d direction>=%d concentration>=%.2f "
            "confirm=%d consecutive frames",
            max(int(args.min_cluster_points), 3 * direction_points),
            direction_points, float(args.min_direction_concentration),
            int(args.confirm_frames))

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        candidate = np.array((p.x, p.y, p.z), dtype=np.float64)
        frame = str(msg.header.frame_id or "").lstrip("/")
        if not frame or not np.all(np.isfinite(candidate)):
            rospy.logerr_throttle(
                1.0, "Ignoring invalid climb-stop odometry: frame=%s",
                frame or "<empty>")
            return
        if self.last_cloud_frame and frame != self.last_cloud_frame:
            rospy.logerr_throttle(
                1.0, "Ignoring climb-stop odometry frame=%s; cloud frame=%s",
                frame, self.last_cloud_frame)
            return
        self.odom = candidate
        self.odom_time = rospy.Time.now()
        self.odom_frame = frame
        if (self.pending_stop and self.post_climb_start_z is not None and
                self.odom[2] - self.post_climb_start_z >=
                max(0.0, self.args.post_detection_climb_distance)):
            self.trigger_stop()

    def odom_is_fresh(self, now, frame=None):
        if self.odom is None or not self.odom_frame:
            return False
        age = (now - self.odom_time).to_sec()
        if age < 0.0 or age > max(0.01, self.args.odom_timeout):
            return False
        return not frame or self.odom_frame == frame

    def post_climb_progress(self):
        if self.odom is None or self.post_climb_start_z is None:
            return 0.0
        return max(0.0, float(self.odom[2] - self.post_climb_start_z))

    def trigger_stop(self):
        if self.triggered:
            return
        self.triggered = True
        self.pending_stop = False
        self.stop_pub.publish(Bool(data=True))
        if self.debug_enabled() and getattr(self, "last_rotor", None) is not None:
            self.publish_markers(self.last_rotor, self.last_header)
        self.publish_status(
            "STOP: post-detection climb complete (%.2f/%.2fm)" %
            (self.post_climb_progress(),
             max(0.0, self.args.post_detection_climb_distance)))
        rospy.logwarn("Cluster climb stop triggered after extra %.2fm climb",
                      self.post_climb_progress())

    def debug_enabled(self):
        return bool(getattr(self.args, "debug", DEBUG))

    def publish_status(self, text, force=False):
        """Publish only when the externally visible detector state changes."""
        text = str(text)
        if force or getattr(self, "last_status", None) != text:
            self.status_pub.publish(String(data=text))
            self.last_status = text

    def set_pending_status(self):
        self.publish_status("POST_DETECTION_CLIMB")

    def start_post_detection_climb(self):
        distance = max(0.0, self.args.post_detection_climb_distance)
        odom_ready = self.odom_is_fresh(rospy.Time.now(), self.last_cloud_frame)
        if distance <= 0.0 or not odom_ready:
            if not odom_ready and distance > 0.0:
                rospy.logwarn(
                    "No fresh same-frame odometry at detection; stopping immediately")
            self.trigger_stop()
            return
        self.pending_stop = True
        self.post_climb_start_z = float(self.odom[2])
        self.stop_pub.publish(Bool(data=False))
        self.set_pending_status()
        rotor = self.last_rotor or {}
        rospy.logwarn(
            "Rotor confirmed: points=%s directions=%s concentration=%s angles=%s; "
            "continue climbing %.2fm before stop",
            rotor.get("point_count", "?"), rotor.get("direction_counts", []),
            [round(value, 3) for value in
             rotor.get("direction_concentrations", [])],
            [round(value, 1) for value in rotor.get("angles", [])], distance)

    def voxel(self, pts):
        if self.args.voxel_size <= 0.0:
            return pts
        keys = np.floor(pts / self.args.voxel_size).astype(np.int64)
        _, ids = np.unique(keys, axis=0, return_index=True)
        return pts[np.sort(ids)]

    def limit_points(self, pts):
        """Limit cloud size deterministically so geometry does not flicker."""
        max_points = max(1, int(self.args.max_points))
        if len(pts) <= max_points:
            return pts
        selected = np.linspace(0, len(pts) - 1, max_points, dtype=np.int64)
        return pts[selected]

    def largest_cluster(self, pts):
        """Return only the largest Euclidean connected component."""
        min_points = max(1, int(self.args.min_cluster_points))
        if len(pts) < min_points:
            return None

        radius = max(1.0e-6, float(self.args.cluster_radius))
        if DBSCAN is not None:
            # min_samples=1 gives exactly Euclidean connected components:
            # every point is a core point and chains of radius-neighbours share
            # a label.  The compiled KD-tree implementation removes the old
            # Python BFS; n_jobs=1 avoids competing with ROS callbacks.
            try:
                labels = DBSCAN(eps=radius, min_samples=1,
                                algorithm="kd_tree", n_jobs=1).fit_predict(pts)
            except MemoryError:
                # A standalone installation may have an unusually dense cloud;
                # use the bounded-memory SciPy path rather than dropping the
                # safety-critical stop detector altogether.
                labels = None
            if labels is not None:
                counts = np.bincount(labels)
                largest_label = int(np.argmax(counts))
                if int(counts[largest_label]) < min_points:
                    return None
                return pts[labels == largest_label]

        if cKDTree is None:
            return None
        # Compatibility fallback: one tree and one on-demand neighbourhood
        # query per visited point.  It is slower than DBSCAN but has bounded
        # neighbour-list memory and preserves the old Euclidean semantics.
        tree = cKDTree(pts)
        visited = np.zeros(len(pts), dtype=bool)
        largest = []
        for start in range(len(pts)):
            if visited[start]:
                continue
            visited[start] = True
            pending = [start]
            component = []
            while pending:
                index = pending.pop()
                component.append(index)
                for other in tree.query_ball_point(pts[index], radius):
                    if not visited[other]:
                        visited[other] = True
                        pending.append(other)
            if len(component) > len(largest):
                largest = component
        if len(largest) < min_points:
            return None
        return pts[np.asarray(largest, dtype=np.int64)]

    def angular_kmeans(self, unit_vectors, weights):
        """Fit exactly three directions on the unit circle."""
        if len(unit_vectors) < 3:
            return None
        iterations = max(1, int(getattr(self.args, "angular_kmeans_iterations", 5)))
        seed = int(np.argmax(weights))
        theta = math.atan2(unit_vectors[seed, 1], unit_vectors[seed, 0])
        initial = theta + np.asarray((0.0, 2.0 * math.pi / 3.0,
                                      4.0 * math.pi / 3.0))
        directions = np.column_stack((np.cos(initial), np.sin(initial)))
        labels = None
        for _ in range(iterations):
            labels = np.argmax(unit_vectors.dot(directions.T), axis=1)
            updated = []
            for label in range(3):
                selected = labels == label
                if not np.any(selected):
                    return None
                vector = np.sum(unit_vectors[selected] * weights[selected, None], axis=0)
                norm = float(np.linalg.norm(vector))
                if norm <= 1.0e-9:
                    return None
                updated.append(vector / norm)
            updated = np.asarray(updated)
            if float(np.max(np.linalg.norm(updated - directions, axis=1))) < 1.0e-5:
                directions = updated
                break
            directions = updated
        # Labels must correspond to the final centers (the loop computes
        # labels before each center update).
        labels = np.argmax(unit_vectors.dot(directions.T), axis=1)
        return labels, directions

    def fit_rotor(self, cluster):
        """Fit one rotor cluster; the cluster mean is the only hub estimate."""
        min_cluster_points = max(1, int(self.args.min_cluster_points))
        min_direction_points = max(1, int(getattr(
            self.args, "min_direction_points", 12)))
        required_points = max(min_cluster_points,
                              3 * min_direction_points, 9)
        if cluster is None or len(cluster) < required_points:
            return None
        if not np.all(np.isfinite(cluster)):
            return None

        # One center/covariance/eigendecomposition supplies the rotor plane.
        center = np.mean(cluster, axis=0)
        offsets = cluster - center
        covariance = offsets.T.dot(offsets) / max(1, len(cluster) - 1)
        try:
            eigenvalues, eigenvectors = np.linalg.eigh(covariance)
        except np.linalg.LinAlgError:
            return None
        if (not np.all(np.isfinite(eigenvalues)) or
                eigenvalues[-1] <= 1.0e-9 or eigenvalues[-2] <= 1.0e-9):
            return None

        basis = eigenvectors[:, -2:]
        projected = offsets.dot(basis)
        radii = np.linalg.norm(projected, axis=1)
        valid = radii > max(1.0e-6, 0.25 * float(self.args.voxel_size))
        if int(np.count_nonzero(valid)) < required_points:
            return None
        projected = projected[valid]
        radii = radii[valid]
        unit_vectors = projected / radii[:, None]
        weights = np.maximum(radii, 1.0e-6)
        result = self.angular_kmeans(unit_vectors, weights)
        if result is None:
            return None
        labels, directions_2d = result

        direction_centers = []
        direction_counts = []
        direction_concentrations = []
        min_concentration = float(getattr(
            self.args, "min_direction_concentration", 0.90))
        if not math.isfinite(min_concentration):
            min_concentration = 0.90
        min_concentration = max(0.0, min(1.0, min_concentration))
        valid_points = cluster[valid]
        for label in range(3):
            selected = labels == label
            count = int(np.count_nonzero(selected))
            if count < min_direction_points:
                return None
            weighted_direction = np.sum(
                unit_vectors[selected] * weights[selected, None], axis=0)
            total_weight = float(np.sum(weights[selected]))
            concentration = (float(np.linalg.norm(weighted_direction)) /
                             max(total_weight, 1.0e-9))
            if concentration < min_concentration:
                return None
            direction_counts.append(count)
            direction_concentrations.append(concentration)
            direction_centers.append(
                np.average(valid_points[selected], axis=0,
                           weights=weights[selected]))

        angles = np.mod(np.arctan2(directions_2d[:, 1], directions_2d[:, 0]),
                        2.0 * math.pi)
        order = np.argsort(angles)
        sorted_angles = angles[order]
        gaps = np.diff(np.r_[sorted_angles, sorted_angles[0] + 2.0 * math.pi])
        gaps_deg = np.degrees(gaps)
        tolerance = max(0.0, min(120.0,
                                 float(self.args.blade_angle_tolerance_deg)))
        if np.max(np.abs(gaps_deg - 120.0)) > tolerance:
            return None

        # Keep marker/debug data in the same angular order as the gaps.
        directions_2d = directions_2d[order]
        direction_centers = np.asarray(direction_centers)[order]
        direction_counts = [direction_counts[index] for index in order]
        direction_concentrations = [direction_concentrations[index]
                                    for index in order]
        directions_3d = directions_2d.dot(basis.T)
        normal = eigenvectors[:, 0]
        return {
            "hub": center,
            "directions": directions_3d,
            "direction_centers": direction_centers,
            "angles": [float(value) for value in gaps_deg],
            "normal": normal,
            "point_count": len(cluster),
            "direction_counts": direction_counts,
            "direction_concentrations": direction_concentrations,
        }

    def marker(self, header, marker_id, marker_type):
        result = Marker()
        result.header = header
        result.ns = "cluster_climb_stop"
        result.id = marker_id
        result.type = marker_type
        result.action = Marker.ADD
        result.pose.orientation.w = 1.0
        result.lifetime = rospy.Duration(0)
        return result

    def publish_markers(self, rotor, header):
        if (not self.debug_enabled() or getattr(self, "marker_pub", None) is None or
                header is None):
            return
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        if rotor is None:
            self.marker_pub.publish(markers)
            return
        colors = ((1.0, 0.80, 0.05), (1.0, 0.15, 0.15),
                  (0.15, 1.0, 0.20), (0.15, 0.40, 1.0))
        hub = np.asarray(rotor["hub"], dtype=np.float64)
        centers = np.asarray(rotor["direction_centers"], dtype=np.float64)
        for marker_id, (center, color) in enumerate(
                zip(np.vstack((hub, centers)), colors)):
            sphere = self.marker(header, marker_id, Marker.SPHERE)
            sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z = center
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 1.0 if marker_id else 1.5
            sphere.color.r, sphere.color.g, sphere.color.b = color
            sphere.color.a = 0.9
            markers.markers.append(sphere)
        links = self.marker(header, 10, Marker.LINE_LIST)
        links.scale.x = 0.18
        links.color.r = 1.0; links.color.g = 0.75; links.color.b = 0.10; links.color.a = 0.9
        for center in centers:
            start = Marker().pose.position
            start.x, start.y, start.z = hub
            end = Marker().pose.position
            end.x, end.y, end.z = center
            links.points.extend((start, end))
        markers.markers.append(links)
        text = self.marker(header, 20, Marker.TEXT_VIEW_FACING)
        text.pose.position.x, text.pose.position.y, text.pose.position.z = hub + np.array((0.0, 0.0, 2.0))
        text.scale.z = 1.0
        text.color.r = 1.0; text.color.g = 0.2 if self.triggered else 0.85
        text.color.b = 0.05; text.color.a = 1.0
        if self.triggered:
            text.text = "CLIMB STOP"
        elif self.pending_stop:
            text.text = "POST-DETECTION CLIMB %.1f / %.1f m" % (
                self.post_climb_progress(),
                max(0.0, self.args.post_detection_climb_distance))
        else:
            text.text = "ROTOR 3 DIRECTIONS %d/%d" % (
                self.confirmed_frames, self.args.confirm_frames)
        markers.markers.append(text)
        self.marker_pub.publish(markers)

    def cloud_cb(self, msg):
        cloud_frame = str(msg.header.frame_id or "").lstrip("/")
        if not cloud_frame:
            rospy.logerr_throttle(1.0, "Ignoring climb-stop cloud with empty frame")
            return
        msg.header.frame_id = cloud_frame
        self.last_cloud_frame = cloud_frame
        if self.triggered:
            self.stop_pub.publish(Bool(data=True))
            return
        if self.pending_stop:
            if not self.odom_is_fresh(rospy.Time.now(), cloud_frame):
                rospy.logerr_throttle(
                    1.0, "Post-detection odometry stale/frame-mismatched; stopping safely")
                self.trigger_stop()
                return
            self.stop_pub.publish(Bool(data=False))
            if self.debug_enabled() and self.last_rotor is not None:
                self.publish_markers(self.last_rotor, self.last_header or msg.header)
            self.set_pending_status()
            return
        pts = np.asarray(list(pc2.read_points(msg, field_names=("x", "y", "z"),
                                              skip_nans=True)), dtype=np.float64)
        if pts.size == 0:
            pts = np.empty((0, 3), dtype=np.float64)
        else:
            pts = pts.reshape((-1, 3))
            pts = pts[np.all(np.isfinite(pts), axis=1)]
            if len(pts) > 0:
                pts = self.voxel(pts)
                pts = self.limit_points(pts)
        cluster = self.largest_cluster(pts) if len(pts) > 0 else None
        rotor = self.fit_rotor(cluster)
        if rotor is not None:
            self.confirmed_frames += 1
            self.missed_frames = 0
            self.last_rotor, self.last_header = rotor, msg.header
        elif self.last_rotor is not None and self.missed_frames < self.args.allowed_missed_frames:
            # confirm_frames means consecutive detections.  Keep only the
            # debug geometry across short Livox gaps; never preserve evidence
            # that could combine two unrelated false positives.
            self.confirmed_frames = 0
            self.missed_frames += 1
        else:
            self.confirmed_frames = 0
            self.missed_frames = 0
            self.last_rotor = self.last_header = None

        if self.debug_enabled():
            self.publish_markers(self.last_rotor, self.last_header or msg.header)
        if self.confirmed_frames >= self.args.confirm_frames:
            self.start_post_detection_climb()
            return
        if rotor is not None:
            self.publish_status("ROTOR_CANDIDATE %d/%d" %
                                (self.confirmed_frames, self.args.confirm_frames))
        elif self.last_rotor is not None:
            self.publish_status("ROTOR_CANDIDATE_MISSED")
        else:
            self.publish_status("WAITING_FOR_ROTOR")


def main():
    rospy.init_node("cluster_stop_climb")
    ClusterStopClimb(parse_args())
    rospy.spin()


if __name__ == "__main__":
    main()
