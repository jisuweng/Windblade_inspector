#!/usr/bin/env python3
"""Stop vertical tower climbing after persistent hub-and-three-blade clusters.

This node publishes /wtb/climb/stop (std_msgs/Bool).  It does not publish a
velocity command itself: tower_profile_velocity_climb keeps ownership of the
velocity topic and, on this trigger, changes only linear.z to zero.
"""

import argparse
import itertools
import math

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

try:
    from scipy.spatial import cKDTree
except ImportError:
    cKDTree = None


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-topic", default="/wtb/cloud_without_tower")
    parser.add_argument("--odom-topic", default="/wtb/odom")
    parser.add_argument("--stop-topic", default="/wtb/climb/stop")
    parser.add_argument("--status-topic", default="/wtb/climb_stop/status")
    parser.add_argument("--markers-topic", default="/wtb/climb_stop/markers")
    parser.add_argument("--voxel-size", type=float, default=0.30)
    parser.add_argument("--max-points", type=int, default=9000)
    parser.add_argument("--cluster-radius", type=float, default=1.20)
    parser.add_argument("--min-cluster-points", type=int, default=12)
    parser.add_argument("--max-clusters", type=int, default=10)
    parser.add_argument("--min-blade-length", type=float, default=3.0)
    parser.add_argument("--min-blade-elongation", type=float, default=1.35)
    parser.add_argument("--blade-angle-tolerance-deg", type=float, default=35.0)
    parser.add_argument("--confirm-frames", type=int, default=2,
                        help="Coherent detections required before stopping climb.")
    parser.add_argument("--allowed-missed-frames", type=int, default=2,
                        help="Keep a candidate through this many intermittent missed clouds.")
    return parser.parse_args()


def unit(v):
    norm = float(np.linalg.norm(v))
    return v / norm if norm > 1.0e-9 else np.zeros_like(v)


def angle_deg(a, b):
    return math.degrees(math.acos(float(np.clip(np.dot(unit(a), unit(b)), -1.0, 1.0))))


class ClusterStopClimb:
    def __init__(self, args):
        if cKDTree is None:
            raise RuntimeError("scipy is required for point-cloud clustering")
        self.args = args
        self.odom = None
        self.confirmed_frames = 0
        self.missed_frames = 0
        self.triggered = False
        self.last_groups = None
        self.last_match = None
        self.last_header = None
        self.stop_pub = rospy.Publisher(args.stop_topic, Bool, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher(args.status_topic, String, queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher(args.markers_topic, MarkerArray, queue_size=1)
        self.stop_pub.publish(Bool(data=False))
        self.status_pub.publish(String(data="waiting for tower-free cloud"))
        rospy.Subscriber(args.odom_topic, Odometry, self.odom_cb, queue_size=1)
        rospy.Subscriber(args.input_topic, PointCloud2, self.cloud_cb, queue_size=1,
                         buff_size=16 * 1024 * 1024)
        rospy.loginfo("Cluster climb stop: cloud=%s stop=%s", args.input_topic, args.stop_topic)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.odom = np.array((p.x, p.y, p.z), dtype=np.float64)

    def voxel(self, pts):
        if self.args.voxel_size <= 0.0:
            return pts
        keys = np.floor(pts / self.args.voxel_size).astype(np.int64)
        _, ids = np.unique(keys, axis=0, return_index=True)
        return pts[np.sort(ids)]

    def clusters(self, pts):
        tree = cKDTree(pts)
        visited = np.zeros(len(pts), dtype=bool)
        groups = []
        for start in range(len(pts)):
            if visited[start]:
                continue
            visited[start] = True
            pending = [start]
            group = []
            while pending:
                index = pending.pop()
                group.append(index)
                nearby = tree.query_ball_point(pts[index], self.args.cluster_radius)
                for other in nearby:
                    if not visited[other]:
                        visited[other] = True
                        pending.append(other)
            if len(group) >= self.args.min_cluster_points:
                groups.append(pts[np.asarray(group)])
        return sorted(groups, key=len, reverse=True)[:self.args.max_clusters]

    @staticmethod
    def shape(cluster):
        center = np.median(cluster, axis=0)
        offsets = cluster - center
        values = np.linalg.eigvalsh(np.cov(offsets.T)) if len(cluster) > 2 else np.zeros(3)
        elongation = math.sqrt(max(values[-1], 1.0e-9) / max(values[-2], 1.0e-9))
        return center, elongation, float(np.percentile(np.linalg.norm(offsets, axis=1), 90))

    def find_hub_three_blades(self, groups):
        """Return one compact hub and three radial blade clusters, or None."""
        if len(groups) < 4:
            return None
        features = [self.shape(group) for group in groups]
        for hub_index, (hub, hub_elongation, hub_size) in enumerate(features):
            remaining = [index for index in range(len(groups)) if index != hub_index]
            for blade_indices in itertools.combinations(remaining, 3):
                blades = [features[index] for index in blade_indices]
                directions = [center - hub for center, _, _ in blades]
                lengths = [float(np.linalg.norm(direction)) for direction in directions]
                if min(lengths) < self.args.min_blade_length:
                    continue
                if any(elongation < self.args.min_blade_elongation
                       for _, elongation, _ in blades):
                    continue
                separations = sorted([angle_deg(directions[0], directions[1]),
                                      angle_deg(directions[1], directions[2]),
                                      angle_deg(directions[2], directions[0])])
                if max(abs(value - 120.0) for value in separations) > self.args.blade_angle_tolerance_deg:
                    continue
                # The centre must be substantially more compact than a blade return.
                if hub_size > 0.9 * min(lengths) or hub_elongation > 2.5:
                    continue
                return hub_index, blade_indices, separations
        return None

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

    def publish_markers(self, groups, match, header):
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        if match is None:
            self.marker_pub.publish(markers)
            return
        hub_index, blade_indices, _ = match
        centers = [self.shape(group)[0] for group in groups]
        colors = ((1.0, 0.80, 0.05), (1.0, 0.15, 0.15),
                  (0.15, 1.0, 0.20), (0.15, 0.40, 1.0))
        selected = [hub_index] + list(blade_indices)
        for marker_id, (group_index, color) in enumerate(zip(selected, colors)):
            sphere = self.marker(header, marker_id, Marker.SPHERE)
            sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z = centers[group_index]
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 1.0 if marker_id else 1.5
            sphere.color.r, sphere.color.g, sphere.color.b = color
            sphere.color.a = 0.9
            markers.markers.append(sphere)
        links = self.marker(header, 10, Marker.LINE_LIST)
        links.scale.x = 0.18
        links.color.r = 1.0; links.color.g = 0.75; links.color.b = 0.10; links.color.a = 0.9
        hub = centers[hub_index]
        for blade_index in blade_indices:
            start = Marker().pose.position
            start.x, start.y, start.z = hub
            end = Marker().pose.position
            end.x, end.y, end.z = centers[blade_index]
            links.points.extend((start, end))
        markers.markers.append(links)
        text = self.marker(header, 20, Marker.TEXT_VIEW_FACING)
        text.pose.position.x, text.pose.position.y, text.pose.position.z = hub + np.array((0.0, 0.0, 2.0))
        text.scale.z = 1.0
        text.color.r = 1.0; text.color.g = 0.2 if self.triggered else 0.85
        text.color.b = 0.05; text.color.a = 1.0
        text.text = "CLIMB STOP" if self.triggered else "HUB + 3 BLADES %d/%d" % (
            self.confirmed_frames, self.args.confirm_frames)
        markers.markers.append(text)
        self.marker_pub.publish(markers)

    def cloud_cb(self, msg):
        if self.triggered:
            self.stop_pub.publish(Bool(data=True))
            return
        pts = np.asarray(list(pc2.read_points(msg, field_names=("x", "y", "z"),
                                              skip_nans=True)), dtype=np.float64)
        if pts.size == 0:
            return
        pts = pts.reshape((-1, 3))
        pts = pts[np.all(np.isfinite(pts), axis=1)]
        if self.odom is not None:
            pts = pts[np.linalg.norm(pts - self.odom, axis=1) <= 80.0]
        pts = self.voxel(pts)
        if len(pts) > self.args.max_points:
            ids = np.random.choice(len(pts), self.args.max_points, replace=False)
            pts = pts[ids]
        groups = self.clusters(pts) if len(pts) >= self.args.min_cluster_points else []
        match = self.find_hub_three_blades(groups)
        if match is not None:
            self.confirmed_frames += 1
            self.missed_frames = 0
            self.last_groups, self.last_match, self.last_header = groups, match, msg.header
        elif self.last_match is not None and self.missed_frames < self.args.allowed_missed_frames:
            self.missed_frames += 1
        else:
            self.confirmed_frames = 0
            self.missed_frames = 0
            self.last_groups = self.last_match = self.last_header = None

        # A Livox scan can lose one blade for one or two frames.  Keep the last
        # valid candidate visible and keep its evidence instead of flickering.
        self.publish_markers(self.last_groups or groups, self.last_match, self.last_header or msg.header)
        if self.confirmed_frames >= self.args.confirm_frames:
            self.triggered = True
            self.stop_pub.publish(Bool(data=True))
            self.publish_markers(self.last_groups, self.last_match, self.last_header)
            self.status_pub.publish(String(data="STOP: hub + three blade clusters confirmed"))
            rospy.logwarn("Cluster climb stop triggered after %d frames", self.confirmed_frames)
            return
        detail = "match" if match is not None else "waiting for another coherent frame"
        self.status_pub.publish(String(data="clusters=%d %s (hits=%d/%d misses=%d/%d)" %
                                            (len(groups), detail, self.confirmed_frames,
                                             self.args.confirm_frames, self.missed_frames,
                                             self.args.allowed_missed_frames)))


def main():
    rospy.init_node("cluster_stop_climb")
    ClusterStopClimb(parse_args())
    rospy.spin()


if __name__ == "__main__":
    main()
