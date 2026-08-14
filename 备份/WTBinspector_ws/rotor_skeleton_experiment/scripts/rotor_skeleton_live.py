#!/usr/bin/env python3
"""Live ROS1/RViz comparison of the five rotor skeleton methods."""

import argparse
import threading
import time
from collections import deque

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Point
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray

from rotor_skeleton_benchmark import Config, METHODS, graph_metrics, pointcloud_xyz
from rotor_skeleton_benchmark import preprocess, prune_short_branches, transform_matrix
from online_experiment import ConfirmationState, branch_observation


COLORS = {
    "M1": (1.00, 0.20, 0.20),
    "M2": (1.00, 0.65, 0.00),
    "M3": (0.15, 0.85, 0.20),
    "M4": (0.10, 0.65, 1.00),
    "M5": (0.80, 0.20, 1.00),
}


def matrix_from_ros(transform):
    t, q = transform.translation, transform.rotation
    return transform_matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])


def ros_point(values):
    result = Point()
    result.x, result.y, result.z = map(float, values)
    return result


class LiveBenchmark:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.frames = deque()
        self.processing = False
        self.dropped_updates = 0
        self.completed_updates = 0
        self.rng = np.random.default_rng(args.seed)
        if args.best_profile:
            args.methods = "M1,M4,M5"
            args.rate = args.rate or 10.0
        else:
            args.rate = args.rate or 2.0
        self.config = Config(voxel=args.voxel, window=args.window,
                             stride=1.0 / args.rate,
                             min_branch_length=args.min_branch_length,
                             max_points=args.max_points, random_seed=args.seed)
        self.methods = list(METHODS) if args.methods == "all" else args.methods.split(",")
        self.method_windows = ({"M1": 1.0, "M4": 1.0, "M5": 0.5}
                               if args.best_profile else
                               {method: args.window for method in self.methods})
        self.states = {method: ConfirmationState() for method in self.methods}
        unknown = set(self.methods) - set(METHODS)
        if unknown:
            raise ValueError("Unknown methods: " + ", ".join(sorted(unknown)))
        maximum_window = max(self.method_windows.values())
        self.buffer = tf2_ros.Buffer(cache_time=rospy.Duration(max(30.0, maximum_window * 3)))
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.publisher = rospy.Publisher(args.marker_topic, MarkerArray, queue_size=1)
        self.subscriber = rospy.Subscriber(args.cloud_topic, PointCloud2,
                                           self.cloud_callback, queue_size=20)
        self.timer = rospy.Timer(rospy.Duration(1.0 / args.rate), self.timer_callback)
        rospy.loginfo("Live skeleton comparison: topic=%s rate=%.1fHz profile=%s windows=%s",
                      args.cloud_topic, args.rate, "best" if args.best_profile else "custom",
                      self.method_windows)

    def display_points(self, points):
        """Rotate the rotor XY plane into the vertical XZ plane for RViz only."""
        if not self.args.display_upright:
            return points
        result = np.empty_like(points)
        result[:, 0] = points[:, 0]
        result[:, 1] = -points[:, 2]
        result[:, 2] = points[:, 1]
        return result

    def align_cloud(self, message, points):
        stamp = message.header.stamp
        timeout = rospy.Duration(0.05)
        source = message.header.frame_id.lstrip("/") or "map"
        world_from_source = self.buffer.lookup_transform(
            "world", source, stamp, timeout).transform
        rotor_parent_from_rotor = self.buffer.lookup_transform(
            "wind_generator_world", self.args.rotor_frame, stamp, timeout).transform
        world_matrix = matrix_from_ros(world_from_source)
        rotor_matrix = matrix_from_ros(rotor_parent_from_rotor)
        points_world = points @ world_matrix[:3, :3].T + world_matrix[:3, 3]
        return (points_world - rotor_matrix[:3, 3]) @ rotor_matrix[:3, :3]

    def cloud_callback(self, message):
        try:
            points = pointcloud_xyz(message)
            if len(points):
                points = self.align_cloud(message, points)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException,
                rospy.exceptions.ROSTimeMovedBackwardsException) as error:
            rospy.logwarn_throttle(2.0, "Waiting for rotor/map TF: %s", error)
            return
        stamp = message.header.stamp.to_sec()
        with self.lock:
            self.frames.append((stamp, points))
            cutoff = stamp - max(self.method_windows.values())
            while self.frames and self.frames[0][0] < cutoff:
                self.frames.popleft()

    def timer_callback(self, _event):
        with self.lock:
            if self.processing or len(self.frames) < 2:
                if self.processing:
                    self.dropped_updates += 1
                return
            self.processing = True
            selected = [(stamp, points.copy()) for stamp, points in self.frames]
        if not any(len(points) for _, points in selected):
            with self.lock:
                self.processing = False
            return
        thread = threading.Thread(target=self.process, args=(selected,), daemon=True)
        thread.start()

    def process(self, frames):
        try:
            cycle_started = time.perf_counter()
            newest_stamp = frames[-1][0]
            results = {}
            for method in self.methods:
                window = self.method_windows[method]
                selected = [points for stamp, points in frames
                            if newest_stamp - window < stamp <= newest_stamp and len(points)]
                if not selected:
                    continue
                raw = np.concatenate(selected, axis=0)
                cloud = preprocess(raw, self.config, self.rng)
                if len(cloud) < 10:
                    continue
                started = time.perf_counter()
                skeleton = METHODS[method](cloud, self.config.voxel)
                skeleton = prune_short_branches(skeleton, self.config.min_branch_length)
                elapsed = time.perf_counter() - started
                observation = branch_observation(skeleton)
                confirmed, rising, falling, stable = self.states[method].update(observation)
                results[method] = (skeleton, elapsed, cloud, observation,
                                   confirmed, stable, rising, falling)
            cycle_elapsed = time.perf_counter() - cycle_started
            if results:
                self.completed_updates += 1
                self.publisher.publish(self.make_markers(results, cycle_elapsed))
        except Exception as error:
            rospy.logerr("Live skeleton update failed: %s", error)
        finally:
            with self.lock:
                self.processing = False

    def make_markers(self, results, cycle_elapsed):
        output = MarkerArray()
        now = rospy.Time.now()
        delete = Marker()
        delete.action = Marker.DELETEALL
        output.markers.append(delete)
        center_index = 0.5 * (len(self.methods) - 1)
        for panel, method in enumerate(self.methods):
            if method not in results:
                continue
            offset = np.array([(panel - center_index) * self.args.panel_spacing, 0.0, 0.0])
            skeleton, elapsed, cloud, observation, confirmed, stable, rising, falling = results[method]
            metrics = graph_metrics(skeleton)
            display_cloud = cloud
            if len(display_cloud) > self.args.display_points:
                indices = self.rng.choice(len(display_cloud), self.args.display_points, replace=False)
                display_cloud = display_cloud[indices]
            display_cloud = self.display_points(display_cloud)
            display_skeleton = self.display_points(skeleton.points)

            points_marker = Marker()
            points_marker.header.frame_id = self.args.rotor_frame
            points_marker.header.stamp = now
            points_marker.ns = method + "_cloud"
            points_marker.id = panel * 10
            points_marker.type = Marker.POINTS
            points_marker.action = Marker.ADD
            points_marker.pose.orientation.w = 1.0
            points_marker.scale.x = self.args.point_size
            points_marker.scale.y = self.args.point_size
            points_marker.color.r = points_marker.color.g = points_marker.color.b = 0.65
            points_marker.color.a = 0.35
            points_marker.points = [ros_point(point + offset) for point in display_cloud]
            output.markers.append(points_marker)

            line = Marker()
            line.header = points_marker.header
            line.ns = method + "_skeleton"
            line.id = panel * 10 + 1
            line.type = Marker.LINE_LIST
            line.action = Marker.ADD
            line.pose.orientation.w = 1.0
            line.scale.x = self.args.line_width
            line.color.r, line.color.g, line.color.b = COLORS[method]
            line.color.a = 1.0
            for a, b in skeleton.edges:
                line.points.append(ros_point(display_skeleton[a] + offset))
                line.points.append(ros_point(display_skeleton[b] + offset))
            output.markers.append(line)

            nodes = Marker()
            nodes.header = points_marker.header
            nodes.ns = method + "_nodes"
            nodes.id = panel * 10 + 2
            nodes.type = Marker.SPHERE_LIST
            nodes.action = Marker.ADD
            nodes.pose.orientation.w = 1.0
            nodes.scale.x = nodes.scale.y = nodes.scale.z = 2.0 * self.args.line_width
            nodes.color.r, nodes.color.g, nodes.color.b = COLORS[method]
            nodes.color.a = 1.0
            nodes.points = [ros_point(point + offset) for point in display_skeleton]
            output.markers.append(nodes)

            label = Marker()
            label.header = points_marker.header
            label.ns = method + "_label"
            label.id = panel * 10 + 3
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.orientation.w = 1.0
            label.pose.position = ros_point(offset + np.array([0.0, 0.0, self.args.label_height]))
            label.scale.z = self.args.text_size
            if confirmed:
                status, status_color = "CONFIRMED", (0.15, 1.0, 0.20)
            elif observation["rotor_candidate"]:
                status, status_color = "CANDIDATE", (1.0, 0.85, 0.10)
            else:
                status, status_color = "SEARCHING", (1.0, 0.35, 0.20)
            label.color.r, label.color.g, label.color.b = status_color
            label.color.a = 1.0
            deadline_ms = 1000.0 / self.args.rate
            deadline = "OVER" if cycle_elapsed * 1000 > deadline_ms else "OK"
            label.text = (f"{method}  window={self.method_windows[method]:.1f}s  {status}\n"
                          f"extract={elapsed*1000:.1f}ms cycle={cycle_elapsed*1000:.1f}ms [{deadline}]\n"
                          f"end={metrics['endpoints']} branch={metrics['branchpoints']} "
                          f"loop={metrics['cycles']} conf={observation['confidence']:.2f}\n"
                          f"updates={self.completed_updates} dropped={self.dropped_updates}")
            output.markers.append(label)
        return output


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cloud-topic", default="/wtb/cloud_without_tower")
    parser.add_argument("--marker-topic", default="/rotor_skeleton/live_markers")
    parser.add_argument("--rotor-frame", default="wind_generator_rotor_link")
    parser.add_argument("--methods", default="all")
    parser.add_argument("--window", type=float, default=5.0)
    parser.add_argument("--rate", type=float, help="update attempts per second")
    parser.add_argument("--best-profile", action="store_true",
                        help="M1=1.0s, M4=1.0s, M5=0.5s at 10Hz")
    parser.add_argument("--voxel", type=float, default=0.20)
    parser.add_argument("--min-branch-length", type=float, default=0.60)
    parser.add_argument("--max-points", type=int, default=30000)
    parser.add_argument("--display-points", type=int, default=5000)
    parser.add_argument("--panel-spacing", type=float, default=28.0)
    parser.add_argument("--point-size", type=float, default=0.10)
    parser.add_argument("--line-width", type=float, default=0.22)
    parser.add_argument("--text-size", type=float, default=1.5)
    parser.add_argument("--label-height", type=float, default=13.0)
    parser.add_argument("--display-upright", dest="display_upright",
                        action="store_true", default=True,
                        help="rotate rotor XY plane upright in RViz (default)")
    parser.add_argument("--no-display-upright", dest="display_upright",
                        action="store_false",
                        help="show the original rotor-frame orientation")
    parser.add_argument("--seed", type=int, default=7)
    return parser.parse_args(rospy.myargv()[1:])


if __name__ == "__main__":
    rospy.init_node("rotor_skeleton_live")
    LiveBenchmark(parse_args())
    rospy.spin()
