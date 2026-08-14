#!/usr/bin/env python3
"""Standalone M4 online rotor test node using the selected deployment parameters.

Input:  /wtb/cloud_without_tower (PointCloud2 in map by default)
Output: /wtb/rotor_m4/markers, candidate, confirmed, hub, status
"""

import argparse
import json
import threading
import time
from collections import deque

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Point, PointStamped
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from online_experiment import ConfirmationState, branch_observation
from rotor_skeleton_benchmark import (Config, METHODS, pointcloud_xyz,
                                      preprocess, prune_short_branches,
                                      transform_matrix)


def transform_from_ros(transform):
    t, q = transform.translation, transform.rotation
    return transform_matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])


def point_message(values):
    point = Point()
    point.x, point.y, point.z = map(float, values)
    return point


class M4OnlineTest:
    WINDOW_S = 1.0
    UPDATE_PERIOD_S = 0.1
    VOXEL_M = 0.20
    MIN_BRANCH_M = 0.60

    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.frames = deque()
        self.processing = False
        self.dropped_updates = 0
        self.update_count = 0
        self.rng = np.random.default_rng(args.seed)
        self.state = ConfirmationState()
        self.config = Config(voxel=self.VOXEL_M, window=self.WINDOW_S,
                             stride=self.UPDATE_PERIOD_S,
                             min_branch_length=self.MIN_BRANCH_M,
                             max_points=args.max_points,
                             random_seed=args.seed)
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.marker_pub = rospy.Publisher(args.marker_topic, MarkerArray, queue_size=1)
        self.candidate_pub = rospy.Publisher(args.output_ns + "/candidate", Bool, queue_size=1)
        self.confirmed_pub = rospy.Publisher(args.output_ns + "/confirmed", Bool, queue_size=1)
        self.hub_pub = rospy.Publisher(args.output_ns + "/hub", PointStamped, queue_size=1)
        self.status_pub = rospy.Publisher(args.output_ns + "/status", String, queue_size=1)
        self.cloud_sub = rospy.Subscriber(args.cloud_topic, PointCloud2,
                                          self.cloud_callback, queue_size=20)
        self.timer = rospy.Timer(rospy.Duration(self.UPDATE_PERIOD_S), self.timer_callback)
        rospy.loginfo("M4 online test: cloud=%s window=%.1fs stride=%.1fs voxel=%.2fm",
                      args.cloud_topic, self.WINDOW_S, self.UPDATE_PERIOD_S, self.VOXEL_M)

    def align_to_rotor(self, message, points):
        stamp = message.header.stamp
        timeout = rospy.Duration(0.05)
        source_frame = message.header.frame_id.lstrip("/") or self.args.output_frame
        world_from_source = transform_from_ros(self.tf_buffer.lookup_transform(
            "world", source_frame, stamp, timeout).transform)
        world_from_rotor = transform_from_ros(self.tf_buffer.lookup_transform(
            "wind_generator_world", self.args.rotor_frame, stamp, timeout).transform)
        points_world = points @ world_from_source[:3, :3].T + world_from_source[:3, 3]
        points_rotor = ((points_world - world_from_rotor[:3, 3])
                        @ world_from_rotor[:3, :3])
        source_from_rotor = np.linalg.inv(world_from_source) @ world_from_rotor
        return points_rotor, source_from_rotor, source_frame

    def cloud_callback(self, message):
        try:
            points = pointcloud_xyz(message)
            points_rotor, source_from_rotor, source_frame = self.align_to_rotor(message, points)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException,
                rospy.exceptions.ROSTimeMovedBackwardsException) as error:
            rospy.logwarn_throttle(2.0, "M4 waiting for map/rotor TF: %s", error)
            return
        stamp = message.header.stamp.to_sec()
        with self.lock:
            self.frames.append((stamp, points_rotor, source_from_rotor, source_frame))
            while self.frames and self.frames[0][0] < stamp - self.WINDOW_S:
                self.frames.popleft()

    def timer_callback(self, _event):
        with self.lock:
            if self.processing or len(self.frames) < 2:
                if self.processing:
                    self.dropped_updates += 1
                return
            self.processing = True
            frames = [(stamp, points.copy(), matrix.copy(), frame)
                      for stamp, points, matrix, frame in self.frames]
        threading.Thread(target=self.process, args=(frames,), daemon=True).start()

    def process(self, frames):
        cycle_start = time.perf_counter()
        try:
            selected = [points for _, points, _, _ in frames if len(points)]
            if not selected:
                return
            cloud = preprocess(np.concatenate(selected, axis=0), self.config, self.rng)
            if len(cloud) < 10:
                return
            extract_start = time.perf_counter()
            skeleton = METHODS["M4"](cloud, self.VOXEL_M)
            skeleton = prune_short_branches(skeleton, self.MIN_BRANCH_M)
            extract_ms = (time.perf_counter() - extract_start) * 1000.0
            observation = branch_observation(skeleton)
            confirmed, rising, falling, stable = self.state.update(observation)
            cycle_ms = (time.perf_counter() - cycle_start) * 1000.0
            self.update_count += 1
            _, _, rotor_to_output, output_frame = frames[-1]
            self.publish(skeleton, observation, confirmed, stable, rising, falling,
                         rotor_to_output, output_frame, extract_ms, cycle_ms, len(cloud))
        except Exception as error:
            rospy.logerr("M4 online update failed: %s", error)
        finally:
            with self.lock:
                self.processing = False

    @staticmethod
    def transform_points(points, matrix):
        return points @ matrix[:3, :3].T + matrix[:3, 3]

    def publish(self, skeleton, observation, confirmed, stable, rising, falling,
                rotor_to_output, output_frame, extract_ms, cycle_ms, input_points):
        stamp = rospy.Time.now()
        xyz = self.transform_points(skeleton.points, rotor_to_output)
        hub = self.transform_points(observation["hub"][None, :], rotor_to_output)[0]
        markers = MarkerArray()
        delete = Marker(); delete.action = Marker.DELETEALL; markers.markers.append(delete)

        line = Marker()
        line.header.frame_id = output_frame; line.header.stamp = stamp
        line.ns = "m4_skeleton"; line.id = 0; line.type = Marker.LINE_LIST
        line.action = Marker.ADD; line.pose.orientation.w = 1.0; line.scale.x = 0.25
        line.color.r, line.color.g, line.color.b, line.color.a = (0.05, 0.85, 1.0, 1.0)
        for a, b in skeleton.edges:
            line.points.extend([point_message(xyz[a]), point_message(xyz[b])])
        markers.markers.append(line)

        nodes = Marker()
        nodes.header = line.header; nodes.ns = "m4_nodes"; nodes.id = 1
        nodes.type = Marker.SPHERE_LIST; nodes.action = Marker.ADD
        nodes.pose.orientation.w = 1.0; nodes.scale.x = nodes.scale.y = nodes.scale.z = 0.45
        nodes.color.r, nodes.color.g, nodes.color.b, nodes.color.a = (0.0, 0.4, 1.0, 1.0)
        nodes.points = [point_message(point) for point in xyz]
        markers.markers.append(nodes)

        hub_marker = Marker()
        hub_marker.header = line.header; hub_marker.ns = "m4_hub"; hub_marker.id = 2
        hub_marker.type = Marker.SPHERE; hub_marker.action = Marker.ADD
        hub_marker.pose.position = point_message(hub); hub_marker.pose.orientation.w = 1.0
        hub_marker.scale.x = hub_marker.scale.y = hub_marker.scale.z = 1.2
        hub_marker.color.r, hub_marker.color.g, hub_marker.color.b, hub_marker.color.a = (1.0, 0.15, 0.1, 1.0)
        markers.markers.append(hub_marker)

        directions = observation["directions"]
        if len(directions) == 3:
            world_directions = directions @ rotor_to_output[:3, :3].T
            for index, direction in enumerate(world_directions):
                arrow = Marker()
                arrow.header = line.header; arrow.ns = "m4_directions"; arrow.id = 10 + index
                arrow.type = Marker.ARROW; arrow.action = Marker.ADD; arrow.pose.orientation.w = 1.0
                arrow.scale.x, arrow.scale.y, arrow.scale.z = (0.22, 0.45, 0.45)
                arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = (1.0, 0.8, 0.05, 1.0)
                arrow.points = [point_message(hub), point_message(hub + 5.0 * direction)]
                markers.markers.append(arrow)

        label = Marker()
        label.header = line.header; label.ns = "m4_status"; label.id = 20
        label.type = Marker.TEXT_VIEW_FACING; label.action = Marker.ADD
        label.pose.position = point_message(hub + np.array([0.0, 0.0, 4.0]))
        label.pose.orientation.w = 1.0; label.scale.z = 1.2
        if confirmed:
            status, color = "CONFIRMED", (0.1, 1.0, 0.2)
        elif observation["rotor_candidate"]:
            status, color = "CANDIDATE", (1.0, 0.85, 0.1)
        else:
            status, color = "SEARCHING", (1.0, 0.3, 0.1)
        label.color.r, label.color.g, label.color.b = color; label.color.a = 1.0
        deadline = "OVER" if cycle_ms > self.UPDATE_PERIOD_S * 1000 else "OK"
        label.text = (f"M4 {status} confidence={observation['confidence']:.2f}\n"
                      f"points={input_points} extract={extract_ms:.1f}ms "
                      f"cycle={cycle_ms:.1f}ms [{deadline}]\n"
                      f"updates={self.update_count} dropped={self.dropped_updates}")
        markers.markers.append(label)

        self.marker_pub.publish(markers)
        self.candidate_pub.publish(Bool(data=bool(observation["rotor_candidate"])))
        self.confirmed_pub.publish(Bool(data=bool(confirmed)))
        hub_message = PointStamped(); hub_message.header = line.header
        hub_message.point = point_message(hub); self.hub_pub.publish(hub_message)
        status_data = {
            "status": status, "candidate": bool(observation["rotor_candidate"]),
            "confirmed": bool(confirmed), "stable_candidate": bool(stable),
            "confirm_rising": bool(rising), "confirm_falling": bool(falling),
            "confidence": observation["confidence"], "extract_ms": extract_ms,
            "cycle_ms": cycle_ms, "input_points": input_points,
            "updates": self.update_count, "dropped": self.dropped_updates,
        }
        self.status_pub.publish(String(data=json.dumps(status_data, ensure_ascii=False)))


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cloud-topic", default="/wtb/cloud_without_tower")
    parser.add_argument("--output-ns", default="/wtb/rotor_m4")
    parser.add_argument("--marker-topic", default="/wtb/rotor_m4/markers")
    parser.add_argument("--output-frame", default="map")
    parser.add_argument("--rotor-frame", default="wind_generator_rotor_link")
    parser.add_argument("--max-points", type=int, default=30000)
    parser.add_argument("--seed", type=int, default=7)
    return parser.parse_args(rospy.myargv()[1:])


if __name__ == "__main__":
    rospy.init_node("m4_rotor_online_test")
    M4OnlineTest(parse_args())
    rospy.spin()
