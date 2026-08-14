#!/usr/bin/env python3
"""Offline checks for fail-closed post-detection odometry handling."""

import os
import sys
from types import SimpleNamespace

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from nav_msgs.msg import Odometry
from std_msgs.msg import Header


sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cluster_stop_climb import ClusterStopClimb  # noqa: E402


class Recorder:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def make_node():
    node = object.__new__(ClusterStopClimb)
    node.args = SimpleNamespace(
        post_detection_climb_distance=2.0,
        odom_timeout=1.0,
    )
    node.odom = None
    node.odom_time = rospy.Time(0)
    node.odom_frame = ""
    node.last_cloud_frame = "map"
    node.triggered = False
    node.pending_stop = False
    node.post_climb_start_z = None
    node.last_rotor = None
    node.last_header = None
    node.last_status = None
    node.stop_pub = Recorder()
    node.status_pub = Recorder()
    node.marker_pub = Recorder()
    return node


def run():
    rospy.rostime.set_rostime_initialized(True)

    debug = make_node()
    debug.publish_markers(None, Header(frame_id="map"))
    if debug.marker_pub.messages:
        raise RuntimeError("markers were published while DEBUG was disabled")
    debug.args.debug = True
    debug.publish_markers(None, Header(frame_id="map"))
    if len(debug.marker_pub.messages) != 1:
        raise RuntimeError("DEBUG did not enable marker publication")

    status = make_node()
    status.publish_status("WAITING_FOR_ROTOR")
    status.publish_status("WAITING_FOR_ROTOR")
    if len(status.status_pub.messages) != 1:
        raise RuntimeError("unchanged detector status was published twice")

    # One miss must break a confirm_frames sequence.  allowed_missed_frames
    # keeps only the last debug candidate; it must not preserve stop evidence.
    confirmation = make_node()
    confirmation.args.voxel_size = 0.0
    confirmation.args.max_points = 10
    confirmation.args.min_cluster_points = 1
    confirmation.args.allowed_missed_frames = 8
    confirmation.args.confirm_frames = 2
    confirmation.args.debug = False
    confirmation.confirmed_frames = 0
    confirmation.missed_frames = 0
    confirmation.last_rotor = None
    confirmation.triggered = False
    confirmation.pending_stop = False
    confirmation.started = False
    confirmation.largest_cluster = lambda points: points
    candidate = {"hub": np.zeros(3)}
    fits = [candidate, None, candidate, candidate]
    confirmation.fit_rotor = lambda _cluster: fits.pop(0)
    confirmation.start_post_detection_climb = (
        lambda: setattr(confirmation, "started", True))
    cloud = pc2.create_cloud_xyz32(Header(frame_id="map"), [(0.0, 0.0, 0.0)])
    empty_cloud = pc2.create_cloud_xyz32(Header(frame_id="map"), [])
    confirmation.cloud_cb(cloud)
    confirmation.cloud_cb(empty_cloud)
    confirmation.cloud_cb(cloud)
    if confirmation.started or confirmation.confirmed_frames != 1:
        raise RuntimeError("a missed cloud did not reset consecutive confirmation")
    confirmation.cloud_cb(cloud)
    if not confirmation.started:
        raise RuntimeError("two consecutive rotor detections were not confirmed")

    no_odom = make_node()
    no_odom.start_post_detection_climb()
    if not no_odom.triggered or not no_odom.stop_pub.messages[-1].data:
        raise RuntimeError("missing odometry did not trigger an immediate safe stop")

    valid = make_node()
    message = Odometry()
    message.header.frame_id = "/map"
    message.pose.pose.position.z = 10.0
    message.pose.pose.orientation.w = 1.0
    valid.odom_cb(message)
    valid.start_post_detection_climb()
    if not valid.pending_stop or valid.post_climb_start_z != 10.0:
        raise RuntimeError("fresh same-frame odometry did not start measured post-climb")

    invalid = Odometry()
    invalid.header.frame_id = "map"
    invalid.pose.pose.position.z = float("nan")
    previous = valid.odom.copy()
    valid.odom_cb(invalid)
    if not np.array_equal(valid.odom, previous):
        raise RuntimeError("non-finite odometry overwrote the last valid sample")

    valid.odom_time = rospy.Time(0)
    if valid.odom_is_fresh(rospy.Time.now(), "map"):
        raise RuntimeError("stale odometry was accepted")

    print("cluster stop odometry guard test passed")


if __name__ == "__main__":
    run()
