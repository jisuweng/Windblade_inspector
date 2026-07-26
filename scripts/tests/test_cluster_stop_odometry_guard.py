#!/usr/bin/env python3
"""Offline checks for fail-closed post-detection odometry handling."""

import os
import sys
from types import SimpleNamespace

import numpy as np
import rospy
from nav_msgs.msg import Odometry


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
    node.last_groups = None
    node.last_match = None
    node.last_header = None
    node.stop_pub = Recorder()
    node.status_pub = Recorder()
    node.marker_pub = Recorder()
    return node


def run():
    rospy.rostime.set_rostime_initialized(True)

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
