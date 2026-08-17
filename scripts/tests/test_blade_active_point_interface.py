#!/usr/bin/env python3
"""Offline checks for the executor-to-PX4 active point contract."""

import os
import sys
import threading
import unittest
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import rospy
from geometry_msgs.msg import Point
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


SCRIPTS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from blade_flight_point_px4_controller import (  # noqa: E402
    BladeFlightPointPX4Controller,
    ControllerConfig,
    CONTROL_NAMESPACE,
    DEFAULT_POINTS_TOPIC,
    DEFAULT_POINTS_TIMEOUT_S,
    FLIGHT_NAMESPACE,
    PHASE_ERROR,
)
from blade_bbox_inspection_flight_controller import (  # noqa: E402
    APPROACH_BLADE,
    RED_DOWN,
    BladeBBoxInspectionFlightController,
)


def marker(namespace, stamp, frame, value):
    message = Marker()
    message.header.stamp = stamp
    message.header.frame_id = frame
    message.ns = namespace
    message.action = Marker.ADD
    message.points = [Point(x=value, y=value + 1.0, z=value + 2.0)]
    return message


def pair_message(stamp, frame="map", reverse=False):
    control = marker(CONTROL_NAMESPACE, stamp, frame, 1.0)
    flight = marker(FLIGHT_NAMESPACE, stamp, frame, 4.0)
    markers = [flight, control] if reverse else [control, flight]
    return MarkerArray(markers=markers)


def bare_controller():
    controller = object.__new__(BladeFlightPointPX4Controller)
    controller.lock = threading.RLock()
    controller.config = SimpleNamespace(
        points_timeout=1.0,
    )
    controller.control_points = np.empty((0, 3), dtype=np.float64)
    controller.flight_points = np.empty((0, 3), dtype=np.float64)
    controller.points_frame = ""
    controller.points_stamp = rospy.Time(0)
    controller.points_receive_time = rospy.Time(0)
    controller.master_state_entered = rospy.Time(0)
    controller.coordinate_fault = False
    controller.fault_latched = False
    controller.cached_conflicts = []
    controller.last_conflict_check = rospy.Time(0)
    return controller


def bare_executor(state, now):
    executor = object.__new__(BladeBBoxInspectionFlightController)
    executor.state = state
    executor.state_entered = now - rospy.Duration(10.0)
    executor.stage_input_grace_period = 5.0
    executor.uav_position = np.zeros(3)
    executor.pose_receive_time = now
    executor.pose_timeout = 3.0
    executor.cloud_timeout = 5.0
    executor.path_timeout = 3.0
    executor.control_point_timeout = 3.0
    executor.paths_receive_time = now
    executor.bbox = SimpleNamespace(
        valid=True,
        frozen=False,
        last_cloud_stamp=now - rospy.Duration(10.0),
    )
    return executor


class RecordingPublisher:
    def __init__(self):
        self.messages = []
        self.unregistered = False

    def publish(self, message):
        self.messages.append(message)

    def unregister(self):
        self.unregistered = True


class BladeActivePointInterfaceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rospy.rostime.set_rostime_initialized(True)

    def test_default_topic_is_the_executor_topic(self):
        self.assertEqual(
            DEFAULT_POINTS_TOPIC, "/blade_inspection/active_point_pair")
        with patch(
                "blade_flight_point_px4_controller.rospy.get_param",
                side_effect=lambda _name, default=None: default):
            config = ControllerConfig()
        self.assertEqual(config.points_topic, DEFAULT_POINTS_TOPIC)
        self.assertEqual(config.points_timeout, DEFAULT_POINTS_TIMEOUT_S)
        self.assertEqual(config.max_setpoint_speed, 1.0)
        self.assertFalse(config.switch_mode_on_disable)

    def test_live_cloud_stage_rejects_stale_cloud(self):
        now = rospy.Time(100.0)
        executor = bare_executor(APPROACH_BLADE, now)

        self.assertEqual(
            executor._input_error_locked(now), "叶片点云长时间丢失")

    def test_frozen_bbox_stage_accepts_stale_cloud(self):
        now = rospy.Time(100.0)
        executor = bare_executor(RED_DOWN, now)
        executor.bbox.frozen = True

        self.assertEqual(executor._input_error_locked(now), "")

    def test_frozen_bbox_stage_requires_valid_frozen_geometry(self):
        now = rospy.Time(100.0)
        executor = bare_executor(RED_DOWN, now)

        self.assertEqual(executor._input_error_locked(now), "观察盒尚未冻结")
        executor.bbox.frozen = True
        executor.bbox.valid = False
        self.assertEqual(
            executor._input_error_locked(now), "没有有效的冻结观察盒")

    def test_frozen_bbox_stage_still_rejects_stale_path(self):
        now = rospy.Time(100.0)
        executor = bare_executor(RED_DOWN, now)
        executor.bbox.frozen = True
        executor.paths_receive_time = now - rospy.Duration(4.0)

        self.assertEqual(
            executor._input_error_locked(now), "飞行路径数据超时")

    def test_valid_pair_is_parsed_regardless_of_marker_order(self):
        controller = bare_controller()
        stamp = rospy.Time.now()
        controller._points_callback(pair_message(stamp, reverse=True))

        self.assertEqual(controller.points_frame, "map")
        self.assertEqual(controller.control_points.shape, (1, 3))
        self.assertEqual(controller.flight_points.shape, (1, 3))
        self.assertNotEqual(controller.points_receive_time, rospy.Time(0))
        self.assertTrue(controller._points_fresh_locked(stamp)[0])

    def test_missing_namespace_does_not_refresh_or_replace_points(self):
        controller = bare_controller()
        old_stamp = rospy.Time.now()
        controller._points_callback(pair_message(old_stamp))
        old_receive_time = controller.points_receive_time

        malformed = MarkerArray(
            markers=[marker(CONTROL_NAMESPACE,
                            old_stamp + rospy.Duration(0.1), "map", 9.0)])
        controller._points_callback(malformed)

        self.assertEqual(controller.points_receive_time, old_receive_time)
        self.assertEqual(controller.flight_points.shape, (1, 3))

    def test_invalid_pair_is_cleared_and_frame_mismatch_is_ignored(self):
        controller = bare_controller()
        stamp = rospy.Time.now()
        invalid_control = marker(CONTROL_NAMESPACE, stamp, "map", 1.0)
        invalid_flight = marker(FLIGHT_NAMESPACE, stamp, "map", 4.0)
        invalid_control.points[0].x = float("nan")
        controller._points_callback(
            MarkerArray(markers=[invalid_control, invalid_flight]))
        self.assertEqual(controller.flight_points.size, 0)
        self.assertEqual(controller.points_receive_time, rospy.Time(0))

        controller._points_callback(pair_message(stamp))
        receive_time = controller.points_receive_time
        controller._points_callback(pair_message(rospy.Time(0)))
        self.assertEqual(controller.points_receive_time, receive_time)
        frame_mismatch = MarkerArray(markers=[
            marker(CONTROL_NAMESPACE, stamp + rospy.Duration(0.2), "map", 1.0),
            marker(FLIGHT_NAMESPACE, stamp + rospy.Duration(0.2), "other", 4.0),
        ])
        controller._points_callback(frame_mismatch)
        self.assertEqual(controller.points_receive_time, receive_time)
        stamp_mismatch = MarkerArray(markers=[
            marker(CONTROL_NAMESPACE, stamp + rospy.Duration(0.2), "map", 1.0),
            marker(FLIGHT_NAMESPACE, stamp + rospy.Duration(0.3), "map", 4.0),
        ])
        controller._points_callback(stamp_mismatch)
        self.assertEqual(controller.points_receive_time, receive_time)

    def test_fsm_change_clears_points_and_freshness(self):
        controller = bare_controller()
        stamp = rospy.Time.now()
        controller._points_callback(pair_message(stamp))
        controller.master_state = ""
        controller.enabled = False
        controller.phase = "DISABLED"
        controller.arrival_start = None
        controller.fault_reported = False
        controller.local_position = None
        controller._fsm_state_callback(String(data="BLADE_APPROACH"))

        self.assertEqual(controller.control_points.size, 0)
        self.assertEqual(controller.flight_points.size, 0)
        self.assertEqual(controller.points_frame, "")
        self.assertEqual(controller.points_stamp, rospy.Time(0))
        self.assertEqual(controller.points_receive_time, rospy.Time(0))

    def test_receive_and_header_timeouts_are_distinct(self):
        controller = bare_controller()
        now = rospy.Time(100.0)
        controller.points_receive_time = rospy.Time(99.5)
        controller.points_stamp = rospy.Time(99.5)
        self.assertTrue(controller._points_fresh_locked(now)[0])

        controller.points_receive_time = rospy.Time(98.5)
        self.assertFalse(controller._points_fresh_locked(now)[0])

        controller.points_receive_time = rospy.Time(99.5)
        controller.points_stamp = rospy.Time(98.5)
        self.assertFalse(controller._points_fresh_locked(now)[0])

        controller.points_stamp = rospy.Time(99.5)
        controller.master_state_entered = rospy.Time(99.6)
        self.assertFalse(controller._points_fresh_locked(now)[0])

    def test_fault_latches_without_creating_a_command_publisher(self):
        controller = bare_controller()
        controller.phase = "DISABLED"
        controller.error_text = ""
        controller.command_pub = None
        controller.local_position = np.asarray((1.0, 2.0, 3.0))
        controller.local_yaw = 0.5
        controller.enabled = True
        controller.fault_latched = False
        controller.coordinate_fault = False
        controller.fault_reported = False
        controller.fault_pub = RecordingPublisher()
        controller._publish_status_locked = Mock()
        controller._ensure_command_publisher_locked = Mock()

        controller._report_fault_locked("检测到其他控制发布器")

        self.assertEqual(controller.phase, PHASE_ERROR)
        self.assertTrue(controller.fault_latched)
        self.assertFalse(controller.enabled)
        self.assertIsNone(controller.command_pub)
        controller._ensure_command_publisher_locked.assert_not_called()
        self.assertEqual(len(controller.fault_pub.messages), 1)

    def test_timer_does_not_reenable_a_latched_fault(self):
        controller = bare_controller()
        controller.master_state = "BLADE_APPROACH"
        controller.fault_latched = True
        controller.error_text = "故障锁存"
        controller.command_pub = None
        controller.ready_pub = RecordingPublisher()
        controller._coordination_ready_locked = Mock(return_value=True)
        controller._inputs_ready_locked = Mock(return_value=(True, "READY"))
        controller._ensure_command_publisher_locked = Mock()
        controller._publish_status_locked = Mock()

        controller._timer_callback(None)

        controller._inputs_ready_locked.assert_not_called()
        controller._ensure_command_publisher_locked.assert_not_called()
        controller._publish_status_locked.assert_called_once_with("故障锁存")

    def test_leaving_active_phase_clears_latch_and_releases_publisher(self):
        controller = bare_controller()
        command_pub = RecordingPublisher()
        controller.master_state = "BLADE_APPROACH"
        controller.command_pub = command_pub
        controller.enabled = True
        controller.phase = "ACTIVE"
        controller.arrival_start = rospy.Time.now()
        controller.fault_latched = True
        controller.fault_reported = True
        controller.cached_conflicts = ["stale conflict"]
        controller.last_conflict_check = rospy.Time.now()
        controller._disable_locked = Mock()

        controller._fsm_state_callback(String(data="TOWER_HOLD"))

        controller._disable_locked.assert_called_once()
        self.assertTrue(command_pub.unregistered)
        self.assertIsNone(controller.command_pub)
        self.assertFalse(controller.fault_latched)
        self.assertFalse(controller.fault_reported)
        self.assertEqual(controller.cached_conflicts, [])
        self.assertEqual(controller.last_conflict_check, rospy.Time(0))

    def test_active_phase_transition_holds_position_until_new_target(self):
        controller = bare_controller()
        controller.master_state = "BLADE_APPROACH"
        controller.command_pub = RecordingPublisher()
        controller.local_position = np.asarray((4.0, 5.0, 6.0))
        controller.local_yaw = 0.75
        controller.command_position = np.zeros(3)
        controller.command_yaw = 0.0
        controller.enabled = True
        controller.phase = "ACTIVE"
        controller.arrival_start = rospy.Time.now()
        controller.fault_latched = False
        controller.fault_reported = False
        controller._publish_command_locked = Mock()

        controller._fsm_state_callback(String(data="BLADE_YELLOW"))

        np.testing.assert_array_equal(
            controller.command_position, controller.local_position)
        self.assertEqual(controller.command_yaw, controller.local_yaw)
        controller._publish_command_locked.assert_called_once_with()
        self.assertFalse(controller.enabled)
        self.assertIsNotNone(controller.command_pub)

    def test_unowned_active_exit_does_not_change_px4_mode(self):
        controller = bare_controller()
        controller.master_state = "BLADE_APPROACH"
        controller.command_pub = None
        controller.enabled = False
        controller.phase = "DISABLED"
        controller.arrival_start = None
        controller.fault_reported = False
        controller._disable_locked = Mock()

        controller._fsm_state_callback(String(data="INSPECTION_ERROR"))

        controller._disable_locked.assert_not_called()
        self.assertIsNone(controller.command_pub)

    def test_control_authority_has_no_parallel_enable_interface(self):
        with open(os.path.join(
                SCRIPTS_DIR, "blade_flight_point_px4_controller.py"),
                encoding="utf-8") as source_file:
            px4_source = source_file.read()
        with open(os.path.join(
                SCRIPTS_DIR,
                "blade_bbox_inspection_flight_controller.py"),
                encoding="utf-8") as source_file:
            executor_source = source_file.read()

        self.assertNotIn("_enable_callback", px4_source)
        self.assertNotIn("~enable", px4_source)
        self.assertNotIn("controller_enable_service", executor_source)
        self.assertNotIn("_set_controller_locked", executor_source)
        self.assertNotIn("auto_enable_controller", executor_source)
        self.assertNotIn("planner_enable_pub", executor_source)
        self.assertIn("stage_input_grace_period", executor_source)

    def test_px4_controller_uses_single_xtdrone_latest_output_path(self):
        with open(os.path.join(
                SCRIPTS_DIR, "blade_flight_point_px4_controller.py"),
                encoding="utf-8") as source_file:
            px4_source = source_file.read()

        self.assertNotIn("BACKEND_MAVROS", px4_source)
        self.assertNotIn("TARGET_SEQUENTIAL", px4_source)
        self.assertIn("self.config.xtdrone_pose_topic", px4_source)

    def test_offset_pairing_prefers_newest_timestamped_samples(self):
        controller = object.__new__(BladeFlightPointPX4Controller)
        controller.local_pose_history = [
            (rospy.Time(10.0), np.asarray((10.0, 0.0, 0.0))),
            (rospy.Time(11.0), np.asarray((11.0, 0.0, 0.0))),
        ]
        controller.wtb_pose_history = [
            (rospy.Time(10.0), np.asarray((0.0, 0.0, 0.0))),
            (rospy.Time(11.0), np.asarray((0.0, 0.0, 0.0))),
        ]
        controller.config = SimpleNamespace(
            offset_pair_tolerance=0.05,
            offset_error_limit=0.3,
            offset_error_confirmations=3,
            offset_min_samples=1,
        )
        controller.last_offset_pair = (
            rospy.Time(10.0).to_nsec(), rospy.Time(10.0).to_nsec())
        controller.offset_samples = deque(maxlen=10)
        controller.world_to_local_offset = np.asarray((10.0, 0.0, 0.0))
        controller.offset_bad_count = 0
        controller.offset_bad_since = rospy.Time(0)
        controller.master_state = "TOWER_HOLD"
        controller._report_fault_locked = Mock()

        controller._update_offset_locked()

        self.assertEqual(
            controller.last_offset_pair,
            (rospy.Time(11.0).to_nsec(), rospy.Time(11.0).to_nsec()))
        np.testing.assert_array_equal(
            controller.offset_samples[-1], np.asarray((11.0, 0.0, 0.0)))
        controller._report_fault_locked.assert_not_called()

    def test_active_offset_outlier_is_not_added_to_transform_window(self):
        controller = object.__new__(BladeFlightPointPX4Controller)
        controller.local_pose_history = [
            (rospy.Time(11.0), np.asarray((1.0, 0.0, 0.0))),
        ]
        controller.wtb_pose_history = [
            (rospy.Time(11.0), np.asarray((0.0, 0.0, 0.0))),
        ]
        controller.config = SimpleNamespace(
            offset_pair_tolerance=0.05,
            offset_error_limit=0.3,
            offset_error_confirmations=5,
            offset_error_duration=0.5,
            offset_min_samples=1,
        )
        controller.last_offset_pair = None
        controller.offset_samples = deque(
            [np.asarray((0.0, 0.0, 0.0))], maxlen=10)
        controller.world_to_local_offset = np.asarray((0.0, 0.0, 0.0))
        controller.offset_bad_count = 0
        controller.offset_bad_since = rospy.Time(0)
        controller.master_state = "BLADE_RED"
        controller._report_fault_locked = Mock()

        controller._update_offset_locked()

        self.assertEqual(len(controller.offset_samples), 1)
        np.testing.assert_array_equal(
            controller.world_to_local_offset, np.asarray((0.0, 0.0, 0.0)))
        self.assertEqual(controller.offset_bad_count, 1)
        controller._report_fault_locked.assert_not_called()


if __name__ == "__main__":
    unittest.main()
