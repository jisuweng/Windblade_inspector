#!/usr/bin/env python3
"""Online FrontGeometry stop trigger for manual tower-climb operation.

This node is deliberately a *detector*, not a flight controller.  It consumes
the tower-filtered map cloud and odometry, then publishes the one-way
``std_msgs/Bool`` stop request understood by a manually started
``tower_profile_velocity_climb`` node.  It never subscribes to Gazebo
truth/model topics and never publishes Twist.

The detector uses the frozen FrontGeometry implementation from the offline
five-bag experiment (default seed 7).  A current valid observation plus four
of five 10 Hz votes and stable finite hub estimates first lock a hub estimate.
For a fixed short period it then waits for the UAV to approach that locked
height before issuing the stop.  The final proximity rule is an online
control safeguard; it was not part of the detection-only benchmark trigger.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from types import SimpleNamespace
from typing import Deque, Iterable, Optional, Sequence, Tuple

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as point_cloud2
from geometry_msgs.msg import Point, PointStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray


_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_WORKSPACE_ROOT = os.path.dirname(_SCRIPT_DIR)
if _WORKSPACE_ROOT not in sys.path:
    sys.path.insert(0, _WORKSPACE_ROOT)

from stop_height_experiment.lib.config import DEFAULT_CONFIG  # noqa: E402
from stop_height_experiment.lib.models import Observation  # noqa: E402
from stop_height_experiment.lib.point_methods import build_point_method  # noqa: E402


CLOUD_TOPIC = "/wtb/cloud_without_tower"
ODOM_TOPIC = "/wtb/odom"
FSM_STATUS_TOPIC = "/wtb/climb/fsm_state"
STATUS_TOPIC = "/wtb/front_geometry_stop"
MAP_FRAME = "map"

REQUIRED_INPUTS = (
    (CLOUD_TOPIC, "sensor_msgs/PointCloud2"),
    (ODOM_TOPIC, "nav_msgs/Odometry"),
    (FSM_STATUS_TOPIC, "std_msgs/String"),
)


def _stamp_s(stamp: rospy.Time) -> float:
    value = float(stamp.to_sec())
    return value if math.isfinite(value) and value > 0.0 else float("nan")


def _frame_id(frame: str) -> str:
    return str(frame or "").lstrip("/")


def _wait_for_required_input(topic: str, expected_type: str) -> bool:
    """Wait until a correctly typed upstream topic publishes a message."""
    while not rospy.is_shutdown():
        actual_type = dict(rospy.get_published_topics()).get(topic)
        if actual_type is not None and actual_type != expected_type:
            rospy.logwarn_throttle(
                2.0, "%s 类型应为 %s，当前为 %s；继续等待",
                topic, expected_type, actual_type)
        if actual_type == expected_type:
            try:
                rospy.wait_for_message(topic, rospy.AnyMsg, timeout=0.25)
                return True
            except rospy.ROSException:
                rospy.loginfo_throttle(2.0, "等待输入话题的首条消息：%s", topic)
        else:
            rospy.loginfo_throttle(2.0, "等待输入话题：%s", topic)
        time.sleep(0.05)
    return False


def wait_for_required_inputs() -> None:
    for topic, expected_type in REQUIRED_INPUTS:
        if not _wait_for_required_input(topic, expected_type):
            return
        rospy.loginfo("输入已就绪：%s", topic)


def _finite_vector(values: Iterable[float], size: int) -> Optional[np.ndarray]:
    array = np.asarray(tuple(values), dtype=np.float64)
    return array if array.shape == (size,) and np.all(np.isfinite(array)) else None


@dataclass(frozen=True)
class _CloudFrame:
    stamp_s: float
    points: np.ndarray


@dataclass(frozen=True)
class _OdomFrame:
    stamp_s: float
    position: np.ndarray


class FrontGeometryConfirmation:
    """State-only confirmation gate, kept independent for deterministic tests."""

    def __init__(self, vote_window: int = 5, vote_required: int = 4,
                 hub_mad_limit_m: float = 0.5, stop_lead_m: float = 1.0,
                 use_proximity_gate: bool = True,
                 confirmation_hold_s: float = 10.0):
        self.vote_window = max(1, int(vote_window))
        self.vote_required = max(1, int(vote_required))
        self.hub_mad_limit_m = abs(float(hub_mad_limit_m))
        self.stop_lead_m = max(0.0, float(stop_lead_m))
        self.use_proximity_gate = bool(use_proximity_gate)
        self.confirmation_hold_s = max(0.0, float(confirmation_hold_s))
        self.history: Deque[Observation] = deque(maxlen=self.vote_window)
        self.latched = False
        self.geometry_confirmed = False
        self.confirmed_stamp_s = float("nan")
        self.representative_hub = np.full(3, np.nan, dtype=np.float64)
        self.representative_normal = np.full(3, np.nan, dtype=np.float64)
        self.last_reason = "awaiting observations"

    def reset(self, reason: str = "reset") -> None:
        if not self.latched:
            self.history.clear()
            self.geometry_confirmed = False
            self.confirmed_stamp_s = float("nan")
            self.last_reason = reason

    @staticmethod
    def _finite_hub(item: Observation) -> Optional[np.ndarray]:
        return _finite_vector(item.hub, 3)

    @staticmethod
    def _finite_normal(item: Observation) -> Optional[np.ndarray]:
        return _finite_vector(item.normal, 3)

    def update(self, observation: Observation, vehicle_z: float) -> bool:
        """Add one distinct 10 Hz update and return whether it newly latches."""
        if self.latched:
            return True
        if self.geometry_confirmed:
            age_s = float(observation.stamp_s - self.confirmed_stamp_s)
            if age_s > self.confirmation_hold_s:
                # Geometry is intentionally not held indefinitely: a fresh
                # 4-of-5 confirmation is required after the short approach.
                self.reset("geometry_confirmation_expired")
            else:
                if not math.isfinite(float(vehicle_z)):
                    self.last_reason = "nonfinite_vehicle_z"
                    return False
                if (not self.use_proximity_gate or
                        vehicle_z >= self.representative_hub[2] - self.stop_lead_m):
                    self.latched = True
                    self.last_reason = "confirmed_front_geometry_and_proximity"
                    return True
                self.last_reason = "approaching_locked_hub_by=%.3f_m" % (
                    self.representative_hub[2] - vehicle_z)
                return False
        if self.history and abs(self.history[-1].stamp_s - observation.stamp_s) < 1.0e-6:
            self.last_reason = "duplicate_cloud_stamp"
            return False
        self.history.append(observation)
        if not observation.candidate:
            self.last_reason = "current_front_geometry_rejected"
            return False
        if len(self.history) < self.vote_window:
            self.last_reason = "warming_confirmation_window"
            return False
        positives = [item for item in self.history if item.candidate]
        if len(positives) < self.vote_required:
            self.last_reason = "confirmation_votes=%d/%d" % (len(positives), self.vote_required)
            return False
        hub_rows = [self._finite_hub(item) for item in positives]
        hubs = np.asarray([item for item in hub_rows if item is not None], dtype=np.float64)
        if len(hubs) < self.vote_required:
            self.last_reason = "finite_hubs=%d/%d" % (len(hubs), self.vote_required)
            return False
        representative_hub = np.median(hubs, axis=0)
        median_z = float(representative_hub[2])
        mad_z = float(np.median(np.abs(hubs[:, 2] - median_z)))
        if not math.isfinite(mad_z) or mad_z > self.hub_mad_limit_m:
            self.last_reason = "hub_z_mad=%.3f>%.3f" % (mad_z, self.hub_mad_limit_m)
            return False
        if not math.isfinite(float(vehicle_z)):
            self.last_reason = "nonfinite_vehicle_z"
            return False
        normal_rows = [self._finite_normal(item) for item in positives]
        normals = np.asarray([item for item in normal_rows if item is not None], dtype=np.float64)
        representative_normal = (np.median(normals, axis=0) if len(normals)
                                 else np.full(3, np.nan, dtype=np.float64))
        normal_norm = float(np.linalg.norm(representative_normal))
        if normal_norm > 1.0e-9:
            representative_normal /= normal_norm
        self.representative_hub = representative_hub
        self.representative_normal = representative_normal
        self.geometry_confirmed = True
        self.confirmed_stamp_s = float(observation.stamp_s)
        if (not self.use_proximity_gate or
                vehicle_z >= median_z - self.stop_lead_m):
            self.latched = True
            self.last_reason = "confirmed_front_geometry_and_proximity"
            return True
        self.last_reason = "approaching_locked_hub_by=%.3f_m" % (median_z - vehicle_z)
        return False


class FrontGeometryClimbStopNode:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.expected_frame = _frame_id(args.frame)
        self._lock = threading.RLock()
        self._process_lock = threading.Lock()
        self._clouds: Deque[_CloudFrame] = deque()
        self._odometry: Deque[_OdomFrame] = deque()
        self._last_processed_stamp = float("-inf")
        self._fsm_state = ""
        self._triggered = False
        self._method = build_point_method("FrontGeometry", config=DEFAULT_CONFIG,
                                          seed=args.seed)
        self._gate = FrontGeometryConfirmation(
            vote_window=DEFAULT_CONFIG.vote_window,
            vote_required=DEFAULT_CONFIG.vote_required,
            hub_mad_limit_m=DEFAULT_CONFIG.hub_mad_limit_m,
            stop_lead_m=args.stop_lead_m,
            use_proximity_gate=not args.no_proximity_gate,
            confirmation_hold_s=args.confirmation_hold_s)

        self.stop_pub = rospy.Publisher(args.stop_topic, Bool, queue_size=1, latch=True)
        self.candidate_pub = rospy.Publisher(args.status_topic + "/candidate", Bool, queue_size=1)
        self.confirmed_pub = rospy.Publisher(args.status_topic + "/confirmed", Bool,
                                             queue_size=1, latch=True)
        self.hub_pub = rospy.Publisher(args.status_topic + "/hub", PointStamped, queue_size=1)
        self.normal_pub = rospy.Publisher(args.status_topic + "/normal", Vector3Stamped,
                                          queue_size=1)
        self.status_pub = rospy.Publisher(args.status_topic, String, queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher(args.status_topic + "/markers", MarkerArray,
                                          queue_size=1, latch=True)

        self.cloud_sub = rospy.Subscriber(args.cloud_topic, PointCloud2, self._cloud_callback,
                                          queue_size=1, buff_size=2 ** 24)
        self.odom_sub = rospy.Subscriber(args.odom_topic, Odometry, self._odom_callback,
                                         queue_size=50)
        self.fsm_sub = rospy.Subscriber(args.fsm_status_topic, String, self._fsm_callback,
                                        queue_size=1)

        # This is intentionally published once: false cannot reset the climb
        # controller, but it makes the producer state inspectable before a true.
        self.stop_pub.publish(Bool(data=False))
        self.confirmed_pub.publish(Bool(data=False))
        clear = Marker()
        clear.action = Marker.DELETEALL
        self.marker_pub.publish(MarkerArray(markers=[clear]))
        self._publish_status("started")
        self.timer = rospy.Timer(rospy.Duration(1.0 / args.rate), self._timer_callback)

    def _publish_status(self, state: str, observation: Optional[Observation] = None,
                        extra: Optional[dict] = None) -> None:
        payload = {
            "state": state,
            "method": "FrontGeometry",
            "seed": int(self.args.seed),
            "triggered": bool(self._triggered),
            "geometry_confirmed": bool(self._gate.geometry_confirmed),
            "confirmation": self._gate.last_reason,
        }
        if observation is not None:
            payload.update({
                "stamp_s": round(float(observation.stamp_s), 6),
                "candidate": bool(observation.candidate),
                "confidence": round(float(observation.confidence), 4),
                "reason": str(observation.reason),
                "runtime_ms": round(float(observation.runtime_ms), 3),
            })
        if extra:
            payload.update(extra)
        self.status_pub.publish(String(data=json.dumps(payload, sort_keys=True)))

    def _cloud_callback(self, message: PointCloud2) -> None:
        if _frame_id(message.header.frame_id) != self.expected_frame:
            rospy.logwarn_throttle(2.0, "Ignoring cloud frame %r; expected %r",
                                   _frame_id(message.header.frame_id), self.expected_frame)
            return
        stamp_s = _stamp_s(message.header.stamp)
        if not math.isfinite(stamp_s):
            rospy.logwarn_throttle(2.0, "Ignoring cloud with invalid header timestamp")
            return
        try:
            values = list(point_cloud2.read_points(message, field_names=("x", "y", "z"),
                                                    skip_nans=True))
            points = np.asarray(values, dtype=np.float64).reshape((-1, 3))
        except Exception as error:
            rospy.logwarn_throttle(2.0, "Cannot decode cloud: %s", error)
            return
        points = points[np.all(np.isfinite(points), axis=1)] if len(points) else points
        with self._lock:
            self._clouds.append(_CloudFrame(stamp_s, points))
            cutoff = stamp_s - max(1.0, self.args.window_s) - 0.25
            while self._clouds and self._clouds[0].stamp_s < cutoff:
                self._clouds.popleft()

    def _odom_callback(self, message: Odometry) -> None:
        if _frame_id(message.header.frame_id) != self.expected_frame:
            rospy.logwarn_throttle(2.0, "Ignoring odometry frame %r; expected %r",
                                   _frame_id(message.header.frame_id), self.expected_frame)
            return
        stamp_s = _stamp_s(message.header.stamp)
        position = _finite_vector((message.pose.pose.position.x, message.pose.pose.position.y,
                                   message.pose.pose.position.z), 3)
        if not math.isfinite(stamp_s) or position is None:
            rospy.logwarn_throttle(2.0, "Ignoring invalid odometry")
            return
        with self._lock:
            self._odometry.append(_OdomFrame(stamp_s, position))
            cutoff = stamp_s - max(2.0, self.args.window_s + 1.0)
            while self._odometry and self._odometry[0].stamp_s < cutoff:
                self._odometry.popleft()

    def _fsm_callback(self, message: String) -> None:
        with self._lock:
            self._fsm_state = str(message.data or "").strip()

    @staticmethod
    def _interpolate_position(frames: Sequence[_OdomFrame], stamp_s: float) -> Optional[np.ndarray]:
        if not frames:
            return None
        earlier = None
        for frame in frames:
            if frame.stamp_s >= stamp_s:
                if earlier is None:
                    return frame.position.copy() if abs(frame.stamp_s - stamp_s) <= 0.15 else None
                span = frame.stamp_s - earlier.stamp_s
                if span <= 1.0e-9:
                    return frame.position.copy()
                ratio = (stamp_s - earlier.stamp_s) / span
                if ratio < -1.0e-6 or ratio > 1.000001:
                    return None
                return earlier.position + ratio * (frame.position - earlier.position)
            earlier = frame
        return earlier.position.copy() if stamp_s - earlier.stamp_s <= 0.15 else None

    def _publish_geometry(self, observation: Observation) -> None:
        stamp = rospy.Time.from_sec(float(observation.stamp_s))
        hub = _finite_vector(observation.hub, 3)
        if hub is not None:
            message = PointStamped()
            message.header.stamp = stamp
            message.header.frame_id = self.expected_frame
            message.point.x, message.point.y, message.point.z = (float(hub[0]), float(hub[1]),
                                                                  float(hub[2]))
            self.hub_pub.publish(message)
        normal = _finite_vector(observation.normal, 3)
        if normal is not None:
            message = Vector3Stamped()
            message.header.stamp = stamp
            message.header.frame_id = self.expected_frame
            message.vector.x, message.vector.y, message.vector.z = (
                float(normal[0]), float(normal[1]), float(normal[2]))
            self.normal_pub.publish(message)

    def _marker(self, marker_id: int, marker_type: int, stamp: rospy.Time) -> Marker:
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self.expected_frame
        marker.ns = "front_geometry_stop"
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def _delete_marker(self, marker_id: int, stamp: rospy.Time) -> Marker:
        marker = self._marker(marker_id, Marker.SPHERE, stamp)
        marker.action = Marker.DELETE
        return marker

    def _publish_visualization(self, observation: Observation, vehicle_position: np.ndarray) -> None:
        """Publish a self-contained RViz view of candidate, lock, and stop state."""
        stamp = rospy.Time.from_sec(float(observation.stamp_s))
        if self._gate.geometry_confirmed:
            hub = self._gate.representative_hub
            normal = self._gate.representative_normal
        else:
            hub = _finite_vector(observation.hub, 3)
            normal = _finite_vector(observation.normal, 3)
        hub = _finite_vector(hub, 3) if hub is not None else None
        normal = _finite_vector(normal, 3) if normal is not None else None
        result = MarkerArray()
        if hub is None:
            result.markers.extend(self._delete_marker(marker_id, stamp)
                                  for marker_id in range(4))
            self.marker_pub.publish(result)
            return

        # Yellow: current candidate; green: locked, approaching; red: true
        # has been sent to the climb FSM.  Grey means an unconfirmed rejected
        # geometric estimate, retained to make failures inspectable in RViz.
        if self._triggered:
            color = (1.0, 0.12, 0.08, 1.0)
            label = "STOP TRIGGERED"
        elif self._gate.geometry_confirmed:
            color = (0.10, 1.0, 0.25, 1.0)
            label = "HUB LOCKED / APPROACH"
        elif observation.candidate:
            color = (1.0, 0.78, 0.05, 1.0)
            label = "FRONTGEOMETRY CANDIDATE"
        else:
            color = (0.55, 0.55, 0.55, 0.55)
            label = "GEOMETRY REJECTED"

        sphere = self._marker(0, Marker.SPHERE, stamp)
        sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z = hub
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.85
        sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = color
        result.markers.append(sphere)

        if normal is not None and float(np.linalg.norm(normal)) > 1.0e-9:
            arrow = self._marker(1, Marker.ARROW, stamp)
            arrow.points = [Point(x=float(hub[0]), y=float(hub[1]), z=float(hub[2])),
                            Point(x=float(hub[0] + 3.0 * normal[0]),
                                  y=float(hub[1] + 3.0 * normal[1]),
                                  z=float(hub[2] + 3.0 * normal[2]))]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.12, 0.28, 0.34
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = color
            result.markers.append(arrow)
        else:
            result.markers.append(self._delete_marker(1, stamp))

        stop_plane = self._marker(2, Marker.CYLINDER, stamp)
        stop_plane.pose.position.x = float(hub[0])
        stop_plane.pose.position.y = float(hub[1])
        stop_plane.pose.position.z = float(hub[2] - self.args.stop_lead_m)
        stop_plane.scale.x = stop_plane.scale.y = 2.8
        stop_plane.scale.z = 0.10
        stop_plane.color.r, stop_plane.color.g, stop_plane.color.b = color[:3]
        stop_plane.color.a = 0.38
        result.markers.append(stop_plane)

        text = self._marker(3, Marker.TEXT_VIEW_FACING, stamp)
        text.pose.position.x = float(hub[0])
        text.pose.position.y = float(hub[1])
        text.pose.position.z = float(hub[2] + 1.0)
        text.scale.z = 0.55
        text.color.r, text.color.g, text.color.b, text.color.a = color
        text.text = "%s\nhub z=%.2f, uav z=%.2f, stop z=%.2f\n%s" % (
            label, hub[2], float(vehicle_position[2]),
            hub[2] - self.args.stop_lead_m, self._gate.last_reason)
        result.markers.append(text)
        self.marker_pub.publish(result)

    def _timer_callback(self, _event: rospy.timer.TimerEvent) -> None:
        if self._triggered or not self._process_lock.acquire(blocking=False):
            return
        try:
            with self._lock:
                fsm_state = self._fsm_state
                clouds = tuple(self._clouds)
                odometry = tuple(self._odometry)
            if fsm_state != "TOWER_CLIMB":
                self._gate.reset("waiting_for_TOWER_CLIMB")
                self._publish_status("waiting_for_climb_state", extra={"fsm_state": fsm_state})
                return
            if not clouds:
                self._publish_status("waiting_for_cloud")
                return
            stamp_s = clouds[-1].stamp_s
            if stamp_s <= self._last_processed_stamp + 1.0e-6:
                return
            position = self._interpolate_position(odometry, stamp_s)
            if position is None:
                self._publish_status("waiting_for_odometry")
                return
            window = [frame.points for frame in clouds
                      if stamp_s - self.args.window_s < frame.stamp_s <= stamp_s and len(frame.points)]
            points = (np.concatenate(window, axis=0) if window
                      else np.empty((0, 3), dtype=np.float64))
            update = SimpleNamespace(stamp_s=stamp_s, points=points, position=position,
                                     status="")
            observation = self._method.observe(update)
            self._last_processed_stamp = stamp_s
            self.candidate_pub.publish(Bool(data=bool(observation.candidate)))
            self._publish_geometry(observation)
            triggered = self._gate.update(observation, float(position[2]))
            if triggered:
                self._triggered = True
            self._publish_visualization(observation, position)
            self._publish_status("evaluated", observation,
                                 {"vehicle_z": round(float(position[2]), 4),
                                  "fsm_state": fsm_state})
            if triggered:
                self.confirmed_pub.publish(Bool(data=True))
                hub = self._gate.representative_hub
                self.stop_pub.publish(Bool(data=True))
                rospy.logwarn("FrontGeometry climb stop latched: z=%.3f, estimated hub_z=%.3f",
                              position[2], hub[2])
                self._publish_status("stop_triggered", observation)
        except Exception as error:
            rospy.logerr_throttle(1.0, "FrontGeometry stop update failed closed: %s", error)
            self._publish_status("error", extra={"error": type(error).__name__})
        finally:
            self._process_lock.release()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stop-topic", default="/wtb/climb/stop")
    parser.add_argument("--stop-lead-m", type=float, default=1.0,
                        help="Stop only once UAV z reaches estimated hub z minus this margin.")
    args = parser.parse_args()
    if args.stop_lead_m < 0.0:
        parser.error("--stop-lead-m must be non-negative")
    args.cloud_topic = CLOUD_TOPIC
    args.odom_topic = ODOM_TOPIC
    args.fsm_status_topic = FSM_STATUS_TOPIC
    args.status_topic = STATUS_TOPIC
    args.frame = MAP_FRAME
    args.rate = 10.0
    args.window_s = DEFAULT_CONFIG.window_s
    args.seed = 7
    args.no_proximity_gate = False
    args.confirmation_hold_s = 10.0
    return args


def main() -> int:
    args = parse_args()
    rospy.init_node("front_geometry_climb_stop")
    wait_for_required_inputs()
    if rospy.is_shutdown():
        return 0
    FrontGeometryClimbStopNode(args)
    rospy.loginfo("FrontGeometry stop node ready: cloud=%s odom=%s stop=%s",
                  args.cloud_topic, args.odom_topic, args.stop_topic)
    rospy.spin()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
