#!/usr/bin/env python3
"""叶片停机角估计节点。"""

import math
import threading
import numpy as np
import rospy
from geometry_msgs.msg import PointStamped, PoseArray, Vector3Stamped
from std_msgs.msg import Bool, Float32, Float32MultiArray, Header, String
from visualization_msgs.msg import Marker, MarkerArray
BLADE_SPACING_TARGET_DEG = 120.0
BLADE_SPACING_TOLERANCE_DEG = 15.0
ARROW_LENGTH_M = 8.0
ZERO_AXIS_LENGTH_M = 3.0
PROCESS_RATE_HZ = 5.0
def unit(vector):
    norm = float(np.linalg.norm(vector))
    return vector / norm if norm > 1.0e-9 else None
class BladeRestAngleEstimator:
    def __init__(self):
        self._geometry_lock = threading.RLock()
        self.hub = None
        self.hub_identity = None
        self.normal = None
        self.normal_identity = None
        self.directions = None
        self.direction_identity = None
        self.tower_reference = None
        self.tower_reference_frame = ""
        self.tower_reference_point_identity = None
        self.tower_reference_identity = None
        self.tower_reference_ready = False
        self.frame_id = "map"
        self.geometry_converged = False
        self.converged_iteration = 0
        self.converged_identity = None
        self._published_signature = None
        self.allow_gravity_fallback = bool(rospy.get_param(
            "~rest_angle/allow_gravity_fallback", False))
        rospy.Subscriber("/hub_center", PointStamped, self._hub_cb,
                         queue_size=1)
        rospy.Subscriber("/blade_direction", PoseArray, self._direction_cb,
                         queue_size=1)
        rospy.Subscriber("/wtb/blade_inspection/oriented_rotor_normal",
                         Vector3Stamped, self._normal_cb, queue_size=1)
        self.tower_reference_topic = rospy.get_param(
            "~rest_angle/tower_reference_topic",
            "/wtb/tower_profile/axis_reference")
        self.tower_reference_ready_topic = rospy.get_param(
            "~rest_angle/tower_reference_ready_topic",
            "/wtb/tower_profile/ready")
        self.tower_reference_identity_topic = rospy.get_param(
            "~rest_angle/tower_reference_identity_topic",
            "/wtb/tower_profile/axis_reference_identity")
        self.require_tower_reference_ready = bool(rospy.get_param(
            "~rest_angle/require_tower_reference_ready", True))
        rospy.Subscriber(self.tower_reference_topic, PointStamped,
                         self._tower_reference_cb, queue_size=1)
        rospy.Subscriber(self.tower_reference_identity_topic, Header,
                         self._tower_reference_identity_cb, queue_size=1)
        if self.tower_reference_ready_topic:
            rospy.Subscriber(self.tower_reference_ready_topic, Bool,
                             self._tower_reference_ready_cb, queue_size=1)
        rospy.Subscriber("/wtb/blade_inspection/geometry_converged", Bool,
                         self._geometry_converged_cb, queue_size=1)
        rospy.Subscriber(
            "/wtb/blade_inspection/geometry_converged_identity", Header,
            self._converged_identity_cb, queue_size=1)
        self.blade_id_pub = rospy.Publisher("/blade_id", String,
                                            queue_size=1, latch=True)
        self.rest_angle_pub = rospy.Publisher(
            "/rest_angle", Float32MultiArray, queue_size=1, latch=True)
        self.rotor_rest_angle_pub = rospy.Publisher(
            "/wtb/blade_inspection/rotor_rest_angle", Float32,
            queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher(
            "/blade_rest_angle_markers", MarkerArray,
            queue_size=1, latch=True)
        self.timer = rospy.Timer(rospy.Duration(1.0 / PROCESS_RATE_HZ),
                                 self._timer_cb)
        rospy.loginfo(
            "paper blade rest-angle estimator ready; waiting for geometry_converged")
    @staticmethod
    def _header_identity(header):
        return (int(header.stamp.to_nsec()),
                str(header.frame_id or "").lstrip("/"))
    def _hub_cb(self, msg):
        hub = np.array((msg.point.x, msg.point.y, msg.point.z), dtype=np.float64)
        if not np.all(np.isfinite(hub)):
            with self._geometry_lock:
                self.hub = None
                self.hub_identity = None
            rospy.logwarn_throttle(2.0, "停机角FAIL: hub_center非有限值")
            return
        with self._geometry_lock:
            self.hub = hub
            self.hub_identity = self._header_identity(msg.header)
    def _normal_cb(self, msg):
        normal = unit(np.array((msg.vector.x, msg.vector.y, msg.vector.z),
                               dtype=np.float64))
        if normal is None or not np.all(np.isfinite(normal)):
            with self._geometry_lock:
                self.normal = None
                self.normal_identity = None
            rospy.logwarn_throttle(2.0, "停机角FAIL: 转子法向无效")
            return
        with self._geometry_lock:
            self.normal = normal
            self.normal_identity = self._header_identity(msg.header)
    def _direction_cb(self, msg):
        if len(msg.poses) != 3:
            with self._geometry_lock:
                self.directions = None
                self.direction_identity = None
            rospy.logwarn_throttle(
                2.0, "停机角FAIL: blade_direction数量=%d，不等于3",
                len(msg.poses))
            return
        directions = []
        for pose in msg.poses:
            direction = unit(np.array((pose.position.x, pose.position.y,
                                       pose.position.z), dtype=np.float64))
            if direction is None:
                with self._geometry_lock:
                    self.directions = None
                    self.direction_identity = None
                rospy.logwarn_throttle(2.0, "停机角FAIL: 存在零长度叶片方向")
                return
            directions.append(direction)
        with self._geometry_lock:
            self.directions = directions
            self.direction_identity = self._header_identity(msg.header)
    def _tower_reference_cb(self, msg):
        reference = np.array(
            (msg.point.x, msg.point.y, msg.point.z), dtype=np.float64)
        if not np.all(np.isfinite(reference)):
            with self._geometry_lock:
                self.tower_reference = None
                self.tower_reference_frame = ""
                self.tower_reference_point_identity = None
            rospy.logwarn_throttle(2.0, "停机角FAIL: 塔筒参考点非有限值")
            return
        with self._geometry_lock:
            self.tower_reference = reference
            self.tower_reference_frame = str(
                msg.header.frame_id or "").lstrip("/")
            self.tower_reference_point_identity = self._header_identity(
                msg.header)
    def _tower_reference_identity_cb(self, msg):
        identity = (int(msg.seq), int(msg.stamp.to_nsec()),
                    str(msg.frame_id or "").lstrip("/"))
        if identity[0] <= 0 or identity[1] <= 0 or not identity[2]:
            identity = None
        with self._geometry_lock:
            self.tower_reference_identity = identity
    def _tower_reference_ready_cb(self, msg):
        with self._geometry_lock:
            self.tower_reference_ready = bool(msg.data)
            if not self.tower_reference_ready:
                self.tower_reference = None
                self.tower_reference_frame = ""
                self.tower_reference_point_identity = None
                self.tower_reference_identity = None
                self._published_signature = None
    def _calculate(self):
        if self.hub is None or self.normal is None or self.directions is None:
            return None, "等待hub_center、blade_direction和oriented_rotor_normal"
        if self.converged_identity is None:
            return None, "等待有效的Fermat收敛几何标识"
        identities = (
            self.hub_identity, self.direction_identity, self.normal_identity)
        if any(identity is None for identity in identities):
            return None, "等待带迭代标识的完整Fermat几何"
        expected_stamp = self.converged_identity[1]
        expected_frame = self.converged_identity[2]
        expected_bundle = (expected_stamp, expected_frame)
        if any(identity != expected_bundle for identity in identities):
            return None, "Fermat几何与收敛标识不一致: expected=%s got=%s" % (
                expected_bundle, identities)
        if expected_stamp <= 0 or not expected_frame:
            return None, "Fermat收敛标识时间戳/坐标系无效"
        self.frame_id = expected_frame
        axis_source = None
        axis_vector = None
        hub_frame = str(self.frame_id or "").lstrip("/")
        tower_error = None
        if self.require_tower_reference_ready and not self.tower_reference_ready:
            tower_error = "塔筒轴参考尚未就绪"
        elif self.tower_reference is None:
            tower_error = "塔筒参考点不可用"
        elif (self.tower_reference_point_identity is None or
              self.tower_reference_identity is None):
            tower_error = "等待塔筒参考点与身份同步"
        elif self.tower_reference_identity[1:] != self.tower_reference_point_identity:
            tower_error = "等待同一代塔筒参考点与身份: point=%s identity=%s" % (
                self.tower_reference_point_identity,
                self.tower_reference_identity)
        elif not self.tower_reference_frame or self.tower_reference_frame != hub_frame:
            tower_error = "塔筒参考坐标系不匹配: hub=%s tower=%s" % (
                hub_frame or "<empty>", self.tower_reference_frame or "<empty>")
        else:
            tower_vector = self.tower_reference - self.hub
            tower_planar = unit(
                tower_vector - np.dot(tower_vector, self.normal) * self.normal)
            if tower_planar is not None:
                axis_vector = tower_planar
                axis_source = "tower_projection"
            else:
                tower_error = "塔筒方向在转子平面内的投影退化"
        if axis_vector is None:
            if not self.allow_gravity_fallback:
                return None, tower_error
            axis_vector = np.array((0.0, 0.0, -1.0), dtype=np.float64)
            axis_source = "gravity_fallback_degraded"
        axis0 = unit(axis_vector - np.dot(axis_vector, self.normal) * self.normal)
        if axis0 is None:
            return None, "塔筒/重力方向与转子法向平行，无法建立0度轴"
        axis90 = unit(np.cross(self.normal, axis0))
        if axis90 is None:
            return None, "无法建立90度轴"
        candidates = []
        for direction in self.directions:
            planar = unit(direction - np.dot(direction, self.normal) *
                          self.normal)
            if planar is None:
                return None, "叶片方向垂直于转子平面"
            angle = math.degrees(math.atan2(np.dot(planar, axis90),
                                            np.dot(planar, axis0))) % 360.0
            candidates.append((angle, planar))
        candidates.sort(key=lambda item: item[0])
        angles = [item[0] for item in candidates]
        directions = [item[1] for item in candidates]
        gaps = [(angles[(i + 1) % 3] - angles[i]) % 360.0
                for i in range(3)]
        if any(abs(gap - BLADE_SPACING_TARGET_DEG) >
               BLADE_SPACING_TOLERANCE_DEG for gap in gaps):
            return None, "三叶片角度不满足120°±15°: %s" % (
                ", ".join("%.1f" % gap for gap in gaps))
        return (angles, directions, axis0, axis_source), None
    def _geometry_converged_cb(self, msg):
        value = bool(msg.data)
        with self._geometry_lock:
            if value == self.geometry_converged:
                return
            self.geometry_converged = value
            self._published_signature = None
            if not value:
                self.converged_iteration = 0
                self.converged_identity = None
                self.rest_angle_pub.publish(Float32MultiArray(data=[]))
                self.rotor_rest_angle_pub.publish(Float32(data=float("nan")))
                self.blade_id_pub.publish(
                    String(data="WAITING_FOR_FERMAT_CONVERGENCE"))
            else:
                rospy.loginfo(
                    "geometry_converged received; calculating rotor rest angle")
    def _converged_identity_cb(self, msg):
        identity = (int(msg.seq), int(msg.stamp.to_nsec()),
                    str(msg.frame_id or "").lstrip("/"))
        with self._geometry_lock:
            if identity[0] <= 0 or identity[1] <= 0 or not identity[2]:
                identity = None
            if identity != self.converged_identity:
                self.converged_identity = identity
                self.converged_iteration = 0 if identity is None else identity[0]
                self._published_signature = None
    def _timer_cb(self, _event):
        with self._geometry_lock:
            if not self.geometry_converged:
                rospy.loginfo_throttle(
                    3.0, "rest angle waiting for independent Fermat outer iterations")
                return
            calculated, error = self._calculate()
            if calculated is None:
                if error.startswith(("等待", "Fermat几何", "Fermat收敛标识")):
                    rospy.logwarn_throttle(2.0, "停机角等待同步: %s", error)
                    return
                rospy.logwarn_throttle(2.0, "停机角FAIL: %s", error)
                self._publish_failure(error)
                return
            angles, directions, axis0, axis_source = calculated
            signature_values = list(np.round(self.hub, 5))
            signature_values.append(float(self.converged_iteration))
            signature_values.append(float(
                0 if self.tower_reference_identity is None else
                self.tower_reference_identity[0]))
            signature_values.extend(np.round(axis0, 5))
            for direction in directions:
                signature_values.extend(np.round(direction, 5))
            signature = tuple(float(value) for value in signature_values)
            if signature == self._published_signature:
                return
            self._published_signature = signature
            self._publish(angles, directions, axis0, axis_source)
            rospy.loginfo(
                "ROTOR_REST_ANGLE_FINAL: a_H=%.3fdeg blades=[%.3f, %.3f, %.3f]",
                min(angles), angles[0], angles[1], angles[2])
    def _base_marker(self, marker_id, marker_type, stamp):
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = stamp
        marker.ns = "blade_rest_angle"
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker
    @staticmethod
    def _point(vector):
        from geometry_msgs.msg import Point
        return Point(float(vector[0]), float(vector[1]), float(vector[2]))
    def _publish(self, angles, directions, axis0, axis_source):
        status = ("REST_ANGLE_CONVERGED_DEGRADED" if
                  axis_source == "gravity_fallback_degraded" else
                  "REST_ANGLE_CONVERGED")
        self.rest_angle_pub.publish(Float32MultiArray(data=angles))
        self.rotor_rest_angle_pub.publish(Float32(data=float(min(angles))))
        self.blade_id_pub.publish(String(data=(
            "%s | Blade1=%.2f deg, Blade2=%.2f deg, Blade3=%.2f deg" %
            (status, angles[0], angles[1], angles[2]))))
        now = rospy.Time.now()
        markers = MarkerArray()
        delete = Marker()
        delete.action = Marker.DELETEALL
        markers.markers.append(delete)
        hub_marker = self._base_marker(0, Marker.SPHERE, now)
        hub_marker.pose.position = self._point(self.hub)
        hub_marker.scale.x = hub_marker.scale.y = hub_marker.scale.z = 0.7
        hub_marker.color.r = 1.0; hub_marker.color.a = 1.0
        markers.markers.append(hub_marker)
        zero = self._base_marker(1, Marker.ARROW, now)
        zero.points = [self._point(self.hub),
                       self._point(self.hub + ZERO_AXIS_LENGTH_M * axis0)]
        zero.scale.x = 0.14; zero.scale.y = 0.35; zero.scale.z = 0.45
        zero.color.g = 1.0; zero.color.a = 1.0
        markers.markers.append(zero)
        zero_text = self._base_marker(2, Marker.TEXT_VIEW_FACING, now)
        zero_text.pose.position = self._point(
            self.hub + (ZERO_AXIS_LENGTH_M + 0.6) * axis0)
        zero_text.scale.z = 0.55
        zero_text.color.g = 1.0; zero_text.color.a = 1.0
        zero_text.text = "0 deg (%s)" % axis_source
        markers.markers.append(zero_text)
        for index, (angle, direction) in enumerate(zip(angles, directions)):
            arrow = self._base_marker(10 + index, Marker.ARROW, now)
            endpoint = self.hub + ARROW_LENGTH_M * direction
            arrow.points = [self._point(self.hub), self._point(endpoint)]
            arrow.scale.x = 0.16; arrow.scale.y = 0.38; arrow.scale.z = 0.48
            arrow.color.b = 1.0; arrow.color.a = 1.0
            markers.markers.append(arrow)
            label = self._base_marker(20 + index,
                                      Marker.TEXT_VIEW_FACING, now)
            label.pose.position = self._point(endpoint + np.array((0, 0, 0.6)))
            label.scale.z = 0.55
            label.color.r = 0.3; label.color.g = 0.8
            label.color.b = 1.0; label.color.a = 1.0
            label.text = "Blade %d\n%.1f deg" % (index + 1, angle)
            markers.markers.append(label)
        status_marker = self._base_marker(30, Marker.TEXT_VIEW_FACING, now)
        status_marker.pose.position = self._point(
            self.hub + np.array((0.0, 0.0, 4.0)))
        status_marker.scale.z = 0.55
        status_marker.color.g = 1.0
        status_marker.color.a = 1.0
        status_marker.text = (
            "Rotor Rest Angle: %s\nzero=%s\n"
            "Blade1=%.1f deg\nBlade2=%.1f deg\nBlade3=%.1f deg" %
            (status, axis_source, angles[0], angles[1], angles[2]))
        markers.markers.append(status_marker)
        self.marker_pub.publish(markers)
    def _publish_failure(self, reason):
        self.blade_id_pub.publish(String(data="FAIL: " + reason))
        self.rest_angle_pub.publish(Float32MultiArray(data=[]))
        self.rotor_rest_angle_pub.publish(Float32(data=float("nan")))
        now = rospy.Time.now()
        marker = self._base_marker(30, Marker.TEXT_VIEW_FACING, now)
        if self.hub is not None:
            marker.pose.position = self._point(
                self.hub + np.array((0.0, 0.0, 4.0)))
        marker.scale.z = 0.55
        marker.color.r = 1.0; marker.color.a = 1.0
        marker.text = "Rotor Rest Angle: FAIL\n" + reason
        markers = MarkerArray()
        delete = Marker(); delete.action = Marker.DELETEALL
        markers.markers.extend((delete, marker))
        self.marker_pub.publish(markers)


def main():
    rospy.init_node("blade_rest_angle_estimator")
    BladeRestAngleEstimator()
    rospy.spin()


if __name__ == "__main__":
    main()

