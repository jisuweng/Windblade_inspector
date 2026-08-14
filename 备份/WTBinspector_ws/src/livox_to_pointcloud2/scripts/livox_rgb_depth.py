#!/usr/bin/env python3
"""Project simulated Livox Mid360 returns into the RGB camera image plane."""

import math

import message_filters
import numpy as np
import rospy
from livox_laser_simulation.msg import CustomMsg
from sensor_msgs.msg import CameraInfo, Image


def rotation_matrix(roll, pitch, yaw):
    """Return R_parent_child for fixed-axis roll, pitch, yaw."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


class LivoxRgbDepthNode:
    def __init__(self):
        self.cloud_topic = rospy.get_param("~cloud_topic", "/livox/lidar")
        self.image_topic = rospy.get_param("~image_topic", "/iris_0/camera/image_raw")
        self.camera_info_topic = rospy.get_param(
            "~camera_info_topic", "/iris_0/camera/camera_info"
        )
        self.depth_topic = rospy.get_param(
            "~depth_topic", "/iris_0/camera/depth/image_raw"
        )
        self.output_frame = rospy.get_param("~output_frame", "camera_link")
        self.min_depth = float(rospy.get_param("~min_depth", 0.05))
        self.max_depth = float(rospy.get_param("~max_depth", 100.0))
        self.point_radius = max(0, int(rospy.get_param("~point_radius", 1)))

        # SDF poses relative to iris::base_link. Values follow
        # gazebo/models/iris_mid360_rgb/iris_mid360_rgb.sdf.
        self.lidar_xyz = np.asarray(
            rospy.get_param("~lidar_xyz", [0.07, 0.0, 0.072]), dtype=np.float64
        )
        self.lidar_rpy = np.asarray(
            rospy.get_param("~lidar_rpy", [0.0, 0.3925, 0.0]), dtype=np.float64
        )
        self.camera_xyz = np.asarray(
            rospy.get_param("~camera_xyz", [0.11, 0.0, 0.0]), dtype=np.float64
        )
        self.camera_rpy = np.asarray(
            rospy.get_param("~camera_rpy", [0.0, 0.0, 0.0]), dtype=np.float64
        )
        self.r_body_lidar = rotation_matrix(*self.lidar_rpy)
        self.r_body_camera = rotation_matrix(*self.camera_rpy)

        self.camera_info = None
        self.info_sub = rospy.Subscriber(
            self.camera_info_topic, CameraInfo, self._camera_info_callback, queue_size=1
        )
        cloud_sub = message_filters.Subscriber(self.cloud_topic, CustomMsg)
        image_sub = message_filters.Subscriber(self.image_topic, Image)
        queue_size = max(2, int(rospy.get_param("~sync_queue_size", 10)))
        sync_slop = float(rospy.get_param("~sync_slop", 0.08))
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [cloud_sub, image_sub], queue_size, sync_slop, allow_headerless=False
        )
        self.sync.registerCallback(self._synchronized_callback)

        self.depth_pub = rospy.Publisher(self.depth_topic, Image, queue_size=1)
        rospy.loginfo(
            "Livox RGB depth: %s + %s -> %s (frame=%s)",
            self.cloud_topic,
            self.image_topic,
            self.depth_topic,
            self.output_frame,
        )

    def _camera_info_callback(self, msg):
        if msg.width > 0 and msg.height > 0 and msg.K[0] > 0.0 and msg.K[4] > 0.0:
            self.camera_info = msg

    def _points_in_optical_frame(self, cloud_msg):
        if not cloud_msg.points:
            return np.empty((0, 3), dtype=np.float64)

        points_lidar = np.fromiter(
            (coordinate for point in cloud_msg.points for coordinate in (point.x, point.y, point.z)),
            dtype=np.float64,
            count=3 * len(cloud_msg.points),
        ).reshape((-1, 3))
        finite = np.isfinite(points_lidar).all(axis=1)
        points_lidar = points_lidar[finite]

        # Livox -> body -> Gazebo camera coordinates (+X forward, +Y left, +Z up).
        points_body = points_lidar @ self.r_body_lidar.T + self.lidar_xyz
        points_camera = (points_body - self.camera_xyz) @ self.r_body_camera

        # Gazebo camera coordinates -> ROS optical coordinates
        # (+Z forward, +X right, +Y down).
        return np.column_stack(
            (-points_camera[:, 1], -points_camera[:, 2], points_camera[:, 0])
        )

    def _project_depth(self, cloud_msg, camera_info, width, height):
        points = self._points_in_optical_frame(cloud_msg)
        depth = np.full((height, width), np.inf, dtype=np.float32)
        if points.size == 0:
            depth[:] = np.nan
            return depth

        z = points[:, 2]
        valid = np.isfinite(z) & (z >= self.min_depth) & (z <= self.max_depth)
        points, z = points[valid], z[valid]
        if z.size == 0:
            depth[:] = np.nan
            return depth

        fx, fy = camera_info.K[0], camera_info.K[4]
        cx, cy = camera_info.K[2], camera_info.K[5]
        u = np.rint(fx * points[:, 0] / z + cx).astype(np.int32)
        v = np.rint(fy * points[:, 1] / z + cy).astype(np.int32)

        # A small splat radius makes the sparse Livox projection easier to view.
        for dv in range(-self.point_radius, self.point_radius + 1):
            for du in range(-self.point_radius, self.point_radius + 1):
                uu, vv = u + du, v + dv
                inside = (uu >= 0) & (uu < width) & (vv >= 0) & (vv < height)
                flat_index = vv[inside] * width + uu[inside]
                np.minimum.at(depth.ravel(), flat_index, z[inside].astype(np.float32))

        depth[np.isinf(depth)] = np.nan
        return depth

    def _make_image_message(self, depth, stamp):
        output = Image()
        output.header.stamp = stamp
        output.header.frame_id = self.output_frame
        output.height, output.width = depth.shape
        output.encoding = "32FC1"
        output.is_bigendian = False
        output.step = output.width * np.dtype(np.float32).itemsize
        output.data = depth.astype("<f4", copy=False).tobytes()
        return output

    def _synchronized_callback(self, cloud_msg, image_msg):
        info = self.camera_info
        if info is None:
            rospy.logwarn_throttle(5.0, "Waiting for valid camera_info on %s", self.camera_info_topic)
            return

        width = image_msg.width or info.width
        height = image_msg.height or info.height
        if width <= 0 or height <= 0:
            rospy.logwarn_throttle(5.0, "RGB image has invalid dimensions")
            return

        depth = self._project_depth(cloud_msg, info, width, height)
        self.depth_pub.publish(self._make_image_message(depth, image_msg.header.stamp))

        valid_count = int(np.count_nonzero(np.isfinite(depth)))
        rospy.loginfo_throttle(
            5.0,
            "Published aligned depth: %dx%d, %d valid pixels",
            width,
            height,
            valid_count,
        )


if __name__ == "__main__":
    rospy.init_node("livox_rgb_depth")
    LivoxRgbDepthNode()
    rospy.spin()
