#!/usr/bin/env python3
"""Build an RGB-aligned depth image from world-frame PointCloud2 frames.

The input cloud is already transformed into the world frame upstream. This
standalone ROS 1 script only accumulates those world points and reprojects
them into the current RGB camera. No lidar-to-body or body-to-world transform
is repeated here, and no image-space depth interpolation is performed.
"""

import math
from collections import deque

import message_filters
import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import CameraInfo, Image, PointCloud2


def rotation_matrix_from_rpy(roll, pitch, yaw):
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


def rotation_matrix_from_quaternion(quaternion):
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


class LivoxRgbDepthAccumulator:
    def __init__(self):
        self.cloud_topic = rospy.get_param("~cloud_topic", "/wtb/current_cloud_world")
        self.world_frame = rospy.get_param("~world_frame", "map")
        self.image_topic = rospy.get_param("~image_topic", "/iris_0/camera/image_raw")
        self.camera_info_topic = rospy.get_param(
            "~camera_info_topic", "/iris_0/camera/camera_info"
        )
        # current_cloud_world is transformed with /wtb/odom by the mapping
        # node.  Reprojection must use that same local-map pose; the raw
        # vision pose can have a different world origin/orientation.
        self.odom_topic = rospy.get_param(
            "~odom_topic", "/wtb/odom"
        )
        self.depth_topic = rospy.get_param(
            "~depth_topic", "/iris_0/camera/depth/accumulated"
        )
        self.output_frame = rospy.get_param("~output_frame", "camera_link")

        self.min_depth = float(rospy.get_param("~min_depth", 0.05))
        self.max_depth = float(rospy.get_param("~max_depth", 100.0))
        self.max_frames = max(1, int(rospy.get_param("~max_frames", 30)))
        self.max_age = max(0.0, float(rospy.get_param("~max_age", 3.0)))
        self.voxel_size = max(0.0, float(rospy.get_param("~voxel_size", 0.03)))
        self.point_radius = max(0, int(rospy.get_param("~point_radius", 1)))

        # Only the camera mount is needed: input points are already in world.
        self.camera_xyz = np.asarray(
            rospy.get_param("~camera_xyz", [0.11, 0.0, 0.0]), dtype=np.float64
        )
        self.camera_rpy = np.asarray(
            rospy.get_param("~camera_rpy", [0.0, 0.0, 0.0]), dtype=np.float64
        )
        self.r_body_camera = rotation_matrix_from_rpy(*self.camera_rpy)

        self.camera_info = None
        self.frames = deque()
        rospy.Subscriber(
            self.camera_info_topic, CameraInfo, self._camera_info_callback, queue_size=1
        )

        cloud_sub = message_filters.Subscriber(self.cloud_topic, PointCloud2)
        image_sub = message_filters.Subscriber(self.image_topic, Image)
        odom_sub = message_filters.Subscriber(self.odom_topic, Odometry)
        sync_queue_size = max(3, int(rospy.get_param("~sync_queue_size", 30)))
        sync_slop = max(0.0, float(rospy.get_param("~sync_slop", 0.10)))
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [cloud_sub, image_sub, odom_sub],
            sync_queue_size,
            sync_slop,
            allow_headerless=False,
        )
        self.sync.registerCallback(self._callback)

        self.depth_pub = rospy.Publisher(self.depth_topic, Image, queue_size=1)
        rospy.loginfo(
            "Accumulated world-cloud depth: cloud=%s frame=%s image=%s pose=%s output=%s",
            self.cloud_topic,
            self.world_frame,
            self.image_topic,
            self.odom_topic,
            self.depth_topic,
        )

    def _camera_info_callback(self, message):
        if message.width > 0 and message.height > 0 and message.K[0] > 0 and message.K[4] > 0:
            self.camera_info = message

    @staticmethod
    def _cloud_to_numpy(message):
        field_names = {field.name for field in message.fields}
        if not {"x", "y", "z"}.issubset(field_names) or message.width * message.height == 0:
            return np.empty((0, 3), dtype=np.float64)
        values = point_cloud2.read_points(
            message, field_names=("x", "y", "z"), skip_nans=True
        )
        points = np.fromiter(
            (coordinate for point in values for coordinate in point),
            dtype=np.float64,
        ).reshape((-1, 3))
        return points[np.isfinite(points).all(axis=1)]

    def _voxel_downsample(self, points):
        if self.voxel_size <= 0.0 or len(points) == 0:
            return points
        voxel = np.floor(points / self.voxel_size).astype(np.int64)
        _, first_index = np.unique(voxel, axis=0, return_index=True)
        return points[np.sort(first_index)]

    def _prune_frames(self, stamp):
        if self.max_age > 0.0:
            while self.frames and (stamp - self.frames[0][0]).to_sec() > self.max_age:
                self.frames.popleft()
        while len(self.frames) > self.max_frames:
            self.frames.popleft()

    def _accumulate_world_points(self, cloud_message):
        if (
            self.world_frame
            and cloud_message.header.frame_id
            and cloud_message.header.frame_id != self.world_frame
        ):
            rospy.logwarn_throttle(
                5.0,
                "Ignoring cloud in frame '%s'; expected world frame '%s'",
                cloud_message.header.frame_id,
                self.world_frame,
            )
            return
        points_world = self._cloud_to_numpy(cloud_message)
        if len(points_world) == 0:
            rospy.logwarn_throttle(5.0, "World PointCloud2 has no finite x/y/z points")
            return
        self.frames.append((cloud_message.header.stamp, self._voxel_downsample(points_world)))
        self._prune_frames(cloud_message.header.stamp)

    def _world_to_optical(self, points_world, odom_message):
        pose = odom_message.pose.pose
        r_world_body = rotation_matrix_from_quaternion(pose.orientation)
        t_world_body = np.array(
            [
                pose.position.x,
                pose.position.y,
                pose.position.z,
            ],
            dtype=np.float64,
        )
        points_body = (points_world - t_world_body) @ r_world_body
        points_camera = (points_body - self.camera_xyz) @ self.r_body_camera
        return np.column_stack(
            (-points_camera[:, 1], -points_camera[:, 2], points_camera[:, 0])
        )

    def _project(self, points_optical, camera_info, width, height):
        depth = np.full((height, width), np.inf, dtype=np.float32)
        if len(points_optical) == 0:
            depth[:] = np.nan
            return depth

        z = points_optical[:, 2]
        valid = np.isfinite(z) & (z >= self.min_depth) & (z <= self.max_depth)
        points_optical, z = points_optical[valid], z[valid]
        if len(z) == 0:
            depth[:] = np.nan
            return depth

        u = np.rint(camera_info.K[0] * points_optical[:, 0] / z + camera_info.K[2]).astype(np.int32)
        v = np.rint(camera_info.K[4] * points_optical[:, 1] / z + camera_info.K[5]).astype(np.int32)
        for dv in range(-self.point_radius, self.point_radius + 1):
            for du in range(-self.point_radius, self.point_radius + 1):
                uu, vv = u + du, v + dv
                inside = (uu >= 0) & (uu < width) & (vv >= 0) & (vv < height)
                index = vv[inside] * width + uu[inside]
                np.minimum.at(depth.ravel(), index, z[inside].astype(np.float32))
        depth[np.isinf(depth)] = np.nan
        return depth

    def _publish_depth(self, depth, stamp):
        message = Image()
        message.header.stamp = stamp
        message.header.frame_id = self.output_frame
        message.height, message.width = depth.shape
        message.encoding = "32FC1"
        message.is_bigendian = False
        message.step = message.width * np.dtype(np.float32).itemsize
        message.data = depth.astype("<f4", copy=False).tobytes()
        self.depth_pub.publish(message)

    def _callback(self, cloud_message, image_message, odom_message):
        camera_info = self.camera_info
        if camera_info is None:
            rospy.logwarn_throttle(5.0, "Waiting for %s", self.camera_info_topic)
            return

        self._accumulate_world_points(cloud_message)
        if not self.frames:
            return

        points_world = np.concatenate([frame[1] for frame in self.frames], axis=0)
        points_optical = self._world_to_optical(points_world, odom_message)
        width = image_message.width or camera_info.width
        height = image_message.height or camera_info.height
        depth = self._project(points_optical, camera_info, width, height)
        self._publish_depth(depth, image_message.header.stamp)

        rospy.loginfo_throttle(
            5.0,
            "Accumulated %d frames / %d world points; depth has %d valid pixels",
            len(self.frames),
            len(points_world),
            int(np.count_nonzero(np.isfinite(depth))),
        )


if __name__ == "__main__":
    rospy.init_node("livox_rgb_depth_accumulator")
    LivoxRgbDepthAccumulator()
    rospy.spin()
