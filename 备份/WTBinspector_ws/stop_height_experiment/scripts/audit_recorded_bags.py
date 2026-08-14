#!/usr/bin/env python3
"""Audit recorded stop-angle bags before any detector is allowed to run."""

import argparse
import json
import math
import re
from pathlib import Path

import numpy as np
import rosbag


HUB_MODEL = np.asarray((0.00010227, -1.9994, 82.41), dtype=np.float64)
REQUIRED_TOPICS = {
    "/clock": "rosgraph_msgs/Clock",
    "/tf": "tf2_msgs/TFMessage",
    "/tf_static": "tf2_msgs/TFMessage",
    "/joint_states": "sensor_msgs/JointState",
    "/gazebo/model_states": "gazebo_msgs/ModelStates",
    "/wtb/odom": "nav_msgs/Odometry",
    "/iris_0/mavros/vision_odom/odom": "nav_msgs/Odometry",
    "/livox/lidar": "livox_laser_simulation/CustomMsg",
    "/livox/lidar_filtered": "livox_laser_simulation/CustomMsg",
    "/wtb/current_cloud_world": "sensor_msgs/PointCloud2",
    "/wtb/cloud_without_tower": "sensor_msgs/PointCloud2",
    "/wtb/removed_tower_cloud": "sensor_msgs/PointCloud2",
    "/wtb/occupied_cloud": "sensor_msgs/PointCloud2",
    "/iris_0/camera/image_raw": "sensor_msgs/Image",
    "/iris_0/camera/camera_info": "sensor_msgs/CameraInfo",
    "/iris_0/camera/depth/accumulated": "sensor_msgs/Image",
    "/wtb/tower_profile/status": "std_msgs/String",
    "/wtb/tower_profile/ready": "std_msgs/Bool",
    "/wtb/tower_profile/reference": "geometry_msgs/PointStamped",
    "/wtb/tower_profile/axis_reference": "geometry_msgs/PointStamped",
    "/wtb/tower_profile/axis_reference_identity": "std_msgs/Header",
    "/wtb/map_debug_info": "std_msgs/String",
    "/xtdrone/iris_0/cmd_vel_enu": "geometry_msgs/Twist",
}

READ_TOPICS = {
    "/tf_static", "/joint_states", "/gazebo/model_states", "/wtb/odom",
    "/iris_0/camera/camera_info", "/iris_0/camera/image_raw",
    "/iris_0/camera/depth/accumulated", "/wtb/current_cloud_world",
    "/wtb/cloud_without_tower", "/wtb/occupied_cloud",
    "/wtb/tower_profile/status", "/xtdrone/iris_0/cmd_vel_enu",
}


def quaternion_matrix(values):
    x, y, z, w = map(float, values)
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if norm <= 1.0e-12:
        return np.eye(3)
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return np.asarray((
        (1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
        (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
        (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)),
    ), dtype=np.float64)


def pose_transform(pose):
    translation = np.asarray((pose.position.x, pose.position.y, pose.position.z))
    q = pose.orientation
    return quaternion_matrix((q.x, q.y, q.z, q.w)), translation


def header_stamp(message, fallback):
    header = getattr(message, "header", None)
    if header is not None and not header.stamp.is_zero():
        return float(header.stamp.to_sec())
    return float(fallback.to_sec())


def expected_angle(path):
    match = re.search(r"stopangle[_-]?(\d+(?:\.\d+)?)", path.stem, re.IGNORECASE)
    return float(match.group(1)) if match else float("nan")


def periodic_angle_error(first, second, period=120.0):
    return abs((float(first) - float(second) + period/2.0) % period - period/2.0)


def nearest_differences(first, second):
    if not first or not second:
        return np.empty(0)
    a, b = np.asarray(first), np.asarray(second)
    ids = np.searchsorted(b, a)
    right = np.clip(ids, 0, len(b)-1)
    left = np.clip(ids-1, 0, len(b)-1)
    return np.minimum(np.abs(a-b[left]), np.abs(a-b[right]))


def depth_valid_ratio(message):
    if message.encoding != "32FC1" or message.width <= 0 or message.height <= 0:
        return float("nan")
    dtype = np.dtype(">f4" if message.is_bigendian else "<f4")
    row_values = int(message.step // dtype.itemsize)
    values = np.frombuffer(message.data, dtype=dtype)
    if values.size < row_values * message.height:
        return float("nan")
    values = values[:row_values*message.height].reshape(message.height, row_values)
    values = values[:, :message.width]
    return float(np.count_nonzero(np.isfinite(values) & (values > 0.0)) / values.size)


def interpolate(stamps, values, query):
    if len(stamps) == 0:
        return float("nan")
    return float(np.interp(query, stamps, values))


def audit_bag(path):
    errors, warnings = [], []
    with rosbag.Bag(str(path), "r") as bag:
        info = bag.get_type_and_topic_info()
        topics = {name: item.msg_type for name, item in info.topics.items()}
        counts = {name: int(item.message_count) for name, item in info.topics.items()}
        start_s, end_s = float(bag.get_start_time()), float(bag.get_end_time())
        duration = end_s - start_s

        for topic, expected_type in REQUIRED_TOPICS.items():
            actual = topics.get(topic)
            if actual is None:
                errors.append("missing topic %s" % topic)
            elif actual != expected_type:
                errors.append("topic %s has %s, expected %s" % (topic, actual, expected_type))
        if "/fans_controller/command" not in topics:
            warnings.append("/fans_controller/command absent (acceptable because /joint_states is present)")

        odom_t, odom_p, odom_q = [], [], []
        joint_t, joint_p, joint_v = [], [], []
        image_t, depth_t = [], []
        image_meta, depth_meta, camera_meta = None, None, None
        depth_ratios = []
        cloud_meta = {topic: [] for topic in (
            "/wtb/current_cloud_world", "/wtb/cloud_without_tower", "/wtb/occupied_cloud")}
        tower_frozen_t = None
        model_pose = None
        model_pose_samples = []
        world_from_map = None
        command_z = []
        depth_total = max(1, counts.get("/iris_0/camera/depth/accumulated", 1))
        depth_sample_step = max(1, depth_total // 100)
        depth_index = 0
        model_stride = max(1, counts.get("/gazebo/model_states", 1) // 200)
        model_index = 0

        for topic, message, receipt in bag.read_messages(topics=sorted(READ_TOPICS)):
            stamp = header_stamp(message, receipt)
            if topic == "/wtb/odom":
                p, q = message.pose.pose.position, message.pose.pose.orientation
                odom_t.append(stamp)
                odom_p.append((p.x, p.y, p.z))
                odom_q.append((q.x, q.y, q.z, q.w))
                if message.header.frame_id.lstrip("/") != "map":
                    errors.append("/wtb/odom frame is not map")
            elif topic == "/joint_states" and "fans_joint" in message.name:
                index = message.name.index("fans_joint")
                if index < len(message.position):
                    joint_t.append(stamp)
                    joint_p.append(float(message.position[index]))
                    joint_v.append(float(message.velocity[index]) if index < len(message.velocity) else math.nan)
            elif topic == "/iris_0/camera/image_raw":
                image_t.append(stamp)
                if image_meta is None:
                    image_meta = (int(message.width), int(message.height), str(message.encoding),
                                  str(message.header.frame_id))
            elif topic == "/iris_0/camera/depth/accumulated":
                depth_t.append(stamp)
                if depth_meta is None:
                    depth_meta = (int(message.width), int(message.height), str(message.encoding),
                                  str(message.header.frame_id))
                if depth_index % depth_sample_step == 0:
                    depth_ratios.append(depth_valid_ratio(message))
                depth_index += 1
            elif topic == "/iris_0/camera/camera_info" and camera_meta is None:
                camera_meta = (int(message.width), int(message.height), float(message.K[0]),
                               float(message.K[4]), float(message.K[2]), float(message.K[5]),
                               str(message.header.frame_id))
            elif topic in cloud_meta:
                cloud_meta[topic].append((stamp, int(message.width) * int(message.height),
                                          str(message.header.frame_id)))
            elif topic == "/wtb/tower_profile/status":
                if tower_frozen_t is None and str(message.data).startswith("TOWER_FROZEN"):
                    tower_frozen_t = stamp
            elif topic == "/tf_static":
                for transform in message.transforms:
                    if (transform.header.frame_id.lstrip("/") == "world" and
                            transform.child_frame_id.lstrip("/") == "map"):
                        tr, qr = transform.transform.translation, transform.transform.rotation
                        world_from_map = (
                            quaternion_matrix((qr.x, qr.y, qr.z, qr.w)),
                            np.asarray((tr.x, tr.y, tr.z), dtype=np.float64))
            elif topic == "/gazebo/model_states":
                if "wind_generator" in message.name:
                    index = message.name.index("wind_generator")
                    pose = message.pose[index]
                    if model_pose is None:
                        model_pose = pose
                    if model_index % model_stride == 0:
                        model_pose_samples.append((pose.position.x, pose.position.y, pose.position.z))
                    model_index += 1
            elif topic == "/xtdrone/iris_0/cmd_vel_enu":
                command_z.append(float(message.linear.z))

    if not odom_t:
        errors.append("no usable /wtb/odom samples")
    if not joint_t:
        errors.append("no fans_joint samples")
    if world_from_map is None:
        errors.append("world->map transform not found in /tf_static")
    if model_pose is None:
        errors.append("wind_generator pose not found in /gazebo/model_states")

    hub_map = np.full(3, np.nan)
    if model_pose is not None and world_from_map is not None:
        r_world_model, t_world_model = pose_transform(model_pose)
        hub_world = r_world_model.dot(HUB_MODEL) + t_world_model
        r_world_map, t_world_map = world_from_map
        hub_map = r_world_map.T.dot(hub_world - t_world_map)

    odom_t_array = np.asarray(odom_t, dtype=np.float64)
    odom_p_array = np.asarray(odom_p, dtype=np.float64).reshape((-1, 3)) if odom_p else np.empty((0, 3))
    z_min = float(np.min(odom_p_array[:, 2])) if len(odom_p_array) else math.nan
    z_max = float(np.max(odom_p_array[:, 2])) if len(odom_p_array) else math.nan
    z_start = float(odom_p_array[0, 2]) if len(odom_p_array) else math.nan
    z_end = float(odom_p_array[-1, 2]) if len(odom_p_array) else math.nan
    dz = np.diff(odom_p_array[:, 2]) if len(odom_p_array) > 1 else np.empty(0)
    dt = np.diff(odom_t_array) if len(odom_t_array) > 1 else np.empty(0)
    valid_dt = dt > 1.0e-6
    speeds = dz[valid_dt] / dt[valid_dt] if np.any(valid_dt) else np.empty(0)
    median_speed = float(np.median(speeds)) if len(speeds) else math.nan
    ascending_fraction = float(np.mean(dz >= -0.02)) if len(dz) else math.nan

    expected = expected_angle(path)
    actual = math.nan
    angle_position_range = math.nan
    angle_net_drift = math.nan
    angle_derivative_p99 = math.nan
    angle_reported_velocity_p99 = math.nan
    angle_std = math.nan
    if joint_p:
        radians = np.unwrap(np.asarray(joint_p, dtype=np.float64))
        degrees = np.degrees(radians)
        actual_unwrapped = float(np.median(degrees))
        actual = actual_unwrapped % 120.0
        angle_std = float(np.std(degrees))
        angle_position_range = float(np.ptp(degrees))
        angle_net_drift = float(degrees[-1] - degrees[0])
        jt = np.asarray(joint_t, dtype=np.float64)
        jd = np.diff(degrees)
        jdt = np.diff(jt)
        derivative = np.abs(jd[jdt > 1.0e-6] / jdt[jdt > 1.0e-6])
        supplied = np.abs(np.degrees(np.asarray([v for v in joint_v if np.isfinite(v)])))
        angle_derivative_p99 = float(np.percentile(derivative, 99)) if len(derivative) else 0.0
        angle_reported_velocity_p99 = float(np.percentile(supplied, 99)) if len(supplied) else math.nan

    if np.isfinite(expected) and np.isfinite(actual) and periodic_angle_error(actual, expected) > 0.2:
        errors.append("actual blade angle differs from filename by more than 0.2 deg")
    # Physical stationarity is determined from the observed joint position.
    # Gazebo can report a non-zero JointState.velocity while a joint is held by
    # its position controller, so that field alone must not reject a recording.
    if ((np.isfinite(angle_position_range) and angle_position_range > 0.05) or
            (np.isfinite(angle_derivative_p99) and angle_derivative_p99 > 0.1)):
        errors.append("fans_joint position is not stationary")
    if (np.isfinite(angle_reported_velocity_p99) and
            angle_reported_velocity_p99 > 0.1 and
            np.isfinite(angle_position_range) and angle_position_range <= 0.05):
        warnings.append(
            "fans_joint velocity field is inconsistent with its stationary position trace")
    if np.isfinite(z_min) and z_min > 20.0:
        errors.append("recording starts above the required 20 m maximum")
    if np.all(np.isfinite(hub_map)) and np.isfinite(z_max) and z_max < hub_map[2] + 5.0:
        errors.append("UAV did not fly at least 5 m above Hub")
    if np.isfinite(ascending_fraction) and ascending_fraction < 0.98:
        warnings.append("vertical trajectory is not monotonically ascending for at least 98% of samples")

    sync = nearest_differences(depth_t, image_t)
    sync_p95 = float(np.percentile(sync, 95)) if len(sync) else math.nan
    sync_max = float(np.max(sync)) if len(sync) else math.nan
    if not len(sync) or sync_max > 0.08:
        errors.append("RGB/depth synchronization exceeds 80 ms or has no pairs")
    if image_meta is None or depth_meta is None or camera_meta is None:
        errors.append("camera metadata is incomplete")
    else:
        if image_meta[:2] != depth_meta[:2] or image_meta[:2] != camera_meta[:2]:
            errors.append("RGB/depth/CameraInfo dimensions differ")
        if image_meta[2] not in ("bgr8", "rgb8"):
            errors.append("RGB encoding is not bgr8/rgb8")
        if depth_meta[2] != "32FC1":
            errors.append("accumulated depth encoding is not 32FC1")
        if camera_meta[2] <= 0.0 or camera_meta[3] <= 0.0:
            errors.append("CameraInfo focal lengths are invalid")

    finite_ratios = np.asarray([value for value in depth_ratios if np.isfinite(value)])
    depth_ratio_median = float(np.median(finite_ratios)) if len(finite_ratios) else math.nan
    if not np.isfinite(depth_ratio_median) or depth_ratio_median <= 0.0:
        errors.append("sampled pseudo-depth frames have no finite positive pixels")

    cloud_summary = {}
    for topic, samples in cloud_meta.items():
        point_counts = np.asarray([item[1] for item in samples], dtype=np.float64)
        frames = sorted(set(item[2].lstrip("/") for item in samples))
        cloud_summary[topic] = {
            "messages": len(samples),
            "points_median": float(np.median(point_counts)) if len(point_counts) else math.nan,
            "points_max": int(np.max(point_counts)) if len(point_counts) else 0,
            "frames": frames,
        }
        if topic != "/wtb/occupied_cloud" and frames != ["map"]:
            errors.append("%s is not consistently in map frame" % topic)
        if not len(point_counts) or np.max(point_counts) <= 0:
            errors.append("%s has no non-empty point cloud" % topic)

    rotor_cloud_points = []
    if len(odom_t_array) and np.all(np.isfinite(hub_map)):
        for stamp, count, _frame in cloud_meta["/wtb/cloud_without_tower"]:
            z = interpolate(odom_t_array, odom_p_array[:, 2], stamp)
            if hub_map[2] - 10.0 <= z <= hub_map[2] + 5.0:
                rotor_cloud_points.append(count)
    rotor_nonempty_ratio = (float(np.mean(np.asarray(rotor_cloud_points) > 0))
                            if rotor_cloud_points else math.nan)
    if not rotor_cloud_points or max(rotor_cloud_points) <= 0:
        errors.append("tower-free cloud is empty throughout the Hub approach interval")

    frozen_z = (interpolate(odom_t_array, odom_p_array[:, 2], tower_frozen_t)
                if tower_frozen_t is not None and len(odom_t_array) else math.nan)
    model_drift = 0.0
    if model_pose_samples:
        samples = np.asarray(model_pose_samples)
        model_drift = float(np.max(np.linalg.norm(samples - samples[0], axis=1)))
        if model_drift > 0.01:
            errors.append("wind_generator model moved by more than 1 cm")

    rates = {topic: counts.get(topic, 0) / duration for topic in REQUIRED_TOPICS}
    result = {
        "bag": path.name,
        "path": str(path.resolve()),
        "valid": not errors,
        "errors": sorted(set(errors)),
        "warnings": sorted(set(warnings)),
        "duration_s": duration,
        "size_bytes": int(path.stat().st_size),
        "expected_angle_deg": expected,
        "actual_angle_deg_mod120": actual,
        "angle_error_deg": periodic_angle_error(actual, expected) if np.isfinite(actual) and np.isfinite(expected) else math.nan,
        "angle_std_deg": angle_std,
        "angle_position_range_deg": angle_position_range,
        "angle_net_drift_deg": angle_net_drift,
        "angle_derivative_p99_deg_s": angle_derivative_p99,
        "angle_reported_velocity_p99_deg_s": angle_reported_velocity_p99,
        "hub_map_xyz": hub_map.tolist(),
        "odom_z_start_m": z_start,
        "odom_z_end_m": z_end,
        "odom_z_min_m": z_min,
        "odom_z_max_m": z_max,
        "height_above_hub_m": float(z_max-hub_map[2]) if np.all(np.isfinite(hub_map)) else math.nan,
        "median_climb_speed_m_s": median_speed,
        "ascending_sample_fraction": ascending_fraction,
        "command_z_median_m_s": float(np.median(command_z)) if command_z else math.nan,
        "rgb_meta": image_meta,
        "depth_meta": depth_meta,
        "camera_meta": camera_meta,
        "rgb_depth_sync_p95_ms": sync_p95 * 1000.0,
        "rgb_depth_sync_max_ms": sync_max * 1000.0,
        "sampled_depth_valid_ratio_median": depth_ratio_median,
        "tower_frozen_stamp_s": tower_frozen_t,
        "tower_frozen_odom_z_m": frozen_z,
        "tower_free_rotor_interval_nonempty_ratio": rotor_nonempty_ratio,
        "wind_generator_model_drift_m": model_drift,
        "clouds": cloud_summary,
        "topic_rates_hz": rates,
    }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--json", type=Path, default=None)
    args = parser.parse_args()
    results = []
    for bag in args.bags:
        print("Auditing %s ..." % bag, flush=True)
        results.append(audit_bag(bag))
    payload = {"all_valid": all(item["valid"] for item in results), "bags": results}
    if args.json is not None:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(payload, ensure_ascii=False, indent=2))
    raise SystemExit(0 if payload["all_valid"] else 2)


if __name__ == "__main__":
    main()
