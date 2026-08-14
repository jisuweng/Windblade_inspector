"""ROS1 bag loading and truth extraction for the stop-height benchmark.

Detector input and simulator truth are deliberately read in the same pass but
kept conceptually separate.  The public :func:`load_core_dataset` result is
used by the evaluator; detector implementations receive causal update objects
from ``runner.py`` and never receive the ``hub_truth_map`` field.

All sensor messages are timestamped exclusively from ``message.header.stamp``.
``gazebo_msgs/ModelStates`` and headerless status messages are the two explicit
exceptions and use the rosbag receipt time.
"""

from __future__ import annotations

import dataclasses
import hashlib
import json
import math
import re
from pathlib import Path
from typing import Dict, Iterator, List, Optional, Sequence, Tuple

import numpy as np

from .config import DEFAULT_CONFIG, ExperimentConfig
from .models import BagDataset, CameraModel, CloudFrame, OdomSeries


CLOUD_TOPIC = "/wtb/cloud_without_tower"
ODOM_TOPIC = "/wtb/odom"
TOWER_STATUS_TOPIC = "/wtb/tower_profile/status"
CAMERA_INFO_TOPIC = "/iris_0/camera/camera_info"
RGB_TOPIC = "/iris_0/camera/image_raw"
DEPTH_TOPIC = "/iris_0/camera/depth/accumulated"
MODEL_STATES_TOPIC = "/gazebo/model_states"
JOINT_STATES_TOPIC = "/joint_states"
TF_STATIC_TOPIC = "/tf_static"

HUB_MODEL = np.asarray((0.00010227, -1.9994, 82.41), dtype=np.float64)
ANGLE_PERIOD_DEG = 120.0

# These streams are needed by at least one of the eight frozen benchmark
# methods or by the evaluator.  Keeping RGB/depth in the inventory check even
# when ``load_vision=False`` prevents a partial bag from silently entering the
# 400-trial matrix.
REQUIRED_TOPIC_TYPES: Dict[str, str] = {
    CLOUD_TOPIC: "sensor_msgs/PointCloud2",
    ODOM_TOPIC: "nav_msgs/Odometry",
    TOWER_STATUS_TOPIC: "std_msgs/String",
    CAMERA_INFO_TOPIC: "sensor_msgs/CameraInfo",
    RGB_TOPIC: "sensor_msgs/Image",
    DEPTH_TOPIC: "sensor_msgs/Image",
    MODEL_STATES_TOPIC: "gazebo_msgs/ModelStates",
    JOINT_STATES_TOPIC: "sensor_msgs/JointState",
    TF_STATIC_TOPIC: "tf2_msgs/TFMessage",
}


def _normalise_frame(value: object) -> str:
    return str(value or "").lstrip("/")


def _header_stamp(message: object) -> float:
    """Return a strict ROS header timestamp; never substitute rosbag time."""

    header = getattr(message, "header", None)
    if header is None or not hasattr(header, "stamp"):
        raise ValueError("message has no header timestamp")
    stamp = float(header.stamp.to_sec())
    if not np.isfinite(stamp):
        raise ValueError("message header timestamp is non-finite")
    return stamp


def _quaternion_matrix(values: Sequence[float]) -> np.ndarray:
    x, y, z, w = (float(value) for value in values)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not np.isfinite(norm) or norm <= 1.0e-12:
        raise ValueError("invalid zero/non-finite quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.asarray(
        (
            (1.0 - 2.0 * (y * y + z * z),
             2.0 * (x * y - z * w),
             2.0 * (x * z + y * w)),
            (2.0 * (x * y + z * w),
             1.0 - 2.0 * (x * x + z * z),
             2.0 * (y * z - x * w)),
            (2.0 * (x * z - y * w),
             2.0 * (y * z + x * w),
             1.0 - 2.0 * (x * x + y * y)),
        ),
        dtype=np.float64,
    )


def _pose_matrix(pose: object) -> np.ndarray:
    position, orientation = pose.position, pose.orientation
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = _quaternion_matrix(
        (orientation.x, orientation.y, orientation.z, orientation.w))
    matrix[:3, 3] = (position.x, position.y, position.z)
    if not np.all(np.isfinite(matrix)):
        raise ValueError("pose contains non-finite values")
    return matrix


def _transform_matrix(transform: object) -> np.ndarray:
    translation, rotation = transform.translation, transform.rotation
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = _quaternion_matrix(
        (rotation.x, rotation.y, rotation.z, rotation.w))
    matrix[:3, 3] = (translation.x, translation.y, translation.z)
    if not np.all(np.isfinite(matrix)):
        raise ValueError("transform contains non-finite values")
    return matrix


def _topic_types(bag: object) -> Dict[str, str]:
    info = bag.get_type_and_topic_info()
    topics = getattr(info, "topics", info[1] if isinstance(info, tuple) else {})
    result: Dict[str, str] = {}
    for name, item in topics.items():
        msg_type = getattr(item, "msg_type", item[0] if isinstance(item, tuple) else "")
        result[str(name)] = str(msg_type)
    return result


def expected_angle_from_path(path: object) -> Optional[float]:
    """Parse ``stopangle_030`` style names without treating them as truth."""

    stem = Path(path).stem
    match = re.search(
        r"(?:^|[_-])stopangle[_-]?([+-]?\d+(?:\.\d+)?)", stem,
        flags=re.IGNORECASE,
    )
    if match is None:
        # Also accept the canonical name when ``stopangle`` is at index zero.
        match = re.search(r"^stopangle[_-]?([+-]?\d+(?:\.\d+)?)", stem,
                          flags=re.IGNORECASE)
    return float(match.group(1)) % ANGLE_PERIOD_DEG if match else None


def periodic_angle_error_deg(first: float, second: float,
                             period: float = ANGLE_PERIOD_DEG) -> float:
    return abs((float(first) - float(second) + period / 2.0) % period - period / 2.0)


_POINT_FIELD_DTYPES = {
    1: "i1",  # INT8
    2: "u1",  # UINT8
    3: "i2",  # INT16
    4: "u2",  # UINT16
    5: "i4",  # INT32
    6: "u4",  # UINT32
    7: "f4",  # FLOAT32
    8: "f8",  # FLOAT64
}


def pointcloud_xyz(message: object) -> np.ndarray:
    """Decode finite x/y/z values from a PointCloud2 without ROS helpers."""

    fields = {str(field.name): field for field in message.fields}
    if not {"x", "y", "z"}.issubset(fields):
        raise ValueError("PointCloud2 lacks x/y/z fields")
    width, height = int(message.width), int(message.height)
    point_step, row_step = int(message.point_step), int(message.row_step)
    if width <= 0 or height <= 0:
        return np.empty((0, 3), dtype=np.float64)
    if point_step <= 0 or row_step < point_step * width:
        raise ValueError("PointCloud2 has invalid point_step/row_step")
    if len(message.data) < row_step * height:
        raise ValueError("PointCloud2 data is shorter than declared dimensions")

    byte_order = ">" if bool(message.is_bigendian) else "<"
    names, formats, offsets = [], [], []
    for axis in ("x", "y", "z"):
        field = fields[axis]
        code = _POINT_FIELD_DTYPES.get(int(field.datatype))
        if code is None or int(getattr(field, "count", 1)) != 1:
            raise ValueError("unsupported PointCloud2 %s field" % axis)
        names.append(axis)
        formats.append(np.dtype(byte_order + code))
        offsets.append(int(field.offset))
    dtype = np.dtype({"names": names, "formats": formats,
                      "offsets": offsets, "itemsize": point_step})
    raw = memoryview(message.data)
    if row_step == point_step * width:
        records = np.frombuffer(raw, dtype=dtype, count=width * height)
    else:
        records = np.concatenate([
            np.frombuffer(raw[row * row_step:row * row_step + width * point_step],
                          dtype=dtype, count=width)
            for row in range(height)
        ])
    points = np.column_stack((records["x"], records["y"], records["z"]))
    points = np.asarray(points, dtype=np.float64)
    return points[np.all(np.isfinite(points), axis=1)]


def _image_dtype_and_channels(encoding: str) -> Tuple[np.dtype, int]:
    key = str(encoding).lower()
    table = {
        "mono8": (np.dtype("u1"), 1),
        "8uc1": (np.dtype("u1"), 1),
        "rgb8": (np.dtype("u1"), 3),
        "bgr8": (np.dtype("u1"), 3),
        "rgba8": (np.dtype("u1"), 4),
        "bgra8": (np.dtype("u1"), 4),
        "mono16": (np.dtype("u2"), 1),
        "16uc1": (np.dtype("u2"), 1),
        "16sc1": (np.dtype("i2"), 1),
        "32fc1": (np.dtype("f4"), 1),
        "64fc1": (np.dtype("f8"), 1),
    }
    if key not in table:
        raise ValueError("unsupported Image encoding %r" % encoding)
    return table[key]


def decode_image(message: object) -> np.ndarray:
    """Decode a raw ``sensor_msgs/Image`` while respecting row padding/endian."""

    base_dtype, channels = _image_dtype_and_channels(message.encoding)
    endian = ">" if bool(message.is_bigendian) else "<"
    dtype = base_dtype if base_dtype.itemsize == 1 else base_dtype.newbyteorder(endian)
    width, height, step = int(message.width), int(message.height), int(message.step)
    packed_row_bytes = width * channels * dtype.itemsize
    if width <= 0 or height <= 0 or step < packed_row_bytes:
        raise ValueError("Image has invalid dimensions or step")
    if len(message.data) < step * height:
        raise ValueError("Image data is shorter than declared dimensions")
    raw = memoryview(message.data)
    rows = np.stack([
        np.frombuffer(raw[row * step:row * step + packed_row_bytes],
                      dtype=dtype, count=width * channels)
        for row in range(height)
    ])
    result = rows.reshape(height, width, channels) if channels > 1 else rows.reshape(height, width)
    # Detach the result from rosbag's message buffer and convert non-native
    # numeric images so downstream OpenCV/numpy operations behave normally.
    if result.dtype.byteorder not in ("=", "|"):
        result = result.astype(base_dtype, copy=True)
    else:
        result = result.copy()
    return result


def iter_rgb_depth_pairs(path: object, max_sync_s: float = 0.08
                         ) -> Iterator[Tuple[float, np.ndarray, float, np.ndarray]]:
    """Yield chronological RGB/depth pairs matched by strict header stamps.

    Each item is ``(rgb_stamp_s, rgb_array, depth_stamp_s, depth_array)``.
    Messages without usable headers are skipped; no rosbag receipt timestamp is
    substituted.  Greedy matching is deterministic and one-to-one.
    """

    import rosbag

    tolerance = max(0.0, float(max_sync_s))
    rgb_queue: List[Tuple[float, object]] = []
    depth_queue: List[Tuple[float, object]] = []
    with rosbag.Bag(str(path), "r") as bag:
        for topic, message, _receipt in bag.read_messages(topics=[RGB_TOPIC, DEPTH_TOPIC]):
            try:
                item = (_header_stamp(message), message)
            except ValueError:
                continue
            (rgb_queue if topic == RGB_TOPIC else depth_queue).append(item)
            while rgb_queue and depth_queue:
                rgb_stamp, rgb_message = rgb_queue[0]
                depth_stamp, depth_message = depth_queue[0]
                difference = rgb_stamp - depth_stamp
                if abs(difference) <= tolerance:
                    rgb_queue.pop(0)
                    depth_queue.pop(0)
                    yield (rgb_stamp, decode_image(rgb_message),
                           depth_stamp, decode_image(depth_message))
                elif difference < -tolerance:
                    rgb_queue.pop(0)
                else:
                    depth_queue.pop(0)


def _deduplicate_odom(stamps: List[float], positions: List[Sequence[float]],
                      quaternions: List[Sequence[float]]) -> OdomSeries:
    if not stamps:
        return OdomSeries(
            np.empty(0, dtype=np.float64),
            np.empty((0, 3), dtype=np.float64),
            np.empty((0, 4), dtype=np.float64),
        )
    order = np.argsort(np.asarray(stamps), kind="stable")
    times = np.asarray(stamps, dtype=np.float64)[order]
    points = np.asarray(positions, dtype=np.float64)[order]
    rotations = np.asarray(quaternions, dtype=np.float64)[order]
    # Keep the last sample at a duplicated stamp.
    keep = np.r_[np.diff(times) > 1.0e-9, True]
    return OdomSeries(times[keep], points[keep], rotations[keep])


def _joint_statistics(stamps: List[float], positions_rad: List[float]
                      ) -> Tuple[float, float, float]:
    """Return actual angle mod 120, p99 physical speed, and position range."""

    if not positions_rad:
        return float("nan"), float("nan"), float("nan")
    order = np.argsort(np.asarray(stamps), kind="stable")
    times = np.asarray(stamps, dtype=np.float64)[order]
    degrees = np.degrees(np.unwrap(np.asarray(positions_rad, dtype=np.float64)[order]))
    angle = float(np.median(degrees)) % ANGLE_PERIOD_DEG
    # A physically zero joint is commonly reported as a few microradians
    # negative.  Modulo would misleadingly render that as 119.999... degrees
    # and break the canonical 0/15/30/60/90 manifest ordering.
    if ANGLE_PERIOD_DEG - angle < 1.0e-3:
        angle = 0.0
    position_range = float(np.ptp(degrees))
    delta_t, delta_angle = np.diff(times), np.diff(degrees)
    valid = delta_t > 1.0e-6
    speeds = np.abs(delta_angle[valid] / delta_t[valid])
    speed = float(np.percentile(speeds, 99.0)) if len(speeds) else 0.0
    return angle, speed, position_range


def load_core_dataset(path: object, config: ExperimentConfig,
                      load_vision: bool = False) -> BagDataset:
    """Load one bag's causal core streams and evaluator-only truth.

    ``load_vision`` is reserved for a precomputed vision-observation cache.  Raw
    image arrays are intentionally never retained in :class:`BagDataset`; use
    :func:`iter_rgb_depth_pairs` for streaming visual processing.
    """

    del load_vision  # Raw images are streamed, never retained in RAM.
    import rosbag

    bag_path = Path(path).resolve()
    errors: List[str] = []
    warnings: List[str] = []
    clouds: List[CloudFrame] = []
    odom_stamps: List[float] = []
    odom_positions: List[Tuple[float, float, float]] = []
    odom_quaternions: List[Tuple[float, float, float, float]] = []
    tower_status: List[Tuple[float, str]] = []
    joint_stamps: List[float] = []
    joint_positions: List[float] = []
    camera: Optional[CameraModel] = None
    world_from_map: Optional[np.ndarray] = None
    model_first_receipt: Optional[float] = None
    world_from_model: Optional[np.ndarray] = None
    invalid_header_counts: Dict[str, int] = {}

    with rosbag.Bag(str(bag_path), "r") as bag:
        start_s, end_s = float(bag.get_start_time()), float(bag.get_end_time())
        topic_types = _topic_types(bag)
        for topic, expected_type in REQUIRED_TOPIC_TYPES.items():
            actual_type = topic_types.get(topic)
            if actual_type is None:
                errors.append("missing required topic %s" % topic)
            elif actual_type != expected_type:
                errors.append("topic %s has type %s, expected %s" %
                              (topic, actual_type, expected_type))

        # ModelStates is published at Gazebo's physics rate and each message
        # contains every model in the world.  The turbine is pose-locked, so
        # deserialize only the first usable sample rather than ~100k enormous
        # messages per bag.  Its timestamp is explicitly the rosbag time.
        for _topic, message, receipt in bag.read_messages(topics=[MODEL_STATES_TOPIC]):
            candidates = [index for index, name in enumerate(message.name)
                          if str(name).lstrip("/") == "wind_generator"]
            if not candidates:
                candidates = [index for index, name in enumerate(message.name)
                              if "wind_generator" in str(name)]
            if not candidates:
                continue
            try:
                world_from_model = _pose_matrix(message.pose[candidates[0]])
                model_first_receipt = float(receipt.to_sec())
            except (IndexError, ValueError) as exc:
                warnings.append("invalid wind_generator pose: %s" % exc)
                continue
            break

        selected_topics = [
            CLOUD_TOPIC, ODOM_TOPIC, TOWER_STATUS_TOPIC, CAMERA_INFO_TOPIC,
            JOINT_STATES_TOPIC, TF_STATIC_TOPIC,
        ]
        for topic, message, receipt in bag.read_messages(topics=selected_topics):
            if topic == TOWER_STATUS_TOPIC:
                # std_msgs/String has no Header by definition.
                tower_status.append((float(receipt.to_sec()), str(message.data)))
                continue
            if topic == TF_STATIC_TOPIC:
                for stamped in message.transforms:
                    parent = _normalise_frame(stamped.header.frame_id)
                    child = _normalise_frame(stamped.child_frame_id)
                    try:
                        matrix = _transform_matrix(stamped.transform)
                    except ValueError as exc:
                        warnings.append("invalid static transform %s->%s: %s" %
                                        (parent, child, exc))
                        continue
                    if (parent, child) == ("world", "map"):
                        world_from_map = matrix
                    elif (parent, child) == ("map", "world"):
                        world_from_map = np.linalg.inv(matrix)
                continue

            try:
                stamp = _header_stamp(message)
            except ValueError:
                invalid_header_counts[topic] = invalid_header_counts.get(topic, 0) + 1
                continue
            if topic == CLOUD_TOPIC:
                frame = _normalise_frame(message.header.frame_id)
                try:
                    points = pointcloud_xyz(message)
                except ValueError as exc:
                    warnings.append("invalid cloud at %.9f: %s" % (stamp, exc))
                    continue
                clouds.append(CloudFrame(stamp, points, frame))
            elif topic == ODOM_TOPIC:
                pose = message.pose.pose
                frame = _normalise_frame(message.header.frame_id)
                values = np.asarray((
                    pose.position.x, pose.position.y, pose.position.z,
                    pose.orientation.x, pose.orientation.y,
                    pose.orientation.z, pose.orientation.w,
                ), dtype=np.float64)
                if not np.all(np.isfinite(values)):
                    warnings.append("non-finite odometry sample at %.9f" % stamp)
                    continue
                if frame != "map":
                    errors.append("/wtb/odom frame is %r instead of 'map'" % frame)
                quaternion = values[3:]
                norm = float(np.linalg.norm(quaternion))
                if norm <= 1.0e-12:
                    warnings.append("zero odometry quaternion at %.9f" % stamp)
                    continue
                odom_stamps.append(stamp)
                odom_positions.append(tuple(values[:3]))
                odom_quaternions.append(tuple(quaternion / norm))
            elif topic == CAMERA_INFO_TOPIC:
                if camera is None:
                    intrinsic = np.asarray(message.K, dtype=np.float64)
                    if (int(message.width) > 0 and int(message.height) > 0 and
                            intrinsic.size >= 9 and np.all(np.isfinite(intrinsic)) and
                            intrinsic[0] > 0.0 and intrinsic[4] > 0.0):
                        camera = CameraModel(
                            int(message.width), int(message.height),
                            float(intrinsic[0]), float(intrinsic[4]),
                            float(intrinsic[2]), float(intrinsic[5]),
                            _normalise_frame(message.header.frame_id),
                        )
            elif topic == JOINT_STATES_TOPIC and "fans_joint" in message.name:
                index = list(message.name).index("fans_joint")
                if index < len(message.position) and np.isfinite(message.position[index]):
                    joint_stamps.append(stamp)
                    joint_positions.append(float(message.position[index]))

    for topic, count in sorted(invalid_header_counts.items()):
        errors.append("%s contains %d message(s) without a usable header stamp" %
                      (topic, count))

    clouds.sort(key=lambda item: item.stamp_s)
    tower_status.sort(key=lambda item: item[0])
    odom = _deduplicate_odom(odom_stamps, odom_positions, odom_quaternions)
    if not clouds:
        errors.append("no usable %s frames" % CLOUD_TOPIC)
    cloud_frames = sorted(set(item.frame_id for item in clouds))
    if cloud_frames != ["map"]:
        errors.append("%s frames are %r instead of ['map']" % (CLOUD_TOPIC, cloud_frames))
    if len(odom.stamps_s) == 0:
        errors.append("no usable %s samples" % ODOM_TOPIC)
    if not tower_status:
        errors.append("no usable %s samples" % TOWER_STATUS_TOPIC)
    if camera is None:
        errors.append("no valid %s sample" % CAMERA_INFO_TOPIC)
    elif not camera.frame_id:
        errors.append("CameraInfo frame_id is empty")

    actual_angle, angle_velocity, angle_range = _joint_statistics(
        joint_stamps, joint_positions)
    expected_angle = expected_angle_from_path(bag_path)
    if not np.isfinite(actual_angle):
        errors.append("no usable fans_joint position samples")
    if expected_angle is None:
        warnings.append("expected blade angle cannot be parsed from bag filename")
    elif (np.isfinite(actual_angle) and
          periodic_angle_error_deg(actual_angle, expected_angle) >
          config.angle_match_tolerance_deg):
        errors.append("actual blade angle differs from filename by more than %.3f deg" %
                      config.angle_match_tolerance_deg)
    # Use physical position changes, not Gazebo's occasionally inconsistent
    # JointState.velocity field, to reject a moving rotor.
    if np.isfinite(angle_range) and angle_range > 0.05:
        errors.append("fans_joint position range %.6f deg is not stationary" % angle_range)
    if np.isfinite(angle_velocity) and angle_velocity > 0.10:
        errors.append("fans_joint p99 speed %.6f deg/s is not stationary" % angle_velocity)

    hub_truth = np.full(3, np.nan, dtype=np.float64)
    if world_from_map is None:
        errors.append("world->map transform is absent from /tf_static")
    if world_from_model is None:
        errors.append("wind_generator is absent from /gazebo/model_states")
    if world_from_map is not None and world_from_model is not None:
        # The first model sample is selected using its rosbag receipt time;
        # ModelStates has no Header and must never borrow another timestamp.
        assert model_first_receipt is not None
        hub_homogeneous = np.r_[HUB_MODEL, 1.0]
        hub_world = world_from_model @ hub_homogeneous
        hub_truth = (np.linalg.inv(world_from_map) @ hub_world)[:3]

    if len(odom.positions):
        z_start = float(odom.positions[0, 2])
        z_max = float(np.max(odom.positions[:, 2]))
        if z_start > 20.0:
            errors.append("recording starts above 20 m")
        if np.all(np.isfinite(hub_truth)) and z_max < hub_truth[2] + config.required_above_hub_m:
            errors.append("UAV maximum height %.3f m is below Hub+%.3f m" %
                          (z_max, config.required_above_hub_m))

    return BagDataset(
        path=str(bag_path),
        bag_id=bag_path.name,
        start_s=start_s,
        end_s=end_s,
        topic_types=topic_types,
        clouds=clouds,
        odom=odom,
        tower_status=tower_status,
        camera=camera,
        vision=[],
        hub_truth_map=tuple(float(value) for value in hub_truth),
        actual_angle_deg=float(actual_angle),
        angle_velocity_deg_s=float(angle_velocity),
        expected_angle_deg=expected_angle,
        validation_errors=sorted(set(errors)),
        validation_warnings=sorted(set(warnings)),
    )


def configuration_payload(config: ExperimentConfig) -> Dict[str, object]:
    """Return frozen parameters plus exact detector implementation hashes."""

    from .vision import DEFAULT_Y_DEPTH_CONFIG

    package = Path(__file__).resolve().parent
    implementation_files = (
        "config.py", "models.py", "gating.py", "data.py", "runner.py",
        "point_methods.py", "vision.py", "reporting.py",
    )
    implementations = {}
    for filename in implementation_files:
        path = package / filename
        implementations[filename] = (
            hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else None)
    return {
        "schema": "stop-height-benchmark-v1",
        "experiment": dataclasses.asdict(config),
        "rgb_y_depth": dataclasses.asdict(DEFAULT_Y_DEPTH_CONFIG),
        "implementations_sha256": implementations,
    }


def config_hash(config: ExperimentConfig) -> str:
    """Stable SHA-256 of frozen parameters and detector implementation."""

    payload = json.dumps(configuration_payload(config), sort_keys=True,
                         separators=(",", ":"), ensure_ascii=True)
    return hashlib.sha256(payload.encode("ascii")).hexdigest()


def bag_manifest_row(dataset: BagDataset,
                     config: ExperimentConfig = DEFAULT_CONFIG) -> Dict[str, object]:
    """Return one stable CSV-ready manifest row."""

    positions = dataset.odom.positions
    truth = np.asarray(dataset.hub_truth_map, dtype=np.float64)
    z_min = float(np.min(positions[:, 2])) if len(positions) else float("nan")
    z_max = float(np.max(positions[:, 2])) if len(positions) else float("nan")
    return {
        "bag": dataset.bag_id,
        "path": dataset.path,
        # A compact, deterministic inventory keeps manifest.csv self-contained
        # instead of requiring the separate preflight audit to recover topics.
        "topics": json.dumps(dataset.topic_types, ensure_ascii=False,
                             sort_keys=True, separators=(",", ":")),
        "valid": int(dataset.valid),
        "start_s": dataset.start_s,
        "end_s": dataset.end_s,
        "duration_s": dataset.end_s - dataset.start_s,
        "config_hash": config_hash(config),
        "topic_count": len(dataset.topic_types),
        "cloud_frames": len(dataset.clouds),
        "odom_samples": len(dataset.odom.stamps_s),
        "tower_status_samples": len(dataset.tower_status),
        "expected_angle_deg": (dataset.expected_angle_deg
                               if dataset.expected_angle_deg is not None else float("nan")),
        "actual_angle_deg": dataset.actual_angle_deg,
        "angle_velocity_deg_s": dataset.angle_velocity_deg_s,
        "hub_truth_x": truth[0],
        "hub_truth_y": truth[1],
        "hub_truth_z": truth[2],
        "odom_z_min": z_min,
        "odom_z_max": z_max,
        "height_above_hub_m": (z_max - truth[2]
                               if np.isfinite(z_max) and np.all(np.isfinite(truth))
                               else float("nan")),
        "camera_width": dataset.camera.width if dataset.camera is not None else 0,
        "camera_height": dataset.camera.height if dataset.camera is not None else 0,
        "validation_errors": " | ".join(dataset.validation_errors),
        "validation_warnings": " | ".join(dataset.validation_warnings),
    }


__all__ = [
    "CLOUD_TOPIC", "ODOM_TOPIC", "TOWER_STATUS_TOPIC", "CAMERA_INFO_TOPIC",
    "RGB_TOPIC", "DEPTH_TOPIC", "MODEL_STATES_TOPIC", "JOINT_STATES_TOPIC",
    "TF_STATIC_TOPIC", "HUB_MODEL", "REQUIRED_TOPIC_TYPES", "pointcloud_xyz",
    "decode_image", "iter_rgb_depth_pairs", "expected_angle_from_path",
    "periodic_angle_error_deg", "load_core_dataset", "configuration_payload",
    "config_hash", "bag_manifest_row",
]
