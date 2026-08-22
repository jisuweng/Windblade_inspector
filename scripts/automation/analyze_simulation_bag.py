#!/usr/bin/env python3
"""Extract deterministic stop/pipeline metrics from one WTBInspector rosbag."""

import argparse
import bisect
import json
import math
import os
import statistics
import sys

import rosbag


TOPICS = (
    "/joint_states",
    "/xtdrone/iris_0/auto_takeoff_offboard/status",
    "/iris_0/mavros/state",
    "/iris_0/mavros/extended_state",
    "/livox/lidar",
    "/livox/lidar_filtered",
    "/wtb/odom",
    "/wtb/current_cloud_world",
    "/wtb/cloud_without_tower",
    "/wtb/tower_profile/ready",
    "/wtb/climb/fsm_state",
    "/wtb/climb/stop",
    "/wtb/front_geometry_stop",
    "/wtb/front_geometry_stop/confirmed",
    "/wtb/blade_inspection/target_identity",
    "/wtb/blade_inspection/target_reached_id",
    "/wtb/blade_inspection/geometry_converged",
    "/wtb/blade_inspection/alignment_complete",
    "/wtb/blade_inspection/fault",
    "/wtb/blade_inspection/stage_complete",
)


def median_or_none(values, digits=1):
    if not values:
        return None
    return round(float(statistics.median(values)), digits)


def first_time(rows, predicate):
    for stamp, value in rows:
        if predicate(value):
            return stamp
    return None


def point_count(message):
    if hasattr(message, "point_num"):
        return int(message.point_num)
    return int(getattr(message, "width", 0)) * int(getattr(message, "height", 0))


def nearest_value(rows, stamp):
    if not rows or stamp is None:
        return None
    return min(rows, key=lambda item: abs(item[0] - stamp))[1]


def angular_error_degrees(actual, target):
    return math.degrees(math.atan2(
        math.sin(actual - target), math.cos(actual - target)))


def analyze_bag(path, target_angle=None, success_mode="stop_and_hold"):
    path = os.path.abspath(path)
    status_rows = []
    stop_rows = []
    confirmed_rows = []
    odometry = []
    raw_cloud = []
    filtered_cloud = []
    world_cloud = []
    free_cloud = []
    tower_ready_rows = []
    fsm_rows = []
    takeoff_rows = []
    geometry_rows = []
    alignment_rows = []
    fault_rows = []
    stage_complete_rows = []
    target_ids = []
    acknowledgement_ids = []
    joint_angles = []
    mavros_states = []
    landed_states = []

    with rosbag.Bag(path, "r") as bag:
        bag_start = float(bag.get_start_time())
        bag_end = float(bag.get_end_time())
        for topic, message, bag_stamp in bag.read_messages(topics=TOPICS):
            stamp = float(bag_stamp.to_sec() - bag_start)
            if topic == "/wtb/front_geometry_stop":
                try:
                    status_rows.append((stamp, json.loads(message.data)))
                except (TypeError, ValueError):
                    status_rows.append((stamp, {"reason": "invalid_status_json"}))
            elif topic == "/wtb/climb/stop":
                stop_rows.append((stamp, bool(message.data)))
            elif topic == "/wtb/front_geometry_stop/confirmed":
                confirmed_rows.append((stamp, bool(message.data)))
            elif topic == "/wtb/odom":
                odometry.append((
                    stamp,
                    float(message.pose.pose.position.z),
                    float(message.twist.twist.linear.z),
                ))
            elif topic == "/livox/lidar":
                raw_cloud.append((stamp, point_count(message)))
            elif topic == "/livox/lidar_filtered":
                filtered_cloud.append((stamp, point_count(message)))
            elif topic == "/wtb/current_cloud_world":
                world_cloud.append((stamp, point_count(message)))
            elif topic == "/wtb/cloud_without_tower":
                free_cloud.append((stamp, point_count(message)))
            elif topic == "/wtb/tower_profile/ready":
                tower_ready_rows.append((stamp, bool(message.data)))
            elif topic == "/wtb/climb/fsm_state":
                fsm_rows.append((stamp, str(message.data)))
            elif topic == "/xtdrone/iris_0/auto_takeoff_offboard/status":
                takeoff_rows.append((stamp, str(message.data)))
            elif topic == "/iris_0/mavros/state":
                mavros_states.append((stamp, bool(message.armed), str(message.mode)))
            elif topic == "/iris_0/mavros/extended_state":
                landed_states.append((stamp, int(message.landed_state)))
            elif topic == "/wtb/blade_inspection/geometry_converged":
                geometry_rows.append((stamp, bool(message.data)))
            elif topic == "/wtb/blade_inspection/alignment_complete":
                alignment_rows.append((stamp, bool(message.data)))
            elif topic == "/wtb/blade_inspection/fault":
                fault_rows.append((stamp, str(message.data)))
            elif topic == "/wtb/blade_inspection/stage_complete":
                stage_complete_rows.append((stamp, int(message.seq)))
            elif topic == "/wtb/blade_inspection/target_identity":
                target_ids.append((stamp, int(message.seq)))
            elif topic == "/wtb/blade_inspection/target_reached_id":
                acknowledgement_ids.append((stamp, int(message.seq)))
            elif topic == "/joint_states":
                try:
                    index = message.name.index("fans_joint")
                    joint_angles.append((stamp, float(message.position[index])))
                except (ValueError, IndexError):
                    pass

    candidates = [bool(value.get("candidate", False)) for _, value in status_rows]
    max_five_votes = max(
        (sum(candidates[max(0, index - 4):index + 1])
         for index in range(len(candidates))), default=0)
    candidate_time = first_time(
        status_rows, lambda value: bool(value.get("candidate", False)))
    status_confirm_time = first_time(
        status_rows, lambda value: bool(value.get("geometry_confirmed", False)))
    topic_confirm_time = first_time(confirmed_rows, bool)
    confirm_time = (status_confirm_time if status_confirm_time is not None
                    else topic_confirm_time)
    status_stop_time = first_time(
        status_rows, lambda value: bool(value.get("triggered", False)))
    topic_stop_time = first_time(stop_rows, bool)
    stop_time = status_stop_time if status_stop_time is not None else topic_stop_time

    odom_height = [(stamp, z) for stamp, z, _ in odometry]
    stop_height = nearest_value(odom_height, stop_time)
    max_height = max((z for _, z, _ in odometry), default=None)
    final_height = odometry[-1][1] if odometry else None
    post_stop_vz = []
    post_stop_height = []
    if stop_time is not None:
        post_stop_vz = [abs(vz) for stamp, _, vz in odometry
                        if stop_time + 2.0 <= stamp <= stop_time + 5.0]
        post_stop_height = [z for stamp, z, _ in odometry
                            if stop_time <= stamp <= stop_time + 5.0]
    hold_vz = median_or_none(post_stop_vz, digits=3)
    overshoot = None
    if stop_height is not None and post_stop_height:
        overshoot = round(max(post_stop_height) - stop_height, 3)

    odom_times = [stamp for stamp, _, _ in odometry]
    odom_heights = [z for _, z, _ in odometry]

    def height_at(stamp):
        if not odom_times:
            return None
        index = min(bisect.bisect_left(odom_times, stamp), len(odom_times) - 1)
        return odom_heights[index]

    def cloud_band(rows, lower, upper):
        values = []
        for stamp, count in rows:
            height = height_at(stamp)
            if height is not None and lower <= height < upper:
                values.append(count)
        return median_or_none(values)

    cloud_metrics = {}
    for lower, upper in ((76, 78), (78, 80), (80, 82), (82, 84)):
        key = "%d_%dm" % (lower, upper)
        cloud_metrics[key] = {
            "raw": cloud_band(raw_cloud, lower, upper),
            "filtered": cloud_band(filtered_cloud, lower, upper),
            "world": cloud_band(world_cloud, lower, upper),
            "without_tower": cloud_band(free_cloud, lower, upper),
        }

    matching_ack = False
    target_id_set = set(value for _, value in target_ids if value > 0)
    for _, value in acknowledgement_ids:
        if value > 0 and value in target_id_set:
            matching_ack = True
            break

    takeoff_failed = any("FAILED" in value for _, value in takeoff_rows)
    takeoff_active = any("ACTIVE" in value for _, value in takeoff_rows)
    tower_ready = any(value for _, value in tower_ready_rows)
    geometry_converged = any(value for _, value in geometry_rows)
    alignment_complete = any(value for _, value in alignment_rows)
    fsm_states = []
    for _, value in fsm_rows:
        if not fsm_states or fsm_states[-1] != value:
            fsm_states.append(value)
    final_fsm_state = fsm_states[-1] if fsm_states else None
    # stage_complete.seq is the active blade number. Before the first completed
    # stage, any BLADE_* state is necessarily inspecting Blade1.
    final_blade_index = (stage_complete_rows[-1][1]
                         if stage_complete_rows else
                         (1 if final_fsm_state and
                          final_fsm_state.startswith("BLADE_") else None))
    inspection_finished = "INSPECTION_FINISHED" in fsm_states
    inspection_error = "INSPECTION_ERROR" in fsm_states
    inspection_fault = fault_rows[-1][1] if fault_rows else None
    auto_land_times = [stamp for stamp, _, mode in mavros_states
                       if mode == "AUTO.LAND"]
    auto_land_seen = bool(auto_land_times)
    auto_land_time = min(auto_land_times) if auto_land_times else None
    landed = bool(auto_land_time is not None and any(
        stamp >= auto_land_time and value == 1 for stamp, value in landed_states))
    disarmed_after_land = bool(auto_land_time is not None and any(
        stamp >= auto_land_time and not armed
        for stamp, armed, _ in mavros_states))

    angle_error = None
    actual_angle = None
    if target_angle is not None and joint_angles:
        target_rad = math.radians(float(target_angle))
        recent = [value for stamp, value in joint_angles
                  if stamp >= max(0.0, (stop_time or 5.0) - 5.0)]
        actual_rad = statistics.median(recent or [value for _, value in joint_angles])
        actual_angle = round(math.degrees(actual_rad), 3)
        angle_error = round(angular_error_degrees(actual_rad, target_rad), 3)

    # 本批次的唯一成功判据是总FSM实际出现INSPECTION_FINISHED；其余
    # 指标只用于在没有完成状态时细分失败原因。
    if success_mode == "inspection_only" and inspection_finished:
        classification = "PASS_INSPECTION"
    elif takeoff_failed or (takeoff_rows and not takeoff_active):
        classification = "FAIL_TAKEOFF"
    elif not raw_cloud:
        classification = "FAIL_NO_LIDAR"
    elif not filtered_cloud or max((value for _, value in filtered_cloud), default=0) == 0:
        classification = "FAIL_CROP_EMPTY"
    elif not tower_ready:
        classification = "FAIL_TOWER_PROFILE"
    elif not any(candidates):
        classification = "FAIL_NO_CANDIDATE"
    elif confirm_time is None:
        classification = "FAIL_CONFIRMATION"
    elif stop_time is None:
        classification = "FAIL_STOP_TIMEOUT"
    elif success_mode in ("inspection_only", "full_pipeline") and not geometry_converged:
        classification = "FAIL_BRI"
    elif success_mode in ("inspection_only", "full_pipeline") and not matching_ack:
        classification = "FAIL_ACK"
    elif success_mode in ("inspection_only", "full_pipeline") and inspection_error:
        classification = "FAIL_INSPECTION_FSM_ERROR"
    elif success_mode in ("inspection_only", "full_pipeline") and not inspection_finished:
        classification = "FAIL_INSPECTION_INCOMPLETE"
    elif success_mode == "full_pipeline" and not (landed and disarmed_after_land):
        classification = "FAIL_LANDING"
    else:
        classification = (
            "PASS_FULL_PIPELINE" if success_mode == "full_pipeline" else
            "PASS_INSPECTION" if success_mode == "inspection_only" else
            "PASS_STOP")

    final_status = status_rows[-1][1] if status_rows else {}
    return {
        "schema_version": 1,
        "bag": path,
        "duration_s": round(bag_end - bag_start, 3),
        "target_angle_deg": target_angle,
        "actual_angle_deg": actual_angle,
        "angle_error_deg": angle_error,
        "success_mode": success_mode,
        "classification": classification,
        "success": classification.startswith("PASS_"),
        "takeoff_active": takeoff_active,
        "tower_profile_ready": tower_ready,
        "candidate_count": sum(candidates),
        "max_candidates_in_five": max_five_votes,
        "candidate_time_s": None if candidate_time is None else round(candidate_time, 3),
        "confirmed_time_s": None if confirm_time is None else round(confirm_time, 3),
        "stop_time_s": None if stop_time is None else round(stop_time, 3),
        "stop_height_m": None if stop_height is None else round(stop_height, 3),
        "max_height_m": None if max_height is None else round(max_height, 3),
        "final_height_m": None if final_height is None else round(final_height, 3),
        "post_stop_median_abs_vz_mps": hold_vz,
        "five_second_overshoot_m": overshoot,
        "fsm_states": fsm_states,
        "final_fsm_state": final_fsm_state,
        "final_blade_index": final_blade_index,
        "geometry_converged": geometry_converged,
        "matching_ack": matching_ack,
        "alignment_complete": alignment_complete,
        "inspection_finished": inspection_finished,
        "inspection_error": inspection_error,
        "inspection_fault": inspection_fault,
        "auto_land_seen": auto_land_seen,
        "landed": landed,
        "disarmed_after_land": disarmed_after_land,
        "cloud_points_by_height": cloud_metrics,
        "final_front_state": final_status.get("state"),
        "final_front_reason": final_status.get("reason"),
        "message_counts": {
            "raw_lidar": len(raw_cloud),
            "filtered_lidar": len(filtered_cloud),
            "world_cloud": len(world_cloud),
            "without_tower": len(free_cloud),
            "front_status": len(status_rows),
        },
    }


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
    parser.add_argument("--angle", type=float, default=None)
    parser.add_argument("--success-mode", choices=(
        "stop_and_hold", "inspection_only", "full_pipeline"),
                        default="stop_and_hold")
    parser.add_argument("--output", default=None,
                        help="Optional JSON output path. Result is always printed.")
    return parser.parse_args()


def main():
    args = parse_args()
    try:
        result = analyze_bag(args.bag, args.angle, args.success_mode)
    except Exception as error:
        print(json.dumps({
            "schema_version": 1,
            "bag": os.path.abspath(args.bag),
            "classification": "FAIL_BAG_READ",
            "success": False,
            "error": "%s: %s" % (type(error).__name__, error),
        }, ensure_ascii=False, indent=2))
        return 2
    rendered = json.dumps(result, ensure_ascii=False, indent=2, sort_keys=True)
    if args.output:
        output = os.path.abspath(args.output)
        os.makedirs(os.path.dirname(output), exist_ok=True)
        with open(output, "w", encoding="utf-8") as stream:
            stream.write(rendered + "\n")
    print(rendered)
    return 0 if result["success"] else 1


if __name__ == "__main__":
    sys.exit(main())
