#!/usr/bin/env python3
"""Offline state-machine checks for numbered inspection targets and ACKs."""

import os
import sys
import threading
import io
from types import SimpleNamespace

import rospy
import rospy.msg
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header


sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from tower_profile_velocity_climb import TowerProfileVelocityClimb  # noqa: E402
from 停机角估计 import FermatHubOptimizer  # noqa: E402


class Recorder:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)

    def event(self, _message):
        pass


class Resettable:
    def reset(self):
        pass


def target_message(target_id, x=1.0):
    message = PoseStamped()
    message.header.stamp = rospy.Time(10 + target_id, 1234)
    message.header.frame_id = "map"
    message.pose.position.x = x
    message.pose.orientation.w = 1.0
    return message


def target_identity(target_id):
    return Header(seq=target_id, stamp=rospy.Time(10 + target_id, 1234),
                  frame_id="map")


def deliver_target(controller, message, target_id):
    controller.inspection_target_identity_cb(target_identity(target_id))
    controller.inspection_target_cb(message)


def run():
    rospy.rostime.set_rostime_initialized(True)
    controller = object.__new__(TowerProfileVelocityClimb)
    controller._state_lock = threading.RLock()
    controller.args = SimpleNamespace(
        inspection_target_confirmations=2,
        inspection_same_id_position_tolerance=0.01,
        inspection_same_id_yaw_tolerance_deg=0.10,
        stale_timeout=10.0,
        no_yaw_control=True,
        inspection_position_deadband=0.20,
        inspection_yaw_deadband_deg=5.0,
        inspection_arrival_confirmations=1,
        inspection_hold_exit_distance=0.50,
        inspection_ack_repeat_period=0.05,
    )
    controller.stop_latched = True
    controller.inspection_target_ready = True
    controller.target_candidate = None
    controller.target_candidate_id = None
    controller.target_confirmations = 0
    controller.target_identity = None
    controller.accepted_target = None
    controller.accepted_target_id = None
    controller.accepted_target_time = rospy.Time(0)
    controller.last_acknowledged_target_id = None
    controller.last_ack_publish_time = rospy.Time(0)
    controller.target_switch_pending = False
    controller.arrival_confirmations = 0
    controller.pending_fault = ""
    controller.pending_stage_complete = None
    controller.tower_motion_released = False
    controller.alignment_complete = False
    controller.ever_acknowledged_target_id = None
    controller.fsm_state = controller.HUB_ESTIMATION_HOLD
    controller.fsm_state_entered = rospy.Time.now()
    controller.dashboard = Recorder()
    controller.inspection_reached_pub = Recorder()
    controller.fsm_pub = Recorder()
    controller.distance_pid = Resettable()
    controller.last_update = None

    odometry = Odometry()
    odometry.header.frame_id = "map"
    odometry.pose.pose.position.x = 1.0
    odometry.pose.pose.orientation.w = 1.0
    controller.odom = odometry
    controller.odom_time = rospy.Time.now()
    controller.reference = None
    controller.reference_time = rospy.Time(0)
    controller.cloud = None
    controller.cloud_time = rospy.Time(0)
    if not controller.startup_inputs_ready(rospy.Time.now()):
        raise RuntimeError("post-stop restart still waited for stale climb inputs")

    # rospy会覆盖嵌套Header.seq，但不会覆盖作为顶层消息发布的Header.seq。
    identity_probe = target_identity(42)
    rospy.msg.serialize_message(io.BytesIO(), 7, identity_probe)
    pose_probe = target_message(42)
    pose_probe.header.seq = 42
    rospy.msg.serialize_message(io.BytesIO(), 7, pose_probe)
    if identity_probe.seq != 42 or pose_probe.header.seq == 42:
        raise RuntimeError("ROS Header business-ID transport assumption regressed")

    invalid = target_message(99)
    invalid.pose.position.x = float("nan")
    deliver_target(controller, invalid, 99)
    if controller.accepted_target is not None:
        raise RuntimeError("non-finite inspection target was accepted")

    first = target_message(1, 1.0)
    deliver_target(controller, first, 1)
    deliver_target(controller, first, 1)
    if controller.accepted_target_id != 1:
        raise RuntimeError("stable target id=1 was not accepted")
    rollback_now = rospy.Time.now()
    controller.accepted_target_time = rollback_now + rospy.Duration(1.0)
    if controller.inspection_target_is_fresh(rollback_now):
        raise RuntimeError("future-dated accepted target survived a time rollback")
    controller.accepted_target_time = rollback_now

    # ROS时间回拨时，旧cloud/reference不能因age为负数而长期被判新鲜。
    controller.cloud = PointCloud2()
    controller.cloud.header.frame_id = "map"
    controller.cloud_time = rollback_now + rospy.Duration(1.0)
    controller.reference = PointStamped()
    controller.reference.header.frame_id = "map"
    controller.reference_time = rollback_now + rospy.Duration(1.0)
    controller.odom_time = rollback_now
    if controller.inputs_fresh(rollback_now):
        raise RuntimeError("future-dated cloud/reference survived a time rollback")
    if controller.reference_is_fresh(rollback_now):
        raise RuntimeError("future-dated tower reference was accepted")
    controller.cloud = None
    controller.cloud_time = rospy.Time(0)
    controller.reference = None
    controller.reference_time = rospy.Time(0)
    controller.odom.header.frame_id = ""
    if controller.inspection_target_is_fresh(rospy.Time.now()):
        raise RuntimeError("empty odometry frame was accepted")
    controller.odom.header.frame_id = "map"
    controller.update_fsm(rospy.Time.now())
    if controller.fsm_state != controller.HUB_ALIGNMENT:
        raise RuntimeError("accepted target did not enter HUB_ALIGNMENT")
    controller.update_fsm(rospy.Time.now())
    expected_ack = (1, first.header.stamp.to_nsec(), "map")
    acknowledgements = [
        (message.seq, message.stamp.to_nsec(), message.frame_id)
        for message in controller.inspection_reached_pub.messages]
    if acknowledgements != [expected_ack]:
        raise RuntimeError("target id=1 did not produce one full-identity ACK")
    if controller.fsm_state != controller.HUB_DISTANCE_HOLD:
        raise RuntimeError("arrival did not enter HUB_DISTANCE_HOLD")

    # ACK delivery is recoverable: holding repeats the same idempotent ID.
    controller.last_ack_publish_time = rospy.Time(0)
    controller.update_fsm(rospy.Time.now())
    acknowledgements = [
        (message.seq, message.stamp.to_nsec(), message.frame_id)
        for message in controller.inspection_reached_pub.messages]
    if acknowledgements != [expected_ack, expected_ack]:
        raise RuntimeError("holding state did not repeat an idempotent full ACK")

    # Optimizer必须用seq+stamp+frame全部校验，避免重启后ID从1重用
    # 时把上一会话的延迟ACK当成新目标到位。
    optimizer = object.__new__(FermatHubOptimizer)
    optimizer._target_lock = threading.RLock()
    optimizer._active_target = first
    optimizer._active_target_id = 1
    optimizer._active_target_identity = target_identity(1)
    optimizer._pending_reached_identity = None
    optimizer._phase = optimizer.WAIT_TARGET
    stale_ack = target_identity(1)
    stale_ack.stamp = stale_ack.stamp - rospy.Duration(1.0)
    optimizer._target_reached_cb(stale_ack)
    if optimizer._pending_reached_identity is not None:
        raise RuntimeError("same-ID stale-session ACK was accepted")
    optimizer._target_reached_cb(
        controller.inspection_reached_pub.messages[-1])
    if optimizer._pending_reached_identity != expected_ack:
        raise RuntimeError("matching full-identity ACK was not accepted")

    # A new ID at the same pose must still force a new physical handshake.
    second = target_message(2, 1.0)
    deliver_target(controller, second, 2)
    if controller.inspection_target_is_fresh(rospy.Time.now()):
        raise RuntimeError("old target remained active while a new ID was being verified")
    deliver_target(controller, second, 2)
    controller.update_fsm(rospy.Time.now())
    if controller.fsm_state != controller.HUB_ALIGNMENT:
        raise RuntimeError("new same-position ID did not re-enter HUB_ALIGNMENT")

    # The pose attached to one ID is immutable; gradual in-place drift is rejected.
    mutable = target_message(2, 1.02)
    accepted_x = controller.accepted_target.pose.position.x
    deliver_target(controller, mutable, 2)
    if not controller.target_switch_pending:
        raise RuntimeError("mutable same-ID target was not rejected")
    if controller.accepted_target.pose.position.x != accepted_x:
        raise RuntimeError("mutable heartbeat overwrote the accepted target pose")

    # ready撤销与控制循环共享同一状态锁；清空后必须安全输出零指令。
    controller.inspection_ready_cb(SimpleNamespace(data=False))
    command, target_error = controller.make_inspection_command()
    if target_error is not None or any((command.linear.x, command.linear.y,
                                        command.linear.z, command.angular.z)):
        raise RuntimeError("cleared target did not produce a safe zero command")

    print("tower profile target handshake test passed")


if __name__ == "__main__":
    run()
