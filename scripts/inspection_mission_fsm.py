#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""风机巡检任务状态机。

本节点只负责阶段推进和任务授权，不计算运动误差，也不发布任何飞控指令。
塔筒、轮毂和叶片的运动均由 ``tower_blade_unified_controller.py`` 执行。
"""

import argparse
import threading

import numpy as np
import rospy
from geometry_msgs.msg import PoseArray, PointStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import (Bool, Float32MultiArray, Header, Int32, String)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stop-topic", default="/wtb/climb/stop")
    parser.add_argument("--fsm-status-topic", default="/wtb/climb/fsm_state")
    parser.add_argument("--fsm-epoch-topic", default="/wtb/climb/fsm_epoch")
    parser.add_argument("--current-blade-topic",
                        default="/wtb/blade_inspection/current_blade_id")
    parser.add_argument("--stage-complete-topic",
                        default="/wtb/blade_inspection/stage_complete")
    parser.add_argument("--inspection-fault-topic",
                        default="/wtb/blade_inspection/fault")
    parser.add_argument("--target-identity-topic",
                        default="/wtb/blade_inspection/target_identity")
    parser.add_argument("--target-reached-topic",
                        default="/wtb/blade_inspection/target_reached_id")
    parser.add_argument("--reference-valid-topic",
                        default="/wtb/control/reference_valid")
    parser.add_argument("--odom-topic", default="/wtb/odom")
    parser.add_argument("--inspection-cloud-topic",
                        default="/wtb/cloud_without_tower")
    parser.add_argument("--inspection-blade-count", type=int, default=3)
    parser.add_argument("--stale-timeout", type=float, default=1.0)
    parser.add_argument("--rate", type=float, default=20.0)
    return parser.parse_args()


class InspectionMissionFSM:
    """全任务唯一阶段写入者。"""

    TOWER_CLIMB = "TOWER_CLIMB"
    HUB_ESTIMATION_HOLD = "HUB_ESTIMATION_HOLD"
    HUB_ALIGNMENT = "HUB_ALIGNMENT"
    HUB_DISTANCE_HOLD = "HUB_DISTANCE_HOLD"
    BLADE_WAIT_READY = "BLADE_WAIT_READY"
    BLADE_BBOX_BUILD = "BLADE_BBOX_BUILD"
    BLADE_APPROACH = "BLADE_APPROACH"
    BLADE_YELLOW = "BLADE_YELLOW"
    BLADE_YELLOW_TO_RED = "BLADE_YELLOW_TO_RED"
    BLADE_RED = "BLADE_RED"
    BLADE_RED_TO_PURPLE = "BLADE_RED_TO_PURPLE"
    BLADE_PURPLE = "BLADE_PURPLE"
    BLADE_PURPLE_TO_BLUE = "BLADE_PURPLE_TO_BLUE"
    BLADE_BLUE = "BLADE_BLUE"
    BLADE_RETURN = "BLADE_RETURN"
    INSPECTION_FINISHED = "INSPECTION_FINISHED"
    INSPECTION_ERROR = "INSPECTION_ERROR"

    INSPECTION_NEXT = {
        BLADE_BBOX_BUILD: BLADE_APPROACH,
        BLADE_APPROACH: BLADE_YELLOW,
        BLADE_YELLOW: BLADE_YELLOW_TO_RED,
        BLADE_YELLOW_TO_RED: BLADE_RED,
        BLADE_RED: BLADE_RED_TO_PURPLE,
        BLADE_RED_TO_PURPLE: BLADE_PURPLE,
        BLADE_PURPLE: BLADE_PURPLE_TO_BLUE,
        BLADE_PURPLE_TO_BLUE: BLADE_BLUE,
        BLADE_BLUE: BLADE_RETURN,
    }
    BLADE_ACTIVE_STATES = frozenset(INSPECTION_NEXT) | {BLADE_RETURN}
    HUB_STATES = frozenset((
        HUB_ESTIMATION_HOLD, HUB_ALIGNMENT, HUB_DISTANCE_HOLD))

    def __init__(self, args):
        self.args = args
        self.lock = threading.RLock()
        self.rate = rospy.Rate(max(1.0, args.rate))
        self.state = self.TOWER_CLIMB
        self.state_entered = rospy.Time.now()
        self.epoch = 1
        self.current_blade_id = 1
        self.inspection_blade_count = max(
            1, min(3, int(args.inspection_blade_count)))

        self.stop_latched = False
        self.reference_valid = False
        self.current_target_id = None
        self.reached_target_id = None
        self.ever_reached_target_id = None
        self.alignment_complete = False
        self.geometry_converged = False
        self.rest_angles = None
        self.blade_id_ready = False
        self.hub_ready = False
        self.normal_ready = False
        self.directions_ready = False
        self.bri_ready = False
        self.px4_ready = False
        self.odom = None
        self.odom_receive_time = rospy.Time(0)
        self.inspection_cloud_header = None
        self.inspection_cloud_receive_time = rospy.Time(0)
        self.pending_stage_complete = None
        self.pending_fault = ""

        self.state_pub = rospy.Publisher(
            args.fsm_status_topic, String, queue_size=1, latch=True)
        self.epoch_pub = rospy.Publisher(
            args.fsm_epoch_topic, Header, queue_size=1, latch=True)
        self.blade_pub = rospy.Publisher(
            args.current_blade_topic, Int32, queue_size=1, latch=True)

        rospy.Subscriber(args.stop_topic, Bool, self._stop_cb, queue_size=1)
        rospy.Subscriber(args.stage_complete_topic, Header,
                         self._stage_complete_cb, queue_size=10)
        rospy.Subscriber(args.inspection_fault_topic, String,
                         self._fault_cb, queue_size=10)
        rospy.Subscriber(args.target_identity_topic, Header,
                         self._target_identity_cb, queue_size=1)
        rospy.Subscriber(args.target_reached_topic, Header,
                         self._target_reached_cb, queue_size=10)
        rospy.Subscriber(args.reference_valid_topic, Bool,
                         self._reference_valid_cb, queue_size=1)
        rospy.Subscriber(args.odom_topic, Odometry, self._odom_cb, queue_size=1)
        rospy.Subscriber(args.inspection_cloud_topic, PointCloud2,
                         self._inspection_cloud_cb, queue_size=1)
        rospy.Subscriber("/wtb/blade_inspection/alignment_complete", Bool,
                         self._alignment_complete_cb, queue_size=1)
        rospy.Subscriber("/wtb/blade_inspection/geometry_converged", Bool,
                         self._geometry_converged_cb, queue_size=1)
        rospy.Subscriber("/rest_angle", Float32MultiArray,
                         self._rest_angle_cb, queue_size=1)
        rospy.Subscriber("/blade_id", String, self._blade_id_cb, queue_size=1)
        rospy.Subscriber("/hub_center", PointStamped,
                         self._hub_cb, queue_size=1)
        rospy.Subscriber("/wtb/blade_inspection/oriented_rotor_normal",
                         Vector3Stamped, self._normal_cb, queue_size=1)
        rospy.Subscriber("/blade_direction", PoseArray,
                         self._directions_cb, queue_size=1)
        rospy.Subscriber("/bri_points", PoseArray,
                         self._bri_cb, queue_size=1)
        rospy.Subscriber("/wtb/blade_inspection/px4_ready", Bool,
                         self._px4_ready_cb, queue_size=1)
        self._publish_state()

    @staticmethod
    def _finite_xyz(values):
        return bool(np.all(np.isfinite(np.asarray(values, dtype=np.float64))))

    def _publish_state(self):
        self.state_pub.publish(String(data=self.state))
        epoch = Header()
        epoch.seq = int(self.epoch)
        epoch.stamp = self.state_entered
        epoch.frame_id = self.state
        self.epoch_pub.publish(epoch)
        self.blade_pub.publish(Int32(data=self.current_blade_id))

    def _transition(self, new_state, reason):
        if new_state == self.state:
            return
        old_state = self.state
        self.state = new_state
        self.state_entered = rospy.Time.now()
        self.epoch += 1
        self.pending_stage_complete = None
        self._publish_state()
        rospy.logwarn("[MISSION_FSM] %s -> %s (%s)",
                      old_state, new_state, reason)

    def _stop_cb(self, message):
        with self.lock:
            if message.data:
                self.stop_latched = True

    def _stage_complete_cb(self, message):
        with self.lock:
            self.pending_stage_complete = Header(
                seq=message.seq, stamp=message.stamp,
                frame_id=message.frame_id)

    def _fault_cb(self, message):
        text = str(message.data or "").strip()
        if text:
            with self.lock:
                self.pending_fault = text

    def _target_identity_cb(self, message):
        target_id = int(message.seq)
        if target_id <= 0 or message.stamp == rospy.Time(0):
            return
        with self.lock:
            if self.current_target_id != target_id:
                self.current_target_id = target_id

    def _target_reached_cb(self, message):
        target_id = int(message.seq)
        if target_id <= 0 or message.stamp == rospy.Time(0):
            return
        with self.lock:
            if (self.current_target_id is not None and
                    target_id != self.current_target_id):
                rospy.logwarn_throttle(
                    1.0, "[MISSION_FSM] 忽略旧目标到位ACK: %d != %d",
                    target_id, self.current_target_id)
                return
            self.reached_target_id = target_id
            self.ever_reached_target_id = target_id

    def _reference_valid_cb(self, message):
        with self.lock:
            self.reference_valid = bool(message.data)

    def _odom_cb(self, message):
        frame = str(message.header.frame_id or "").lstrip("/")
        position = message.pose.pose.position
        if not frame or not self._finite_xyz(
                (position.x, position.y, position.z)):
            return
        with self.lock:
            self.odom = message
            self.odom_receive_time = rospy.Time.now()

    def _inspection_cloud_cb(self, message):
        if not str(message.header.frame_id or "").lstrip("/"):
            return
        with self.lock:
            self.inspection_cloud_header = message.header
            self.inspection_cloud_receive_time = rospy.Time.now()

    def _alignment_complete_cb(self, message):
        with self.lock:
            self.alignment_complete = bool(message.data)

    def _geometry_converged_cb(self, message):
        with self.lock:
            self.geometry_converged = bool(message.data)

    def _rest_angle_cb(self, message):
        values = np.asarray(message.data, dtype=np.float64)
        with self.lock:
            self.rest_angles = (values.copy() if values.shape == (3,) and
                                np.all(np.isfinite(values)) else None)

    def _blade_id_cb(self, message):
        with self.lock:
            self.blade_id_ready = str(
                message.data or "").startswith("REST_ANGLE_CONVERGED")

    def _hub_cb(self, message):
        frame = str(message.header.frame_id or "").lstrip("/")
        with self.lock:
            self.hub_ready = bool(frame and self._finite_xyz((
                message.point.x, message.point.y, message.point.z)))

    def _normal_cb(self, message):
        frame = str(message.header.frame_id or "").lstrip("/")
        values = np.asarray((message.vector.x, message.vector.y,
                             message.vector.z), dtype=np.float64)
        with self.lock:
            self.normal_ready = bool(
                frame and np.all(np.isfinite(values)) and
                float(np.linalg.norm(values)) > 1.0e-6)

    def _directions_cb(self, message):
        valid = (len(message.poses) == 3 and
                 bool(str(message.header.frame_id or "").lstrip("/")))
        if valid:
            valid = all(
                self._finite_xyz((pose.position.x, pose.position.y,
                                  pose.position.z)) and
                np.linalg.norm((pose.position.x, pose.position.y,
                                pose.position.z)) > 1.0e-6
                for pose in message.poses)
        with self.lock:
            self.directions_ready = bool(valid)

    def _bri_cb(self, message):
        valid = (len(message.poses) == 3 and
                 bool(str(message.header.frame_id or "").lstrip("/")))
        if valid:
            valid = all(self._finite_xyz((
                pose.position.x, pose.position.y, pose.position.z))
                        for pose in message.poses)
        with self.lock:
            self.bri_ready = bool(valid)

    def _px4_ready_cb(self, message):
        with self.lock:
            self.px4_ready = bool(message.data)

    def _inspection_inputs_ready(self, now):
        timeout = max(0.01, float(self.args.stale_timeout))
        if self.odom is None or self.inspection_cloud_header is None:
            return False
        odom_age = (now - self.odom_receive_time).to_sec()
        cloud_age = (now - self.inspection_cloud_receive_time).to_sec()
        odom_frame = str(self.odom.header.frame_id or "").lstrip("/")
        cloud_frame = str(
            self.inspection_cloud_header.frame_id or "").lstrip("/")
        return bool(
            self.alignment_complete and self.geometry_converged and
            self.rest_angles is not None and self.blade_id_ready and
            self.hub_ready and self.normal_ready and self.directions_ready and
            self.bri_ready and self.px4_ready and
            0.0 <= odom_age <= timeout and
            0.0 <= cloud_age <= timeout and
            odom_frame and odom_frame == cloud_frame)

    def _consume_stage_completion(self, now):
        event = self.pending_stage_complete
        if event is None:
            return
        self.pending_stage_complete = None
        event_state = str(event.frame_id or "").strip()
        event_age = (now - event.stamp).to_sec()
        if (int(event.seq) != self.current_blade_id or
                event_state != self.state or
                event.stamp < self.state_entered or
                event_age < -0.1 or event_age > 2.0):
            rospy.logwarn(
                "[MISSION_FSM] 忽略不匹配的阶段完成事件: "
                "blade=%d state=%s age=%.2f",
                int(event.seq), event_state or "<empty>", event_age)
            return
        if self.state == self.BLADE_RETURN:
            if self.current_blade_id < self.inspection_blade_count:
                self.current_blade_id += 1
                self._transition(
                    self.BLADE_BBOX_BUILD, "开始下一叶片包围盒")
            else:
                self._transition(
                    self.INSPECTION_FINISHED, "全部叶片巡检完成")
            return
        next_state = self.INSPECTION_NEXT.get(self.state)
        if next_state is not None:
            self._transition(next_state, "当前叶片阶段完成")

    def _update(self, now):
        if (self.pending_fault and
                (self.state in self.BLADE_ACTIVE_STATES or
                 self.state == self.BLADE_BBOX_BUILD)):
            reason = self.pending_fault
            self.pending_fault = ""
            self._transition(self.INSPECTION_ERROR, reason)
            return

        if self.state == self.TOWER_CLIMB and self.stop_latched:
            self._transition(
                self.HUB_ESTIMATION_HOLD, "塔筒停止触发已锁存")

        if (self.state in self.HUB_STATES and self.alignment_complete and
                self.ever_reached_target_id is not None):
            self._transition(
                self.BLADE_WAIT_READY, "轮毂最终目标已到位并完成对准")
            return

        if self.state == self.HUB_ESTIMATION_HOLD:
            if self.reference_valid:
                self._transition(self.HUB_ALIGNMENT, "统一控制器已接受轮毂目标")
        elif self.state == self.HUB_ALIGNMENT:
            if not self.reference_valid:
                self._transition(
                    self.HUB_ESTIMATION_HOLD, "轮毂目标无效或超时")
            elif (self.current_target_id is not None and
                  self.reached_target_id == self.current_target_id):
                self._transition(
                    self.HUB_DISTANCE_HOLD, "统一控制器报告目标稳定到位")
        elif self.state == self.HUB_DISTANCE_HOLD:
            if not self.reference_valid:
                self._transition(
                    self.HUB_ESTIMATION_HOLD, "保持期间轮毂目标超时")
            elif (self.current_target_id is not None and
                  self.reached_target_id != self.current_target_id):
                self._transition(self.HUB_ALIGNMENT, "收到新的轮毂目标")
        elif self.state == self.BLADE_WAIT_READY:
            if self._inspection_inputs_ready(now):
                self._transition(
                    self.BLADE_BBOX_BUILD, "叶片巡检输入全部就绪")
        elif (self.state in self.BLADE_ACTIVE_STATES or
              self.state == self.BLADE_BBOX_BUILD):
            self._consume_stage_completion(now)

    def run(self):
        rospy.loginfo(
            "[MISSION_FSM] 已启动；本节点不发布任何运动控制指令")
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            with self.lock:
                self._update(now)
            self.rate.sleep()


def main():
    rospy.init_node("inspection_mission_fsm")
    InspectionMissionFSM(parse_args()).run()


if __name__ == "__main__":
    main()
