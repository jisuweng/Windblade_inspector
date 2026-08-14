#!/usr/bin/env python3
"""Set and physically lock the Gazebo wind-turbine rotor at a requested angle."""

import argparse
import math
import sys
import threading
import time

import rospy
from gazebo_msgs.msg import ODEJointProperties
from gazebo_msgs.srv import SetJointProperties
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


JOINT_NAME = "fans_joint"
MODEL_NAME = "wind_generator"
COMMAND_TOPIC = "/fans_controller/command"
JOINT_STATE_TOPIC = "/joint_states"
SET_PROPERTIES_SERVICE = "/gazebo/set_joint_properties"

BRAKE_ERP = 0.8
BRAKE_DAMPING = 100000.0
BRAKE_FMAX = 1000000.0
RELEASE_LOWER_RAD = -10000.0
RELEASE_UPPER_RAD = 10000.0


def angular_error_radians(actual, target):
    """Return the shortest signed error for a continuous revolute joint."""
    return math.atan2(math.sin(actual - target), math.cos(actual - target))


class FanAngleSetter:
    def __init__(self, args):
        self.args = args
        self._lock = threading.Lock()
        self._actual_angle = None
        self._actual_received_at = 0.0
        self.publisher = rospy.Publisher(
            args.command_topic, JointTrajectory, queue_size=1, latch=True)
        self.subscriber = rospy.Subscriber(
            args.joint_state_topic, JointState, self._joint_state_callback,
            queue_size=10)

    def _joint_state_callback(self, message):
        try:
            index = message.name.index(self.args.joint_name)
        except ValueError:
            return
        if index >= len(message.position):
            return
        angle = float(message.position[index])
        if not math.isfinite(angle):
            return
        with self._lock:
            self._actual_angle = angle
            self._actual_received_at = time.monotonic()

    def _actual(self):
        with self._lock:
            return self._actual_angle, self._actual_received_at

    def _properties(self, lower, upper, damping, fmax):
        properties = ODEJointProperties()
        properties.damping = [float(damping)]
        properties.hiStop = [float(upper)]
        properties.loStop = [float(lower)]
        properties.erp = [BRAKE_ERP]
        properties.cfm = [0.0]
        properties.stop_erp = [BRAKE_ERP]
        properties.stop_cfm = [0.0]
        properties.fudge_factor = [0.0]
        properties.fmax = [float(fmax)]
        properties.vel = [0.0]
        return properties

    def _set_brake(self, lower, upper, damping, fmax):
        rospy.wait_for_service(self.args.set_properties_service,
                               timeout=self.args.service_timeout)
        service = rospy.ServiceProxy(
            self.args.set_properties_service, SetJointProperties)
        properties = self._properties(lower, upper, damping, fmax)
        errors = []
        for joint_name in (
                self.args.joint_name,
                "%s::%s" % (self.args.model_name, self.args.joint_name)):
            try:
                response = service(joint_name, properties)
            except rospy.ServiceException as error:
                errors.append("%s: %s" % (joint_name, error))
                continue
            if response.success:
                return joint_name
            errors.append("%s: %s" % (joint_name, response.status_message))
        raise RuntimeError("Gazebo joint property update failed: %s" % "; ".join(errors))

    def _wait_for_controller(self, deadline):
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self.publisher.get_num_connections() > 0:
                return
            time.sleep(0.05)
        raise RuntimeError("no subscriber on %s" % self.args.command_topic)

    def _publish_target(self, target_rad):
        trajectory = JointTrajectory()
        trajectory.header.stamp = rospy.Time(0)
        trajectory.joint_names = [self.args.joint_name]
        point = JointTrajectoryPoint()
        point.positions = [target_rad]
        point.velocities = [0.0]
        point.time_from_start = rospy.Duration.from_sec(self.args.duration)
        trajectory.points = [point]
        self.publisher.publish(trajectory)

    def _wait_stable(self, target_rad, deadline, required_samples):
        tolerance_rad = math.radians(self.args.tolerance_deg)
        stable = 0
        last_observation_time = None
        last_error = float("nan")
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            actual, received_at = self._actual()
            if actual is None or received_at == last_observation_time:
                time.sleep(0.02)
                continue
            last_observation_time = received_at
            last_error = angular_error_radians(actual, target_rad)
            if abs(last_error) <= tolerance_rad:
                stable += 1
                if stable >= required_samples:
                    return actual
            else:
                stable = 0
            time.sleep(0.01)
        raise RuntimeError(
            "joint did not settle: last_error=%.3f deg, required=%d samples" %
            (math.degrees(last_error), required_samples))

    def run(self):
        target_rad = math.radians(self.args.angle)
        deadline = time.monotonic() + self.args.timeout
        self._wait_for_controller(deadline)

        released_name = self._set_brake(
            RELEASE_LOWER_RAD, RELEASE_UPPER_RAD, 0.0, 0.0)
        rospy.loginfo("Released Gazebo brake on %s", released_name)

        self._publish_target(target_rad)
        # Match the proven GUI workflow: the simulated rotor is strongly
        # gravity-loaded and may oscillate around the trajectory target until
        # Gazebo's physical stop is applied.  Waiting for a pre-lock steady
        # state can therefore time out even though the controller accepted the
        # target.  Let the requested trajectory duration elapse, then lock the
        # exact target and verify the post-lock joint state.
        motion_deadline = min(deadline, time.monotonic() + self.args.duration + 0.25)
        while not rospy.is_shutdown() and time.monotonic() < motion_deadline:
            time.sleep(0.02)

        locked_name = self._set_brake(
            target_rad, target_rad, BRAKE_DAMPING, BRAKE_FMAX)
        actual = self._wait_stable(
            target_rad, deadline, self.args.lock_verify_samples)
        rospy.loginfo(
            "ANGLE_READY target=%.3f actual=%.3f joint=%s",
            self.args.angle, math.degrees(actual), locked_name)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--angle", type=float, required=True,
                        help="Requested stop angle in degrees.")
    parser.add_argument("--duration", type=float, default=1.0,
                        help="Trajectory motion time in seconds.")
    parser.add_argument("--timeout", type=float, default=12.0)
    parser.add_argument("--service-timeout", type=float, default=5.0)
    parser.add_argument("--tolerance-deg", type=float, default=0.30)
    parser.add_argument("--stable-samples", type=int, default=10)
    parser.add_argument("--lock-verify-samples", type=int, default=5)
    parser.add_argument("--joint-name", default=JOINT_NAME)
    parser.add_argument("--model-name", default=MODEL_NAME)
    parser.add_argument("--command-topic", default=COMMAND_TOPIC)
    parser.add_argument("--joint-state-topic", default=JOINT_STATE_TOPIC)
    parser.add_argument("--set-properties-service", default=SET_PROPERTIES_SERVICE)
    args = parser.parse_args()
    if args.duration <= 0.0 or args.timeout <= 0.0:
        parser.error("--duration and --timeout must be positive")
    if args.tolerance_deg <= 0.0:
        parser.error("--tolerance-deg must be positive")
    if args.stable_samples < 1 or args.lock_verify_samples < 1:
        parser.error("stable sample counts must be positive")
    return args


def main():
    args = parse_args()
    rospy.init_node("windblade_set_fan_angle", anonymous=True)
    try:
        FanAngleSetter(args).run()
    except (RuntimeError, rospy.ROSException, rospy.ROSInterruptException) as error:
        rospy.logerr("ANGLE_FAILED angle=%.3f reason=%s", args.angle, error)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
