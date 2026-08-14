#!/usr/bin/env python3

import argparse
import math

import rospy
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Publish XTDrone velocity commands for tower climbing. "
            "This node is intentionally topic-only and does not modify or import "
            "the existing mapping/control code."
        )
    )
    parser.add_argument("--vehicle", default="iris_0")
    parser.add_argument("--odom-topic", default="/wtb/odom")
    parser.add_argument("--control-point-topic", default="/wtb/tower_detector/control_point")
    parser.add_argument("--cloud-topic", default="/wtb/current_cloud_world")
    parser.add_argument("--vel-topic", default=None)
    parser.add_argument("--frame", choices=["auto", "enu", "flu"], default="auto")

    parser.add_argument("--rate", type=float, default=30.0)
    parser.add_argument("--ascend-speed", type=float, default=1.0)
    parser.add_argument("--distance-deadband", type=float, default=0.3)
    parser.add_argument(
        "--min-distance",
        type=float,
        default=0.0,
        help="Hard safety distance to the tower control point. Disabled when <= 0.",
    )
    parser.add_argument(
        "--surface-distance",
        type=float,
        default=15.0,
        help="Reference horizontal distance from drone to tower surface/control point, in meters.",
    )
    parser.add_argument(
        "--distance-axis",
        choices=["y", "x", "xy"],
        default="y",
        help=(
            "Axis used for tower distance regulation. Use y for the current "
            "spawn layout where the tower is offset along map Y; xy enables "
            "full radial control."
        ),
    )
    parser.add_argument(
        "--disable-x-hold",
        action="store_true",
        help="Disable ENU X position hold. By default X is held while Y regulates tower distance.",
    )
    parser.add_argument("--x-hold-kp", type=float, default=0.25)
    parser.add_argument("--x-hold-deadband", type=float, default=0.05)
    parser.add_argument("--max-x-hold-speed", type=float, default=0.25)

    parser.add_argument("--kp", type=float, default=0.35)
    parser.add_argument("--ki", type=float, default=0.0)
    parser.add_argument("--kd", type=float, default=0.08)
    parser.add_argument("--integral-limit", type=float, default=3.0)
    parser.add_argument("--max-horizontal-speed", type=float, default=0.5)
    parser.add_argument("--max-vertical-speed", type=float, default=1.0)
    parser.add_argument("--max-total-speed", type=float, default=1.2)

    parser.add_argument("--yaw-kp", type=float, default=1.2)
    parser.add_argument("--max-yaw-rate", type=float, default=0.6)
    parser.add_argument("--no-yaw-control", action="store_true")

    parser.add_argument("--cloud-stale-timeout", type=float, default=1.0)
    parser.add_argument("--cloud-distance-min-points", type=int, default=8)
    parser.add_argument("--cloud-distance-min", type=float, default=0.2)
    parser.add_argument("--cloud-distance-max", type=float, default=30.0)
    parser.add_argument(
        "--cloud-distance-band",
        type=float,
        default=0.6,
        help="Half width, in meters, of the horizontal band used for cloud distance fallback.",
    )
    parser.add_argument(
        "--cloud-distance-z-window",
        type=float,
        default=0.6,
        help="Keep cloud points within +/- this height from the current UAV altitude. Disabled when <= 0.",
    )
    parser.add_argument(
        "--cloud-sample-step",
        type=int,
        default=1,
        help="Use every Nth cloud point for fallback distance estimation.",
    )

    parser.add_argument("--target-height", type=float, default=None)
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--stale-timeout", type=float, default=1.0)
    parser.add_argument(
        "--max-control-point-losses",
        type=int,
        default=5,
        help=(
            "Stop after this many consecutive control-point stale windows. "
            "Each window is stale-timeout seconds."
        ),
    )
    parser.add_argument(
        "--allow-stale-control-point",
        action="store_true",
        help=(
            "Deprecated compatibility flag. Control-point loss now enters "
            "vertical-only climb instead of reusing stale tower XY."
        ),
    )
    parser.add_argument("--subscriber-timeout", type=float, default=5.0)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--no-zero-on-exit", action="store_true")
    return parser.parse_args()


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def normalize_xy(x, y):
    norm = math.hypot(x, y)
    if norm < 1e-6:
        return None, None, 0.0
    return x / norm, y / norm, norm


def signed_axis_unit(delta):
    distance = abs(delta)
    if distance < 1e-6:
        return None, 0.0
    return (1.0 if delta > 0.0 else -1.0), distance


def limit_xy(vx, vy, limit):
    speed = math.hypot(vx, vy)
    if speed > limit > 0.0:
        scale = limit / speed
        return vx * scale, vy * scale
    return vx, vy


def limit_xyz(vx, vy, vz, limit):
    speed = math.sqrt(vx * vx + vy * vy + vz * vz)
    if speed > limit > 0.0:
        scale = limit / speed
        return vx * scale, vy * scale, vz * scale
    return vx, vy, vz


def zero_small(value, epsilon=1e-6):
    if abs(value) < epsilon:
        return 0.0
    return value


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class PID:
    def __init__(self, kp, ki, kd, integral_limit):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = abs(integral_limit)
        self.integral = 0.0
        self.prev_error = None

    def update(self, error, dt):
        if dt <= 0.0:
            derivative = 0.0
        elif self.prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.prev_error) / dt

        self.integral += error * max(dt, 0.0)
        self.integral = clamp(self.integral, -self.integral_limit, self.integral_limit)
        self.prev_error = error
        return self.kp * error + self.ki * self.integral + self.kd * derivative


class TowerVelocityClimb:
    def __init__(self, args):
        self.args = args
        self.rate = rospy.Rate(args.rate)
        self.vel_topic = args.vel_topic or "/xtdrone/{}/cmd_vel_enu".format(args.vehicle)
        self.frame = self.resolve_frame(args.frame, self.vel_topic)

        self.odom = None
        self.odom_time = rospy.Time(0)
        self.control_point = None
        self.control_point_time = rospy.Time(0)
        self.cloud = None
        self.cloud_time = rospy.Time(0)
        self.control_loss_active = False
        self.x_ref = None
        self.last_x_hold_error = 0.0
        self.last_x_hold_velocity = 0.0
        self.last_cloud_distance_points = 0

        self.pid = PID(args.kp, args.ki, args.kd, args.integral_limit)
        self.last_update = None

        self.odom_sub = rospy.Subscriber(args.odom_topic, Odometry, self.odom_cb, queue_size=1)
        self.control_point_sub = rospy.Subscriber(
            args.control_point_topic, PointStamped, self.control_point_cb, queue_size=1
        )
        self.cloud_sub = rospy.Subscriber(args.cloud_topic, PointCloud2, self.cloud_cb, queue_size=1)
        self.vel_pub = rospy.Publisher(self.vel_topic, Twist, queue_size=1)
        if args.allow_stale_control_point:
            rospy.logwarn(
                "--allow-stale-control-point is deprecated; stale control points "
                "will use vertical-only climb and then stop after repeated losses."
            )

    @staticmethod
    def resolve_frame(frame_arg, vel_topic):
        if frame_arg != "auto":
            return frame_arg
        if vel_topic.endswith("_flu") or "/cmd_vel_flu" in vel_topic:
            return "flu"
        return "enu"

    def odom_cb(self, msg):
        self.odom = msg
        self.odom_time = rospy.Time.now()

    def control_point_cb(self, msg):
        self.control_point = msg
        self.control_point_time = rospy.Time.now()

    def cloud_cb(self, msg):
        self.cloud = msg
        self.cloud_time = rospy.Time.now()

    def wait_for_inputs(self):
        rospy.loginfo("Waiting for odom: %s", self.args.odom_topic)
        rospy.loginfo("Waiting for tower control point: %s", self.args.control_point_topic)
        rospy.loginfo("Cloud fallback topic: %s", self.args.cloud_topic)
        while not rospy.is_shutdown():
            if self.odom is not None and self.control_point is not None:
                return
            self.rate.sleep()

    def wait_for_subscriber(self):
        if self.args.subscriber_timeout <= 0.0 or self.args.dry_run:
            return
        rospy.loginfo("Waiting for velocity subscriber: %s", self.vel_topic)
        start = rospy.Time.now()
        while not rospy.is_shutdown():
            if self.vel_pub.get_num_connections() > 0:
                return
            if (rospy.Time.now() - start).to_sec() > self.args.subscriber_timeout:
                rospy.logwarn(
                    "No subscriber on %s after %.1fs; publishing anyway",
                    self.vel_topic,
                    self.args.subscriber_timeout,
                )
                return
            self.rate.sleep()

    def reference_distance(self):
        return self.args.surface_distance

    def odom_is_fresh(self, now):
        odom_age = (now - self.odom_time).to_sec()
        if odom_age > self.args.stale_timeout:
            rospy.logwarn_throttle(
                1.0,
                "Input stale: odom %.2fs; sending zero velocity",
                odom_age,
            )
            return False
        return True

    def control_point_loss_count(self, now):
        timeout = max(abs(self.args.stale_timeout), 1e-3)
        cp_age = (now - self.control_point_time).to_sec()
        if cp_age <= timeout:
            return 0, cp_age
        return int(math.floor(cp_age / timeout)), cp_age

    def zero_twist(self):
        return Twist()

    def publish_twist(self, twist):
        if self.args.dry_run:
            return
        self.vel_pub.publish(twist)

    def reset_distance_controller(self):
        self.pid.integral = 0.0
        self.pid.prev_error = None
        self.last_update = None

    def ensure_x_reference(self, px):
        if self.x_ref is None:
            self.x_ref = px
            rospy.loginfo("X hold reference initialized: x_ref=%.3f", self.x_ref)

    def x_hold_velocity(self, px):
        self.last_x_hold_error = 0.0
        self.last_x_hold_velocity = 0.0
        if self.args.disable_x_hold or self.args.distance_axis != "y":
            return 0.0

        self.ensure_x_reference(px)
        error = self.x_ref - px
        self.last_x_hold_error = error
        if abs(error) <= abs(self.args.x_hold_deadband):
            return 0.0

        speed = self.args.x_hold_kp * error
        speed = clamp(speed, -abs(self.args.max_x_hold_speed), abs(self.args.max_x_hold_speed))
        self.last_x_hold_velocity = speed
        return speed

    def output_xy_velocity(self, v_x, v_y, pose):
        if self.frame == "flu":
            yaw = yaw_from_quaternion(pose.orientation)
            cos_yaw = math.cos(yaw)
            sin_yaw = math.sin(yaw)
            return cos_yaw * v_x + sin_yaw * v_y, -sin_yaw * v_x + cos_yaw * v_y
        return v_x, v_y

    def tower_direction_and_distance(self, px, py, cp):
        if self.args.distance_axis == "xy":
            return normalize_xy(cp.x - px, cp.y - py)

        if self.args.distance_axis == "x":
            unit, distance = signed_axis_unit(cp.x - px)
            if unit is None:
                return None, None, 0.0
            return unit, 0.0, distance

        unit, distance = signed_axis_unit(cp.y - py)
        if unit is None:
            return None, None, 0.0
        return 0.0, unit, distance

    def cloud_direction_and_distance(self, now, pose):
        if self.cloud is None:
            rospy.logwarn_throttle(1.0, "Cloud fallback unavailable: waiting for %s", self.args.cloud_topic)
            return None

        cloud_timeout = self.args.cloud_stale_timeout
        if cloud_timeout <= 0.0:
            cloud_timeout = self.args.stale_timeout
        cloud_age = (now - self.cloud_time).to_sec()
        if cloud_age > cloud_timeout:
            rospy.logwarn_throttle(
                1.0,
                "Cloud fallback stale: %.2fs > %.2fs",
                cloud_age,
                cloud_timeout,
            )
            return None

        px = pose.position.x
        py = pose.position.y
        pz = pose.position.z
        cp = self.control_point.point
        ut_x, ut_y, _ = self.tower_direction_and_distance(px, py, cp)
        if ut_x is None:
            return None

        lateral_x = -ut_y
        lateral_y = ut_x
        min_forward = max(0.0, self.args.cloud_distance_min)
        max_forward = max(min_forward, self.args.cloud_distance_max)
        band = abs(self.args.cloud_distance_band)
        z_window = abs(self.args.cloud_distance_z_window)
        sample_step = max(1, self.args.cloud_sample_step)
        min_points = max(1, self.args.cloud_distance_min_points)

        distance_sum = 0.0
        accepted = 0
        seen = 0
        for point in pc2.read_points(self.cloud, field_names=("x", "y", "z"), skip_nans=True):
            seen += 1
            if seen % sample_step != 0:
                continue

            dx = point[0] - px
            dy = point[1] - py
            dz = point[2] - pz
            forward = dx * ut_x + dy * ut_y
            if forward < min_forward or forward > max_forward:
                continue

            if band > 0.0:
                lateral = abs(dx * lateral_x + dy * lateral_y)
                if lateral > band:
                    continue

            if z_window > 0.0 and abs(dz) > z_window:
                continue

            distance_sum += forward
            accepted += 1

        self.last_cloud_distance_points = accepted
        if accepted < min_points:
            rospy.logwarn_throttle(
                1.0,
                "Cloud fallback points too few: %d < %d",
                accepted,
                min_points,
            )
            return None

        return ut_x, ut_y, distance_sum / accepted

    def make_vertical_only_command(self):
        pose = self.odom.pose.pose if self.odom is not None else None
        v_x = self.x_hold_velocity(pose.position.x) if pose is not None else 0.0
        v_y = 0.0

        vz_limit = abs(self.args.max_vertical_speed)
        ascend_speed = clamp(abs(self.args.ascend_speed), 0.0, vz_limit)
        if self.args.max_total_speed > 0.0:
            ascend_speed = min(ascend_speed, abs(self.args.max_total_speed))
            v_x, v_y, ascend_speed = limit_xyz(v_x, v_y, ascend_speed, self.args.max_total_speed)

        out_x, out_y = self.output_xy_velocity(v_x, v_y, pose) if pose is not None else (v_x, v_y)

        twist = Twist()
        twist.linear.x = zero_small(out_x)
        twist.linear.y = zero_small(out_y)
        twist.linear.z = ascend_speed
        return twist

    def make_command_from_direction_distance(self, now, pose, ut_x, ut_y, distance):
        if ut_x is None:
            rospy.logwarn_throttle(1.0, "Drone is too close to tower control point projection")
            return self.zero_twist(), 0.0, 0.0, 0.0

        px = pose.position.x
        ref_distance = self.reference_distance()
        error = ref_distance - distance
        if self.last_update is None:
            dt = 0.0
        else:
            dt = (now - self.last_update).to_sec()
        self.last_update = now

        if abs(error) <= abs(self.args.distance_deadband):
            pid_output = 0.0
        else:
            pid_output = self.pid.update(error, dt)

        too_close = self.args.min_distance > 0.0 and distance <= self.args.min_distance
        if too_close:
            pid_output = max(abs(pid_output), self.args.max_horizontal_speed)

        vh_x = pid_output * (-ut_x)
        vh_y = pid_output * (-ut_y)
        vh_x, vh_y = limit_xy(vh_x, vh_y, self.args.max_horizontal_speed)
        vh_x += self.x_hold_velocity(px)
        vh_x, vh_y = limit_xy(vh_x, vh_y, self.args.max_horizontal_speed)
        vh_x = zero_small(vh_x)
        vh_y = zero_small(vh_y)

        vz_limit = abs(self.args.max_vertical_speed)
        ascend_speed = clamp(abs(self.args.ascend_speed), 0.0, vz_limit)
        v_x = vh_x
        v_y = vh_y
        v_z = 0.0 if too_close else ascend_speed
        v_x, v_y, v_z = limit_xyz(v_x, v_y, v_z, self.args.max_total_speed)
        v_x = zero_small(v_x)
        v_y = zero_small(v_y)
        v_z = zero_small(v_z)

        yaw_rate = 0.0
        if not self.args.no_yaw_control:
            yaw = yaw_from_quaternion(pose.orientation)
            target_yaw = math.atan2(ut_y, ut_x)
            yaw_error = wrap_angle(target_yaw - yaw)
            yaw_rate = clamp(
                self.args.yaw_kp * yaw_error,
                -abs(self.args.max_yaw_rate),
                abs(self.args.max_yaw_rate),
            )

        out_x, out_y = self.output_xy_velocity(v_x, v_y, pose)
        out_x = zero_small(out_x)
        out_y = zero_small(out_y)
        yaw_rate = zero_small(yaw_rate)

        twist = Twist()
        twist.linear.x = out_x
        twist.linear.y = out_y
        twist.linear.z = v_z
        twist.angular.z = yaw_rate
        return twist, distance, ref_distance, error

    def make_command(self, now):
        pose = self.odom.pose.pose
        px = pose.position.x
        py = pose.position.y
        cp = self.control_point.point

        ut_x, ut_y, distance = self.tower_direction_and_distance(px, py, cp)
        return self.make_command_from_direction_distance(now, pose, ut_x, ut_y, distance)

    def make_cloud_distance_command(self, now):
        pose = self.odom.pose.pose
        estimate = self.cloud_direction_and_distance(now, pose)
        if estimate is None:
            return None
        ut_x, ut_y, distance = estimate
        return self.make_command_from_direction_distance(now, pose, ut_x, ut_y, distance)

    def publish_zero_burst(self):
        if self.args.no_zero_on_exit or self.args.dry_run:
            return
        zero = self.zero_twist()
        for _ in range(10):
            self.vel_pub.publish(zero)
            rospy.sleep(0.03)

    def run(self):
        rospy.loginfo(
            "Tower velocity climb output: %s (%s frame, distance_axis=%s, x_hold=%s)",
            self.vel_topic,
            self.frame,
            self.args.distance_axis,
            "off" if self.args.disable_x_hold else "on",
        )
        self.wait_for_inputs()
        if self.odom is not None:
            self.ensure_x_reference(self.odom.pose.pose.position.x)
        self.wait_for_subscriber()

        start = rospy.Time.now()
        try:
            while not rospy.is_shutdown():
                now = rospy.Time.now()
                if self.args.duration > 0.0 and (now - start).to_sec() >= self.args.duration:
                    rospy.loginfo("Duration reached; sending zero velocity and exiting")
                    break

                if self.args.target_height is not None and self.odom is not None:
                    if self.odom.pose.pose.position.z >= self.args.target_height:
                        rospy.loginfo("Target height %.2f reached; sending zero velocity and exiting",
                                      self.args.target_height)
                        break

                if not self.odom_is_fresh(now):
                    self.publish_twist(self.zero_twist())
                    self.rate.sleep()
                    continue

                loss_count, cp_age = self.control_point_loss_count(now)
                if loss_count > 0:
                    max_losses = max(1, self.args.max_control_point_losses)
                    if loss_count > max_losses:
                        rospy.loginfo(
                            "Control point stale %.2fs (%d/%d losses); stopping climb",
                            cp_age,
                            loss_count,
                            max_losses,
                        )
                        break

                    if not self.control_loss_active:
                        rospy.logwarn(
                            "Control point stale %.2fs; using cloud mean distance PID "
                            "for up to %d stale windows",
                            cp_age,
                            max_losses,
                        )
                    self.control_loss_active = True

                    command = self.make_cloud_distance_command(now)
                    if command is None:
                        self.reset_distance_controller()
                        twist = self.make_vertical_only_command()
                        self.publish_twist(twist)
                        rospy.loginfo_throttle(
                            0.5,
                            "tower vel %s: control_point_lost=%d/%d cloud_fallback=unavailable vx=%.2f vy=%.2f vz=%.2f yaw_rate=0.00 x_err=%.2f",
                            self.frame,
                            loss_count,
                            max_losses,
                            twist.linear.x,
                            twist.linear.y,
                            twist.linear.z,
                            self.last_x_hold_error,
                        )
                    else:
                        twist, distance, ref_distance, error = command
                        self.publish_twist(twist)
                        rospy.loginfo_throttle(
                            0.5,
                            "tower vel %s axis=%s cloud_fallback=%d/%d points=%d: vx=%.2f vy=%.2f vz=%.2f yaw_rate=%.2f cloud_dist=%.2f surface_ref=%.2f err=%.2f x_err=%.2f x_hold_v=%.2f",
                            self.frame,
                            self.args.distance_axis,
                            loss_count,
                            max_losses,
                            self.last_cloud_distance_points,
                            twist.linear.x,
                            twist.linear.y,
                            twist.linear.z,
                            twist.angular.z,
                            distance,
                            ref_distance,
                            error,
                            self.last_x_hold_error,
                            self.last_x_hold_velocity,
                        )
                    self.rate.sleep()
                    continue

                if self.control_loss_active:
                    rospy.loginfo("Control point recovered; resuming radial distance control")
                    self.control_loss_active = False
                    self.reset_distance_controller()

                twist, distance, ref_distance, error = self.make_command(now)
                self.publish_twist(twist)
                rospy.loginfo_throttle(
                    0.5,
                    "tower vel %s axis=%s: vx=%.2f vy=%.2f vz=%.2f yaw_rate=%.2f surface_dist=%.2f surface_ref=%.2f err=%.2f x_err=%.2f x_hold_v=%.2f",
                    self.frame,
                    self.args.distance_axis,
                    twist.linear.x,
                    twist.linear.y,
                    twist.linear.z,
                    twist.angular.z,
                    distance,
                    ref_distance,
                    error,
                    self.last_x_hold_error,
                    self.last_x_hold_velocity,
                )
                self.rate.sleep()
        finally:
            self.publish_zero_burst()


def main():
    args = parse_args()
    rospy.init_node("tower_velocity_climb")
    TowerVelocityClimb(args).run()


if __name__ == "__main__":
    main()
