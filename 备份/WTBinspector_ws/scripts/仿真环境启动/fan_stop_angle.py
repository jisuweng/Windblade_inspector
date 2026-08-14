#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""风机叶片角度Qt控制界面（ROS Noetic）。"""

import math
import sys

import rospy
from gazebo_msgs.msg import ODEJointProperties
from gazebo_msgs.srv import SetJointProperties
from PyQt5 import QtCore, QtWidgets
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


# 所有界面与运动参数集中放在文件开头，便于现场调整。
JOINT_NAME = "fans_joint"
COMMAND_TOPIC = "/fans_controller/command"
JOINT_STATE_TOPIC = "/joint_states"
MIN_ANGLE_DEG = -3600.0
MAX_ANGLE_DEG = 3600.0
DEFAULT_MOVE_TIME_SEC = 1.0
SLIDER_SCALE = 10                  # 滑块分辨率：0.1度
WINDOW_REFRESH_MS = 200

# ``stop_fans.py`` uses these same Gazebo joint limits as a hard brake.  A
# trajectory controller cannot move a joint while its lower and upper limits
# are equal, so a requested stop angle must first release a previous brake.
GAZEBO_SET_JOINT_PROPERTIES_SERVICE = "/gazebo/set_joint_properties"
MODEL_NAME = "wind_generator"
BRAKE_ERP = 0.8
BRAKE_DAMPING = 100000.0
BRAKE_FMAX = 1000000.0
RELEASE_LOWER_RAD = -10000.0
RELEASE_UPPER_RAD = 10000.0


class JointStateBridge(QtCore.QObject):
    """将ROS回调线程中的数据安全地转发到Qt主线程。"""

    angle_received = QtCore.pyqtSignal(float)


class FanAngleWindow(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.bridge = JointStateBridge()
        self.bridge.angle_received.connect(self._show_actual_angle)
        self.actual_angle_deg = None
        self.stop_request_id = 0

        self.publisher = rospy.Publisher(
            COMMAND_TOPIC, JointTrajectory, queue_size=1)
        self.subscriber = rospy.Subscriber(
            JOINT_STATE_TOPIC, JointState, self._joint_state_callback,
            queue_size=1)

        self._build_ui()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._refresh_status)
        self.timer.start(WINDOW_REFRESH_MS)

    def _build_ui(self):
        self.setWindowTitle("风机叶片角度控制")
        self.resize(620, 330)

        title = QtWidgets.QLabel("风机叶片角度设置")
        title.setAlignment(QtCore.Qt.AlignCenter)
        title.setStyleSheet("font-size: 22px; font-weight: bold;")

        note = QtWidgets.QLabel(
            "角度基准：0° = 模型加载时的初始竖直叶片位置")
        note.setAlignment(QtCore.Qt.AlignCenter)

        self.actual_label = QtWidgets.QLabel("实际角度：等待 /joint_states …")
        self.actual_label.setStyleSheet("font-size: 18px; color: #1565c0;")

        target_label = QtWidgets.QLabel("目标角度（度）：")
        self.angle_spin = QtWidgets.QDoubleSpinBox()
        self.angle_spin.setRange(MIN_ANGLE_DEG, MAX_ANGLE_DEG)
        self.angle_spin.setDecimals(1)
        self.angle_spin.setSingleStep(1.0)
        self.angle_spin.setSuffix(" °")
        self.angle_spin.setValue(0.0)

        self.angle_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.angle_slider.setRange(
            int(MIN_ANGLE_DEG * SLIDER_SCALE),
            int(MAX_ANGLE_DEG * SLIDER_SCALE))
        self.angle_slider.setValue(0)
        self.angle_spin.valueChanged.connect(self._spin_to_slider)
        self.angle_slider.valueChanged.connect(self._slider_to_spin)

        duration_label = QtWidgets.QLabel("到位时间：")
        self.duration_spin = QtWidgets.QDoubleSpinBox()
        self.duration_spin.setRange(0.1, 60.0)
        self.duration_spin.setDecimals(1)
        self.duration_spin.setSuffix(" s")
        self.duration_spin.setValue(DEFAULT_MOVE_TIME_SEC)

        presets = QtWidgets.QHBoxLayout()
        for angle in (0, 30, 60, 90, 120, 180, 240, 270):
            button = QtWidgets.QPushButton("%d°" % angle)
            button.clicked.connect(
                lambda checked=False, value=angle:
                self.angle_spin.setValue(float(value)))
            presets.addWidget(button)

        self.send_button = QtWidgets.QPushButton("发送叶片角度")
        self.send_button.setMinimumHeight(44)
        self.send_button.setStyleSheet(
            "font-size: 18px; font-weight: bold; color: white; "
            "background-color: #2e7d32;")
        self.send_button.clicked.connect(self._send_angle)

        self.status_label = QtWidgets.QLabel("正在检查控制器连接 …")

        target_row = QtWidgets.QHBoxLayout()
        target_row.addWidget(target_label)
        target_row.addWidget(self.angle_spin, 1)
        target_row.addSpacing(20)
        target_row.addWidget(duration_label)
        target_row.addWidget(self.duration_spin)

        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(title)
        layout.addWidget(note)
        layout.addSpacing(8)
        layout.addWidget(self.actual_label)
        layout.addLayout(target_row)
        layout.addWidget(self.angle_slider)
        layout.addLayout(presets)
        layout.addWidget(self.send_button)
        layout.addWidget(self.status_label)

    def _spin_to_slider(self, angle_deg):
        slider_value = int(round(angle_deg * SLIDER_SCALE))
        if self.angle_slider.value() != slider_value:
            self.angle_slider.setValue(slider_value)

    def _slider_to_spin(self, slider_value):
        angle_deg = float(slider_value) / SLIDER_SCALE
        if abs(self.angle_spin.value() - angle_deg) > 1e-6:
            self.angle_spin.setValue(angle_deg)

    def _joint_state_callback(self, message):
        try:
            index = message.name.index(JOINT_NAME)
        except ValueError:
            return
        if index >= len(message.position):
            return
        self.bridge.angle_received.emit(
            math.degrees(message.position[index]))

    @QtCore.pyqtSlot(float)
    def _show_actual_angle(self, angle_deg):
        self.actual_angle_deg = angle_deg
        self.actual_label.setText("实际角度：%.2f°" % angle_deg)

    def _send_angle(self):
        if self.publisher.get_num_connections() == 0:
            self.status_label.setText(
                "发送失败：/fans_controller/command 当前没有订阅者")
            self.status_label.setStyleSheet("color: #c62828;")
            return

        angle_deg = self.angle_spin.value()
        duration_sec = self.duration_spin.value()
        target_rad = math.radians(angle_deg)

        # A prior call to stop_fans.py may have left the joint hard-locked at
        # its old position.  Release it before asking ros_control to move.
        if not self._set_gazebo_brake(
                RELEASE_LOWER_RAD, RELEASE_UPPER_RAD, 0.0, 0.0):
            rospy.logwarn(
                "Could not release Gazebo brake; sending trajectory anyway")

        trajectory = JointTrajectory()
        # Time zero asks JointTrajectoryController to start immediately.  It
        # also works reliably when /use_sim_time is enabled before /clock has
        # published its first message.
        trajectory.header.stamp = rospy.Time(0)
        trajectory.joint_names = [JOINT_NAME]

        point = JointTrajectoryPoint()
        point.positions = [target_rad]
        point.velocities = [0.0]
        point.time_from_start = rospy.Duration.from_sec(duration_sec)
        trajectory.points = [point]
        self.publisher.publish(trajectory)

        self.stop_request_id += 1
        request_id = self.stop_request_id
        QtCore.QTimer.singleShot(
            int((duration_sec + 0.1) * 1000),
            lambda: self._lock_at_target(request_id, target_rad, angle_deg))

        self.status_label.setText(
            "正在转到 %.1f°，将在 %.1f s 后锁定停机" %
            (angle_deg, duration_sec))
        self.status_label.setStyleSheet("color: #2e7d32;")
        rospy.loginfo("Set %s target to %.3f deg in %.2f s",
                      JOINT_NAME, angle_deg, duration_sec)

    def _set_gazebo_brake(self, lower, upper, damping, fmax):
        """Set Gazebo's physical joint limits; return False when unavailable."""
        try:
            rospy.wait_for_service(
                GAZEBO_SET_JOINT_PROPERTIES_SERVICE, timeout=0.5)
            set_properties = rospy.ServiceProxy(
                GAZEBO_SET_JOINT_PROPERTIES_SERVICE, SetJointProperties)
            properties = ODEJointProperties()
            properties.damping = [damping]
            properties.hiStop = [upper]
            properties.loStop = [lower]
            properties.erp = [BRAKE_ERP]
            properties.cfm = [0.0]
            properties.stop_erp = [BRAKE_ERP]
            properties.stop_cfm = [0.0]
            properties.fudge_factor = [0.0]
            properties.fmax = [fmax]
            properties.vel = [0.0]

            # gazebo_ros_control may expose either spelling depending on the
            # Gazebo/ROS version.  Match stop_fans.py and try both.
            for joint_name in (JOINT_NAME, "%s::%s" % (MODEL_NAME, JOINT_NAME)):
                response = set_properties(joint_name, properties)
                if response.success:
                    return True
        except (rospy.ROSException, rospy.ServiceException) as exc:
            rospy.logwarn("Gazebo brake service unavailable: %s", exc)
        return False

    def _lock_at_target(self, request_id, target_rad, target_deg):
        """Hard-lock only the most recently requested stop position."""
        if request_id != self.stop_request_id or rospy.is_shutdown():
            return
        if self._set_gazebo_brake(
                target_rad, target_rad, BRAKE_DAMPING, BRAKE_FMAX):
            self.status_label.setText("已停机并锁定在 %.1f°" % target_deg)
            self.status_label.setStyleSheet("color: #2e7d32;")
            rospy.loginfo("Locked %s at %.3f deg", JOINT_NAME, target_deg)
        else:
            self.status_label.setText(
                "已发送 %.1f°，但 Gazebo 锁定失败（控制器仍在保持目标）" %
                target_deg)
            self.status_label.setStyleSheet("color: #ef6c00;")

    def _refresh_status(self):
        if rospy.is_shutdown():
            self.close()
            return
        connected = self.publisher.get_num_connections() > 0
        self.send_button.setEnabled(connected)
        if not connected:
            self.status_label.setText(
                "控制器未连接：请先启动 fans_controller")
            self.status_label.setStyleSheet("color: #ef6c00;")


def main():
    rospy.init_node("fan_angle_gui", disable_signals=True)
    application = QtWidgets.QApplication(sys.argv)
    application.setApplicationName("Fan Angle GUI")
    window = FanAngleWindow()
    window.show()
    exit_code = application.exec_()
    rospy.signal_shutdown("Qt window closed")
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
