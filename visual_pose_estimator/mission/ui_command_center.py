#!/usr/bin/env python3
"""
ui_command_center.py
--------------------
Qt mission-control UI for the thesis rendezvous scenario. Runs on the ground
station / sim PC (needs a display and PyQt5), never on the robot.

Layout
  Row 1: phase buttons Off / Init / Registration / Sync / Detumble
         -> /pcd_regis_states (Int32)
  Row 2: current phase (latest /pcd_regis_states)
  Row 3: commanded omega (param target_omega_set) vs estimated omega
         (/estimation/omega, per axis +- std from the covariance)
  Row 4: range and bearing (/estimation/range_bearing)
  Row 5: mission readiness (/pcd_regis_phase_ready)
  Row 6: tracking ON / OFF buttons -> /tracking/enable (latched Bool), to
         start/stop the visual estimation without running a mission.
         During a mission trajectory_publisher_chaser also sets it on every
         phase change (phase 2 = on) -- the last publisher wins, so do not
         use these buttons while a mission is running.

Threading: one QTimer drives rclpy.spin_once() on Qt's event loop.

Sample usage
    ros2 run visual_pose_estimator ui_command_center --ros-args -p target_omega_set:=0.3
"""

import math
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Bool
from geometry_msgs.msg import TwistWithCovarianceStamped, Vector3Stamped

from PyQt5.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QPushButton, QLabel, QGroupBox
)
from PyQt5.QtCore import QTimer
from rclpy.qos import qos_profile_sensor_data
from PyQt5.QtGui import QFont

from visual_pose_estimator.utils.tracking_enable import ENABLE_TOPIC, ENABLE_QOS

PHASE_NAMES = {
    0: 'OFF',
    1: 'INITIALIZATION',
    2: 'REGISTRATION',
    3: 'SYNCHRONIZATION',
    4: 'DETUMBLE',
}

STALE_AFTER_SEC = 2.0   # age beyond which a data row is flagged stale, not just "no data yet"


def age_str(last_time):
    if last_time is None:
        return 'no data'
    age = time.monotonic() - last_time
    return f'{age:.1f}s ago' + ('  [STALE]' if age > STALE_AFTER_SEC else '')


class UiNode(Node):
    """Thin ROS2 side — owns pub/subs, hands data to the Qt widget via plain attributes."""

    def __init__(self):
        super().__init__('ui_command_center')

        self.declare_parameter('target_omega_set', 0.30)   # rad/s, e.g. from a YAML params file
        self.declare_parameter('state_topic', '/pcd_regis_states')
        self.declare_parameter('omega_topic', '/estimation/omega')
        self.declare_parameter('range_bearing_topic', '/estimation/range_bearing')
        self.declare_parameter('ready_topic', '/pcd_regis_phase_ready')

        self.target_omega_set = self.get_parameter('target_omega_set').value
        state_topic = self.get_parameter('state_topic').value
        omega_topic = self.get_parameter('omega_topic').value
        rb_topic = self.get_parameter('range_bearing_topic').value
        ready_topic = self.get_parameter('ready_topic').value

        self.pub_state = self.create_publisher(Int32, state_topic, 10)
        self.pub_enable = self.create_publisher(Bool, ENABLE_TOPIC, ENABLE_QOS)

        self.sub_state = self.create_subscription(Int32, state_topic, self._on_state, 10)
        self.sub_omega = self.create_subscription(TwistWithCovarianceStamped, omega_topic, self._on_omega, qos_profile_sensor_data)
        self.sub_rb = self.create_subscription(Vector3Stamped, rb_topic, self._on_range_bearing, 10)
        self.sub_ready = self.create_subscription(Bool, ready_topic, self._on_ready, 10)
        self.sub_enable = self.create_subscription(Bool, ENABLE_TOPIC, self._on_enable, ENABLE_QOS)

        # Latest values + reception timestamps (monotonic), read by the Qt side each tick.
        self.current_state = None
        self.state_t = None

        self.omega_xyz = None      # (x,y,z) rad/s
        self.omega_std_xyz = None  # (sx,sy,sz) from covariance diagonal
        self.omega_t = None

        self.range_m = None
        self.bearing_rad = None
        self.rb_t = None

        self.ready = None
        self.ready_t = None

        self.tracking_enabled = None

        self.get_logger().info(
            f'UI command center started | target_omega_set={self.target_omega_set} rad/s '
            f'| state_topic={state_topic} | omega_topic={omega_topic} '
            f'| range_bearing_topic={rb_topic} | ready_topic={ready_topic}')

    def send_state(self, value: int):
        msg = Int32()
        msg.data = value
        self.pub_state.publish(msg)
        self.get_logger().info(f'Commanded state -> {value} ({PHASE_NAMES.get(value, "UNKNOWN")})')

    def send_tracking_enable(self, enabled: bool):
        self.pub_enable.publish(Bool(data=enabled))
        self.get_logger().info(f'Commanded {ENABLE_TOPIC} -> {enabled}')

    def _on_enable(self, msg: Bool):
        self.tracking_enabled = msg.data

    def _on_state(self, msg: Int32):
        self.current_state = msg.data
        self.state_t = time.monotonic()

    def _on_omega(self, msg: TwistWithCovarianceStamped):
        self.omega_xyz = (msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z)
        cov = msg.twist.covariance
        # ROS Twist covariance is row-major 6x6; angular block diagonal at indices 3,4,5 -> flat idx (i*6+i)
        try:
            self.omega_std_xyz = tuple(math.sqrt(max(cov[i * 6 + i], 0.0)) for i in (3, 4, 5))
        except (IndexError, ValueError):
            self.omega_std_xyz = None
        self.omega_t = time.monotonic()

    def _on_range_bearing(self, msg: Vector3Stamped):
        self.range_m = msg.vector.x
        self.bearing_rad = msg.vector.y
        self.rb_t = time.monotonic()

    def _on_ready(self, msg: Bool):
        self.ready = msg.data
        self.ready_t = time.monotonic()


class CommandCenterWidget(QWidget):
    def __init__(self, node: UiNode):
        super().__init__()
        self.node = node
        self.setWindowTitle('Rendezvous Mission Control')
        self._build_ui()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(50)   # 20 Hz: spins ROS + refreshes labels

    def _build_ui(self):
        root = QVBoxLayout(self)

        # ── Row 1: phase buttons ──────────────────────────
        row1 = QGroupBox('Commands')
        row1_layout = QHBoxLayout()
        for value, name in PHASE_NAMES.items():
            btn = QPushButton(name)
            btn.clicked.connect(lambda _, v=value: self.node.send_state(v))
            row1_layout.addWidget(btn)
        row1.setLayout(row1_layout)
        root.addWidget(row1)

        # ── Row 2: current state ─────────────────────────
        row2 = QGroupBox('Current State')
        row2_layout = QHBoxLayout()
        self.lbl_state = QLabel('—')
        f = QFont(); f.setPointSize(16); f.setBold(True)
        self.lbl_state.setFont(f)
        self.lbl_state_age = QLabel('no data')
        row2_layout.addWidget(self.lbl_state)
        row2_layout.addStretch()
        row2_layout.addWidget(self.lbl_state_age)
        row2.setLayout(row2_layout)
        root.addWidget(row2)

        # ── Row 3: omega ──────────────────────────────────
        row3 = QGroupBox('Angular Velocity (target)')
        row3_layout = QGridLayout()
        row3_layout.addWidget(QLabel('Set (param):'), 0, 0)
        self.lbl_omega_set = QLabel('—')
        row3_layout.addWidget(self.lbl_omega_set, 0, 1)

        row3_layout.addWidget(QLabel('Estimated (x,y,z):'), 1, 0)
        self.lbl_omega_est = QLabel('—')
        row3_layout.addWidget(self.lbl_omega_est, 1, 1)

        row3_layout.addWidget(QLabel('Estimated |ω|:'), 2, 0)
        self.lbl_omega_mag = QLabel('—')
        row3_layout.addWidget(self.lbl_omega_mag, 2, 1)

        self.lbl_omega_age = QLabel('no data')
        row3_layout.addWidget(self.lbl_omega_age, 3, 1)
        row3.setLayout(row3_layout)
        root.addWidget(row3)

        # ── Row 4: range and bearing ──────────────────────
        row4 = QGroupBox('Range / Bearing (target)')
        row4_layout = QGridLayout()
        row4_layout.addWidget(QLabel('Range:'), 0, 0)
        self.lbl_range = QLabel('—')
        row4_layout.addWidget(self.lbl_range, 0, 1)
        row4_layout.addWidget(QLabel('Bearing:'), 1, 0)
        self.lbl_bearing = QLabel('—')
        row4_layout.addWidget(self.lbl_bearing, 1, 1)
        self.lbl_rb_age = QLabel('no data')
        row4_layout.addWidget(self.lbl_rb_age, 2, 1)
        row4.setLayout(row4_layout)
        root.addWidget(row4)

        # ── Row 5: readiness ──────────────────────────────
        row5 = QGroupBox('Phase Readiness')
        row5_layout = QHBoxLayout()
        self.lbl_ready = QLabel('—')
        f2 = QFont(); f2.setPointSize(16); f2.setBold(True)
        self.lbl_ready.setFont(f2)
        self.lbl_ready_age = QLabel('no data')
        row5_layout.addWidget(self.lbl_ready)
        row5_layout.addStretch()
        row5_layout.addWidget(self.lbl_ready_age)
        row5.setLayout(row5_layout)
        root.addWidget(row5)

        # ── Row 6: tracking on/off (no mission) ───────────
        row6 = QGroupBox('Visual Tracking (/tracking/enable)')
        row6_layout = QHBoxLayout()
        btn_on = QPushButton('TRACKING ON')
        btn_on.clicked.connect(lambda _: self.node.send_tracking_enable(True))
        btn_off = QPushButton('TRACKING OFF')
        btn_off.clicked.connect(lambda _: self.node.send_tracking_enable(False))
        self.lbl_tracking = QLabel('—')
        row6_layout.addWidget(btn_on)
        row6_layout.addWidget(btn_off)
        row6_layout.addStretch()
        row6_layout.addWidget(self.lbl_tracking)
        row6.setLayout(row6_layout)
        root.addWidget(row6)

        self.lbl_omega_set.setText(f'{self.node.target_omega_set:.4f} rad/s')

    def _tick(self):
        rclpy.spin_once(self.node, timeout_sec=0)

        # Row 2
        s = self.node.current_state
        self.lbl_state.setText(f'{s} — {PHASE_NAMES.get(s, "UNKNOWN")}' if s is not None else '—')
        self.lbl_state_age.setText(age_str(self.node.state_t))

        # Row 3
        if self.node.omega_xyz is not None:
            x, y, z = self.node.omega_xyz
            mag = math.sqrt(x * x + y * y + z * z)
            if self.node.omega_std_xyz is not None:
                sx, sy, sz = self.node.omega_std_xyz
                self.lbl_omega_est.setText(
                    f'({x:+.4f}±{sx:.4f}, {y:+.4f}±{sy:.4f}, {z:+.4f}±{sz:.4f}) rad/s')
            else:
                self.lbl_omega_est.setText(f'({x:+.4f}, {y:+.4f}, {z:+.4f}) rad/s')
            self.lbl_omega_mag.setText(f'{mag:.4f} rad/s')
        else:
            self.lbl_omega_est.setText('—')
            self.lbl_omega_mag.setText('—')
        self.lbl_omega_age.setText(age_str(self.node.omega_t))

        # Row 4
        if self.node.range_m is not None:
            self.lbl_range.setText(f'{self.node.range_m:.3f} m')
        else:
            self.lbl_range.setText('—')
        if self.node.bearing_rad is not None:
            self.lbl_bearing.setText(f'{math.degrees(self.node.bearing_rad):.2f}°')
        else:
            self.lbl_bearing.setText('—')
        self.lbl_rb_age.setText(age_str(self.node.rb_t))

        # Row 5
        if self.node.ready is None:
            self.lbl_ready.setText('—')
            self.lbl_ready.setStyleSheet('')
        elif self.node.ready:
            self.lbl_ready.setText('READY')
            self.lbl_ready.setStyleSheet('color: green;')
        else:
            self.lbl_ready.setText('NOT READY')
            self.lbl_ready.setStyleSheet('color: red;')
        self.lbl_ready_age.setText(age_str(self.node.ready_t))

        # Row 6
        if self.node.tracking_enabled is None:
            self.lbl_tracking.setText('— (autostart or not published)')
            self.lbl_tracking.setStyleSheet('')
        elif self.node.tracking_enabled:
            self.lbl_tracking.setText('ON')
            self.lbl_tracking.setStyleSheet('color: green;')
        else:
            self.lbl_tracking.setText('OFF')
            self.lbl_tracking.setStyleSheet('color: red;')


def main(args=None):
    rclpy.init(args=args)
    node = UiNode()

    app = QApplication(sys.argv)
    widget = CommandCenterWidget(node)
    widget.resize(520, 480)
    widget.show()

    # Qt's C++ event loop never runs Python signal handlers by itself, so
    # Ctrl+C / ros2 launch shutdown was ignored until SIGKILL. Quit instead;
    # the 20 Hz spin timer gives Python the chance to run the handler.
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())

    try:
        app.exec_()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()