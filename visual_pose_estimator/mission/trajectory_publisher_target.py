#!/usr/bin/env python3
"""
trajectory_publisher_target.py
------------------------------
Target half of the thesis mission: setpoints for the target's mpc_spacecraft.
Depends only on its own config and /pcd_regis_states (no estimates). On
hardware this runs on the TARGET robot (mission_launch.py run_target:=true).

Phases (/pcd_regis_states)
  0 OFF          : publish nothing.
  1 INIT / 2 REG : hold at target_init_position; rotation sequenced
                   MOVING (rate 0, until arrived) -> HOLD_STATIONARY (pause)
                   -> ROTATING (target_omega_set). In phase 1 publishes its
                   readiness on target_ready_topic (/estimation/target_ready_internal),
                   which trajectory_publisher_chaser combines into /pcd_regis_phase_ready.
  3 SYNC         : keeps rotating at the reached rate.
  4 DETUMBLE     : switches to target_omega_phase4 (fresh reference at the
                   transition, so no attitude jump).

Setpoints: /{target_namespace}/px4_mpc/setpoint_pose (nav_msgs/Odometry, map/ENU).
Status:    sub_phase_topic (/estimation/target_sub_phase, String, every tick):
           OFF | MOVING | HOLD_STATIONARY | ROTATING. Lets scripts (omega_sweep)
           start recording once the target holds still, and marks the spin start.

Sample usage
    ros2 run visual_pose_estimator trajectory_publisher_target --ros-args \\
        -p target_omega_set:=0.3 -p target_omega_phase4:=0.0 -p setpoint_hz:=5.0
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, Bool, String
from px4_msgs.msg import VehicleOdometry
from rclpy.qos import qos_profile_sensor_data


class MathUtils:
    """Quaternion helpers ([x, y, z, w]); duplicated in trajectory_publisher_chaser.py."""
    @staticmethod
    def quat_multiply(q1, q2):
        """Hamilton product q1 ⊗ q2, both [x,y,z,w]."""
        x1, y1, z1, w1 = q1
        x2, y2, z2, w2 = q2
        return [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ]

    @staticmethod
    def exp_quat(axis_unit: np.ndarray, angle: float):
        half = angle / 2.0
        s = math.sin(half)
        return [float(axis_unit[0] * s), float(axis_unit[1] * s), float(axis_unit[2] * s), float(math.cos(half))]

    @staticmethod
    def normalize_quat(q):
        n = math.sqrt(sum(c * c for c in q))
        return [c / n for c in q] if n > 1e-12 else [0.0, 0.0, 0.0, 1.0]


class TargetTrajectoryNode(Node):
    def __init__(self):
        super().__init__('trajectory_publisher_target')

        # ── Parameters ──────────────────────────────────────
        self.declare_parameter('target_namespace', 'pop')
        self.declare_parameter('target_init_position', [1.5, 0.0, 0.0])
        self.declare_parameter('target_init_yaw', 0.0)
        self.declare_parameter('target_ready_pos_tolerance', 0.1)
        self.declare_parameter('target_ready_vel_tolerance', 0.35)
        self.declare_parameter('target_ready_hold_sec', 5.0)
        self.declare_parameter('target_pre_rotation_hold_sec', 5.0)
        self.declare_parameter('state_topic', '/pcd_regis_states')
        self.declare_parameter('target_ready_topic', '/estimation/target_ready_internal')
        self.declare_parameter('sub_phase_topic', '/estimation/target_sub_phase')
        self.declare_parameter('target_spin_axis', [0.0, 0.0, 1.0])
        self.declare_parameter('target_omega_set', 0.1)
        self.declare_parameter('target_omega_phase4', 0.02)
        self.declare_parameter('setpoint_hz', 10.0)

        self.target_ns = self.get_parameter('target_namespace').value
        self.TARGET_INIT_POS = list(self.get_parameter('target_init_position').value)
        self.TARGET_INIT_YAW = self.get_parameter('target_init_yaw').value
        self.TARGET_READY_POS_TOL = self.get_parameter('target_ready_pos_tolerance').value
        self.TARGET_READY_VEL_TOL = self.get_parameter('target_ready_vel_tolerance').value
        self.TARGET_READY_HOLD_SEC = self.get_parameter('target_ready_hold_sec').value
        self.TARGET_PRE_ROTATION_HOLD_SEC = self.get_parameter('target_pre_rotation_hold_sec').value
        state_topic = self.get_parameter('state_topic').value
        target_ready_topic = self.get_parameter('target_ready_topic').value
        sub_phase_topic = self.get_parameter('sub_phase_topic').value
        axis = self.get_parameter('target_spin_axis').value
        self.target_spin_axis = np.array(axis, dtype=float)
        self.target_spin_axis /= np.linalg.norm(self.target_spin_axis)
        self.OMEGA_SET = self.get_parameter('target_omega_set').value
        self.OMEGA_P4 = self.get_parameter('target_omega_phase4').value
        setpoint_hz = self.get_parameter('setpoint_hz').value

        # ── State ───────────────────────────────────────────
        self.phase = 0
        self._prev_phase = 0

        self.target_pos = None   # arrival checking ONLY, not the setpoint source
        self.target_vel = None
        self._target_arrival_settled_since = None
        self.target_ready = False

        self.target_hold_pos = None
        self.target_ref_q = None
        self.target_ref_t = None
        self.target_ref_rate = 0.0

        self.target_sub_phase = None   # MOVING -> HOLD_STATIONARY -> ROTATING
        self.target_sub_phase_t0 = None

        # ── Publishers ──────────────────────────────────────
        self.pub_target = self.create_publisher(Odometry, f'/{self.target_ns}/px4_mpc/setpoint_pose', 10)
        self.pub_target_ready = self.create_publisher(Bool, target_ready_topic, 10)
        self.pub_sub_phase = self.create_publisher(String, sub_phase_topic, 10)

        # ── Subscriptions ───────────────────────────────────
        self.sub_state = self.create_subscription(Int32, state_topic, self._on_state, 10)
        self.sub_target_pos = self.create_subscription(
            VehicleOdometry, f'/{self.target_ns}/fmu/out/vehicle_odometry',
            self._on_target_pos, qos_profile_sensor_data)

        self.timer = self.create_timer(1.0 / setpoint_hz, self._tick)

        self.get_logger().info(
            f'trajectory_publisher_target started | target_ns={self.target_ns} '
            f'| omega_set={self.OMEGA_SET} omega_phase4={self.OMEGA_P4} '
            f'| target_ready_topic={target_ready_topic}')

    # ─────────────────────────────────────────────────────────
    def _now(self) -> float:
        t = self.get_clock().now().to_msg()
        return t.sec + t.nanosec * 1e-9

    def _on_target_pos(self, msg: VehicleOdometry):
        # PX4 NED -> ENU (pose_frame / velocity_frame 1 = NED on both robots and in sim)
        p, v = msg.position, msg.velocity
        self.target_pos = [float(p[1]), float(p[0]), -float(p[2])]
        self.target_vel = [float(v[1]), float(v[0]), -float(v[2])]

    def _on_state(self, msg: Int32):
        new_phase = msg.data
        if new_phase != self.phase:
            self._prev_phase = self.phase
            self.phase = new_phase
            self._on_phase_entry(new_phase)

    def _on_phase_entry(self, phase: int):
        self.get_logger().info(f'Phase transition: {self._prev_phase} -> {phase}')

        if self._prev_phase == 1 and phase != 1:
            self._target_arrival_settled_since = None
            self.target_ready = False
            ready_msg = Bool()
            ready_msg.data = False
            self.pub_target_ready.publish(ready_msg)

        if phase == 0:
            self.target_hold_pos = None
            self.target_sub_phase = None
            self.target_ready = False
            return

        if phase in (1, 2) and self.target_hold_pos is None:
            q_target_init = MathUtils.exp_quat(np.array([0.0, 0.0, 1.0]), self.TARGET_INIT_YAW)
            self.target_hold_pos = list(self.TARGET_INIT_POS)
            self.target_ref_q = q_target_init
            self.target_ref_t = self._now()
            self.target_ref_rate = 0.0
            self.target_sub_phase = 'MOVING'
            self.target_sub_phase_t0 = self._now()
            self._target_arrival_settled_since = None
            self.target_ready = False
            self.get_logger().info(
                f'Target commanded to init position: {self.TARGET_INIT_POS}, '
                f'yaw={self.TARGET_INIT_YAW} rad — holding rotation until arrival confirmed.')

        if phase == 4:
            now = self._now()
            elapsed_target = now - self.target_ref_t
            q_target_now = MathUtils.quat_multiply(
                self.target_ref_q, MathUtils.exp_quat(self.target_spin_axis, self.target_ref_rate * elapsed_target))
            self.target_ref_q = MathUtils.normalize_quat(q_target_now)
            self.target_ref_t = now
            self.target_ref_rate = self.OMEGA_P4

    def _advance_target_subphase(self, now):
        """MOVING -> HOLD_STATIONARY -> ROTATING — see module docstring."""
        if self.target_sub_phase == 'MOVING':
            if self.target_pos is not None and self.target_vel is not None:
                pos_err = float(np.linalg.norm(np.array(self.target_pos)[:2] - np.array(self.TARGET_INIT_POS)[:2]))
                vel_mag = float(np.linalg.norm(np.array(self.target_vel)))

                within_tol = (pos_err < self.TARGET_READY_POS_TOL) and (vel_mag < self.TARGET_READY_VEL_TOL)

                if not within_tol:
                    self._target_arrival_settled_since = None
                elif self._target_arrival_settled_since is None:
                    self._target_arrival_settled_since = now

                if (self._target_arrival_settled_since is not None
                        and (now - self._target_arrival_settled_since) >= self.TARGET_READY_HOLD_SEC):
                    self.target_sub_phase = 'HOLD_STATIONARY'
                    self.target_sub_phase_t0 = now
                    self.get_logger().info(
                        f'Target arrived at init position — holding stationary for '
                        f'{self.TARGET_PRE_ROTATION_HOLD_SEC}s before rotation.')
            else:
                self.get_logger().warn(
                    'No target telemetry yet — cannot confirm arrival at init position.',
                    throttle_duration_sec=5.0)

        elif self.target_sub_phase == 'HOLD_STATIONARY':
            if (now - self.target_sub_phase_t0) >= self.TARGET_PRE_ROTATION_HOLD_SEC:
                self.target_sub_phase = 'ROTATING'
                self.target_ref_rate = self.OMEGA_SET
                self.target_ref_t = now
                self.target_ready = True
                self.get_logger().info('Target hold complete — starting rotation. Target marked READY.')

    def _update_target_readiness(self):
        if self.phase == 1:
            msg = Bool()
            msg.data = bool(self.target_ready)
            self.pub_target_ready.publish(msg)

    def _publish_target_rotating(self, now):
        if self.target_hold_pos is None or self.target_ref_q is None:
            return
        elapsed = now - self.target_ref_t
        dq = MathUtils.exp_quat(self.target_spin_axis, self.target_ref_rate * elapsed)
        q = MathUtils.normalize_quat(MathUtils.quat_multiply(self.target_ref_q, dq))
        omega_vec = (self.target_ref_rate * self.target_spin_axis).tolist()

        msg = Odometry()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = self.target_hold_pos
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, \
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = q
        msg.twist.twist.linear.x = 0.0
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.linear.z = 0.0
        msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z = omega_vec

        msg.pose.covariance[0] = float(self.target_hold_pos[0])
        msg.pose.covariance[1] = float(self.target_hold_pos[1])
        msg.pose.covariance[2] = float(self.target_hold_pos[2])
        self.pub_target.publish(msg)

    def _tick(self):
        now = self._now()
        self.pub_sub_phase.publish(String(
            data=self.target_sub_phase if self.phase != 0 and self.target_sub_phase else 'OFF'))
        if self.phase == 0:
            return
        if self.phase in (1, 2):
            self._advance_target_subphase(now)
            self._publish_target_rotating(now)
            self._update_target_readiness()
            return
        if self.phase in (3, 4):
            self._publish_target_rotating(now)
            return


def main(args=None):
    rclpy.init(args=args)
    node = TargetTrajectoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()