#!/usr/bin/env python3
"""
trajectory_publisher_chaser.py
------------------------------
Chaser half of the thesis mission: turns the mission phase and the visual
target estimate into setpoints for the chaser's mpc_spacecraft.

Phases (/pcd_regis_states, published by ui_command_center)
  0 OFF          : publish nothing.
  1 INIT         : hold at chaser_init_position; publish MISSION readiness on
                   /pcd_regis_phase_ready = chaser settled AND target ready
                   (/estimation/target_ready_internal from trajectory_publisher_target).
  2 REGISTRATION : hold; tracking enabled (visual estimation runs).
  3 SYNC         : on entry freeze a snapshot (p0 from target_position_abs,
                   omega0 from /estimation/omega, q0 from the line of sight
                   target -> chaser), pick the nearest of 4 standoff ports, then
                   WAIT_APPROACH (hold still until the rotating port swings
                   within port_wait_tolerance) -> HOLD at d_start -> CLOSING
                   (cosine ramp to d_min) -> STABLE.
  4 DETUMBLE     : keep syncing, ramping the tracked rate to target_omega_phase4
                   over rate_ramp_duration_sec.

Tracking start/stop: this node owns /tracking/enable during a mission
(latched Bool): true in phase 2, false otherwise. Run robot_launch.py with
autostart:=false when running the mission.

omega: /estimation/omega (instantaneous), converted [y, x, -z] -- a hand-made
fix for the FRD-signed estimate. Remove the conversion if the camera-to-body
rotation is ever fixed (docs/KNOWN_ISSUES.md).

Setpoints: /{chaser_namespace}/px4_mpc/setpoint_pose (nav_msgs/Odometry, map/ENU,
pose + velocity feedforward; pose.covariance[0:3] carries the target
position, twist.covariance[0] the radial rate, for the MPC wrapper).

Sample usage
    ros2 run visual_pose_estimator trajectory_publisher_chaser
    ros2 run visual_pose_estimator trajectory_publisher_chaser --ros-args \\
        -p standoff_d_start:=1.0 -p standoff_d_min:=0.8 -p setpoint_hz:=5.0
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistWithCovarianceStamped, PointStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, Bool
from px4_msgs.msg import VehicleOdometry
from rclpy.qos import qos_profile_sensor_data

from visual_pose_estimator.utils.tracking_enable import ENABLE_TOPIC, ENABLE_QOS


class MathUtils:
    """Quaternion helpers ([x, y, z, w]); duplicated in trajectory_publisher_target.py."""
    @staticmethod
    def rotate_vector(v, q):
        vx, vy, vz = v
        qx, qy, qz, qw = q
        tx = 2 * (qy * vz - qz * vy)
        ty = 2 * (qz * vx - qx * vz)
        tz = 2 * (qx * vy - qy * vx)
        return [
            vx + qw * tx + (qy * tz - qz * ty),
            vy + qw * ty + (qz * tx - qx * tz),
            vz + qw * tz + (qx * ty - qy * tx),
        ]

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


class ChaserTrajectoryNode(Node):
    def __init__(self):
        super().__init__('trajectory_publisher_chaser')

        # ── Parameters ──────────────────────────────────────
        self.declare_parameter('chaser_namespace', 'crackle')
        self.declare_parameter('target_namespace', 'pop')
        self.declare_parameter('chaser_init_position', [0.5, 0.0, 0.0])
        self.declare_parameter('chaser_init_yaw', 0.0)
        self.declare_parameter('chaser_ready_pos_tolerance', 0.1)
        self.declare_parameter('chaser_ready_vel_tolerance', 0.05)
        self.declare_parameter('chaser_ready_hold_sec', 5.0)
        self.declare_parameter('state_topic', '/pcd_regis_states')
        self.declare_parameter('ready_topic', '/pcd_regis_phase_ready')
        self.declare_parameter('target_ready_topic', '/estimation/target_ready_internal')
        self.declare_parameter('target_position_abs_topic', '/estimation/target_position_abs')
        self.declare_parameter('omega_topic', '/estimation/omega')
        self.declare_parameter('standoff_d_start', 1.2)
        # MUST match trajectory_publisher_target's target_omega_phase4 (the
        # chaser tracks the target's known, not re-estimated, phase-4 rate).
        self.declare_parameter('target_omega_phase4', 0.02)
        # Duration of the rate ramp from the estimated rate to
        # target_omega_phase4 at the phase 3 -> 4 transition.
        self.declare_parameter('rate_ramp_duration_sec', 20.0)
        self.declare_parameter('standoff_d_min', 0.8)
        # How close the rotating standoff port must get to the chaser before
        # synchronization begins (WAIT_APPROACH -> HOLD).
        self.declare_parameter('port_wait_tolerance', 0.2)
        # Warning only (no forced transition) if the port never comes close.
        self.declare_parameter('port_wait_timeout_sec', 120.0)
        # When True: rotation tracking is constrained to yaw-only (axis0
        # forced to +Z, rate taken from omega's signed Z-component, and the
        # target's initial orientation flattened to yaw-only), and distance
        # checks (_select_standoff_port, _tick_wait_approach) use only X/Y.
        # For targets that are genuinely just spinning about a vertical
        # axis -- ignoring any real 3D tumble.
        self.declare_parameter('use_2d_only', True)
        self.declare_parameter('approach_duration_sec', 90.0)
        self.declare_parameter('sync_hold_duration_sec', 60.0)
        self.declare_parameter('stable_confirm_duration_sec', 60.0)
        self.declare_parameter('setpoint_hz', 10.0)

        self.chaser_ns = self.get_parameter('chaser_namespace').value
        self.target_ns = self.get_parameter('target_namespace').value
        self.CHASER_INIT_POS = list(self.get_parameter('chaser_init_position').value)
        self.CHASER_INIT_YAW = self.get_parameter('chaser_init_yaw').value
        self.CHASER_READY_POS_TOL = self.get_parameter('chaser_ready_pos_tolerance').value
        self.CHASER_READY_VEL_TOL = self.get_parameter('chaser_ready_vel_tolerance').value
        self.CHASER_READY_HOLD_SEC = self.get_parameter('chaser_ready_hold_sec').value
        state_topic = self.get_parameter('state_topic').value
        ready_topic = self.get_parameter('ready_topic').value
        target_ready_topic = self.get_parameter('target_ready_topic').value
        position_abs_topic = self.get_parameter('target_position_abs_topic').value
        omega_topic = self.get_parameter('omega_topic').value

        self.D_START = self.get_parameter('standoff_d_start').value
        self.OMEGA_P4 = self.get_parameter('target_omega_phase4').value
        self.T_SPINDOWN = self.get_parameter('rate_ramp_duration_sec').value
        self.D_MIN = self.get_parameter('standoff_d_min').value
        self.PORT_WAIT_TOLERANCE = self.get_parameter('port_wait_tolerance').value
        self.PORT_WAIT_TIMEOUT_SEC = self.get_parameter('port_wait_timeout_sec').value
        self.USE_2D_ONLY = self.get_parameter('use_2d_only').value
        self.T_APPROACH = self.get_parameter('approach_duration_sec').value
        self.T_HOLD = self.get_parameter('sync_hold_duration_sec').value
        self.T_STABLE = self.get_parameter('stable_confirm_duration_sec').value
        setpoint_hz = self.get_parameter('setpoint_hz').value

        # ── State ───────────────────────────────────────────
        self.phase = 0
        self._prev_phase = 0

        self.chaser_pos = None
        self.chaser_vel = None
        self._chaser_settled_since = None
        self._chaser_ready = False
        self._target_ready_remote = False   # from trajectory_publisher_target, via target_ready_topic

        self.chaser_hold_pose = None

        # Position from live_p_rb (range_bearing, drift-free); q0 from the LOS
        # at phase 3 entry; target_pose_abs is not used.
        self._live_omega = None
        self.live_p_rb = None
        self._tracking_enabled = None

        self.snapshot = None
        self.chosen_standoff_dir = None
        self.wait_hold_pose = None  # frozen (pos, quat) during WAIT_APPROACH -- chaser does NOT move
        self._wait_timeout_warned = False

        self.sub_phase = None
        self.sub_phase_t0 = None
        self.d_current = self.D_START
        self.d_rate_current = 0.0
        self.approach_start_d = None

        self.chaser_ref_q = None
        self.chaser_ref_t = None
        self.chaser_ref_rate_axis = None
        # None = no ramp active (plain constant-rate behavior, e.g. Phase 3).
        # Set at the Phase 3->4 transition; see _compute_ramped_angle_and_rate.
        self._spindown_rate_start = None
        self._spindown_rate_end = None

        # ── Publishers ──────────────────────────────────────
        self.pub_chaser = self.create_publisher(Odometry, f'/{self.chaser_ns}/px4_mpc/setpoint_pose', 10)
        self.pub_ready = self.create_publisher(Bool, ready_topic, 10)
        self.pub_enable = self.create_publisher(Bool, ENABLE_TOPIC, ENABLE_QOS)

        # ── Subscriptions ───────────────────────────────────
        self.sub_state = self.create_subscription(Int32, state_topic, self._on_state, 10)
        self.sub_target_ready = self.create_subscription(Bool, target_ready_topic, self._on_target_ready, 10)
        self.sub_chaser_pos = self.create_subscription(
            VehicleOdometry, f'/{self.chaser_ns}/fmu/out/vehicle_odometry',
            self._on_chaser_pos, qos_profile_sensor_data)
        self.sub_position_abs = self.create_subscription(
            PointStamped, position_abs_topic, self._on_target_position_abs, qos_profile_sensor_data)
        self.sub_omega = self.create_subscription(
            TwistWithCovarianceStamped, omega_topic, self._on_omega, qos_profile_sensor_data)

        self.timer = self.create_timer(1.0 / setpoint_hz, self._tick)

        # Tracking off until phase 2 (latched, so late tracking nodes see it)
        self._publish_tracking_enable(False)

        self.get_logger().info(
            f'trajectory_publisher_chaser started | chaser_ns={self.chaser_ns} target_ns={self.target_ns} '
            f'| d_start={self.D_START} d_min={self.D_MIN} | target_ready_topic={target_ready_topic} '
            f'| q0 at Phase 3 entry: LOS-derived (no target_pose_abs dependency)')

    # ─────────────────────────────────────────────────────────
    def _now(self) -> float:
        t = self.get_clock().now().to_msg()
        return t.sec + t.nanosec * 1e-9

    def _on_chaser_pos(self, msg: VehicleOdometry):
        # PX4 NED -> ENU (pose_frame / velocity_frame 1 = NED on both robots and in sim)
        p, v = msg.position, msg.velocity
        self.chaser_pos = [float(p[1]), float(p[0]), -float(p[2])]
        self.chaser_vel = [float(v[1]), float(v[0]), -float(v[2])]

    def _on_target_position_abs(self, msg: PointStamped):
        self.live_p_rb = [msg.point.x, msg.point.y, msg.point.z]

    def _on_omega(self, msg: TwistWithCovarianceStamped):
        # [y, x, -z]: hand-made fix for the FRD-signed estimate (thesis behaviour)
        self._live_omega = np.array([msg.twist.twist.angular.y, msg.twist.twist.angular.x, -msg.twist.twist.angular.z])

    def _publish_tracking_enable(self, enabled: bool):
        if enabled != self._tracking_enabled:
            self._tracking_enabled = enabled
            self.pub_enable.publish(Bool(data=enabled))
            self.get_logger().info(f'{ENABLE_TOPIC} -> {enabled}')

    def _on_target_ready(self, msg: Bool):
        self._target_ready_remote = msg.data

    def _on_state(self, msg: Int32):
        new_phase = msg.data
        if new_phase != self.phase:
            self._prev_phase = self.phase
            self.phase = new_phase
            self._on_phase_entry(new_phase)

    # ─────────────────────────────────────────────────────────
    def _on_phase_entry(self, phase: int):
        self.get_logger().info(f'Phase transition: {self._prev_phase} -> {phase}')

        # Visual tracking runs in phase 2 only
        self._publish_tracking_enable(phase == 2)

        if self._prev_phase == 1 and phase != 1:
            self._chaser_settled_since = None
            self._chaser_ready = False
            ready_msg = Bool()
            ready_msg.data = False
            self.pub_ready.publish(ready_msg)

        if phase == 0:
            self.chaser_hold_pose = None
            self.snapshot = None
            self.sub_phase = None
            self._chaser_ready = False
            return

        if phase in (1, 2) and self.chaser_hold_pose is None:
            q_init = MathUtils.exp_quat(np.array([0.0, 0.0, 1.0]), self.CHASER_INIT_YAW)
            self.chaser_hold_pose = (list(self.CHASER_INIT_POS), q_init)
            self.get_logger().info(
                f'Chaser hold pose set to commanded init position: '
                f'{self.CHASER_INIT_POS}, yaw={self.CHASER_INIT_YAW} rad')

        if phase == 3:
            if self._live_omega is None:
                self.get_logger().error(
                    'Missing target omega — cannot freeze Phase 2 snapshot. '
                    'Is the back end publishing /estimation/omega?')
                return
            if self.live_p_rb is None:
                self.get_logger().error(
                    'Missing range-bearing position — cannot freeze Phase 2 snapshot. '
                    'Is range_bearing running and publishing /estimation/target_position_abs?')
                return
            if self.chaser_pos is None:
                self.get_logger().error(
                    'Missing chaser position — cannot derive LOS orientation for Phase 2 snapshot.')
                return

            omega0 = self._live_omega.copy()
            omega_mag0 = float(np.linalg.norm(omega0))
            axis0 = omega0 / omega_mag0 if omega_mag0 > 1e-9 else np.array([0.0, 0.0, 1.0])

            # q0: target orientation defined as "chaser is directly ahead (+X)".
            # LOS from target to chaser gives the yaw. No GTSAM pose needed.
            # This is the natural reference frame for port geometry: whichever
            # body-frame face starts pointing at the chaser is port 0 (+X).
            los_to_chaser = np.array(self.chaser_pos) - np.array(self.live_p_rb)
            yaw0 = math.atan2(los_to_chaser[1], los_to_chaser[0])
            q0 = MathUtils.exp_quat(np.array([0.0, 0.0, 1.0]), yaw0)

            if self.USE_2D_ONLY:
                # Force pure yaw: axis fixed to +Z, rate is the SIGNED
                # Z-component of omega (not the 3D magnitude) so exp_quat
                # still rotates the correct direction for either spin sense.
                # q0 is already yaw-only (LOS-derived above), so no flatten needed.
                axis0 = np.array([0.0, 0.0, 1.0])
                omega_mag0 = float(omega0[2])

            self.snapshot = dict(
                p0=list(self.live_p_rb), q0=q0,
                omega0=omega0, axis0=axis0, omega_mag0=omega_mag0,
                t0=self._now(),
            )
            self._select_standoff_port()
            self.d_current = self.D_START
            self.chaser_ref_q = list(self.snapshot['q0'])
            self.chaser_ref_t = self._now()
            self.chaser_ref_rate_axis = (self.snapshot['omega_mag0'], self.snapshot['axis0'])
            # No ramp during Phase 3 (constant rate); reset in case of re-entry after Phase 4.
            self._spindown_rate_start = None
            self._spindown_rate_end = None

            # WAIT_APPROACH: hold the chaser where it is (one-shot look-at-target
            # attitude) until the rotating standoff port swings close by itself.
            self.sub_phase = 'WAIT_APPROACH'
            self.sub_phase_t0 = self._now()
            self._wait_timeout_warned = False
            if self.chaser_pos is not None:
                los = np.array(self.snapshot['p0']) - np.array(self.chaser_pos)
                yaw_to_target = math.atan2(los[1], los[0])
                q_hold = MathUtils.exp_quat(np.array([0.0, 0.0, 1.0]), yaw_to_target)
                self.wait_hold_pose = (list(self.chaser_pos), q_hold)
            else:
                self.get_logger().warn(
                    'No chaser position at Phase 3 entry — WAIT_APPROACH has '
                    'nothing to hold at yet; will hold once chaser_pos arrives.')
                self.wait_hold_pose = None

            self.get_logger().info(
                f"Phase 3 snapshot frozen: rate={omega_mag0:.4f} rad/s"
                f"{' (signed yaw rate, use_2d_only)' if self.USE_2D_ONLY else ' (|w0|)'}, "
                f"axis={axis0.tolist()}, standoff_dir={self.chosen_standoff_dir.tolist()}, "
                f"p0(range-bearing)={self.snapshot['p0']}. Entering WAIT_APPROACH "
                f"(tolerance={self.PORT_WAIT_TOLERANCE} m) -- chaser holds position "
                f"until the rotating port swings close.")

        if phase == 4:
            now = self._now()
            if self.chaser_ref_q is not None:
                rate0, axis0 = self.chaser_ref_rate_axis
                elapsed_chaser = now - self.chaser_ref_t
         
                angle, _ = self._compute_ramped_angle_and_rate(elapsed_chaser)
                q_chaser_now = MathUtils.quat_multiply(
                    self.chaser_ref_q, MathUtils.exp_quat(axis0, angle))
                self.chaser_ref_q = MathUtils.normalize_quat(q_chaser_now)
                self.chaser_ref_t = now
 
                self._spindown_rate_start = rate0
                self._spindown_rate_end = self.OMEGA_P4
                
                self.chaser_ref_rate_axis = (self.OMEGA_P4, axis0)
            self.sub_phase = 'STABLE'

    def _update_phase1_readiness(self, now):
        """
        Mission readiness = this node's chaser-arrival check AND the target
        ready flag from trajectory_publisher_target (target_ready_topic).
        """
        chaser_ready = False
        if self.chaser_pos is not None and self.chaser_vel is not None:
            pos_err = float(np.linalg.norm(np.array(self.chaser_pos) - np.array(self.CHASER_INIT_POS)))
            vel_mag = float(np.linalg.norm(np.array(self.chaser_vel)))
            within_tol = (pos_err < self.CHASER_READY_POS_TOL) and (vel_mag < self.CHASER_READY_VEL_TOL)

            if not within_tol:
                self._chaser_settled_since = None
            elif self._chaser_settled_since is None:
                self._chaser_settled_since = now

            if (self._chaser_settled_since is not None
                    and (now - self._chaser_settled_since) >= self.CHASER_READY_HOLD_SEC):
                chaser_ready = True
        self._chaser_ready = chaser_ready

        combined_ready = self._chaser_ready and self._target_ready_remote

        if self.phase == 1:
            msg = Bool()
            msg.data = bool(combined_ready)
            self.pub_ready.publish(msg)

    def _compute_ramped_angle_and_rate(self, elapsed):
        """
        Returns (accumulated_angle, current_rate) since chaser_ref_t, at
        `elapsed` seconds later.

        If no ramp is active (_spindown_rate_start is None — true during
        Phase 3), falls back to the original plain constant-rate formula:
        rate * elapsed. This is exact for Phase 3, where the rate genuinely
        doesn't change.

        If a ramp IS active (Phase 4, within rate_ramp_duration_sec of the
        transition), uses the closed-form integral of the same cosine-ease
        profile already used for d_current/d_rate_current — NOT
        rate*elapsed with whatever the current instantaneous rate happens
        to be, which would be wrong here for the same reason it would be
        wrong to compute d_current by multiplying today's d_rate_current
        by the full elapsed time: the rate hasn't been constant over that
        whole window, so a simple multiply over/undershoots depending on
        where in the ramp you sample it.

        Closed form, for elapsed <= T_ramp:
            frac = elapsed / T_ramp
            angle = rate_start*elapsed + (rate_end-rate_start)*0.5*
                    (elapsed - (T_ramp/pi)*sin(pi*frac))
        (integral of rate(t) = rate_start + ease(t/T_ramp)*(rate_end-rate_start),
        ease(x) = 0.5*(1-cos(pi*x)) — the same ease function _advance_sub_phase
        already uses for d_current.)

        For elapsed > T_ramp: ramp's own contribution is exactly
        T_ramp*(rate_start+rate_end)/2 (the average rate over a symmetric
        ease profile, times duration), plus constant rate_end afterward.
        """
        rate_settled, axis0 = self.chaser_ref_rate_axis

        if self._spindown_rate_start is None or self.T_SPINDOWN <= 1e-6:
            return rate_settled * elapsed, rate_settled

        rate_start = self._spindown_rate_start
        rate_end = self._spindown_rate_end
        T_ramp = self.T_SPINDOWN

        if elapsed >= T_ramp:
            angle_during_ramp = T_ramp * (rate_start + rate_end) / 2.0
            angle = angle_during_ramp + rate_end * (elapsed - T_ramp)
            current_rate = rate_end
        else:
            frac = elapsed / T_ramp
            angle = (rate_start * elapsed
                     + (rate_end - rate_start) * 0.5
                     * (elapsed - (T_ramp / math.pi) * math.sin(math.pi * frac)))
            ease_rate = 0.5 * (1.0 - math.cos(math.pi * frac))
            current_rate = rate_start + ease_rate * (rate_end - rate_start)

        return angle, current_rate

    def _select_standoff_port(self):
        d = self.D_START
        candidates = [(d, 0, 0), (-d, 0, 0), (0, d, 0), (0, -d, 0)]
        p0, q0 = self.snapshot['p0'], self.snapshot['q0']
        best_dir, best_dist = None, float('inf')
        for cand in candidates:
            r_world = MathUtils.rotate_vector(cand, q0)
            port_world = [p0[i] + r_world[i] for i in range(3)]
            if self.chaser_pos is None:
                dist = float('inf')
            elif self.USE_2D_ONLY:
                dist = math.sqrt(sum((self.chaser_pos[i] - port_world[i]) ** 2 for i in range(2)))
            else:
                dist = math.sqrt(sum((self.chaser_pos[i] - port_world[i]) ** 2 for i in range(3)))
            if dist < best_dist:
                best_dist, best_dir = dist, cand
        if best_dir is None:
            # chaser_pos was None for every candidate -- fall back rather
            # than crash on np.array(None, ...) below.
            self.get_logger().warn(
                'No chaser position at Phase 3 entry — falling back to '
                'default standoff port [D_START, 0, 0].')
            best_dir = (d, 0, 0)
        best_dir = np.array(best_dir, dtype=float)
        self.chosen_standoff_dir = best_dir / np.linalg.norm(best_dir)

    def _advance_sub_phase(self, now):
        if self.sub_phase_t0 is None:
            return
        elapsed = now - self.sub_phase_t0
        if self.sub_phase == 'HOLD':
            self.d_current = self.D_START
            self.d_rate_current = 0.0
            if elapsed >= self.T_HOLD:
                self.sub_phase = 'CLOSING'
                self.sub_phase_t0 = now
                self.approach_start_d = self.d_current
                self.get_logger().info(f'Sync stable at d_start — beginning approach to {self.D_MIN} m.')
        elif self.sub_phase == 'CLOSING':
            frac = min(1.0, elapsed / self.T_APPROACH) if self.T_APPROACH > 1e-6 else 1.0
            ease = 0.5 * (1.0 - math.cos(math.pi * frac))
            self.d_current = self.approach_start_d + ease * (self.D_MIN - self.approach_start_d)
            if self.T_APPROACH > 1e-6 and 0.0 <= frac <= 1.0:
                dease_dt = 0.5 * math.pi * math.sin(math.pi * frac) / self.T_APPROACH
                self.d_rate_current = dease_dt * (self.D_MIN - self.approach_start_d)
            else:
                self.d_rate_current = 0.0
            if frac >= 1.0:
                self.d_current = self.D_MIN
                self.d_rate_current = 0.0
                self.sub_phase = 'STABLE'
                self.sub_phase_t0 = now
                self.get_logger().info(f'Reached d_min={self.D_MIN} m — confirming stability.')
        elif self.sub_phase == 'STABLE':
            self.d_current = self.D_MIN
            self.d_rate_current = 0.0
            # Phase 4 is commanded from the UI (no self-trigger).

    def _publish_hold_pose(self, pose):
        if pose is None:
            return
        p, q = pose
        msg = Odometry()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = p
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, \
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = q
        self.pub_chaser.publish(msg)

    def _publish_chaser_hold(self):
        self._publish_hold_pose(self.chaser_hold_pose)

    def _port_world_pos(self, now):
        """
        World-frame position of the chosen standoff port RIGHT NOW, at its
        fixed D_START radius, as the target continues rotating -- this is
        what WAIT_APPROACH watches to decide when to start synchronizing.
        Same math as _publish_chaser_sync's p_ref, just without needing
        d_current/d_rate_current (this only runs before HOLD/CLOSING).
        """
        if self.snapshot is None or self.chosen_standoff_dir is None or self.chaser_ref_q is None:
            return None
        _, axis0 = self.chaser_ref_rate_axis
        elapsed = now - self.chaser_ref_t
        angle, _ = self._compute_ramped_angle_and_rate(elapsed)
        dq = MathUtils.exp_quat(axis0, angle)
        q_target = MathUtils.normalize_quat(MathUtils.quat_multiply(self.chaser_ref_q, dq))
        p_target = self.snapshot['p0']
        r_body = self.chosen_standoff_dir * self.D_START
        r_world = np.array(MathUtils.rotate_vector(r_body.tolist(), q_target))
        return np.array([p_target[i] + r_world[i] for i in range(3)])

    def _tick_wait_approach(self, now):
        """
        Chaser holds still (see _on_phase_entry) while the target keeps
        rotating and the chosen port sweeps around it. Once the port's
        world position comes within PORT_WAIT_TOLERANCE of the chaser's
        actual position, switch to HOLD and let the normal sync sequence
        take over -- from a near-zero starting gap.
        """
        if self.wait_hold_pose is None and self.chaser_pos is not None:
            # chaser_pos arrived after Phase 3 entry -- capture the hold
            # pose now rather than waiting forever with nothing to hold.
            p_target = self.snapshot['p0']
            los = np.array(p_target) - np.array(self.chaser_pos)
            yaw_to_target = math.atan2(los[1], los[0])
            q_hold = MathUtils.exp_quat(np.array([0.0, 0.0, 1.0]), yaw_to_target)
            self.wait_hold_pose = (list(self.chaser_pos), q_hold)

        self._publish_hold_pose(self.wait_hold_pose)

        port_pos = self._port_world_pos(now)
        if port_pos is None or self.chaser_pos is None:
            return

        dist_vec = port_pos - np.array(self.chaser_pos)
        dist = float(np.linalg.norm(dist_vec[:2])) if self.USE_2D_ONLY else float(np.linalg.norm(dist_vec))
        elapsed_wait = now - self.sub_phase_t0

        if dist <= self.PORT_WAIT_TOLERANCE:
            self.get_logger().info(
                f'Standoff port within {dist:.2f} m of chaser '
                f'(tolerance={self.PORT_WAIT_TOLERANCE} m) after '
                f'{elapsed_wait:.1f}s wait — beginning synchronization.')
            self.sub_phase = 'HOLD'
            self.sub_phase_t0 = now
            self._wait_timeout_warned = False
            return

        if elapsed_wait >= self.PORT_WAIT_TIMEOUT_SEC and not self._wait_timeout_warned:
            self.get_logger().warn(
                f'Standoff port has not come within tolerance after '
                f'{self.PORT_WAIT_TIMEOUT_SEC}s (current dist={dist:.2f} m). '
                f'Still waiting -- if this persists, the chosen port may '
                f'never swing close given this rotation axis/geometry.')
            self._wait_timeout_warned = True

    def _publish_chaser_sync(self, now):
        if self.snapshot is None or self.chosen_standoff_dir is None or self.chaser_ref_q is None:
            return

        _, axis0 = self.chaser_ref_rate_axis
        elapsed = now - self.chaser_ref_t

        angle, rate_now = self._compute_ramped_angle_and_rate(elapsed)

        dq = MathUtils.exp_quat(axis0, angle)
        q_target = MathUtils.normalize_quat(MathUtils.quat_multiply(self.chaser_ref_q, dq))

        p_target = self.snapshot['p0']
        r_body = self.chosen_standoff_dir * self.d_current
        r_world = np.array(MathUtils.rotate_vector(r_body.tolist(), q_target))
        p_ref = [p_target[i] + r_world[i] for i in range(3)]

        los = np.array(p_target) - np.array(p_ref)
        yaw_to_target = math.atan2(los[1], los[0])
        q_ref = MathUtils.exp_quat(np.array([0.0, 0.0, 1.0]), yaw_to_target)

        omega_world = rate_now * np.array(MathUtils.rotate_vector(axis0.tolist(), q_target))
        v_tangential = np.cross(omega_world, r_world)
        v_radial = np.array(MathUtils.rotate_vector((self.chosen_standoff_dir * self.d_rate_current).tolist(), q_target))
        v_ref = v_tangential + v_radial

        msg = Odometry()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = p_ref
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, \
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = q_ref
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z = v_ref.tolist()
        msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z = omega_world.tolist()

        
        msg.pose.covariance[0] = float(p_target[0])
        msg.pose.covariance[1] = float(p_target[1])
        msg.pose.covariance[2] = float(p_target[2])
        msg.twist.covariance[0] = float(self.d_rate_current)
        
        self.pub_chaser.publish(msg)

    def _tick(self):
        now = self._now()
        if self.phase == 0:
            return
        if self.phase in (1, 2):
            self._publish_chaser_hold()
            self._update_phase1_readiness(now)
            return
        if self.phase == 3:
            if self.sub_phase == 'WAIT_APPROACH':
                self._tick_wait_approach(now)
                return
            self._advance_sub_phase(now)
            self._publish_chaser_sync(now)
            return
        if self.phase == 4:
            self._publish_chaser_sync(now)
            return


def main(args=None):
    rclpy.init(args=args)
    node = ChaserTrajectoryNode()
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