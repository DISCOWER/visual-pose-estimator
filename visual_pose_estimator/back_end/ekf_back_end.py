"""
ekf_back_end.py
---------------
Extended Kalman filter that estimates the pose and angular velocity of the
tumbling target. Alternative to gtsam_back_end with the same inputs and the
same output topics.

File layout
  TumblingEKF    plain filter class, no ROS (CasADi model + update), can be
                 imported offline for testing / tuning
  EKFBackEnd     ROS node around it

State (20): [p(3), v(3), q_T(4, xyzw), omega(3), c_T(3), q_off(4, xyzw)]
  p, v, q_T, omega  target body frame T: position, velocity, attitude, angular velocity
  c_T, q_off        constant offset between T and the measured target frame G
                    (measured centre and attitude), estimated by the filter
  Process model: constant velocity, quaternion kinematics, torque-free
  Euler equations (DISCOWER inertia).
  Measurement (update_primary): position + attitude of G in the map.

Naming: R_A_B / t_A_B = rotation / position of frame A expressed in frame B.
  G = target as measured, T = target body (filter state), Chaser = chaser body,
  W = map (ENU). See docs/NODES.md "Frames and naming".

Inputs
  /estimation/target_pose_rel          PoseStamped   registration delta (front end)
  /estimation/target_position_abs      PointStamped  drift-free target position, map (range_bearing)
  /{chaser_namespace}/fmu/out/vehicle_odometry       chaser pose (PX4 NED -> ENU)
  /tracking/enable                     Bool          start/stop (latched), see utils/tracking_enable.py

Outputs (backend-agnostic names, same as gtsam_back_end;
         backend:=both remaps them to /estimation/ekf/* in the launch file)
  /estimation/omega            TwistWithCovarianceStamped  filtered omega + P[10:13,10:13]
  /estimation/omega_ready_avg  TwistWithCovarianceStamped  omega averaged over the readiness dwell window
  /estimation/target_pose_abs  PoseStamped (map)           filtered target pose x[0:3], x[6:10]
  /estimation/ready            Bool                        omega converged (publish_ready:=true)
  /estimation/compute_time     Float64                     predict + update time [s]

Frames / limitations: same as gtsam_back_end (attitude relative to tracking
start, omega FRD-signed). Every enable resets everything, the filter state
(x, P) included.

Sample usage
    ros2 run visual_pose_estimator ekf_back_end --ros-args \\
        --params-file $(ros2 pkg prefix visual_pose_estimator)/share/visual_pose_estimator/config/params.yaml

    # next to gtsam, for comparison (what backend:=both does):
    ros2 run visual_pose_estimator ekf_back_end --ros-args \\
        -r /estimation/omega:=/estimation/ekf/omega \\
        -r /estimation/omega_ready_avg:=/estimation/ekf/omega_ready_avg \\
        -r /estimation/target_pose_abs:=/estimation/ekf/target_pose_abs \\
        -r /estimation/ready:=/estimation/ekf/ready \\
        -r /estimation/compute_time:=/estimation/ekf/compute_time
"""

import time

import casadi as ca
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistWithCovarianceStamped, PointStamped
from px4_msgs.msg import VehicleOdometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation as R
from std_msgs.msg import Bool, Float64

from visual_pose_estimator.utils.frames import px4_odometry_to_enu
from visual_pose_estimator.utils.tracking_enable import TrackingEnable


# ─────────────────────────────────────────────────────────────────────────────
# Filter (no ROS)
# ─────────────────────────────────────────────────────────────────────────────
class TumblingEKF:
    def __init__(self, dt=0.033):
        self.dt = dt
        self.reset()

        # Process Noise
        self.Q = np.eye(20)
        self.Q[0:3, 0:3] *= 1e-2        # Position
        self.Q[3:6, 3:6] *= 1e-3        # Linear Velocity
        self.Q[6:10, 6:10] *= 1e-3      # Orientation
        self.Q[10:13, 10:13] *= 1e-4    # Angular velocity
        self.Q[13:16, 13:16] *= 1e-8    # Position Offset
        self.Q[16:20, 16:20] *= 1e-4    # Orientation Offset

        # Measurement Noise: position (3) + attitude rotvec (3), G frame w.r.t. world
        self.R_6d = np.eye(6)
        self.R_6d[0:3, 0:3] *= 0.01     # Position
        self.R_6d[3, 3] = 0.0005        # X-axis
        self.R_6d[4, 4] = 0.0005        # Y-axis
        self.R_6d[5, 5] = 0.0005        # Z-axis

        # Inertia Tensor (DISCOWER target)
        self.Ixx = 509888141.50 / 10E9
        self.Iyy = 297513986.77 / 10E9
        self.Izz = 559572824.72 / 10E9

        self.setup_casadi()

    def reset(self):
        """Initial state and covariance (also used on every tracking enable)."""
        # State vector: [px, py, pz, vx, vy, vz, qx, qy, qz, qw, wx, wy, wz, Co_x, Co_y, Co_z, qo_x, qo_y, qo_z, qo_w]
        self.x = np.zeros(20)
        self.x[9] = 1.0   # Identity quaternion [qx, qy, qz, qw]
        self.x[19] = 1.0  # Identity quaternion [qo_x, qo_y, qo_z, qo_w]

        # Initialization
        self.P = np.eye(20) * 1.0
        self.P[10:13, 10:13] *= 10.0

    def setup_casadi(self):
        x_sym = ca.SX.sym('x', 20)
        dt_sym = ca.SX.sym('dt')

        p, v, q, w, Co, qo = x_sym[0:3], x_sym[3:6], x_sym[6:10], x_sym[10:13], x_sym[13:16], x_sym[16:20]

        p_next = p + v * dt_sym
        v_next = v

        wx, wy, wz = w[0], w[1], w[2]

        Omega = ca.vertcat(
            ca.horzcat( 0,  wz, -wy,  wx),
            ca.horzcat(-wz,  0,  wx,  wy),
            ca.horzcat( wy, -wx,  0,  wz),
            ca.horzcat(-wx, -wy, -wz,  0)
        )

        q_dot = 0.5 * ca.mtimes(Omega, q)
        q_next = q + q_dot * dt_sym
        q_next = q_next / ca.norm_2(q_next)

        w_dot_x = (-(self.Iyy - self.Izz) / self.Ixx) * w[1] * w[2]
        w_dot_y = (-(self.Izz - self.Ixx) / self.Iyy) * w[2] * w[0]
        w_dot_z = (-(self.Ixx - self.Iyy) / self.Izz) * w[0] * w[1]

        w_next = w + ca.vertcat(w_dot_x, w_dot_y, w_dot_z) * dt_sym

        # Offset between the measured frame G and the body frame T (constant)
        Co_next = Co
        qo_next = qo

        f_sym = ca.vertcat(p_next, v_next, q_next, w_next, Co_next, qo_next)
        F_sym = ca.jacobian(f_sym, x_sym)

        self.f_fn = ca.Function('f', [x_sym, dt_sym], [f_sym])
        self.F_fn = ca.Function('F', [x_sym, dt_sym], [F_sym])

    def predict(self, n_substeps=1):
        # Limit omega
        self.x[10:13] = np.clip(self.x[10:13], -10.0, 10.0)
        if np.any(np.isnan(self.x)):
            return

        dt_sub = self.dt / n_substeps
        F_total = np.eye(20)
        try:
            for _ in range(n_substeps):
                F = self.F_fn(self.x, dt_sub).full()
                self.x = self.f_fn(self.x, dt_sub).full().flatten()
                F_total = F @ F_total

            self.P = F_total @ self.P @ F_total.T + self.Q
            self.normalize_quaternion()
        except Exception:
            pass

        self.x[10:13] = np.clip(self.x[10:13], -10.0, 10.0)

    def skew_symmetric(self, v):
        v = np.ravel(v)
        return np.array([
            [ 0   ,  -v[2],  v[1]],
            [ v[2],   0   , -v[0]],
            [-v[1],   v[0],  0]
        ])

    def xi_matrix(self, q):
        q = np.ravel(q)
        qx, qy, qz, qw = q
        return np.array([
            [ qw,  qz, -qy],
            [-qz,  qw,  qx],
            [ qy, -qx,  qw],
            [-qx, -qy, -qz]
        ])

    def update_primary(self, z_meas):
        p_meas = z_meas[0:3]
        q_meas = z_meas[3:7]
        R_meas = R.from_quat(q_meas)

        # Target Estimated States
        p_T = self.x[0:3]
        q_T = self.x[6:10]
        c_T = self.x[13:16]
        q_off = self.x[16:20]

        R_T = R.from_quat(q_T)
        R_off = R.from_quat(q_off)

        # Predictions & Residuals (G w.r.t. W)
        p_pred = p_T + R_T.apply(c_T)
        y_pos = p_meas - p_pred

        R_pred = R_T * R_off
        R_err = R_meas * R_pred.inv()
        y_att = R_err.as_rotvec()

        y = np.concatenate([y_pos, y_att])

        # Jacobian (H), 18D error state
        H_18 = np.zeros((6, 18))

        H_18[0:3, 0:3] = np.eye(3)
        H_18[0:3, 6:9] = -R_T.as_matrix() @ self.skew_symmetric(c_T)
        H_18[0:3, 12:15] = R_T.as_matrix()

        H_18[3:6, 6:9] = R_off.inv().as_matrix()
        H_18[3:6, 15:18] = np.eye(3)

        # Map 20D covariance to the 18D error state
        E = np.zeros((20, 18))
        E[0:6, 0:6] = np.eye(6)
        E[10:16, 9:15] = np.eye(6)
        E[6:10, 6:9] = 0.5 * self.xi_matrix(q_T)
        E[16:20, 15:18] = 0.5 * self.xi_matrix(q_off)

        P_18 = E.T @ self.P @ E

        S = H_18 @ P_18 @ H_18.T + self.R_6d
        S += np.eye(6) * 1e-9

        try:
            K_18 = np.linalg.solve(S.T, (P_18 @ H_18.T).T).T
        except np.linalg.LinAlgError:
            return

        dx_18 = K_18 @ y

        if np.any(np.isnan(dx_18)) or np.any(np.isinf(dx_18)):
            return

        # Reject spikes
        if np.linalg.norm(dx_18[6:9]) > np.pi or np.linalg.norm(dx_18[15:18]) > np.pi:
            return

        # State Update
        self.x[0:6] += dx_18[0:6]
        self.x[10:16] += dx_18[9:15]

        dq_T = R.from_rotvec(dx_18[6:9])
        self.x[6:10] = (dq_T * R_T).as_quat()

        dq_off = R.from_rotvec(dx_18[15:18])
        self.x[16:20] = (dq_off * R_off).as_quat()

        # Covariance update, back to 20D
        I_KH = np.eye(18) - K_18 @ H_18
        P_18_new = I_KH @ P_18 @ I_KH.T + K_18 @ self.R_6d @ K_18.T

        self.P = E @ P_18_new @ E.T
        self.normalize_quaternion()

    def get_state(self):
        pos = self.x[0:3]
        quat = self.x[6:10]
        state_omega = self.x[10:13]
        return pos, quat, state_omega

    def normalize_quaternion(self):
        q = self.x[6:10]
        norm = np.linalg.norm(q)
        if norm > 1e-6:
            self.x[6:10] /= norm
        else:
            self.x[6:10] = np.array([0.0, 0.0, 0.0, 1.0])

        q_off = self.x[16:20]
        norm_off = np.linalg.norm(q_off)
        if norm_off > 1e-6:
            self.x[16:20] /= norm_off
        else:
            self.x[16:20] = np.array([0.0, 0.0, 0.0, 1.0])


# ─────────────────────────────────────────────────────────────────────────────
# Node
# ─────────────────────────────────────────────────────────────────────────────
class EKFBackEnd(Node):
    def __init__(self):
        super().__init__('ekf_back_end')

        # ── Parameters ────────────────────────────────────────
        self.declare_parameter('pose_topic',           '/estimation/target_pose_rel')
        self.declare_parameter('target_pos_abs_topic', '/estimation/target_position_abs')
        self.declare_parameter('chaser_namespace',     'crackle')
        self.declare_parameter('publish_ready',        True)
        # Fallback ONLY -- used if P[10:13,10:13] is ever non-finite
        self.declare_parameter('fixed_omega_variance', 1e-4)
        self.declare_parameter('abs_pos_stale_sec',    0.2)
        # Readiness criterion
        self.declare_parameter('ready_sigma_thresh',    0.01)   # rad/s
        self.declare_parameter('ready_hold_sec',        5.0)
        self.declare_parameter('ready_omega_delta',     0.01)   # rad/s
        self.declare_parameter('ready_min_elapsed_sec', 10.0)
        self.declare_parameter('ready_timeout_sec',     120.0)

        pose_topic           = self.get_parameter('pose_topic').value
        target_pos_abs_topic = self.get_parameter('target_pos_abs_topic').value
        chaser_ns            = self.get_parameter('chaser_namespace').value
        self.PUBLISH_READY   = self.get_parameter('publish_ready').value
        self.FIXED_OMEGA_VAR = self.get_parameter('fixed_omega_variance').value
        self.ABS_POS_STALE_SEC = self.get_parameter('abs_pos_stale_sec').value

        self.READY_SIGMA_THRESH    = self.get_parameter('ready_sigma_thresh').value
        self.READY_HOLD_SEC        = self.get_parameter('ready_hold_sec').value
        self.READY_OMEGA_DELTA     = self.get_parameter('ready_omega_delta').value
        self.READY_MIN_ELAPSED_SEC = self.get_parameter('ready_min_elapsed_sec').value
        self.READY_TIMEOUT_SEC     = self.get_parameter('ready_timeout_sec').value

        self.ekf = TumblingEKF(dt=0.033)

        # ── Chaser odometry state ──────────────────────────────
        self.chaser_t_W = np.zeros(3)
        self.chaser_R_W = np.eye(3)
        self.has_chaser_odom = False

        # ── Anchors / absolute position / readiness (set in _reset_state) ──
        # Position is re-anchored every frame from target_position_abs; only
        # the orientation is chained from the registration deltas.
        self._reset_state()

        # ── Subscribers & Publishers ──────────────────────────
        self.sub_pose = self.create_subscription(
            PoseStamped, pose_topic, self.callback_pose, qos_profile_sensor_data)

        self.sub_chaser_odom = self.create_subscription(
            VehicleOdometry,
            f'/{chaser_ns}/fmu/out/vehicle_odometry',
            self.callback_chaser_odom,
            qos_profile_sensor_data)

        self.sub_target_pos_abs = self.create_subscription(
            PointStamped, target_pos_abs_topic,
            self.callback_target_pos_abs, qos_profile_sensor_data)

        self.pub_omega = self.create_publisher(
            TwistWithCovarianceStamped, '/estimation/omega', qos_profile_sensor_data)
        self.pub_omega_avg = self.create_publisher(
            TwistWithCovarianceStamped, '/estimation/omega_ready_avg', qos_profile_sensor_data)
        self.pub_pose_abs = self.create_publisher(
            PoseStamped, '/estimation/target_pose_abs', qos_profile_sensor_data)
        self.pub_ready = self.create_publisher(Bool, '/estimation/ready', 10)
        self.pub_compute_time = self.create_publisher(Float64, '/estimation/compute_time', 10)

        self.get_logger().info(
            f'ekf_back_end started. pose_topic={pose_topic}, '
            f'target_pos_abs_topic={target_pos_abs_topic}, '
            f'publish_ready={self.PUBLISH_READY}')

        # Last: may call _on_enable() immediately (autostart)
        self.tracking = TrackingEnable(self, self._on_enable, self._on_disable)

    # ─────────────────────────────────────────────────────────
    # Start / stop
    # ─────────────────────────────────────────────────────────
    def _reset_state(self):
        """Full reset on every tracking enable: filter state (x, P), anchors,
        absolute position and readiness."""
        self.ekf.reset()
        self.t_G_Chaser_prev = None
        self.R_G_Chaser_prev = None
        self.is_first_scan = True
        self.t_target_abs_W = None
        self.abs_pos_stamp = None
        self.has_abs_pos = False
        self.prev_time = None

        self._start_time = None
        self._ready_since = None
        self._ready_since_omega = None
        self._timeout_warned = False
        self._dwell_omega_buffer = []
        self._latest_omega_cov = None

    def _on_enable(self):
        self.get_logger().info('Resetting full EKF state.')
        self._reset_state()

    def _on_disable(self):
        if self.PUBLISH_READY:
            self.pub_ready.publish(Bool(data=False))

    # ─────────────────────────────────────────────────────────
    # Callbacks
    # ─────────────────────────────────────────────────────────
    def callback_chaser_odom(self, msg: VehicleOdometry):
        self.chaser_t_W, self.chaser_R_W = px4_odometry_to_enu(msg)
        self.has_chaser_odom = True

    def callback_target_pos_abs(self, msg: PointStamped):
        """Absolute target position (map frame) from range_bearing."""
        self.t_target_abs_W = np.array([
            msg.point.x, msg.point.y, msg.point.z
        ])
        self.abs_pos_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.has_abs_pos = True

    def callback_pose(self, msg: PoseStamped):
        if not self.has_chaser_odom:
            self.get_logger().warn('Waiting for Chaser Odometry...', throttle_duration_sec=2.0)
            return

        curr_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # ── Step 0: parse registration delta ──────────────────
        delta_t_raw = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z
        ])
        delta_R_raw = R.from_quat([
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w
        ])

        # ── Step 1: seed on first scan ────────────────────────
        # Orientation anchor = identity (range_bearing has no orientation),
        # i.e. scan 0 is treated as aligned with the chaser frame.
        if self.is_first_scan:
            if not self.has_abs_pos:
                self.get_logger().warn(
                    'First scan arrived but no target_position_abs yet — waiting to anchor.',
                    throttle_duration_sec=2.0)
                return
            self.t_G_Chaser_prev = None
            self.R_G_Chaser_prev = R.identity()
            self.is_first_scan = False
            self.get_logger().info(
                f'First scan anchored. abs_pos_W={self.t_target_abs_W.tolist()}')

        # ── Step 2: chain orientation delta ───────────────────
        R_G_Chaser_curr = self.R_G_Chaser_prev * delta_R_raw

        # Chaser-frame position, only used as the stale-position fallback
        if self.t_G_Chaser_prev is not None:
            t_G_Chaser_curr = self.t_G_Chaser_prev + self.R_G_Chaser_prev.apply(delta_t_raw)
        else:
            # First real frame after seed: bootstrap from abs pos
            t_chaser_W_boot = self.chaser_t_W.copy()
            R_chaser_W_boot = R.from_matrix(self.chaser_R_W.copy())
            t_G_Chaser_curr = R_chaser_W_boot.inv().apply(
                self.t_target_abs_W - t_chaser_W_boot)

        # ── Step 3: position from target_position_abs ─────────
        t_chaser_W = self.chaser_t_W.copy()
        R_chaser_W_sci = R.from_matrix(self.chaser_R_W.copy())

        using_abs_position = False
        if self.has_abs_pos and self.abs_pos_stamp is not None:
            abs_age = abs(curr_time - self.abs_pos_stamp)
            if abs_age < self.ABS_POS_STALE_SEC:
                t_G_W = self.t_target_abs_W.copy()
                using_abs_position = True
            else:
                t_G_W = t_chaser_W + R_chaser_W_sci.apply(t_G_Chaser_curr)
                self.get_logger().warn(
                    f'target_position_abs stale ({abs_age:.3f}s > {self.ABS_POS_STALE_SEC}s) — '
                    f'falling back to registration delta for position.',
                    throttle_duration_sec=1.0)
        else:
            t_G_W = t_chaser_W + R_chaser_W_sci.apply(t_G_Chaser_curr)

        # ── Step 4: orientation into world frame ──────────────
        R_G_W_sci = R_chaser_W_sci * R_G_Chaser_curr
        q_G_W = R_G_W_sci.as_quat()

        z_meas = np.concatenate([t_G_W, q_G_W])

        # ── Step 5: initialise on the first real frame ────────
        if self.prev_time is None:
            self.prev_time = curr_time
            self.ekf.x[0:3] = t_G_W
            self.ekf.x[6:10] = q_G_W
            self.t_G_Chaser_prev = t_G_Chaser_curr.copy()
            self.R_G_Chaser_prev = R_G_Chaser_curr
            self.get_logger().info(
                f'EKF initialised. t_G_W={t_G_W.tolist()}, '
                f'abs_pos_anchored={using_abs_position}')
            return

        dt = curr_time - self.prev_time
        if dt <= 0.001:
            return
        self.ekf.dt = dt

        t0 = time.perf_counter()
        self.ekf.predict()
        self.ekf.update_primary(z_meas)
        elapsed = time.perf_counter() - t0
        self.pub_compute_time.publish(Float64(data=elapsed))

        _, _, state_omega = self.ekf.get_state()

        # 3x3 marginal covariance of omega from P; fixed fallback if degenerate
        omega_cov = self.ekf.P[10:13, 10:13]
        if not np.all(np.isfinite(omega_cov)):
            self.get_logger().warn('EKF omega covariance non-finite — using fixed fallback.')
            omega_cov = np.eye(3) * self.FIXED_OMEGA_VAR

        self._publish_omega(state_omega, omega_cov, msg.header.stamp)
        self._publish_pose_abs(msg.header.stamp)

        now = self.get_clock().now().nanoseconds / 1e9
        self._update_readiness(np.asarray(state_omega, dtype=float), omega_cov, now)

        self.prev_time = curr_time
        self.t_G_Chaser_prev = t_G_Chaser_curr.copy()
        self.R_G_Chaser_prev = R_G_Chaser_curr

    # ─────────────────────────────────────────────────────────
    # Publishers
    # ─────────────────────────────────────────────────────────
    def _publish_omega(self, state_omega, omega_cov, stamp):
        msg = TwistWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'object_frame'
        msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z = \
            map(float, state_omega)
        cov = np.zeros((6, 6))
        cov[3:6, 3:6] = omega_cov   # ROS Twist covariance order: [linear(3), angular(3)]
        msg.twist.covariance = cov.flatten().tolist()
        self.pub_omega.publish(msg)

    def _publish_pose_abs(self, stamp):
        """Filtered target pose from the EKF state (x[0:3], x[6:10])."""
        p_T = self.ekf.x[0:3]
        q_T = self.ekf.x[6:10]
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, p_T)
        msg.pose.orientation.x, msg.pose.orientation.y, \
            msg.pose.orientation.z, msg.pose.orientation.w = map(float, q_T)
        self.pub_pose_abs.publish(msg)

    def _publish_omega_avg(self, avg_omega: np.ndarray, omega_cov):
        msg = TwistWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'object_frame'
        msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z = \
            map(float, avg_omega)
        cov = np.zeros((6, 6))
        if omega_cov is not None:
            cov[3:6, 3:6] = omega_cov
        msg.twist.covariance = cov.flatten().tolist()
        self.pub_omega_avg.publish(msg)

    # ─────────────────────────────────────────────────────────
    # Readiness (same logic as gtsam_back_end)
    # ─────────────────────────────────────────────────────────
    def _update_readiness(self, omega: np.ndarray, omega_cov: np.ndarray, now: float):
        if self._start_time is None:
            self._start_time = now
        elapsed_total = now - self._start_time

        self._latest_omega_cov = omega_cov

        sigma_ready = float(np.sqrt(max(np.max(np.linalg.eigvalsh(omega_cov)), 0.0)))
        below_threshold = sigma_ready < self.READY_SIGMA_THRESH

        if not below_threshold:
            self._ready_since = None
            self._ready_since_omega = None
            self._dwell_omega_buffer = []
        elif self._ready_since is None:
            self._ready_since = now
            self._ready_since_omega = omega.copy()
            self._dwell_omega_buffer = [omega.copy()]
        else:
            self._dwell_omega_buffer.append(omega.copy())

        ready = False
        if self._ready_since is not None:
            dwell = now - self._ready_since
            omega_delta = float(np.linalg.norm(omega - self._ready_since_omega))
            if (dwell >= self.READY_HOLD_SEC
                    and omega_delta < self.READY_OMEGA_DELTA
                    and elapsed_total >= self.READY_MIN_ELAPSED_SEC):
                ready = True

        if self._dwell_omega_buffer:
            avg_omega = np.mean(self._dwell_omega_buffer, axis=0)
            self._publish_omega_avg(avg_omega, self._latest_omega_cov)

        ready = ready and self.tracking.enabled

        if (self.PUBLISH_READY and elapsed_total >= self.READY_TIMEOUT_SEC
                and not ready and not self._timeout_warned):
            self.get_logger().error(
                f'Readiness timeout ({self.READY_TIMEOUT_SEC}s) without convergence — '
                f'sigma={sigma_ready:.4f} rad/s (threshold={self.READY_SIGMA_THRESH}).')
            self._timeout_warned = True

        if self.PUBLISH_READY and self.tracking.enabled:
            self.pub_ready.publish(Bool(data=bool(ready)))


def main(args=None):
    rclpy.init(args=args)
    node = EKFBackEnd()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # rclpy's SIGINT handler may already have shut the context down.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
