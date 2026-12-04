"""
gtsam_back_end.py
-----------------
GTSAM fixed-lag smoother that estimates the pose and angular velocity of the
tumbling target from the front end's frame-to-frame registration.

Factor graph
  X(k)  Pose3    target pose in the map frame at step k
  V(k)  Vector3  target angular velocity at step k

  BetweenFactorPose3          X(k-1) -> X(k) from the registration delta
  KinematicPoseFactor         links X(k-1), X(k), V(k-1) via Exp(V * dt)
  EulerAngularVelocityFactor  V(k-1) -> V(k), torque-free Euler equations
                              (real target inertia, or equal inertia =
                              constant omega with euler_equal_inertia:=true)

Inputs
  /estimation/target_pose_rel          PoseStamped   registration delta (front end)
  /estimation/target_position_abs      PointStamped  drift-free target position, map (range_bearing)
  /{chaser_namespace}/fmu/out/vehicle_odometry       chaser pose (PX4 NED -> ENU)
  /tracking/enable                     Bool          start/stop (latched), see utils/tracking_enable.py

Outputs (backend-agnostic names, same as ekf_back_end)
  /estimation/omega            TwistWithCovarianceStamped  optimised omega + marginal covariance
  /estimation/omega_ready_avg  TwistWithCovarianceStamped  omega averaged over the readiness dwell window
  /estimation/target_pose_abs  PoseStamped (map)           optimised target pose
  /estimation/ready            Bool                        omega converged (publish_ready:=true)
  /estimation/compute_time     Float64                     smoother update time [s]

Naming: R_A_B / t_A_B = rotation / position of frame A expressed in frame B.
  G = target, Chaser = chaser body, W = map (ENU). E.g. t_G_W = target position
  in the map. See docs/NODES.md "Frames and naming".

Frames / limitations
  - Position in target_pose_abs is target_position_abs (absolute, drift-free),
    published as is; it is not a factor in the graph (see docs/KNOWN_ISSUES.md).
  - Attitude is chained from registration deltas and starts at identity (in
    the chaser frame) at the first scan, so it is relative to tracking start.
  - The front ends publish the delta in an FRD-style chaser frame while the
    chaser odometry is ENU/FLU, so target_pose_abs attitude mixes both
    conventions. omega is FRD-signed. See docs/KNOWN_ISSUES.md.

Sample usage
    ros2 run visual_pose_estimator gtsam_back_end --ros-args \\
        --params-file $(ros2 pkg prefix visual_pose_estimator)/share/visual_pose_estimator/config/params.yaml

    # start disabled, enable later:
    ros2 run visual_pose_estimator gtsam_back_end --ros-args -p autostart:=false
    ros2 topic pub --once --qos-durability transient_local /tracking/enable std_msgs/msg/Bool "{data: true}"
"""

import time

import gtsam
import numpy as np
import rclpy
from gtsam import symbol_shorthand
from geometry_msgs.msg import PoseStamped, TwistWithCovarianceStamped, PointStamped
from px4_msgs.msg import VehicleOdometry
from rclpy.node import Node
from rclpy.qos import (qos_profile_sensor_data, QoSProfile,
                       QoSReliabilityPolicy, QoSHistoryPolicy,
                       QoSDurabilityPolicy)
from scipy.spatial.transform import Rotation as R_sci
from std_msgs.msg import Bool, Float64

# The fixed-lag smoother lives in gtsam_unstable up to 4.2 and moved into
# gtsam in 4.3 (the first release with aarch64 wheels on PyPI).
try:
    from gtsam_unstable import (IncrementalFixedLagSmoother,
                                FixedLagSmootherKeyTimestampMap)
except (ImportError, AttributeError):
    from gtsam import (IncrementalFixedLagSmoother,
                       FixedLagSmootherKeyTimestampMap)

from visual_pose_estimator.utils.frames import px4_odometry_to_enu
from visual_pose_estimator.utils.tracking_enable import TrackingEnable

X = symbol_shorthand.X   # Pose3: target pose at step k
V = symbol_shorthand.V   # Vector3: angular velocity at step k

# Inertia of the DISCOWER target body (kg·m²), the same values as ekf_back_end.
# Euler's equations assume omega in the target's principal axes, but V(k) is in
# the chaser frame: the real values are only right if those axes line up.
# euler_equal_inertia:=true uses the mean on all three axes instead, which
# zeroes the cross-axis coupling (constant omega; the thesis runs did this).
# For a spin about one axis both give the same result.
_INERTIA_TRUE = (509888141.50 / 10E9,    # Ixx 0.050989 kg·m²
                 297513986.77 / 10E9,    # Iyy 0.029751 kg·m²
                 559572824.72 / 10E9)    # Izz 0.055957 kg·m²
_INERTIA_EQUAL = (sum(_INERTIA_TRUE) / 3.0,) * 3


# ─────────────────────────────────────────────────────────────────────────────
# Factor: KinematicPoseFactor
# Links X(k-1), X(k), V(k-1) via the rotation exponential map.
# ─────────────────────────────────────────────────────────────────────────────
class KinematicPoseFactor:
    """
    Residual: pred_x2.localCoordinates(x2) where
              pred_x2 = x1.compose(Exp(v1 * dt))
    Jacobians: numerical.
    """
    def __init__(self, key_x1, key_x2, key_v1, dt):
        self.key_x1, self.key_x2, self.key_v1 = key_x1, key_x2, key_v1
        self.dt = dt

    def __call__(self, this, values, H):
        x1 = values.atPose3(self.key_x1)
        x2 = values.atPose3(self.key_x2)
        v1 = values.atVector(self.key_v1)

        pred_rot   = gtsam.Rot3.Expmap(v1 * self.dt)
        delta_pose = gtsam.Pose3(pred_rot, gtsam.Point3(0.0, 0.0, 0.0))
        pred_x2    = x1.compose(delta_pose)
        error      = pred_x2.localCoordinates(x2)

        if H is not None:
            eps = 1e-5
            for j, (key, dim) in enumerate([(x1, 6), (x2, 6), (v1, 3)]):
                mat = np.zeros((6, dim))
                for i in range(dim):
                    delta = np.zeros(dim); delta[i] = eps
                    if dim == 6:
                        pert = key.retract(delta)
                        if j == 0:
                            e_p = pert.compose(delta_pose).localCoordinates(x2)
                        else:
                            e_p = pred_x2.localCoordinates(pert)
                    else:
                        v_p = key + delta
                        r_p = gtsam.Rot3.Expmap(v_p * self.dt)
                        e_p = x1.compose(
                            gtsam.Pose3(r_p, gtsam.Point3(0, 0, 0))
                        ).localCoordinates(x2)
                    mat[:, i] = (e_p - error) / eps
                H[j] = mat
        return error


# ─────────────────────────────────────────────────────────────────────────────
# Factor: EulerAngularVelocityFactor
# Torque-free Euler equations (same model as the EKF):
#   ω̇_x = -(Iyy - Izz) / Ixx · ω_y · ω_z
#   ω̇_y = -(Izz - Ixx) / Iyy · ω_z · ω_x
#   ω̇_z = -(Ixx - Iyy) / Izz · ω_x · ω_y
#   ω(k) = ω(k-1) + ω̇(ω(k-1)) · dt
# Residual: r = V(k) - [V(k-1) + ω̇(V(k-1)) · dt]
# ─────────────────────────────────────────────────────────────────────────────
class EulerAngularVelocityFactor:
    """Binary factor on V(k-1) and V(k)."""
    def __init__(self, key_v1, key_v2, dt, inertia=_INERTIA_TRUE):
        self.key_v1 = key_v1
        self.key_v2 = key_v2
        self.dt  = dt
        self.Ixx, self.Iyy, self.Izz = inertia

    def _euler_step(self, w: np.ndarray) -> np.ndarray:
        wx, wy, wz = w[0], w[1], w[2]
        dw = np.array([
            -(self.Iyy - self.Izz) / self.Ixx * wy * wz,
            -(self.Izz - self.Ixx) / self.Iyy * wz * wx,
            -(self.Ixx - self.Iyy) / self.Izz * wx * wy,
        ])
        return w + dw * self.dt

    def __call__(self, this, values, H):
        v1 = values.atVector(self.key_v1)   # ω at k-1
        v2 = values.atVector(self.key_v2)   # ω at k

        v1_pred = self._euler_step(v1)
        error   = v2 - v1_pred              # (3,)

        if H is not None:
            eps = 1e-5
            # Jacobian w.r.t. V(k-1): numerical
            mat_v1 = np.zeros((3, 3))
            for i in range(3):
                delta       = np.zeros(3)
                delta[i]    = eps
                v1_pert_pred = self._euler_step(v1 + delta)
                mat_v1[:, i] = ((v2 - v1_pert_pred) - error) / eps
            H[0] = mat_v1

            # Jacobian w.r.t. V(k): identity
            H[1] = np.eye(3)

        return error


# ─────────────────────────────────────────────────────────────────────────────
# Node
# ─────────────────────────────────────────────────────────────────────────────
class GTSAMBackEnd(Node):
    def __init__(self):
        super().__init__('gtsam_back_end')

        # ── Parameters ────────────────────────────────────────
        self.declare_parameter('pose_topic',           '/estimation/target_pose_rel')
        self.declare_parameter('target_pos_abs_topic', '/estimation/target_position_abs')
        self.declare_parameter('chaser_namespace',     'crackle')
        self.declare_parameter('publish_ready',        True)
        self.declare_parameter('smoother_lag',         1.0)
        self.declare_parameter('relinearize_threshold', 0.01)
        self.declare_parameter('abs_pos_stale_sec',    0.2)
        # Noise models
        self.declare_parameter('odometry_sigmas',  [0.022, 0.022, 0.022, 0.1, 0.1, 0.1])  # rot [rad], trans [m]
        self.declare_parameter('kinematic_sigmas', [0.05, 0.05, 0.05, 0.5, 0.5, 0.5])     # rot [rad], trans [m]
        self.declare_parameter('euler_sigma',      0.01)
        self.declare_parameter('euler_equal_inertia', False)   # True = constant omega (thesis)
        self.declare_parameter('prior_pose_sigma', 1e-3)
        self.declare_parameter('prior_omega_sigma', 0.05)
        # Readiness criterion
        self.declare_parameter('ready_sigma_thresh',    2.01)
        self.declare_parameter('ready_hold_sec',        5.0)
        self.declare_parameter('ready_omega_delta',     2.01)
        self.declare_parameter('ready_min_elapsed_sec', 10.0)
        self.declare_parameter('ready_timeout_sec',     120.0)

        pose_topic           = self.get_parameter('pose_topic').value
        target_pos_abs_topic = self.get_parameter('target_pos_abs_topic').value
        chaser_ns            = self.get_parameter('chaser_namespace').value
        self.PUBLISH_READY   = self.get_parameter('publish_ready').value
        self.SMOOTHER_LAG    = self.get_parameter('smoother_lag').value
        self.RELIN_THRESH    = self.get_parameter('relinearize_threshold').value
        self.ABS_POS_STALE_SEC = self.get_parameter('abs_pos_stale_sec').value

        self.READY_SIGMA_THRESH    = self.get_parameter('ready_sigma_thresh').value
        self.READY_HOLD_SEC        = self.get_parameter('ready_hold_sec').value
        self.READY_OMEGA_DELTA     = self.get_parameter('ready_omega_delta').value
        self.READY_MIN_ELAPSED_SEC = self.get_parameter('ready_min_elapsed_sec').value
        self.READY_TIMEOUT_SEC     = self.get_parameter('ready_timeout_sec').value

        self.noise_odometry = gtsam.noiseModel.Diagonal.Sigmas(
            np.array(self.get_parameter('odometry_sigmas').value, dtype=float))
        self.noise_kinematic = gtsam.noiseModel.Diagonal.Sigmas(
            np.array(self.get_parameter('kinematic_sigmas').value, dtype=float))
        self.noise_euler = gtsam.noiseModel.Isotropic.Sigma(
            3, self.get_parameter('euler_sigma').value)
        self.PRIOR_POSE_SIGMA  = self.get_parameter('prior_pose_sigma').value
        self.PRIOR_OMEGA_SIGMA = self.get_parameter('prior_omega_sigma').value
        self.inertia = (_INERTIA_EQUAL if self.get_parameter('euler_equal_inertia').value
                        else _INERTIA_TRUE)

        # ── Chaser odometry state ──────────────────────────────
        self.chaser_t_W = np.zeros(3)
        self.chaser_R_W = np.eye(3)
        self.has_chaser_odom = False

        # ── Estimation state (set in _reset_state) ────────────
        self.graph             = gtsam.NonlinearFactorGraph()
        self.initial_estimates = gtsam.Values()
        self._reset_state()

        # ── Subscribers ───────────────────────────────────────
        qos_px4 = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST, depth=0)

        self.sub_pose = self.create_subscription(
            PoseStamped, pose_topic,
            self.callback_target_pose, qos_profile_sensor_data)

        self.sub_chaser_odom = self.create_subscription(
            VehicleOdometry,
            f'/{chaser_ns}/fmu/out/vehicle_odometry',
            self.callback_chaser_odom, qos_px4)

        self.sub_target_pos_abs = self.create_subscription(
            PointStamped, target_pos_abs_topic,
            self.callback_target_pos_abs, qos_profile_sensor_data)

        # ── Publishers ────────────────────────────────────────
        self.pub_omega = self.create_publisher(
            TwistWithCovarianceStamped, '/estimation/omega',
            qos_profile_sensor_data)
        self.pub_omega_avg = self.create_publisher(
            TwistWithCovarianceStamped, '/estimation/omega_ready_avg',
            qos_profile_sensor_data)
        self.pub_target_pose_abs = self.create_publisher(
            PoseStamped, '/estimation/target_pose_abs',
            qos_profile_sensor_data)
        self.pub_ready = self.create_publisher(Bool, '/estimation/ready', 10)
        self.pub_compute_time = self.create_publisher(
            Float64, '/estimation/compute_time', 10)

        self.get_logger().info(
            f'gtsam_back_end started. pose_topic={pose_topic}, '
            f'target_pos_abs_topic={target_pos_abs_topic}, '
            f'publish_ready={self.PUBLISH_READY}, '
            f'inertia={[round(i, 6) for i in self.inertia]}')

        # Last: may call _on_enable() immediately (autostart)
        self.tracking = TrackingEnable(self, self._on_enable, self._on_disable)

    # ─────────────────────────────────────────────────────────
    # Start / stop
    # ─────────────────────────────────────────────────────────
    def _reset_state(self):
        """Full estimator reset, on every tracking enable."""
        # Orientation anchor and absolute position
        self.R_G_Chaser_prev = None
        self.t_G_Chaser_prev = None
        self.is_first_scan   = True
        self._graph_initialised    = False
        self._rodrigues_omega_seed = np.zeros(3)
        self.t_target_abs_W  = None
        self.abs_pos_stamp   = None
        self.has_abs_pos     = False

        # Smoother
        self.step            = 0
        self.last_opt_pose   = None
        self.t_G_W_pub       = None   # position published in target_pose_abs
        self.last_opt_omega  = np.zeros(3)
        self.prev_stamp      = None
        self.cumulative_time = 0.0
        self.graph.resize(0)
        self.initial_estimates.clear()
        params = gtsam.ISAM2Params()
        params.setRelinearizeThreshold(self.RELIN_THRESH)
        self.smoother = IncrementalFixedLagSmoother(
            self.SMOOTHER_LAG, params)

        # Readiness tracking
        self._start_time         = None
        self._ready_since        = None
        self._ready_since_omega  = None
        self._timeout_warned     = False
        self._dwell_omega_buffer = []
        self._latest_omega_cov   = None

    def _on_enable(self):
        self.get_logger().info('Resetting full GTSAM state.')
        self._reset_state()

    def _on_disable(self):
        if self.PUBLISH_READY:
            self.pub_ready.publish(Bool(data=False))

    # ─────────────────────────────────────────────────────────
    # Callbacks
    # ─────────────────────────────────────────────────────────
    def callback_chaser_odom(self, msg: VehicleOdometry):
        if msg.pose_frame != 1:
            self.get_logger().warn(
                f'chaser odom pose_frame={msg.pose_frame} ≠ POSE_FRAME_NED(1)',
                throttle_duration_sec=10.0)
        self.chaser_t_W, self.chaser_R_W = px4_odometry_to_enu(msg)
        self.has_chaser_odom = True

    def callback_target_pos_abs(self, msg: PointStamped):
        """Absolute target position (map frame) from range_bearing."""
        self.t_target_abs_W = np.array([
            msg.point.x, msg.point.y, msg.point.z])
        self.abs_pos_stamp = (msg.header.stamp.sec
                              + msg.header.stamp.nanosec * 1e-9)
        self.has_abs_pos = True

    def callback_target_pose(self, msg: PoseStamped):
        if not self.has_chaser_odom:
            self.get_logger().warn(
                'Waiting for chaser odometry...', throttle_duration_sec=2.0)
            return

        curr_stamp = (msg.header.stamp.sec
                      + msg.header.stamp.nanosec * 1e-9)

        # ── Step 0: parse registration delta ──────────────────
        delta_t_raw = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z])
        delta_R_raw = R_sci.from_quat([
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w])

        # ── Step 1: seed on first scan ────────────────────────
        if self.is_first_scan:
            if not self.has_abs_pos:
                self.get_logger().warn(
                    'First scan — waiting for target_position_abs anchor.',
                    throttle_duration_sec=2.0)
                return
            self.R_G_Chaser_prev = R_sci.identity()
            self.t_G_Chaser_prev = None   # bootstrapped below on first real frame
            self.is_first_scan   = False
            self.get_logger().info(
                f'First scan anchored. abs_pos_W={self.t_target_abs_W.tolist()}')

        # ── Step 2: chain orientation delta ───────────────────
        R_G_Chaser_curr = self.R_G_Chaser_prev * delta_R_raw

        t_chaser_W      = self.chaser_t_W.copy()
        R_chaser_W_sci  = R_sci.from_matrix(self.chaser_R_W.copy())

        if self.t_G_Chaser_prev is not None:
            t_G_Chaser_curr = (self.t_G_Chaser_prev
                               + self.R_G_Chaser_prev.apply(delta_t_raw))
        else:
            # First real frame: bootstrap chaser-frame position from abs pos
            t_G_Chaser_curr = R_chaser_W_sci.inv().apply(
                self.t_target_abs_W - t_chaser_W)

        # ── Step 3: position from target_position_abs ─────────
        if self.has_abs_pos and self.abs_pos_stamp is not None:
            age = abs(curr_stamp - self.abs_pos_stamp)
            if age < self.ABS_POS_STALE_SEC:
                t_G_W = self.t_target_abs_W.copy()
            else:
                t_G_W = t_chaser_W + R_chaser_W_sci.apply(t_G_Chaser_curr)
                self.get_logger().warn(
                    f'target_position_abs stale ({age:.3f}s) — '
                    f'falling back to registration delta.',
                    throttle_duration_sec=1.0)
        else:
            t_G_W = t_chaser_W + R_chaser_W_sci.apply(t_G_Chaser_curr)
        self.t_G_W_pub = t_G_W

        # ── Step 4: orientation into world frame ──────────────
        R_G_W_sci  = R_chaser_W_sci * R_G_Chaser_curr
        q_G_W      = R_G_W_sci.as_quat()              # [x,y,z,w]

        # ── Step 5: initialise graph — deferred to frame 2 ───
        # V(0) is seeded from the Rodrigues omega (delta_R / dt), which needs
        # dt -> frame 1 only stores the timestamp and anchors.
        if self.prev_stamp is None:
            self.prev_stamp      = curr_stamp
            self.t_G_Chaser_prev = t_G_Chaser_curr.copy()
            self.R_G_Chaser_prev = R_G_Chaser_curr
            return

        dt = curr_stamp - self.prev_stamp
        if dt <= 0.001:
            return
        self.cumulative_time += dt

        # Rodrigues omega in rad/s (chaser body frame), from frame 2 onward.
        rodrigues_omega = delta_R_raw.as_rotvec() / dt

        if not self._graph_initialised:
            # Frame 2: seed V(0), run the first optimisation.
            self._rodrigues_omega_seed = rodrigues_omega.copy()
            self._add_priors(t_G_W, q_G_W)
            self._optimize_and_publish(msg.header.stamp)
            self._graph_initialised = True
            self.step += 1
            # Advance anchors — factors start from frame 3.
            self.prev_stamp      = curr_stamp
            self.t_G_Chaser_prev = t_G_Chaser_curr.copy()
            self.R_G_Chaser_prev = R_G_Chaser_curr
            return

        # ── Step 6: delta_pose for the odometry factor ────────
        qb = delta_R_raw.as_quat()   # [x,y,z,w]
        delta_pose = gtsam.Pose3(
            gtsam.Rot3.Quaternion(qb[3], qb[0], qb[1], qb[2]),
            gtsam.Point3(*delta_t_raw))

        # ── Step 7: add factors, optimise ─────────────────────
        self._add_factors(delta_pose, dt)
        self._optimize_and_publish(msg.header.stamp)

        # ── Step 8: advance anchors ───────────────────────────
        self.prev_stamp      = curr_stamp
        self.t_G_Chaser_prev = t_G_Chaser_curr.copy()
        self.R_G_Chaser_prev = R_G_Chaser_curr
        self.step += 1

    # ─────────────────────────────────────────────────────────
    # Graph management
    # ─────────────────────────────────────────────────────────
    def _add_priors(self, t_G_W: np.ndarray, q_G_W: np.ndarray):
        """X(0) from the first measurement, V(0) from the Rodrigues omega."""
        init_rot  = gtsam.Rot3.Quaternion(
            q_G_W[3], q_G_W[0], q_G_W[1], q_G_W[2])
        init_pose = gtsam.Pose3(init_rot, gtsam.Point3(*t_G_W))
        self.graph.add(gtsam.PriorFactorPose3(
            X(0), init_pose,
            gtsam.noiseModel.Isotropic.Sigma(6, self.PRIOR_POSE_SIGMA)))
        self.initial_estimates.insert(X(0), init_pose)
        self.last_opt_pose = init_pose

        omega_seed = self._rodrigues_omega_seed.copy()
        self.graph.add(gtsam.PriorFactorVector(
            V(0), omega_seed,
            gtsam.noiseModel.Isotropic.Sigma(3, self.PRIOR_OMEGA_SIGMA)))
        self.initial_estimates.insert(V(0), omega_seed)
        self.last_opt_omega = omega_seed.copy()

        self.get_logger().info(
            f'Priors added. X(0)={t_G_W.tolist()}, V(0)={omega_seed.tolist()}')

    def _add_factors(self, delta_pose: gtsam.Pose3, dt: float):
        s = self.step

        # Odometry: registration delta X(k-1) -> X(k)
        self.graph.add(gtsam.BetweenFactorPose3(
            X(s-1), X(s), delta_pose, self.noise_odometry))

        # Kinematic: X(k-1), X(k), V(k-1) via Exp(ω·dt)
        keys_kin = gtsam.KeyVector([X(s-1), X(s), V(s-1)])
        self.graph.add(gtsam.CustomFactor(
            self.noise_kinematic, keys_kin,
            KinematicPoseFactor(X(s-1), X(s), V(s-1), dt)))

        # Euler angular velocity: V(k-1) -> V(k)
        keys_euler = gtsam.KeyVector([V(s-1), V(s)])
        self.graph.add(gtsam.CustomFactor(
            self.noise_euler, keys_euler,
            EulerAngularVelocityFactor(V(s-1), V(s), dt, self.inertia)))

        # Initial estimates for the new variables
        pred_pose = self.last_opt_pose.compose(delta_pose)
        self.initial_estimates.insert(X(s), pred_pose)
        self.initial_estimates.insert(V(s), self.last_opt_omega.copy())

    # ─────────────────────────────────────────────────────────
    # Optimisation and publishing
    # ─────────────────────────────────────────────────────────
    def _optimize_and_publish(self, stamp):
        timestamps = FixedLagSmootherKeyTimestampMap()
        timestamps.insert((X(self.step), self.cumulative_time))
        timestamps.insert((V(self.step), self.cumulative_time))

        try:
            t0 = time.perf_counter()
            self.smoother.update(
                self.graph, self.initial_estimates, timestamps)
            result  = self.smoother.calculateEstimate()
            elapsed = time.perf_counter() - t0

            self.pub_compute_time.publish(Float64(data=elapsed))

            self.graph.resize(0)
            self.initial_estimates.clear()

            if result.exists(X(self.step)):
                self.last_opt_pose  = result.atPose3(X(self.step))
                self.last_opt_omega = result.atVector(V(self.step))

                try:
                    isam2     = self.smoother.getISAM2()
                    omega_cov = isam2.marginalCovariance(V(self.step))
                except Exception as cov_exc:
                    self.get_logger().warn(
                        f'marginalCovariance failed: {cov_exc}')
                    omega_cov = np.eye(3) * 1e6

                self._publish_omega(self.last_opt_omega, omega_cov, stamp)
                self._publish_pose_abs(self.last_opt_pose, stamp)
                self._update_readiness(
                    self.last_opt_omega, omega_cov,
                    self.get_clock().now().nanoseconds / 1e9)

        except Exception as e:
            self.get_logger().error(f'GTSAM optimisation failed: {e}')
            self.graph.resize(0)
            self.initial_estimates.clear()

    def _publish_omega(self, omega, omega_cov, stamp):
        msg = TwistWithCovarianceStamped()
        msg.header.stamp      = stamp
        msg.header.frame_id   = 'object_frame'
        (msg.twist.twist.angular.x,
         msg.twist.twist.angular.y,
         msg.twist.twist.angular.z) = map(float, omega)
        cov = np.zeros((6, 6))
        cov[3:6, 3:6] = omega_cov
        msg.twist.covariance = cov.flatten().tolist()
        self.pub_omega.publish(msg)

    def _publish_pose_abs(self, pose3: gtsam.Pose3, stamp):
        # Position: this frame's t_G_W (target_position_abs, or the registration
        # fallback when that is stale), not the graph's. The graph is anchored to
        # target_position_abs only at X(0) and its position drifts with the
        # registration translation; attitude and omega come from the graph.
        # Not one joint estimate; see docs/KNOWN_ISSUES.md.
        t = pose3.translation() if self.t_G_W_pub is None else self.t_G_W_pub
        q = pose3.rotation().toQuaternion()
        msg = PoseStamped()
        msg.header.stamp    = stamp
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = \
            float(t[0]), float(t[1]), float(t[2])
        msg.pose.orientation.x = float(q.x())
        msg.pose.orientation.y = float(q.y())
        msg.pose.orientation.z = float(q.z())
        msg.pose.orientation.w = float(q.w())
        self.pub_target_pose_abs.publish(msg)

    def _publish_omega_avg(self, avg_omega: np.ndarray, omega_cov):
        msg = TwistWithCovarianceStamped()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'object_frame'
        (msg.twist.twist.angular.x,
         msg.twist.twist.angular.y,
         msg.twist.twist.angular.z) = map(float, avg_omega)
        cov = np.zeros((6, 6))
        if omega_cov is not None:
            cov[3:6, 3:6] = omega_cov
        msg.twist.covariance = cov.flatten().tolist()
        self.pub_omega_avg.publish(msg)

    # ─────────────────────────────────────────────────────────
    # Readiness (same logic as ekf_back_end)
    # ─────────────────────────────────────────────────────────
    def _update_readiness(self, omega: np.ndarray,
                          omega_cov: np.ndarray, now: float):
        if self._start_time is None:
            self._start_time = now
        elapsed_total = now - self._start_time
        self._latest_omega_cov = omega_cov

        sigma_ready    = float(np.sqrt(
            max(np.max(np.linalg.eigvalsh(omega_cov)), 0.0)))
        below_threshold = sigma_ready < self.READY_SIGMA_THRESH

        if not below_threshold:
            self._ready_since        = None
            self._ready_since_omega  = None
            self._dwell_omega_buffer = []
        elif self._ready_since is None:
            self._ready_since       = now
            self._ready_since_omega = omega.copy()
            self._dwell_omega_buffer = [omega.copy()]
        else:
            self._dwell_omega_buffer.append(omega.copy())

        ready = False
        if self._ready_since is not None:
            dwell       = now - self._ready_since
            omega_delta = float(np.linalg.norm(omega - self._ready_since_omega))
            if (dwell       >= self.READY_HOLD_SEC
                    and omega_delta < self.READY_OMEGA_DELTA
                    and elapsed_total >= self.READY_MIN_ELAPSED_SEC):
                ready = True

        if self._dwell_omega_buffer:
            avg_omega = np.mean(self._dwell_omega_buffer, axis=0)
            self._publish_omega_avg(avg_omega, self._latest_omega_cov)

        ready = ready and self.tracking.enabled

        if (self.PUBLISH_READY
                and elapsed_total >= self.READY_TIMEOUT_SEC
                and not ready and not self._timeout_warned):
            self.get_logger().error(
                f'Readiness timeout ({self.READY_TIMEOUT_SEC}s) — '
                f'sigma={sigma_ready:.4f} rad/s '
                f'(threshold={self.READY_SIGMA_THRESH})')
            self._timeout_warned = True

        if self.PUBLISH_READY and self.tracking.enabled:
            self.pub_ready.publish(Bool(data=bool(ready)))


def main(args=None):
    rclpy.init(args=args)
    node = GTSAMBackEnd()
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
