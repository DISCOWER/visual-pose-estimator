#!/usr/bin/env python3
"""
eval_node.py
------------
Thesis evaluation node: compares the estimated target spin rate (omega z) and
position (x, y) against ground truth in fixed time windows, logs RMSE / std /
bias per method to CSV and plots omega z over the run.

Inputs
  /{gt_namespace}/odom_enu          ground-truth target position (tf_broadcaster, station side)
  target_omega (param)              ground-truth omega, signed like the estimate (FRD):
                                    -0.3 for the sim target spinning at -0.3 rad/s.
                                    Check the sign once against /estimation/omega.
  omega_axis (param)                estimate component compared with target_omega: 'z'
                                    (front view, default) | 'x' (above view: the spin
                                    shows up on the chaser's x axis) | 'y'
  per method (`methods` param):
    primary_backend (default gtsam) -> /estimation/omega, /estimation/compute_time
    rodrigues                       -> /estimation/omega_rodrigues
    any other name m (e.g. ekf with backend:=both)
                                    -> /estimation/{m}/omega, /estimation/{m}/compute_time
  /estimation/target_position_abs   estimated position (shared by all methods)

OFAT tags (domain / ofat_variable / ofat_value / label / trial) are written as
real CSV columns in every row, so analysis never parses filenames.
  - domain: 'sim' or 'real'
  - ofat_variable: variable swept in this run (e.g. 'omega', 'distance'), or ''
  - ofat_value: its value (logged as 0.0 if ofat_variable is '')
  - label: free-text tag, e.g. 'baseline'
  - trial: repeat index
  - eval_time_total: self-exit after this many seconds (<=0: run until Ctrl+C);
    same shutdown path as Ctrl+C, so CSV + chart are always flushed.

Sample usage
    ros2 run visual_pose_estimator eval_node --ros-args \\
        -p eval_window:=10.0 \\
        -p eval_time_total:=120.0 \\
        -p methods:="['gtsam', 'rodrigues']" \\
        -p gt_namespace:=pop \\
        -p log_dir:="$HOME/eval_logs" \\
        -p enable_logging:=true \\
        -p target_omega:=-0.3 \\
        -p domain:=sim \\
        -p ofat_variable:=updatehz -p ofat_value:=30.0 \\
        -p label:=kiss_o0.3_d1.0 -p trial:=0

    # gtsam + ekf side by side (backend:=both):
    ros2 run visual_pose_estimator eval_node --ros-args \\
        -p methods:="['gtsam', 'ekf', 'rodrigues']" -p primary_backend:=gtsam
"""

import csv
import os
import time
from datetime import datetime

import numpy as np
import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped, PointStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64


class EvaluatorNode(Node):

    def __init__(self):
        super().__init__('eval_node')

        self.declare_parameter('eval_window', 10.0)
        self.declare_parameter('eval_time_total', 0.0)
        self.declare_parameter('methods', ['gtsam', 'rodrigues'])
        self.declare_parameter('primary_backend', 'gtsam')   # the one on the generic /estimation/* topics
        self.declare_parameter('gt_namespace', 'pop')
        self.declare_parameter('log_dir', '~/eval_logs')
        self.declare_parameter('run_name', '')
        self.declare_parameter('enable_logging', False)
        self.declare_parameter('target_omega', 0.2)
        self.declare_parameter('omega_axis', 'z')

        # ── OFAT condition tag -- see module docstring ──────────
        self.declare_parameter('domain', 'sim')
        self.declare_parameter('ofat_variable', '')
        self.declare_parameter('ofat_value', 0.0)
        self.declare_parameter('label', 'baseline')
        self.declare_parameter('trial', 0)

        self.window = self.get_parameter('eval_window').value
        self.eval_time_total = self.get_parameter('eval_time_total').value
        self.target_omega = self.get_parameter('target_omega').value
        self.omega_axis = self.get_parameter('omega_axis').value.lower()
        if self.omega_axis not in ('x', 'y', 'z'):
            raise ValueError(f"omega_axis must be 'x', 'y' or 'z', got '{self.omega_axis}'")

        self.methods = list(self.get_parameter('methods').value)
        self.gt_ns = self.get_parameter('gt_namespace').value
        self.log_dir = os.path.expanduser(self.get_parameter('log_dir').value)
        self.primary_backend = self.get_parameter('primary_backend').value
        self.is_logging_enabled = self.get_parameter('enable_logging').value

        self.domain = self.get_parameter('domain').value
        self.ofat_variable = self.get_parameter('ofat_variable').value
        self.ofat_value = self.get_parameter('ofat_value').value
        self.label = self.get_parameter('label').value
        self.trial = self.get_parameter('trial').value

        # Filename built from the condition tag (for browsing only; the CSV
        # columns are the source of truth).
        run_name_extra = self.get_parameter('run_name').value
        name_parts = [self.domain]
        if self.ofat_variable:
            name_parts += [self.ofat_variable, f"{self.ofat_value}"]
        name_parts.append(self.label)
        if self.trial:
            name_parts.append(f"trial{self.trial}")
        if run_name_extra:
            name_parts.append(run_name_extra)
        base_name = "_".join(str(p) for p in name_parts)
        self.run_name = f"{base_name}_{datetime.now().strftime('%Y%m%d_%H%M%S')}"

        if self.is_logging_enabled:
            os.makedirs(self.log_dir, exist_ok=True)

        # ---- Ground truth (target) ----
        self.gt_omega_z = self.target_omega   # constant, from the param (thesis method)
        self.gt_pos_xy = None                 # ENU, from /{gt_ns}/odom_enu

        # ---- Per-method omega buffers (reset every window) ----
        self.omega_err = {m: [] for m in self.methods}     # signed error: est_z - gt_z
        self.compute_time = {m: [] for m in self.methods}  # seconds per frame

        # ---- Position buffers: single backend-independent estimator, not per-method ----
        self.pos_err_x = []
        self.pos_err_y = []

        # ---- Full-run history, kept for the end-of-run chart ----
        self.omega_history = {m: {'t': [], 'gt': [], 'est': []} for m in self.methods}

        self.t_start = time.time()

        # --- Ground truth position ---
        self.create_subscription(
            Odometry, f'/{self.gt_ns}/odom_enu',
            self.gt_odom_cb, qos_profile_sensor_data)

        # --- Per-method omega + compute-time subscriptions ---
        # rodrigues has no compute_time topic (its column stays nan).
        self._subs = []
        for m in self.methods:
            if m == self.primary_backend:
                omega_topic, time_topic = '/estimation/omega', '/estimation/compute_time'
            elif m == 'rodrigues':
                omega_topic, time_topic = '/estimation/omega_rodrigues', '/estimation/rodrigues/compute_time'
            else:
                omega_topic, time_topic = f'/estimation/{m}/omega', f'/estimation/{m}/compute_time'
            self.get_logger().info(f'[{m}] omega={omega_topic} compute_time={time_topic}')

            self._subs.append(self.create_subscription(
                TwistWithCovarianceStamped, omega_topic,
                lambda msg, m=m: self.omega_cb(msg, m), qos_profile_sensor_data))

            self._subs.append(self.create_subscription(
                Float64, time_topic,
                lambda msg, m=m: self.time_cb(msg, m), qos_profile_sensor_data))

        # --- Position
        self.create_subscription(
            PointStamped, '/estimation/target_position_abs',
            self.pos_cb, qos_profile_sensor_data)
        
        self.timer = self.create_timer(self.window, self.evaluate_performance)

        # ── Self-exit after eval_time_total seconds (<= 0: run until Ctrl+C) ──
        # The callback cancels the timer and shuts down on its first call.
        self.exit_timer = None
        if self.eval_time_total and self.eval_time_total > 0:
            self.exit_timer = self.create_timer(self.eval_time_total, self._on_eval_time_up)
            self.get_logger().info(f"Will self-exit after eval_time_total={self.eval_time_total}s.")

        if self.is_logging_enabled:
            self.csv_path = os.path.join(self.log_dir, f'{self.run_name}_metrics.csv')
            self._init_csv()
            self.get_logger().info(
                f"Evaluator started. domain={self.domain} ofat_variable={self.ofat_variable!r} "
                f"ofat_value={self.ofat_value} label={self.label} trial={self.trial}. "
                f"Logging to {self.csv_path}")
        else:
            self.get_logger().info(
                f"Evaluator started. domain={self.domain} ofat_variable={self.ofat_variable!r} "
                f"ofat_value={self.ofat_value} label={self.label} trial={self.trial}. "
                f"Logging disabled")

    # ---------------- Callbacks ----------------

    def gt_odom_cb(self, msg: Odometry):
        self.gt_pos_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))

    def omega_cb(self, msg: TwistWithCovarianceStamped, method):
        if self.gt_omega_z is None:
            return
        est_z = getattr(msg.twist.twist.angular, self.omega_axis)
        err = est_z - self.gt_omega_z
        self.omega_err[method].append(err)

        t = time.time() - self.t_start
        self.omega_history[method]['t'].append(t)
        self.omega_history[method]['gt'].append(self.gt_omega_z)
        self.omega_history[method]['est'].append(est_z)

    def pos_cb(self, msg: PointStamped):
        if self.gt_pos_xy is None:
            return
        self.pos_err_x.append(msg.point.x - self.gt_pos_xy[0])
        self.pos_err_y.append(msg.point.y - self.gt_pos_xy[1])

    def time_cb(self, msg, method):
        self.compute_time[method].append(msg.data)  # expects seconds

    def _on_eval_time_up(self):
        elapsed = time.time() - self.t_start
        self.get_logger().info(
            f"eval_time_total ({self.eval_time_total}s) reached (elapsed={elapsed:.1f}s) — "
            f"shutting down.")
        # Cancel first so the periodic timer cannot fire again before spin() returns.
        self.exit_timer.cancel()
        rclpy.shutdown()

    # ---------------- Evaluation ----------------

    def _init_csv(self):
        header = ['window_end_t', 'method', 'n_samples',
                  'domain', 'ofat_variable', 'ofat_value', 'label', 'trial',
                  'omega_rmse', 'omega_std', 'omega_bias',
                  'posx_rmse', 'posx_std', 'posy_rmse', 'posy_std',
                  'avg_compute_time_ms']
        write_header = not os.path.exists(self.csv_path)
        with open(self.csv_path, 'a', newline='') as f:
            writer = csv.writer(f)
            if write_header:
                writer.writerow(header)

    def evaluate_performance(self):
        # Position: computed once per window.
        if self.pos_err_x:
            ex = np.array(self.pos_err_x)
            ey = np.array(self.pos_err_y)
            posx_rmse, posx_std = np.sqrt(np.mean(ex ** 2)), np.std(ex)
            posy_rmse, posy_std = np.sqrt(np.mean(ey ** 2)), np.std(ey)
            n_pos = len(self.pos_err_x)
        else:
            posx_rmse = posx_std = posy_rmse = posy_std = float('nan')
            n_pos = 0
        self.pos_err_x.clear()
        self.pos_err_y.clear()

        rows = []
        for m in self.methods:
            n = len(self.omega_err[m])
            if n == 0:
                self.get_logger().warn(f"[{m}] no omega samples this window")
                continue

            errs = np.array(self.omega_err[m])
            omega_rmse = np.sqrt(np.mean(errs ** 2))
            omega_std = np.std(errs)
            omega_bias = np.mean(errs)  # signed mean error

            avg_ct_ms = (np.mean(self.compute_time[m]) * 1000.0) if self.compute_time[m] else float('nan')

            self.get_logger().info(
                f"[{m}] n={n} | OmegaZ RMSE={omega_rmse:.5f} std={omega_std:.5f} bias={omega_bias:.5f} | "
                f"CompTime={avg_ct_ms:.2f} ms | "
                f"[position, n={n_pos}] PosX RMSE={posx_rmse:.4f} std={posx_std:.4f} | "
                f"PosY RMSE={posy_rmse:.4f} std={posy_std:.4f}"
            )

            rows.append([time.time() - self.t_start, m, n,
                         self.domain, self.ofat_variable, self.ofat_value, self.label, self.trial,
                         omega_rmse, omega_std, omega_bias,
                         posx_rmse, posx_std, posy_rmse, posy_std, avg_ct_ms])

            # Clear window buffers
            self.omega_err[m].clear()
            self.compute_time[m].clear()

        if self.is_logging_enabled and rows:
            with open(self.csv_path, 'a', newline='') as f:
                csv.writer(f).writerows(rows)

    def save_chart(self):
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            self.get_logger().warn("matplotlib not available, skipping chart")
            return

        fig, ax = plt.subplots(figsize=(10, 5))
        for m in self.methods:
            hist = self.omega_history[m]
            if hist['t']:
                ax.plot(hist['t'], hist['est'], label=f'{m} estimate')
        first = self.methods[0] if self.methods else None
        if first and self.omega_history[first]['t']:
            ax.plot(self.omega_history[first]['t'], self.omega_history[first]['gt'],
                     'k--', label='ground truth')
        ax.set_xlabel('time (s)')
        ax.set_ylabel('Omega Z (rad/s)')
        ax.set_title('Omega Z: estimate vs ground truth')
        ax.legend()
        fig.show()

        if self.is_logging_enabled:
            chart_path = os.path.join(self.log_dir, f'{self.run_name}_omega_chart.png')
            fig.savefig(chart_path, dpi=150)
            self.get_logger().info(f"Saved chart to {chart_path}")


def main(args=None):
    rclpy.init(args=args)
    node = EvaluatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_chart()
        node.destroy_node()
        # _on_eval_time_up may already have called rclpy.shutdown().
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()