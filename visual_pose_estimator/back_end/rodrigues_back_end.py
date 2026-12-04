#!/usr/bin/env python3
"""
rodrigues_back_end.py
---------------------
Reference angular-velocity estimate straight from the registration output:
axis-angle of each frame-to-frame rotation divided by dt. No filtering, runs
next to gtsam/ekf as a baseline (always on, it is cheap).

Inputs
  /estimation/target_pose_rel   PoseStamped  registration delta (front end, post jump-gating)

Outputs
  /estimation/omega_rodrigues   TwistWithCovarianceStamped  frame_id 'object_body',
                                FRD-signed like the other back ends; fixed
                                variance `fixed_variance` on the angular block

Notes
  - Average angular velocity over the frame interval, not instantaneous.
  - Uses the post-gating pose: if the front end rejected a jump and repeated
    the previous pose, this node sees the repeated pose too.
  - Not gated by /tracking/enable: it only reacts to target_pose_rel, which the
    front end publishes only while tracking is enabled (same as the thesis).

Sample usage
    ros2 run visual_pose_estimator rodrigues_back_end
    ros2 run visual_pose_estimator rodrigues_back_end --ros-args -p fixed_variance:=1e-3
"""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation as R_sci


def publish_rodrigues_omega(node, publisher, raw_rot: np.ndarray, dt, num_inliers: int,
                            header, cov_scale: float = 1.0,
                            cov_gain: float = 1.0, method_tag: str = 'Rodrigues'):
    """
    raw_rot:     3x3 frame-to-frame rotation matrix
    dt:          seconds since the previous frame; None/<=0 skips silently
    num_inliers: covariance heuristic + degenerate-solution guard (<1 skips)
    header:      std_msgs/Header for the output
    variance = (cov_scale / num_inliers)^2 * cov_gain
    """
    if dt is None or dt <= 1e-6:
        return

    if num_inliers < 1:
        node.get_logger().warn(f'{method_tag}: 0 inliers — no rotation solution, skipping')
        return

    det = np.linalg.det(raw_rot)
    orth_err = np.linalg.norm(raw_rot @ raw_rot.T - np.eye(3))
    if not np.isfinite(det) or abs(det - 1.0) > 0.05 or orth_err > 0.05:
        node.get_logger().warn(
            f'{method_tag}: degenerate rotation matrix (det={det:.3f}, '
            f'orth_err={orth_err:.3f}) — skipping')
        return

    omega_body = R_sci.from_matrix(raw_rot).as_rotvec() / dt
    omega_mag = float(np.linalg.norm(omega_body))

    var = (cov_scale / max(num_inliers, 1)) ** 2 * cov_gain
    cov = np.zeros((6, 6))
    cov[3, 3] = cov[4, 4] = cov[5, 5] = var
    cov[0, 0] = cov[1, 1] = cov[2, 2] = 1e6

    msg = TwistWithCovarianceStamped()
    msg.header = header
    msg.header.frame_id = 'object_body'
    msg.twist.twist.angular.x = float(omega_body[0])
    msg.twist.twist.angular.y = float(omega_body[1])
    msg.twist.twist.angular.z = float(omega_body[2])
    msg.twist.covariance = cov.flatten().tolist()
    publisher.publish(msg)

    node.get_logger().info(f'{method_tag}: |w|={omega_mag:.4f} rad/s (heuristic var={var:.2e})')


class RodriguesBackEnd(Node):
    def __init__(self):
        super().__init__('rodrigues_back_end')

        self.declare_parameter('pose_topic', '/estimation/target_pose_rel')
        self.declare_parameter('omega_topic', '/estimation/omega_rodrigues')
        self.declare_parameter('fixed_variance', 1e-4)   # rad^2/s^2

        pose_topic = self.get_parameter('pose_topic').value
        omega_topic = self.get_parameter('omega_topic').value
        self.FIXED_VAR = self.get_parameter('fixed_variance').value

        self.pub_omega = self.create_publisher(TwistWithCovarianceStamped, omega_topic, qos_profile_sensor_data)
        self.sub_pose = self.create_subscription(PoseStamped, pose_topic, self._on_pose, 10)

        self.prev_stamp = None

        self.get_logger().info(
            f'rodrigues_back_end started | pose_topic={pose_topic} | omega_topic={omega_topic} '
            f'| fixed_variance={self.FIXED_VAR} rad^2/s^2')

    def _on_pose(self, msg: PoseStamped):
        curr_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = curr_stamp - self.prev_stamp if self.prev_stamp is not None else None
        self.prev_stamp = curr_stamp

        if dt is None:
            return  # first message — need a previous timestamp to form dt

        q = msg.pose.orientation
        raw_rot = R_sci.from_quat([q.x, q.y, q.z, q.w]).as_matrix()

        # num_inliers=1, cov_scale=sqrt(FIXED_VAR) -> variance = FIXED_VAR
        publish_rodrigues_omega(
            self, self.pub_omega, raw_rot, dt, num_inliers=1, header=msg.header,
            cov_scale=math.sqrt(self.FIXED_VAR), cov_gain=1.0,
            method_tag='Rodrigues')


def main(args=None):
    rclpy.init(args=args)
    node = RodriguesBackEnd()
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
