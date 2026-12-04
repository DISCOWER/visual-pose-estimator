#!/usr/bin/env python3
"""
replay_logger.py
----------------
Writes the estimation outputs of an offline replay (launch/replay_launch.py) to
one long-format CSV, for the camera comparison analysis (analysis/, Colab).

Columns
  t        receive time [s] on the node clock -- with use_sim_time and
           `ros2 bag play --clock` this is the original recording time, the
           same time base as the odometry exported from the bag
  signal   omega | position | compute_time | ready | pose_rel
  method   gtsam | ekf | rodrigues | frontend
  x, y, z  omega: angular velocity (FRD-signed, as published);
           position: target_position_abs (map ENU);
           compute_time: x = seconds; ready: x = 0/1;
           pose_rel: x, y, z = front-end translation (one row per registered frame)

Sample usage (normally started by replay_launch.py)
    ros2 run visual_pose_estimator replay_logger --ros-args \\
        -p out_csv:=/tmp/estimates.csv -p use_sim_time:=true
"""

import csv
import os

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, TwistWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float64

# (topic, type, signal, method)
_STREAMS = [
    ('/estimation/omega', TwistWithCovarianceStamped, 'omega', 'gtsam'),
    ('/estimation/ekf/omega', TwistWithCovarianceStamped, 'omega', 'ekf'),
    ('/estimation/omega_rodrigues', TwistWithCovarianceStamped, 'omega', 'rodrigues'),
    ('/estimation/target_position_abs', PointStamped, 'position', 'range_bearing'),
    ('/estimation/compute_time', Float64, 'compute_time', 'gtsam'),
    ('/estimation/ekf/compute_time', Float64, 'compute_time', 'ekf'),
    ('/estimation/ready', Bool, 'ready', 'gtsam'),
    ('/estimation/ekf/ready', Bool, 'ready', 'ekf'),
    ('/estimation/target_pose_rel', PoseStamped, 'pose_rel', 'frontend'),
]


def _values(msg):
    if isinstance(msg, TwistWithCovarianceStamped):
        a = msg.twist.twist.angular
        return a.x, a.y, a.z
    if isinstance(msg, PointStamped):
        return msg.point.x, msg.point.y, msg.point.z
    if isinstance(msg, PoseStamped):
        p = msg.pose.position
        return p.x, p.y, p.z
    if isinstance(msg, Float64):
        return msg.data, '', ''
    return int(msg.data), '', ''          # Bool


class ReplayLogger(Node):

    def __init__(self):
        super().__init__('replay_logger')
        self.declare_parameter('out_csv', 'estimates.csv')
        path = os.path.expanduser(self.get_parameter('out_csv').value)
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self._f = open(path, 'w', newline='')
        self._w = csv.writer(self._f)
        self._w.writerow(['t', 'signal', 'method', 'x', 'y', 'z'])
        self.n = 0

        for topic, msg_type, signal, method in _STREAMS:
            self.create_subscription(
                msg_type, topic,
                lambda msg, s=signal, m=method: self._on_msg(msg, s, m),
                qos_profile_sensor_data)
        self.create_timer(2.0, self._f.flush)
        self.get_logger().info(f'replay_logger -> {path}')

    def _on_msg(self, msg, signal, method):
        t = self.get_clock().now().nanoseconds * 1e-9
        self._w.writerow([f'{t:.6f}', signal, method, *_values(msg)])
        self.n += 1

    def close(self):
        self._f.close()
        self.get_logger().info(f'replay_logger: {self.n} rows written')


def main(args=None):
    rclpy.init(args=args)
    node = ReplayLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
