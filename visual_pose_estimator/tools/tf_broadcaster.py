#!/usr/bin/env python3
"""
tf_broadcaster.py
-----------------
For each robot namespace: converts PX4 telemetry (VehicleOdometry, NED/FRD)
into ROS map-frame data (ENU):

  TF        map -> {ns}/base_link
  Odometry  /{ns}/odom_enu   pose in map (ENU); twist in {ns}/base_link (FLU),
                             the nav_msgs/Odometry convention

Published on every vehicle_odometry message (no own timer), stamped with the
PX4 sample time (timestamp_sample). With the uXRCE-DDS time sync that is
already ROS time; if it is more than 1 s off (no sync, sim time), the
receive time is used instead.

Where it runs
  robot_launch.py    namespaces:=[chaser]   (TF for RViz / the camera frames)
  station_launch.py  namespaces:=[target]   (ground truth for eval / bag recording)

Notes
  - Warns if vehicle_odometry.pose_frame is not NED (1).
  - Angular velocity: body FRD -> FLU [x, -y, -z]. Ground truth / plots only:
    no estimator reads this twist. (The thesis code used [y, x, -z]; see
    docs/KNOWN_ISSUES.md.)
  - Linear velocity: NED world -> FLU body (rotated with the attitude).

Sample usage
    ros2 run visual_pose_estimator tf_broadcaster --ros-args -p namespaces:="['crackle']"
    ros2 run visual_pose_estimator tf_broadcaster --ros-args -p namespaces:="['pop']"
"""

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from rclpy.time import Time
from tf2_ros import TransformBroadcaster

from visual_pose_estimator.utils.frames import (
    px4_body_rates_frd_to_flu, px4_odometry_to_enu, px4_position_ned_to_enu,
    px4_quat_ned_to_enu_wxyz)


# PX4 sample times further than this from ROS time are not trusted as stamps.
_MAX_STAMP_OFFSET_S = 1.0


class TfBroadcaster(Node):
    def __init__(self):
        super().__init__('tf_broadcaster')

        self.declare_parameter('namespaces', ['crackle', 'pop'])
        self.declare_parameter('map_frame', 'map')

        namespaces = list(self.get_parameter('namespaces').value)
        self.map_frame = self.get_parameter('map_frame').value

        self.robots = list(namespaces)
        self._has_data = {ns: False for ns in namespaces}
        self._px4_stamps = {ns: None for ns in namespaces}   # None = not decided yet

        self.broadcaster = TransformBroadcaster(self)
        self.odom_pubs = {}

        qos_sub = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT, durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST, depth=0)
        qos_pub = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST, depth=10)

        for ns in self.robots:
            self.create_subscription(
                VehicleOdometry, f'/{ns}/fmu/out/vehicle_odometry',
                self._make_odom_cb(ns), qos_sub)
            self.odom_pubs[ns] = self.create_publisher(
                Odometry, f'/{ns}/odom_enu', qos_pub)

        self.create_timer(1.0, self._check_data)
        self._start_time = self.get_clock().now()

        self.get_logger().info(
            f'tf_broadcaster started | namespaces={namespaces} '
            f'| map_frame={self.map_frame} | publishes on every vehicle_odometry')

    def _make_odom_cb(self, ns):
        def cb(msg: VehicleOdometry):
            if msg.pose_frame != VehicleOdometry.POSE_FRAME_NED or \
                    msg.velocity_frame != VehicleOdometry.VELOCITY_FRAME_NED:
                self.get_logger().warn(
                    f'{ns}: vehicle_odometry pose_frame={msg.pose_frame} '
                    f'velocity_frame={msg.velocity_frame}, expected NED (1) -- '
                    f'the NED->ENU conversion assumes NED.',
                    throttle_duration_sec=10.0)
            self._has_data[ns] = True
            self._publish(ns, msg)
        return cb

    def _stamp(self, ns, msg: VehicleOdometry) -> Time:
        """PX4 sample time if it is on the ROS clock, else the receive time."""
        now = self.get_clock().now()
        sample_ns = int(msg.timestamp_sample) * 1000
        if self._px4_stamps[ns] is None:
            offset = abs(now.nanoseconds - sample_ns) * 1e-9
            self._px4_stamps[ns] = offset < _MAX_STAMP_OFFSET_S
            self.get_logger().info(
                f'{ns}: stamps from ' + ('PX4 timestamp_sample' if self._px4_stamps[ns]
                                         else f'receive time (PX4 clock {offset:.1f} s off)'))
        if self._px4_stamps[ns]:
            return Time(nanoseconds=sample_ns).to_msg()
        return now.to_msg()

    def _publish(self, ns, msg: VehicleOdometry):
        stamp = self._stamp(ns, msg)
        t_W, R_W = px4_odometry_to_enu(msg)
        w, x, y, z = px4_quat_ned_to_enu_wxyz(msg.q)
        v_body = R_W.T @ px4_position_ned_to_enu(msg.velocity)  # ENU world -> FLU body
        w_body = px4_body_rates_frd_to_flu(msg.angular_velocity)

        # TF
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.map_frame
        t.child_frame_id = f'{ns}/base_link'
        t.transform.translation.x = float(t_W[0])
        t.transform.translation.y = float(t_W[1])
        t.transform.translation.z = float(t_W[2])
        t.transform.rotation.x = float(x)
        t.transform.rotation.y = float(y)
        t.transform.rotation.z = float(z)
        t.transform.rotation.w = float(w)
        self.broadcaster.sendTransform(t)

        # Odometry: pose in map, twist in base_link
        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = self.map_frame
        odom_msg.child_frame_id = f'{ns}/base_link'
        odom_msg.pose.pose.position.x = float(t_W[0])
        odom_msg.pose.pose.position.y = float(t_W[1])
        odom_msg.pose.pose.position.z = float(t_W[2])
        odom_msg.pose.pose.orientation = t.transform.rotation
        odom_msg.twist.twist.linear.x = float(v_body[0])
        odom_msg.twist.twist.linear.y = float(v_body[1])
        odom_msg.twist.twist.linear.z = float(v_body[2])
        odom_msg.twist.twist.angular.x = float(w_body[0])
        odom_msg.twist.twist.angular.y = float(w_body[1])
        odom_msg.twist.twist.angular.z = float(w_body[2])
        self.odom_pubs[ns].publish(odom_msg)

    def _check_data(self):
        elapsed = (self.get_clock().now() - self._start_time).nanoseconds / 1e9
        if elapsed < 5.0:
            return
        for ns in self.robots:
            if not self._has_data[ns]:
                self.get_logger().warn(
                    f'Not broadcasting map -> {ns}/base_link -- still no data on '
                    f'/{ns}/fmu/out/vehicle_odometry.',
                    throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = TfBroadcaster()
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
