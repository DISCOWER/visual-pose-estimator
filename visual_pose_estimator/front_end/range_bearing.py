#!/usr/bin/env python3
"""
range_bearing.py
----------------
Drift-free target position, independent of the registration chain: the
centroid of the (cropped) dense cloud each frame, moved into the map frame
with the chaser's live pose. A fresh per-frame measurement, so no drift and
no need for the chaser to be stationary. Both back ends need its output.

Subscribes
  point_cloud_topic (/camera/filtered_points)  PointCloud2 (hw: optical frame; sim: Gazebo FLU frame)
  /{chaser_namespace}/fmu/out/vehicle_odometry chaser pose (PX4 NED -> ENU)
  /tracking/enable (latched)                   only processes while enabled

Publishes
  /estimation/range_bearing        Vector3Stamped  x = range [m], y = bearing, z = elevation [rad],
                                                   camera-relative (UI)
  /estimation/target_position_abs  PointStamped    target centre in the map frame (ENU)

Parameters of note
  domain              'hw' | 'sim' (bbox axes, bearing formula, camera->body rotation)
  camera_offset_xyz   camera position in the chaser body frame [m] (default [0, 0, 0]:
                      not measured yet, see docs/KNOWN_ISSUES.md)
  target_half_extent  added along the viewing axis to go from the visible surface
                      centroid to the target centre [m]
  bbox_min / bbox_max crop, given in hw camera axes; sim reorders them to (z, x, y)

Frames: hw camera -> chaser body uses optical -> FLU [[0,0,1],[-1,0,0],[0,-1,0]]
(thesis value); sim uses identity (the Gazebo cloud is already body-aligned).

Sample usage
    ros2 run visual_pose_estimator range_bearing
    ros2 run visual_pose_estimator range_bearing --ros-args -p domain:=sim
    ros2 run visual_pose_estimator range_bearing --ros-args \\
        -p camera_offset_xyz:="[0.15, 0.0, 0.0]" -p target_half_extent:=0.25
"""

import copy

import numpy as np
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
from geometry_msgs.msg import Vector3Stamped, PointStamped
from px4_msgs.msg import VehicleOdometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from scipy.spatial.transform import Rotation as R_sci
from sensor_msgs.msg import PointCloud2

from visual_pose_estimator.utils.frames import px4_position_ned_to_enu, px4_quat_ned_to_enu_wxyz
from visual_pose_estimator.utils.tracking_enable import TrackingEnable

# Frame id the Gazebo cloud carries in sim; only used to warn if `domain`
# looks wrong.
_SIM_FRAME_HINT = 'camera_depth_optical_frame_gz'


class RangeBearing(Node):
    def __init__(self):
        super().__init__('range_bearing')

        self.declare_parameter('point_cloud_topic', '/camera/filtered_points')
        self.declare_parameter('chaser_namespace', 'crackle')
        self.declare_parameter('domain', 'hw')
        self.declare_parameter('camera_offset_xyz', [0.0, 0.0, 0.0])
        self.declare_parameter('min_points', 10)
        self.declare_parameter('target_half_extent', 0.25)
        self.declare_parameter('bbox_min', [-0.4, -0.35, 0.1])
        self.declare_parameter('bbox_max', [0.4, 0.35, 2.4])
        self.declare_parameter('filter_zero_points', True)
        # hw camera (optical) -> chaser body (FLU), row-major (thesis value)
        self.declare_parameter('R_cam_to_body', [0., 0., 1.,
                                                 -1., 0., 0.,
                                                 0., -1., 0.])

        pc_topic = self.get_parameter('point_cloud_topic').value
        chaser_ns = self.get_parameter('chaser_namespace').value
        self.is_sim = self.get_parameter('domain').value.lower() == 'sim'
        self.camera_offset_xyz = np.array(self.get_parameter('camera_offset_xyz').value, dtype=float)
        self.MIN_POINTS = self.get_parameter('min_points').value
        self.target_half_extent = self.get_parameter('target_half_extent').value
        self.FILTER_ZERO_POINTS = self.get_parameter('filter_zero_points').value
        self.R_cam_to_body = np.array(
            self.get_parameter('R_cam_to_body').value, dtype=float).reshape(3, 3)

        bbox_min = np.array(self.get_parameter('bbox_min').value, dtype=np.float64)
        bbox_max = np.array(self.get_parameter('bbox_max').value, dtype=np.float64)
        if self.is_sim:
            # hw camera axes (x, y, z) -> Gazebo axes (z, x, y), as in the thesis
            self.BBOX_MIN = bbox_min[[2, 0, 1]]
            self.BBOX_MAX = bbox_max[[2, 0, 1]]
        else:
            self.BBOX_MIN = bbox_min
            self.BBOX_MAX = bbox_max

        self.chaser_pos_map = None    # [x, y, z] ENU
        self.chaser_quat_map = None   # [w, x, y, z] ENU
        self._frame_warned = False

        qos_sub = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT, durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST, depth=0)

        self.chaser_odom_sub = self.create_subscription(
            VehicleOdometry, f'/{chaser_ns}/fmu/out/vehicle_odometry',
            self._on_chaser_odom, qos_sub)
        self.pc_sub = self.create_subscription(PointCloud2, pc_topic, self._on_point_cloud, 10)

        self.pub_range_bearing = self.create_publisher(Vector3Stamped, '/estimation/range_bearing', 10)
        self.pub_target_pos_abs = self.create_publisher(PointStamped, '/estimation/target_position_abs', 10)

        self.get_logger().info(
            f'range_bearing started | point_cloud_topic={pc_topic} | chaser_ns={chaser_ns} '
            f'| domain={"sim" if self.is_sim else "hw"} '
            f'| camera_offset={self.camera_offset_xyz.tolist()}')

        # Last: may call the enable callback immediately (autostart)
        self.tracking = TrackingEnable(self, self._on_enable)

    def _on_enable(self):
        pass   # stateless per frame, nothing to reset

    def _on_chaser_odom(self, msg: VehicleOdometry):
        if msg.pose_frame != 1:
            self.get_logger().warn(
                f'chaser: vehicle_odometry.pose_frame={msg.pose_frame} is not '
                f'POSE_FRAME_NED (1) — the NED->ENU conversion assumes NED.',
                throttle_duration_sec=10.0)
        self.chaser_pos_map = px4_position_ned_to_enu(msg.position)
        self.chaser_quat_map = px4_quat_ned_to_enu_wxyz(msg.q)

    def _on_point_cloud(self, msg: PointCloud2):
        if not self.tracking.enabled:
            return

        frame_says_sim = _SIM_FRAME_HINT in msg.header.frame_id
        if frame_says_sim != self.is_sim and not self._frame_warned:
            self.get_logger().warn(
                f'domain={"sim" if self.is_sim else "hw"} but the cloud frame_id is '
                f"'{msg.header.frame_id}' — check the domain parameter.")
            self._frame_warned = True

        structured_array = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if structured_array.size == 0:
            self.get_logger().warn('Empty point cloud — skipping frame.')
            return
        points = structured_array.view(np.float32).reshape(-1, 3)

        n_raw = points.shape[0]

        points = points[np.isfinite(points).all(axis=1)]

        if self.FILTER_ZERO_POINTS and points.shape[0] > 0:
            points = points[~np.all(points == 0.0, axis=1)]

        if points.shape[0] > 0:
            bbox_mask = np.all((points >= self.BBOX_MIN) & (points <= self.BBOX_MAX), axis=1)
            points = points[bbox_mask]

        n_kept = points.shape[0]
        if n_kept < n_raw:
            self.get_logger().warn(
                f'Point filtering: {n_raw} raw -> {n_kept} kept '
                f'(removed {n_raw - n_kept}: non-finite/zero/outside bbox).',
                throttle_duration_sec=5.0)

        if points.shape[0] < self.MIN_POINTS:
            self.get_logger().warn(
                f'Only {points.shape[0]} points in cloud (need >= {self.MIN_POINTS}) — skipping frame.')
            return

        centroid_cam = points.astype(np.float64).mean(axis=0)   # camera frame

        # ── Range / bearing / elevation, camera-relative (UI) ──
        rng = float(np.linalg.norm(centroid_cam))
        if self.is_sim:
            bearing = float(np.arctan2(-centroid_cam[1], centroid_cam[0]))
            elevation = float(np.arctan2(centroid_cam[2], centroid_cam[0]))
        else:
            bearing = float(np.arctan2(centroid_cam[0], centroid_cam[2]))
            elevation = float(np.arctan2(-centroid_cam[1], centroid_cam[2]))

        rb_msg = Vector3Stamped()
        rb_msg.header = copy.deepcopy(msg.header)
        rb_msg.vector.x = rng
        rb_msg.vector.y = bearing
        rb_msg.vector.z = elevation
        self.pub_range_bearing.publish(rb_msg)

        # ── Absolute map-frame position ────────────────────────
        if self.chaser_pos_map is None or self.chaser_quat_map is None:
            self.get_logger().warn('No chaser pose/attitude yet — skipping target_position_abs this frame.')
            return

        w, x, y, z = self.chaser_quat_map
        T_map_from_chaserbody = np.eye(4)
        T_map_from_chaserbody[:3, :3] = R_sci.from_quat([x, y, z, w]).as_matrix()
        T_map_from_chaserbody[:3, 3] = self.chaser_pos_map

        T_chaserbody_from_camera = np.eye(4)
        T_chaserbody_from_camera[:3, 3] = self.camera_offset_xyz
        if not self.is_sim:
            T_chaserbody_from_camera[:3, :3] = self.R_cam_to_body

        T_map_from_camera = T_map_from_chaserbody @ T_chaserbody_from_camera

        # Visible-surface centroid -> target centre, along the viewing axis
        offset_target = (np.array([self.target_half_extent, 0.0, 0.0]) if self.is_sim
                         else np.array([0.0, 0.0, self.target_half_extent]))
        centroid_h = np.append(centroid_cam + offset_target, 1.0)

        pos_map = (T_map_from_camera @ centroid_h)[:3]

        if not np.isfinite(pos_map).all():
            self.get_logger().warn(
                f'Computed pos_map contains non-finite values ({pos_map}) — not publishing this frame.',
                throttle_duration_sec=5.0)
            return

        pos_msg = PointStamped()
        pos_msg.header = copy.deepcopy(msg.header)
        pos_msg.header.frame_id = 'map'
        pos_msg.point.x, pos_msg.point.y, pos_msg.point.z = map(float, pos_map)
        self.pub_target_pos_abs.publish(pos_msg)


def main(args=None):
    rclpy.init(args=args)
    node = RangeBearing()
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
