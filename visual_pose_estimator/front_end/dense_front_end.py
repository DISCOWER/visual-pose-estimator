#!/usr/bin/env python3
"""
dense_front_end.py
------------------
Dense front end: registers consecutive dense point clouds of the target with
KISS-Matcher (FPFH + ROBIN + GNC) and publishes the frame-to-frame delta.
Drop-in alternative to the sparse front ends (same output topic and frame).

Subscribes
  point_cloud_topic (/camera/filtered_points)  PointCloud2
      hw:  camera_oak dense cloud, optical frame
      sim: Gazebo cloud (FLU sensor frame), converted to optical in ros_to_o3d
  /tracking/enable (latched)                   start/stop; rising edge resets the keyframe

Publishes
  /estimation/target_pose_rel   PoseStamped, header frame {chaser_namespace}/base_link
  publish_debug:=true only:
  /estimation/debug/aligned_keyframe, matched_features, inliers_points, keyframe_pcd

Parameters of note
  domain            'hw' | 'sim'. sim: converts the Gazebo cloud to the optical
                    frame ([-y, -z, x]) and forces regis_voxel_size 0.01 +
                    voxel sampling on (the thesis sim settings).
  R_H2Chaser        optical -> chaser rotation, 3x3 row-major
  regis_camera_mount_flipped
                    camera mounted upside down: rotates the cloud 180 deg about
                    the optical axis before registration
  regis_*           cropping / filtering / KISS-Matcher gains (see config/params.yaml)

Sample usage
    ros2 run visual_pose_estimator dense_front_end
    ros2 run visual_pose_estimator dense_front_end --ros-args -p domain:=sim
    ros2 run visual_pose_estimator dense_front_end --ros-args \\
        -p regis_voxel_size:=0.01 -p publish_debug:=true
"""

import copy
import time

import kiss_matcher
import numpy as np
import open3d as o3d
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R_sci
from sensor_msgs.msg import PointCloud2

from visual_pose_estimator.utils.tracking_enable import TrackingEnable


class DenseFrontEnd(Node):
    def __init__(self):
        super().__init__('dense_front_end')

        self.declare_parameter('point_cloud_topic', '/camera/filtered_points')
        self.declare_parameter('chaser_namespace', 'crackle')
        self.declare_parameter('domain', 'hw')

        point_cloud_topic = self.get_parameter('point_cloud_topic').value
        chaser_ns = self.get_parameter('chaser_namespace').value
        self.sim_enable = self.get_parameter('domain').value.lower() == 'sim'

        self.chaser_body_frame_id = f'{chaser_ns}/base_link'
        # Debug clouds are in the optical frame, so they are stamped with it
        # (static TF base_link -> camera_optical in robot_launch.py).
        self.debug_frame_id = f'{chaser_ns}/camera_optical'

        # Optical -> chaser rotation (row-major)
        self.declare_parameter('R_H2Chaser', [0., 0., 1.,
                                              1., 0., 0.,
                                              0., 1., 0.])
        self.R_H2Chaser = R_sci.from_matrix(
            np.array(self.get_parameter('R_H2Chaser').value, dtype=float).reshape(3, 3))

        # --- Registration parameters ---
        self.declare_parameter('regis_camera_mount_flipped', False)
        self.declare_parameter('regis_bbox_min', [-0.8, -0.35, 0.1])
        self.declare_parameter('regis_bbox_max', [0.8, 0.35, 2.0])
        self.declare_parameter('regis_voxel_size', 0.007)
        self.declare_parameter('regis_frame_skip', 1)
        self.declare_parameter('regis_enable_outlier_rejection', True)
        self.declare_parameter('regis_outlier_nb_neighbors', 60)
        self.declare_parameter('regis_outlier_std_dev', 1.4)
        self.declare_parameter('regis_thres_angle', 15.0)
        self.declare_parameter('regis_thres_dist', 50.0)
        self.declare_parameter('regis_KISS_use_voxel_sampling', False)
        self.declare_parameter('regis_KISS_num_max_corr', 15000)
        self.declare_parameter('regis_KISS_normal_r_gain', 4.0)
        self.declare_parameter('regis_KISS_fpfh_r_gain', 5.5)
        self.declare_parameter('regis_KISS_robin_noise_bound_gain', 4.5)
        self.declare_parameter('regis_KISS_solver_noise_bound_gain', 3.0)
        self.declare_parameter('publish_debug', False)

        g = self.get_parameter
        self.camera_mount_flipped     = g('regis_camera_mount_flipped').value
        bbox_min                      = g('regis_bbox_min').value
        bbox_max                      = g('regis_bbox_max').value
        self.VOXEL_SIZE               = g('regis_voxel_size').value
        self.frame_skip               = g('regis_frame_skip').value
        self.enable_outlier_rejection = g('regis_enable_outlier_rejection').value
        self.outlier_nb_neighbors     = g('regis_outlier_nb_neighbors').value
        self.outlier_std_dev          = g('regis_outlier_std_dev').value
        self.ANGLE_THRESH             = g('regis_thres_angle').value
        self.DIST_THRESH              = g('regis_thres_dist').value
        use_voxel_sampling            = g('regis_KISS_use_voxel_sampling').value
        num_max_corr                  = g('regis_KISS_num_max_corr').value
        normal_r_gain                 = g('regis_KISS_normal_r_gain').value
        fpfh_r_gain                   = g('regis_KISS_fpfh_r_gain').value
        robin_noise_bound_gain        = g('regis_KISS_robin_noise_bound_gain').value
        solver_noise_bound_gain       = g('regis_KISS_solver_noise_bound_gain').value
        self.publish_debug            = g('publish_debug').value

        # Thesis sim settings
        if self.sim_enable:
            use_voxel_sampling = True
            self.VOXEL_SIZE = 0.01

        # Fall back to the previous pose below this many rotation inliers
        # (0 = never, as in the thesis).
        self.inlier_threshold = 0

        self.bbox = o3d.geometry.AxisAlignedBoundingBox(
            min_bound=np.array(bbox_min),
            max_bound=np.array(bbox_max)
        )

        params = kiss_matcher.KISSMatcherConfig(
            voxel_size=self.VOXEL_SIZE,
            use_voxel_sampling=use_voxel_sampling,
            num_max_corr=num_max_corr,
            normal_r_gain=normal_r_gain,                     # normal radius = voxel * gain [m]
            fpfh_r_gain=fpfh_r_gain,                         # FPFH radius   = voxel * gain [m]
            robin_noise_bound_gain=robin_noise_bound_gain,   # outlier pruning
            solver_noise_bound_gain=solver_noise_bound_gain,
        )
        self.matcher = kiss_matcher.KISSMatcher(params)

        self._reset_state()

        # --- Subscribers & Publishers ---
        self.sub = self.create_subscription(PointCloud2, point_cloud_topic, self.callback, 10)
        self.pub_pose = self.create_publisher(PoseStamped, '/estimation/target_pose_rel', 10)
        if self.publish_debug:
            self.pub_blue = self.create_publisher(PointCloud2, '/estimation/debug/matched_features', 10)
            self.pub_red = self.create_publisher(PointCloud2, '/estimation/debug/aligned_keyframe', 10)
            self.pub_yellow = self.create_publisher(PointCloud2, '/estimation/debug/inliers_points', 10)
            self.kf_pub = self.create_publisher(PointCloud2, '/estimation/debug/keyframe_pcd', 10)

        self.get_logger().info(
            f'dense_front_end started | domain={"sim" if self.sim_enable else "hw"} | '
            f'bbox_min={list(bbox_min)} bbox_max={list(bbox_max)} | '
            f'frame_skip={self.frame_skip} voxel_size={self.VOXEL_SIZE} | '
            f'debug={self.publish_debug}')

        # Last: may call _on_enable() immediately (autostart)
        self.tracking = TrackingEnable(self, self._on_enable)

    # ─────────────────────────────────────────────────────────
    # Start / stop
    # ─────────────────────────────────────────────────────────
    def _reset_state(self):
        self.kf_pcd = None
        self.prev_rot = None
        self.prev_trans = None
        self.frame_counter = 0

    def _on_enable(self):
        self.get_logger().info('Resetting registration state (fresh keyframe).')
        self._reset_state()

    # ─────────────────────────────────────────────────────────
    # Main callback
    # ─────────────────────────────────────────────────────────
    def callback(self, msg):
        if not self.tracking.enabled:
            return

        self.frame_counter += 1
        if self.frame_counter % self.frame_skip != 0:
            return
        self.frame_counter = 0

        t0 = time.perf_counter()

        # 1. ROS -> Open3D (sim: Gazebo -> optical remap inside)
        curr_pcd = self.ros_to_o3d(msg)

        if self.camera_mount_flipped:
            mount_flip_matrix = np.array([
                [-1.0, 0.0,  0.0, 0.0],
                [0.0, -1.0,  0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0,  0.0, 1.0]
            ], dtype=np.float64)
            curr_pcd.transform(mount_flip_matrix)

        # 2. Crop
        curr_pcd = curr_pcd.crop(self.bbox)

        # 3. Statistical outlier removal
        if self.enable_outlier_rejection:
            curr_pcd, _ = curr_pcd.remove_statistical_outlier(
                nb_neighbors=self.outlier_nb_neighbors,
                std_ratio=self.outlier_std_dev
            )

        if len(curr_pcd.points) < 30:
            return

        ori_pcd = copy.deepcopy(curr_pcd)

        # 4. First frame -> keyframe
        if self.kf_pcd is None:
            self.get_logger().info(':: INITIALIZING KEYFRAME')
            self.kf_pcd = ori_pcd
            self._publish_keyframe(msg.header)
            return

        # 5. KISS registration (keyframe -> current)
        dst_pts = np.asarray(curr_pcd.points)
        src_pts = np.asarray(self.kf_pcd.points)

        result = self.matcher.estimate(src_pts, dst_pts)
        self.matcher.print()

        raw_rot = (self.R_H2Chaser
                   * R_sci.from_matrix(np.array(result.rotation))
                   * self.R_H2Chaser.inv()
                   ).as_matrix()
        raw_trans = self.R_H2Chaser.apply(np.array(result.translation))
        num_inliers = self.matcher.get_num_rotation_inliers()
        jump_flag = False

        T_rel_raw = np.identity(4)
        T_rel_raw[:3, :3] = np.array(result.rotation)
        T_rel_raw[:3, 3] = np.array(result.translation)

        reg_ms = (time.perf_counter() - t0) * 1000.0
        self.get_logger().info(f'KISS_REG {reg_ms:.1f}ms')

        # 6. Jump detection
        if self.prev_rot is not None and self.prev_trans is not None:
            trans_diff = np.linalg.norm(raw_trans - self.prev_trans)

            R_diff = raw_rot @ self.prev_rot.T
            cos_theta = np.clip((np.trace(R_diff) - 1.0) / 2.0, -1.0, 1.0)
            rot_diff = np.degrees(np.arccos(cos_theta))  # deg

            if trans_diff > self.DIST_THRESH or rot_diff > self.ANGLE_THRESH:
                jump_flag = True
                self.get_logger().warn(
                    f'Pose jump rejected: motion differs from the previous frame by '
                    f'{trans_diff:.3f} m / {rot_diff:.1f} deg')

        if (num_inliers < self.inlier_threshold or jump_flag) and \
                self.prev_rot is not None and self.prev_trans is not None:
            rotation_matrix = self.prev_rot
            translation_vector = self.prev_trans
        else:
            rotation_matrix = raw_rot
            translation_vector = raw_trans

        self.prev_rot = rotation_matrix
        self.prev_trans = translation_vector

        # 7. Publish pose (chaser frame)
        q_output = self.matrix_to_quaternion(rotation_matrix)
        pose_msg = PoseStamped()
        pose_msg.header.stamp = msg.header.stamp
        pose_msg.header.frame_id = self.chaser_body_frame_id
        pose_msg.pose.position.x = float(translation_vector[0])
        pose_msg.pose.position.y = float(translation_vector[1])
        pose_msg.pose.position.z = float(translation_vector[2])
        pose_msg.pose.orientation.x = float(q_output[0])
        pose_msg.pose.orientation.y = float(q_output[1])
        pose_msg.pose.orientation.z = float(q_output[2])
        pose_msg.pose.orientation.w = float(q_output[3])
        self.pub_pose.publish(pose_msg)

        # 8. Debug clouds (optical frame)
        if self.publish_debug:
            debug_header = copy.copy(msg.header)
            debug_header.frame_id = self.debug_frame_id

            red_pcd = copy.deepcopy(self.kf_pcd)
            red_pcd.transform(T_rel_raw)
            red_pcd = red_pcd.voxel_down_sample(voxel_size=self.VOXEL_SIZE)
            self.pub_red.publish(pc2.create_cloud_xyz32(debug_header, np.asarray(red_pcd.points)))

            self.pub_blue.publish(pc2.create_cloud_xyz32(debug_header, np.asarray(ori_pcd.points)))

            if result.valid:
                try:
                    _, tgt_idx = zip(*self.matcher.get_final_correspondences())
                    tgt_idx = np.array(tgt_idx, dtype=np.int32)
                    keypoints = self.matcher.get_keypoints_from_faster_pfh()
                    tgt_inliers = np.array(keypoints[1])[tgt_idx]
                    self.pub_yellow.publish(pc2.create_cloud_xyz32(debug_header, tgt_inliers))
                except Exception:
                    pass

        # Roll keyframe forward to the current frame
        self.kf_pcd = ori_pcd
        self._publish_keyframe(msg.header)

    # ─────────────────────────────────────────────────────────
    # Helpers
    # ─────────────────────────────────────────────────────────
    def matrix_to_quaternion(self, R_matrix):
        try:
            return R_sci.from_matrix(R_matrix).as_quat()  # [x, y, z, w]
        except Exception as e:
            self.get_logger().error(f'Quaternion conversion failed: {e}')
            return [0.0, 0.0, 0.0, 1.0]

    def _publish_keyframe(self, header):
        if not self.publish_debug:
            return
        kf_down = self.kf_pcd.voxel_down_sample(voxel_size=self.VOXEL_SIZE)
        debug_header = copy.copy(header)
        debug_header.frame_id = self.debug_frame_id
        self.kf_pub.publish(pc2.create_cloud_xyz32(debug_header, np.asarray(kf_down.points)))

    def ros_to_o3d(self, msg):
        structured_array = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)

        if structured_array.size == 0:
            return o3d.geometry.PointCloud()

        pts = structured_array.view(np.float32).reshape(-1, 3)

        # Sim: Gazebo sensor frame (x fwd, y left, z up) -> optical (x right, y down, z fwd)
        if self.sim_enable:
            x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
            pts = np.stack([-y, -z, x], axis=1)

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(pts.astype(np.float64))
        return pcd


def main(args=None):
    rclpy.init(args=args)
    node = DenseFrontEnd()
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
