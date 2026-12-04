#!/usr/bin/env python3
"""
sparse_front_end.py
-------------------
Sparse front end for hardware (OAK-D): registers consecutive frames of the
tracked 3D features with TEASER++, using the FeatureTracker track id as the
correspondence.

Input source (`source` parameter)
  bag_feature  (default) Subscribe to the lifted feature cloud (x, y, z, id)
               on `feature_topic`. Live: published by camera_oak. Replay: a bag
               recorded from camera_oak. Same code path in both cases.
  bag_raw      Re-lift offline from the raw 2D device tracks (`tracks_2d_topic`,
               u, v, id) + raw depth (`depth_topic`) + CameraInfo. The tracks are
               the exact on-device output, so only the depth-patch lifting can
               differ (e.g. to sweep feat_depth_patch_radius). Needs a bag
               recorded with camera_oak publish_raw_depth:=true.

Publishes
  /estimation/target_pose_rel   PoseStamped  frame-to-frame motion of the target, header
                                             frame {chaser_namespace}/base_link (FRD-style
                                             axes, see docs/KNOWN_ISSUES.md)
  publish_debug:=true only (off by default, bandwidth):
  /estimation/debug/aligned_keyframe, matched_features, inliers_points, keyframe_pcd
  /estimation/debug/features    cropped feature cloud (bag_raw only)

Subscribes
  /tracking/enable (latched)    start/stop; rising edge resets the keyframe

Frames: points arrive in the camera optical frame and TEASER++ runs there; the
result is rotated into the chaser frame with the `R_H2Chaser` parameter
(3x3, row-major).

Frame decimation: regis_frame_skip keeps 1 of every N frames.

Sample usage
    # live, together with camera_oak:
    ros2 run visual_pose_estimator sparse_front_end

    # replay a processed bag:
    ros2 bag play run_XX --clock
    ros2 run visual_pose_estimator sparse_front_end --ros-args -p use_sim_time:=true

    # re-tune registration offline while replaying:
    ros2 run visual_pose_estimator sparse_front_end --ros-args \\
        -p regis_TEASER_noise_bound_gain:=1.5 -p regis_min_inliers:=8

    # faithful re-lift from raw 2D tracks + depth, sweeping the depth patch:
    ros2 bag play run_XX_raw --clock
    ros2 run visual_pose_estimator sparse_front_end --ros-args \\
        -p source:=bag_raw -p use_sim_time:=true -p feat_depth_patch_radius:=3
"""

import concurrent.futures
import copy
import time
from typing import Dict, Optional, Tuple

import numpy as np
import open3d as o3d
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
import teaserpp_python
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R_sci
from sensor_msgs.msg import PointCloud2, Image, CameraInfo
from std_msgs.msg import Header

from visual_pose_estimator.utils.tracking_enable import TrackingEnable


class _Pos:
    __slots__ = ('x', 'y')

    def __init__(self, x, y):
        self.x = x
        self.y = y


class _Track2D:
    """Stand-in for a dai TrackedFeature so replayed 2D tracks go through
    the same _lift_features path."""
    __slots__ = ('position', 'id')

    def __init__(self, u, v, fid):
        self.position = _Pos(u, v)
        self.id = fid


class SparseFrontEnd(Node):

    def __init__(self):
        super().__init__('sparse_front_end')

        # ── Namespaces and topics ─────────────────────────────
        self.declare_parameter('chaser_namespace', 'crackle')

        # ── Input source ──────────────────────────────────────
        self.declare_parameter('source', 'bag_feature')   # 'bag_feature' | 'bag_raw'
        self.declare_parameter('feature_topic', '/features')
        self.declare_parameter('tracks_2d_topic', '/features/tracks_2d')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')

        chaser_ns = self.get_parameter('chaser_namespace').value
        self.source = self.get_parameter('source').value.lower()
        self.feature_topic = self.get_parameter('feature_topic').value
        self.tracks_2d_topic = self.get_parameter('tracks_2d_topic').value
        self.depth_topic = self.get_parameter('depth_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.chaser_body_frame_id = f'{chaser_ns}/base_link'
        # Debug clouds are in the optical frame, so they are stamped with it
        # (static TF base_link -> camera_optical in robot_launch.py).
        self.debug_frame_id = f'{chaser_ns}/camera_optical'

        if self.source not in ('bag_feature', 'bag_raw'):
            self.get_logger().warn(
                f"Unknown source '{self.source}', falling back to 'bag_feature'.")
            self.source = 'bag_feature'

        # ── Optical -> chaser rotation (row-major) ─────────────
        self.declare_parameter('R_H2Chaser', [0., 0., 1.,
                                              1., 0., 0.,
                                              0., 1., 0.])
        self.R_H2Chaser = R_sci.from_matrix(
            np.array(self.get_parameter('R_H2Chaser').value, dtype=float).reshape(3, 3))

        # ── Lifting (bag_raw) ─────────────────────────────────
        self.declare_parameter('feat_depth_patch_radius', 2)

        # ── Preprocessing ─────────────────────────────────────
        self.declare_parameter('regis_bbox_min', [-0.8, -0.35, 0.1])
        self.declare_parameter('regis_bbox_max', [0.8, 0.35, 2.4])
        self.declare_parameter('regis_voxel_size', 0.0025)   # only scales the TEASER noise bound
        self.declare_parameter('regis_frame_skip', 1)
        self.declare_parameter('regis_enable_outlier_rejection', True)
        self.declare_parameter('regis_outlier_nb_neighbors', 20)
        self.declare_parameter('regis_outlier_std_dev', 0.5)

        # ── Registration gating ───────────────────────────────
        self.declare_parameter('regis_thres_angle', 15.0)
        self.declare_parameter('regis_thres_dist', 50.0)
        self.declare_parameter('regis_min_inliers', 5)

        # ── TEASER++ ──────────────────────────────────────────
        self.declare_parameter('regis_TEASER_noise_bound_gain', 5.0)
        self.declare_parameter('regis_TEASER_max_corr', 300)
        self.declare_parameter('regis_TEASER_timeout_sec', 15.0)

        self.declare_parameter('publish_debug', False)

        self._read_params()
        self._build_teaser_params()

        # ── Publishers ────────────────────────────────────────
        self.pub_pose = self.create_publisher(
            PoseStamped, '/estimation/target_pose_rel', 10)
        if self.publish_debug:
            self.pub_red = self.create_publisher(
                PointCloud2, '/estimation/debug/aligned_keyframe', 10)
            self.pub_blue = self.create_publisher(
                PointCloud2, '/estimation/debug/matched_features', 10)
            self.pub_yellow = self.create_publisher(
                PointCloud2, '/estimation/debug/inliers_points', 10)
            self.pub_kf = self.create_publisher(
                PointCloud2, '/estimation/debug/keyframe_pcd', 10)
            self.pub_features = self.create_publisher(
                PointCloud2, '/estimation/debug/features', 10)

        # ── State ─────────────────────────────────────────────
        self.fx = self.fy = self.cx = self.cy = None
        self._cam_w = self._cam_h = None
        self._latest_depth: Optional[np.ndarray] = None   # bag_raw
        self._reset_state()

        # ── Source wiring ─────────────────────────────────────
        if self.source == 'bag_feature':
            self.sub_feature = self.create_subscription(
                PointCloud2, self.feature_topic, self._on_bag_feature, 10)
        else:  # bag_raw: depth + CameraInfo cached, each tracks_2d triggers a lift
            self.sub_caminfo = self.create_subscription(
                CameraInfo, self.camera_info_topic, self._on_caminfo, 10)
            self.sub_depth = self.create_subscription(
                Image, self.depth_topic, self._on_bag_depth, 10)
            self.sub_tracks_2d = self.create_subscription(
                PointCloud2, self.tracks_2d_topic, self._on_bag_tracks_2d, 10)

        self.get_logger().info(
            f'sparse_front_end started | source={self.source} | '
            f'noise_bound={self.teaser_params.noise_bound:.4f} m | '
            f'output frame={self.chaser_body_frame_id} | debug={self.publish_debug}')

        # Last: may call _on_enable() immediately (autostart)
        self.tracking = TrackingEnable(self, self._on_enable)

    # ──────────────────────────────────────────────────────────
    # Setup helpers
    # ──────────────────────────────────────────────────────────

    def _read_params(self):
        g = self.get_parameter

        self.depth_patch_r = g('feat_depth_patch_radius').value

        self.min_bound = np.array(list(g('regis_bbox_min').value))
        self.max_bound = np.array(list(g('regis_bbox_max').value))

        self.VOXEL_SIZE = g('regis_voxel_size').value
        self.frame_skip = g('regis_frame_skip').value
        self.en_outlier = g('regis_enable_outlier_rejection').value
        self.out_nb = g('regis_outlier_nb_neighbors').value
        self.out_std = g('regis_outlier_std_dev').value

        self.ANGLE_THRESH = g('regis_thres_angle').value
        self.DIST_THRESH = g('regis_thres_dist').value
        self.MIN_INLIERS = g('regis_min_inliers').value

        self.nb_gain = g('regis_TEASER_noise_bound_gain').value
        self.MAX_CORR = g('regis_TEASER_max_corr').value
        self.teaser_timeout = g('regis_TEASER_timeout_sec').value

        self.publish_debug = g('publish_debug').value

    def _build_teaser_params(self):
        p = teaserpp_python.RobustRegistrationSolver.Params()
        p.cbar2 = 1.0
        p.noise_bound = self.VOXEL_SIZE * self.nb_gain
        p.estimate_scaling = False
        p.rotation_estimation_algorithm = (
            teaserpp_python.RobustRegistrationSolver
            .ROTATION_ESTIMATION_ALGORITHM.GNC_TLS)
        p.rotation_gnc_factor = 1.4
        p.rotation_max_iterations = 1000
        p.rotation_cost_threshold = 1e-6
        p.inlier_selection_mode = (
            teaserpp_python.RobustRegistrationSolver
            .INLIER_SELECTION_MODE.PMC_HEU)
        self.teaser_params = p

    # ──────────────────────────────────────────────────────────
    # Start / stop
    # ──────────────────────────────────────────────────────────

    def _reset_state(self):
        self.kf_features: Dict[int, np.ndarray] = {}
        self.kf_pcd: Optional[o3d.geometry.PointCloud] = None
        self.prev_rot: Optional[np.ndarray] = None
        self.prev_trans: Optional[np.ndarray] = None
        self.frame_counter = 0

    def _on_enable(self):
        self.get_logger().info('Resetting registration state.')
        self._reset_state()

    # ──────────────────────────────────────────────────────────
    # Input
    # ──────────────────────────────────────────────────────────

    def _stamp_secs(self, header: Header) -> float:
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    def _read_feature_cloud(self, msg: PointCloud2) -> Dict[int, np.ndarray]:
        """xyz + id cloud (optical frame) -> {id: xyz}."""
        field_names = {f.name for f in msg.fields}
        if 'id' not in field_names:
            self.get_logger().warn(
                "Feature cloud has no 'id' field — cannot form ID-based "
                "correspondences. Check the recording node.")
            return {}

        out: Dict[int, np.ndarray] = {}
        for x, y, z, fid in pc2.read_points(
                msg, field_names=('x', 'y', 'z', 'id'), skip_nans=True):
            out[int(fid)] = np.array([x, y, z], dtype=np.float64)
        return out

    def _on_bag_feature(self, msg: PointCloud2):
        features_3d = self._read_feature_cloud(msg)
        if not features_3d:
            return
        self._process(features_3d, self._stamp_secs(msg.header))

    def _on_caminfo(self, msg: CameraInfo):
        self.fx, self.fy = float(msg.k[0]), float(msg.k[4])
        self.cx, self.cy = float(msg.k[2]), float(msg.k[5])
        self._cam_w, self._cam_h = int(msg.width), int(msg.height)

    def _on_bag_depth(self, msg: Image):
        # DepthAI raw depth is 16UC1 in millimetres.
        self._latest_depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(
            msg.height, msg.width)

    def _on_bag_tracks_2d(self, msg: PointCloud2):
        """bag_raw: lift recorded 2D device tracks with the cached depth + CameraInfo."""
        if self.fx is None:
            self.get_logger().warn_once(
                'bag_raw: waiting for CameraInfo before lifting.')
            return
        if self._latest_depth is None:
            self.get_logger().warn_once(
                'bag_raw: waiting for a depth frame before lifting.')
            return

        tracks = [
            _Track2D(u, v, int(fid))
            for u, v, fid in pc2.read_points(
                msg, field_names=('u', 'v', 'id'), skip_nans=True)
        ]
        if not tracks:
            return

        features_3d = self._lift_features(tracks, self._latest_depth)
        if not features_3d:
            return
        self._process(features_3d, self._stamp_secs(msg.header))

    def _lift_features(self, features, depth_frame) -> Dict[int, np.ndarray]:
        """
        Back-project 2D features to 3D (optical frame). Median of a small depth patch,
        since features sit on intensity gradients that often coincide with
        depth discontinuities. Same as camera_oak._lift_features.
        """
        out: Dict[int, np.ndarray] = {}
        r = self.depth_patch_r
        hgt, wid = depth_frame.shape

        for f in features:
            u, v = int(f.position.x), int(f.position.y)
            u0, u1 = max(0, u - r), min(wid, u + r + 1)
            v0, v1 = max(0, v - r), min(hgt, v + r + 1)

            patch = depth_frame[v0:v1, u0:u1]
            valid = patch[patch > 0]
            if valid.size == 0:
                continue

            z = float(np.median(valid)) * 1e-3
            if z <= 0.0:
                continue

            x = (u - self.cx) * z / self.fx
            y = (v - self.cy) * z / self.fy
            out[f.id] = np.array([x, y, z], dtype=np.float64)

        return out

    # ──────────────────────────────────────────────────────────
    # Registration
    # ──────────────────────────────────────────────────────────

    def _process(self, features_3d: Dict[int, np.ndarray], stamp: float):
        if not self.tracking.enabled:
            return

        # Frame decimation: keep 1 of every frame_skip frames.
        self.frame_counter += 1
        if self.frame_counter < self.frame_skip:
            return
        self.frame_counter = 0

        header = self._make_header(stamp, self.chaser_body_frame_id)
        dbg_header = self._make_header(stamp, self.debug_frame_id)

        # ── Crop to the target bounding box ───────────────────
        curr_features = {
            fid: p for fid, p in features_3d.items()
            if np.all(p >= self.min_bound) and np.all(p <= self.max_bound)
        }
        if len(curr_features) < 3:
            self.get_logger().info(
                f'Only {len(curr_features)} features in bbox — skipping frame.',
                throttle_duration_sec=2.0)
            return

        curr_pcd = o3d.geometry.PointCloud()
        curr_pcd.points = o3d.utility.Vector3dVector(
            np.array(list(curr_features.values())))

        if self.en_outlier and len(curr_pcd.points) > self.out_nb:
            curr_pcd, _ = curr_pcd.remove_statistical_outlier(
                nb_neighbors=self.out_nb, std_ratio=self.out_std)

        if self.publish_debug and self.source == 'bag_raw':
            self.pub_features.publish(
                pc2.create_cloud_xyz32(dbg_header, np.asarray(curr_pcd.points)))

        # ── Keyframe initialisation ───────────────────────────
        if not self.kf_features:
            self.get_logger().info(':: INITIALISING KEYFRAME')
            self._set_keyframe(curr_features, curr_pcd, dbg_header)
            return

        # ── ID-based correspondences ──────────────────────────
        common = list(set(self.kf_features) & set(curr_features))
        self.get_logger().info(
            f'kf_ids={len(self.kf_features)} curr_ids={len(curr_features)} '
            f'common={len(common)}')

        if not common:
            self.get_logger().warn(
                'No common feature IDs — resetting keyframe')
            self._set_keyframe(curr_features, curr_pcd, dbg_header)
            return
        if len(common) > self.MAX_CORR:
            common = common[:self.MAX_CORR]

        src = np.array([self.kf_features[i] for i in common])
        dst = np.array([curr_features[i] for i in common])

        # ── TEASER++ ──────────────────────────────────────────
        # src=keyframe, dst=current, so T maps keyframe into current.
        # PMC_HEU max-clique can hang on degenerate input, hence the timeout.
        t0 = time.monotonic()
        with concurrent.futures.ThreadPoolExecutor(max_workers=1) as ex:
            fut = ex.submit(self._execute_teaser, src, dst)
            try:
                T_rel, inlier_pts, n_in = fut.result(
                    timeout=self.teaser_timeout)
            except concurrent.futures.TimeoutError:
                self.get_logger().error(
                    f'TEASER++ timed out (>{self.teaser_timeout} s) — '
                    'degenerate correspondences.')
                T_rel, inlier_pts, n_in = None, np.empty((0, 3)), 0

        reg_ms = (time.monotonic() - t0) * 1000.0
        self.get_logger().info(
            f'TEASER++ {reg_ms/1000:.3f}s | inliers={n_in}/{len(common)}')

        if T_rel is None:
            self.get_logger().warn('TEASER++ failed — resetting keyframe')
            self._set_keyframe(curr_features, curr_pcd, dbg_header)
            return

        # ── Optical frame -> chaser frame ─────────────────────
        raw_rot = (self.R_H2Chaser
                   * R_sci.from_matrix(T_rel[:3, :3])
                   * self.R_H2Chaser.inv()).as_matrix()
        raw_trans = self.R_H2Chaser.apply(T_rel[:3, 3])

        # ── Jump detection ────────────────────────────────────
        jump = False
        if self.prev_rot is not None and self.prev_trans is not None:
            td = np.linalg.norm(raw_trans - self.prev_trans)
            R_diff = raw_rot @ self.prev_rot.T
            cos_t = np.clip((np.trace(R_diff) - 1.0) / 2.0, -1.0, 1.0)
            rd = np.degrees(np.arccos(cos_t))
            if td > self.DIST_THRESH or rd > self.ANGLE_THRESH:
                jump = True
                self.get_logger().warn(
                    f'Pose jump rejected: motion differs from the previous frame by '
                    f'{td:.3f} m / {rd:.1f} deg')

        if (n_in < self.MIN_INLIERS or jump) and self.prev_rot is not None:
            rot_out, trans_out = self.prev_rot, self.prev_trans
        else:
            rot_out, trans_out = raw_rot, raw_trans

        self.prev_rot, self.prev_trans = rot_out, trans_out

        self._set_keyframe(curr_features, curr_pcd, dbg_header)
        self._publish_pose(rot_out, trans_out, header)
        if self.publish_debug:
            self._publish_debug(T_rel[:3, :3], T_rel[:3, 3], dst, inlier_pts, dbg_header)

    def _execute_teaser(self, src: np.ndarray, dst: np.ndarray
                        ) -> Tuple[Optional[np.ndarray], np.ndarray, int]:
        if len(src) < 3:
            return None, np.empty((0, 3)), 0

        if not (np.all(np.isfinite(src)) and np.all(np.isfinite(dst))):
            self.get_logger().warn('TEASER input has non-finite points — skipping')
            return None, np.empty((0, 3)), 0

        try:
            solver = teaserpp_python.RobustRegistrationSolver(
                self.teaser_params)
            solver.solve(np.ascontiguousarray(src.T),
                         np.ascontiguousarray(dst.T))
            sol = solver.getSolution()
            inlier_idx = solver.getRotationInliers()
        except Exception as exc:
            self.get_logger().error(f'TEASER++ exception: {exc}')
            return None, np.empty((0, 3)), 0

        Rm = np.asarray(sol.rotation, dtype=float)
        if (Rm.shape != (3, 3)
                or not np.all(np.isfinite(Rm))
                or abs(np.linalg.det(Rm) - 1.0) > 1e-3
                or np.linalg.norm(Rm.T @ Rm - np.eye(3)) > 1e-3):
            self.get_logger().warn(
                f'TEASER returned non-SO(3) rotation '
                f'(det={np.linalg.det(Rm):.3e}) — treating as failure')
            return None, np.empty((0, 3)), 0

        T = np.eye(4)
        T[:3, :3] = sol.rotation
        T[:3, 3] = sol.translation

        inlier_pts = dst[inlier_idx] if len(inlier_idx) else np.empty((0, 3))
        return T, inlier_pts, len(inlier_idx)

    def _set_keyframe(self, features: Dict[int, np.ndarray],
                      pcd: o3d.geometry.PointCloud, header: Header):
        self.kf_features = copy.deepcopy(features)
        self.kf_pcd = copy.deepcopy(pcd)
        if self.publish_debug:
            self.pub_kf.publish(
                pc2.create_cloud_xyz32(header, np.asarray(pcd.points)))

    # ──────────────────────────────────────────────────────────
    # Output
    # ──────────────────────────────────────────────────────────

    def _publish_pose(self, rot: np.ndarray, trans: np.ndarray,
                      header: Header):
        q = R_sci.from_matrix(rot).as_quat()   # [x, y, z, w]
        m = PoseStamped()
        m.header = header
        m.pose.position.x = float(trans[0])
        m.pose.position.y = float(trans[1])
        m.pose.position.z = float(trans[2])
        m.pose.orientation.x = float(q[0])
        m.pose.orientation.y = float(q[1])
        m.pose.orientation.z = float(q[2])
        m.pose.orientation.w = float(q[3])
        self.pub_pose.publish(m)

    def _publish_debug(self, rot, trans, dst, inlier_pts, header):
        # Red: keyframe moved by the estimated motion (optical frame).
        if self.kf_pcd is not None:
            T = np.eye(4)
            T[:3, :3] = rot
            T[:3, 3] = trans
            red = copy.deepcopy(self.kf_pcd)
            red.transform(T)
            self.pub_red.publish(
                pc2.create_cloud_xyz32(header, np.asarray(red.points)))

        self.pub_blue.publish(pc2.create_cloud_xyz32(header, dst))

        if len(inlier_pts):
            self.pub_yellow.publish(
                pc2.create_cloud_xyz32(header, inlier_pts))

    def _make_header(self, stamp_secs: float, frame_id: str) -> Header:
        h = Header()
        h.stamp.sec = int(stamp_secs)
        h.stamp.nanosec = int((stamp_secs - int(stamp_secs)) * 1e9)
        h.frame_id = frame_id
        return h


def main(args=None):
    rclpy.init(args=args)
    node = SparseFrontEnd()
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
