#!/usr/bin/env python3
"""
sparse_front_end_sim.py
-----------------------
Sparse front end for simulation (Gazebo RGB-D camera). Same role as
sparse_front_end (hardware), with the OAK-D FeatureTracker replaced by an
OpenCV equivalent:

  1. Cell-based corner detection (Shi-Tomasi, goodFeaturesToTrack) + pyramidal
     Lucas-Kanade tracking with forward-backward check -> persistent 2D ids.
  2. Depth unprojection (median depth patch) -> 3D points in the optical frame.
  3. TEASER++ on id-matched 3D correspondences between consecutive frames.
  4. Publishes the relative pose on /estimation/target_pose_rel.

Kept separate from sparse_front_end: the parameters and TEASER++ settings
differ (absolute noise bound instead of a gain, PMC_EXACT, cbar2 0.1).

Subscribes
  rgb_topic, depth_topic   Image (approximate time sync)
  camera_info_topic        CameraInfo (overrides the fx/fy/cx/cy parameters)
  /tracking/enable         start/stop (latched); rising edge resets tracker + keyframe

Publishes
  /estimation/target_pose_rel   PoseStamped, header frame {chaser_namespace}/base_link
  publish_debug:=true only:
  /estimation/debug/keyframe_pcd, matched_features, aligned_keyframe, inliers_points,
  /estimation/debug/features_raw (before bbox), features_bbox (after bbox)
  -> use features_raw / features_bbox in RViz to tune bbox_min / bbox_max

Frames: points in the camera optical frame; the result is rotated into the
chaser frame with the `R_H2Chaser` parameter (3x3, row-major), the same
rotation as the other front ends: [[0,0,1],[1,0,0],[0,1,0]] (FRD-style axes).
The thesis used [[-1,0,0],[0,0,1],[0,1,0]] here (same omega z, x / y swapped).

Sample usage
    ros2 run visual_pose_estimator sparse_front_end_sim
    ros2 run visual_pose_estimator sparse_front_end_sim --ros-args \\
        -p publish_debug:=true -p bbox_max:="[0.8, 0.45, 3.0]"
"""

import concurrent.futures
import copy
import time

import cv2
import message_filters
import numpy as np
import open3d as o3d
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
import teaserpp_python
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation as R_sci
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from std_msgs.msg import Header

from visual_pose_estimator.utils.feature_tracker import FeatureTracker
from visual_pose_estimator.utils.tracking_enable import TrackingEnable


# ─────────────────────────────────────────────────────────────
#  Node
# ─────────────────────────────────────────────────────────────
class SparseFrontEndSim(Node):

    def __init__(self):
        super().__init__('sparse_front_end_sim')

        # ── Parameters ────────────────────────────────────────
        self.declare_parameter('rgb_topic',         '/rgbd_cam/rgbd/image')
        self.declare_parameter('depth_topic',       '/rgbd_cam/rgbd/depth_image')
        self.declare_parameter('camera_info_topic', '/rgbd_cam/rgbd/camera_info')
        self.declare_parameter('chaser_namespace',  'crackle')

        # Intrinsics fallback (Gazebo D435i-like), overridden by camera_info
        self.declare_parameter('fx',    343.159)
        self.declare_parameter('fy',    343.159)
        self.declare_parameter('cx',    319.5)
        self.declare_parameter('cy',    179.5)
        self.declare_parameter('img_w', 640)
        self.declare_parameter('img_h', 360)

        # Depth validity [m]
        self.declare_parameter('depth_min_m',   0.1)
        self.declare_parameter('depth_max_m',   8.0)

        # Bbox crop in camera frame [m]
        self.declare_parameter('bbox_min', [-0.8, -0.35, 0.1])
        self.declare_parameter('bbox_max', [ 0.8,  0.45, 4.0])

        # Feature tracker
        self.declare_parameter('feat_n_cells_x',       4)
        self.declare_parameter('feat_n_cells_y',       4)
        self.declare_parameter('feat_target_total',  512)
        self.declare_parameter('feat_quality_level', 0.15)   # goodFeaturesToTrack qualityLevel
        self.declare_parameter('feat_min_dist_sq',  50.0)    # px², ≈7 px apart
        self.declare_parameter('feat_lk_win_size',    21)
        self.declare_parameter('feat_lk_levels',       3)
        self.declare_parameter('feat_fb_error_thresh', 0.1)  # px
        self.declare_parameter('feat_max_track_age',  60)    # frames

        # Depth patch radius for the median depth lookup
        self.declare_parameter('depth_patch_radius',    2)

        # TEASER++
        self.declare_parameter('teaser_noise_bound',  0.005)   # metres
        self.declare_parameter('teaser_max_corr',      300)
        self.declare_parameter('teaser_min_inliers',     5)
        self.declare_parameter('teaser_timeout_sec',   5.0)

        # Jump rejection
        self.declare_parameter('jump_angle_thresh_deg', 15.0)
        self.declare_parameter('jump_dist_thresh_m',     0.5)

        # Outlier rejection on the 3D feature cloud
        self.declare_parameter('outlier_rejection',         False)
        self.declare_parameter('outlier_nb_neighbors',        20)
        self.declare_parameter('outlier_std_ratio',          0.5)

        # Process every Nth frame
        self.declare_parameter('regis_frame_skip', 1)

        # RGB + depth approximate sync tolerance [s]
        self.declare_parameter('sync_slop_sec', 0.05)

        # Optical -> chaser rotation (row-major)
        self.declare_parameter('R_H2Chaser', [0., 0., 1.,
                                               1., 0., 0.,
                                               0., 1., 0.])

        self.declare_parameter('publish_debug', False)

        # ── Read parameters ───────────────────────────────────
        rgb_topic         = self.get_parameter('rgb_topic').value
        depth_topic       = self.get_parameter('depth_topic').value
        cam_info_topic    = self.get_parameter('camera_info_topic').value
        chaser_ns         = self.get_parameter('chaser_namespace').value

        self.fx = self.get_parameter('fx').value
        self.fy = self.get_parameter('fy').value
        self.cx = self.get_parameter('cx').value
        self.cy = self.get_parameter('cy').value

        self.depth_min = self.get_parameter('depth_min_m').value
        self.depth_max = self.get_parameter('depth_max_m').value

        self.min_bound = np.array(self.get_parameter('bbox_min').value)
        self.max_bound = np.array(self.get_parameter('bbox_max').value)

        self.depth_patch_r = self.get_parameter('depth_patch_radius').value

        self.TEASER_MAX_CORR    = self.get_parameter('teaser_max_corr').value
        self.TEASER_MIN_INLIERS = self.get_parameter('teaser_min_inliers').value
        self.TEASER_TIMEOUT     = self.get_parameter('teaser_timeout_sec').value

        self.ANGLE_THRESH = self.get_parameter('jump_angle_thresh_deg').value
        self.DIST_THRESH  = self.get_parameter('jump_dist_thresh_m').value

        self.en_outlier = self.get_parameter('outlier_rejection').value
        self.out_nb     = self.get_parameter('outlier_nb_neighbors').value
        self.out_std    = self.get_parameter('outlier_std_ratio').value

        self.frame_skip = self.get_parameter('regis_frame_skip').value
        sync_slop       = self.get_parameter('sync_slop_sec').value

        self.R_H2Chaser = R_sci.from_matrix(
            np.array(self.get_parameter('R_H2Chaser').value, dtype=float).reshape(3, 3))
        self.publish_debug = self.get_parameter('publish_debug').value

        self.chaser_body_frame_id = f'{chaser_ns}/base_link'
        # Debug clouds are in the optical frame, so they are stamped with it
        # (static TF base_link -> camera_optical in robot_launch.py).
        self.debug_frame_id = f'{chaser_ns}/camera_optical'

        # ── TEASER++ params ───────────────────────────────────
        noise_bound = self.get_parameter('teaser_noise_bound').value
        self.teaser_params = teaserpp_python.RobustRegistrationSolver.Params()
        self.teaser_params.cbar2                 = 0.1
        self.teaser_params.noise_bound           = noise_bound
        self.teaser_params.estimate_scaling      = False
        self.teaser_params.rotation_estimation_algorithm = (
            teaserpp_python.RobustRegistrationSolver.ROTATION_ESTIMATION_ALGORITHM.GNC_TLS)
        self.teaser_params.rotation_gnc_factor           = 1.4
        self.teaser_params.rotation_max_iterations = 1000
        self.teaser_params.rotation_cost_threshold        = 1e-6
        self.teaser_params.inlier_selection_mode = (
            teaserpp_python.RobustRegistrationSolver.INLIER_SELECTION_MODE.PMC_EXACT)

        # ── Feature tracker ───────────────────────────────────
        self.tracker = FeatureTracker(
            img_w            = self.get_parameter('img_w').value,
            img_h            = self.get_parameter('img_h').value,
            n_cells_x        = self.get_parameter('feat_n_cells_x').value,
            n_cells_y        = self.get_parameter('feat_n_cells_y').value,
            target_total     = self.get_parameter('feat_target_total').value,
            quality_level    = self.get_parameter('feat_quality_level').value,
            min_dist_sq      = self.get_parameter('feat_min_dist_sq').value,
            lk_win_size      = self.get_parameter('feat_lk_win_size').value,
            lk_levels        = self.get_parameter('feat_lk_levels').value,
            fb_error_thresh  = self.get_parameter('feat_fb_error_thresh').value,
            max_track_age    = self.get_parameter('feat_max_track_age').value,
        )

        # ── State ─────────────────────────────────────────────
        self._reset_state()

        # ── Publishers ────────────────────────────────────────
        self.pub_pose = self.create_publisher(
            PoseStamped, '/estimation/target_pose_rel', 10)
        if self.publish_debug:
            self.pub_kf = self.create_publisher(
                PointCloud2, '/estimation/debug/keyframe_pcd', 10)
            self.pub_matched = self.create_publisher(
                PointCloud2, '/estimation/debug/matched_features', 10)
            self.pub_aligned = self.create_publisher(
                PointCloud2, '/estimation/debug/aligned_keyframe', 10)
            self.pub_inliers = self.create_publisher(
                PointCloud2, '/estimation/debug/inliers_points', 10)
            # bbox tuning: all 3D features before / after the crop
            self.pub_debug_raw = self.create_publisher(
                PointCloud2, '/estimation/debug/features_raw', 10)
            self.pub_debug_bbox = self.create_publisher(
                PointCloud2, '/estimation/debug/features_bbox', 10)

        # ── Subscribers ───────────────────────────────────────
        # CameraInfo overrides the intrinsics parameters (static)
        self.sub_info = self.create_subscription(
            CameraInfo, cam_info_topic,
            self._camera_info_cb, qos_profile_sensor_data)

        sub_rgb   = message_filters.Subscriber(self, Image, rgb_topic,
                                               qos_profile=qos_profile_sensor_data)
        sub_depth = message_filters.Subscriber(self, Image, depth_topic,
                                               qos_profile=qos_profile_sensor_data)

        self._sync = message_filters.ApproximateTimeSynchronizer(
            [sub_rgb, sub_depth],
            queue_size=5,
            slop=sync_slop,
        )
        self._sync.registerCallback(self._callback_rgbd)

        self.get_logger().info(
            f'sparse_front_end_sim started | '
            f'rgb={rgb_topic} | depth={depth_topic} | '
            f'frame_id={self.chaser_body_frame_id} | '
            f'frame_skip={self.frame_skip} | '
            f'noise_bound={noise_bound:.4f} m | debug={self.publish_debug}')

        # Last: may call _on_enable() immediately (autostart)
        self.tracking = TrackingEnable(self, self._on_enable)

    # ─────────────────────────────────────────────────────────
    #  Start / stop
    # ─────────────────────────────────────────────────────────
    def _reset_state(self):
        self.tracker.reset()
        self.kf_features: dict = {}    # {id: np.array([X,Y,Z])} previous-frame 3D features
        self.kf_pcd      = None
        self.prev_rot    = None        # last accepted rotation
        self.prev_trans  = None        # last accepted translation
        self.frame_counter = 0

    def _on_enable(self):
        self.get_logger().info('Resetting RGBD feature registration state.')
        self._reset_state()

    # ─────────────────────────────────────────────────────────
    #  Callbacks
    # ─────────────────────────────────────────────────────────
    def _camera_info_cb(self, msg: CameraInfo):
        """Override parameter-provided intrinsics with live camera_info."""
        if msg.k[0] > 0:
            self.fx = msg.k[0]
            self.fy = msg.k[4]
            self.cx = msg.k[2]
            self.cy = msg.k[5]
            self.get_logger().info(
                f'Intrinsics from camera_info: '
                f'fx={self.fx:.3f} fy={self.fy:.3f} '
                f'cx={self.cx:.3f} cy={self.cy:.3f}',
                throttle_duration_sec=10.0)

    def _callback_rgbd(self, rgb_msg: Image, depth_msg: Image):
        """Synchronised RGB + depth: tracking -> unprojection -> TEASER++."""
        if not self.tracking.enabled:
            return

        # Frame skip
        self.frame_counter += 1
        if self.frame_counter % self.frame_skip != 0:
            return
        self.frame_counter = 0

        stamp = rgb_msg.header.stamp.sec + rgb_msg.header.stamp.nanosec * 1e-9

        # ── Decode RGB → greyscale ────────────────────────────
        img_arr = self._decode_image(rgb_msg)
        if img_arr is None:
            return

        if img_arr.ndim == 3 and img_arr.shape[2] == 3:
            grey = cv2.cvtColor(img_arr, cv2.COLOR_BGR2GRAY)
        elif img_arr.ndim == 3 and img_arr.shape[2] == 1:
            grey = img_arr[:, :, 0]
        else:
            grey = img_arr

        # ── Decode depth ──────────────────────────────────────
        depth_arr = self._decode_depth(depth_msg)
        if depth_arr is None:
            return

        # ── Track features ────────────────────────────────────
        tracked_2d, new_ids = self.tracker.process(grey)
        if len(tracked_2d) < 3:
            self.get_logger().warn(
                f'Too few tracked 2D features: {len(tracked_2d)}',
                throttle_duration_sec=2.0)
            return

        # ── Unproject to 3D ───────────────────────────────────
        features_3d = self._unproject_features(tracked_2d, depth_arr)

        n_tracked     = len(tracked_2d)
        n_unprojected = len(features_3d)
        self.get_logger().info(
            f'tracked={n_tracked} | 3d={n_unprojected} | new_this_frame={len(new_ids)}',
            throttle_duration_sec=1.0)

        if n_unprojected < 3:
            self.get_logger().warn(
                f'Too few 3D features: {n_unprojected}.',
                throttle_duration_sec=2.0)
            return

        # ── Evict 2D tracks with no valid depth ───────────────
        for fid in set(tracked_2d.keys()) - set(features_3d.keys()):
            self.tracker.remove(fid)

        if self.publish_debug:
            raw_header = self._make_header(stamp, self.debug_frame_id)
            self.pub_debug_raw.publish(
                pc2.create_cloud_xyz32(raw_header, list(features_3d.values())))

        # ── Bbox crop ─────────────────────────────────────────
        features_3d = {
            fid: pt for fid, pt in features_3d.items()
            if np.all(pt >= self.min_bound) and np.all(pt <= self.max_bound)
        }
        if self.publish_debug and features_3d:
            raw_header = self._make_header(stamp, self.debug_frame_id)
            self.pub_debug_bbox.publish(
                pc2.create_cloud_xyz32(raw_header, list(features_3d.values())))

        if len(features_3d) < 3:
            self.get_logger().warn('Bbox removed all features', throttle_duration_sec=2.0)
            return

        # ── Build O3D cloud ───────────────────────────────────
        pts_arr = np.array(list(features_3d.values()), dtype=np.float32)
        curr_pcd = o3d.geometry.PointCloud()
        curr_pcd.points = o3d.utility.Vector3dVector(pts_arr)

        if self.en_outlier and len(curr_pcd.points) > self.out_nb:
            curr_pcd, inlier_idx = curr_pcd.remove_statistical_outlier(
                nb_neighbors=self.out_nb, std_ratio=self.out_std)
            inlier_ids  = [list(features_3d.keys())[i] for i in inlier_idx]
            features_3d = {fid: features_3d[fid] for fid in inlier_ids
                           if fid in features_3d}

        header = self._make_header(stamp, self.debug_frame_id)   # debug clouds only

        # ── Rolling keyframe initialisation ───────────────────
        if not self.kf_features:
            self.get_logger().info(
                f'Initialising rolling keyframe with {len(features_3d)} features')
            self._set_keyframe(features_3d, curr_pcd, header)
            return

        # ── ID correspondences (previous frame → current frame) ──
        # kf_features is the previous frame only (rolled every frame below),
        # so TEASER++ always sees a pure 1-frame delta.
        common_ids = list(self.kf_features.keys() & features_3d.keys())
        if len(common_ids) < 3:
            self.get_logger().warn(
                f'Too few common IDs ({len(common_ids)}) — resetting keyframe')
            self._set_keyframe(features_3d, curr_pcd, header)
            return

        if len(common_ids) > self.TEASER_MAX_CORR:
            common_ids = common_ids[:self.TEASER_MAX_CORR]

        src_pts = np.array([self.kf_features[i] for i in common_ids])
        dst_pts = np.array([features_3d[i]       for i in common_ids])

        self.get_logger().info(
            f'TEASER correspondences: {len(common_ids)} kf={len(self.kf_features)}',
            throttle_duration_sec=0.5)

        if self.publish_debug:
            self.pub_matched.publish(
                pc2.create_cloud_xyz32(header, dst_pts.tolist()))

        # ── TEASER++ ──────────────────────────────────────────
        t0 = time.monotonic()
        T_rel, inlier_pts, num_inliers = self._execute_teaser(src_pts, dst_pts)
        self.get_logger().info(
            f'TEASER++ {time.monotonic()-t0:.3f}s | inliers={num_inliers}/{len(common_ids)}')

        if T_rel is None:
            self.get_logger().warn('TEASER++ failed — resetting keyframe')
            self._set_keyframe(features_3d, curr_pcd, header)
            return

        raw_rot   = T_rel[:3, :3]
        raw_trans = T_rel[:3, 3]

        # ── Jump detection ────────────────────────────────────
        jump_flag = False
        if self.prev_rot is not None:
            td = np.linalg.norm(raw_trans - self.prev_trans)
            R_diff    = raw_rot @ self.prev_rot.T
            cos_theta = np.clip((np.trace(R_diff) - 1.0) / 2.0, -1.0, 1.0)
            rd = np.degrees(np.arccos(cos_theta))
            if td > self.DIST_THRESH or rd > self.ANGLE_THRESH:
                jump_flag = True
                self.get_logger().warn(
                    f'Pose jump rejected: motion differs from the previous frame by '
                    f'{td:.3f} m / {rd:.1f} deg')

        # ── Accept or fall back ───────────────────────────────
        if (num_inliers < self.TEASER_MIN_INLIERS or jump_flag) \
                and self.prev_rot is not None:
            rot_out   = self.prev_rot
            trans_out = self.prev_trans
        else:
            rot_out   = raw_rot
            trans_out = raw_trans

        self.prev_rot   = rot_out
        self.prev_trans = trans_out

        # ── Optical frame → chaser frame (output only; internal state stays optical) ──
        rot_body   = (self.R_H2Chaser
                      * R_sci.from_matrix(rot_out)
                      * self.R_H2Chaser.inv()).as_matrix()
        trans_body = self.R_H2Chaser.apply(trans_out)

        if self.publish_debug:
            if len(inlier_pts) > 0:
                self.pub_inliers.publish(
                    pc2.create_cloud_xyz32(header, inlier_pts.tolist()))
            if self.kf_pcd is not None:
                T_kf = np.eye(4)
                T_kf[:3, :3] = rot_out
                T_kf[:3, 3]  = trans_out
                aligned_kf = copy.deepcopy(self.kf_pcd)
                aligned_kf.transform(T_kf)
                debug_header = self._make_header(stamp, self.debug_frame_id)
                self.pub_aligned.publish(
                    pc2.create_cloud_xyz32(debug_header,
                                           np.asarray(aligned_kf.points).tolist()))

        # ── Publish pose (chaser frame) ───────────────────────
        q_out    = R_sci.from_matrix(rot_body).as_quat()  # [x, y, z, w]
        pose_msg = PoseStamped()
        pose_msg.header = self._make_header(stamp, self.chaser_body_frame_id)
        pose_msg.pose.position.x    = float(trans_body[0])
        pose_msg.pose.position.y    = float(trans_body[1])
        pose_msg.pose.position.z    = float(trans_body[2])
        pose_msg.pose.orientation.x = float(q_out[0])
        pose_msg.pose.orientation.y = float(q_out[1])
        pose_msg.pose.orientation.z = float(q_out[2])
        pose_msg.pose.orientation.w = float(q_out[3])
        self.pub_pose.publish(pose_msg)

        self.get_logger().info(
            f'Published pose | '
            f'rot_norm={np.linalg.norm(R_sci.from_matrix(rot_body).as_rotvec()):.4f} rad '
            f'| trans={np.linalg.norm(trans_body):.4f} m')

        # ── Roll keyframe unconditionally (pure 1-frame delta next time) ──
        self._set_keyframe(features_3d, curr_pcd, header)

    # ─────────────────────────────────────────────────────────
    #  Image decoding
    # ─────────────────────────────────────────────────────────
    def _decode_image(self, msg: Image) -> np.ndarray | None:
        """mono8/8UC1 -> HxW, rgb8/bgr8 -> HxWx3 (BGR) uint8."""
        try:
            if msg.encoding == 'mono8' or msg.encoding == '8UC1':
                return np.frombuffer(msg.data, dtype=np.uint8).reshape(
                    msg.height, msg.width)

            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, -1)
            if msg.encoding == 'rgb8':
                arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            return arr
        except Exception as e:
            self.get_logger().warn(f'Image decode failed: {e}')
            return None

    def _decode_depth(self, msg: Image) -> np.ndarray | None:
        """Depth image -> HxW float32 metres (32FC1 metres or 16UC1 millimetres)."""
        try:
            if msg.encoding == '32FC1':
                arr = np.frombuffer(msg.data, dtype=np.float32).reshape(
                    msg.height, msg.width)
            elif msg.encoding == '16UC1':
                arr = np.frombuffer(msg.data, dtype=np.uint16).reshape(
                    msg.height, msg.width).astype(np.float32) / 1000.0
            else:
                self.get_logger().warn(
                    f'Unknown depth encoding: {msg.encoding}', throttle_duration_sec=5.0)
                return None
            return arr
        except Exception as e:
            self.get_logger().warn(f'Depth decode failed: {e}')
            return None

    # ─────────────────────────────────────────────────────────
    #  Depth unprojection
    # ─────────────────────────────────────────────────────────
    def _unproject_features(self,
                            tracked_2d: dict[int, np.ndarray],
                            depth_arr: np.ndarray) -> dict[int, np.ndarray]:
        """
        {id: [u, v]} -> {id: [X, Y, Z]} (optical frame) using the median of the
        valid depth pixels in a small patch around each feature.
        """
        h, w = depth_arr.shape
        r    = self.depth_patch_r
        out  = {}

        for fid, pt in tracked_2d.items():
            u, v = int(round(pt[0])), int(round(pt[1]))
            if u < 0 or u >= w or v < 0 or v >= h:
                continue

            u0, u1 = max(0, u - r), min(w, u + r + 1)
            v0, v1 = max(0, v - r), min(h, v + r + 1)
            patch  = depth_arr[v0:v1, u0:u1]

            valid  = patch[np.isfinite(patch) &
                           (patch > self.depth_min) &
                           (patch < self.depth_max)]
            if valid.size == 0:
                continue
            z = float(np.median(valid))

            x = (u - self.cx) * z / self.fx
            y = (v - self.cy) * z / self.fy
            out[fid] = np.array([x, y, z], dtype=np.float64)

        return out

    # ─────────────────────────────────────────────────────────
    #  TEASER++ wrapper
    # ─────────────────────────────────────────────────────────
    def _execute_teaser(self, src: np.ndarray, dst: np.ndarray):
        """
        TEASER++ on matched points (src = keyframe, dst = current).
        Returns (T_rel 4x4, inlier_pts Nx3, num_inliers), or (None, empty, 0)
        on failure / timeout.
        """
        if len(src) < 3:
            return None, np.empty((0, 3)), 0

        src_T = np.ascontiguousarray(src.T)
        dst_T = np.ascontiguousarray(dst.T)

        def _run():
            solver = teaserpp_python.RobustRegistrationSolver(self.teaser_params)
            solver.solve(src_T, dst_T)
            sol    = solver.getSolution()
            T_rel  = np.eye(4)
            T_rel[:3, :3] = sol.rotation
            T_rel[:3, 3]  = sol.translation
            try:
                idx     = np.array(solver.getInlierMaxClique(), dtype=int)
                n_in    = len(idx)
                in_pts  = dst[idx] if n_in > 0 else np.empty((0, 3))
            except Exception:
                n_in, in_pts = 0, np.empty((0, 3))
            return T_rel, in_pts, n_in

        with concurrent.futures.ThreadPoolExecutor(max_workers=1) as ex:
            fut = ex.submit(_run)
            try:
                return fut.result(timeout=self.TEASER_TIMEOUT)
            except concurrent.futures.TimeoutError:
                self.get_logger().error(
                    'TEASER++ timed out — degenerate correspondences')
                return None, np.empty((0, 3)), 0
            except Exception as e:
                self.get_logger().error(f'TEASER++ exception: {e}')
                return None, np.empty((0, 3)), 0

    # ─────────────────────────────────────────────────────────
    #  Keyframe / helpers
    # ─────────────────────────────────────────────────────────
    def _set_keyframe(self, features: dict, pcd: o3d.geometry.PointCloud,
                      header: Header):
        self.kf_features = features
        self.kf_pcd      = pcd
        if self.publish_debug:
            self.pub_kf.publish(
                pc2.create_cloud_xyz32(header, np.asarray(pcd.points).tolist()))

    def _make_header(self, stamp_secs: float, frame_id: str) -> Header:
        h = Header()
        h.frame_id      = frame_id
        h.stamp.sec     = int(stamp_secs)
        h.stamp.nanosec = int((stamp_secs - int(stamp_secs)) * 1e9)
        return h


def main(args=None):
    rclpy.init(args=args)
    node = SparseFrontEndSim()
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
