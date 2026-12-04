#!/usr/bin/env python3
"""
camera_femto_bolt.py
--------------------
Orbbec Femto Bolt acquisition node for hardware runs. Drop-in replacement for
camera_oak: same topics, frame, QoS and message layouts, so the front ends,
range_bearing and the bag tooling run unchanged.

Differences to camera_oak (what the Bolt does not have on board):
  - Feature tracking runs on the host: OpenCV FeatureTracker (the one
    sparse_front_end_sim uses) on the ToF IR amplitude image, which is
    pixel-aligned with depth.
  - Depth and IR are undistorted on the host to a pinhole image (one remap per
    frame, nearest for depth), so all published data is "rectified" like the
    OAK's left camera: CameraInfo carries zero distortion and every pinhole
    lift downstream (sparse_front_end bag_raw, this node) stays exact.
  - Flying pixels at depth edges (ToF mixed pixels) are dropped before lifting.

Publishes (all in the camera optical frame {chaser_namespace}/camera_optical,
x right, y down, z forward)
  /features               PointCloud2 (x, y, z, id)  3D-lifted tracked features,
                                                     id = tracker id
  /camera/filtered_points PointCloud2 (x, y, z)      cropped dense cloud
  /camera/camera_info     CameraInfo (latched)       intrinsics of the undistorted image
  optional, raw (publish_raw_image / publish_raw_depth):
  /camera/image_rect      Image mono8                undistorted IR, fixed gain
  /camera/depth/image_raw Image 16UC1 [mm]           undistorted, edge-filtered depth
  /features/tracks_2d     PointCloud2 (u, v, id)     raw 2D tracks, for
                                                     sparse_front_end source:=bag_raw

Not gated: publishes continuously from start-up, like camera_oak.

Stamps: stamp_source:=device (default) is the device clock, seconds since device
boot -- the same meaning as camera_oak. stamp_source:=host maps the exposure
time to host wall-clock time (global timestamp when supported).

Requires: pyorbbecsdk2 (Orbbec SDK v2) and the Orbbec udev rule
(scripts/install_deps.sh installs both).

Sample usage
    ros2 run visual_pose_estimator camera_femto_bolt
    ros2 launch visual_pose_estimator robot_launch.py domain:=hw camera:=bolt

    # raw subset for offline re-processing:
    ros2 run visual_pose_estimator camera_femto_bolt --ros-args \\
        -p publish_raw_image:=true -p publish_raw_depth:=true

    # wide field of view (binned, 30 fps):
    ros2 run visual_pose_estimator camera_femto_bolt --ros-args -p depth_mode:=wfov_binned
"""

import queue
import threading
import time
from typing import Dict, List, Optional

import cv2
import numpy as np
import open3d as o3d
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
from pyorbbecsdk import (Config, Context, OBClockType, OBFormat,
                         OBFrameAggregateOutputMode, OBSensorType, Pipeline)
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField, Image, CameraInfo
from std_msgs.msg import Header

from visual_pose_estimator.utils.feature_tracker import FeatureTracker


# Femto Bolt depth modes (depth and IR share the resolution).
_DEPTH_MODES = {
    'nfov_unbinned': (640, 576),    # 30 fps, ~0.5-3.9 m
    'nfov_binned': (320, 288),      # 30 fps, lower noise, lower resolution
    'wfov_binned': (512, 512),      # 30 fps
    'wfov_unbinned': (1024, 1024),  # 15 fps max
}

# Sparse feature cloud layout: xyz float32 + id uint32, 16 bytes per point.
_FEATURE_FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name='id', offset=12, datatype=PointField.UINT32, count=1),
]
_FEATURE_POINT_STEP = 16

# Raw 2D track layout: u, v float32 + id uint32, 12 bytes per point.
_TRACK2D_FIELDS = [
    PointField(name='u', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='v', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='id', offset=8, datatype=PointField.UINT32, count=1),
]
_TRACK2D_POINT_STEP = 12


class CameraFemtoBolt(Node):

    def __init__(self):
        super().__init__('camera_femto_bolt')

        # ── Namespaces and topics (same as camera_oak) ────────
        self.declare_parameter('chaser_namespace', 'crackle')
        self.declare_parameter('feature_topic', '/features')
        self.declare_parameter('dense_topic', '/camera/filtered_points')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('image_topic', '/camera/image_rect')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('tracks_2d_topic', '/features/tracks_2d')

        chaser_ns = self.get_parameter('chaser_namespace').value
        self.feature_topic = self.get_parameter('feature_topic').value
        self.dense_topic = self.get_parameter('dense_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.image_topic = self.get_parameter('image_topic').value
        self.depth_topic = self.get_parameter('depth_topic').value
        self.tracks_2d_topic = self.get_parameter('tracks_2d_topic').value

        self.camera_optical_frame_id = f'{chaser_ns}/camera_optical'

        # ── Camera parameters ─────────────────────────────────
        self.declare_parameter('serial', '')                  # '' = first device
        self.declare_parameter('depth_mode', 'nfov_unbinned')
        self.declare_parameter('fps', 30)
        self.declare_parameter('stamp_source', 'device')      # device | host
        # Undistortion: 0.0 = only valid pixels (crops the corners), 1.0 = keep all.
        self.declare_parameter('undistort_alpha', 0.0)
        # IR amplitude mapped to 255 in the tracker image. Fixed gain on purpose:
        # LK assumes brightness constancy. Tune once on the target, then leave it.
        self.declare_parameter('ir_mono8_max', 1500.0)
        # Flying-pixel filter: drop a pixel if a 4-neighbour jumps by more
        # than edge_rel * z (0.0 = off).
        self.declare_parameter('edge_rel', 0.03)
        # Optional Orbbec SDK depth filters by name, e.g. ['NoiseRemovalFilter'].
        self.declare_parameter('sdk_filters', [''])

        # ── Feature tracker (names as in sparse_front_end_sim) ──
        self.declare_parameter('feat_n_cells_x', 4)
        self.declare_parameter('feat_n_cells_y', 4)
        self.declare_parameter('feat_target_total', 512)
        self.declare_parameter('feat_quality_level', 0.15)
        self.declare_parameter('feat_min_dist_sq', 50.0)
        self.declare_parameter('feat_lk_win_size', 21)
        self.declare_parameter('feat_lk_levels', 3)
        self.declare_parameter('feat_fb_error_thresh', 0.1)
        self.declare_parameter('feat_max_track_age', 60)
        self.declare_parameter('feat_depth_patch_radius', 2)

        # ── Raw recording toggles ─────────────────────────────
        self.declare_parameter('publish_raw_image', False)
        self.declare_parameter('publish_raw_depth', False)

        # ── Dense cloud decimation ────────────────────────────
        self.declare_parameter('dense_pixel_stride', 2)
        self.declare_parameter('dense_min_depth', 0.1)
        self.declare_parameter('dense_max_depth', 3.0)

        # ── Preprocessing (shared crop for both clouds, optical frame) ──
        self.declare_parameter('regis_bbox_min', [-1.8, -0.65, 0.1])
        self.declare_parameter('regis_bbox_max', [1.8, 0.65, 4.0])
        self.declare_parameter('regis_voxel_size', 0.00)
        self.declare_parameter('regis_enable_outlier_rejection', False)
        self.declare_parameter('regis_outlier_nb_neighbors', 60)
        self.declare_parameter('regis_outlier_std_dev', 1.4)

        self.declare_parameter('stats_every', 300)            # frames, 0 = off

        self._read_params()

        # ── Publishers (same QoS as camera_oak) ───────────────
        self.pub_feature = self.create_publisher(
            PointCloud2, self.feature_topic, 10)
        self.pub_dense = self.create_publisher(
            PointCloud2, self.dense_topic, 10)

        # Latched so a late subscriber or a bag replay gets the intrinsics.
        latched = QoSProfile(depth=1,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_caminfo = self.create_publisher(
            CameraInfo, self.camera_info_topic, latched)

        self.pub_image = None
        self.pub_depth = None
        if self.publish_raw_image:
            self.pub_image = self.create_publisher(
                Image, self.image_topic, 5)
        if self.publish_raw_depth:
            self.pub_depth = self.create_publisher(
                Image, self.depth_topic, 5)

        self.pub_tracks_2d = None
        self._record_tracks_2d = self.publish_raw_image or self.publish_raw_depth
        if self._record_tracks_2d:
            self.pub_tracks_2d = self.create_publisher(
                PointCloud2, self.tracks_2d_topic, 5)

        # ── Device (opened here so a missing camera fails the node at start) ──
        self._open_device()
        self._build_undistortion()
        self._build_caminfo()

        w, h = self._cam_w, self._cam_h
        us = np.arange(0, w, self.dense_stride)
        vs = np.arange(0, h, self.dense_stride)
        self._grid_u, self._grid_v = np.meshgrid(us, vs)

        g = self.get_parameter
        self.tracker = FeatureTracker(
            img_w=w, img_h=h,
            n_cells_x=g('feat_n_cells_x').value,
            n_cells_y=g('feat_n_cells_y').value,
            target_total=g('feat_target_total').value,
            quality_level=g('feat_quality_level').value,
            min_dist_sq=g('feat_min_dist_sq').value,
            lk_win_size=g('feat_lk_win_size').value,
            lk_levels=g('feat_lk_levels').value,
            fb_error_thresh=g('feat_fb_error_thresh').value,
            max_track_age=g('feat_max_track_age').value,
        )

        # Device thread hands frames to the ROS thread through this queue.
        self._fq: "queue.Queue" = queue.Queue(maxsize=4)
        self._running = True
        self._dev_thread = threading.Thread(target=self._run_device, daemon=True)
        self._dev_thread.start()
        self.create_timer(0.001, self._drain_queue)

        self.get_logger().info(
            f'camera_femto_bolt started | '
            f'feature -> {self.feature_topic} | '
            f'dense -> {self.dense_topic} | '
            f'raw_image={self.publish_raw_image} '
            f'raw_depth={self.publish_raw_depth} | '
            f'frame={self.camera_optical_frame_id}')

    # ──────────────────────────────────────────────────────────
    # Setup helpers
    # ──────────────────────────────────────────────────────────

    def _read_params(self):
        g = self.get_parameter

        self.serial = g('serial').value
        mode = str(g('depth_mode').value).lower()
        if mode not in _DEPTH_MODES:
            raise ValueError(f"depth_mode '{mode}' not one of {list(_DEPTH_MODES)}")
        self.depth_mode = mode
        self.fps = int(g('fps').value)
        self.stamp_source = str(g('stamp_source').value).lower()
        if self.stamp_source not in ('device', 'host'):
            raise ValueError(f"stamp_source '{self.stamp_source}' not one of ['device', 'host']")
        self.undistort_alpha = float(g('undistort_alpha').value)
        self.ir_max = float(g('ir_mono8_max').value)
        self.edge_rel = float(g('edge_rel').value)
        self.sdk_filter_names = {s.lower() for s in g('sdk_filters').value if s}
        self.depth_patch_r = g('feat_depth_patch_radius').value

        self.publish_raw_image = g('publish_raw_image').value
        self.publish_raw_depth = g('publish_raw_depth').value

        self.dense_stride = max(1, int(g('dense_pixel_stride').value))
        self.dense_min_depth = g('dense_min_depth').value
        self.dense_max_depth = g('dense_max_depth').value

        self.min_bound = np.array(list(g('regis_bbox_min').value))
        self.max_bound = np.array(list(g('regis_bbox_max').value))
        self.bbox = o3d.geometry.AxisAlignedBoundingBox(
            min_bound=self.min_bound, max_bound=self.max_bound)

        self.VOXEL_SIZE = g('regis_voxel_size').value
        self.en_outlier = g('regis_enable_outlier_rejection').value
        self.out_nb = g('regis_outlier_nb_neighbors').value
        self.out_std = g('regis_outlier_std_dev').value

        self.stats_every = int(g('stats_every').value)

    # ──────────────────────────────────────────────────────────
    # Orbbec device
    # ──────────────────────────────────────────────────────────

    def _open_device(self):
        ctx = Context()
        if self.stamp_source == 'host':
            # System timestamps on the host REALTIME clock (= ROS time).
            try:
                ctx.set_timestamp_clock_type(OBClockType.REALTIME)
            except Exception:
                pass

        devs = ctx.query_devices()
        if devs.get_count() == 0:
            raise RuntimeError('No Orbbec device found (USB 3 link, udev rule, power).')
        try:
            device = (devs.get_device_by_serial_number(self.serial) if self.serial
                      else devs.get_device_by_index(0))
        except Exception as e:
            raise RuntimeError(
                f'Cannot open the Orbbec device ({e}). Missing udev rule? '
                'Run scripts/install_deps.sh or add 99-obsensor-libusb.rules, then replug.') from e
        info = device.get_device_info()

        self._use_global_ts = False
        if self.stamp_source == 'host':
            # Device clock -> host clock: the stamp is exposure time, not USB arrival.
            try:
                if device.is_global_timestamp_supported():
                    device.enable_global_timestamp(True)
                    self._use_global_ts = True
            except Exception:
                pass

        self._pipe = Pipeline(device)
        w, h = _DEPTH_MODES[self.depth_mode]
        d_prof = (self._pipe.get_stream_profile_list(OBSensorType.DEPTH_SENSOR)
                  .get_video_stream_profile(w, h, OBFormat.Y16, self.fps))
        ir_prof = (self._pipe.get_stream_profile_list(OBSensorType.IR_SENSOR)
                   .get_video_stream_profile(w, h, OBFormat.Y16, self.fps))
        cfg = Config()
        cfg.enable_stream(d_prof)
        cfg.enable_stream(ir_prof)
        cfg.set_frame_aggregate_output_mode(OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)
        self._pipe.enable_frame_sync()
        self._cfg = cfg

        intr, dist = d_prof.get_intrinsic(), d_prof.get_distortion()
        self._cam_w, self._cam_h = int(intr.width), int(intr.height)
        self._K_raw = np.array([[intr.fx, 0., intr.cx],
                                [0., intr.fy, intr.cy],
                                [0., 0., 1.]])
        # OpenCV rational order: k1 k2 p1 p2 k3 k4 k5 k6
        self._dist_raw = np.array([dist.k1, dist.k2, dist.p1, dist.p2,
                                   dist.k3, dist.k4, dist.k5, dist.k6])

        # Optional SDK depth filters; all recommended filters off unless named.
        self._filters = []
        try:
            for f in device.get_sensor(OBSensorType.DEPTH_SENSOR).get_recommended_filters():
                f.enable(f.get_name().lower() in self.sdk_filter_names)
                if f.is_enabled():
                    self._filters.append(f)
        except Exception:
            pass

        self.get_logger().info(
            f'{info.get_name()} {info.get_serial_number()} | '
            f'{self.depth_mode} {self._cam_w}x{self._cam_h}@{self.fps} | '
            f'stamps {self.stamp_source}{" (global)" if self._use_global_ts else ""} | '
            f'sdk_filters {[f.get_name() for f in self._filters]}')

    def _build_undistortion(self):
        """Pinhole target K and remap tables for depth and IR (same sensor)."""
        size = (self._cam_w, self._cam_h)
        K, _ = cv2.getOptimalNewCameraMatrix(
            self._K_raw, self._dist_raw, size, self.undistort_alpha, size)
        self._map1, self._map2 = cv2.initUndistortRectifyMap(
            self._K_raw, self._dist_raw, None, K, size, cv2.CV_16SC2)
        self.fx, self.fy = float(K[0, 0]), float(K[1, 1])
        self.cx, self.cy = float(K[0, 2]), float(K[1, 2])
        self._K = K
        self.get_logger().info(
            f'Intrinsics (undistorted, alpha={self.undistort_alpha}): '
            f'fx={self.fx:.1f} fy={self.fy:.1f} cx={self.cx:.1f} cy={self.cy:.1f} '
            f'({self._cam_w}x{self._cam_h}) | raw fx={self._K_raw[0, 0]:.1f}')

    def _build_caminfo(self):
        K = self._K
        msg = CameraInfo()
        msg.width = self._cam_w
        msg.height = self._cam_h
        msg.k = [float(x) for x in K.flatten()]
        # Undistorted on the host: R is identity, P is K, no distortion left.
        msg.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        msg.p = [float(K[0, 0]), 0., float(K[0, 2]), 0.,
                 0., float(K[1, 1]), float(K[1, 2]), 0.,
                 0., 0., 1., 0.]
        msg.d = [0., 0., 0., 0., 0.]
        msg.distortion_model = 'plumb_bob'
        self._caminfo_msg = msg

    def _run_device(self):
        self._pipe.start(self._cfg)
        n, t_acc = 0, 0.0
        try:
            while self._running and rclpy.ok():
                fs = self._pipe.wait_for_frames(100)
                if fs is None:
                    continue
                df, irf = fs.get_depth_frame(), fs.get_ir_frame()
                if df is None or irf is None:
                    continue
                t0 = time.perf_counter()

                for f in self._filters:
                    out = f.process(df)
                    df = out.as_depth_frame() if out is not None else df

                stamp = self._frame_stamp(df)
                h, w = self._cam_h, self._cam_w
                depth = np.frombuffer(df.get_data(), np.uint16, count=h * w).reshape(h, w)
                scale = df.get_depth_scale()          # mm per unit, 1.0 on the Bolt
                if scale != 1.0:
                    depth = (depth * scale).astype(np.uint16)
                ir = np.frombuffer(irf.get_data(), np.uint16, count=h * w).reshape(h, w)

                depth = cv2.remap(depth, self._map1, self._map2, cv2.INTER_NEAREST)
                ir = cv2.remap(ir, self._map1, self._map2, cv2.INTER_LINEAR)
                depth = self._drop_flying_pixels(depth)
                grey = (np.minimum(ir, self.ir_max) * (255.0 / self.ir_max)).astype(np.uint8)

                tracked, _ = self.tracker.process(grey)
                features_3d = self._lift_features(tracked, depth)
                dense_pts = self._lift_dense(depth)

                raw_depth = depth if self.publish_raw_depth else None
                rect_frame = grey if self.publish_raw_image else None

                # Raw 2D tracks (u, v, id), pre-crop.
                tracks_2d = None
                if self._record_tracks_2d:
                    tracks_2d = np.empty((len(tracked), 3), dtype=np.float64)
                    for i, (fid, uv) in enumerate(tracked.items()):
                        tracks_2d[i] = (uv[0], uv[1], fid)

                t_acc += time.perf_counter() - t0
                n += 1
                if self.stats_every and n % self.stats_every == 0:
                    self.get_logger().info(
                        f'host processing {1000 * t_acc / self.stats_every:.1f} ms/frame | '
                        f'{len(tracked)} tracks, {len(features_3d)} lifted, '
                        f'{dense_pts.shape[0]} dense pts')
                    t_acc = 0.0

                try:
                    self._fq.put_nowait(
                        (features_3d, dense_pts, rect_frame, raw_depth,
                         tracks_2d, stamp))
                except queue.Full:
                    pass
        finally:
            self._pipe.stop()

    def _frame_stamp(self, frame) -> float:
        """Header stamp in seconds (see module docstring, Stamps)."""
        if self.stamp_source == 'device':
            return frame.get_timestamp_us() * 1e-6
        us = frame.get_global_timestamp_us() if self._use_global_ts else 0
        if us <= 0:
            us = frame.get_system_timestamp_us()
        return us * 1e-6

    def _drop_flying_pixels(self, depth: np.ndarray) -> np.ndarray:
        """Zero pixels whose 4-neighbour depth jump exceeds edge_rel * z."""
        if self.edge_rel <= 0.0:
            return depth
        z = depth.astype(np.int32)
        jump = np.zeros_like(z)
        dv = np.abs(z[1:, :] - z[:-1, :])
        du = np.abs(z[:, 1:] - z[:, :-1])
        np.maximum(jump[1:, :], dv, out=jump[1:, :])
        np.maximum(jump[:-1, :], dv, out=jump[:-1, :])
        np.maximum(jump[:, 1:], du, out=jump[:, 1:])
        np.maximum(jump[:, :-1], du, out=jump[:, :-1])
        out = depth.copy()
        out[jump > self.edge_rel * z] = 0
        return out

    def _lift_features(self, tracked: Dict[int, np.ndarray],
                       depth_frame) -> Dict[int, np.ndarray]:
        """Back-project tracked 2D features to 3D (optical frame), median depth patch."""
        out: Dict[int, np.ndarray] = {}
        r = self.depth_patch_r
        hgt, wid = depth_frame.shape

        for fid, uv in tracked.items():
            u, v = int(uv[0]), int(uv[1])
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
            out[fid] = np.array([x, y, z], dtype=np.float64)

        return out

    def _lift_dense(self, depth_frame) -> np.ndarray:
        """Back-project the decimated depth image to 3D (optical frame)."""
        z = depth_frame[self._grid_v, self._grid_u].astype(np.float64) * 1e-3
        mask = (z > self.dense_min_depth) & (z < self.dense_max_depth)
        if not np.any(mask):
            return np.empty((0, 3), dtype=np.float64)

        u = self._grid_u[mask]
        v = self._grid_v[mask]
        z = z[mask]
        x = (u - self.cx) * z / self.fx
        y = (v - self.cy) * z / self.fy
        return np.column_stack((x, y, z))

    # ──────────────────────────────────────────────────────────
    # ROS side (as camera_oak)
    # ──────────────────────────────────────────────────────────

    def _drain_queue(self):
        try:
            features_3d, dense_pts, rect_frame, raw_depth, tracks_2d, stamp = \
                self._fq.get_nowait()
        except queue.Empty:
            return
        self._publish(features_3d, dense_pts, rect_frame, raw_depth,
                      tracks_2d, stamp)

    def _publish(self, features_3d, dense_pts, rect_frame, raw_depth,
                 tracks_2d, stamp):
        header = self._make_header(stamp, self.camera_optical_frame_id)

        # CameraInfo is latched; re-publish each tick as well.
        self._caminfo_msg.header = header
        self.pub_caminfo.publish(self._caminfo_msg)

        self._publish_features(features_3d, header)
        self._publish_dense(dense_pts, header)

        if self.pub_image is not None and rect_frame is not None:
            self._publish_image(rect_frame, header)
        if self.pub_depth is not None and raw_depth is not None:
            self._publish_depth(raw_depth, header)
        if self.pub_tracks_2d is not None and tracks_2d is not None:
            self._publish_tracks_2d(tracks_2d, header)

    def _publish_features(self, features_3d: Dict[int, np.ndarray],
                          header: Header):
        """Crop to the bbox (optical frame) and publish xyz + id."""
        ids: List[int] = []
        pts: List[np.ndarray] = []
        for fid, p in features_3d.items():
            if np.all(p >= self.min_bound) and np.all(p <= self.max_bound):
                ids.append(int(fid))
                pts.append(p)

        if not pts:
            self.pub_feature.publish(
                self._make_feature_cloud(
                    header, np.empty((0, 3), dtype=np.float32),
                    np.empty((0,), dtype=np.uint32)))
            return

        pts_H = np.asarray(pts).astype(np.float32)
        ids_arr = np.asarray(ids, dtype=np.uint32)
        self.pub_feature.publish(
            self._make_feature_cloud(header, pts_H, ids_arr))

    def _make_feature_cloud(self, header: Header, pts: np.ndarray,
                            ids_arr: np.ndarray) -> PointCloud2:
        """Pack xyz (float32) + id (uint32) into one PointCloud2 buffer."""
        n = pts.shape[0]
        cloud = np.zeros(n, dtype=[
            ('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('id', '<u4')])
        if n:
            cloud['x'] = pts[:, 0]
            cloud['y'] = pts[:, 1]
            cloud['z'] = pts[:, 2]
            cloud['id'] = ids_arr

        msg = PointCloud2()
        msg.header = header
        msg.height = 1
        msg.width = n
        msg.fields = _FEATURE_FIELDS
        msg.is_bigendian = False
        msg.point_step = _FEATURE_POINT_STEP
        msg.row_step = _FEATURE_POINT_STEP * n
        msg.data = cloud.tobytes()
        msg.is_dense = True
        return msg

    def _publish_tracks_2d(self, tracks_2d: np.ndarray, header: Header):
        """Pack raw 2D tracks (u, v float32 + id uint32), no crop."""
        n = tracks_2d.shape[0]
        cloud = np.zeros(n, dtype=[('u', '<f4'), ('v', '<f4'), ('id', '<u4')])
        if n:
            cloud['u'] = tracks_2d[:, 0]
            cloud['v'] = tracks_2d[:, 1]
            cloud['id'] = tracks_2d[:, 2].astype(np.uint32)

        msg = PointCloud2()
        msg.header = header
        msg.height = 1
        msg.width = n
        msg.fields = _TRACK2D_FIELDS
        msg.is_bigendian = False
        msg.point_step = _TRACK2D_POINT_STEP
        msg.row_step = _TRACK2D_POINT_STEP * n
        msg.data = cloud.tobytes()
        msg.is_dense = True
        self.pub_tracks_2d.publish(msg)

    def _publish_dense(self, dense_pts: np.ndarray, header: Header):
        """Crop, voxelise, outlier-filter and publish the dense cloud (optical frame)."""
        if dense_pts.shape[0] == 0:
            self.pub_dense.publish(
                pc2.create_cloud_xyz32(header, np.empty((0, 3))))
            return

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(dense_pts)

        pcd = pcd.crop(self.bbox)
        if self.VOXEL_SIZE > 0.0:
            pcd = pcd.voxel_down_sample(self.VOXEL_SIZE)
        if self.en_outlier and len(pcd.points) > self.out_nb:
            pcd, _ = pcd.remove_statistical_outlier(
                nb_neighbors=self.out_nb, std_ratio=self.out_std)

        self.pub_dense.publish(
            pc2.create_cloud_xyz32(header, np.asarray(pcd.points)))

    def _publish_image(self, frame: np.ndarray, header: Header):
        msg = Image()
        msg.header = header
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = 'mono8'
        msg.is_bigendian = 0
        msg.step = msg.width
        msg.data = np.ascontiguousarray(frame).tobytes()
        self.pub_image.publish(msg)

    def _publish_depth(self, depth_frame: np.ndarray, header: Header):
        msg = Image()
        msg.header = header
        msg.height, msg.width = depth_frame.shape[:2]
        msg.encoding = '16UC1'          # millimetres
        msg.is_bigendian = 0
        msg.step = msg.width * 2
        msg.data = np.ascontiguousarray(
            depth_frame.astype(np.uint16)).tobytes()
        self.pub_depth.publish(msg)

    def _make_header(self, stamp_secs: float, frame_id: str) -> Header:
        h = Header()
        h.stamp.sec = int(stamp_secs)
        h.stamp.nanosec = int((stamp_secs - int(stamp_secs)) * 1e9)
        h.frame_id = frame_id
        return h

    def destroy_node(self):
        # Stop the device thread first (it stops the pipeline on exit).
        self._running = False
        if getattr(self, '_dev_thread', None) is not None:
            self._dev_thread.join(timeout=1.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraFemtoBolt()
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
