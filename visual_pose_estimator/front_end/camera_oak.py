#!/usr/bin/env python3
"""
camera_oak.py
-------------
OAK-D acquisition node for hardware runs (the ONLY node that opens the device).

Runs the on-device FeatureTracker + stereo depth and publishes the clouds the
front ends consume. It does not register -- pure data source, so the sparse
front end, the dense front end and range_bearing all use the same device tick.

Publishes (all in the camera optical frame {chaser_namespace}/camera_optical,
x right, y down, z forward)
  /features               PointCloud2 (x, y, z, id)  3D-lifted tracked features,
                                                     id = FeatureTracker track id
  /camera/filtered_points PointCloud2 (x, y, z)      cropped dense cloud
  /camera/camera_info     CameraInfo (latched)       intrinsics of the rectified left camera
  optional, raw (publish_raw_image / publish_raw_depth):
  /camera/image_rect      Image mono8
  /camera/depth/image_raw Image 16UC1 [mm]
  /features/tracks_2d     PointCloud2 (u, v, id)     raw 2D device tracks, so
                                                     sparse_front_end source:=bag_raw
                                                     can re-lift them offline

Not gated: publishes continuously from start-up. The front ends and
range_bearing are the ones that obey /tracking/enable.

Stamps: device timestamp (seconds since device boot), not ROS time. The
estimators only use differences between these stamps.

Sample usage
    ros2 run visual_pose_estimator camera_oak

    # raw subset for offline re-processing (~83 MB/s at 720p, use sparingly):
    ros2 run visual_pose_estimator camera_oak --ros-args \\
        -p publish_raw_image:=true -p publish_raw_depth:=true

    # lower bandwidth raw capture:
    ros2 run visual_pose_estimator camera_oak --ros-args \\
        -p publish_raw_depth:=true -p mono_resolution:=400p

    # recording, processed (cheap):
    ros2 bag record -o run_XX /features /camera/filtered_points /camera/camera_info /tf /tf_static
    # recording, raw subset (for sparse_front_end source:=bag_raw):
    ros2 bag record --compression-mode file --compression-format zstd -o run_XX_raw \\
        /features /features/tracks_2d /camera/filtered_points /camera/camera_info \\
        /camera/image_rect /camera/depth/image_raw /tf /tf_static
"""

import queue
import threading
from typing import Dict, List, Optional

import depthai as dai
import numpy as np
import open3d as o3d
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField, Image, CameraInfo
from std_msgs.msg import Header


_MONO_DIMS = {
    dai.MonoCameraProperties.SensorResolution.THE_400_P: (640, 400),
    dai.MonoCameraProperties.SensorResolution.THE_720_P: (1280, 720),
    dai.MonoCameraProperties.SensorResolution.THE_800_P: (1280, 800),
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


class CameraOak(Node):

    def __init__(self):
        super().__init__('camera_oak')

        # ── Namespaces and topics ─────────────────────────────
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
        self.declare_parameter('mono_resolution', '720p')
        self.declare_parameter('num_shaves', 2)
        self.declare_parameter('feat_num_target', 512)
        self.declare_parameter('feat_cell_grid', 4)
        self.declare_parameter('feat_threshold', 10000)
        self.declare_parameter('feat_depth_patch_radius', 2)
        # IR dot projector (OAK-D Pro), 0.0 = off .. 1.0 = full (thesis value).
        # Lower it for desk tests on USB 2: full power can brown the device out.
        self.declare_parameter('ir_dot_intensity', 1.0)
        self.ir_dot_intensity = float(self.get_parameter('ir_dot_intensity').value)
        # IR flood light (OAK-D Pro), 0.0 = off (thesis: never set, so off) .. 1.0.
        self.declare_parameter('ir_flood_intensity', 0.0)
        self.ir_flood_intensity = float(self.get_parameter('ir_flood_intensity').value)
        # Stereo depth: depthai preset, then LR check + subpixel + median on top.
        # Thesis: HIGH_ACCURACY + 7x7. Presets: DEFAULT, HIGH_ACCURACY,
        # HIGH_DENSITY, HIGH_DETAIL, ROBOTICS, FACE. Median: 7x7 | 5x5 | 3x3 | off.
        self.declare_parameter('stereo_preset', 'HIGH_ACCURACY')
        self.declare_parameter('stereo_median', '7x7')
        preset = str(self.get_parameter('stereo_preset').value).upper()
        if not hasattr(dai.node.StereoDepth.PresetMode, preset):
            raise ValueError(f"stereo_preset '{preset}' not in depthai {dai.__version__}")
        self.stereo_preset = getattr(dai.node.StereoDepth.PresetMode, preset)
        median = str(self.get_parameter('stereo_median').value).lower()
        medians = {'7x7': dai.MedianFilter.KERNEL_7x7, '5x5': dai.MedianFilter.KERNEL_5x5,
                   '3x3': dai.MedianFilter.KERNEL_3x3, 'off': dai.MedianFilter.MEDIAN_OFF}
        if median not in medians:
            raise ValueError(f"stereo_median '{median}' not one of {list(medians)}")
        self.stereo_median = medians[median]

        # ── Raw recording toggles (off: raw 720p/30fps is ~83 MB/s) ──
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

        self._read_params()

        # ── Publishers ────────────────────────────────────────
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

        # 2D tracks accompany any raw recording (what makes bag_raw a
        # faithful re-lift); cheap, a few hundred points per frame.
        self.pub_tracks_2d = None
        self._record_tracks_2d = self.publish_raw_image or self.publish_raw_depth
        if self._record_tracks_2d:
            self.pub_tracks_2d = self.create_publisher(
                PointCloud2, self.tracks_2d_topic, 5)

        # ── State ─────────────────────────────────────────────
        self.fx = self.fy = self.cx = self.cy = None
        self._cam_w = self._cam_h = None
        self._caminfo_msg: Optional[CameraInfo] = None

        # Device thread hands frames to the ROS thread through this queue.
        self._fq: "queue.Queue" = queue.Queue(maxsize=4)
        self._dai_thread = threading.Thread(target=self._run_dai, daemon=True)
        self._dai_thread.start()
        self.create_timer(0.001, self._drain_queue)

        self.get_logger().info(
            f'camera_oak started | '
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

        res_str = g('mono_resolution').value.lower()
        self.mono_res = {
            '400p': dai.MonoCameraProperties.SensorResolution.THE_400_P,
            '720p': dai.MonoCameraProperties.SensorResolution.THE_720_P,
            '800p': dai.MonoCameraProperties.SensorResolution.THE_800_P,
        }.get(res_str, dai.MonoCameraProperties.SensorResolution.THE_720_P)

        self.num_shaves = g('num_shaves').value
        self.feat_num_target = g('feat_num_target').value
        self.feat_cell_grid = g('feat_cell_grid').value
        self.feat_threshold = g('feat_threshold').value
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

    # ──────────────────────────────────────────────────────────
    # DepthAI pipeline
    # ──────────────────────────────────────────────────────────

    def _build_dai_pipeline(self) -> dai.Pipeline:
        pipeline = dai.Pipeline()

        mono_left = pipeline.create(dai.node.MonoCamera)
        mono_right = pipeline.create(dai.node.MonoCamera)
        mono_left.setBoardSocket(dai.CameraBoardSocket.CAM_B)
        mono_right.setBoardSocket(dai.CameraBoardSocket.CAM_C)
        mono_left.setResolution(self.mono_res)
        mono_right.setResolution(self.mono_res)

        stereo = pipeline.create(dai.node.StereoDepth)
        stereo.setDefaultProfilePreset(self.stereo_preset)
        stereo.setLeftRightCheck(True)
        stereo.setSubpixel(True)
        # To override auto exposure if needed:
        # mono_left.initialControl.setManualExposure(1500, 150)
        # mono_right.initialControl.setManualExposure(1500, 150)

        stereo.setDepthAlign(dai.CameraBoardSocket.CAM_B)
        stereo.initialConfig.setMedianFilter(self.stereo_median)

        feat = pipeline.create(dai.node.FeatureTracker)
        feat.setHardwareResources(self.num_shaves, self.num_shaves)
        cfg = feat.initialConfig

        motion = dai.FeatureTrackerConfig.MotionEstimator()
        motion.enable = True
        motion.type = (dai.FeatureTrackerConfig.MotionEstimator
                       .Type.LUCAS_KANADE_OPTICAL_FLOW)
        motion.OpticalFlow.epsilon = 0.1
        cfg.setMotionEstimator(motion)

        corner = dai.FeatureTrackerConfig.CornerDetector()
        corner.type = (dai.FeatureTrackerConfig.CornerDetector
                       .Type.SHI_THOMASI)
        corner.numMaxFeatures = 0
        corner.numTargetFeatures = self.feat_num_target
        corner.cellGridDimension = self.feat_cell_grid
        thr = dai.FeatureTrackerConfig.CornerDetector.Thresholds()
        thr.initialValue = self.feat_threshold
        corner.thresholds = thr
        cfg.setCornerDetector(corner)

        xout_depth = pipeline.createXLinkOut()
        xout_feat = pipeline.createXLinkOut()
        xout_depth.setStreamName('depth')
        xout_feat.setStreamName('features')

        mono_left.out.link(stereo.left)
        mono_right.out.link(stereo.right)
        stereo.rectifiedLeft.link(feat.inputImage)
        feat.outputFeatures.link(xout_feat.input)
        stereo.depth.link(xout_depth.input)

        # Rectified left image out only when recorded (saves XLink bandwidth).
        if self.publish_raw_image:
            xout_rect = pipeline.createXLinkOut()
            xout_rect.setStreamName('rect')
            stereo.rectifiedLeft.link(xout_rect.input)

        return pipeline

    def _run_dai(self):
        pipeline = self._build_dai_pipeline()

        with dai.Device(pipeline) as device:
            device.setIrLaserDotProjectorIntensity(self.ir_dot_intensity)
            device.setIrFloodLightIntensity(self.ir_flood_intensity)
            self.get_logger().info(f'USB speed: {device.getUsbSpeed()} | '
                                   f'IR dot {self.ir_dot_intensity}, flood {self.ir_flood_intensity} | '
                                   f'stereo {self.stereo_preset.name}, median {self.stereo_median.name}')
            calib = device.readCalibration()
            w, h = _MONO_DIMS.get(self.mono_res, (1280, 720))
            K = np.array(calib.getCameraIntrinsics(
                dai.CameraBoardSocket.CAM_B, w, h))
            self.fx, self.fy = float(K[0, 0]), float(K[1, 1])
            self.cx, self.cy = float(K[0, 2]), float(K[1, 2])
            self._cam_w, self._cam_h = w, h
            self._build_caminfo(K, calib, w, h)
            self.get_logger().info(
                f'Intrinsics: fx={self.fx:.1f} fy={self.fy:.1f} '
                f'cx={self.cx:.1f} cy={self.cy:.1f} ({w}x{h})')

            # Decimated pixel grid for the dense cloud.
            us = np.arange(0, w, self.dense_stride)
            vs = np.arange(0, h, self.dense_stride)
            self._grid_u, self._grid_v = np.meshgrid(us, vs)

            q_feat = device.getOutputQueue(
                'features', maxSize=4, blocking=True)
            q_depth = device.getOutputQueue(
                'depth', maxSize=4, blocking=True)
            q_rect = None
            if self.publish_raw_image:
                q_rect = device.getOutputQueue(
                    'rect', maxSize=4, blocking=True)

            while rclpy.ok():
                feat_msg = q_feat.get()
                depth_msg = q_depth.get()
                depth_frame = depth_msg.getFrame()
                stamp = feat_msg.getTimestampDevice().total_seconds()

                rect_frame = None
                if q_rect is not None:
                    rect_frame = q_rect.get().getCvFrame()

                features_3d = self._lift_features(
                    feat_msg.trackedFeatures, depth_frame)
                dense_pts = self._lift_dense(depth_frame)

                raw_depth = depth_frame if self.publish_raw_depth else None

                # Raw 2D tracks (u, v, id), pre-crop, copied out of the dai message.
                tracks_2d = None
                if self._record_tracks_2d:
                    tf = feat_msg.trackedFeatures
                    tracks_2d = np.empty((len(tf), 3), dtype=np.float64)
                    for i, f in enumerate(tf):
                        tracks_2d[i] = (f.position.x, f.position.y, f.id)

                try:
                    self._fq.put_nowait(
                        (features_3d, dense_pts, rect_frame, raw_depth,
                         tracks_2d, stamp))
                except queue.Full:
                    pass

    def _build_caminfo(self, K, calib, w, h):
        msg = CameraInfo()
        msg.width = int(w)
        msg.height = int(h)
        msg.k = [float(x) for x in K.flatten()]
        # Rectified left: R is identity, P is K with a zero fourth column.
        msg.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        msg.p = [float(K[0, 0]), 0., float(K[0, 2]), 0.,
                 0., float(K[1, 1]), float(K[1, 2]), 0.,
                 0., 0., 1., 0.]
        try:
            dist = calib.getDistortionCoefficients(
                dai.CameraBoardSocket.CAM_B)
            msg.d = [float(x) for x in dist]
            msg.distortion_model = 'rational_polynomial'
        except Exception:
            msg.d = []
            msg.distortion_model = 'plumb_bob'
        self._caminfo_msg = msg

    def _lift_features(self, features, depth_frame) -> Dict[int, np.ndarray]:
        """Back-project tracked 2D features to 3D (optical frame), median depth patch."""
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
    # ROS side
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
        if self._caminfo_msg is not None:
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
        """Pack raw 2D tracks (u, v float32 + id uint32), no crop, no rotation."""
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
        msg.encoding = '16UC1'          # millimetres, DepthAI output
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


def main(args=None):
    rclpy.init(args=args)
    node = CameraOak()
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
