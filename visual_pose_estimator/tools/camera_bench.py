#!/usr/bin/env python3
"""
camera_bench.py
---------------
Compares camera_oak settings on a STATIC scene: a wall, with the target (or a
textured box) standing in front of it. For each setting it starts camera_oak
(same pipeline as tracking), records the clouds, scores them and writes one CSV
row. Nothing moves, so every frame-to-frame change is sensor noise.

Scene: camera fixed, facing the wall roughly straight on at the working
distance; object 0.3-0.5 m in front of the wall; lighting unchanged.

Metrics (camera optical frame: x right, y down, z forward)
  wall_rms_mm       spread of wall points around the fitted plane (spatial noise)
  wall_temporal_mm  frame-to-frame depth jitter of the wall, 2 cm grid cells (median)
  wall_dist_err_mm  fitted wall distance - wall_distance (tape), if given
  fill_ratio        valid points / pixels the cloud could hold (after stride + crop)
  obj_points        points in front of the wall (the object)
  obj_centroid_mm   jitter (std, 3D) of the object centroid = what range_bearing tracks
  feat_count        features per frame (sparse front end input)
  feat_life         mean track length in frames (longer = more stable IDs)
  feat_jitter_mm    median 3D motion of a feature between frames (should be 0)
  cloud_hz, feat_hz publish rates
Lower is better for *_mm; higher for fill_ratio, feat_count, feat_life.

Settings: a list in config/camera_bench.yaml (name + camera_oak overrides);
every run starts from the camera_oak section of params_file.

Sample usage
    ros2 run visual_pose_estimator camera_bench --wall-distance 1.50
    ros2 run visual_pose_estimator camera_bench --only baseline,preset_high_detail --repeat 3
    ros2 run visual_pose_estimator camera_bench --list
Results: ~/camera_bench/<date_time>/results.csv (+ one .ply cloud per setting).
"""

import argparse
import csv
import os
import signal
import subprocess
import time
from datetime import datetime

import numpy as np
import open3d as o3d
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

from visual_pose_estimator.utils.launch_utils import default_params_file, node_params, share_path

WALL_GRID_M = 0.02          # cell size for the temporal wall jitter
WALL_INLIER_M = 0.03        # plane inlier band for the wall fit
OBJ_MIN_GAP_M = 0.05        # object = points at least this far in front of the wall
CELL_PRESENCE = 0.8         # a cell counts if valid in >= 80 % of the frames


class Recorder(Node):
    def __init__(self):
        super().__init__('camera_bench')
        self.clouds, self.feats, self.cloud_t, self.feat_t = [], [], [], []
        self.width = self.height = None
        self.recording = False
        self.create_subscription(PointCloud2, '/camera/filtered_points', self._on_cloud, 10)
        self.create_subscription(PointCloud2, '/features', self._on_feat, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self._on_info,
                                 rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL))
        self.first_cloud = None

    def reset(self):
        self.clouds, self.feats, self.cloud_t, self.feat_t = [], [], [], []
        self.width = self.height = None
        self.recording = False
        self.first_cloud = None

    def _on_info(self, msg):
        self.width, self.height = msg.width, msg.height

    def _on_cloud(self, msg):
        if self.first_cloud is None:
            self.first_cloud = time.monotonic()
        if self.recording:
            pts = pc2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
            self.clouds.append(np.asarray(pts, dtype=np.float64).reshape(-1, 3))
            self.cloud_t.append(time.monotonic())

    def _on_feat(self, msg):
        if self.recording:
            arr = pc2.read_points(msg, field_names=('x', 'y', 'z', 'id'), skip_nans=True)
            self.feats.append({int(r['id']): np.array([r['x'], r['y'], r['z']], dtype=float) for r in arr})
            self.feat_t.append(time.monotonic())


# ── Metrics ─────────────────────────────────────────────────────────────────
def fit_wall(points):
    """Largest plane facing the camera (normal close to optical z). Returns (n, d), n.p + d = 0, d < 0."""
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    for _ in range(4):
        if len(pcd.points) < 500:
            return None
        (a, b, c, d), inl = pcd.segment_plane(WALL_INLIER_M, 3, 500)
        n = np.array([a, b, c])
        if abs(n[2]) > 0.8:                       # faces the camera -> wall
            if d > 0:
                n, d = -n, -d
            return n, d
        pcd = pcd.select_by_index(inl, invert=True)   # floor / table: drop, try again
    return None


def score(rec: Recorder, wall_distance, stride):
    out = {'frames': len(rec.clouds), 'feat_frames': len(rec.feats)}
    if len(rec.clouds) < 5:
        return out
    dur = rec.cloud_t[-1] - rec.cloud_t[0]
    out['cloud_hz'] = (len(rec.cloud_t) - 1) / dur if dur > 0 else np.nan
    if len(rec.feat_t) > 1:
        fdur = rec.feat_t[-1] - rec.feat_t[0]
        out['feat_hz'] = (len(rec.feat_t) - 1) / fdur if fdur > 0 else np.nan

    plane = fit_wall(np.vstack(rec.clouds[::max(1, len(rec.clouds) // 10)]))
    if plane is None:
        out['note'] = 'no wall plane found'
        return out
    n, d = plane
    out['wall_dist_m'] = -d                                    # distance camera -> wall plane
    if wall_distance:
        out['wall_dist_err_mm'] = (-d - wall_distance) * 1000.0

    rms, cell_depths, obj_c, obj_n, n_pts = [], [], [], [], []
    for pts in rec.clouds:
        n_pts.append(len(pts))
        dist = pts @ n + d                                     # signed: < 0 in front of the wall
        wall = pts[np.abs(dist) < WALL_INLIER_M]
        if len(wall):
            rms.append(np.sqrt(np.mean((wall @ n + d) ** 2)))
            ij = np.floor(wall[:, :2] / WALL_GRID_M).astype(np.int64)
            keys = ij[:, 0] * 1_000_000 + ij[:, 1]
            uniq, inv = np.unique(keys, return_inverse=True)
            means = np.bincount(inv, weights=wall[:, 2]) / np.bincount(inv)
            cell_depths.append(dict(zip(uniq.tolist(), means.tolist())))
        obj = pts[dist < -OBJ_MIN_GAP_M]
        obj_n.append(len(obj))
        if len(obj) > 50:
            obj_c.append(obj.mean(axis=0))

    out['wall_rms_mm'] = float(np.median(rms) * 1000.0) if rms else np.nan
    all_cells = {}
    for frame in cell_depths:
        for k, z in frame.items():
            all_cells.setdefault(k, []).append(z)
    stds = [np.std(v) for v in all_cells.values() if len(v) >= CELL_PRESENCE * len(cell_depths)]
    out['wall_temporal_mm'] = float(np.median(stds) * 1000.0) if stds else np.nan
    out['wall_cells'] = len(stds)

    if rec.width and rec.height:
        cap = np.ceil(rec.width / stride) * np.ceil(rec.height / stride)
        out['fill_ratio'] = float(np.mean(n_pts) / cap)
    out['points'] = float(np.mean(n_pts))
    out['obj_points'] = float(np.mean(obj_n))
    if len(obj_c) > 5:
        out['obj_centroid_mm'] = float(np.linalg.norm(np.std(np.array(obj_c), axis=0)) * 1000.0)

    if rec.feats:
        out['feat_count'] = float(np.mean([len(f) for f in rec.feats]))
        life, jumps = {}, []
        for prev, cur in zip(rec.feats, rec.feats[1:]):
            for i, p in cur.items():
                if i in prev:
                    jumps.append(np.linalg.norm(p - prev[i]))
        for f in rec.feats:
            for i in f:
                life[i] = life.get(i, 0) + 1
        out['feat_life'] = float(np.mean(list(life.values()))) if life else np.nan
        out['feat_jitter_mm'] = float(np.median(jumps) * 1000.0) if jumps else np.nan
    return out


# ── Camera process ──────────────────────────────────────────────────────────
def wait_device_free(timeout=20.0):
    import depthai as dai
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if dai.Device.getAllAvailableDevices():
            return True
        time.sleep(0.5)
    return False


def start_camera(params_file, overrides):
    files = node_params(params_file, 'camera_oak', overrides)
    cmd = ['ros2', 'run', 'visual_pose_estimator', 'camera_oak', '--ros-args']
    for f in files:
        cmd += ['--params-file', f]
    cmd += ['--log-level', 'warn']
    return subprocess.Popen(cmd, start_new_session=True,
                            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)


def stop_camera(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()


def spin_until(rec, cond, timeout):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        rclpy.spin_once(rec, timeout_sec=0.05)
        if cond():
            return True
    return False


def run_setting(rec, params_file, name, overrides, args, out_dir, trial):
    print(f'\n== {name} (trial {trial})  {overrides or "(baseline)"}')
    if not wait_device_free():
        print('   camera not available (still held by another process?)')
        return {'note': 'device busy'}
    rec.reset()
    proc = start_camera(params_file, overrides)
    try:
        if not spin_until(rec, lambda: rec.first_cloud is not None or proc.poll() is not None, args.boot_timeout):
            return {'note': 'no cloud (timeout)'}
        if proc.poll() is not None:
            return {'note': 'camera_oak exited: ' + (proc.stderr.read() or '')[-200:].replace('\n', ' ')}
        spin_until(rec, lambda: False, args.warmup)                   # auto exposure settles
        rec.recording = True
        spin_until(rec, lambda: len(rec.clouds) >= args.frames or proc.poll() is not None,
                   args.frames * 1.0 + 10)
        rec.recording = False
        if proc.poll() is not None:
            return {'note': 'camera_oak died while recording (USB?)'}
    finally:
        stop_camera(proc)

    stride = int(overrides.get('dense_pixel_stride', args.base_stride))
    res = score(rec, args.wall_distance, stride)
    if rec.clouds:
        pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(rec.clouds[len(rec.clouds) // 2]))
        o3d.io.write_point_cloud(os.path.join(out_dir, f'{name}_t{trial}.ply'), pcd)
    keys = ('wall_rms_mm', 'wall_temporal_mm', 'fill_ratio', 'obj_centroid_mm', 'feat_count', 'feat_jitter_mm')
    print('   ' + '  '.join(f'{k}={res[k]:.3g}' for k in keys if k in res and res[k] == res[k]))
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--settings', default=share_path('config', 'camera_bench.yaml'))
    ap.add_argument('--params-file', default=default_params_file())
    ap.add_argument('--wall-distance', type=float, default=None, help='tape-measured camera -> wall [m]')
    ap.add_argument('--frames', type=int, default=60)
    ap.add_argument('--warmup', type=float, default=4.0, help='seconds after the first cloud')
    ap.add_argument('--boot-timeout', type=float, default=30.0)
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--only', default='', help='comma-separated setting names')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--out', default=os.path.expanduser('~/camera_bench'))
    args = ap.parse_args()

    with open(args.settings) as f:
        settings = yaml.safe_load(f)['settings']
    with open(args.params_file) as f:
        cam = yaml.safe_load(f).get('camera_oak', {}).get('ros__parameters', {})
    args.base_stride = cam.get('dense_pixel_stride', 2)
    if args.list:
        for s in settings:
            print(f"{s['name']:24s} {s.get('params') or '(baseline)'}")
        return
    if args.only:
        wanted = set(args.only.split(','))
        settings = [s for s in settings if s['name'] in wanted]

    out_dir = os.path.join(args.out, datetime.now().strftime('%Y%m%d_%H%M%S'))
    os.makedirs(out_dir, exist_ok=True)
    csv_path = os.path.join(out_dir, 'results.csv')
    cols = ['name', 'trial', 'params', 'wall_rms_mm', 'wall_temporal_mm', 'wall_dist_m', 'wall_dist_err_mm',
            'fill_ratio', 'points', 'obj_points', 'obj_centroid_mm', 'feat_count', 'feat_life',
            'feat_jitter_mm', 'cloud_hz', 'feat_hz', 'frames', 'wall_cells', 'note']
    print(f'{len(settings)} settings x {args.repeat} -> {csv_path}\nKeep the scene and the lights unchanged.')

    rclpy.init()
    rec = Recorder()
    try:
        with open(csv_path, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
            w.writeheader()
            for trial in range(args.repeat):
                for s in settings:
                    res = run_setting(rec, args.params_file, s['name'], s.get('params') or {}, args, out_dir, trial)
                    w.writerow({'name': s['name'], 'trial': trial, 'params': s.get('params') or {}, **res})
                    f.flush()
    except KeyboardInterrupt:
        print('\ninterrupted -- partial results kept')
    finally:
        rec.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(f'\nResults: {csv_path}')


if __name__ == '__main__':
    main()
