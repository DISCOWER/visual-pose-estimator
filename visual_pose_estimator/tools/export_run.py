#!/usr/bin/env python3
"""
export_run.py
-------------
Exports one omega_sweep recording (<run>/bag) to plain CSVs next to it, so the
analysis (analysis/camera_compare.ipynb, Colab) needs no ROS.

Writes into <run>/
  pop_odom.csv     t, x, y, z (NED), vx, vy, vz (NED), qw, qx, qy, qz, wx, wy, wz (body FRD)
  chaser_odom.csv  same columns, chaser
  setpoint.csv     t, wz_cmd   (commanded spin rate, ENU world z, + = counter-clockwise from above)
  events.csv       t, signal, value   (phase = /pcd_regis_states, sub_phase = target sub-phase changes)
  camera.csv       t, n_features, n_dense  (points per frame, both clouds)

t = receive time [s] in the bag, the same time base as the replay CSVs.

Sample usage
    ros2 run visual_pose_estimator export_run ~/camera_compare/20261020/bolt_w0.3_t1_101500
"""

import argparse
import csv
import os
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

_ODOM_COLS = ['t', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'qw', 'qx', 'qy', 'qz', 'wx', 'wy', 'wz']


def export_run(run_dir: str) -> dict:
    bag = os.path.join(run_dir, 'bag')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = {'/pop/fmu/out/vehicle_odometry', '/crackle/fmu/out/vehicle_odometry',
              '/pop/px4_mpc/setpoint_pose', '/pcd_regis_states', '/estimation/target_sub_phase',
              '/features', '/camera/filtered_points'}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in wanted if t in types]))
    msg_cls = {t: get_message(types[t]) for t in wanted if t in types}

    files, writers = {}, {}

    def writer(name, header):
        if name not in writers:
            files[name] = open(os.path.join(run_dir, name), 'w', newline='')
            writers[name] = csv.writer(files[name])
            writers[name].writerow(header)
        return writers[name]

    counts = {}
    frames = {}                     # camera frame stats keyed by receive time
    last_sub_phase = None
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns * 1e-9
        counts[topic] = counts.get(topic, 0) + 1
        msg = deserialize_message(data, msg_cls[topic])
        if topic.endswith('vehicle_odometry'):
            name = 'pop_odom.csv' if topic.startswith('/pop') else 'chaser_odom.csv'
            writer(name, _ODOM_COLS).writerow(
                [f'{t:.6f}', *msg.position, *msg.velocity, *msg.q, *msg.angular_velocity])
        elif topic == '/pop/px4_mpc/setpoint_pose':
            writer('setpoint.csv', ['t', 'wz_cmd']).writerow(
                [f'{t:.6f}', msg.twist.twist.angular.z])
        elif topic == '/pcd_regis_states':
            writer('events.csv', ['t', 'signal', 'value']).writerow([f'{t:.6f}', 'phase', msg.data])
        elif topic == '/estimation/target_sub_phase':
            if msg.data != last_sub_phase:
                writer('events.csv', ['t', 'signal', 'value']).writerow(
                    [f'{t:.6f}', 'sub_phase', msg.data])
                last_sub_phase = msg.data
        elif topic == '/features':
            frames.setdefault('features', []).append((t, msg.width * msg.height))
        elif topic == '/camera/filtered_points':
            frames.setdefault('dense', []).append((t, msg.width * msg.height))

    # Camera stats: one row per /features frame, dense count of the nearest dense frame.
    w = writer('camera.csv', ['t', 'n_features', 'n_dense'])
    dense = frames.get('dense', [])
    j = 0
    for t, n in frames.get('features', []):
        while j + 1 < len(dense) and abs(dense[j + 1][0] - t) <= abs(dense[j][0] - t):
            j += 1
        w.writerow([f'{t:.6f}', n, dense[j][1] if dense else ''])

    for f in files.values():
        f.close()
    return counts


def main():
    ap = argparse.ArgumentParser(description='Export an omega_sweep recording to CSV.')
    ap.add_argument('run_dirs', nargs='+')
    a = ap.parse_args()
    for run in a.run_dirs:
        if not os.path.isdir(os.path.join(run, 'bag')):
            print(f'skip {run}: no bag/')
            continue
        counts = export_run(run)
        print(f'{run}: ' + ', '.join(f'{k.split("/")[-1]}={v}' for k, v in sorted(counts.items())))
    return 0


if __name__ == '__main__':
    sys.exit(main())
