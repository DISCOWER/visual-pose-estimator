#!/usr/bin/env python3
"""
omega_sweep.py
--------------
Records an omega sweep on hardware for the camera comparison (OAK-D vs Femto
Bolt): for every commanded spin rate and trial, the target moves to its start
pose, the recording starts once it holds still, the target spins, and the recording stops
after `--steady` seconds at the commanded rate. Sparse and dense are computed
offline from the same recordings (scripts/replay_all.sh), see docs/EXPERIMENTS.md
"Camera comparison".

Must already run
  - the camera: camera_oak or camera_femto_bolt (publishes /features and
    /camera/filtered_points)
  - the target's MPC: mpc_spacecraft in the target namespace (nothing else may
    publish /pcd_regis_states or the target's setpoints)
Robot names: chaser_namespace / target_namespace from the `/**` section of
--params-file (crackle / pop by default), the same file the started
trajectory_publisher_target reads, so both always command the same robot.
This script starts trajectory_publisher_target itself, once per omega, with
target_omega_set = omega (the trials of one omega reuse it).

Per run it writes <out>/<date>/<camera>_w<omega>_t<trial>_<time>/
  bag/            ros2 bag (camera outputs, both odometries, setpoint, phases)
  run_info.yaml   camera, omega, trial, robot names, measured distance, phase times,
                  measured spin rate, git commit
  params.yaml     copy of the parameter file used

Stopping: after each run (and on Ctrl+C or any error) the script sets phase 4
(detumble: trajectory_publisher_target brakes to target_omega_phase4 = 0.0 with
a fresh reference), waits until the target stands still, then sets phase 0. Phase 0
alone is not a stop: the MPC keeps propagating the last setpoint, spin rate
included. A second Ctrl+C skips the wait and sets phase 0 at once. The
trajectory publisher and the recorder run in their own process group, so a
terminal Ctrl+C reaches only this script. Keep the kill switch at hand.

Sample usage
    ros2 run visual_pose_estimator omega_sweep --camera bolt
    ros2 run visual_pose_estimator omega_sweep --camera oak --omegas 0.1 0.3 0.5 --trials 3
    ros2 run visual_pose_estimator omega_sweep --camera bolt --omegas 0.3 --trials 1 --raw   # test / tuning run
"""

import argparse
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime

import rclpy
import yaml
from px4_msgs.msg import VehicleOdometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Int32, String

from visual_pose_estimator.utils.launch_utils import (
    default_params_file, load_shared_params, share_path)

def bag_topics(chaser_ns, target_ns):
    """Recorded in every run: everything the offline replay and the analysis need."""
    return [
        '/features', '/features/tracks_2d', '/camera/filtered_points', '/camera/camera_info',
        f'/{chaser_ns}/fmu/out/vehicle_odometry', f'/{target_ns}/fmu/out/vehicle_odometry',
        f'/{target_ns}/px4_mpc/setpoint_pose', '/pcd_regis_states', '/estimation/target_sub_phase',
        '/tf_static',
    ]

RAW_TOPICS = ['/camera/image_rect', '/camera/depth/image_raw']   # --raw (tracker tuning)

REACHED_TOL = 0.10       # measured rate within 10 % of the command ...
REACHED_HOLD_S = 3.0     # ... for this long = spun up
REST_RATE = 0.03         # rad/s, the target counts as stopped below this


class SweepMonitor(Node):
    """Shared state from the topics; the sweep logic runs in the main thread."""

    def __init__(self, chaser_ns, target_ns):
        super().__init__('omega_sweep')
        self.chaser_ns, self.target_ns = chaser_ns, target_ns
        self.lock = threading.Lock()
        self.sub_phase = None
        self.target = None         # (t, NED position, FRD body rate z)
        self.chaser = None
        self.last_seen = {}        # topic -> wall time of last message

        self.pub_phase = self.create_publisher(Int32, '/pcd_regis_states', 10)
        self.create_subscription(String, '/estimation/target_sub_phase', self._on_sub_phase, 10)
        self.create_subscription(VehicleOdometry, f'/{target_ns}/fmu/out/vehicle_odometry',
                                 self._on_target, qos_profile_sensor_data)
        self.create_subscription(VehicleOdometry, f'/{chaser_ns}/fmu/out/vehicle_odometry',
                                 self._on_chaser, qos_profile_sensor_data)
        for topic in ('/features', '/camera/filtered_points'):
            self.create_subscription(PointCloud2, topic,
                                     lambda _m, t=topic: self._seen(t), 10)

    def _seen(self, topic):
        with self.lock:
            self.last_seen[topic] = time.time()

    def _on_sub_phase(self, msg):
        with self.lock:
            self.sub_phase = msg.data
        self._seen('/estimation/target_sub_phase')

    def _on_target(self, msg):
        with self.lock:
            self.target = (time.time(), list(msg.position), float(msg.angular_velocity[2]))
        self._seen('target')

    def _on_chaser(self, msg):
        with self.lock:
            self.chaser = (time.time(), list(msg.position))
        self._seen('chaser')

    # -- helpers for the main thread ------------------------------------------
    def fresh(self, key, max_age=1.0):
        with self.lock:
            return time.time() - self.last_seen.get(key, 0.0) < max_age

    def get(self, name):
        with self.lock:
            return getattr(self, name)

    def set_phase(self, phase):
        # Wait until trajectory_publisher_target has matched, else the first messages are lost.
        t0 = time.time()
        while self.pub_phase.get_subscription_count() == 0 and time.time() - t0 < 3.0:
            time.sleep(0.05)
        for _ in range(3):
            self.pub_phase.publish(Int32(data=int(phase)))
            time.sleep(0.05)

    def distance(self):
        """Horizontal chaser-target distance [m] from the odometry, or nan."""
        target, chaser = self.get('target'), self.get('chaser')
        if target is None or chaser is None:
            return float('nan')
        return math.hypot(target[1][0] - chaser[1][0], target[1][1] - chaser[1][1])


def wait_for(cond, timeout, what, poll=0.1):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return True
        time.sleep(poll)
    print(f'  !! timeout ({timeout:.0f} s) waiting for {what}')
    return False


def repo_dir():
    """Source checkout of this package (<ws>/src/visual_pose_estimator), for the git commit."""
    ws = os.path.abspath(os.path.join(share_path(), '..', '..', '..', '..'))
    src = os.path.join(ws, 'src', 'visual_pose_estimator')
    return src if os.path.isdir(src) else os.path.dirname(os.path.abspath(__file__))


def git_commit(path):
    try:
        return subprocess.check_output(['git', '-C', path, 'rev-parse', '--short', 'HEAD'],
                                       text=True, stderr=subprocess.DEVNULL).strip() + (
            '-dirty' if subprocess.call(['git', '-C', path, 'diff', '--quiet'],
                                        stderr=subprocess.DEVNULL) else '')
    except Exception:
        return 'unknown'


def stop_process(proc, timeout=10.0):
    """SIGINT the whole process group (started with start_new_session): `ros2 run`
    is only a wrapper, its node child would survive a signal to the wrapper alone."""
    if proc is None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout)
    except ProcessLookupError:
        return
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


def start_target_publisher(params_file, omega, log_path):
    cmd = ['ros2', 'run', 'visual_pose_estimator', 'trajectory_publisher_target',
           '--ros-args', '--params-file', params_file,
           '-p', f'trajectory_publisher_target:target_omega_set:={omega}',
           '-p', 'trajectory_publisher_target:target_omega_phase4:=0.0']   # phase 4 = brake
    # Own session: a terminal Ctrl+C must not kill it before the target is braked.
    return subprocess.Popen(cmd, stdout=open(log_path, 'w'), stderr=subprocess.STDOUT,
                            start_new_session=True)


def stop_target(mon, timeout=30.0):
    """Phase 4 (brake to 0 rad/s), wait until the target stands still, then phase 0."""
    try:
        mon.set_phase(4)
        print(f'  -> phase 4: braking {mon.target_ns} ...')
        still = [None]

        def stopped():
            target = mon.get('target')
            if target is None or abs(target[2]) >= REST_RATE:
                still[0] = None
            elif still[0] is None:
                still[0] = time.time()
            return still[0] is not None and time.time() - still[0] >= 2.0

        wait_for(stopped, timeout, f'{mon.target_ns} to stop')
    except KeyboardInterrupt:
        print('  !! second Ctrl+C: phase 0 without waiting')
    finally:
        mon.set_phase(0)


def run_trial(mon, args, omega, trial, session_dir):
    stamp = datetime.now().strftime('%H%M%S')
    run_dir = os.path.join(session_dir, f'{args.camera}_w{omega:.1f}_t{trial}_{stamp}')
    os.makedirs(run_dir)
    info = {'camera': args.camera, 'omega_cmd': omega, 'trial': trial,
            'chaser': mon.chaser_ns, 'target': mon.target_ns,
            'steady_s': args.steady, 'raw': args.raw, 'status': 'started',
            'git_commit': git_commit(repo_dir()),
            'params_file': args.params_file}
    shutil.copy(args.params_file, os.path.join(run_dir, 'params.yaml'))
    rec = None

    def write_info():
        with open(os.path.join(run_dir, 'run_info.yaml'), 'w') as f:
            yaml.safe_dump(info, f, sort_keys=False)

    try:
        print(f'  -> phase 1: {mon.target_ns} moves to its start pose')
        mon.set_phase(0)
        time.sleep(0.5)
        mon.set_phase(1)
        if not wait_for(lambda: mon.get('sub_phase') == 'HOLD_STATIONARY', args.move_timeout,
                        f'{mon.target_ns} to settle at the start pose'):
            info['status'] = 'start_pose_timeout'
            return info

        topics = bag_topics(mon.chaser_ns, mon.target_ns) + (RAW_TOPICS if args.raw else [])
        rec = subprocess.Popen(['ros2', 'bag', 'record', '-o', os.path.join(run_dir, 'bag')] + topics,
                               stdout=open(os.path.join(run_dir, 'record.log'), 'w'),
                               stderr=subprocess.STDOUT, start_new_session=True)
        info['t_record_start'] = time.time()
        info['distance_m'] = round(mon.distance(), 3)
        print(f'  -> recording (distance {info["distance_m"]} m), waiting for the spin')

        if not wait_for(lambda: mon.get('sub_phase') == 'ROTATING', 30.0, 'the spin to start'):
            info['status'] = 'no_rotation'
            return info
        info['t_rotation_start'] = time.time()

        # Spun up: measured |rate| within REACHED_TOL of the command for REACHED_HOLD_S.
        since = [None]

        def reached():
            target = mon.get('target')
            ok = target is not None and abs(abs(target[2]) - omega) <= REACHED_TOL * omega
            if not ok:
                since[0] = None
            elif since[0] is None:
                since[0] = time.time()
            return since[0] is not None and time.time() - since[0] >= REACHED_HOLD_S

        info['reached'] = wait_for(reached, args.spinup_timeout,
                                   f'{mon.target_ns} to reach {omega} rad/s')
        info['t_steady_start'] = time.time()
        print(f'  -> {"steady" if info["reached"] else "NOT at the commanded rate"}, '
              f'recording {args.steady:.0f} s more')

        rates, t_end = [], time.time() + args.steady
        while time.time() < t_end:
            target = mon.get('target')
            if target is not None:
                rates.append(target[2])
            time.sleep(0.1)
        info['t_steady_end'] = time.time()
        info['measured_rate_frd_z_mean'] = round(sum(rates) / len(rates), 4) if rates else None
        info['status'] = 'ok' if info['reached'] else 'rate_not_reached'
        return info
    except KeyboardInterrupt:
        info['status'] = 'interrupted'
        raise
    finally:
        stop_process(rec)
        write_info()
        print(f'  -> recording stopped ({info["status"]}), {run_dir}')
        stop_target(mon)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--camera', required=True, choices=['oak', 'bolt'])
    ap.add_argument('--omegas', type=float, nargs='+', default=[0.1, 0.3, 0.5])
    ap.add_argument('--trials', type=int, default=3)
    ap.add_argument('--steady', type=float, default=60.0, help='s recorded at the commanded rate')
    ap.add_argument('--spinup-timeout', type=float, default=60.0)
    ap.add_argument('--move-timeout', type=float, default=120.0)
    ap.add_argument('--out', default='~/camera_compare')
    ap.add_argument('--params-file', default=default_params_file())
    ap.add_argument('--raw', action='store_true', help='also record IR + depth images (tuning)')
    ap.add_argument('--no-prompt', action='store_true', help='do not wait for Enter between runs')
    args = ap.parse_args()
    args.params_file = os.path.abspath(os.path.expanduser(args.params_file))
    session_dir = os.path.join(os.path.expanduser(args.out), datetime.now().strftime('%Y%m%d'))
    os.makedirs(session_dir, exist_ok=True)

    shared = load_shared_params(args.params_file)
    chaser_ns = shared.get('chaser_namespace', 'crackle')
    target_ns = shared.get('target_namespace', 'pop')

    # No rclpy SIGINT handler: Ctrl+C must reach the finally blocks with a live
    # context, so phase 0 still gets published.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    mon = SweepMonitor(chaser_ns, target_ns)
    ex = MultiThreadedExecutor()
    ex.add_node(mon)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()

    tpub = None
    try:
        print(f'Checking inputs ... (chaser {chaser_ns}, target {target_ns}, from {args.params_file})')
        time.sleep(2.0)
        missing = [k for k in ('/features', '/camera/filtered_points', 'target', 'chaser')
                   if not mon.fresh(k)]
        if missing:
            print(f'!! no data on: {missing}. Is the camera running, are both robots on?')
            return 1
        # mpc_spacecraft.py names its node spacecraft_mpc; mission_launch.py renames it mpc_spacecraft.
        if not any(ns == f'/{target_ns}' and n in ('spacecraft_mpc', 'mpc_spacecraft')
                   for n, ns in mon.get_node_names_and_namespaces()):
            print(f'!! no MPC node in /{target_ns} found -- {target_ns} will not move. '
                  'Start mpc_spacecraft first.')
            return 1
        # A leftover publisher (earlier sweep, mission_launch) would command its own omega too.
        if any(n == 'trajectory_publisher_target' for n, _ns in mon.get_node_names_and_namespaces()):
            print('!! trajectory_publisher_target is already running -- stop it first '
                  '(pkill -INT -f lib/visual_pose_estimator/trajectory_publisher_target).')
            return 1
        print(f'OK. distance {chaser_ns}-{target_ns} {mon.distance():.2f} m | session {session_dir}')

        results = []
        for omega in args.omegas:
            stop_process(tpub)
            print(f'\n=== omega {omega} rad/s: starting trajectory_publisher_target')
            tpub = start_target_publisher(args.params_file, omega,
                                          os.path.join(session_dir, f'target_w{omega:.1f}.log'))
            if not wait_for(lambda: mon.fresh('/estimation/target_sub_phase'), 20.0,
                            'trajectory_publisher_target'):
                return 1
            for trial in range(1, args.trials + 1):
                if not args.no_prompt:
                    ans = input(f'\n[{args.camera} omega={omega} trial {trial}/{args.trials}] '
                                f'Enter = start, s = skip, q = quit: ').strip().lower()
                    if ans == 'q':
                        return 0
                    if ans == 's':
                        continue
                info = run_trial(mon, args, omega, trial, session_dir)
                results.append((omega, trial, info['status']))

        print('\nSummary:')
        for omega, trial, status in results:
            print(f'  omega {omega} trial {trial}: {status}')
        return 0
    except KeyboardInterrupt:
        print(f'\nInterrupted -- stopping {target_ns}.')
        return 130
    finally:
        # run_trial already braked the target; this covers an interrupt between runs.
        try:
            if tpub is not None and tpub.poll() is None:
                target = mon.get('target')
                if target is not None and abs(target[2]) >= REST_RATE:
                    stop_target(mon)
            mon.set_phase(0)
        finally:
            # Always, even on another Ctrl+C: the publisher has its own session and would outlive us.
            stop_process(tpub)
            # Stop in order: the spin thread must leave rclpy before the process exits,
            # otherwise C++ aborts the process (exit 134).
            ex.shutdown()
            spin_thread.join(timeout=5.0)
            mon.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
