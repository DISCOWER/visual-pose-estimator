#!/usr/bin/env python3
"""
Start the sim target's spin only after its PX4 EKF has initialised.

PX4's EKF initialises only while the gyro reads under 15 deg/s (0.26 rad/s),
so a target that spins from the first second (spin_joint initial_velocity)
can keep it from ever starting: no /<target>/fmu/out/vehicle_odometry, no
/<target>/odom_enu. This script holds the spin joint at 0 until the target's
PX4 publishes vehicle_odometry, then commands the spin from the model's
<initial_velocity>. The spin rate is still set in the model.sdf.

Started by launch_multi_atmos_cam.py in the tmux window 'spin'.

Sample usage
    python3 target_spin_start.py --gz-model rotating_cube_1 --px4-instance 1
"""

import argparse
import os
import re
import subprocess
import sys
import time
from pathlib import Path

TIMEOUT_S = 180.0


def log(msg):
    print(f'[target_spin_start] {msg}', flush=True)


def run(cmd, timeout=10.0):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout).stdout
    except subprocess.TimeoutExpired:
        return ''


def spin_rate(px4_dir: Path) -> float:
    """<initial_velocity> of the spin_joint controller in the model Gazebo loads."""
    sdf = px4_dir / 'Tools/simulation/gz/models/rotating_cube/model.sdf'
    m = re.search(r'<initial_velocity>\s*([-+0-9.eE]+)\s*</initial_velocity>', sdf.read_text())
    if not m:
        sys.exit(f'no <initial_velocity> in {sdf}')
    return float(m.group(1))


def set_joint(topic: str, rate: float):
    run(['gz', 'topic', '-t', topic, '-m', 'gz.msgs.Double', '-p', f'data: {rate}'])


def ekf_up(px4_dir: Path, instance: int) -> bool:
    listener = px4_dir / 'build/px4_sitl_spacecraft/bin/px4-listener'
    out = run([str(listener), '--instance', str(instance), 'vehicle_odometry', '-n', '1'],
              timeout=5.0)
    return 'timestamp' in out


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--gz-model', default='rotating_cube_1', help='Gazebo model name of the target')
    p.add_argument('--px4-instance', type=int, default=1, help='PX4 instance (-i) of the target')
    args = p.parse_args()

    px4_dir = Path(os.environ.get('PX4_Autopilot_Dir', '~/PX4-Autopilot')).expanduser()
    rate = spin_rate(px4_dir)
    topic = f'/model/{args.gz_model}/joint/spin_joint/cmd_vel'
    deadline = time.monotonic() + TIMEOUT_S

    log(f'waiting for {topic}')
    while topic not in run(['gz', 'topic', '-l']):
        if time.monotonic() > deadline:
            sys.exit(f'{topic} did not appear within {TIMEOUT_S:.0f} s')
        time.sleep(1.0)

    log('holding the target still until its EKF publishes vehicle_odometry')
    while not ekf_up(px4_dir, args.px4_instance):
        set_joint(topic, 0.0)
        if time.monotonic() > deadline:
            sys.exit(f'the target EKF did not start within {TIMEOUT_S:.0f} s; spin left at 0')
        time.sleep(1.0)

    time.sleep(2.0)   # let the EKF settle before the spin starts
    for _ in range(3):   # a single gz topic publish is sometimes dropped
        set_joint(topic, rate)
        time.sleep(0.5)
    log(f'EKF up, spin joint set to {rate} rad/s (model.sdf <initial_velocity>)')


if __name__ == '__main__':
    main()
