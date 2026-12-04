import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'visual_pose_estimator'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*_launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.*')),
        (os.path.join('share', package_name, 'sim'), glob('sim/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mzprz',
    maintainer_email='53074741+mzprz@users.noreply.github.com',
    description='Visual target tracking for a chaser free-flyer (OAK-D / Femto Bolt + TEASER++/KISS-Matcher + GTSAM/EKF)',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            # ── Front end (robot) ─────────────────────────────
            'camera_oak = visual_pose_estimator.front_end.camera_oak:main',
            'camera_femto_bolt = visual_pose_estimator.front_end.camera_femto_bolt:main',
            'sparse_front_end = visual_pose_estimator.front_end.sparse_front_end:main',
            'sparse_front_end_sim = visual_pose_estimator.front_end.sparse_front_end_sim:main',
            'dense_front_end = visual_pose_estimator.front_end.dense_front_end:main',
            'range_bearing = visual_pose_estimator.front_end.range_bearing:main',
            # ── Back end (robot) ──────────────────────────────
            'gtsam_back_end = visual_pose_estimator.back_end.gtsam_back_end:main',
            'ekf_back_end = visual_pose_estimator.back_end.ekf_back_end:main',
            'rodrigues_back_end = visual_pose_estimator.back_end.rodrigues_back_end:main',
            # ── Tools ─────────────────────────────────────────
            'tf_broadcaster = visual_pose_estimator.tools.tf_broadcaster:main',
            'eval_node = visual_pose_estimator.tools.eval_node:main',
            'camera_bench = visual_pose_estimator.tools.camera_bench:main',
            'omega_sweep = visual_pose_estimator.tools.omega_sweep:main',
            'replay_logger = visual_pose_estimator.tools.replay_logger:main',
            'export_run = visual_pose_estimator.tools.export_run:main',
            # ── Mission (optional) ────────────────────────────
            'trajectory_publisher_chaser = visual_pose_estimator.mission.trajectory_publisher_chaser:main',
            'trajectory_publisher_target = visual_pose_estimator.mission.trajectory_publisher_target:main',
            'ui_command_center = visual_pose_estimator.mission.ui_command_center:main',
        ],
    },
)
