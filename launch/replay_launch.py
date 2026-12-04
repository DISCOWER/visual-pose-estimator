"""
replay_launch.py
----------------
Offline replay of one omega_sweep recording through the estimation stack, for
the camera comparison (docs/EXPERIMENTS.md "Camera comparison"). Plays the bag
at real-time speed on simulated time and runs

  front end (sparse | dense) -> range_bearing -> gtsam + ekf + rodrigues back ends
  replay_logger -> <out_dir>/estimates.csv

then shuts down when the bag has finished. scripts/replay_all.sh runs this for
every recording x front end.

Arguments
  bag          path to the recorded bag directory (<run>/bag)
  frontend     sparse | dense
  out_dir      where estimates.csv goes (default <run>/replay_<frontend>)
  rate         playback rate (default 1.0 = as live; slower rates give the
               front ends more time per frame than they had live)
  params_file  default: <share>/config/params.yaml

Sample usage
    ros2 launch visual_pose_estimator replay_launch.py \\
        bag:=~/camera_compare/20261020/bolt_w0.3_t1_101500/bag frontend:=sparse
"""

import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from visual_pose_estimator.utils.launch_utils import PACKAGE, default_params_file, node_params

# Same remaps as robot_launch.py backend:=both
_EKF_REMAPS = [
    ('/estimation/omega', '/estimation/ekf/omega'),
    ('/estimation/omega_ready_avg', '/estimation/ekf/omega_ready_avg'),
    ('/estimation/target_pose_abs', '/estimation/ekf/target_pose_abs'),
    ('/estimation/ready', '/estimation/ekf/ready'),
    ('/estimation/compute_time', '/estimation/ekf/compute_time'),
]

# Nodes need a few seconds (imports, KISS-Matcher / TEASER setup) before the bag starts.
_PLAY_DELAY_S = 8.0


def _setup(context, *args, **kwargs):
    bag = os.path.abspath(os.path.expanduser(LaunchConfiguration('bag').perform(context)))
    frontend = LaunchConfiguration('frontend').perform(context).lower()
    out_dir = LaunchConfiguration('out_dir').perform(context)
    rate = LaunchConfiguration('rate').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context)

    if frontend not in ('sparse', 'dense'):
        raise RuntimeError(f"replay_launch.py: frontend:={frontend} — expected sparse | dense")
    if not os.path.isfile(os.path.join(bag, 'metadata.yaml')):
        raise RuntimeError(f"replay_launch.py: no bag at {bag}")
    out_dir = os.path.expanduser(out_dir) if out_dir else os.path.join(
        os.path.dirname(bag), f'replay_{frontend}')

    sim = {'use_sim_time': True, 'autostart': True}
    fe_exe = 'sparse_front_end' if frontend == 'sparse' else 'dense_front_end'
    fe_over = dict(sim) if frontend == 'sparse' else {**sim, 'domain': 'hw'}

    nodes = [
        Node(package=PACKAGE, executable=fe_exe, name=fe_exe,
             parameters=node_params(params_file, fe_exe, fe_over), output='screen'),
        Node(package=PACKAGE, executable='range_bearing', name='range_bearing',
             parameters=node_params(params_file, 'range_bearing', {**sim, 'domain': 'hw'}),
             ros_arguments=['--log-level', 'WARN'], output='screen'),
        Node(package=PACKAGE, executable='gtsam_back_end', name='gtsam_back_end',
             parameters=node_params(params_file, 'gtsam_back_end', sim),
             ros_arguments=['--log-level', 'WARN'], output='screen'),
        Node(package=PACKAGE, executable='ekf_back_end', name='ekf_back_end',
             parameters=node_params(params_file, 'ekf_back_end', sim), remappings=_EKF_REMAPS,
             ros_arguments=['--log-level', 'WARN'], output='screen'),
        Node(package=PACKAGE, executable='rodrigues_back_end', name='rodrigues_back_end',
             parameters=node_params(params_file, 'rodrigues_back_end', {'use_sim_time': True}),
             ros_arguments=['--log-level', 'WARN'], output='screen'),
        Node(package=PACKAGE, executable='replay_logger', name='replay_logger',
             parameters=[{'use_sim_time': True,
                          'out_csv': os.path.join(out_dir, 'estimates.csv')}],
             output='screen'),
    ]

    play = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', bag, '--clock', '-r', rate, '--disable-keyboard-controls'],
        output='screen')

    return [
        LogInfo(msg=f'replay_launch: {bag} frontend={frontend} rate={rate} -> {out_dir}'),
        *nodes,
        TimerAction(period=_PLAY_DELAY_S, actions=[play]),
        # Bag done: give the back ends a moment to flush, then stop everything.
        RegisterEventHandler(OnProcessExit(
            target_action=play,
            on_exit=[TimerAction(period=3.0, actions=[
                EmitEvent(event=Shutdown(reason='bag finished'))])])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='recorded bag directory (<run>/bag)'),
        DeclareLaunchArgument('frontend', default_value='sparse', description='sparse | dense'),
        DeclareLaunchArgument('out_dir', default_value='',
                              description="default: <run>/replay_<frontend>"),
        DeclareLaunchArgument('rate', default_value='1.0', description='playback rate'),
        DeclareLaunchArgument('params_file', default_value=default_params_file(),
                              description='parameter file'),
        OpaqueFunction(function=_setup),
    ])
