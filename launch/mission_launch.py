"""
mission_launch.py
-----------------
Thesis demo / experiment (optional): trajectory publishers + mpc_spacecraft
for the chaser and/or the target. Runs NEXT TO robot_launch.py, which must be
started with autostart:=false -- trajectory_publisher_chaser enables the
tracking in phase 2 (/tracking/enable). bringup_launch.py does this for you.

Arguments
  run_chaser   true | false   trajectory_publisher_chaser + chaser mpc_spacecraft
  run_target   true | false   trajectory_publisher_target + target mpc_spacecraft
                              (on hardware this part runs on the TARGET robot)
  params_file  path           default: <share>/config/params.yaml

Needs the px4_mpc package (mpc_spacecraft, acados). The bare mpc_spacecraft
node is launched (not px4_mpc's own launch file, whose rotating_setpoints node
would publish on the same setpoint topic). Both MPCs share one acados codegen
directory, so the chaser MPC starts mpc_build_stagger_sec after the target's.

Phases are commanded from ui_command_center (station_launch.py ui:=true) on
/pcd_regis_states: 0 OFF, 1 INIT, 2 REGISTRATION (tracking on), 3 SYNC, 4 DETUMBLE.

Sample usage
    # everything mission-related on one machine (sim):
    ros2 launch visual_pose_estimator mission_launch.py

    # hardware: chaser part on the chaser, target part on the target
    ros2 launch visual_pose_estimator mission_launch.py run_target:=false   # on crackle
    ros2 launch visual_pose_estimator mission_launch.py run_chaser:=false   # on pop
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from visual_pose_estimator.utils.launch_utils import (
    PACKAGE, as_bool, default_params_file, load_shared_params, node_params)


def _mpc_node(namespace):
    return Node(
        package='px4_mpc', executable='mpc_spacecraft', name='mpc_spacecraft',
        namespace=namespace, output='screen', emulate_tty=True,
        parameters=[{'mode': 'wrench'}, {'setpoint_from_rviz': False}])


def _setup(context, *args, **kwargs):
    run_chaser = as_bool(LaunchConfiguration('run_chaser').perform(context))
    run_target = as_bool(LaunchConfiguration('run_target').perform(context))
    params_file = LaunchConfiguration('params_file').perform(context)

    shared = load_shared_params(params_file)
    chaser_ns = shared.get('chaser_namespace', 'crackle')
    target_ns = shared.get('target_namespace', 'pop')
    omega = float(shared.get('control_omega', 0.3))
    stagger = float(shared.get('mpc_build_stagger_sec', 5.0))

    actions = [LogInfo(msg=f'mission_launch: run_chaser={run_chaser} run_target={run_target} '
                           f'chaser={chaser_ns} target={target_ns} omega={omega}')]

    if run_target:
        actions.append(_mpc_node(target_ns))
        actions.append(Node(
            package=PACKAGE, executable='trajectory_publisher_target',
            name='trajectory_publisher_target',
            parameters=node_params(params_file, 'trajectory_publisher_target',
                                   {'target_omega_set': omega}),
            output='screen'))

    if run_chaser:
        chaser_mpc = _mpc_node(chaser_ns)
        # Stagger only when both MPCs build on this machine
        actions.append(TimerAction(period=stagger, actions=[chaser_mpc]) if run_target else chaser_mpc)
        actions.append(Node(
            package=PACKAGE, executable='trajectory_publisher_chaser',
            name='trajectory_publisher_chaser',
            parameters=[params_file], output='screen'))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('run_chaser', default_value='true'),
        DeclareLaunchArgument('run_target', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_params_file()),
        OpaqueFunction(function=_setup),
    ])
