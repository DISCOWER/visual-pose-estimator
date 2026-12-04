"""
bringup_launch.py
-----------------
Everything on ONE machine (typically the full thesis setup in simulation):
robot_launch.py + station_launch.py (+ mission_launch.py if mission:=true).

Differences from starting the three files by hand:
  - mission:=true forces autostart:=false on the robot part (the mission
    enables tracking in phase 2).
  - bag_record:=true records once, on the station part only.

Arguments: all of robot_launch.py and station_launch.py, plus
  mission      true | false   include mission_launch.py (run_chaser + run_target)

Sample usage
    # full thesis simulation:
    ros2 launch visual_pose_estimator bringup_launch.py \\
        domain:=sim sim_launcher:=true mission:=true ui:=true viz:=true

    # sim, tracking only (no mission), evaluate gtsam vs ekf:
    ros2 launch visual_pose_estimator bringup_launch.py \\
        domain:=sim sim_launcher:=true backend:=both eval:=true target_omega:=-0.3 eval_log:=true

    # sim, registration debugging (debug clouds + camera-centric RViz):
    ros2 launch visual_pose_estimator bringup_launch.py \\
        domain:=sim sim_launcher:=true publish_debug:=true viz:=true rviz_config:=tracking.rviz
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from visual_pose_estimator.utils.launch_utils import as_bool, default_params_file, share_path

_ARGS = {
    # name: (default, description)
    'domain': ('sim', 'hw | sim'),
    'camera': ('oak', 'oak | bolt (domain:=hw)'),
    'frontend': ('sparse', 'sparse | dense'),
    'backend': ('gtsam', 'gtsam | ekf | both'),
    'autostart': ('true', 'ignored (forced false) when mission:=true'),
    'publish_debug': ('false', 'front-end debug point clouds'),
    'mission': ('false', 'include mission_launch.py'),
    'ui': ('false', 'ui_command_center'),
    'sim_launcher': ('false', 'Gazebo + PX4 SITL (domain:=sim)'),
    'target_model': ('', "sim target: gz_atmos | gz_rotating_cube; '' = params.yaml"),
    'eval': ('false', 'eval_node'),
    'target_omega': ('', "eval ground-truth omega z (signed, FRD); '' = params.yaml"),
    'eval_log': ('', "eval CSV + chart: true | false; '' = params.yaml"),
    'viz': ('false', 'RViz + PlotJuggler'),
    'rviz_config': ('viz.rviz', 'viz.rviz | tracking.rviz'),
    'bag_record': ('false', 'record on the station part'),
}


def _include(name, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share_path('launch', name)),
        launch_arguments=arguments.items())


def _setup(context, *args, **kwargs):
    v = {k: LaunchConfiguration(k).perform(context) for k in _ARGS}
    params_file = LaunchConfiguration('params_file').perform(context)
    mission = as_bool(v['mission'])

    actions = [
        _include('robot_launch.py', {
            'domain': v['domain'],
            'camera': v['camera'],
            'frontend': v['frontend'],
            'backend': v['backend'],
            'autostart': 'false' if mission else v['autostart'],
            'publish_debug': v['publish_debug'],
            'bag_record': 'false',
            'params_file': params_file,
        }),
        _include('station_launch.py', {
            'ui': v['ui'],
            'sim_launcher': v['sim_launcher'],
            'target_model': v['target_model'],
            'eval': v['eval'],
            'target_omega': v['target_omega'],
            'eval_log': v['eval_log'],
            'viz': v['viz'],
            'rviz_config': v['rviz_config'],
            'bag_record': v['bag_record'],
            'domain': v['domain'],
            'frontend': v['frontend'],
            'backend': v['backend'],
            'params_file': params_file,
        }),
    ]
    if mission:
        actions.append(_include('mission_launch.py', {
            'run_chaser': 'true',
            'run_target': 'true',
            'params_file': params_file,
        }))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=d, description=desc) for k, (d, desc) in _ARGS.items()]
        + [DeclareLaunchArgument('params_file', default_value=default_params_file()),
           OpaqueFunction(function=_setup)])
