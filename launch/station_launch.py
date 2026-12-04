"""
station_launch.py
-----------------
Ground station / sim PC tooling, each part toggleable. Nothing here is needed
on the robot.

Arguments
  ui            true | false   ui_command_center (PyQt5, needs a display)
  sim_launcher  true | false   micro-xrce-dds-agent + Gazebo/PX4 SITL + bridges
                               (sim/launch_multi_atmos_cam.py, tmux session 'atmos';
                               needs PX4_Autopilot_Dir). Only valid with domain:=sim.
  target_model  gz_atmos | gz_rotating_cube | ''   sim target. '' = params.yaml
                               sim_target_model (default gz_atmos)
  eval          true | false   eval_node + target ground truth (tf_broadcaster [target])
  target_omega  float | ''     eval ground-truth omega z, signed like the estimate (FRD):
                               -0.3 for the sim spin_joint at -0.3. '' = params.yaml
  eval_log      true | false | ''  write CSV + chart to log_dir. '' = params.yaml
  viz           true | false   RViz + PlotJuggler (config/plotjuggler.xml) + target ground truth
  rviz_config   file in config/  viz.rviz (default: map view, MPC paths, estimate) |
                               tracking.rviz (camera view: clouds, debug clouds, image;
                               debug clouds need robot_launch publish_debug:=true)
  bag_record    true | false   record bag_topics (+ target ground truth) on this machine
  domain        hw | sim       for sim_launcher and the eval / bag labels
  frontend      sparse | dense for the bag label only
  backend       gtsam | ekf | both   which methods eval_node compares
  params_file   path           default: <share>/config/params.yaml

Other eval_node settings (OFAT tags, log_dir, window, ...) come from the
eval_node section of params.yaml -- copy the file and pass params_file:=...
per experiment, or run eval_node separately with -p overrides.

Sample usage
    # ground PC next to the robot:
    ros2 launch visual_pose_estimator station_launch.py ui:=true viz:=true

    # registration debugging (camera-centric RViz):
    ros2 launch visual_pose_estimator station_launch.py viz:=true rviz_config:=tracking.rviz

    # sim world only:
    ros2 launch visual_pose_estimator station_launch.py domain:=sim sim_launcher:=true

    # evaluation + recording:
    ros2 launch visual_pose_estimator station_launch.py eval:=true bag_record:=true backend:=gtsam \\
        target_omega:=-0.3 eval_log:=true
"""

import subprocess

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from visual_pose_estimator.utils.launch_utils import (
    PACKAGE, as_bool, bag_record_process, default_params_file, load_shared_params, node_params,
    share_path)


def _setup(context, *args, **kwargs):
    ui = as_bool(LaunchConfiguration('ui').perform(context))
    sim_launcher = as_bool(LaunchConfiguration('sim_launcher').perform(context))
    eval_on = as_bool(LaunchConfiguration('eval').perform(context))
    viz = as_bool(LaunchConfiguration('viz').perform(context))
    bag_record = as_bool(LaunchConfiguration('bag_record').perform(context))
    domain = LaunchConfiguration('domain').perform(context).lower()
    frontend = LaunchConfiguration('frontend').perform(context).lower()
    backend = LaunchConfiguration('backend').perform(context).lower()
    params_file = LaunchConfiguration('params_file').perform(context)
    rviz_config = LaunchConfiguration('rviz_config').perform(context)
    target_omega = LaunchConfiguration('target_omega').perform(context).strip()
    eval_log = LaunchConfiguration('eval_log').perform(context).strip()
    target_model = LaunchConfiguration('target_model').perform(context).strip()

    shared = load_shared_params(params_file)
    chaser_ns = shared.get('chaser_namespace', 'crackle')
    target_ns = shared.get('target_namespace', 'pop')
    omega = float(shared.get('control_omega', 0.3))
    obj_loc = shared.get('control_object_loc', [1.5, 0.0, 0.0])
    chaser_pose = shared.get('control_chaser_pose', [0.5, 0.0, 0.0, 0.0, 0.0, 0.0])
    target_model = target_model or shared.get('sim_target_model', 'gz_atmos')
    if target_model not in ('gz_atmos', 'gz_rotating_cube'):
        raise RuntimeError(f'station_launch.py: target_model {target_model!r}: use gz_atmos | gz_rotating_cube')

    actions = [LogInfo(msg=f'station_launch: ui={ui} sim_launcher={sim_launcher} eval={eval_on} '
                           f'viz={viz} bag_record={bag_record} domain={domain}')]

    # ── Simulation ────────────────────────────────────────────
    if sim_launcher:
        if domain != 'sim':
            raise RuntimeError('station_launch.py: sim_launcher:=true requires domain:=sim')
        sim_script = share_path('sim', 'launch_multi_atmos_cam.py')

        def kill_sim(context, *a, **k):
            print('[station_launch] shutting down tmux simulation')
            subprocess.run(['python3', sim_script, '--kill'])

        actions += [
            ExecuteProcess(cmd=['micro-xrce-dds-agent', 'udp4', '-p', '8888']),
            ExecuteProcess(
                cmd=['python3', sim_script],
                additional_env={
                    'POP_POS_X': str(obj_loc[0]),
                    'POP_POS_Y': str(obj_loc[1]),
                    'POP_POS_Z': str(obj_loc[2]),
                    'CHASER_POSE': ','.join(str(v) for v in chaser_pose),
                    'namespace_cam': str(chaser_ns),
                    'namespace_rot': str(target_ns),
                    'TARGET_MODEL': target_model,
                    'HEADLESS': '1',
                },
                output='screen'),
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=kill_sim)])),
        ]

    # ── Target ground truth (eval, recording, and viz: PlotJuggler plots
    #    /{target}/odom_enu, RViz needs map -> {target}/base_link) ──
    if eval_on or bag_record or viz:
        actions.append(Node(
            package=PACKAGE, executable='tf_broadcaster', name='tf_broadcaster_target',
            parameters=node_params(params_file, 'tf_broadcaster_target', {'namespaces': [target_ns]},
                                   section='tf_broadcaster'),
            output='screen'))

    # ── Evaluation ────────────────────────────────────────────
    if eval_on:
        if backend == 'both':
            methods, primary = ['gtsam', 'ekf', 'rodrigues'], 'gtsam'
        else:
            methods, primary = [backend, 'rodrigues'], backend
        actions.append(Node(
            package=PACKAGE, executable='eval_node', name='eval_node',
            parameters=node_params(params_file, 'eval_node', {
                'methods': methods,
                'primary_backend': primary,
                'gt_namespace': target_ns,
                'domain': 'sim' if domain == 'sim' else 'real',
                **({'target_omega': float(target_omega)} if target_omega else {}),
                **({'enable_logging': as_bool(eval_log)} if eval_log else {}),
            }),
            output='screen'))

    # ── Visualisation ─────────────────────────────────────────
    if viz:
        actions += [
            Node(package='rviz2', executable='rviz2', name='rviz2',
                 arguments=['-d', share_path('config', rviz_config)],
                 ros_arguments=['--log-level', 'WARN'], output='screen'),
            Node(package='plotjuggler', executable='plotjuggler', name='plotjuggler',
                 arguments=['-l', share_path('config', 'plotjuggler.xml')],
                 ros_arguments=['--log-level', 'WARN'], output='screen'),
        ]

    # ── UI ────────────────────────────────────────────────────
    if ui:
        actions.append(Node(
            package=PACKAGE, executable='ui_command_center', name='ui_command_center',
            parameters=node_params(params_file, 'ui_command_center', {'target_omega_set': omega}),
            output='screen'))

    # ── Bag recording ─────────────────────────────────────────
    if bag_record:
        actions.append(bag_record_process(shared, f'{domain}_{frontend}_{backend}_{omega}rad_{obj_loc[0]}m'))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ui', default_value='false'),
        DeclareLaunchArgument('sim_launcher', default_value='false'),
        DeclareLaunchArgument('eval', default_value='false'),
        DeclareLaunchArgument('viz', default_value='false'),
        DeclareLaunchArgument('target_model', default_value='',
                              description="sim target: gz_atmos | gz_rotating_cube; '' = params.yaml"),
        DeclareLaunchArgument('target_omega', default_value='',
                              description="eval ground-truth omega z (signed, FRD); '' = params.yaml"),
        DeclareLaunchArgument('eval_log', default_value='',
                              description="eval CSV + chart: true | false; '' = params.yaml"),
        DeclareLaunchArgument('rviz_config', default_value='viz.rviz',
                              description='viz.rviz | tracking.rviz (file in config/)'),
        DeclareLaunchArgument('bag_record', default_value='false'),
        DeclareLaunchArgument('domain', default_value='hw', description='hw | sim'),
        DeclareLaunchArgument('frontend', default_value='sparse', description='bag label only'),
        DeclareLaunchArgument('backend', default_value='gtsam', description='gtsam | ekf | both'),
        DeclareLaunchArgument('params_file', default_value=default_params_file()),
        OpaqueFunction(function=_setup),
    ])
