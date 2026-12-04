"""
robot_launch.py
---------------
Visual target tracking on the CHASER: camera -> front end -> range_bearing ->
back end (+ rodrigues), TF for the chaser. Stops at the back end: no
trajectory publishers, no MPC, no UI (see mission_launch.py / station_launch.py).

Arguments
  domain         hw | sim           hw: camera node (see camera); sim: Gazebo camera via the bridge
  camera         oak | bolt         hw only: camera_oak (OAK-D Pro W) | camera_femto_bolt (Orbbec
                                    Femto Bolt); same topics, the rest of the stack is unchanged
  frontend       sparse | dense     sparse: sparse_front_end (hw) / sparse_front_end_sim (sim)
                                    dense:  dense_front_end (KISS-Matcher)
  backend        gtsam | ekf | both both: gtsam on the generic /estimation/* topics,
                                    ekf remapped to /estimation/ekf/*
  autostart      true | false       tracking enabled from start-up; false = wait for
                                    /tracking/enable (UI button or mission phase 2)
  publish_debug  true | false       front-end debug point clouds (bandwidth!)
  bag_record     true | false       record params.yaml bag_topics on this machine
  params_file    path               default: <share>/config/params.yaml

Outputs (Tracking API): /estimation/target_position_abs, /estimation/omega,
/estimation/omega_ready_avg, /estimation/target_pose_abs, /estimation/ready,
/estimation/range_bearing, /estimation/omega_rodrigues. See README.

Sample usage
    # tracking only, on the chaser (headless):
    ros2 launch visual_pose_estimator robot_launch.py domain:=hw frontend:=sparse backend:=gtsam

    # Femto Bolt instead of the OAK-D:
    ros2 launch visual_pose_estimator robot_launch.py domain:=hw camera:=bolt

    # dense front end + EKF:
    ros2 launch visual_pose_estimator robot_launch.py domain:=hw frontend:=dense backend:=ekf

    # simulation, both back ends for comparison:
    ros2 launch visual_pose_estimator robot_launch.py domain:=sim frontend:=sparse backend:=both

    # as part of a mission (hw, robot and mission on different machines):
    ros2 launch visual_pose_estimator robot_launch.py domain:=hw autostart:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from visual_pose_estimator.utils.launch_utils import (
    PACKAGE, as_bool, bag_record_process, default_params_file, load_shared_params, node_params)

# backend:=both -> ekf moves off the generic topics
_EKF_REMAPS = [
    ('/estimation/omega', '/estimation/ekf/omega'),
    ('/estimation/omega_ready_avg', '/estimation/ekf/omega_ready_avg'),
    ('/estimation/target_pose_abs', '/estimation/ekf/target_pose_abs'),
    ('/estimation/ready', '/estimation/ekf/ready'),
    ('/estimation/compute_time', '/estimation/ekf/compute_time'),
]


def _setup(context, *args, **kwargs):
    domain = LaunchConfiguration('domain').perform(context).lower()
    camera = LaunchConfiguration('camera').perform(context).lower()
    frontend = LaunchConfiguration('frontend').perform(context).lower()
    backend = LaunchConfiguration('backend').perform(context).lower()
    autostart = as_bool(LaunchConfiguration('autostart').perform(context))
    publish_debug = as_bool(LaunchConfiguration('publish_debug').perform(context))
    bag_record = as_bool(LaunchConfiguration('bag_record').perform(context))
    params_file = LaunchConfiguration('params_file').perform(context)

    for name, value, allowed in (('domain', domain, ('hw', 'sim')),
                                 ('camera', camera, ('oak', 'bolt')),
                                 ('frontend', frontend, ('sparse', 'dense')),
                                 ('backend', backend, ('gtsam', 'ekf', 'both'))):
        if value not in allowed:
            raise RuntimeError(f"robot_launch.py: {name}:={value} — expected one of {allowed}")

    shared = load_shared_params(params_file)
    chaser_ns = shared.get('chaser_namespace', 'crackle')

    tracking = {'autostart': autostart}
    actions = [LogInfo(msg=f'robot_launch: domain={domain} camera={camera} frontend={frontend} '
                           f'backend={backend} autostart={autostart} chaser={chaser_ns}')]

    # ── Camera (hw only; sim gets its clouds from the Gazebo bridge) ──
    if domain == 'hw':
        cam_exe = 'camera_oak' if camera == 'oak' else 'camera_femto_bolt'
        actions.append(Node(
            package=PACKAGE, executable=cam_exe, name=cam_exe,
            parameters=[params_file], output='screen'))

    # ── Front end ─────────────────────────────────────────────
    if frontend == 'sparse':
        exe = 'sparse_front_end' if domain == 'hw' else 'sparse_front_end_sim'
        fe_params = node_params(params_file, exe, {**tracking, 'publish_debug': publish_debug})
    else:
        exe = 'dense_front_end'
        fe_params = node_params(params_file, exe, {**tracking, 'publish_debug': publish_debug,
                                                   'domain': domain})
    actions.append(Node(
        package=PACKAGE, executable=exe, name=exe,
        parameters=fe_params, output='screen'))

    # ── Range / bearing (both back ends need target_position_abs) ──
    actions.append(Node(
        package=PACKAGE, executable='range_bearing', name='range_bearing',
        parameters=node_params(params_file, 'range_bearing', {**tracking, 'domain': domain}),
        ros_arguments=['--log-level', 'WARN'],
        respawn=True, respawn_delay=2.0, output='screen'))

    # ── Back end ──────────────────────────────────────────────
    if backend in ('gtsam', 'both'):
        actions.append(Node(
            package=PACKAGE, executable='gtsam_back_end', name='gtsam_back_end',
            parameters=node_params(params_file, 'gtsam_back_end', tracking),
            ros_arguments=['--log-level', 'WARN'],
            respawn=True, respawn_delay=2.0, output='screen'))
    if backend in ('ekf', 'both'):
        actions.append(Node(
            package=PACKAGE, executable='ekf_back_end', name='ekf_back_end',
            parameters=node_params(params_file, 'ekf_back_end', tracking),
            remappings=_EKF_REMAPS if backend == 'both' else [],
            ros_arguments=['--log-level', 'WARN'],
            respawn=True, respawn_delay=2.0, output='screen'))

    actions.append(Node(
        package=PACKAGE, executable='rodrigues_back_end', name='rodrigues_back_end',
        parameters=[params_file],
        ros_arguments=['--log-level', 'WARN'],
        respawn=True, respawn_delay=2.0, output='screen'))

    # ── TF: map -> {chaser}/base_link, + camera frames ────────
    actions.append(Node(
        package=PACKAGE, executable='tf_broadcaster', name='tf_broadcaster',
        parameters=node_params(params_file, 'tf_broadcaster', {'namespaces': [chaser_ns]}),
        output='screen'))

    base_link = f'{chaser_ns}/base_link'
    # {chaser}/camera_optical: camera_oak / camera_femto_bolt clouds (hw) and every front end's debug
    # clouds (optical H). For RViz only: the estimation does not use TF
    # (range_bearing has its own camera_offset_xyz). Translation: 0.15 m assumed
    # on hw, 0 in sim (same as the Gazebo cloud frame below).
    actions.append(Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='tf_base_to_camera_optical',
        arguments=['--x', '0.15' if domain == 'hw' else '0', '--y', '0', '--z', '0',
                   '--roll', '-1.5708', '--pitch', '0', '--yaw', '-1.5708',
                   '--frame-id', base_link,
                   '--child-frame-id', f'{chaser_ns}/camera_optical'],
        output='screen'))
    if domain == 'sim':
        # Gazebo camera clouds (body-aligned sensor frame)
        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='tf_base_to_gz_camera',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', base_link,
                       '--child-frame-id', 'camera_depth_optical_frame_gz'],
            output='screen'))

    # ── Bag recording (on this machine) ───────────────────────
    if bag_record:
        actions.append(bag_record_process(shared, f'{domain}_{frontend}_{backend}'))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('domain', default_value='hw', description='hw | sim'),
        DeclareLaunchArgument('camera', default_value='oak',
                              description='oak | bolt (hw only)'),
        DeclareLaunchArgument('frontend', default_value='sparse', description='sparse | dense'),
        DeclareLaunchArgument('backend', default_value='gtsam', description='gtsam | ekf | both'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='start tracking without /tracking/enable'),
        DeclareLaunchArgument('publish_debug', default_value='false',
                              description='front-end debug point clouds'),
        DeclareLaunchArgument('bag_record', default_value='false',
                              description='record bag_topics on this machine'),
        DeclareLaunchArgument('params_file', default_value=default_params_file(),
                              description='parameter file'),
        OpaqueFunction(function=_setup),
    ])
