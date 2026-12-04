#!/usr/bin/env python3
"""
Scenario: chaser (gz_atmos_cam, RGB-D camera) + target in the kthspacelab world,
via px4_sitl_launcher (tmux session 'atmos'), plus ros_gz_bridge windows for the
camera topics (-> /camera/filtered_points and /rgbd_cam/rgbd/*).

Target (env TARGET_MODEL):
  gz_atmos (default)  plain ATMOS, turned by its own thrusters (its MPC, e.g.
                      mission:=true). PX4 loads this model from Gazebo Fuel, so the
                      first run on a machine needs internet.
  gz_rotating_cube    ATMOS spun by a joint at the <initial_velocity> in
                      sim/px4/models/rotating_cube/model.sdf: exact and constant, but
                      it cannot be turned by its thrusters. A tmux window 'spin'
                      (target_spin_start.py) starts the spin once its PX4 EKF is up.

Needs: export PX4_Autopilot_Dir=<path to PX4-Autopilot> (built for px4_sitl_spacecraft).
Env: POP_POS_X/Y/Z (target spawn), CHASER_POSE 'x,y,z,roll,pitch,yaw' (chaser spawn),
namespace_cam, namespace_rot, HEADLESS, TARGET_MODEL. station_launch.py fills them
from params.yaml (control_object_loc, control_chaser_pose, sim_target_model).
Started by station_launch.py sim_launcher:=true; stop with --kill.

Sample usage
    python3 launch_multi_atmos_cam.py
    TARGET_MODEL=gz_rotating_cube python3 launch_multi_atmos_cam.py
    python3 launch_multi_atmos_cam.py --kill
"""

import sys
import subprocess
from px4_sitl_launcher import launch, Vehicle
import os

WORLD = "kthspacelab" # "default"

obj_x = float(os.environ.get("POP_POS_X", 1.5))
obj_y = float(os.environ.get("POP_POS_Y", 0.0))
obj_z = float(os.environ.get("POP_POS_Z", 0.0))

# Front view: (0.5, 0, 0, 0, 0, 0). Above view: (1.25, 0, 1.5, 0, 1.57, 0).
chaser_pose = tuple(float(v) for v in os.environ.get("CHASER_POSE", "0.5,0,0,0,0,0").split(","))
if len(chaser_pose) != 6:
    sys.exit(f"CHASER_POSE needs 6 values (x,y,z,roll,pitch,yaw), got {chaser_pose}")

namespace_cam = str(os.environ.get("namespace_cam", "crackle"))
namespace_rot = str(os.environ.get("namespace_rot", "pop"))
target_model = os.environ.get("TARGET_MODEL", "gz_atmos")
if target_model not in ("gz_atmos", "gz_rotating_cube"):
    sys.exit(f"TARGET_MODEL must be gz_atmos or gz_rotating_cube, got {target_model!r}")

VEHICLES = [
    Vehicle(name=namespace_cam,    model="gz_atmos_cam", pose=chaser_pose), # With camera
    Vehicle(name=namespace_rot,     model=target_model, pose=(obj_x, obj_y, obj_z, 0, 0, 0)) # Target
]

SESSION = "atmos"   # tmux session name

if __name__ == "__main__":
    launch(vehicles=VEHICLES, world=WORLD, session=SESSION)

    if "--kill" not in sys.argv:
        print("  [bridge] starting ros_gz_bridge...")
        
        bridge_cmd = (
            "source /opt/ros/humble/setup.bash && "
            "ros2 run ros_gz_bridge parameter_bridge "
            "/pop/filtered_points/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked "
            "--ros-args -r /pop/filtered_points/points:=/camera/filtered_points"
        )

        bridge_cmd_rgbd = (
            "source /opt/ros/humble/setup.bash && "
            "ros2 run ros_gz_bridge parameter_bridge "
            "/rgbd_cam/rgbd/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked "
            "/rgbd_cam/rgbd/image@sensor_msgs/msg/Image[gz.msgs.Image "
            "/rgbd_cam/rgbd/depth_image@sensor_msgs/msg/Image[gz.msgs.Image "
            "/rgbd_cam/rgbd/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo "
            "--ros-args "
            "-r /rgbd_cam/rgbd/points:=/camera/filtered_points"
        )
        
        subprocess.run([
            "tmux", "new-window", "-t", SESSION, "-n", "bridge",
            "bash", "-c", bridge_cmd
        ])

        subprocess.run([
            "tmux", "new-window", "-t", SESSION, "-n", "bridge_rgbd",
            "bash", "-c", bridge_cmd_rgbd
        ])

    if "--kill" not in sys.argv and target_model == "gz_rotating_cube":
        # The target spins from the model's <initial_velocity>, but PX4's EKF only
        # initialises while it is (nearly) still: hold the spin until the EKF is up.
        target_i = next(i for i, v in enumerate(VEHICLES) if v.model == "gz_rotating_cube")
        spin_script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "target_spin_start.py")
        subprocess.run([
            "tmux", "new-window", "-t", SESSION, "-n", "spin",
            "bash", "-c", f"PX4_Autopilot_Dir={os.environ['PX4_Autopilot_Dir']} python3 {spin_script} --gz-model rotating_cube_{target_i} "
                          f"--px4-instance {target_i}; exec bash"
        ])