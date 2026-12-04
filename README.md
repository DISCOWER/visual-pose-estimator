# visual_pose_estimator

Visual target tracking for a chaser free-flyer (ROS 2 Humble). A depth camera
(OAK-D or Orbbec Femto Bolt) on the chaser observes a tumbling target. The front
end registers consecutive frames (TEASER++ on tracked features, or KISS-Matcher
on dense clouds), and the back end (GTSAM or EKF) estimates the target's
**position and angular velocity in the map frame**, as input to the chaser's
planner. The chaser keeps using mocap for its own pose; this package adds the
visual state of the target.

The thesis mission (trajectory publishers + MPC, UI, simulation, evaluation)
is included as optional extras. Tracking alone moves nothing. To move the
robots like the thesis did (the target rotating in place at a constant rate,
the chaser following it), both robots need `px4_mpc` as a prerequisite, see
[`docs/QUICKSTART.md`](docs/QUICKSTART.md#px4_mpc-to-move-the-robots).

## Quick start

The tracking runs on the **robot computer** (the chaser's onboard computer,
with the camera plugged in). A **ground PC** (your laptop) on the same network
shows the UI and RViz. In simulation, both run on one PC.

### Quick Start 1: Hardware Run
#### On the robot computer

```bash
cd ~/ros2_ws/src
git clone https://github.com/DISCOWER/visual-pose-estimator.git
./visual-pose-estimator/scripts/install_deps.sh
source ~/ros2_ws/install/setup.bash

ros2 launch visual_pose_estimator robot_launch.py domain:=hw frontend:=sparse backend:=gtsam
```

#### On the ground PC

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/DISCOWER/visual-pose-estimator.git
./visual-pose-estimator/scripts/install_deps.sh --station   # adds the UI, RViz, PlotJuggler
source ~/ros2_ws/install/setup.bash

export ROS_DOMAIN_ID=<same number as on the robot>                 # or leave both unset
ros2 launch visual_pose_estimator station_launch.py ui:=true viz:=true
```
The installer stops if the PC has no `px4_msgs` (the ground PC reads the
robots' PX4 messages too). Either source a workspace that has the same
`px4_msgs` as the robot, or add `--with-px4-msgs` to install the thesis
version. Details: [QUICKSTART, Install](docs/QUICKSTART.md#install).

#### On the target robot (optional)

Nothing is needed if the target is static or you turn it by hand. To spin it
like the thesis did (rotating in place at a constant rate), the target needs
`px4_mpc` (installed separately, see [`docs/QUICKSTART.md`](docs/QUICKSTART.md#px4_mpc-to-move-the-robots)):
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/DISCOWER/visual-pose-estimator.git
source ~/<px4_ws>/install/setup.bash                            # the workspace with px4_msgs and px4_mpc
./visual-pose-estimator/scripts/install_deps.sh --target
source ~/ros2_ws/install/setup.bash

ros2 launch visual_pose_estimator mission_launch.py run_chaser:=false
```
Then in the UI on the ground PC: phase **1** flies the target to its start
pose and spins it, phase **4** stops the spin, phase **0** stops sending
setpoints. Always stop with phase 4 first, and keep the kill switch at hand.
Details in [QUICKSTART, section B](docs/QUICKSTART.md#b-use-the-whole-pipeline).

### Quick Start 2: Desk test (camera on the ground PC, no robot)

Plug the camera into the ground PC (USB 3). If you already did the ground PC
install above, skip to the launch commands. Otherwise install first. Every
install includes the camera drivers and their USB rules; `--station` adds RViz:
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/DISCOWER/visual-pose-estimator.git
./visual-pose-estimator/scripts/install_deps.sh --station --with-px4-msgs   # drop --with-px4-msgs if px4_msgs is already sourced
source ~/ros2_ws/install/setup.bash
```
Unplug and replug the camera once after the install, so the USB rule applies.

Then, in two terminals (each with `source ~/ros2_ws/install/setup.bash`):
```bash
ros2 launch visual_pose_estimator robot_launch.py domain:=hw frontend:=sparse publish_debug:=true   # add camera:=bolt for the Femto Bolt
ros2 launch visual_pose_estimator station_launch.py viz:=true rviz_config:=tracking.rviz
```
RViz shows the camera clouds and the front end's debug clouds, so you can
check the camera, the crop box and the registration. Without a robot there is
no PX4 odometry. What still works: `/estimation/range_bearing` (range and
direction to the target) and `/estimation/omega_rodrigues` (unfiltered spin
rate, try rotating the target by hand). What waits: the map position and the
GTSAM / EKF estimates, which need the chaser's pose. Warnings about missing
chaser pose / `vehicle_odometry` are expected. To go further, see
[QUICKSTART, First run](docs/QUICKSTART.md#first-run) (step 1).

### Quick Start 3: Simulation (everything on one PC)

Install with `--sim`. On top of the ground PC tools, this installs Gazebo
Harmonic, the uXRCE-DDS agent and PX4-Autopilot, copies the sim models into
PX4 and builds it, which takes a while. PX4 is cloned into `~/PX4-Autopilot` at
the thesis version; if that folder already exists, it is used as it is:
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/DISCOWER/visual-pose-estimator.git
./visual-pose-estimator/scripts/install_deps.sh --sim --with-px4-msgs   # px4_msgs matching that PX4 version
```
The installer adds `PX4_Autopilot_Dir` to `~/.bashrc`, so open a **new
terminal** afterwards, then:
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch visual_pose_estimator bringup_launch.py domain:=sim sim_launcher:=true frontend:=dense viz:=true \
    target_model:=gz_rotating_cube
```
`gz_rotating_cube` is a target that a joint spins at a fixed rate, so it turns
without `px4_mpc`. The default target, `gz_atmos`, is turned by its own
thrusters and only spins with `mission:=true`.

### Next

The commands above get it running. [`docs/QUICKSTART.md`](docs/QUICKSTART.md)
explains which computer runs what, how the stack fits together and what each
launch file does, then covers three use cases in detail:

- **A. Use the camera feed only:** the OAK-D / Femto Bolt as a point-cloud
  source for your own experiment, without the tracking stack.
- **B. Use the whole pipeline:** tracking on your own robots. What they need,
  what to change in `params.yaml`, what to measure, and the first run.
- **C. A different camera:** which topics a new camera node must publish.

## Documentation

| File | Read it when you want to |
|---|---|
| [`docs/QUICKSTART.md`](docs/QUICKSTART.md) | set up and run it: install, launch files and arguments, adapting to your robots or camera, the first run on real robots step by step |
| [`docs/NODES.md`](docs/NODES.md) | look up a node, a topic, or a frame / variable name |
| [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md) | run evaluation sweeps, or compare cameras |
| [`docs/KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md) | know the limitations and what is still open |

Every launch file and node also has sample commands in its module docstring,
and `ros2 launch visual_pose_estimator <file> --show-args` lists the arguments.

## Outputs (Tracking API)

What other chaser software should read:

| Topic | Type | Content |
|---|---|---|
| `/estimation/target_position_abs` | PointStamped | target centre in the map (ENU), drift-free |
| `/estimation/omega` | TwistWithCovarianceStamped | target angular velocity + covariance (FRD-signed, see [`KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md)) |
| `/estimation/omega_ready_avg` | TwistWithCovarianceStamped | omega averaged since its uncertainty dropped below the readiness threshold |
| `/estimation/target_pose_abs` | PoseStamped | position + attitude in the map (attitude relative to tracking start) |
| `/estimation/ready` | Bool | omega has converged |
| `/estimation/range_bearing` | Vector3Stamped | range [m], bearing, elevation [rad] from the camera |

## Repository layout

```
launch/     robot_launch.py    tracking stack, runs on the chaser
            station_launch.py  UI / sim / eval / viz / bag on a ground PC (optional)
            mission_launch.py  thesis mission: trajectory publishers + MPC (optional)
            bringup_launch.py  all of the above on one machine
            replay_launch.py   re-run the estimation on a recorded bag
config/     params.yaml        ALL parameters, one section per node
            camera_bench.yaml  camera settings compared by camera_bench
            viz.rviz (map view), tracking.rviz (camera view), plotjuggler.xml
visual_pose_estimator/
            front_end/   camera_oak, camera_femto_bolt, sparse_front_end(_sim),
                         dense_front_end, range_bearing
            back_end/    gtsam_back_end, ekf_back_end, rodrigues_back_end
            mission/     trajectory_publisher_chaser / _target, ui_command_center
            tools/       tf_broadcaster, eval_node, camera_bench, omega_sweep,
                         export_run, replay_logger
            utils/       frames (PX4 NED -> ENU), tracking_enable, feature_tracker, launch_utils
sim/        Gazebo + PX4 SITL scenario; px4/ = airframes, models and DDS topics for PX4
scripts/    install_deps.sh, install_px4_assets.sh, replay_all.sh, pack_results.sh
analysis/   camera_compare.ipynb (Colab notebook for the camera comparison)
docs/       see the table above
```
