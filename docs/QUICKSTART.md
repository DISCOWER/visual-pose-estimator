# Quick start

This document will discuss three use cases of using this repo:

- **A. Use Camera Feed Only**: use the OAK-D / Femto Bolt node as a point-cloud
  source for your own experiment, without the tracking stack.
- **B. Use the whole pipeline**: a camera robot (chaser) that
  estimates the position and spin of another object (target).
- **C. A different camera**: plug in a camera that is not an OAK-D or a Femto Bolt.

All three need Ubuntu 22.04 + ROS 2 Humble. This is the one setup guide:
installing, running, and checking that each part works. Names used below are
the defaults in `config/params.yaml`: the chaser robot is `crackle`, the target
is `pop`.

## Which computer runs what

A setup has up to three kinds of computer. They talk over ROS 2, so they must
be on the same network with the same `ROS_DOMAIN_ID`.

| Computer | What it is | What runs there |
|---|---|---|
| **Chaser robot** | the onboard computer of the chaser (camera robot). The camera is plugged into it (USB 3), and it is connected to the robot's PX4. You usually work on it over `ssh` | `robot_launch.py`: the camera node and the whole tracking stack. For the mission also `mission_launch.py run_target:=false` |
| **Target robot** | the onboard computer of the target | only when this package moves the target, the way the thesis did (fly to a start pose, then rotate in place at a constant rate). For the thesis mission: `mission_launch.py run_chaser:=false` (trajectory publisher + MPC), installed with `install_deps.sh --target`. For `omega_sweep`: only the target's MPC (`mpc_spacecraft` from `px4_mpc`); the sweep runs the trajectory publisher itself. If the target is static or moved some other way, nothing from this package runs on it. Its odometry (ground truth for `eval_node`) comes from its PX4 |
| **Ground PC** | your laptop or desktop, with a screen | `station_launch.py`: UI, RViz / PlotJuggler, evaluation, bag recording. Also the experiment tools (`omega_sweep`, replay, analysis) |

You don't always need all three. Two use cases run on **one PC** only:

| Setup | What you need | What you run on that PC |
|---|---|---|
| **Simulation** | one PC, no robots, no camera. Gazebo simulates both robots and the camera | `bringup_launch.py`: the robot part, the station part and (optionally) the mission, all in one command |
| **Desk test** | one laptop with the camera plugged in, no robots | `robot_launch.py` (camera + tracking) and `station_launch.py` (RViz), to check the camera and the front end. Without a robot there is no map position and no GTSAM / EKF output, see [README, Quick Start 2](../README.md#quick-start-2-desk-test-camera-on-the-ground-pc-no-robot) |

Every command in this guide says which computer it runs on.

## How the stack fits together

Each box is a ROS node, the arrows are the main topics. This is the hardware
setup; in simulation, Gazebo simulates the camera and both robots (PX4 runs
as SITL, mocap is not needed). The simulation version and every topic are in
[`NODES.md`](NODES.md#node-graph); the file of each node is in
[`NODES.md`, Nodes](NODES.md#nodes).

![Node graph, hardware](node_graph_hw.png)

In words, data flows through five steps:

| Step | Node | Input | Output | What it does |
|---|---|---|---|---|
| 1 | **Camera node** (in sim: the Gazebo camera) | depth frames from the camera | `/features`, `/camera/filtered_points` | turns each depth frame into two point clouds in the camera frame: tracked feature points and the dense cloud |
| 2 | **Front end** | the point clouds | `/estimation/target_pose_rel` | registers each frame against the previous one: how much the target turned and moved between frames |
| 3 | **range_bearing** | the dense cloud + the chaser's pose (PX4 / mocap) | `/estimation/target_position_abs` | takes the centre of the target's points and places it in the map |
| 4 | **Back end** (gtsam or EKF) | steps 2 and 3 + the chaser's pose | `/estimation/omega`, `/estimation/ready`, ... | fuses both over time into a smooth position and angular velocity. `rodrigues_back_end` gives an unfiltered reference |
| 5 | **Consumers** | `/estimation/*` | – | the mission planner, the UI, the evaluation and RViz. All outputs are listed in `docs/NODES.md` |

## Install

Requires Ubuntu 22.04 with ROS 2 Humble installed (`/opt/ros/humble`).
Everything else is installed by `scripts/install_deps.sh`. The exact commands
for each computer are in section B ("Install on each computer"); this part explains the
installer.

### The installer

Clone the repo into the `src/` folder of any colcon workspace; the script finds
the workspace from its own location. Then pick a layer:

| Layer | Command | Adds | Use it on |
|---|---|---|---|
| base | `install_deps.sh` | tracking stack: camera drivers, front ends, back ends, colcon build | the chaser's robot computer |
| tools | `install_deps.sh --station` | base + UI, eval chart, RViz, PlotJuggler | the ground PC, or a laptop for a desk test |
| simulator | `install_deps.sh --sim` | tools + Gazebo Harmonic, PX4 SITL, uXRCE-DDS agent | a PC for the simulation |
| target | `install_deps.sh --target` | only what `trajectory_publisher_target` needs (on its own, not with the others) | the target robot, only if this package moves it |

Options: `--no-kiss` skips KISS-Matcher (only needed for `frontend:=dense`),
`--no-build` skips `colcon build`, `--with-px4-msgs` clones `px4_msgs` (see
below). The script is safe to re-run. What each layer installs exactly is
listed at the end of this guide, in "Installer details".

**px4_msgs** must match the PX4 firmware on your robots. By default the
installer uses the `px4_msgs` already on the machine (in `<ws>/src`, or a
workspace you source before running the script), and stops right away if there
is none. On a machine without it, add `--with-px4-msgs` to clone the thesis
version.

After installing, in every new terminal:
```bash
source ~/ros2_ws/install/setup.bash
```
Check it works: `ros2 launch visual_pose_estimator robot_launch.py --show-args`.

### px4_mpc (to move the robots)

Tracking does not need it. Moving the robots does: the thesis mission
(`mission_launch.py`, `mission:=true`) and `omega_sweep` both send setpoints to
`mpc_spacecraft` from `px4_mpc`, which flies the robot. So it is a
**prerequisite on the chaser and on the target** (and in simulation, on the
PC) if you want either robot to move, for example the target rotating in place
at a constant rate like in the thesis.

The installer does not install it; it only prints a note if it is missing.
Install it yourself:

- `px4_mpc` from [mzprz/px4-mpc](https://github.com/mzprz/px4-mpc), branch
  `dev-rotating_setpoint` (a fork of DISCOWER/px4-mpc with the MPC changes
  the thesis needs), cloned into `<ws>/src`:
  `git clone -b dev-rotating_setpoint https://github.com/mzprz/px4-mpc.git`.
  **The thesis experiments use this fork, not upstream DISCOWER/px4-mpc.** If
  `<px4_ws>` already has the upstream `px4_mpc` (e.g. the lab's), leave it there
  and clone the fork into `~/ros2_ws`: sourced last, it overrides the upstream one.
  Its `CHANGELOG_THESIS.md` lists what differs from upstream and has a sample
  experiment (one robot rotating in place, the other orbiting it).
- [acados](https://docs.acados.org/installation/) and its Python interface
  (`acados_template`), which `px4_mpc` uses to generate its solver.

Check: `ros2 pkg executables px4_mpc` lists `mpc_spacecraft`.

### Before installing on a robot computer

Run these on the robot (over `ssh`) first:

```bash
uname -m                         # x86_64 or aarch64 (ARM)
lsb_release -a; echo $ROS_DISTRO # Ubuntu 22.04 + humble
python3 --version                # must be 3.10
nproc; free -h; df -h ~          # cores, RAM, free disk (a few GB needed)
pip download -r requirements.txt --no-deps -d /tmp/wheels   # from the cloned repo
```

- **aarch64:** the last command shows whether pip has ready-made wheels for the
  pinned versions. If one is missing, pip falls back to a long source build that
  may fail.
- **Low RAM (< 4 GB):** compiling with `-j$(nproc)` can run out of memory.
  Use `--no-kiss` if you only run `frontend:=sparse`.
- **Internet:** needed during the install (apt, pip, GitHub).
- **GitHub access:** an SSH key on the robot, or clone over HTTPS with a token.
- **px4_msgs:** the robot most likely has one matching its firmware. Source
  that workspace before running the installer.

## The launch files at a glance

| File | Runs on | Starts | Typical use |
|---|---|---|---|
| `robot_launch.py` | the camera robot (chaser) | camera node, front end, range_bearing, back end, TF | the tracking itself |
| `station_launch.py` | a ground PC | any of: UI, RViz + PlotJuggler, eval, bag recording, simulator | watching, controlling and evaluating a run |
| `mission_launch.py` | chaser and / or target | trajectory publishers + MPC | the thesis mission (optional, needs `px4_mpc`) |
| `bringup_launch.py` | one PC | robot + station (+ mission) together | simulation on one machine |
| `replay_launch.py` | any PC | front end + back ends on a recorded bag | offline re-processing (camera comparison) |

Every launch file lists its arguments: `ros2 launch visual_pose_estimator <file> --show-args`.
Its module docstring has sample commands.

### robot_launch.py (the tracking stack)

Run on: **the Chaser's robot computer** (or one PC, for simulation or a desk test).

```bash
ros2 launch visual_pose_estimator robot_launch.py domain:=hw camera:=oak frontend:=sparse backend:=gtsam
```

| Argument | Values | Meaning |
|---|---|---|
| `domain` | `hw` / `sim` | real camera, or the Gazebo camera through the bridge |
| `camera` | `oak` / `bolt` | hw only: OAK-D (`camera_oak`) or Orbbec Femto Bolt (`camera_femto_bolt`) |
| `frontend` | `sparse` / `dense` | how consecutive frames are registered: tracked features + TEASER++, or the full point cloud + KISS-Matcher |
| `backend` | `gtsam` / `ekf` / `both` | estimator for position + angular velocity. `both`: gtsam on `/estimation/*`, ekf on `/estimation/ekf/*` (for comparison) |
| `autostart` | `true` / `false` | `false`: wait for `/tracking/enable` (UI button or mission) |
| `publish_debug` | `true` / `false` | front-end debug clouds for RViz (heavy, avoid over Wi-Fi) |
| `bag_record` | `true` / `false` | record the `bag_topics` list from `params.yaml` |
| `params_file` | path | your own copy of `params.yaml` |

Start / stop tracking without the UI (from any computer on the network):
```bash
ros2 topic pub --once --qos-durability transient_local /tracking/enable std_msgs/msg/Bool "{data: true}"
```

### station_launch.py (ground PC)

Run on: **the ground PC** (needs a screen for the UI and RViz).

```bash
ros2 launch visual_pose_estimator station_launch.py ui:=true viz:=true
```

| Argument | Meaning |
|---|---|
| `ui` | PyQt command center: mission phases, tracking ON/OFF, live omega / range |
| `viz` | RViz + PlotJuggler. `rviz_config:=tracking.rviz` for the camera view (clouds, debug clouds) instead of the map view |
| `eval` | compare the estimate against ground truth (the target's own PX4 odometry), `eval_log:=true` writes CSV + chart |
| `target_omega` | eval only: the true spin rate, signed like the estimate (e.g. `-0.3` in sim, see `docs/KNOWN_ISSUES.md`). Empty = the value in `params.yaml` |
| `bag_record` | record on this machine instead of the robot |
| `sim_launcher` | start Gazebo + PX4 SITL (`domain:=sim` only) |

### mission_launch.py and bringup_launch.py

The thesis mission (approach, sync, detumble) needs `px4_mpc` + acados on
**both robots** (in simulation: on the PC), as a prerequisite. The installer
doesn't install them, see [px4_mpc](#px4_mpc-to-move-the-robots).
On the target robot, install this package with `install_deps.sh --target`. Run tracking with `autostart:=false` next to it, because the
mission switches tracking on in phase 2. On hardware the chaser part and the target part
run on their own robots. The comment on each line says where to run it:
```bash
ros2 launch visual_pose_estimator robot_launch.py domain:=hw autostart:=false   # chaser robot
ros2 launch visual_pose_estimator mission_launch.py run_target:=false           # chaser robot
ros2 launch visual_pose_estimator mission_launch.py run_chaser:=false           # target robot
ros2 launch visual_pose_estimator station_launch.py ui:=true                    # ground PC
```
The UI steps through the phases on `/pcd_regis_states`: 1 INIT (both robots
move to their start poses) → 2 REGISTRATION (tracking on) → 3 SYNC (the chaser
follows a standoff point that rotates with the target) → 4 DETUMBLE (the
target slows down to `target_omega_phase4`).

`bringup_launch.py` does all of this on **one PC**, which is mostly useful in simulation:
```bash
ros2 launch visual_pose_estimator bringup_launch.py domain:=sim sim_launcher:=true mission:=true ui:=true viz:=true
```

---

## A. Use Camera Feed Only

The camera nodes are plain data sources: they open the device, track features
and publish point clouds. They do not need PX4, a robot or the tracking stack.

Run everything in this section on **the computer the camera is plugged into**:
your laptop, or a robot's onboard computer.

### Install (minimal)

The full installer (`scripts/install_deps.sh`) also builds TEASER++, KISS-Matcher
and gtsam, and stops if `px4_msgs` is missing. You don't need any of that for the camera alone.
The steps below are the minimal set:

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/DISCOWER/visual-pose-estimator.git
cd visual-pose-estimator

# Python packages (numpy must stay < 2 for ROS 2 Humble)
pip install numpy==1.26.4 "open3d==0.19.0"      # aarch64: open3d==0.18.0
pip install depthai==2.32.0.0                    # OAK-D
pip install pyorbbecsdk2==2.1.2 opencv-python==4.11.0.86   # Femto Bolt

# USB access without sudo (then unplug / replug the camera)
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="03e7", MODE="0666"' | sudo tee /etc/udev/rules.d/80-movidius.rules      # OAK-D
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="2bc5", MODE="0666"' | sudo tee /etc/udev/rules.d/99-obsensor-libusb.rules  # Femto Bolt
sudo udevadm control --reload-rules && sudo udevadm trigger

cd ~/ros2_ws && colcon build --packages-select visual_pose_estimator
source install/setup.bash
```

### Run

```bash
ros2 run visual_pose_estimator camera_oak                # OAK-D
ros2 run visual_pose_estimator camera_femto_bolt         # Femto Bolt
```
Settings (resolution, IR projector, depth range, crop box, ...) are in the
`camera_oak` / `camera_femto_bolt` sections of `config/params.yaml`. Pass them with
`--ros-args --params-file config/params.yaml`, or one at a time with `-p name:=value`.
Plug the camera into **USB 3**.

### What you get

| Topic | Type | Content |
|---|---|---|
| `/camera/filtered_points` | PointCloud2 (x, y, z) | dense depth cloud, cropped to `regis_bbox_min/max` |
| `/features` | PointCloud2 (x, y, z, id) | tracked 3D feature points; the same `id` = the same feature across frames |
| `/camera/camera_info` | CameraInfo, latched | intrinsics of the rectified / undistorted image (zero distortion) |
| `/camera/image_rect` | Image mono8 | only with `publish_raw_image:=true` (OAK-D: left mono, Bolt: IR) |
| `/camera/depth/image_raw` | Image 16UC1, mm | only with `publish_raw_depth:=true`, pixel-aligned with `image_rect` |
| `/features/tracks_2d` | PointCloud2 (u, v, id) | 2D tracks, published with either raw option |

Things that commonly catch people out:
- **Frame:** everything is in the camera's *optical* frame `crackle/camera_optical`
  (x right, y down, z forward), not a robot body frame. Change the name with
  `-p chaser_namespace:=<name>`.
- **Timestamps:** by default these are the camera's own clock (seconds since the device booted),
  not ROS time. You can't compare them directly with other sensors' stamps. The Femto
  Bolt can use host time (`-p stamp_source:=host`). The OAK-D node cannot.
- **Cropping:** the dense cloud is cut to a box (default x ±1.8 m, y ±0.65 m,
  z 0.1–4 m). Widen `regis_bbox_min/max` if you need the whole scene.
- **Femto Bolt range:** in the default `nfov_unbinned` mode it needs ≥ 0.5 m to
  the object. Closer than that, the IR image saturates and there is no depth.
- The node publishes continuously from start-up; it does not wait for `/tracking/enable`.

### Record

```bash
# on the camera's computer (recording over Wi-Fi from another PC can drop frames)
# processed clouds (small):
ros2 bag record -o my_run /features /camera/filtered_points /camera/camera_info
# raw images + depth (large, ~80 MB/s at 720p on the OAK-D):
ros2 run visual_pose_estimator camera_oak --ros-args -p publish_raw_image:=true -p publish_raw_depth:=true
ros2 bag record --compression-mode file --compression-format zstd -o my_run_raw \
    /camera/image_rect /camera/depth/image_raw /camera/camera_info /features /features/tracks_2d
```

To tune camera settings on a static scene (noise, fill ratio, feature
stability), use `camera_bench`: `docs/EXPERIMENTS.md`, "Camera settings bench".

---

## B. Use the whole pipeline

### What the setup needs

- **Chaser:** a robot with a PX4 flight controller that publishes
  `/<chaser>/fmu/out/vehicle_odometry` over the uXRCE-DDS bridge, in NED
  (`pose_frame = 1`). Its pose must come from mocap or another drift-free source.
  The tracking output is in the map frame, so it can only be as accurate as the chaser's own pose.
- **Camera:** an OAK-D or Femto Bolt rigidly mounted on the chaser, looking
  forward along the robot's +x axis (see "Camera mounting" below).
- **Target:** any object of roughly known size, with some texture if you use the
  sparse front end. It doesn't need a computer. If it does publish its own PX4 odometry,
  you can use that as ground truth with `eval_node`. To move it like the thesis
  did (rotating in place at a constant rate), it must be a PX4 robot with
  `px4_mpc`, see step 3) of "Install on each computer" below.
- **px4_mpc** (only to move the robots): the thesis mission and `omega_sweep`
  drive the robots through `px4_mpc` + acados. It is a prerequisite on the
  chaser and the target, installed separately
  ([px4_mpc](#px4_mpc-to-move-the-robots)). Tracking alone doesn't need it.
- **Ground PC** (optional): on the same network with the same `ROS_DOMAIN_ID`, for the UI / RViz.

### Install on each computer

`px4_msgs` must match the PX4 firmware on your robots, on every computer. If a
workspace with the right `px4_msgs` already exists, source it before running
the installer. Otherwise add `--with-px4-msgs` to install the thesis version.

**1) On the chaser robot** (camera + full tracking stack). Run the
[checks before installing](#before-installing-on-a-robot-computer) first:
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/DISCOWER/visual-pose-estimator.git
source ~/<px4_ws>/install/setup.bash                            # the workspace with px4_msgs
./visual-pose-estimator/scripts/install_deps.sh          # add --no-kiss for the sparse front end only
source ~/ros2_ws/install/setup.bash
```
Unplug and replug the camera once after the install, so its USB rule applies.

**2) On the ground PC** (UI, RViz, PlotJuggler, evaluation):
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/DISCOWER/visual-pose-estimator.git
source ~/<px4_ws>/install/setup.bash                            # the same px4_msgs as on the robot
./visual-pose-estimator/scripts/install_deps.sh --station
source ~/ros2_ws/install/setup.bash
```

**3) On the target robot** (only if this package moves the target, the way the
thesis did: rotating in place at a constant rate):
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/DISCOWER/visual-pose-estimator.git
source ~/<px4_ws>/install/setup.bash                            # the workspace with px4_msgs and px4_mpc
./visual-pose-estimator/scripts/install_deps.sh --target # only what trajectory_publisher_target needs
source ~/ros2_ws/install/setup.bash
```
For `omega_sweep` alone, the target needs only `px4_mpc`, not this package. A
static target needs nothing.

**Prerequisite to move the robots:** `px4_mpc` + acados on the chaser and the
target. The installer only checks for it and prints a note if it is missing.
See [px4_mpc](#px4_mpc-to-move-the-robots).

Checks after the install, on each computer:
- [ ] The installer finished with `:: Done`
- [ ] `source ~/ros2_ws/install/setup.bash` works; add it to `~/.bashrc`, after the `px4_msgs` workspace
- [ ] `ros2 launch visual_pose_estimator robot_launch.py --show-args` works
- [ ] Chaser robot only: `python3 -c "import teaserpp_python, open3d, gtsam, depthai"` (+ `kiss_matcher` unless `--no-kiss`)

### Adapt params.yaml as needed

If needed, copy `config/params.yaml`, edit the copy, and pass it with `params_file:=...` to every
launch file. Otherwise, you can also use the default params.

| Parameter | Section | Set to |
|---|---|---|
| `chaser_namespace`, `target_namespace` | `/**` | your robots' PX4 namespaces |
| `bag_topics` | `/**` | replace `crackle` / `pop` in the topic names |
| `namespaces` | `tf_broadcaster` | `[<chaser>, <target>]` |
| `gt_namespace` | `eval_node` | the target namespace (only if the target publishes odometry) |
| `camera_offset_xyz` | `range_bearing` | measured, see below |
| `target_half_extent` | `range_bearing` | measured, see below |
| crop boxes | `sparse_front_end`, `dense_front_end`, `range_bearing`, `camera_*` | see below |

The RViz and PlotJuggler files in `config/` have `crackle` / `pop` hard-coded.
Search and replace them, or re-save them from the GUI.

### What to measure, and why

The estimator takes the target's visible surface in the camera, moves it into the
chaser's body frame, then into the map using the chaser's own pose. Every
number below enters that chain, and an error in it shows up directly in
`/estimation/target_position_abs`.

1. **Camera position on the chaser** → `range_bearing.camera_offset_xyz`
   `[x, y, z]` in metres, from the chaser's `base_link` (the point PX4 /
   mocap reports) to the camera's optical centre, in the body frame (x forward,
   y left, z up). If this is wrong, the target position is off by the same
   vector, rotated with the chaser. The thesis ran with `[0, 0, 0]`. The same
   translation (currently a guessed 0.15 m) is also in the
   `tf_base_to_camera_optical` static TF in `launch/robot_launch.py`. That TF
   only affects RViz, but keep the two consistent.
2. **Target size** → `range_bearing.target_half_extent`
   The camera sees only the front surface. The node takes the centroid of the
   visible points and pushes it back along the viewing direction by this
   distance (default 0.25 m) to get the centre of the object. Use half the
   target's depth as seen from the camera. If it's wrong, the estimated centre
   sits too close or too far. This matters most when the planner keeps a set
   distance to the target.
3. **Working distance and field of view** → the crop boxes
   Each node keeps only the points inside a box in the camera optical frame
   (x right, y down, z forward, metres): `camera_*.regis_bbox_*` (published
   cloud), `sparse_front_end` / `dense_front_end.regis_bbox_*` (registration)
   and `range_bearing.bbox_*` (position). The box has to contain the whole target
   at every distance you plan to use, and leave out walls, the floor and the
   other robot. If background gets into the box, the registration follows the
   background and the reported spin goes to zero, and the position is pulled
   off the target. Check with `publish_debug:=true` and
   `rviz_config:=tracking.rviz`.
4. **Camera mounting (orientation)**
   The code assumes the camera looks along the chaser's +x axis, upright and
   level. The camera-to-body rotations are fixed matrices in `params.yaml`
   (`R_H2Chaser` in the front ends, `R_cam_to_body` in range_bearing) plus
   the static TF. A camera that is tilted, rolled or upside down
   (`dense_front_end.regis_camera_mount_flipped`) needs all of them changed
   together. Otherwise the angular velocity comes out about the wrong axis.
5. **Spin direction (for evaluation only)** → `eval_node.target_omega`, `omega_axis`
   The estimated angular velocity uses an FRD sign convention (`docs/NODES.md`,
   Limitations). Spin the target at a known rate once and check the sign of
   `/estimation/omega` before you compare numbers.

Mocap / PX4 also needs to be right: a wrong chaser pose moves every estimate with
it. Check that the chaser's TF in RViz (`map -> <chaser>/base_link`)
matches reality before you look at the target.

### First run

Go through these steps in order. Each has a check, so when something fails
you know which part is responsible. Tick them as you go, and note anything
unexpected in [`KNOWN_ISSUES.md`](KNOWN_ISSUES.md).

**1. Desk test (optional, recommended).** Catches camera and driver problems
before you touch the robot: [README, Quick Start 2](../README.md#quick-start-2-desk-test-camera-on-the-ground-pc-no-robot).
Without a robot there is no chaser odometry, so range_bearing's map position,
the back ends and the map TF wait. To test those too, publish a fake static
chaser pose (untested):
```bash
ros2 topic pub -r 50 /crackle/fmu/out/vehicle_odometry px4_msgs/msg/VehicleOdometry \
    "{pose_frame: 1, q: [1.0, 0.0, 0.0, 0.0]}"
```

**2. The robot's PX4 setup** (part of the vehicle, not this package):
- [ ] The uXRCE-DDS agent runs, and `ros2 topic hz /crackle/fmu/out/vehicle_odometry` publishes
- [ ] Mocap feeds PX4: the odometry is the chaser's map pose, and the map output depends on it

**3. Camera on the robot:**
- [ ] `ros2 run visual_pose_estimator camera_oak` (or `camera_femto_bolt`) starts and finds the device on USB 3, not USB 2
- [ ] `ros2 topic hz /features /camera/filtered_points` publish; note the rates and the CPU load (`htop`)
- [ ] Ctrl+C exits cleanly (the device is released)

**4. Network to the ground PC:**
- [ ] Same `ROS_DOMAIN_ID` on the robot and the PC, `ROS_LOCALHOST_ONLY` unset or 0
- [ ] From the PC, `ros2 topic list` shows the robot's topics
- [ ] Clocks synced (chrony), or record everything on one machine. Needed for evaluation and bag analysis across machines
- [ ] Keep `publish_debug:=false` over Wi-Fi (the debug clouds are heavy); turn it on only briefly to check RViz

**5. Tracking test** (target static, then spinning). Source first, on each computer
and in each new terminal (the last workspace wins):
```bash
source /opt/ros/humble/setup.bash
source ~/<px4_ws>/install/setup.bash
source ~/ros2_ws/install/setup.bash
```
Then:
```bash
ros2 launch visual_pose_estimator robot_launch.py domain:=hw frontend:=sparse backend:=gtsam params_file:=<your.yaml>   # chaser robot
ros2 launch visual_pose_estimator station_launch.py ui:=true viz:=true params_file:=<your.yaml>                       # ground PC
ros2 launch visual_pose_estimator mission_launch.py run_chaser:=false params_file:=<your.yaml>                        # target robot (optional, see below)
```
The chaser stays where it is; only the target moves. How you spin the target is
up to you:

- **By hand, or with your own setup:** skip the target robot line.
- **Like the thesis (rotating in place at a constant rate):** run the third
  line on the target robot (needs the target install and `px4_mpc`, see
  "Install on each computer" above). Then, in the UI: phase **1** flies the target to
  `target_init_position`, holds it still, then spins it at `target_omega_set`
  (both in the `trajectory_publisher_target` section). Phase **4** slows it
  to `target_omega_phase4` (0.0 = stop), phase **0** stops sending setpoints.
  Stop with phase 4 first: phase 0 alone leaves the MPC on the last setpoint,
  spin included. Keep the kill switch at hand.

Checks:
- [ ] RViz shows the TF `map -> crackle/base_link` (tf_broadcaster, from the chaser odometry) where the chaser really is
- [ ] `/estimation/target_position_abs` sits on the target in RViz (expect an offset until the camera offset is measured, see "What to measure")
- [ ] While the target spins, `/estimation/omega` z converges and `/estimation/ready` turns true
- [ ] `ros2 topic hz /estimation/omega` and `ros2 topic echo /estimation/compute_time`: does the back end keep up on the robot CPU?
- [ ] Repeat with `frontend:=dense` and with `backend:=ekf`
- [ ] Record one bag for offline work: `bag_record:=true` on the robot launch

**6. Measure and set** `camera_offset_xyz` and `target_half_extent`, see
"What to measure, and why" above.

The outputs other software should read (the "Tracking API") are listed in the
README and in `docs/NODES.md`.

### Run the whole pipeline (mission)

The full thesis run: tracking on the chaser, the mission (trajectory publishers +
MPC) on both robots, the UI on the ground PC. Start them in this order, each in a
**new terminal**. Below, `~/<px4_ws>` is the workspace with `px4_msgs` (and
`mpc_msgs`), `~/ros2_ws` the one with this package and `px4_mpc`.

**px4_mpc version:** the thesis uses the fork
[mzprz/px4-mpc](https://github.com/mzprz/px4-mpc) (branch `dev-rotating_setpoint`),
not upstream DISCOWER/px4-mpc, see [px4_mpc](#px4_mpc-to-move-the-robots). With
upstream, the MPC heads for the map origin until it gets its first setpoint; the
fork holds the robot where it is.

**Source first, on every computer.** Workspaces in this order, the last one wins:
```bash
source /opt/ros/humble/setup.bash
source ~/<px4_ws>/install/setup.bash
source ~/ros2_ws/install/setup.bash
export ACADOS_SOURCE_DIR=$HOME/acados                          # robots only (px4_mpc)
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$HOME/acados/lib       # robots only, after the sourcing
```
On the robots, check that the fork is the one used:
`ros2 pkg prefix px4_mpc` must print `~/ros2_ws/install/px4_mpc`. If it prints
another workspace, that workspace was built with `~/ros2_ws` sourced; rebuild it
in a clean shell (only its own underlays sourced) and open a new terminal.

**1) Chaser robot:** tracking (waits for the mission) + the chaser's mission part
```bash
ros2 launch visual_pose_estimator robot_launch.py domain:=hw frontend:=sparse backend:=gtsam \
    autostart:=false params_file:=<your.yaml>
ros2 launch visual_pose_estimator mission_launch.py run_target:=false params_file:=<your.yaml>   # 2nd terminal
```

**2) Ground PC:** UI, RViz, PlotJuggler (+ target ground truth)
```bash
ros2 launch visual_pose_estimator station_launch.py ui:=true viz:=true params_file:=<your.yaml>
```

**3) Target robot:** the target's mission part
```bash
ros2 launch visual_pose_estimator mission_launch.py run_chaser:=false params_file:=<your.yaml>
```

Then:
- [ ] Wait until both MPCs have built their solver (first run only, takes a while)
- [ ] In RViz, each MPC's predicted path starts at its robot (not at the map origin)
- [ ] Switch both robots to Offboard, kill switch at hand: they hold where they are
- [ ] Step through the phases in the UI: **1** INIT → **2** REGISTRATION (tracking on)
      → **3** SYNC → **4** DETUMBLE, see [mission_launch.py](#mission_launchpy-and-bringup_launchpy).
      Stop with phase 4 before phase 0

To record, add `bag_record:=true` to the ground PC launch. Over Wi-Fi the camera
topics (`/features`) can arrive at a fraction of their rate; to replay the
estimation offline later, also record them on the chaser.

**Camera image on the ground PC (optional, e.g. for a video).** The raw image
(`/camera/image_rect`, ~28 MB/s at 720p) is large for Wi-Fi, so send it
compressed (JPEG, roughly 10x smaller):
1. In `<your.yaml>`, set `publish_raw_image: true` in the `camera_oak` section
   (it is read once at start-up, so restart `robot_launch.py`).
2. On the chaser, in a 3rd terminal (sourced like the others):
   ```bash
   sudo apt install -y ros-humble-compressed-image-transport       # once
   ros2 run image_transport republish raw compressed --ros-args \
       -r in:=/camera/image_rect -r out/compressed:=/camera/image_rect/compressed
   ```
3. On the ground PC: `ros2 topic hz /camera/image_rect/compressed`, and view it
   with `ros2 run rqt_image_view rqt_image_view`. To record it, add
   `/camera/image_rect/compressed` to `bag_topics` (or to a separate `ros2 bag record`).

The image and its compression cost CPU on the chaser: check that `/features` still
runs at the camera rate (`ros2 topic hz /features` on the chaser) with the image on.
Don't open `/camera/image_rect` (raw) on the ground PC, it pulls the full stream over Wi-Fi.

---

## C. A different camera

The rest of the stack never talks to the camera. It only reads topics, so
any depth camera works if something publishes the same topics:

| Topic | Needed by | Requirements |
|---|---|---|
| `/camera/filtered_points` | `dense_front_end`, `range_bearing` | PointCloud2 with float32 `x, y, z`, in metres, optical frame (x right, y down, z forward), roughly cropped to the working volume |
| `/features` | `sparse_front_end` only | PointCloud2 with `x, y, z, id`. `id` must stay the same for the same physical feature from frame to frame; registration matches features by `id` |
| `/camera/camera_info` | `sparse_front_end source:=bag_raw` (offline) | latched (transient local) |

All clouds: `header.frame_id = <chaser>/camera_optical`, and a stamp that increases
steadily. The estimator uses the time between stamps to compute angular velocity, so all
messages from one camera must use the same clock.

**Option 1: the manufacturer's ROS driver (quickest, dense front end only).**
Most depth cameras have a ROS 2 driver that publishes a point cloud. Remap it
to `/camera/filtered_points` and use `frontend:=dense`. Check three things:
the cloud's frame must be an *optical* frame (some drivers publish in a body-style
frame, x forward), the frame_id must be the one above (or change
`R_H2Chaser` / `R_cam_to_body`, see B.4), and full-resolution clouds are heavy,
so downsample in the driver if you can. A driver doesn't give you `/features`, so
the sparse front end won't work this way. `robot_launch.py` always starts
`camera_oak` or `camera_femto_bolt` on hardware, so for now start the other
nodes by hand, or add a camera choice that starts no camera node
(`launch/robot_launch.py`, the `camera` argument).

**Option 2: a camera node in this package (full support, sparse + dense).**
Use `front_end/camera_femto_bolt.py` as a template. It is the more general of the
two: depth + IR from the SDK, undistortion to a pinhole image, the host-side
OpenCV feature tracker (`utils/feature_tracker.py`), lifting features to 3D,
cropping, and the same publishers and QoS. Most of the work is replacing the
SDK calls. Then add an entry point in `setup.py`, a parameter section in
`params.yaml`, and a value for the `camera` argument in `launch/robot_launch.py`.
Check the new camera with `camera_bench` and the omega sweep
(`docs/EXPERIMENTS.md`) against the OAK-D numbers.

---

## Installer details (reference)

What `scripts/install_deps.sh` installs, per layer.

**Base**
- OAK-D udev rule (`/etc/udev/rules.d/80-movidius.rules`), Orbbec Femto Bolt udev rule (`/etc/udev/rules.d/99-obsensor-libusb.rules`)
- apt: build tools, Eigen, Boost, rosdep, colcon, ROS deps from `package.xml`
- `px4_msgs`: the existing one; cloned at a pinned commit only with `--with-px4-msgs`
- pip (`requirements.txt`, pinned): numpy (< 2), scipy, open3d, gtsam, depthai, pyorbbecsdk2, PyYAML, casadi, opencv-python
- built from source in `~/deps_build`: TEASER++ Python bindings, KISS-Matcher

**Tools** (`--station`, includes base): python3-pyqt5, python3-matplotlib, rviz2, plotjuggler-ros

**Simulator** (`--sim`, includes tools)
- Gazebo Harmonic + `ros-humble-ros-gzharmonic` (OSRF apt repo)
- `micro-xrce-dds-agent` (snap)
- PX4-Autopilot in `~/PX4-Autopilot` (or `$PX4_Autopilot_Dir`), at the thesis commit. An existing checkout is used as it is
- the thesis sim assets from `sim/px4/` copied into PX4:

  | From `sim/px4/` | To PX4-Autopilot |
  |---|---|
  | `airframes/70002_gz_atmos_cam`, `70003_gz_rotating_cube` | `ROMFS/px4fmu_common/init.d-posix/airframes/` (+ registered in its `CMakeLists.txt`) |
  | `models/atmos_cam`, `models/rotating_cube` | `Tools/simulation/gz/models/` (the mesh is stored once, copied to both) |
  | `dds_topics.yaml` | `src/modules/uxrce_dds_client/` (original kept as `.orig`) |

- `make px4_sitl_spacecraft`, and `export PX4_Autopilot_Dir=...` added to `~/.bashrc`
- after editing anything in `sim/px4/` later: `./scripts/install_px4_assets.sh`
  (`--build` if airframes or `dds_topics.yaml` changed), see `docs/EXPERIMENTS.md`

**Target** (`--target`, on its own): git, rosdep, colcon, ROS deps from
`package.xml`, `px4_msgs` (as above), pip numpy / scipy / PyYAML (same pins),
colcon build. No camera drivers or udev rules, no TEASER++ / KISS-Matcher /
gtsam / open3d.

**Notes**
- The `--with-px4-msgs` commit (`c718f28`) matches the thesis PX4 version
  (`14e3a2da03`). For other firmware set `PX4_MSGS_REF=<commit>`. An existing
  `src/px4_msgs` is never changed.
- The uXRCE-DDS agent on each robot (serial link to its flight controller) is
  part of the vehicle setup, not this package.
- Environment overrides: `BUILD_DIR` (where TEASER++ / KISS-Matcher are built),
  `PX4_Autopilot_Dir`, `PX4_MSGS_REF`. See `install_deps.sh --help`.
