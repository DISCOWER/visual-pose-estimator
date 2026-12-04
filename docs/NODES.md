# Nodes and topics

All parameters live in `config/params.yaml` (one section per node, values =
what the thesis ran with). Every node's module docstring has sample
`ros2 run` commands.

## Node graph

**Hardware** (`domain:=hw`):

![Node graph, hardware](node_graph_hw.png)

**Simulation** (`domain:=sim`):

![Node graph, simulation](node_graph_sim.png)

Source for both: [`node_graph_hw_sim.drawio`](node_graph_hw_sim.drawio)
(open it in draw.io to edit, then export the PNGs again).

With `camera:=bolt`, `camera_femto_bolt` (Orbbec Femto Bolt) takes the place of
`camera_oak`, with the same topics.

Start/stop: the front ends, `range_bearing`, `gtsam_back_end` and
`ekf_back_end` listen to `/tracking/enable` (std_msgs/Bool, latched = RELIABLE +
TRANSIENT_LOCAL). The camera nodes and `rodrigues_back_end` always run. `autostart:=true` (default) starts
enabled. During a mission `trajectory_publisher_chaser` sets it true in
phase 2 only; the UI has ON/OFF buttons for use without a mission.

## Tracking API (what other chaser software should use)

| Topic | Type | Frame | Notes |
|---|---|---|---|
| `/estimation/target_position_abs` | PointStamped | map (ENU) | drift-free target centre (range_bearing) |
| `/estimation/omega` | TwistWithCovarianceStamped | `object_frame` | target angular velocity + covariance, **FRD-signed** |
| `/estimation/omega_ready_avg` | TwistWithCovarianceStamped | `object_frame` | omega averaged over the readiness dwell window |
| `/estimation/target_pose_abs` | PoseStamped | map | position + **relative** attitude (see limitations) |
| `/estimation/ready` | Bool | – | omega converged (readiness criterion) |
| `/estimation/range_bearing` | Vector3Stamped | camera | x range [m], y bearing, z elevation [rad] |
| `/estimation/omega_rodrigues` | TwistWithCovarianceStamped | `object_body` | unfiltered reference omega |
| `/estimation/compute_time` | Float64 | – | back-end time per update [s] |

`backend:=both`: gtsam publishes the topics above, ekf the same names under
`/estimation/ekf/`.

### Limitations
- Estimated position and omega are re-calculated every frame. The estimated attitude is chained from frame to frame, starting at identity when tracking starts, so it is relative to that moment and drifts.
- Omega is FRD-signed: y and z have the opposite sign compared with ENU / FLU.
- Map-frame outputs are chained onto the chaser's odometry (mocap via PX4), so
  they depend on it. On the other hand, the relative measurements (`target_pose_rel`,
  `range_bearing`, `omega_rodrigues`) don't use the chaser's pose.

Details, and what else is open: [`KNOWN_ISSUES.md`](KNOWN_ISSUES.md).

## Frames and naming

| Name in code | Frame | Axes |
|---|---|---|
| `H`, "optical" | camera optical frame, `{chaser}/camera_optical` | x right, y down, z forward |
| `Chaser`, "body" | chaser body, `{chaser}/base_link` | front ends: FRD-style (x forward, y right, z down); range_bearing and the TF: FLU (x forward, y left, z up) |
| `W`, "map" | map, the same as mocap | ENU (x east, y north, z up) |
| `G` | the target, as measured (registration + range_bearing) | – |
| `T` | the target body in the EKF state | – |

PX4 uses NED for the world and FRD for the body. `utils/frames.py` converts
them to ENU / FLU.

Variable names follow the pattern `R_A_B` / `t_A_B`: the rotation / position
of frame `A` expressed in frame `B`. For example, `R_G_W` is the target's
attitude in the map, and `t_G_Chaser` is the target's position in the chaser
frame. `R_H2Chaser` (a parameter) rotates optical-frame vectors into the
chaser frame.

## Nodes

### Front end (robot)
| Node | In | Out |
|---|---|---|
| `camera_oak` (hw) | OAK-D | `/features` (x,y,z,id), `/camera/filtered_points`, `/camera/camera_info` (latched); raw: `/camera/image_rect`, `/camera/depth/image_raw`, `/features/tracks_2d` |
| `camera_femto_bolt` (hw, `camera:=bolt`) | Orbbec Femto Bolt | same topics as `camera_oak` |
| `sparse_front_end` (hw) | `/features` (`source:=bag_feature`) or `/features/tracks_2d` + depth + camera_info (`source:=bag_raw`) | `/estimation/target_pose_rel` |
| `sparse_front_end_sim` | `/rgbd_cam/rgbd/{image,depth_image,camera_info}` | `/estimation/target_pose_rel` |
| `dense_front_end` | `/camera/filtered_points` | `/estimation/target_pose_rel` |
| `range_bearing` | `/camera/filtered_points`, chaser odometry | `/estimation/range_bearing`, `/estimation/target_position_abs` |

Debug clouds (`publish_debug:=true`): `/estimation/debug/{aligned_keyframe,
matched_features, inliers_points, keyframe_pcd}` (+ `features` for bag_raw,
`features_raw` / `features_bbox` for sim).

### Back end (robot)
| Node | In | Out |
|---|---|---|
| `gtsam_back_end` | `target_pose_rel`, `target_position_abs`, chaser odometry | Tracking API topics |
| `ekf_back_end` | same | same (or `/estimation/ekf/*`) |
| `rodrigues_back_end` | `target_pose_rel` | `/estimation/omega_rodrigues` |

### Tools
| Node | Where | What |
|---|---|---|
| `tf_broadcaster` | robot `[chaser]`, station `[target]` (eval, bag_record or viz) | TF `map -> {ns}/base_link`, `/{ns}/odom_enu` |
| `eval_node` | station | windowed omega-z / position-xy RMSE vs ground truth, CSV + chart |
| `camera_bench` | PC with the camera | compares `camera_oak` settings on a static scene ([`EXPERIMENTS.md`](EXPERIMENTS.md)) |
| `omega_sweep` | PC on the robots' network | records the spin-rate sweep for the camera comparison |
| `export_run` | any | one `omega_sweep` bag -> plain CSVs |
| `replay_logger` | any | writes the estimates of `replay_launch.py` to CSV |

### Mission (optional)
| Node | What |
|---|---|
| `ui_command_center` | phase buttons (`/pcd_regis_states`), omega / range / readiness display, tracking ON/OFF |
| `trajectory_publisher_target` | target setpoints; target readiness on `/estimation/target_ready_internal` |
| `trajectory_publisher_chaser` | chaser setpoints from the estimate; `/pcd_regis_phase_ready`; `/tracking/enable` |

Phases (`/pcd_regis_states`): 0 OFF, 1 INIT, 2 REGISTRATION (tracking on),
3 SYNC, 4 DETUMBLE.

## Details on Launch Files

Each launch file starts a fixed set of nodes, plus some that depend on its
arguments. The arguments themselves are explained in
[`QUICKSTART.md`](QUICKSTART.md#the-launch-files-at-a-glance), and
`ros2 launch visual_pose_estimator <file> --show-args` lists them. Below are the list of nodes that each launch files run.

### robot_launch.py (chaser robot, or one PC in sim)

| Node | Started when |
|---|---|
| `camera_oak` | `domain:=hw camera:=oak` (default) |
| `camera_femto_bolt` | `domain:=hw camera:=bolt` |
| `sparse_front_end` | `frontend:=sparse domain:=hw` |
| `sparse_front_end_sim` | `frontend:=sparse domain:=sim` |
| `dense_front_end` | `frontend:=dense` (hw and sim) |
| `range_bearing` | always |
| `gtsam_back_end` | `backend:=gtsam` (default) or `both` |
| `ekf_back_end` | `backend:=ekf` or `both` (with `both` it publishes on `/estimation/ekf/*`) |
| `rodrigues_back_end` | always |
| `tf_broadcaster` `[chaser]` | always: TF `map -> {chaser}/base_link`, `/{chaser}/odom_enu` |
| static TF `{chaser}/base_link -> {chaser}/camera_optical` | always, for RViz only (0.15 m forward on hw, 0 in sim) |
| static TF `{chaser}/base_link -> camera_depth_optical_frame_gz` | `domain:=sim` (frame of the Gazebo clouds) |
| `ros2 bag record` | `bag_record:=true` |

`range_bearing` and the back ends restart by themselves if they crash.

### station_launch.py (ground PC)

Starts nothing by default; every part is switched on by an argument.

| Node | Started when |
|---|---|
| `micro-xrce-dds-agent` + Gazebo / PX4 SITL + ros_gz bridges (`sim/launch_multi_atmos_cam.py`) | `sim_launcher:=true` (needs `domain:=sim`) |
| `tf_broadcaster` `[target]` | `eval`, `viz` or `bag_record` is true: target ground truth, TF `map -> {target}/base_link`, `/{target}/odom_enu` |
| `eval_node` | `eval:=true` |
| `rviz2`, `plotjuggler` | `viz:=true` |
| `ui_command_center` | `ui:=true` |
| `ros2 bag record` | `bag_record:=true` |

### mission_launch.py (optional, needs `px4_mpc`)

| Node | Started when | Runs on (hardware) |
|---|---|---|
| `mpc_spacecraft` (from `px4_mpc`) in the target namespace + `trajectory_publisher_target` | `run_target:=true` (default) | the target robot |
| `mpc_spacecraft` in the chaser namespace + `trajectory_publisher_chaser` | `run_chaser:=true` (default) | the chaser robot|

On hardware, run it once on each robot with the other part switched off
(`run_target:=false` on the chaser, `run_chaser:=false` on the target).

### bringup_launch.py (everything on one PC)

Includes `robot_launch.py` and `station_launch.py`, plus `mission_launch.py`
(both parts) with `mission:=true`. With `mission:=true` it starts tracking with
`autostart:=false`, so the mission switches it on in phase 2. Bag recording
runs from the station part only.

### replay_launch.py (offline, camera comparison)

Plays one `omega_sweep` recording (`ros2 bag play --clock`) and starts, all at
once: the chosen front end (`sparse_front_end` or `dense_front_end`),
`range_bearing`, `gtsam_back_end`, `ekf_back_end`, `rodrigues_back_end` and
`replay_logger` (writes `estimates.csv`). It shuts down when the bag ends.