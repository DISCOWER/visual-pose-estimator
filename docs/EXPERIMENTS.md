# Experiments

This page covers three kinds of experiments:

- **OFAT sweeps** (below): how well the estimator works as one condition
  changes (spin speed, distance, view angle). These are the thesis experiments.
- **Camera settings bench**: which settings make the OAK-D's depth data
  cleanest, measured on a static scene before any tracking.
- **Camera comparison**: whether the Orbbec Femto Bolt tracks better or worse
  than the OAK-D, measured on the real robots.

## OFAT sweeps

One-factor-at-a-time: change ONE variable, run a few trials per value, compare
the `eval_node` CSVs.

### Workflow

1. **One params file per condition.** Copy `config/params.yaml` and edit the
   copy, so every condition is reproducible and the default file stays clean:
   ```bash
   mkdir -p ~/experiments
   cp config/params.yaml ~/experiments/speed_0.5.yaml
   ```
   Pass it with `params_file:=` (bringup forwards it to every part, the sim
   launcher included).
2. **Tag the run** in the `eval_node` section of that file, so every CSV row
   says what was tested:
   ```yaml
   eval_node:
     ros__parameters:
       ofat_variable: omega      # what you sweep: omega, distance, view_angle, ...
       ofat_value: 0.5           # a number (use `label` for text, e.g. 'above')
       label: kiss_baseline
       trial: 0                  # repeat index: 0, 1, 2, ...
       eval_time_total: 120.0    # self-exit after 120 s; CSV + chart are saved
   ```
3. **Sim only: copy changed sim files into PX4.** Some conditions change files
   in `sim/px4/` instead of the params file (for example the target's spin
   speed in `models/rotating_cube/model.sdf`, see "Variables" below). Gazebo
   and PX4 don't read these files from this repo; they read copies inside the
   PX4-Autopilot folder (`~/PX4-Autopilot`, or `$PX4_Autopilot_Dir`). So after
   you edit a file in `sim/px4/`, run `install_px4_assets.sh` before you
   launch. It copies everything in `sim/px4/` (models, airframes,
   `dds_topics.yaml`) into the PX4-Autopilot folder:
   ```bash
   ./scripts/install_px4_assets.sh            # you edited something in sim/px4/models/
   ./scripts/install_px4_assets.sh --build    # you edited sim/px4/airframes/ or sim/px4/dds_topics.yaml
                                              # (these are built into PX4, so PX4 is rebuilt too)
   ```
   If you skip this, the run uses the old files, and nothing warns you. If the
   simulation is already running, restart it.
4. **Run** with evaluation and logging on:
   ```bash
   ros2 launch visual_pose_estimator bringup_launch.py \
       params_file:=$HOME/experiments/speed_0.5.yaml \
       domain:=sim sim_launcher:=true frontend:=dense backend:=gtsam \
       mission:=true ui:=true eval:=true eval_log:=true target_omega:=-0.5
   ```
   Start phase 2 in the UI right away: `eval_node` evaluates from start-up, so
   phase 1 and the convergence time are part of the run. Results go to
   `log_dir` (default `~/eval_logs/`): `<domain>_<variable>_<value>_<label>_..._metrics.csv`
   and `..._omega_chart.png`.
   `mission:=true` needs `px4_mpc` + acados on this PC (on hardware: on both
   robots), see [`QUICKSTART.md`](QUICKSTART.md#px4_mpc-to-move-the-robots).
5. **Repeat** with `trial: 1, 2, ...`, then the next value.

**Overriding one value on the command line** (e.g. `ros2 run ... eval_node`
with `--params-file`): prefix the node name, `-p eval_node:trial:=2`. A plain
`-p trial:=2` is a wildcard and loses against the `eval_node:` section of the
params file, silently. (Launch files already handle this, see
`launch_utils.node_params`.)

`target_omega:=` / `eval_log:=` on the command line override the file. Leave
them out to use the file's values.

### Variables

What to change to set each experiment variable to the value you want to test.
Each table lists every place that has to change together: the sim or the
hardware setup, the front end if needed, the `eval_node` ground truth, and the
CSV tags.

"Params file" below means your copy of `config/params.yaml` for this
condition (step 1 of the workflow).

#### Target spin speed

| What | File | Change |
|---|---|---|
| sim spin | params file, `/**` section, and `sim/px4/models/rotating_cube/model.sdf` | `sim_target_model: gz_rotating_cube` (the default `gz_atmos` target is turned by its MPC, not at an exact rate). Then in the model, `<initial_velocity>` of the `spin_joint` controller (rad/s, e.g. `-0.3`), and run `./scripts/install_px4_assets.sh` (workflow step 3) |
| hw spin | params file, `/**` section | `control_omega`: the spin rate `trajectory_publisher_target` commands to the target. The UI display follows it automatically. In sim with `mission:=true` it is used too: keep it consistent with the joint speed |
| eval ground truth | params file, `eval_node` section | `target_omega`: the spin as the estimate reports it (FRD-signed: sim joint at `-0.3` -> `-0.3`). Check the sign once against `/estimation/omega` z. The launch argument `target_omega:=` overrides the file |
| tag | params file, `eval_node` section | `ofat_variable: omega`, `ofat_value: <speed>` |

#### Target position / distance

| What | File | Change |
|---|---|---|
| sim target position | params file, `/**` section | `control_object_loc: [x, y, z]`: target spawn. The chaser spawns at `control_chaser_pose` (default x = 0.5 m) |
| hw target position | – | place the target physically; ground truth comes from its mocap / PX4 odometry |
| front-end crop | params file, `dense_front_end` / `sparse_front_end` / `sparse_front_end_sim` section | make sure the crop box still contains the target. Its far edge is the optical z (depth) of `regis_bbox_max` (dense: 2.0 m, sparse hw: 2.4 m) or `bbox_max` (sparse sim: 4.0 m) |
| eval ground truth | – | nothing: position ground truth is the target's `/<target>/odom_enu` |
| tag | params file, `eval_node` section | `ofat_variable: distance`, `ofat_value: <m>` |

#### View angle (above view, sim)

| What | File | Change |
|---|---|---|
| chaser pose | params file, `/**` section | `control_chaser_pose: [1.25, 0.0, 1.5, 0.0, 1.57, 0.0]` (front view: `[0.5, 0.0, 0.0, 0.0, 0.0, 0.0]`) |
| chaser stays put | `sim/px4/models/atmos_cam/model.sdf` | add `<static>true</static>` right after `<model name="atmos">`, then run `./scripts/install_px4_assets.sh`. **Remove it afterwards**, otherwise the chaser can't move in the other experiments |
| front-end crop | params file, `dense_front_end` section | `regis_bbox_min: [-5.4, -5.35, 0.1]`, `regis_bbox_max: [5.4, 5.35, 1.2]` |
| eval axis | params file, `eval_node` section | `omega_axis: x`: seen from above, the spin is about the camera's viewing axis, which is the chaser's x axis, for every front end. Check the sign against `/estimation/omega` x |
| run | launch command | the chaser is static, so no mission: run with `autostart:=true` (tracking on from start-up) instead of `mission:=true` |
| tag | params file, `eval_node` section | `ofat_variable: view_angle`, `ofat_value: 90`, `label: above` |

### Notes

- **Only the eval node knows the ground-truth omega**: the estimators never use
  `target_omega` / `omega_axis`, so a wrong value only affects the metrics.
  The CSV keeps the raw per-window numbers, so a wrong sign can be fixed in
  the analysis afterwards.
- **Sim camera offset:** the camera sits at (0.15, 0, 0.4965) m on the chaser
  model.
- **Hardware:** sync the robot and station clocks (chrony), or record and
  evaluate on one machine (`bag_record:=true`).

## Camera settings bench

**Why:** every estimate starts from the camera's depth data. Depth noise moves
the feature points the sparse front end matches, roughens the dense cloud
KISS-Matcher registers, and makes the centroid range_bearing tracks jitter.
The `camera_oak` settings (stereo preset, median filter, IR projector,
resolution) default to the thesis values. The bench compares alternatives
with the camera alone, on a scene where nothing moves, so any change between
frames is sensor noise. That's quick, needs no robots, and keeps the estimator
out of the picture. Use it to shortlist settings, then
confirm the winner with a tracking run.

`camera_bench` compares `camera_oak` settings on a static scene and writes one
CSV row per setting. Each setting starts `camera_oak` itself (same pipeline as
tracking), so stop any other camera node first.

**Scene:** camera fixed at the working distance, facing a wall roughly straight
on; the target (or a textured box) 0.3-0.5 m in front of the wall; lighting
unchanged. Tape-measure the camera-to-wall distance.

```bash
ros2 run visual_pose_estimator camera_bench --wall-distance 1.50            # all settings, ~25 s each
ros2 run visual_pose_estimator camera_bench --only baseline,median_off --repeat 3
ros2 run visual_pose_estimator camera_bench --list
```
Settings: `config/camera_bench.yaml` (name + `camera_oak` overrides; add your
own). Results: `~/camera_bench/<date_time>/results.csv`, plus one `.ply` cloud
per setting (open with e.g. `open3d` or CloudCompare).

| Column | Meaning | Better |
|---|---|---|
| `wall_rms_mm` | spread of wall points around the fitted plane | lower |
| `wall_temporal_mm` | frame-to-frame depth jitter of the wall (2 cm cells) | lower |
| `wall_dist_err_mm` | fitted wall distance minus `--wall-distance` | near 0 |
| `fill_ratio` | valid points / possible points (after stride and crop) | higher |
| `obj_centroid_mm` | jitter of the object centroid (what range_bearing tracks) | lower |
| `feat_count`, `feat_life` | features per frame, mean track length | higher |
| `feat_jitter_mm` | 3D motion of a feature between frames (scene is static) | lower |

Smoothing (median) always lowers the wall numbers; check `fill_ratio`,
`feat_count` and the `.ply` edges of the object before picking a winner, and
confirm the winner with a tracking run (spinning target) before using it.

## Camera comparison (OAK-D vs Femto Bolt, omega sweep)

**Why:** the Femto Bolt (time-of-flight depth, feature tracking on the PC) is
a candidate replacement for the OAK-D (stereo depth, feature tracking on the
camera). The bench above only shows depth noise. This comparison answers the
question that matters: which camera gives the better angular velocity
estimate, in error, bias and convergence time, across spin rates? Each camera
is recorded once per run, and the front ends then run **offline on the same
recordings**. So sparse and dense see identical data, and you can re-tune
parameters later without running the robots again. Ground truth is the
target's own odometry, not the commanded rate.

**Setup (once per session)**
- both robots on, odometry on the laptop: `ros2 topic hz /pop/fmu/out/vehicle_odometry /crackle/fmu/out/vehicle_odometry`
- camera on crackle, facing pop at **1.0 m** (check the distance with mocap; the
  script logs it per run as `distance_m`)
- `target_init_position` / `target_init_yaw` (`trajectory_publisher_target` section) =
  where pop stands; `target_omega_phase4: 0.0`
- parameters frozen for the whole session (Bolt sparse tuning done before)
- pop's MPC running (`px4_mpc` must be installed on pop, see
  [`QUICKSTART.md`](QUICKSTART.md#install-on-each-computer)), nothing else commanding pop
  (no `mission_launch.py`, no UI phase buttons):
  `ros2 run px4_mpc mpc_spacecraft --ros-args -r __ns:=/pop -p mode:=wrench -p setpoint_from_rviz:=false`

**Record (per camera)**
```bash
ros2 run visual_pose_estimator camera_oak            # or camera_femto_bolt -- never both at once (IR interference)
ros2 run visual_pose_estimator omega_sweep --camera oak     # omegas 0.1 0.3 0.5, 3 trials each
```
Per run: Enter -> pop moves to its start pose -> **recording starts once it holds
still** -> spin -> 60 s at the commanded rate -> recording stops -> phase 4 brakes
pop -> phase 0. Ctrl+C at any time brakes pop the same way (a second Ctrl+C sets
phase 0 at once). Then swap the camera on the same mount and run `--camera bolt`.
About 2-3 min per run, ~1 h for both cameras. Test / tuning run: `--omegas 0.3
--trials 1 --raw` (adds IR + depth images).

Output: `~/camera_compare/<date>/<camera>_w<omega>_t<trial>_<time>/` with `bag/`,
`run_info.yaml` (status, measured distance, phase times, measured rate, git
commit) and a copy of `params.yaml`. Only `status: ok` runs are analysed.

**Replay (offline, unattended)**
```bash
scripts/replay_all.sh ~/camera_compare/<date>          # every run x {sparse, dense}, real-time
scripts/pack_results.sh ~/camera_compare/<date>        # -> <date>_results.zip (CSVs, no bags)
```
`replay_all.sh` exports each bag to CSV (`export_run`) and plays it through
`launch/replay_launch.py` (front end -> range_bearing -> gtsam + ekf + rodrigues,
`use_sim_time`), logging the estimates to `replay_<frontend>/estimates.csv`.
Already-done steps are skipped; `--force` redoes them, `--params-file` replays
with other parameters (e.g. sparse tuning on the same recordings).

**Analyse:** open `analysis/camera_compare.ipynb` in Colab (File -> Upload notebook),
run it and upload the zip when asked. Output: `results.csv` (per run x front end x
back end), `summary.csv` (mean +- std over trials) and charts: RMSE and bias vs
omega (OAK vs Bolt, sparse vs dense), convergence time, one time-series plot per run.
Bias is sign-normalised: + = the estimate overestimates the spin rate.
